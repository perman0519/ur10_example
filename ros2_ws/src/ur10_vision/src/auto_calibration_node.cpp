#include "ur10_vision/report.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <filesystem>
#include <fstream>
#include <set>

namespace vision {
using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;
using Flag = std_msgs::msg::Bool;
using Text = std_msgs::msg::String;
using Error = std_msgs::msg::Float64;
using Trigger = std_srvs::srv::Trigger;
using Transforms = tf2_msgs::msg::TFMessage;
using Markers = visualization_msgs::msg::MarkerArray;
namespace fs = std::filesystem;

struct Camera {
    std::string name, optical, child;
    Tracker tracker;
    Lens lens{};
    double image_time = 0, info_time = 0, processed = 0, drawn = 0, latency = 0, age = 0;
    int64_t stamp = 0, calibrated_at = 0;
    bool conflict = false, published = false;
    std::optional<Pose> optical_child;
    rclcpp::Subscription<Image>::SharedPtr images;
    rclcpp::Subscription<Info>::SharedPtr infos;
    image_transport::Publisher debug;
    rclcpp::Publisher<Error>::SharedPtr error;
    rclcpp::Publisher<Flag>::SharedPtr valid;
    bool ready() const {
        return tracker.valid() && !conflict && optical_child.has_value() && !tracker.moved;
    }
};

class CalibrationNode : public rclcpp::Node {
    const std::string share = ament_index_cpp::get_package_share_directory("ur10_vision");
    YAML::Node config = YAML::LoadFile(declare_parameter("config", share + "/config/calibration.yaml"));
    Settings settings{config, YAML::LoadFile(declare_parameter("table", share + "/config/table_markers.yaml"))};
    fs::path output = declare_parameter("output_dir", std::string(std::getenv("HOME")) + "/.ros/ur10_vision");
    Detector detector;
    Camera cameras[2];
    tf2_ros::Buffer buffer{get_clock()};
    tf2_ros::TransformListener listener{buffer};
    rclcpp::Publisher<Transforms>::SharedPtr transforms;
    rclcpp::Subscription<Transforms>::SharedPtr dynamic_guard, static_guard;
    rclcpp::Publisher<Text>::SharedPtr status;
    rclcpp::Publisher<Flag>::SharedPtr valid;
    rclcpp::Publisher<Markers>::SharedPtr markers;
    rclcpp::Service<Trigger>::SharedPtr service;
    rclcpp::TimerBase::SharedPtr timer;
    double timeout, max_age, monitor_period, debug_period, occlusion;
    bool pair_saved = false;

    double positive(const char *key) {
        double value = config[key].as<double>();
        if (!(value > 0 && std::isfinite(value))) throw std::invalid_argument(key);
        return value;
    }

    void cameraInfo(Camera &camera, const Info &info) {
        Lens lens{{int(info.width), int(info.height)}, cv::Matx33d(info.k.data()), info.d,
                  info.distortion_model};
        if (!lens.valid() || std::abs((now() - rclcpp::Time(info.header.stamp)).seconds()) > max_age ||
            info.header.frame_id != camera.optical ||
            info.binning_x > 1 || info.binning_y > 1 || info.roi.x_offset || info.roi.y_offset) {
            camera.info_time = 0;
            camera.tracker.reset("WAITING_FOR_CAMERA_INFO", "invalid K, D, ROI or optical frame");
            return;
        }
        if (camera.info_time && (lens.size != camera.lens.size || lens.matrix != camera.lens.matrix ||
                                lens.distortion != camera.lens.distortion))
            camera.tracker.reset("RECALIBRATION_REQUIRED", "intrinsics changed");
        camera.lens = lens;
        camera.info_time = now().seconds();
    }

    void process(Camera &camera, const Image::ConstSharedPtr &image) {
        auto start = std::chrono::steady_clock::now();
        double time = now().seconds();
        auto &tracker = camera.tracker;
        rclcpp::Time stamp(image->header.stamp);
        double age = time - stamp.seconds();
        if (stamp.nanoseconds() <= camera.stamp || std::abs(age) > max_age) return;
        if (camera.image_time && time - camera.image_time > timeout)
            tracker.reset("WAITING_FOR_CAMERA", "image gap");
        camera.stamp = stamp.nanoseconds();
        camera.image_time = time;
        if (!camera.info_time || time - camera.info_time > timeout ||
            image->header.frame_id != camera.optical ||
            int(image->width) != camera.lens.size.width || int(image->height) != camera.lens.size.height) {
            tracker.reset("WAITING_FOR_CAMERA_INFO", "missing, expired or incompatible CameraInfo");
            return;
        }
        if (tracker.valid() && time - camera.processed < monitor_period) return;
        camera.processed = time;
        camera.age = age * 1000;
        if (tracker.state == "WAITING_FOR_CAMERA" || tracker.state == "WAITING_FOR_CAMERA_INFO")
            tracker.transition("DETECTING_MARKERS");
        try {
            auto input = cv_bridge::toCvShare(image);
            cv::Mat gray;
            const auto &encoding = image->encoding;
            if (encoding == "yuv422_yuy2") cv::cvtColor(input->image, gray, cv::COLOR_YUV2GRAY_YUY2);
            else if (encoding == "yuv422") cv::cvtColor(input->image, gray, cv::COLOR_YUV2GRAY_UYVY);
            else gray = cv_bridge::toCvShare(image, "mono8")->image;
            Detection found = detector.detect(gray, camera.lens, settings);
            bool was_valid = tracker.valid();
            tracker.observe(found.centers, time, occlusion, camera.lens, settings);
            if (!was_valid && tracker.valid()) camera.calibrated_at = now().nanoseconds();
            if (!tracker.result.pixels.empty()) {
                Error error;
                error.data = tracker.result.rms;
                camera.error->publish(error);
            }
            if (camera.debug.getNumSubscribers() && time - camera.drawn >= debug_period) {
                camera.drawn = time;
                cv::Mat overlay;
                cv::cvtColor(gray, overlay, cv::COLOR_GRAY2BGR);
                annotate(overlay, found, tracker, camera.lens, settings, camera.ready());
                camera.debug.publish(cv_bridge::CvImage(image->header, "bgr8", overlay).toImageMsg());
            }
        } catch (const std::exception &error) {
            tracker.reset("CALIBRATION_FAILED", error.what());
        }
        camera.latency = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - start).count();
    }

    void setup(Camera &camera, const std::string &name) {
        auto spec = config[name];
        camera.name = name;
        camera.optical = spec["optical"].as<std::string>();
        camera.child = spec["child"].as<std::string>();
        if (camera.child != (name == "c920" ? "c920_optical_frame" : "camera_link") ||
            camera.optical != (name == "c920" ? "c920_optical_frame" : "camera_color_optical_frame"))
            throw std::invalid_argument("unexpected TF topology");
        camera.tracker.log = [this, name](const std::string &message) {
            RCLCPP_INFO(get_logger(), "%s: %s", name.c_str(), message.c_str());
        };
        camera.tracker.log("WAITING_FOR_CAMERA");
        auto qos = rclcpp::QoS(1);
        if (!config["reliable_inputs"].as<bool>(true)) qos.best_effort();
        camera.infos = create_subscription<Info>(spec["info"].as<std::string>(), qos,
            [this, &camera](const Info &info) { cameraInfo(camera, info); });
        camera.images = create_subscription<Image>(spec["image"].as<std::string>(), qos,
            [this, &camera](Image::ConstSharedPtr image) { process(camera, image); });
        std::string prefix = "/calibration/" + name + "/";
        camera.debug = image_transport::create_publisher(this, prefix + "debug_image",
                                                         rclcpp::QoS(1).get_rmw_qos_profile());
        camera.error = create_publisher<Error>(prefix + "reprojection_error", 1);
        camera.valid = create_publisher<Flag>(prefix + "valid", 1);
    }

    void write(const std::string &file, const YAML::Node &data) {
        try {
            fs::create_directories(output);
            auto path = output / file;
            auto temp = path.string() + ".tmp";
            std::ofstream stream;
            stream.exceptions(std::ios::badbit | std::ios::failbit);
            stream.open(temp);
            stream << data << '\n';
            stream.close();
            fs::rename(temp, path);
        } catch (const std::exception &error) {
            RCLCPP_ERROR(get_logger(), "Save failed: %s", error.what());
        }
    }

    void save(Camera &camera) {
        if (camera.published == camera.ready()) return;
        camera.published = camera.ready();
        YAML::Node data;
        if (camera.ready()) {
            data = report(camera.tracker, camera.lens, settings);
            data["T_base_child"] = transform(camera.tracker.result.pose * *camera.optical_child);
        }
        data["camera"] = camera.name;
        data["frame_id"] = camera.optical;
        data["child"] = camera.child;
        data["calibrated_ros_ns"] = camera.calibrated_at;
        data["valid"] = camera.ready();
        data["state"] = camera.tracker.state;
        data["reason"] = camera.tracker.reason;
        data["event_ros_ns"] = now().nanoseconds();
        write(camera.name + "_" + std::to_string(now().nanoseconds()) + ".yaml", data);
    }

    void recall(Camera &camera) {
        std::vector<fs::path> files;
        std::error_code error;
        for (const auto &entry : fs::directory_iterator(output, error))
            if (entry.path().extension() == ".yaml" && entry.path().filename().string().rfind(camera.name + "_", 0) == 0)
                files.push_back(entry.path());
        std::sort(files.rbegin(), files.rend());
        for (const auto &file : files) {
            if (camera.tracker.known.size() >= 10) break;
            try {
                const auto data = YAML::LoadFile(file.string());
                Pixels pixels;
                // yaml-cpp writes consecutive IDs starting at zero as a sequence.
                const auto points = data["image_xy"];
                for (const auto &marker : settings.fit) {
                    const int id = marker.first;
                    const auto xy = points[id].as<std::array<double,2>>();
                    pixels[id] = {xy[0], xy[1]};
                }
                if (data["valid"].as<bool>() && complete(pixels, settings.fit)) camera.tracker.known.push_back(pixels);
            } catch (const std::exception &) {
            }
        }
        RCLCPP_INFO(get_logger(), "%s: %zu earlier calibrations to compare with", camera.name.c_str(), camera.tracker.known.size());
    }

    void publishMarkers(const rclcpp::Time &time) {
        if (!markers->get_subscription_count()) return;
        Markers array;
        for (const auto *group : {&settings.fit, &settings.validation}) {
            for (auto [id, point] : *group) {
                visualization_msgs::msg::Marker marker;
                marker.header.frame_id = "base";
                marker.header.stamp = time;
                marker.ns = group == &settings.fit ? "fit" : "validation";
                marker.id = id;
                marker.type = marker.SPHERE;
                marker.pose.position.x = point.x;
                marker.pose.position.y = point.y;
                marker.pose.position.z = point.z;
                marker.pose.orientation.w = 1;
                marker.scale.x = marker.scale.y = marker.scale.z = 0.018;
                marker.color.a = marker.color.g = 1;
                marker.color.b = group == &settings.fit ? 1 : 0;
                array.markers.push_back(marker);
            }
        }
        markers->publish(array);
    }

    bool wouldLoop(const std::string &child) const {
        std::set<std::string> visited;
        std::string frame = "base", parent;
        while (buffer._getParent(frame, tf2::TimePointZero, parent)) {
            if (parent == child || !visited.insert(parent).second) return true;
            frame = parent;
        }
        return false;
    }

    void tick() {
        auto time = now();
        Transforms outgoing;
        YAML::Node summary;
        summary["stamp_ns"] = time.nanoseconds();
        for (auto &camera : cameras) {
            auto &tracker = camera.tracker;
            if (!camera.image_time || time.seconds() - camera.image_time > timeout) {
                camera.stamp = 0;
                tracker.reset("WAITING_FOR_CAMERA", "no fresh images");
            } else if (!camera.info_time || time.seconds() - camera.info_time > timeout)
                tracker.reset("WAITING_FOR_CAMERA_INFO", "no fresh CameraInfo");
            if (!camera.conflict && wouldLoop(camera.child)) {
                camera.conflict = true;
                RCLCPP_ERROR(get_logger(), "Refusing TF loop through %s", camera.child.c_str());
            }
            if (camera.optical == camera.child) {
                camera.optical_child = Pose::Identity();
            } else {
                try {
                    camera.optical_child = tf2::transformToEigen(buffer.lookupTransform(
                        camera.optical, camera.child, tf2::TimePointZero));
                } catch (const tf2::TransformException &error) {
                    camera.optical_child.reset();
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
                }
            }
            if (camera.ready()) {
                auto message = tf2::eigenToTransform(tracker.result.pose * *camera.optical_child);
                message.header.stamp = time;
                message.header.frame_id = "base";
                message.child_frame_id = camera.child;
                outgoing.transforms.push_back(message);
            }
            Flag flag;
            flag.data = camera.ready();
            camera.valid->publish(flag);
            save(camera);
            auto item = summary[camera.name];
            item["valid"] = flag.data;
            item["state"] = tracker.state;
            item["reason"] = camera.conflict ? "TF conflict" :
                (!camera.optical_child ? "waiting for internal TF" : tracker.reason);
            item["samples"] = tracker.samples.size();
            item["processing_ms"] = camera.latency;
            item["image_stamp_ns"] = camera.stamp;
            item["calibrated_ros_ns"] = camera.calibrated_at;
            item["input_age_ms"] = camera.age;
            item["independent_validation"] = settings.validation.empty() ? "NOT_PERFORMED" :
                (flag.data ? "PASSED" : "PENDING");
            if (!tracker.result.pixels.empty()) {
                item["rms_px"] = tracker.result.rms;
                item["max_px"] = tracker.result.maximum;
                item["translation_std_mm"] = tracker.result.std_mm;
                item["rotation_deg"] = tracker.result.rotation_deg;
            }
        }
        if (!outgoing.transforms.empty()) transforms->publish(outgoing);
        Flag both;
        both.data = cameras[0].ready() && cameras[1].ready();
        valid->publish(both);
        if (both.data && !pair_saved) {
            YAML::Node pair;
            pair["T_c920_d435i"] = transform(relative(cameras[0].tracker.result.pose,
                                                      cameras[1].tracker.result.pose));
            for (auto &camera : cameras) pair[camera.name] = camera.calibrated_at;
            write("pair_" + std::to_string(time.nanoseconds()) + ".yaml", pair);
        }
        pair_saved = both.data;
        Text message;
        message.data = YAML::Dump(summary);
        status->publish(message);
        publishMarkers(time);
    }

public:
    CalibrationNode() : Node("auto_calibration_node") {
        timeout = positive("input_timeout_s");
        max_age = positive("max_age_s");
        monitor_period = 1 / positive("monitor_hz");
        debug_period = 1 / positive("debug_hz");
        occlusion = positive("occlusion_timeout_s");
        setup(cameras[0], "c920");
        setup(cameras[1], "d435i");
        for (auto &camera : cameras) recall(camera);
        status = create_publisher<Text>("/calibration/status", 1);
        valid = create_publisher<Flag>("/calibration/valid", 1);
        markers = create_publisher<Markers>("/calibration/markers", 1);
        transforms = create_publisher<Transforms>("/tf", 10);
        auto guard = [this](const Transforms &batch, const rclcpp::MessageInfo &info) {
            auto own = transforms->get_gid();
            auto sender = info.get_rmw_message_info().publisher_gid;
            if (std::memcmp(own.data, sender.data, sizeof(own.data)) == 0) return;
            for (const auto &entry : batch.transforms)
                for (auto &camera : cameras)
                    if (entry.child_frame_id == camera.child && !camera.conflict) {
                        camera.conflict = true;
                        RCLCPP_ERROR(get_logger(), "External TF for %s; refusing to publish", camera.child.c_str());
                    }
        };
        dynamic_guard = create_subscription<Transforms>("/tf", rclcpp::QoS(100).best_effort(), guard);
        static_guard = create_subscription<Transforms>("/tf_static", rclcpp::QoS(100).transient_local(), guard);
        service = create_service<Trigger>("/calibration/recalibrate",
            [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
                for (auto &camera : cameras)
                    camera.tracker.reset("RECALIBRATION_REQUIRED", "service request");
                tick();
                response->success = true;
                response->message = "Both sample windows cleared";
            });
        timer = create_wall_timer(std::chrono::duration<double>(1 / positive("tf_hz")),
                                  [this] { tick(); });
    }
};
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<vision::CalibrationNode>());
    } catch (const std::exception &error) {
        RCLCPP_FATAL(rclcpp::get_logger("ur10_vision"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
