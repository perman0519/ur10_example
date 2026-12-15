#include "ur10_vision/depth_bias.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include "ur10_vision/msg/synced_rgbd.hpp"
#include "ur10_vision/srv/pixel_to_base.hpp"
#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace vision {
using Rgbd = ur10_vision::msg::SyncedRgbd;
using Info = sensor_msgs::msg::CameraInfo;
using Text = std_msgs::msg::String;
using Query = ur10_vision::srv::PixelToBase;
using Point = geometry_msgs::msg::PointStamped;

class DepthNode : public rclcpp::Node {
    tf2_ros::Buffer buffer{get_clock()};
    tf2_ros::TransformListener listener{buffer};
    DepthOptions options;
    BiasConfig bias_config;
    DepthBias bias;
    Points markers;
    Detector detector;
    std::optional<Settings> marker_settings;
    double marker_size = 0, max_mad_m = 0;
    bool ring_used = false;
    int64_t reference_epoch = 0;
    double applied_mm = 0;
    int64_t age, heartbeat = 0, generation = 0, valid_since = 0, processed = 0;
    double preview_hz, last_preview = 0;
    std::map<int64_t, Rgbd::ConstSharedPtr> frames;
    std::map<int64_t, Info::ConstSharedPtr> infos;
    rclcpp::Subscription<Rgbd>::SharedPtr input;
    rclcpp::Subscription<Info>::SharedPtr intrinsics;
    rclcpp::Subscription<Text>::SharedPtr calibration;
    rclcpp::Publisher<Point>::SharedPtr points;
    rclcpp::Publisher<Text>::SharedPtr status;
    image_transport::Publisher preview;
    rclcpp::Service<Query>::SharedPtr service;
    rclcpp::TimerBase::SharedPtr timer;

    template<class Cache, class Message>
    void store(Cache &cache, int64_t stamp, Message message) {
        auto time = now().nanoseconds();
        if (stamp <= 0 || stamp > time || time - stamp > age) return;
        cache[stamp] = std::move(message);
        while (cache.size() > 10 || (!cache.empty() && time - cache.begin()->first > age))
            cache.erase(cache.begin());
    }

    void updateCalibration(const Text &message) {
        try {
            auto data = YAML::Load(message.data);
            const auto stamp = data["stamp_ns"].as<int64_t>();
            const auto camera = data["d435i"];
            auto epoch = camera["calibrated_ros_ns"].as<int64_t>();
            if (!camera["valid"].as<bool>() || epoch <= 0 || epoch > stamp) {
                valid_since = 0;
            } else if (!valid_since || generation != epoch || stamp - heartbeat > age || stamp < heartbeat) {
                valid_since = stamp;
            }
            generation = epoch;
            heartbeat = stamp;
        } catch (const YAML::Exception &) {
            valid_since = 0;
        }
    }

    int64_t select(int64_t requested) {
        const auto time = now().nanoseconds();
        if (!valid_since || heartbeat > time || time - heartbeat > age)
            throw std::runtime_error("D435i calibration invalid or expired");
        for (auto iter = frames.rbegin(); iter != frames.rend(); ++iter) {
            const auto stamp = iter->first;
            if (requested && requested != stamp) continue;
            if (stamp >= valid_since && stamp <= time && time - stamp <= age && infos.count(stamp))
                return stamp;
        }
        throw std::runtime_error("no fresh RGB-D and CameraInfo with matching stamp");
    }

    static Point stamped(const std_msgs::msg::Header &header, const Eigen::Vector3d &xyz) {
        Point result;
        result.header = header;
        result.point.x = xyz.x();
        result.point.y = xyz.y();
        result.point.z = xyz.z();
        return result;
    }

    Query::Response query(cv::Point pixel, int64_t requested, bool monitor = false) {
        Query::Response response;
        try {
            const auto stamp = select(requested);
            auto frame = frames.at(stamp);
            const auto &depth = frame->aligned_depth;
            const auto &color = frame->rgb.d435i;
            const auto &info = *infos.at(stamp);
            if (depth.header.frame_id != "camera_color_optical_frame" ||
                depth.header != color.header || depth.header != info.header ||
                color.width != depth.width || color.height != depth.height ||
                depth.encoding != "16UC1" || info.binning_x > 1 || info.binning_y > 1 ||
                info.roi.x_offset || info.roi.y_offset)
                throw std::runtime_error("incompatible aligned depth, color or calibration");
            Lens lens{{int(info.width), int(info.height)}, cv::Matx33d(info.k.data()), info.d,
                      info.distortion_model};
            const auto transform = buffer.lookupTransform("base", depth.header.frame_id,
                                                          rclcpp::Time(depth.header.stamp));
            auto image = cv_bridge::toCvShare(depth, frame);
            const Pose pose = tf2::transformToEigen(transform);
            if (!lens.valid() || lens.size != image->image.size())
                throw std::runtime_error("invalid aligned depth CameraInfo");
            if (monitor && reference_epoch != valid_since) {
                bias.prepare(lens, pose, markers);
                reference_epoch = valid_since;
            }
            if (monitor && !bias.finished()) {
                bias.observe(image->image, options.scale);
                if (bias.finished())
                    RCLCPP_INFO(get_logger(), "Table bias %s, holdout n=%zu median %.2f -> %.2f mm",
                                bias.active() ? "active" : "rejected", bias.checked,
                                bias.before * 1000, bias.after * 1000);
            }
            auto result = locate(image->image, pixel, lens, pose, options);
            const double raw = result.optical.z();
            if (reference_epoch == valid_since) bias.apply(result, pose);
            bool refined = false;
            if (marker_settings && std::abs(result.base.z()) <= 0.015) {
                for (const auto &[id, expected] : project(markers, pose, lens)) {
                    if (cv::norm(expected - cv::Point2d(pixel)) > marker_settings->max_error_px) continue;
                    auto gray = cv_bridge::toCvShare(color, frame, "mono8");
                    auto detected = detector.detect(gray->image, lens, *marker_settings);
                    if (detected.centers.count(id) &&
                        cv::norm(detected.centers.at(id) - cv::Point2d(pixel)) <= 1.5)
                        refined = refineMarkerDepth(result, image->image, pixel, lens, pose,
                                                    options, marker_size, max_mad_m);
                    break;
                }
            }
            if (monitor) {
                applied_mm = (result.optical.z() - raw) * 1000;
                ring_used = refined;
            }
            response.optical = stamped(depth.header, result.optical);
            response.base = stamped(depth.header, result.base);
            response.base.header.frame_id = "base";
            response.samples = result.samples;
            response.success = true;
        } catch (const std::exception &error) {
            response.reason = error.what();
        }
        return response;
    }

    void show(const Rgbd::ConstSharedPtr &frame, cv::Point pixel, const std::string &label) {
        double time = now().seconds();
        if (!preview_hz || !preview.getNumSubscribers() ||
            (time >= last_preview && time - last_preview < 1 / preview_hz)) return;
        last_preview = time;
        auto image = cv_bridge::toCvCopy(frame->rgb.d435i, "bgr8");
        auto &overlay = image->image;
        cv::drawMarker(overlay, pixel, {0,255,255}, cv::MARKER_CROSS, 22, 2);
        int top = pixel.y < 40 ? overlay.rows - 34 : 0;
        cv::rectangle(overlay, {0,top}, {overlay.cols,top+34}, {16,16,16}, -1);
        cv::putText(overlay, label, {8,top+23}, cv::FONT_HERSHEY_SIMPLEX, 0.55, {255,255,255}, 1);
        preview.publish(image->toImageMsg());
    }

    void update() {
        Text message;
        try {
            const auto stamp = select(0);
            if (stamp == processed) return;
            auto frame = frames.at(stamp);
            const auto &image = frame->aligned_depth;
            const auto coords = get_parameter("pixel").as_integer_array();
            cv::Point pixel;
            if (coords == std::vector<int64_t>{-1,-1}) {
                pixel = {int(image.width / 2), int(image.height / 2)};
            } else {
                if (coords.size() != 2 || coords[0] < 0 || coords[1] < 0 ||
                    coords[0] >= image.width || coords[1] >= image.height)
                    throw std::runtime_error("pixel outside D435i color image");
                pixel = {int(coords[0]), int(coords[1])};
            }
            auto result = query(pixel, stamp, true);
            processed = stamp;
            message.data = cv::format("(%d, %d) ", pixel.x, pixel.y);
            if (result.success) {
                points->publish(result.base);
                const auto &point = result.base.point;
                message.data += cv::format("base XYZ [m]: %.4f  %.4f  %.4f    depth: %.3f m",
                                           point.x, point.y, point.z, result.optical.point.z);
                if (ring_used) message.data += cv::format("  MARKER RING dZcam: %+.1f mm", applied_mm);
                else message.data += bias.active() ? cv::format("  dZcam: %+.1f mm", applied_mm) :
                    (bias.finished() ? "  RAW" : "  RAW (learning)");
            } else message.data += "INVALID: " + result.reason;
            show(frame, pixel, message.data);
        } catch (const std::exception &error) {
            message.data = std::string("INVALID: ") + error.what();
        }
        status->publish(message);
    }

public:
    DepthNode() : Node("depth_xyz_node") {
        declare_parameter("pixel", std::vector<int64_t>{-1,-1});
        options.scale = declare_parameter("depth_scale_m", options.scale);
        options.near_m = declare_parameter("min_depth_m", options.near_m);
        options.far_m = declare_parameter("max_depth_m", options.far_m);
        options.tolerance_m = declare_parameter("tolerance_m", options.tolerance_m);
        options.radius = declare_parameter("radius", options.radius);
        options.min_samples = declare_parameter("min_samples", options.min_samples);
        options.validate();
        bias_config.enabled = declare_parameter("table_bias.enabled", bias_config.enabled);
        bias_config.frames = declare_parameter("table_bias.frames", bias_config.frames);
        bias_config.band_m = declare_parameter("table_bias.band_m", bias_config.band_m);
        bias_config.max_bias_m = declare_parameter("table_bias.max_bias_m", bias_config.max_bias_m);
        bias_config.exclusion_m = declare_parameter("table_bias.exclusion_m", bias_config.exclusion_m);
        bias_config.max_height_m = declare_parameter("table_bias.max_height_m", bias_config.max_height_m);
        bias_config.min_signal_sigma = declare_parameter("table_bias.min_signal_sigma", bias_config.min_signal_sigma);
        bias = DepthBias(bias_config);
        auto share = ament_index_cpp::get_package_share_directory("ur10_vision");
        auto table = YAML::LoadFile(declare_parameter("table", share + "/config/table_markers.yaml"));
        if (bias_config.enabled && declare_parameter("table_bias.marker_ring", true)) {
            marker_size = table["marker_size_m"].as<double>();
            max_mad_m = declare_parameter("table_bias.marker_mad_m", 0.006);
            if (!(marker_size > 0 && max_mad_m > 0 && max_mad_m <= options.tolerance_m))
                throw std::invalid_argument("invalid marker depth settings");
            marker_settings.emplace(YAML::LoadFile(share + "/config/calibration.yaml"), table);
        }
        if (bias_config.enabled) {
            if (table["frame"].as<std::string>() != "base" ||
                table["marker_size_m"].as<double>() / std::sqrt(2.0) > bias_config.exclusion_m)
                throw std::invalid_argument("table frame or marker exclusion radius");
            for (auto entry : table["fit"]) {
                auto xyz = entry.second.as<std::array<double,3>>();
                if (xyz[2] != 0) throw std::invalid_argument("expected mounting plane z=0");
                markers[entry.first.as<int>()] = {xyz[0], xyz[1], xyz[2]};
            }
        }
        preview_hz = declare_parameter("preview_hz", 3.0);
        double max_age = declare_parameter("max_age_ms", 500.0);
        if (!(max_age > 0 && max_age <= 2000 && preview_hz >= 0 && preview_hz <= 30))
            throw std::invalid_argument("invalid age or preview rate");
        age = std::llround(max_age * 1e6);
        input = create_subscription<Rgbd>("/camera_sync/rgbd", rclcpp::QoS(1),
            [this](Rgbd::ConstSharedPtr frame) {
                store(frames, rclcpp::Time(frame->aligned_depth.header.stamp).nanoseconds(), frame);
            });
        intrinsics = create_subscription<Info>("/camera/camera/aligned_depth_to_color/camera_info",
            rclcpp::QoS(5), [this](Info::ConstSharedPtr info) {
                store(infos, rclcpp::Time(info->header.stamp).nanoseconds(), info);
            });
        calibration = create_subscription<Text>("/calibration/status", 1,
            [this](const Text &message) { updateCalibration(message); });
        service = create_service<Query>("/vision/pixel_to_base",
            [this](Query::Request::SharedPtr request, Query::Response::SharedPtr response) {
                *response = query({request->u, request->v}, request->stamp_ns);
            });
        points = create_publisher<Point>("/vision/base_xyz", 1);
        status = create_publisher<Text>("/vision/xyz_status", 1);
        preview = image_transport::create_publisher(this, "/vision/xyz_preview",
                                                   rclcpp::QoS(1).get_rmw_qos_profile());
        timer = create_wall_timer(std::chrono::milliseconds(50), [this] { update(); });
    }
};
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<vision::DepthNode>());
    rclcpp::shutdown();
}
