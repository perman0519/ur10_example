// YOLO on both cameras: /objects/status, D435i and C920 pictures -> /objects/labels
//
// D435i: a crop around each object measured with depth says what it is, so a depth glitch on the bare table does not
// become a "mouse". Both cameras: the table area is searched on its own, whatever the depth says; the outline gives
// position, size and yaw on the table. The output format is the same as that of ros/object_classifier.py.
#include "ur10_classifier/detector.hpp"
#include "ur10_classifier/table_search.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <sstream>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <nlohmann/json.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <yaml-cpp/yaml.h>

using namespace std::chrono_literals;

namespace classifier {
namespace {
using Json = nlohmann::json;
using Image = sensor_msgs::msg::Image;
using CameraInfo = sensor_msgs::msg::CameraInfo;
using Text = std_msgs::msg::String;
using Transforms = tf2_msgs::msg::TFMessage;

constexpr int search_size = 640;         // px, network input for the table
constexpr size_t kept_pictures = 20;
constexpr double calibration_live = 1.0;  // s

double seconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

double rounded(double value, double steps) {
    return std::nearbyint(value * steps) / steps;
}

template <size_t count>
std::array<double, count> numbers(const YAML::Node &node) {
    std::istringstream text(node.as<std::string>());
    std::array<double, count> values;
    for (double &value : values)
        if (!(text >> value)) throw std::runtime_error("expected " + std::to_string(count) + " numbers");
    return values;
}

struct Status {
    std::optional<int64_t> stamp;  // ns, picture the objects were measured in
    std::vector<Measured> objects;
};

Status parseStatus(const std::string &text) {
    const YAML::Node data = YAML::Load(text);
    if (!data["stamp_ns"]) return {};
    Status status{data["stamp_ns"].as<int64_t>(), {}};
    for (const auto &entry : data["objects"]) {
        const auto position = numbers<3>(entry["xyz_mm"]), size = numbers<3>(entry["size_mm"]);
        const auto box = numbers<4>(entry["box_px"]);
        status.objects.push_back({entry["id"].as<int64_t>(), cv::Rect(box[0], box[1], box[2], box[3]),
                                  position[0] / 1000, position[1] / 1000, size[2] / 1000});
    }
    return status;
}

Json describe(const Track &track, const std::string &camera) {
    std::vector<cv::Point> points, corners;
    for (const auto &point : track.outline) points.emplace_back(int(point.x), int(point.y));
    cv::approxPolyDP(points, corners, 1.5, true);
    Json outline = Json::array();
    for (const auto &corner : corners) outline.push_back({corner.x, corner.y});
    auto number = [](double value) { return rounded(value, 1e4); };
    return {{"id", track.id}, {"camera", camera}, {"match", track.match ? Json(*track.match) : Json()},
            {"name", track.name}, {"conf", number(track.confidence)}, {"x", number(track.x)}, {"y", number(track.y)},
            {"z", number(track.height)}, {"yaw", number(track.yaw)}, {"length", number(track.length)},
            {"width", number(track.width)}, {"outline", outline}};
}
}

class ObjectClassifier : public rclcpp::Node {
public:
    ObjectClassifier() : Node("object_classifier"),
        model_(declare_parameter("model", "")), device_(declare_parameter("device", "0")), detector_(model_, device_) {
        detector_.detect({cv::Mat(crop_size, crop_size, CV_8UC3, cv::Scalar::all(114))}, crop_size, 0.5f);
        detector_.detect({cv::Mat(search_size, search_size, CV_8UC3, cv::Scalar::all(114))}, search_size, 0.5f);

        std::vector<cv::Point2d> markers;
        const auto table = YAML::LoadFile(declare_parameter("table", ament_index_cpp::get_package_share_directory(
            "ur10_vision") + "/config/table_markers.yaml"));
        for (const auto &marker : table["fit"])
            markers.emplace_back(marker.second[0].as<double>(), marker.second[1].as<double>());
        const auto heights = std::make_shared<Heights>(typicalHeights());
        views_.push_back(std::make_unique<View>(View{{"C920", 1001, markers, heights}, "c920_optical_frame", {}, {}, 0}));
        views_.push_back(std::make_unique<View>(View{{"D435i", 2001, markers, heights}, "camera_color_optical_frame", {}, {}, 0}));

        labels_out_ = create_publisher<Text>(declare_parameter("output", "/objects/labels"), 1);
        watch(*views_[0], "/webcam/image_raw", "/webcam/camera_info", "/calibration/c920/valid");
        watch(*views_[1], "/camera/camera/color/image_raw", "/camera/camera/color/camera_info", "/calibration/d435i/valid");
        status_in_ = create_subscription<Text>("/objects/status", 1, [this](const Text &message) { onStatus(message); });
        auto remember = [this](const Transforms &message) { onTransforms(message); };
        transforms_ = create_subscription<Transforms>("/tf", 10, remember);
        static_transforms_ = create_subscription<Transforms>("/tf_static", rclcpp::QoS(10).transient_local(), remember);
        timer_ = create_wall_timer(std::chrono::duration<double>(search_period / 2), [this] { search(); });
        RCLCPP_INFO(get_logger(), "ready: %s on %s", model_.c_str(), device_.c_str());
    }

private:
    struct View {
        TableSearch table;
        std::string frame;
        Image::ConstSharedPtr picture;  // not searched yet
        CameraInfo::ConstSharedPtr info;
        double calibrated;              // s, last time the calibration was valid
        std::vector<rclcpp::SubscriptionBase::SharedPtr> inputs = {};
    };

    struct Link {
        std::string parent;
        Transform transform;
    };

    void watch(View &view, const std::string &image, const std::string &info, const std::string &valid) {
        const bool depth_camera = &view == views_[1].get();
        view.inputs = {
            create_subscription<Image>(image, depth_camera ? 2 : 1, [this, &view, depth_camera](Image::ConstSharedPtr message) {
                view.picture = message;
                if (!depth_camera) return;
                pictures_.push_back(message);
                if (pictures_.size() > kept_pictures) pictures_.pop_front();
            }),
            create_subscription<CameraInfo>(info, 1, [&view](CameraInfo::ConstSharedPtr message) { view.info = message; }),
            create_subscription<std_msgs::msg::Bool>(valid, 1, [&view](const std_msgs::msg::Bool &message) {
                view.calibrated = message.data ? seconds() : 0;
            })};
    }

    void onTransforms(const Transforms &message) {
        for (const auto &entry : message.transforms) {
            if (!entry.child_frame_id.starts_with("camera_") && !entry.child_frame_id.starts_with("c920_")) continue;
            const auto &position = entry.transform.translation;
            const auto &turn = entry.transform.rotation;
            links_[entry.child_frame_id] = {entry.header.frame_id, Transform::fromQuaternion(
                {position.x, position.y, position.z}, turn.x, turn.y, turn.z, turn.w)};
        }
    }

    std::optional<Camera> cameraOf(const View &view) const {
        Transform pose;
        std::string frame = view.frame;
        for (int step = 0; frame != "base"; ++step) {
            const auto link = links_.find(frame);
            if (link == links_.end() || step > 6) return std::nullopt;
            pose = link->second.transform * pose;
            frame = link->second.parent;
        }
        return Camera{cv::Matx33d(view.info->k.data()), view.info->d, pose};
    }

    // Looks for objects on the whole table, the cameras take turns.
    void search() {
        const double now = seconds();
        View &view = *views_[turn_];
        turn_ = 1 - turn_;
        const auto picture = std::exchange(view.picture, nullptr);
        const bool ready = view.info && now - view.calibrated < calibration_live;
        const auto camera = ready ? cameraOf(view) : std::nullopt;
        if (!picture || !camera) {
            if (ready) view.table.forget(now);
            else view.table.clear();
            return;
        }
        const auto image = cv_bridge::toCvShare(picture, "bgr8");
        const cv::Rect area = view.table.area(*camera, image->image.size());
        if (area.width < 50 || area.height < 50) return;
        auto found = detector_.detect({image->image(area).clone()}, search_size, keep_confidence)[0];
        std::erase_if(found, [](const Found &entry) { return entry.outline.size() < 5; });
        for (auto &entry : found)
            for (auto &point : entry.outline) point += cv::Point2f(area.tl());
        view.table.update(*camera, std::move(found), measured_, now);
        for (const auto &track : view.table.tracks())
            if (track.seen == now && track.match) labels_.look(*track.match, {track.name, track.confidence}, now);
    }

    // Looks at the objects the depth camera measured, unless the search has found them already.
    void lookAt(const Status &status, double now) {
        std::vector<Measured> todo;
        for (const auto &object : status.objects) {
            const bool found = std::ranges::any_of(views_, [&](const auto &view) {
                return std::ranges::any_of(view->table.tracks(), [&](const Track &track) { return track.match == object.id; });
            });
            if (!found && std::min(object.box.width, object.box.height) > 5 && labels_.due(object.id, now)) todo.push_back(object);
        }
        const auto picture = std::ranges::find_if(pictures_, [&](const auto &message) {
            return rclcpp::Time(message->header.stamp).nanoseconds() == status.stamp;
        });
        if (todo.empty() || picture == pictures_.end()) return;
        const auto image = cv_bridge::toCvShare(*picture, "bgr8");
        std::vector<Crop> crops;
        std::vector<cv::Mat> images;
        for (const auto &object : todo) {
            crops.push_back(crop(image->image, object.box));
            images.push_back(crops.back().image);
        }
        const auto found = detector_.detect(images, crop_size, crop_confidence);
        for (size_t index = 0; index < todo.size(); ++index)
            labels_.look(todo[index].id, bestName(found[index], crops[index].object), now);
    }

    void onStatus(const Text &message) {
        const double now = seconds();
        Status status;
        try {
            status = parseStatus(message.data);
        } catch (const std::exception &error) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "bad /objects/status: %s", error.what());
            return;
        }
        measured_ = status.objects;
        std::vector<int64_t> ids;
        for (const auto &object : measured_) ids.push_back(object.id);
        labels_.keep(ids, now);
        lookAt(status, now);

        Json objects = Json::array(), outlines = Json::array();
        for (int64_t id : ids) {
            const auto [name, confidence] = labels_.name(id);
            objects.push_back({{"id", id}, {"name", name ? Json(*name) : Json()}, {"conf", rounded(confidence, 100)},
                               {"looks", labels_.looks(id)}});
        }
        for (const auto &view : views_)
            for (const auto &track : view->table.confirmed()) outlines.push_back(describe(track, view->table.camera()));
        Text text;
        text.data = Json{{"stamp", status.stamp.value_or(0) * 1e-9}, {"objects", objects}, {"webcam", outlines}}.dump();
        labels_out_->publish(text);
    }

    const std::string model_, device_;
    Detector detector_;
    Labels labels_;
    std::vector<std::unique_ptr<View>> views_;
    int turn_ = 0;
    std::vector<Measured> measured_;
    std::deque<Image::ConstSharedPtr> pictures_;  // latest D435i pictures
    std::map<std::string, Link> links_;           // frame -> place in its parent

    rclcpp::Publisher<Text>::SharedPtr labels_out_;
    rclcpp::Subscription<Text>::SharedPtr status_in_;
    rclcpp::Subscription<Transforms>::SharedPtr transforms_, static_transforms_;
    rclcpp::TimerBase::SharedPtr timer_;
};
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    int result = 0;
    try {
        rclcpp::spin(std::make_shared<classifier::ObjectClassifier>());
    } catch (const std::exception &error) {
        RCLCPP_FATAL(rclcpp::get_logger("object_classifier"), "%s", error.what());
        result = 1;
    }
    rclcpp::shutdown();
    return result;
}
