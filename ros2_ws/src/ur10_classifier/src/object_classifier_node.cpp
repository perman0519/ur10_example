// YOLO on both cameras: /objects/status, D435i and C920 pictures -> /objects/labels
//
// D435i: a crop around each object measured with depth says what it is, so a depth glitch on the bare table does not
// become a "mouse". Both cameras: the table area is searched on its own, whatever the depth says; the outline gives
// position, size and yaw on the table.
//
// /objects/labels (std_msgs/String, JSON):
//   {"stamp": s,
//    "objects": [{"id": 79, "name": "mouse" or null, "conf": 0.9, "looks": 5}],
//    "webcam": [{"id": 1001, "camera": "C920" or "D435i", "match": 79 or null, "name": "mouse", "conf": 0.88,
//                "x", "y", "z" (top), "yaw", "length", "width": m / rad in the robot base frame,
//                "outline": [[u, v], ...] pixels of that camera}]}
//   name is null until several looks agree, and for objects that are no known class.
//
// Wrist D435: the whole picture is searched.
//   /wrist/objects/preview/compressed  picture with the outlines
//   /wrist/objects/labels (std_msgs/String, JSON):
//     {"stamp": s, "size": [width, height],
//      "objects": [{"name": "mouse", "conf": 0.75, "box": [u, v, width, height], "center": [u, v],
//                   "x", "y", "yaw", "length", "width"}]}     m / rad in the robot base frame, only if the camera rests
//                                                             above a flat object of known size that is seen completely
//                   "depth": null or {"distance": to its surface, "height": above the table, "length", "width",
//                             "camera": [x, y, z] of its top in the colour camera, "points": pixels used,
//                             "base": [x, y, z] of its top, only while the robot reports its pose and rests}}]}   m
//   depth is measured against the table plane in the same depth picture and needs no robot. Robot motion does not use it.
#include "ur10_classifier/detector.hpp"
#include "ur10_classifier/status.hpp"
#include "ur10_classifier/wrist_depth.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <set>
#include <stdexcept>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <nlohmann/json.hpp>
#include <opencv2/imgproc.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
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
using CompressedImage = sensor_msgs::msg::CompressedImage;
using Text = std_msgs::msg::String;
using Transforms = tf2_msgs::msg::TFMessage;

constexpr int search_size = 640;         // px, network input for the table
constexpr size_t kept_pictures = 20;
constexpr double calibration_live = 1.0;  // s
constexpr auto wrist_period = 200ms;
constexpr int wrist_size = 320;          // px, network input: the model knows objects as small as the fixed cameras see them
constexpr double straight_down = 0.9;    // cosine
constexpr double still = 0.0005, rest = 0.6;  // m and s: the wrist has not moved more for this long
constexpr double flat_height = 0.06;     // m, objects below this are located from above
constexpr double same_shape = 0.20;      // relative difference to the known length and width
constexpr int picture_border = 4;        // px
constexpr size_t kept_depths = 6;
constexpr size_t kept_wrist_pictures = 3;
constexpr double depth_skew = 0.02;      // s between the colour and the depth picture
constexpr double flange_live = 0.5;      // s

double seconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

double rounded(double value, double steps) {
    return std::nearbyint(value * steps) / steps;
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

cv::Point2f middleOf(const Found &found) {
    const cv::Moments moments = cv::moments(found.body);
    if (moments.m00 <= 0) return (found.box.tl() + found.box.br()) / 2;
    return {float(moments.m10 / moments.m00), float(moments.m01 / moments.m00)};
}

Json describe(const Found &found) {
    auto pixel = [](float value) { return int(std::lround(value)); };
    const cv::Point2f middle = middleOf(found);
    return {{"name", found.name}, {"conf", rounded(found.confidence, 100)},
            {"box", {pixel(found.box.x), pixel(found.box.y), pixel(found.box.width), pixel(found.box.height)}},
            {"center", {pixel(middle.x), pixel(middle.y)}}};
}

void label(cv::Mat &image, const std::string &text, cv::Point place, const cv::Scalar &color) {
    int base = 0;
    const cv::Size size = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, 0.6, 1, &base);
    place.x = std::clamp(place.x, 0, std::max(image.cols - size.width - 6, 0));
    place.y = std::clamp(place.y, size.height + 6, image.rows - base - 2);
    cv::rectangle(image, {place.x, place.y - size.height - 6}, {place.x + size.width + 6, place.y + base}, {0, 0, 0}, cv::FILLED);
    cv::putText(image, text, {place.x + 3, place.y - 3}, cv::FONT_HERSHEY_SIMPLEX, 0.6, color, 1, cv::LINE_AA);
}

void drawRectangle(cv::Mat &image, const cv::RotatedRect &box) {
    std::vector<cv::Point2f> corners(4);
    box.points(corners.data());
    const std::vector<cv::Point> pixels(corners.begin(), corners.end());
    cv::polylines(image, pixels, true, {0, 140, 255}, 2, cv::LINE_AA);
}

void draw(cv::Mat &image, const Found &found) {
    std::vector<cv::Point> outline;
    for (const auto &point : found.body) outline.emplace_back(int(point.x), int(point.y));
    const cv::Scalar green(60, 255, 60), red(0, 0, 255);
    cv::polylines(image, outline, true, green, 2, cv::LINE_AA);
    cv::drawMarker(image, middleOf(found), red, cv::MARKER_CROSS, 18, 2);
    char text[100];
    std::snprintf(text, sizeof(text), "%s %.2f", found.name.c_str(), found.confidence);
    label(image, text, {int(found.box.x), int(found.box.y) - 4}, green);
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
        sizes_ = YAML::LoadFile(declare_parameter("sizes", ament_index_cpp::get_package_share_directory(
            "ur10_vision") + "/config/object_sizes.yaml")).as<std::map<std::string, Size>>();
        const auto heights = std::make_shared<Heights>(typicalHeights());
        views_.push_back(std::make_unique<View>(View{{"C920", 1001, markers, heights, sizes_}, "c920_optical_frame", {}, {}, 0}));
        views_.push_back(std::make_unique<View>(View{{"D435i", 2001, markers, heights, sizes_}, "camera_color_optical_frame", {}, {}, 0}));

        labels_out_ = create_publisher<Text>(declare_parameter("output", "/objects/labels"), 1);
        watch(*views_[0], "/webcam/image_raw", "/webcam/camera_info", "/calibration/c920/valid");
        watch(*views_[1], "/camera/camera/color/image_raw", "/camera/camera/color/camera_info", "/calibration/d435i/valid");
        wrist_confidence_ = declare_parameter("wrist_confidence", 0.6);
        wrist_drop_ = declare_parameter("wrist_camera_drop_m", 0.08);
        const auto finger = declare_parameter("wrist_finger_px", std::vector<int64_t>{});
        if (!finger.empty() && finger.size() != 4) throw std::invalid_argument("wrist_finger_px: x, y, width, height expected");
        if (!finger.empty()) wrist_finger_ = cv::Rect2f(finger[0], finger[1], finger[2], finger[3]);
        wrist_preview_ = create_publisher<CompressedImage>("/wrist/objects/preview/compressed", 1);
        wrist_labels_ = create_publisher<Text>("/wrist/objects/labels", 1);
        wrist_in_ = create_subscription<Image>(declare_parameter("wrist_image", "/wrist/d435/color/image_raw"), kept_wrist_pictures,
                                               [this](Image::ConstSharedPtr message) {
                                                   wrist_pictures_.push_back(message);
                                                   if (wrist_pictures_.size() > kept_wrist_pictures) wrist_pictures_.pop_front();
                                               });
        const auto mount = YAML::LoadFile(declare_parameter("wrist_camera", ament_index_cpp::get_package_share_directory(
            "ur10_vision") + "/config/wrist_camera.yaml"));
        const auto place = mount["position"].as<std::array<double, 3>>();
        const auto turn = mount["quaternion"].as<std::array<double, 4>>();
        wrist_mount_ = Transform::fromQuaternion({place[0], place[1], place[2]}, turn[0], turn[1], turn[2], turn[3]);
        table_ = {mount["table"]["height"].as<double>(), mount["table"]["slope_x"].as<double>(), mount["table"]["slope_y"].as<double>()};
        flange_in_ = create_subscription<geometry_msgs::msg::PoseStamped>("/tcp_pose_broadcaster/pose", rclcpp::SensorDataQoS(),
            [this](const geometry_msgs::msg::PoseStamped &message) { onFlange(message); });
        wrist_info_in_ = create_subscription<CameraInfo>(declare_parameter("wrist_info", "/wrist/d435/color/camera_info"), 1,
                                                         [this](CameraInfo::ConstSharedPtr message) { wrist_info_ = message; });
        wrist_depth_in_ = create_subscription<Image>(declare_parameter("wrist_depth", "/wrist/d435/aligned_depth_to_color/image_raw"), kept_depths,
            [this](Image::ConstSharedPtr message) {
                wrist_depths_.push_back(message);
                if (wrist_depths_.size() > kept_depths) wrist_depths_.pop_front();
            });
        wrist_timer_ = create_wall_timer(wrist_period, [this] { searchWrist(); });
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

    void onFlange(const geometry_msgs::msg::PoseStamped &message) {
        const auto &p = message.pose.position;
        const auto &q = message.pose.orientation;
        const Transform pose = Transform::fromQuaternion({p.x, p.y, p.z}, q.x, q.y, q.z, q.w);
        flange_seen_ = seconds();
        if (!flange_ || cv::norm(pose.position - flange_->position) > still || cv::norm(pose.rotation, flange_->rotation) > 4 * still) {
            flange_ = pose;
            flange_moved_ = seconds();
        }
    }

    std::optional<Footprint> placeFromAbove(const Found &found, const cv::Size &picture) const {
        const auto size = sizes_.find(found.name);
        if (size == sizes_.end() || size->second[2] > flat_height || !flange_ || !wrist_info_ || seconds() - flange_moved_ < rest) return std::nullopt;
        const cv::Rect box = cv::boundingRect(found.body);
        if (box.x < picture_border || box.y < picture_border || box.br().x > picture.width - picture_border ||
            box.br().y > picture.height - picture_border) return std::nullopt;
        const Camera camera{cv::Matx33d(wrist_info_->k.data()), wrist_info_->d, *flange_ * wrist_mount_};
        if (camera.pose.rotation(2, 2) > -straight_down) return std::nullopt;
        const double table = table_[0] + table_[1] * (camera.pose.position[0] + 0.4) + table_[2] * camera.pose.position[1];
        const auto place = fromAbove(camera, found.body, table + size->second[2] / 2);
        if (!place || std::abs(place->length / size->second[0] - 1) > same_shape ||
            std::abs(place->width / size->second[1] - 1) > same_shape) return std::nullopt;
        return place;
    }

    // Distance from the wrist camera to the table while the gripper points down.
    std::optional<double> wristDistance() const {
        Transform pose;
        std::string frame = "tool0";
        for (int step = 0; frame != "base_link"; ++step) {
            const auto link = links_.find(frame);
            if (link == links_.end() || step > 12) return std::nullopt;
            pose = link->second.transform * pose;
            frame = link->second.parent;
        }
        if (pose.rotation(2, 2) > -straight_down) return std::nullopt;
        return pose.position[2] - wrist_drop_;
    }

    bool plausible(const Found &found, const cv::Mat &depth) const {
        const auto size = sizes_.find(found.name);
        if (size == sizes_.end() || !wrist_info_) return true;
        if (const auto measured = depthOf(depth, found.body))
            return plausibleSize(found.body, size->second[1], wrist_info_->k[0], *measured);
        const auto distance = wristDistance();
        return !distance || plausibleSize(found.body, size->second[1], wrist_info_->k[0], *distance - size->second[2] / 2);
    }

    // The depth picture taken closest to the colour picture.
    cv::Mat wristDepthAt(const Image &picture) const {
        const rclcpp::Time stamp(picture.header.stamp);
        Image::ConstSharedPtr best;
        double least = depth_skew;
        for (const auto &message : wrist_depths_) {
            const double skew = std::abs((rclcpp::Time(message->header.stamp) - stamp).seconds());
            if (skew > least || message->width != picture.width || message->height != picture.height) continue;
            least = skew;
            best = message;
        }
        return best ? cv_bridge::toCvCopy(best, "16UC1")->image : cv::Mat();
    }

    Json describe(const DepthSize &size) const {
        auto number = [](double value) { return rounded(value, 1e4); };
        Json result{{"distance", number(size.distance)}, {"height", number(size.height)}, {"length", number(size.length)},
                    {"width", number(size.width)}, {"camera", {number(size.top[0]), number(size.top[1]), number(size.top[2])}},
                    {"points", size.points}};
        const double now = seconds();
        if (flange_ && now - flange_seen_ < flange_live && now - flange_moved_ > rest) {
            const Transform camera = *flange_ * wrist_mount_;
            const cv::Vec3d place = camera.rotation * size.top + camera.position;
            result["base"] = {number(place[0]), number(place[1]), number(place[2])};
        }
        return result;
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
        for (auto &entry : found) {
            for (auto &point : entry.outline) point += cv::Point2f(area.tl());
            for (auto &point : entry.body) point += cv::Point2f(area.tl());
        }
        view.table.update(*camera, std::move(found), measured_, now);
        for (const auto &track : view.table.tracks())
            if (track.seen == now && track.match) labels_.look(*track.match, {track.name, track.confidence}, now);
    }

    void searchWrist() {
        const auto pictures = std::exchange(wrist_pictures_, {});
        if (pictures.empty()) return;
        auto picture = pictures.back();
        cv::Mat depth;
        for (auto candidate = pictures.rbegin(); candidate != pictures.rend() && depth.empty(); ++candidate) {
            depth = wristDepthAt(**candidate);
            if (!depth.empty()) picture = *candidate;
        }
        cv::Mat image = cv_bridge::toCvCopy(picture, "bgr8")->image;
        auto found = detector_.detect({image}, wrist_size, float(wrist_confidence_))[0];
        std::erase_if(found, [&](const Found &entry) {
            return entry.body.size() < 5 || inside(entry.box, wrist_finger_) || !plausible(entry, depth);
        });
        std::ranges::stable_sort(found, std::greater(), &Found::confidence);
        std::set<std::string> seen;
        std::erase_if(found, [&](const Found &entry) { return !seen.insert(entry.name).second; });

        std::vector<Outline> outlines;
        for (const auto &entry : found) outlines.push_back(entry.body);
        const cv::Matx33d matrix = wrist_info_ ? cv::Matx33d(wrist_info_->k.data()) : cv::Matx33d::eye();
        const auto table = wrist_info_ ? tablePlane(depth, matrix, outlines) : std::nullopt;

        Json objects = Json::array();
        std::vector<std::optional<DepthSize>> sizes;
        for (const auto &entry : found) {
            sizes.push_back(table ? measureDepth(depth, matrix, entry.body, *table) : std::nullopt);
            objects.push_back(classifier::describe(entry));
            objects.back()["depth"] = sizes.back() ? describe(*sizes.back()) : Json();
            if (const auto place = placeFromAbove(entry, image.size()))
                objects.back().update({{"x", place->x}, {"y", place->y}, {"yaw", place->yaw},
                                       {"length", place->length}, {"width", place->width}});
        }
        Text text;
        text.data = Json{{"stamp", rclcpp::Time(picture->header.stamp).seconds()}, {"size", {image.cols, image.rows}},
                         {"objects", objects}}.dump();
        wrist_labels_->publish(text);

        if (!wrist_preview_->get_subscription_count()) return;
        for (size_t index = 0; index < found.size(); ++index) {
            const Found &entry = found[index];
            draw(image, entry);
            if (const auto &size = sizes[index]) {
                char text[100];
                std::snprintf(text, sizeof(text), "H%.0f L%.0f W%.0f D%.0f mm", size->height * 1000, size->length * 1000,
                              size->width * 1000, size->distance * 1000);
                label(image, text, {int(entry.box.x), int(entry.box.br().y) + 24}, {255, 220, 60});
            }
            if (const auto size = sizes_.find(entry.name); size != sizes_.end())
                drawRectangle(image, knownRectangle(entry.body, size->second[0] / size->second[1]));
        }
        if (found.empty()) label(image, "no object", {4, 24}, {0, 200, 255});
        wrist_preview_->publish(*cv_bridge::CvImage(picture->header, "bgr8", image).toCompressedImageMsg(cv_bridge::JPG));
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
        for (const auto &object : measured_) {
            auto [name, confidence] = labels_.name(object.id);
            if (!name && object.name) {
                name = object.name;
                confidence = 1;
            }
            objects.push_back({{"id", object.id}, {"name", name ? Json(*name) : Json()}, {"conf", rounded(confidence, 100)},
                               {"looks", labels_.looks(object.id)}});
        }
        for (const auto &view : views_)
            for (const auto &track : view->table.confirmed()) {
                outlines.push_back(classifier::describe(track, view->table.camera()));
                if (const auto size = sizes_.find(track.name); size != sizes_.end())
                    outlines.back().update({{"length", size->second[0]}, {"width", size->second[1]}, {"z", size->second[2]}});
            }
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
    double wrist_confidence_ = 0.6;
    double wrist_drop_ = 0.08;                    // m, camera below the flange
    CameraInfo::ConstSharedPtr wrist_info_;
    Transform wrist_mount_;
    std::array<double, 3> table_{};               // m, slopes
    std::optional<Transform> flange_;
    double flange_moved_ = 0, flange_seen_ = 0;   // s
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr flange_in_;
    cv::Rect2f wrist_finger_;                     // px, where the gripper finger is in the wrist picture
    std::map<std::string, Size> sizes_;           // length, width, height in m
    std::deque<Image::ConstSharedPtr> wrist_pictures_, wrist_depths_;  // the pictures are not searched yet
    std::map<std::string, Link> links_;           // frame -> place in its parent

    rclcpp::Publisher<Text>::SharedPtr labels_out_;
    rclcpp::Subscription<Text>::SharedPtr status_in_;
    rclcpp::Subscription<Transforms>::SharedPtr transforms_, static_transforms_;
    rclcpp::TimerBase::SharedPtr timer_, wrist_timer_;
    rclcpp::Publisher<CompressedImage>::SharedPtr wrist_preview_;
    rclcpp::Publisher<Text>::SharedPtr wrist_labels_;
    rclcpp::Subscription<Image>::SharedPtr wrist_in_, wrist_depth_in_;
    rclcpp::Subscription<CameraInfo>::SharedPtr wrist_info_in_;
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
