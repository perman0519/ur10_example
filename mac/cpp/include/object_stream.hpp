#pragma once
#include "common.hpp"
#include "detection.hpp"
#include "foxglove.hpp"
#include <array>
#include <map>
#include <memory>
#include <thread>

namespace ur10 {
class RosObjects;

inline constexpr const char *depth_camera_frame = "camera_link";
inline constexpr const char *webcam_frame = "c920_optical_frame";

struct Label {
    std::optional<std::string> name;
    double confidence = 0;
    int looks = 0;
};

struct Labels {
    std::map<int64_t, Label> objects;
    std::vector<Outline> outlines;
};

struct DetectionMessage {
    int64_t stamp;  // ns
    std::string frame;
    std::vector<Detection> objects;
};

using Position = std::array<double, 3>;
using CameraPositions = std::map<std::string, Position>;  // frame -> position in the robot base frame

DetectionMessage parseDetections(std::string_view cdr);
CameraPositions parseCameras(std::string_view cdr);
Labels parseLabels(const std::string &text);
std::vector<Detection> combine(std::vector<Detection> objects, const Labels &labels);

// Tabletop objects from the Jetson: /objects/detections and /objects/labels.
class ObjectStream {
public:
    explicit ObjectStream(std::string url = default_url);
    ~ObjectStream();

    std::optional<std::vector<Detection>> poll();  // objects of the newest message, if one arrived since the last call
    bool depthLive() const;
    bool labelled() const;
    std::optional<Position> camera(const std::string &frame) const;
    std::string note() const;

private:
    struct Subscriptions {
        std::optional<uint64_t> objects_channel, transforms_channel;
        std::optional<uint32_t> objects, labels, transforms;
        uint32_t last = 0;
        std::optional<double> fastest;  // s, smallest delay seen
        double cameras_updated = 0, cameras_asked = 0;
        CameraPositions cameras;
    };

    void run(std::stop_token stop);
    void receive(const std::shared_ptr<WebSocket> &socket, std::stop_token stop);
    void handleText(WebSocket &socket, Subscriptions &active, const std::string &text);
    void handleTransforms(WebSocket &socket, Subscriptions &active, std::string_view cdr);
    void handleLabels(const std::string &text);
    void handleDetections(DetectionMessage message, std::optional<double> &fastest);
    void setNote(std::string note);

    const std::string url_;
    mutable std::mutex mutex_;  // guards everything below
    std::shared_ptr<WebSocket> socket_;
    std::optional<std::vector<Detection>> objects_;
    Labels labels_;
    CameraPositions cameras_;
    double depth_received_ = 0, labels_received_ = 0;  // s
    std::string note_;
#ifdef UR10_ROS2
    std::optional<double> ros_fastest_;  // used by the ROS executor thread only
    std::unique_ptr<RosObjects> ros_;
#endif
    std::jthread thread_;
};
}
