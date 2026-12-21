#include "ros_transport.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <ur10_vision/msg/tabletop_objects.hpp>
#include <unistd.h>

namespace ur10 {
namespace {
using Text = std_msgs::msg::String;
using Trigger = std_srvs::srv::Trigger;
using Transforms = tf2_msgs::msg::TFMessage;
using TabletopObjects = ur10_vision::msg::TabletopObjects;

const rclcpp::Context::SharedPtr &context() {
    static const auto instance = [] {
        auto value = std::make_shared<rclcpp::Context>();
        value->init(0, nullptr);
        return value;
    }();
    return instance;
}

rclcpp::Node::SharedPtr makeNode(const std::string &name) {
    const auto options = rclcpp::NodeOptions().context(context()).enable_rosout(false)
        .start_parameter_services(false).start_parameter_event_publisher(false);
    return std::make_shared<rclcpp::Node>(name + "_" + std::to_string(getpid()), options);
}

class RosExecutor {
public:
    explicit RosExecutor(const rclcpp::Node::SharedPtr &node) {
        executor_.add_node(node);
        thread_ = std::jthread([this](std::stop_token stop) {
            while (!stop.stop_requested()) executor_.spin_once(std::chrono::milliseconds(20));
        });
    }

private:
    rclcpp::ExecutorOptions options_ = [] {
        rclcpp::ExecutorOptions options;
        options.context = context();
        return options;
    }();
    rclcpp::executors::SingleThreadedExecutor executor_{options_};
    std::jthread thread_;
};

DetectionMessage detections(const TabletopObjects &message) {
    const auto &stamp = message.header.stamp;
    DetectionMessage result{stamp.sec * 1'000'000'000LL + stamp.nanosec, message.header.frame_id, {}};
    result.objects.reserve(message.objects.size());
    for (const auto &entry : message.objects) {
        Detection object;
        object.id = entry.id;
        object.x = entry.pose.position.x;
        object.y = entry.pose.position.y;
        object.z = entry.height_m;
        object.yaw = radians(entry.yaw_deg);
        object.length = entry.size.x;
        object.width = entry.size.y;
        object.views = entry.views;
        object.gap_mm = entry.view_gap_mm;
        object.observations = entry.observations;
        if (std::isfinite(object.x + object.y + object.z + object.yaw + object.length + object.width))
            result.objects.push_back(object);
    }
    return result;
}

CameraPositions cameraPositions(const Transforms &message) {
    CameraPositions cameras;
    for (const auto &entry : message.transforms) {
        const auto &frame = entry.child_frame_id;
        if (entry.header.frame_id != "base" || (frame != depth_camera_frame && frame != webcam_frame)) continue;
        const auto &point = entry.transform.translation;
        cameras[frame] = {point.x, point.y, point.z};
    }
    return cameras;
}
}

struct RosRobot::Impl {
    explicit Impl(State state)
        : node(makeNode("mujoco_robot")),
          commands(node->create_publisher<Text>("/mujoco/command", 10)),
          start(node->create_client<Trigger>("/mujoco/start_program")),
          states(node->create_subscription<Text>("/mujoco/state", 10,
              [state = std::move(state)](const Text &message) { state(message.data); })),
          executor(node) {}

    rclcpp::Node::SharedPtr node;
    rclcpp::Publisher<Text>::SharedPtr commands;
    rclcpp::Client<Trigger>::SharedPtr start;
    rclcpp::Subscription<Text>::SharedPtr states;
    RosExecutor executor;
};

RosRobot::RosRobot(State state) : impl_(std::make_unique<Impl>(std::move(state))) {}

RosRobot::~RosRobot() = default;

bool RosRobot::send(std::string text) {
    if (impl_->commands->get_subscription_count() == 0) return false;
    Text command;
    command.data = std::move(text);
    impl_->commands->publish(command);
    return true;
}

bool RosRobot::startReady() const {
    return impl_->start->service_is_ready();
}

int64_t RosRobot::start(StartReply reply) {
    auto request = impl_->start->async_send_request(std::make_shared<Trigger::Request>(),
        [reply = std::move(reply)](rclcpp::Client<Trigger>::SharedFuture future) {
            const auto response = future.get();
            reply(response->success, response->message);
        });
    return request.request_id;
}

void RosRobot::cancelStart(int64_t request) {
    impl_->start->remove_pending_request(request);
}

struct RosObjects::Impl {
    Impl(Objects receive, Labels label, Cameras cameras)
        : node(makeNode("mujoco_objects")),
          objects(node->create_subscription<TabletopObjects>("/objects/detections", 1,
              [receive = std::move(receive)](const TabletopObjects &message) { receive(detections(message)); })),
          labels(node->create_subscription<Text>("/objects/labels", 1,
              [label = std::move(label)](const Text &message) { label(message.data); })),
          transforms(node->create_subscription<Transforms>("/tf", rclcpp::QoS(5).best_effort(),
              [cameras](const Transforms &message) { cameras(cameraPositions(message)); })),
          static_transforms(node->create_subscription<Transforms>("/tf_static", rclcpp::QoS(10).transient_local(),
              [cameras = std::move(cameras)](const Transforms &message) { cameras(cameraPositions(message)); })),
          executor(node) {}

    rclcpp::Node::SharedPtr node;
    rclcpp::Subscription<TabletopObjects>::SharedPtr objects;
    rclcpp::Subscription<Text>::SharedPtr labels;
    rclcpp::Subscription<Transforms>::SharedPtr transforms, static_transforms;
    RosExecutor executor;
};

RosObjects::RosObjects(Objects objects, Labels labels, Cameras cameras)
    : impl_(std::make_unique<Impl>(std::move(objects), std::move(labels), std::move(cameras))) {}

RosObjects::~RosObjects() = default;
}
