#pragma once
#include "ur10_bridge/checks.hpp"
#include "ur10_bridge/gripper.hpp"
#include "ur10_bridge/network.hpp"
#include <atomic>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

namespace bridge {
struct Config {
    double max_velocity;    // rad/s
    double min_duration;    // s
    double path_tolerance;  // rad behind the plan before the controller aborts
    bool require_program, mock;
    std::string robot_ip, gripper_ip, udp_host, command_host;
    int udp_port, command_port;

    static Config fromEnvironment();
};

class Bridge : public rclcpp::Node {
public:
    explicit Bridge(Config config);
    ~Bridge() override;

private:
    using Text = std_msgs::msg::String;
    using JointState = sensor_msgs::msg::JointState;
    using Trigger = std_srvs::srv::Trigger;
    using Point = trajectory_msgs::msg::JointTrajectoryPoint;
    using Follow = control_msgs::action::FollowJointTrajectory;
    using Goal = rclcpp_action::ClientGoalHandle<Follow>;

    void onJoints(const JointState &message);
    void onProgram(const std_msgs::msg::Bool &message);
    void onCommand(const Text &message);
    void onStartProgram(const Trigger::Request::SharedPtr request, Trigger::Response::SharedPtr response);
    void onGoalResponse(const Goal::SharedPtr &goal, const Json &id, const std::string &text);
    void onResult(const Goal::WrappedResult &result);
    void receiveUdp();

    void execute(const Json &command);
    void move(const Json &target, const Json &id);
    void play(const Json &command, const Json &id);
    void grip(const Json &command, const Json &id);
    void startGrip(const Grip &grip);
    void finishGrip();
    void fail(const std::string &reason);
    void stop();
    bool moving() const;
    void checkIdle() const;
    Joints readyPosition() const;
    void checkGripper() const;
    Json gripperStatus() const;
    void sendGoal(std::vector<Point> points, const std::string &text, const Json &id);

    bool frozen() const;
    void answer(const Json &id, bool accepted, const std::string &reason);
    void reject(const Json &id, const std::string &reason);
    void inform(const std::string &text);
    void warn(const std::string &text);
    void publish(Json message);
    void sendStatus();
    void report();

    struct Leg {
        Grip grip;  // done before the points
        std::vector<Point> points;
    };

    const Config config_;
    const sockaddr_in destination_;
    Socket output_, input_;

    std::mutex mutex_;  // guards everything below
    std::optional<Joints> position_;
    double received_ = 0, changed_ = 0, published_ = 0;  // s
    std::optional<bool> program_running_;
    Goal::SharedPtr goal_;
    std::string goal_state_ = "idle", message_ = "ready";
    bool cancel_requested_ = false;
    std::deque<Leg> legs_;  // rest of the trajectory
    std::optional<double> held_;  // m, opening while an object is held
    bool closing_ = false;
    int slipping_ = 0;
    bool gripping_ = false;
    double grip_started_ = 0;  // s
    Json last_id_, reply_;
    int joint_messages_ = 0;

    rclcpp::Publisher<Text>::SharedPtr state_;
    rclcpp::Subscription<JointState>::SharedPtr joints_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr program_;
    rclcpp::Subscription<Text>::SharedPtr commands_;
    rclcpp::CallbackGroup::SharedPtr service_group_;
    rclcpp::Service<Trigger>::SharedPtr start_program_;
    rclcpp_action::Client<Follow>::SharedPtr controller_;
    rclcpp::TimerBase::SharedPtr status_timer_, report_timer_, grip_timer_;
    std::unique_ptr<Gripper> gripper_;
    std::atomic<bool> running_ = true;
    std::thread udp_thread_;
};
}
