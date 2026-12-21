#pragma once
#include "common.hpp"
#include "foxglove.hpp"
#include <memory>
#include <string>
#include <thread>

namespace ur10 {
class RosRobot;

// State and commands for the robot bridge (run_robot.sh).
// All public functions are meant for one thread; a second one inside receives.
class RobotLink {
public:
    struct Update {
        std::optional<Joints> joints;
        std::optional<double> grip;  // m, opening of the gripper
        std::optional<Json> status;
    };
    using Problem = std::optional<std::string>;  // why nothing was sent

    explicit RobotLink(std::string url = default_url);
    ~RobotLink();

    Update poll();  // what arrived since the last call; repeats an unconfirmed stop
    Problem send(Json command);
    Problem startProgram();
    bool waiting() const;      // a motion is neither accepted nor rejected yet
    bool stopFailing() const;  // a stop is not confirmed after a second
    std::optional<std::string> answer();  // next answer to a motion or startProgram()
    std::string note() const;

private:
    Problem transmit(const Json &message);
    void run(std::stop_token stop);
    void receive(const std::shared_ptr<WebSocket> &socket, std::stop_token stop);
    void handleText(WebSocket &socket, const std::string &text);
    void handleState(std::string_view text);
    void finishStart(uint32_t call, const std::string &text);

    const std::string url_;
    int64_t next_id_;
    std::optional<int64_t> stop_id_, move_id_;
    double stop_sent_ = 0, stop_requested_ = 0, move_sent_ = 0;  // s
    Mailbox<std::string> answers_;

    mutable std::mutex mutex_;  // guards everything below
    std::shared_ptr<WebSocket> socket_;
    Update update_;
    std::optional<double> seen_;  // newest Jetson time received
    std::optional<uint32_t> service_, start_call_;
    double start_sent_ = 0;
    std::string note_;

    std::optional<uint64_t> channel_;  // used by the receiving thread only
    uint32_t subscription_ = 0;
#ifdef UR10_ROS2
    std::unique_ptr<RosRobot> ros_;
    std::optional<int64_t> ros_start_request_;  // guarded by mutex_
#endif
    std::jthread thread_;
};
}
