#include "bridge.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <format>

using namespace std::chrono_literals;

namespace bridge {
namespace {
constexpr double frozen_after = 2.0;     // s
constexpr double state_period = 1 / 50.0;
constexpr double grip_timeout = 8.0;      // s
constexpr double slip = 0.004;            // m the fingers may close further around a held object
constexpr int slip_checks = 3;            // in a row, 50 ms apart
constexpr double max_command_age = 1.0;  // s, round trip: state message -> sender -> command

double wallTime() {
    return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

std::string environment(const char *name, const std::string &fallback) {
    const char *value = std::getenv(name);
    return value ? value : fallback;
}

Json field(const Json &command, const char *name) {
    return command.contains(name) ? command.at(name) : Json();
}

builtin_interfaces::msg::Duration duration(double seconds) {
    return rclcpp::Duration::from_seconds(seconds);
}

std::string serialize(const Json &message) {
    return message.dump(-1, ' ', false, Json::error_handler_t::replace);
}
}

Config Config::fromEnvironment() {
    return {
        .max_velocity = std::stod(environment("MAX_JOINT_VEL", "0.26")),
        .min_duration = std::stod(environment("MIN_DURATION", "2.0")),
        .path_tolerance = std::stod(environment("PATH_TOLERANCE", "0.2")),
        .require_program = environment("REQUIRE_PROGRAM", "true") != "false",
        .mock = environment("USE_MOCK", "false") == "true",
        .robot_ip = environment("ROBOT_IP", "192.168.0.100"),
        .gripper_ip = environment("GRIPPER_IP", ""),
        .udp_host = environment("UDP_HOST", "127.0.0.1"),
        .command_host = environment("CMD_BIND", "127.0.0.1"),
        .udp_port = std::stoi(environment("UDP_PORT", "9870")),
        .command_port = std::stoi(environment("CMD_PORT", "9871")),
    };
}

Bridge::Bridge(Config config)
    : Node("ur_udp_bridge"), config_(std::move(config)),
      destination_(resolve(config_.udp_host, config_.udp_port, 30)),
      output_(SOCK_DGRAM, 1.0), input_(SOCK_DGRAM, 0.5) {
    input_.bind(resolve(config_.command_host, config_.command_port));

    state_ = create_publisher<Text>("/mujoco/state", 10);
    controller_ = rclcpp_action::create_client<Follow>(
        this, "/scaled_joint_trajectory_controller/follow_joint_trajectory");
    joints_ = create_subscription<JointState>(
        "/joint_states", 10, [this](const JointState &message) { onJoints(message); });
    program_ = create_subscription<std_msgs::msg::Bool>(
        "/io_and_status_controller/robot_program_running", rclcpp::QoS(1).reliable().transient_local(),
        [this](const std_msgs::msg::Bool &message) { onProgram(message); });
    commands_ = create_subscription<Text>(
        "/mujoco/command", 10, [this](const Text &message) { onCommand(message); });
    service_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    start_program_ = create_service<Trigger>(
        "/mujoco/start_program",
        [this](const Trigger::Request::SharedPtr request, Trigger::Response::SharedPtr response) {
            onStartProgram(request, response);
        },
        rclcpp::ServicesQoS(), service_group_);
    status_timer_ = create_wall_timer(500ms, [this] {
        std::lock_guard lock(mutex_);
        sendStatus();
    });
    report_timer_ = create_wall_timer(5s, [this] { report(); });
    if (!config_.gripper_ip.empty()) {
        gripper_ = std::make_unique<Gripper>(config_.gripper_ip, config_.mock);
        grip_timer_ = create_wall_timer(50ms, [this] {
            std::lock_guard lock(mutex_);
            finishGrip();
        });
    }
    udp_thread_ = std::thread([this] { receiveUdp(); });

    RCLCPP_INFO(get_logger(), "joint_states -> udp://%s:%d | commands <- udp :%d | max %.0f deg/s, min %.1f s, "
                "require program: %s", config_.udp_host.c_str(), config_.udp_port, config_.command_port,
                degrees(config_.max_velocity), config_.min_duration, config_.require_program ? "yes" : "no");
}

Bridge::~Bridge() {
    running_ = false;
    udp_thread_.join();
}

// ---------------- robot -> host ----------------
void Bridge::onJoints(const JointState &message) {
    if (message.position.size() < message.name.size()) return;
    Joints position;
    for (size_t joint = 0; joint < joint_names.size(); ++joint) {
        const auto found = std::find_if(message.name.begin(), message.name.end(), [&](const std::string &name) {
            return name.ends_with(joint_names[joint]);
        });
        if (found == message.name.end()) return;
        position[joint] = message.position[found - message.name.begin()];
    }
    const double time = wallTime();
    Json packet{{"t", message.header.stamp.sec + message.header.stamp.nanosec * 1e-9}, {"q", position}};
    if (gripper_)
        if (const auto state = gripper_->state(); state.connected) packet["grip"] = state.width;

    std::lock_guard lock(mutex_);
    if (position != position_) changed_ = time;
    position_ = position;
    received_ = time;
    ++joint_messages_;
    output_.sendTo(serialize(packet), destination_);
    if (time - published_ >= state_period) {
        published_ = time;
        publish(packet);
    }
}

void Bridge::onProgram(const std_msgs::msg::Bool &message) {
    std::lock_guard lock(mutex_);
    if (message.data != program_running_)
        RCLCPP_INFO(get_logger(), "External Control program running: %s", message.data ? "true" : "false");
    program_running_ = message.data;
}

bool Bridge::frozen() const {
    return !config_.mock && position_ && wallTime() - changed_ > frozen_after;
}

void Bridge::publish(Json message) {
    message["now"] = wallTime();
    Text text;
    text.data = serialize(message);
    state_->publish(text);
}

Json Bridge::gripperStatus() const {
    if (!gripper_) return {};
    const auto state = gripper_->state();
    return {{"connected", state.connected}, {"busy", state.busy}, {"detected", state.detected},
            {"width", state.width}, {"problem", state.problem}};
}

void Bridge::sendStatus() {
    const Json message{{"status", {
        {"program_running", program_running_ ? Json(*program_running_) : Json()},
        {"goal", goal_state_}, {"msg", message_}, {"require_program", config_.require_program},
        {"frozen", frozen()}, {"max_joint_vel", config_.max_velocity},
        {"last_id", last_id_}, {"reply", reply_}, {"gripper", gripperStatus()}}}};
    output_.sendTo(serialize(message), destination_);
    publish(message);
}

void Bridge::report() {
    std::lock_guard lock(mutex_);
    RCLCPP_INFO(get_logger(), "joint_states %.0f Hz | goal: %s | %s%s", joint_messages_ / 5.0,
                goal_state_.c_str(), message_.c_str(), frozen() ?
                " | DATA FROZEN (robot off/brakes on, or driver lost RTDE -> ./restart_robot.sh)" : "");
    if (gripper_)
        if (const auto state = gripper_->state(); !state.problem.empty())
            RCLCPP_WARN(get_logger(), "%s", state.problem.c_str());
    joint_messages_ = 0;
}

void Bridge::inform(const std::string &text) {
    message_ = text;
    RCLCPP_INFO(get_logger(), "%s", text.c_str());
}

void Bridge::warn(const std::string &text) {
    message_ = text;
    RCLCPP_WARN(get_logger(), "%s", text.c_str());
}

void Bridge::answer(const Json &id, bool accepted, const std::string &reason) {
    reply_ = {{"id", id}, {"accepted", accepted}, {"reason", reason}};
    sendStatus();
}

void Bridge::reject(const Json &id, const std::string &reason) {
    warn("rejected: " + reason);
    answer(id, false, reason);
}

// ---------------- host -> robot ----------------
void Bridge::receiveUdp() {
    while (running_) {
        try {
            const auto packet = input_.receive();
            if (!packet) continue;
            const Json command = Json::parse(*packet);
            std::lock_guard lock(mutex_);
            execute(command);
        } catch (const std::exception &error) {
            std::lock_guard lock(mutex_);
            warn(std::string("bad packet: ") + error.what());
        }
    }
}

void Bridge::onCommand(const Text &message) {
    std::lock_guard lock(mutex_);
    try {
        const Json command = Json::parse(message.data);
        const Json id = field(command, "id");
        if (field(command, "cmd") != "stop") {
            const double age = wallTime() - command.at("seen").get<double>();
            if (!(age >= 0 && age <= max_command_age)) {
                last_id_ = id;
                return reject(id, std::format("command arrived {:.1f} s late (network)", age));
            }
        }
        execute(command);
        last_id_ = id;
        sendStatus();
    } catch (const std::exception &error) {
        warn(std::string("bad command: ") + error.what());
    }
}

void Bridge::execute(const Json &command) {
    const Json name = field(command, "cmd"), id = field(command, "id");
    try {
        if (name == "stop") stop();
        else if (name == "move") move(field(command, "q"), id);
        else if (name == "traj") play(command, id);
        else if (name == "grip") grip(command, id);
    } catch (const Rejected &error) {
        reject(id, error.what());
    }
}

void Bridge::move(const Json &target, const Json &id) {
    Point point;
    const Joints goal = parsePoint(target);
    const double distance = largestDifference(goal, readyPosition());
    const double seconds = std::max(config_.min_duration, distance / config_.max_velocity);
    point.positions.assign(goal.begin(), goal.end());
    point.velocities.assign(goal.size(), 0.0);
    point.time_from_start = duration(seconds);
    sendGoal({point}, std::format("moving: max dq {:.1f} deg over {:.1f} s (x pendant speed slider)",
                                  degrees(distance), seconds), id);
}

void Bridge::play(const Json &command, const Json &id) {
    const Trajectory trajectory = parseTrajectory(field(command, "points"), field(command, "dt"), config_.max_velocity);
    const auto grips = parseGrips(field(command, "grips"), trajectory);
    checkStart(trajectory, readyPosition());
    if (!grips.empty()) checkGripper();
    const auto velocities = trajectory.velocities();
    auto points = [&](size_t first, size_t last) {
        std::vector<Point> result(last - first + 1);
        for (size_t index = first; index <= last; ++index) {
            const auto &position = trajectory.points[index];
            const Joints velocity = index == last ? Joints{} : velocities[index];
            Point &point = result[index - first];
            point.positions.assign(position.begin(), position.end());
            point.velocities.assign(velocity.begin(), velocity.end());
            point.time_from_start = duration((index - first + 1) * trajectory.dt);
        }
        return result;
    };
    const size_t last = trajectory.points.size() - 1;
    legs_.clear();
    for (size_t index = 0; index < grips.size(); ++index)
        legs_.push_back({grips[index], points(grips[index].index, index + 1 < grips.size() ? grips[index + 1].index : last)});
    const auto text = std::format("playing trajectory: {} pts, {} grips, {:.1f} s, peak {:.1f} deg/s "
                                  "(x pendant speed slider)", trajectory.points.size(), grips.size(),
                                  trajectory.points.size() * trajectory.dt, degrees(trajectory.peak));
    sendGoal(points(0, grips.empty() ? last : grips.front().index), text, id);
}

// ---------------- gripper ----------------
void Bridge::grip(const Json &command, const Json &id) {
    const Grip grip = parseGrip(command);
    checkIdle();
    checkGripper();
    legs_.clear();
    startGrip(grip);
    answer(id, true, message_);
}

void Bridge::startGrip(const Grip &grip) {
    gripping_ = true;
    closing_ = grip.width < gripper_->state().width - 0.01;
    held_.reset();
    grip_started_ = wallTime();
    goal_state_ = "executing";
    gripper_->move(grip);
    inform(std::format("gripper to {:.0f} mm with {:.0f} N", grip.width * 1000, grip.force));
}

void Bridge::finishGrip() {
    const auto state = gripper_->state();
    if (!gripping_) {
        const bool lost = held_ && moving() && (!state.detected || state.width < *held_ - slip);
        slipping_ = lost ? slipping_ + 1 : 0;
        if (slipping_ >= slip_checks) {
            stop();
            slipping_ = 0;
            held_.reset();
            warn("STOP: the object slipped out of the gripper");
        }
        return;
    }
    if (!state.problem.empty()) return fail(state.problem);
    if (gripper_->waiting()) {
        if (wallTime() - grip_started_ > grip_timeout) {
            gripper_->stop();
            fail("the gripper did not finish");
        }
        return;
    }
    gripping_ = false;
    goal_state_ = "succeeded";
    inform(std::format("gripper at {:.0f} mm, {}", state.width * 1000, state.detected ? "object held" : "no object"));
    held_ = state.detected ? std::optional(state.width) : std::nullopt;
    if (closing_ && !legs_.empty() && !held_) return fail("nothing between the fingers");
    if (legs_.empty()) return;
    const auto points = std::move(legs_.front().points);
    legs_.pop_front();
    try {
        const Joints position = readyPosition();
        Joints start;
        std::copy_n(points.front().positions.begin(), start.size(), start.begin());
        checkStart({{start}, 0, 0}, position);
        sendGoal(points, message_, Json());
    } catch (const Rejected &error) {
        fail(error.what());
    }
}

void Bridge::fail(const std::string &reason) {
    legs_.clear();
    gripping_ = false;
    goal_state_ = "aborted";
    warn("aborted: " + reason);
}

void Bridge::checkGripper() const {
    if (!gripper_) throw Rejected("no gripper configured (GRIPPER_IP in .env)");
    if (const auto state = gripper_->state(); !state.problem.empty()) throw Rejected(state.problem);
}

void Bridge::stop() {
    legs_.clear();
    if (gripping_) {
        gripper_->stop();
        gripping_ = false;
        goal_state_ = "canceled";
        warn("STOP: gripper stopped");
    } else if (goal_state_ == "accepted") {
        cancel_requested_ = true;
        warn("STOP: goal will be canceled as soon as the controller answers");
    } else if (goal_ && goal_state_ == "executing") {
        controller_->async_cancel_goal(goal_);
        warn("STOP: goal canceled, robot holds position");
    } else {
        inform("STOP: nothing running");
    }
}

bool Bridge::moving() const {
    return goal_state_ == "accepted" || goal_state_ == "executing";
}

void Bridge::checkIdle() const {
    if (moving()) throw Rejected("previous move still running (Space = stop)");
}

Joints Bridge::readyPosition() const {
    if (!position_ || wallTime() - received_ > 0.5) throw Rejected("no fresh /joint_states");
    if (frozen()) throw Rejected("joint data frozen (brakes on, or driver lost RTDE -> restart)");
    if (config_.require_program && program_running_ != true)
        throw Rejected("External Control program is not running on the pendant");
    checkIdle();
    if (!controller_->action_server_is_ready())
        throw Rejected("trajectory controller action server not available");
    return *position_;
}

void Bridge::sendGoal(std::vector<Point> points, const std::string &text, const Json &id) {
    Follow::Goal goal;
    goal.trajectory.joint_names.assign(joint_names.begin(), joint_names.end());
    goal.trajectory.points = std::move(points);
    for (const auto &name : joint_names) {
        control_msgs::msg::JointTolerance tolerance;
        tolerance.name = name;
        tolerance.position = config_.path_tolerance;
        goal.path_tolerance.push_back(tolerance);
    }
    rclcpp_action::Client<Follow>::SendGoalOptions options;
    options.goal_response_callback = [this, id, text](const Goal::SharedPtr &accepted) {
        onGoalResponse(accepted, id, text);
    };
    options.result_callback = [this](const Goal::WrappedResult &result) { onResult(result); };
    cancel_requested_ = false;
    goal_state_ = "accepted";
    inform(text);
    controller_->async_send_goal(goal, options);
}

void Bridge::onGoalResponse(const Goal::SharedPtr &goal, const Json &id, const std::string &text) {
    std::lock_guard lock(mutex_);
    if (!goal) {
        goal_state_ = "rejected";
        legs_.clear();
        return reject(id, "the trajectory controller refused the goal");
    }
    goal_ = goal;
    goal_state_ = "executing";
    if (!id.is_null()) answer(id, true, text);
    if (cancel_requested_) stop();
}

void Bridge::onResult(const Goal::WrappedResult &result) {
    std::lock_guard lock(mutex_);
    switch (result.code) {
        case rclcpp_action::ResultCode::SUCCEEDED: goal_state_ = "succeeded"; break;
        case rclcpp_action::ResultCode::CANCELED: goal_state_ = "canceled"; break;
        case rclcpp_action::ResultCode::ABORTED: goal_state_ = "aborted"; break;
        default: goal_state_ = "unknown";
    }
    if (goal_state_ != "succeeded") legs_.clear();
    if (!legs_.empty()) return startGrip(legs_.front().grip);
    std::string text = "move " + goal_state_;
    if (result.result && !result.result->error_string.empty()) text += ": " + result.result->error_string;
    goal_state_ == "succeeded" ? inform(text) : warn(text);
}

void Bridge::onStartProgram(const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
    if (config_.mock) {
        response->success = false;
        response->message = "mock hardware: the real pendant is left alone";
    } else {
        {
            std::lock_guard lock(mutex_);
            inform("starting the pendant program ...");
        }
        std::tie(response->success, response->message) = startPendantProgram(config_.robot_ip);
    }
    std::lock_guard lock(mutex_);
    response->success ? inform(response->message) : warn(response->message);
}
}
