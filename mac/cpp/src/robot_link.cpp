#include "robot_link.hpp"
#include "cdr.hpp"
#ifdef UR10_ROS2
#include "ros_transport.hpp"
#endif

namespace ur10 {
namespace {
constexpr const char *state_topic = "/mujoco/state";
constexpr const char *command_topic = "/mujoco/command";
constexpr const char *start_service = "/mujoco/start_program";
constexpr double stop_retry = 0.3, reply_timeout = 2.0, start_timeout = 20.0;  // s

std::optional<int64_t> identifier(const Json &object, const char *name) {
    const auto found = object.find(name);
    if (found == object.end() || !found->is_number_integer()) return std::nullopt;
    return found->get<int64_t>();
}
}

RobotLink::RobotLink(std::string url)
    : url_(std::move(url)), next_id_(static_cast<int64_t>(wallTime() * 1000)), note_("connecting to " + url_) {
#ifdef UR10_ROS2
    if (url_.empty()) {
        note_ = "waiting for /mujoco/state (run_robot.sh on the Jetson?)";
        ros_ = std::make_unique<RosRobot>([this](const std::string &text) {
            try {
                handleState(text);
            } catch (const std::exception &error) {
                std::lock_guard lock(mutex_);
                note_ = std::string("robot state: ") + error.what();
            }
        });
        return;
    }
#endif
    thread_ = std::jthread([this](std::stop_token stop) { run(stop); });
}

RobotLink::~RobotLink() {
#ifdef UR10_ROS2
    ros_.reset();
#endif
    thread_.request_stop();
    std::lock_guard lock(mutex_);
    if (socket_) socket_->cancel();
}

RobotLink::Update RobotLink::poll() {
    Update update;
    bool start_late = false;
    {
        std::lock_guard lock(mutex_);
        std::swap(update, update_);
        start_late = start_call_ && wallTime() - start_sent_ > start_timeout;
        if (start_late) {
            start_call_.reset();
#ifdef UR10_ROS2
            if (ros_start_request_) ros_->cancelStart(*std::exchange(ros_start_request_, std::nullopt));
#endif
        }
    }
    if (start_late) answers_.push("pendant program: no answer from the Jetson");

    if (stop_id_ && update.status && identifier(*update.status, "last_id").value_or(0) >= *stop_id_) stop_id_.reset();
    if (stop_id_ && wallTime() - stop_sent_ > stop_retry) {
        stop_sent_ = wallTime();
        transmit({{"cmd", "stop"}, {"id", *stop_id_}});
    }
    if (move_id_) {
        const Json reply = update.status ? update.status->value("reply", Json()) : Json();
        if (reply.is_object() && identifier(reply, "id") == move_id_) {
            move_id_.reset();
            answers_.push((reply.at("accepted").get<bool>() ? "accepted: " : "REJECTED: ") +
                          reply.at("reason").get<std::string>());
        } else if (wallTime() - move_sent_ > reply_timeout) {
            move_id_.reset();
            answers_.push("NO ANSWER from the Jetson: the robot may still move");
        }
    }
    return update;
}

RobotLink::Problem RobotLink::send(Json command) {
    const int64_t id = next_id_++;
    const bool stop = command.at("cmd") == "stop";
    std::optional<double> seen;
    {
        std::lock_guard lock(mutex_);
        seen = seen_;
    }
    if (stop) {
        stop_id_ = id;
        stop_sent_ = stop_requested_ = wallTime();
    } else if (stop_id_) {
        return "the last stop is not confirmed by the Jetson yet";
    } else if (!seen) {
        return note();
    } else if (move_id_) {
        return "the last command is not answered by the Jetson yet";
    }
    command["id"] = id;
    command["seen"] = seen ? Json(*seen) : Json();
    auto problem = transmit(command);
    if (!problem && !stop) {
        move_id_ = id;
        move_sent_ = wallTime();
    }
    return problem;
}

RobotLink::Problem RobotLink::startProgram() {
    std::lock_guard lock(mutex_);
    if (start_call_) return "the pendant program is already being started";
#ifdef UR10_ROS2
    if (ros_) {
        if (!ros_->startReady()) return std::string(start_service) + " not available (run_robot.sh on the Jetson?)";
        const auto call = static_cast<uint32_t>(next_id_++);
        ros_start_request_ = ros_->start([this, call](bool started, const std::string &text) {
            finishStart(call, started ? text + " -> press Enter again" : "pendant program NOT started: " + text);
        });
        start_call_ = call;
        start_sent_ = wallTime();
        return std::nullopt;
    }
#endif
    if (!socket_) return note_;
    if (!service_) return std::string(start_service) + " not available (run_robot.sh on the Jetson up to date?)";
    start_call_ = static_cast<uint32_t>(next_id_++);
    start_sent_ = wallTime();
    socket_->sendBinary(callTrigger(*service_, *start_call_));
    return std::nullopt;
}

bool RobotLink::waiting() const {
    return move_id_.has_value();
}

bool RobotLink::stopFailing() const {
    return stop_id_ && wallTime() - stop_requested_ > 1.0;
}

std::optional<std::string> RobotLink::answer() {
    return answers_.pop();
}

std::string RobotLink::note() const {
    std::lock_guard lock(mutex_);
    return note_;
}

RobotLink::Problem RobotLink::transmit(const Json &message) {
    std::lock_guard lock(mutex_);
#ifdef UR10_ROS2
    if (ros_) {
        if (!ros_->send(message.dump())) return std::string(command_topic) + " not available (run_robot.sh on the Jetson?)";
        return std::nullopt;
    }
#endif
    if (!socket_) return note_;
    socket_->sendBinary(publishString(1, message.dump()));
    return std::nullopt;
}

void RobotLink::finishStart(uint32_t call, const std::string &text) {
    {
        std::lock_guard lock(mutex_);
        if (start_call_ != call) return;
        start_call_.reset();
#ifdef UR10_ROS2
        ros_start_request_.reset();
#endif
    }
    answers_.push(text);
}

// ---------------- receiving thread ----------------
void RobotLink::run(std::stop_token stop) {
    while (!stop.stop_requested()) {
        try {
            receive(std::make_shared<WebSocket>(url_), stop);
        } catch (const std::exception &error) {
            std::optional<uint32_t> call;
            {
                std::lock_guard lock(mutex_);
                note_ = std::string("robot link: ") + error.what();
                socket_.reset();
                service_.reset();
                call = start_call_;
            }
            if (call) finishStart(*call, "pendant program: connection lost before the answer");
        }
        sleepUnlessStopped(stop, 1.0);
    }
}

void RobotLink::receive(const std::shared_ptr<WebSocket> &socket, std::stop_token stop) {
    const Json channel{{"id", 1}, {"topic", command_topic}, {"encoding", "cdr"}, {"schemaName", string_schema}};
    socket->sendText(Json{{"op", "advertise"}, {"channels", Json::array({channel})}}.dump());
    channel_.reset();
    subscription_ = 0;
    {
        std::lock_guard lock(mutex_);
        note_ = std::string(state_topic) + " not advertised (run_robot.sh on the Jetson?)";
        socket_ = socket;
    }
    while (!stop.stop_requested()) {
        const auto message = socket->receive();
        if (message.text) {
            handleText(*socket, message.data);
        } else if (const auto response = serviceResponse(message.data)) {
            Cdr cdr(response->cdr);
            const bool started = cdr.get<uint8_t>();
            const auto text = cdr.string();
            finishStart(response->call, started ? text + " -> press Enter again"
                                                : "pendant program NOT started: " + text);
        } else if (const auto data = topicData(message.data); data && data->subscription == subscription_) {
            handleState(Cdr(data->cdr).string());
        }
    }
}

void RobotLink::handleText(WebSocket &socket, const std::string &text) {
    const Json message = Json::parse(text);
    const std::string operation = message.at("op");
    if (operation == "serviceCallFailure")
        finishStart(message.at("callId"), "pendant program NOT started: " + message.value("message", ""));

    std::lock_guard lock(mutex_);
    if (operation == "advertise") {
        for (const auto &channel : message.at("channels")) {
            if (channel.at("topic") != state_topic || channel.at("encoding") != "cdr" ||
                channel.at("schemaName") != string_schema) continue;
            channel_ = channel.at("id").get<uint64_t>();
            socket.sendText(subscribeRequest(++subscription_, *channel_));
            note_ = std::string("waiting for ") + state_topic;
        }
    } else if (operation == "unadvertise") {
        for (const auto &id : message.at("channelIds"))
            if (channel_ == id.get<uint64_t>()) {
                channel_.reset();
                note_ = std::string(state_topic) + " stopped";
                break;
            }
    } else if (operation == "advertiseServices") {
        for (const auto &service : message.at("services"))
            if (service.at("name") == start_service) service_ = service.at("id").get<uint32_t>();
    } else if (operation == "unadvertiseServices") {
        for (const auto &id : message.at("serviceIds"))
            if (service_ == id.get<uint32_t>()) {
                service_.reset();
                break;
            }
    }
}

void RobotLink::handleState(std::string_view text) {
    const Json message = Json::parse(text);
    std::lock_guard lock(mutex_);
    seen_ = message.at("now").get<double>();
    note_ = "no new robot messages";
    if (message.contains("q")) {
        const auto values = message.at("q").get<std::array<double, 6>>();
        update_.joints = Joints(values.data());
        if (message.contains("grip")) update_.grip = message.at("grip").get<double>();
    } else if (message.contains("status")) {
        update_.status = message.at("status");
    }
}
}
