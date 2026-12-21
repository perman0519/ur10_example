#include "hand_channel.hpp"
#include "hand_control.hpp"
#include "ur10_bridge/gripper.hpp"
#include <csignal>
#include <rclcpp/rclcpp.hpp>
#include <control_msgs/msg/joint_trajectory_controller_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int64.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <ur_dashboard_msgs/msg/robot_mode.hpp>
#include <ur_dashboard_msgs/msg/safety_mode.hpp>

namespace bridge {
using namespace std::chrono_literals;
using Tcp = boost::asio::ip::tcp;
using State = control_msgs::msg::JointTrajectoryControllerState;
using TrajectoryMsg = trajectory_msgs::msg::JointTrajectory;
using Trigger = std_srvs::srv::Trigger;
using Safety = ur_dashboard_msgs::msg::SafetyMode;
using Mode = ur_dashboard_msgs::msg::RobotMode;
using Text = std_msgs::msg::String;
using Flag = std_msgs::msg::Bool;
using Pulse = std_msgs::msg::Int64;

namespace {
constexpr double period = 0.02, horizon = 0.06, deadline = 0.12;
double steady() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

ur10::HandSettings limits() {
    ur10::HandSettings s;
    s.hz = 1 / period;
    s.speed = 0.035;
    s.acceleration = 0.12;
    s.grip_speed = 0.015;
    s.lower = {-0.90, -0.55, 0.12};
    s.upper = {-0.25, 0.55, 0.85};
    return s;
}

double numeric(const Json &data, const char *key, double low, double high) {
    const auto &field = data.at(key);
    if (!field.is_number()) throw Rejected(key);
    const double value = field.get<double>();
    if (!(value >= low && value <= high)) throw Rejected(key);
    return value;
}
}

// A dedicated, mutually exclusive alternative to ur_bridge. Only normalized 2D hand
// input crosses the tunnel. All IK, collision checks and expiry decisions run here.
class HandBridge : public rclcpp::Node {
public:
    HandBridge(bool mock, bool docker, const std::string &ip)
        : Node("ur_hand_bridge"), mock_(mock), latched_(!mock),
          acceptor_(io_, {docker ? boost::asio::ip::address_v4::any() : boost::asio::ip::address_v4::loopback(),
                         ur10::HandChannel::port}), gripper_(ip, mock) {
        exclusive_.bind(resolve("127.0.0.1", 9871));
        acceptor_.non_blocking(true);
        heartbeat_ = create_publisher<Pulse>("/hand/heartbeat", 1);
        permit_ = create_subscription<Pulse>("/hand/permit", 1, [this](const Pulse &msg) {
            permit_at_ = msg.data * 1e-9;
            if (permit_at_ < 0 && control_.enabled()) halt("guard trip");
        });
        const auto durable = rclcpp::QoS(1).reliable().transient_local();
        description_ = create_subscription<Text>("/robot_description", durable, [this](const Text &msg) {
            const bool fake = msg.data.find("mock_components/GenericSystem") != std::string::npos;
            const bool real = msg.data.find("ur_robot_driver/URPositionHardwareInterface") != std::string::npos;
            matched_ = mock_ ? fake && !real : real && !fake;
            if (!matched_) halt("driver mode mismatch");
        });
        safety_ = create_subscription<Safety>("/io_and_status_controller/safety_mode", durable,
            [this](const Safety &msg) {
                safe_ = msg.mode == Safety::NORMAL || msg.mode == Safety::REDUCED;
                if (!safe_) halt("UR safety stop");
            });
        mode_ = create_subscription<Mode>("/io_and_status_controller/robot_mode", durable,
            [this](const Mode &msg) {
                running_ = msg.mode == Mode::RUNNING;
                if (!running_ && control_.enabled()) halt("robot not running");
            });
        program_ = create_subscription<Flag>("/io_and_status_controller/robot_program_running", durable,
            [this](const Flag &msg) {
                playing_ = msg.data;
                if (!playing_ && control_.enabled()) halt("External Control stopped");
            });
        feedback_ = create_subscription<State>("/scaled_joint_trajectory_controller/controller_state",
            rclcpp::SensorDataQoS().keep_last(1), [this](const State &msg) { feedback(msg); });
        trajectory_ = create_publisher<TrajectoryMsg>("/scaled_joint_trajectory_controller/joint_trajectory",
            rclcpp::QoS(1).lifespan(rclcpp::Duration::from_seconds(0.06)));
        stop_ = create_service<Trigger>("/hand/stop", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r) {
            halt("Jetson stop");
            r->success = true;
            r->message = "software latch set; check actual motion";
        });
        reset_ = create_service<Trigger>("/hand/reset", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r) {
            const auto error = fault();
            r->success = latched_ && error.empty() && stationary();
            if (r->success) {
                latched_ = false;
                ++epoch_;
                reason_ = "press Space to arm";
            }
            r->message = r->success ? reason_ : (error.empty() ? "not latched or still moving" : error);
        });
        // The camera and servo clocks are asynchronous. Consume incoming frames
        // between servo ticks so a queued replacement isn't left past expiry.
        input_timer_ = create_wall_timer(4ms, [this] { receive(); });
        timer_ = create_wall_timer(20ms, [this] { tick(); });
        RCLCPP_INFO(get_logger(), "2D hand bridge %s, TCP 9877", mock ? "MOCK" : "REAL LOCKED");
    }

    void shutdown() {
        halt("shutdown");
        heartbeat();
        // Give the independent Modbus thread time to process its stop before teardown.
        std::this_thread::sleep_for(150ms);
    }

private:
    void feedback(const State &msg) {
        const auto &p = msg.feedback;
        const double age = (now() - rclcpp::Time(msg.header.stamp)).seconds();
        if (age < -0.01 || age > 0.1 || p.positions.size() != 6 || p.velocities.size() != 6 ||
            msg.joint_names.size() != 6 || !std::equal(joint_names.begin(), joint_names.end(), msg.joint_names.begin()))
            return;
        ur10::Joints q(p.positions.data()), v(p.velocities.data());
        if (!q.allFinite() || !v.allFinite()) return;
        const double t = steady();
        if (!measured_ || t - feedback_at_ > 0.1) moving_at_ = t;
        if (!measured_ || q != *measured_) changed_at_ = t;
        measured_ = q;
        velocity_ = v.cwiseAbs().maxCoeff();
        if (velocity_ > 0.012) moving_at_ = t;
        scaling_ = msg.speed_scaling_factor;
        feedback_at_ = t - std::max(0.0, age);
    }

    bool stationary() const {
        return steady() - moving_at_ > 0.25 && !gripper_.waiting() && !gripper_.state().busy;
    }

    std::string fault() const {
        if (!matched_) return "check robot description";
        if (steady() - permit_at_ > 0.12 || permit_at_ > steady() || permit_->get_publisher_count() != 1)
            return "guard offline or tripped";
        if (!mock_ && (!safe_ || !running_ || !playing_ || !safety_->get_publisher_count() ||
                       !mode_->get_publisher_count() || !program_->get_publisher_count())) return "check UR safety / program";
        if (!measured_ || steady() - feedback_at_ > 0.1 || feedback_->get_publisher_count() != 1 ||
            !trajectory_->get_subscription_count()) return "controller feedback lost";
        if (!mock_ && steady() - changed_at_ > 0.5) return "check frozen RTDE data";
        if (!(scaling_ > 0 && scaling_ <= 1.01) || velocity_ > 0.25) return "check speed / motion";
        const auto g = gripper_.state();
        if (!g.connected || !g.problem.empty() || steady() - g.updated > 0.18 ||
            !(g.width >= 0 && g.width <= 0.101)) return "RG2 unavailable";
        return {};
    }

    void publish(const ur10::Joints &q, double seconds) {
        TrajectoryMsg msg;
        msg.joint_names.assign(joint_names.begin(), joint_names.end());
        auto &point = msg.points.emplace_back();
        point.positions.assign(q.data(), q.data() + 6);
        point.time_from_start = rclcpp::Duration::from_seconds(seconds);
        trajectory_->publish(msg);
    }

    void stop(const std::string &why) {
        if (control_.enabled()) control_.action(ur10::HandAction::toggle);
        ++epoch_;
        reason_ = why;
        if (streaming_) {
            streaming_ = false;
            gripper_.stop();
            if (measured_ && steady() - feedback_at_ < 0.1 && rclcpp::ok()) publish(*measured_, 0.02);
        }
        if (why == "paused") RCLCPP_INFO(get_logger(), "hand paused");
        else RCLCPP_WARN(get_logger(), "hand stop: %s", why.c_str());
    }

    void halt(const std::string &why) {
        latched_ = true;
        stop(why);
    }

    void command(const Json &msg, double t) {
        const std::string op = msg.at("op");
        if (op == "halt") return halt("Mac stop");
        if (op == "stop") {
            if (control_.enabled()) {
                if (msg.value("lost", false)) stop("Mac tracking lost");
                else if (msg.value("feedback_late", false)) stop("Mac feedback delayed");
                else stop("paused");
            }
            return;
        }
        if (latched_ || msg.at("mock") != mock_ || msg.at("epoch") != epoch_) {
            if (control_.enabled()) stop("session mismatch");
            return;
        }
        const double sent = numeric(msg, "tick", 0, t);
        const double age = numeric(msg, "age", 0, deadline);
        if (sent <= echoed_ || t - sent + age >= deadline) return stop("stale hand input");
        echoed_ = sent;
        const auto problem = fault();
        if (!problem.empty()) return halt(problem);
        ur10::HandSample h;
        h.tracking = true;
        h.x = numeric(msg, "x", 0, 1);
        h.y = numeric(msg, "y", 0, 1);
        h.pinch = numeric(msg, "pinch", 0, 3);
        if (!msg.at("seq").is_number_unsigned() || !msg.at("track").is_number_unsigned())
            throw Rejected("invalid frame id");
        h.seq = msg.at("seq");
        h.track = msg.at("track");
        const bool grip = msg.at("grip").get<bool>();
        const auto g = gripper_.state();
        if (!control_.enabled()) {
            if (!h.seq || h.seq <= last_.seq) return stop("need a fresh frame");
            if (op != "arm" || !stationary()) return stop("wait for standstill");
            control_.synchronize(*measured_, std::min(g.width, 0.1));
            if (const auto why = control_.robot().checkTarget()) return stop(*why);
            anchor_ = control_.robot().tool();
            if ((anchor_.array() < limits().lower.array()).any() || (anchor_.array() > limits().upper.array()).any())
                return stop("outside hand workspace");
            if (grip && std::abs(g.width - width(h.pinch)) > 0.012) return stop("match pinch to RG2 or press G");
            control_.receive({h});
            control_.action(ur10::HandAction::toggle);
            streaming_ = true;
            heartbeat();  // Announce activity before issuing even the first trajectory.
            reason_ = "following";
        } else {
            // An arm may be in flight while the client awaits the first active state.
            if ((op != "follow" && op != "arm") || grip != control_.gripping() ||
                h.track != last_.track || h.seq < last_.seq ||
                (h.seq == last_.seq && (h.x != last_.x || h.y != last_.y || h.pinch != last_.pinch)) ||
                std::hypot(h.x - last_.x, h.y - last_.y) > 0.15) return stop("hand changed");
            control_.receive({h});
        }
        if (control_.gripping() != grip) control_.action(ur10::HandAction::grip);
        if (h.seq != last_.seq) {
            expires_ = sent + deadline - age;
            last_frame_at_ = t;
            frame_age_ = age;
            echo_delay_ = t - sent;
        }
        last_ = h;
    }

    static double width(double pinch) {
        const auto s = limits();
        return 0.1 * std::clamp((pinch - s.closed) / (s.open - s.closed), 0.0, 1.0);
    }

    void step(double dt) {
        auto &robot = control_.robot();
        const auto before = robot.target();
        const auto g = gripper_.state();
        const double actual = std::min(g.width, 0.1);
        robot.setTargetWidth(actual);
        robot.setTarget(*measured_);
        robot.apply();
        if (auto why = robot.checkTarget()) return halt(*why);
        const auto tcp = robot.tool();
        if (std::abs((tcp - anchor_).dot(ur10::Vector3(0.5, -0.8660254, 0))) > 0.003)
            return halt("measured depth drift");
        robot.setTarget(before);
        robot.apply();
        control_.step(dt * std::min(1.0, scaling_));
        if (!control_.enabled()) return halt(control_.warning());
        const auto q = robot.target();
        if ((q - before).cwiseAbs().maxCoeff() > 0.15 * dt ||
            (q - *measured_).cwiseAbs().maxCoeff() > 0.012 || (robot.tool() - tcp).norm() > 0.008)
            return halt("following error");
        const double delta = width(last_.pinch) - actual;
        if (control_.gripping() && !g.busy && !gripper_.waiting() && std::abs(delta) >= 0.0015 &&
            !(g.detected && delta < 0)) {
            const double target = actual + std::clamp(delta, -0.005, 0.005);
            robot.setTargetWidth(target);
            robot.apply();
            if (auto why = robot.checkTarget()) return halt(*why);
            gripper_.move({target, 8}, expires_);
        }
        if (steady() >= expires_) return timeout();
        if (const auto problem = fault(); !problem.empty()) return halt(problem);
        publish(q, horizon);
        reason_ = control_.warning().empty() ? "following" : control_.warning();
    }

    void heartbeat() {
        Pulse pulse;
        pulse.data = static_cast<int64_t>(steady() * 1e9) * (streaming_ ? 1 : -1);
        heartbeat_->publish(pulse);
    }

    void timeout() {
        const double gap = steady() - last_frame_at_;
        stop("hand timeout");
        RCLCPP_WARN(get_logger(), "last frame: capture to Mac send %.1f ms, echo %.1f ms, no new frame %.1f ms",
                    frame_age_ * 1000, echo_delay_ * 1000, gap * 1000);
    }

    void receive() {
        try {
            if (!client_) {
                boost::system::error_code ec;
                auto socket = acceptor_.accept(ec);
                if (ec) return;
                client_.emplace(std::move(socket));
                ++epoch_;
                last_ = {};
            }
            const auto msg = client_->latest();
            const double t = steady();
            // A frame received after a lapse must never re-enable tracking.
            if (control_.enabled() && t >= expires_) timeout();
            if (msg) command(*msg, t);
        } catch (const std::exception &error) {
            if (control_.enabled()) stop(error.what());
            client_.reset();
        }
    }

    void tick() {
        const double t = steady();
        heartbeat();
        const double dt = std::min(period, t - previous_);
        if (control_.enabled() && t - previous_ > 0.08) stop("control loop delayed");
        previous_ = t;
        if (!client_) return;
        try {
            const auto problem = fault();
            if (control_.enabled()) {
                if (!problem.empty()) halt(problem);
                else if (t >= expires_) timeout();
                else step(dt);
            }
            Json state{{"tick", t}, {"mock", mock_}, {"epoch", epoch_}, {"active", control_.enabled()},
                       {"ready", !latched_ && problem.empty() && stationary()}, {"locked", latched_},
                       {"reason", problem.empty() ? reason_ : problem}, {"width", gripper_.state().width},
                       {"ik", control_.error()}};
            if (measured_) state["q"] = std::vector<double>(measured_->data(), measured_->data() + 6);
            if (control_.enabled()) state["goal"] = std::array<double, 3>{control_.goal().x(), control_.goal().y(),
                                                                         control_.goal().z()};
            client_->send(state);
        } catch (const std::exception &error) {
            if (control_.enabled()) stop(error.what());
            client_.reset();
        }
    }

    const bool mock_;
    bool streaming_ = false;
    bool latched_, matched_ = false, safe_ = false, running_ = false, playing_ = false;
    boost::asio::io_context io_;
    Tcp::acceptor acceptor_;
    std::optional<ur10::HandChannel> client_;
    Socket exclusive_{SOCK_DGRAM, 0.1};
    Gripper gripper_;
    ur10::HandControl control_{limits()};
    ur10::HandSample last_;
    std::optional<ur10::Joints> measured_;
    ur10::Vector3 anchor_;
    double permit_at_ = 0;
    rclcpp::Publisher<Pulse>::SharedPtr heartbeat_;
    rclcpp::Subscription<Pulse>::SharedPtr permit_;
    double feedback_at_ = 0, changed_at_ = 0, velocity_ = 0, scaling_ = 0, moving_at_ = steady();
    double previous_ = 0, echoed_ = 0, expires_ = 0;
    double last_frame_at_ = 0, frame_age_ = 0, echo_delay_ = 0;
    uint64_t epoch_ = 0;
    std::string reason_ = "paused";
    rclcpp::Subscription<Text>::SharedPtr description_;
    rclcpp::Subscription<Safety>::SharedPtr safety_;
    rclcpp::Subscription<Mode>::SharedPtr mode_;
    rclcpp::Subscription<Flag>::SharedPtr program_;
    rclcpp::Subscription<State>::SharedPtr feedback_;
    rclcpp::Publisher<TrajectoryMsg>::SharedPtr trajectory_;
    rclcpp::Service<Trigger>::SharedPtr stop_, reset_;
    rclcpp::TimerBase::SharedPtr input_timer_, timer_;
};
}

int main(int argc, char **argv) {
    if (argc != 2 || (std::string_view(argv[1]) != "--mock" && std::string_view(argv[1]) != "--docker-mock" &&
                      std::string_view(argv[1]) != "--real")) return 2;
    const bool mock = std::string_view(argv[1]) != "--real";
    const char *ip = std::getenv("GRIPPER_IP");
    if (!mock && (!ip || !*ip)) return 2;
    static volatile std::sig_atomic_t quitting = 0;
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    for (const auto signal : {SIGINT, SIGTERM, SIGHUP})
        std::signal(signal, [](int) { quitting = 1; });
    try {
        auto node = std::make_shared<bridge::HandBridge>(mock, std::string_view(argv[1]) == "--docker-mock",
                                                         mock ? "mock" : ip);
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node);
        try {
            while (!quitting && rclcpp::ok()) executor.spin_once(std::chrono::milliseconds(10));
        } catch (...) {
            node->shutdown();
            throw;
        }
        node->shutdown();
    } catch (const std::exception &error) {
        std::cerr << "ur_hand_bridge: " << error.what() << "\n";
        return 1;
    }
    rclcpp::shutdown();
}
