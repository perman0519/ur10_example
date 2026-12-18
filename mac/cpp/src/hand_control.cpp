#include "hand_control.hpp"
#include <algorithm>
#include <stdexcept>

namespace ur10 {
namespace {
Vector3 axis(const Json &config, const char *name) {
    const auto &a = config.at(name);
    if (!a.is_array() || a.size() != 3) throw std::invalid_argument(name);
    return Vector3(a.get<std::array<double, 3>>().data());
}
}

HandSettings HandSettings::read(const Json &config) {
    HandSettings s;
    s.port = config.at("port");
    s.timeout = config.at("timeout_ms").get<double>() / 1000;
    s.confidence = config.at("min_confidence");
    s.hz = config.at("control_hz");
    s.right = axis(config, "right");
    s.up = axis(config, "up");
    s.speed = config.at("max_speed");
    s.closed = config.at("pinch_closed");
    s.open = config.at("pinch_open");
    s.grip_speed = config.at("grip_speed");
    if (!(s.port > 0 && s.port <= 65535 && s.timeout > 0 && s.timeout <= 2 && s.confidence >= 0 &&
          s.confidence <= 1 && s.hz >= 10 && s.hz <= 240 && s.speed > 0 && s.speed <= 1 &&
          s.grip_speed > 0 && s.grip_speed <= 1 && s.closed >= 0 && s.closed < s.open && s.open <= 3))
        throw std::invalid_argument("invalid hand control settings");
    return s;
}

HandControl::HandControl(HandSettings settings) : settings_(std::move(settings)) {
    auto &model = robot_.model();
    const int body = findId(model, mjOBJ_BODY, "ik_target");
    marker_ = model.body_mocapid[body];
    model.geom_size[3 * model.body_geomadr[body]] = 0.017;
    reset();
}

void HandControl::reset() {
    robot_.setTarget(Joints{{-16, -105, 106, -91, -90, -45}} * (pi / 180));
    robot_.setTargetWidth(widest_grip);
    robot_.apply();
    if (auto problem = robot_.checkTarget()) throw std::runtime_error("unsafe home: " + *problem);
    pause();
    error_ = 0;
    warning_.clear();
}

void HandControl::pause() {
    enabled_ = false;
    goal_ = robot_.tool();
    robot_.snapMarker();
}

void HandControl::center() {
    reference_ = *hand_;
    origin_ = goal_ = robot_.tool();
    rotation_ = quaternion(robot_.toolRotation().data());
    error_ = 0;
    warning_.clear();
}

void HandControl::receive(const HandInput &input) {
    hand_ = input.latest;
    if (input.interrupted || !tracking()) pause();
}

void HandControl::action(HandAction key) {
    switch (key) {
        case HandAction::reset: reset(); break;
        case HandAction::grip: grip_ = !grip_; break;
        case HandAction::toggle:
            if (enabled_) pause();
            else if (tracking()) {
                center();
                enabled_ = true;
            }
            break;
        case HandAction::center:
            if (tracking()) center();
            break;
    }
}

void HandControl::step(double dt) {
    if (!enabled_ || !(dt > 0)) return;
    const auto &s = settings_;
    dt = std::min(dt, 1.5 / s.hz);
    goal_ = origin_ + s.right * (hand_->x - reference_.x) + s.up * (reference_.y - hand_->y);
    const Vector3 delta = goal_ - robot_.tool();
    const double width = widest_grip * std::clamp((hand_->pinch - s.closed) / (s.open - s.closed), 0.0, 1.0);
    const double old = robot_.targetWidth();
    move(robot_.tool() + delta * std::min(1.0, s.speed * dt / std::max(1e-12, delta.norm())),
         rotation_, grip_ ? old + std::clamp(width - old, -s.grip_speed * dt, s.grip_speed * dt) : old);
}

void HandControl::move(const Vector3 &position, const std::array<double, 4> &rotation, double width) {
    const Joints previous = robot_.target();
    const double old_width = robot_.targetWidth();
    auto &data = robot_.data();
    mju_copy3(data.mocap_pos + 3 * marker_, position.data());
    mju_copy4(data.mocap_quat + 4 * marker_, rotation.data());
    robot_.setTargetWidth(width);
    robot_.followMarker();
    error_ = (position - robot_.tool()).norm();
    warning_ = robot_.checkTarget().value_or("");
    if (!robot_.target().allFinite() || !(error_ < 0.0002)) warning_ = "IK failed";
    if (!warning_.empty()) {
        robot_.setTarget(previous);
        robot_.setTargetWidth(old_width);
        robot_.apply();
        pause();
    } else {
        mju_copy3(data.mocap_pos + 3 * marker_, goal_.data());
    }
}
}
