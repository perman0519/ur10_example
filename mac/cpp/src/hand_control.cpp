#include "hand_control.hpp"
#include <algorithm>
#include <stdexcept>

namespace ur10 {
namespace {
Vector3 axis(const Json &config, const char *name) {
    const auto &a = config.at(name);
    if (!a.is_array() || a.size() != 3) throw std::invalid_argument(name);
    const Vector3 v(a.get<std::array<double, 3>>().data());
    if (!v.allFinite() || v.norm() > 10) throw std::invalid_argument(name);
    return v;
}

Vector3 limited(const Vector3 &v, double limit) {
    return v * std::min(1.0, limit / std::max(1e-12, v.norm()));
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
    s.lower = axis(config, "workspace_min");
    s.upper = axis(config, "workspace_max");
    if (std::abs(s.right.z()) > 1e-9 || s.up.head<2>().norm() > 1e-9 ||
        std::abs(s.right.dot(Vector3(0.5, -0.8660254, 0))) > 1e-6)
        throw std::invalid_argument("hand axes must stay in the viewer plane");
    s.dead_zone = config.at("dead_zone");
    s.acceleration = config.at("max_acceleration");
    s.speed = config.at("max_speed");
    s.closed = config.at("pinch_closed");
    s.open = config.at("pinch_open");
    s.grip_speed = config.at("grip_speed");
    if (!(config.at("port").is_number_unsigned() && config.at("port") <= 65535 &&
          (s.lower.array() < s.upper.array()).all() && s.dead_zone >= 0 && s.dead_zone <= 0.05 &&
          s.acceleration > 0 && s.acceleration <= 10 && s.roll_speed > 0 && s.roll_speed <= pi &&
          s.port > 0 && s.port <= 65535 && s.timeout > 0 && s.timeout <= 2 && s.confidence >= 0 &&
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
    if ((robot_.tool().array() < settings_.lower.array()).any() ||
        (robot_.tool().array() > settings_.upper.array()).any())
        throw std::invalid_argument("workspace excludes home TCP");
    pause();
    error_ = 0;
    warning_.clear();
}

void HandControl::pause() {
    enabled_ = false;
    goal_ = robot_.tool();
    robot_.snapMarker();
    mj_kinematics(&robot_.model(), &robot_.data());
}

void HandControl::center() {
    reference_ = *hand_;
    origin_ = goal_ = robot_.tool();
    velocity_.setZero();
    roll_ = desired_roll_ = 0;
    last_roll_ = reference_.roll;
    rotation_ = quaternion(robot_.toolRotation().data());
    error_ = 0;
    warning_.clear();
}

void HandControl::synchronize(const Joints &joints, double width) {
    robot_.setTarget(joints);
    robot_.setTargetWidth(width);
    robot_.apply();
    pause();
}

void HandControl::receive(const HandInput &input) {
    hand_ = input.latest;
    if (input.interrupted || !tracking()) pause();
}

void HandControl::action(HandAction key) {
    if (settings_.planar && (key == HandAction::depth || key == HandAction::roll)) return;
    switch (key) {
        case HandAction::reset: reset(); break;
        case HandAction::grip: grip_ = !grip_; break;
        case HandAction::depth:
        case HandAction::roll:
        case HandAction::faster:
        case HandAction::slower:
            if (key == HandAction::depth) settings_.depth = !settings_.depth;
            if (key == HandAction::roll) settings_.roll = !settings_.roll;
            if (key == HandAction::faster) gain_ = std::min(3.0, gain_ * 1.2);
            if (key == HandAction::slower) gain_ = std::max(0.1, gain_ / 1.2);
            if (enabled_) center();
            break;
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

Vector3 HandControl::limitPosition(const Vector3 &wanted) {
    const Vector3 bounded = wanted.cwiseMax(settings_.lower).cwiseMin(settings_.upper);
    if (bounded == wanted) return wanted;
    warning_ = "Workspace limit";
    if (!settings_.planar) return bounded;
    // Clamping X and Y separately would introduce unintended depth near a wall.
    const Vector3 delta = wanted - origin_;
    double fraction = 1;
    for (int i : {0, 1})
        if (std::abs(delta[i]) > 1e-12)
            fraction = std::min(fraction, (bounded[i] - origin_[i]) / delta[i]);
    return {origin_.x() + fraction * delta.x(), origin_.y() + fraction * delta.y(), bounded.z()};
}

std::array<double, 4> HandControl::orientation(double dt) {
    if (settings_.planar || !settings_.roll) return rotation_;
    // Unwrap successive angles before limiting travel, including at the +/-pi seam.
    const double change = std::remainder(hand_->roll - last_roll_, 2 * pi);
    last_roll_ = hand_->roll;
    if (std::abs(change) > 0.9) {
        warning_ = "Roll discontinuity";
        pause();
        return rotation_;
    }
    desired_roll_ += change;
    const double limit = settings_.roll_speed * dt;
    const double target = std::clamp(desired_roll_, -pi / 2, pi / 2);
    roll_ += std::clamp(target - roll_, -limit, limit);
    const double local[] = {std::cos(roll_ / 2), 0, 0, std::sin(roll_ / 2)};
    std::array<double, 4> result;
    mju_mulQuat(result.data(), rotation_.data(), local);
    return result;
}

void HandControl::step(double dt) {
    if (!enabled_ || !(dt > 0)) return;
    const auto &s = settings_;
    dt = std::min(dt, 1.5 / s.hz);
    warning_.clear();
    const auto rotation = orientation(dt);
    if (!enabled_) return;
    const double depth = !s.planar && s.depth ? hand_->scale / reference_.scale - 1 : 0;
    const Vector3 wanted = limitPosition(origin_ + gain_ * (
        s.right * (hand_->x - reference_.x) + s.up * (reference_.y - hand_->y) + s.forward * depth));
    if ((wanted - goal_).norm() >= s.dead_zone) goal_ = wanted;

    // Decelerate before the goal. Limit the norm even on diagonal motion and reversals.
    const Vector3 delta = goal_ - robot_.tool();
    const double braking = std::sqrt(2 * s.acceleration * delta.norm());
    const Vector3 requested = limited(10 * delta, std::min(s.speed, braking));
    velocity_ += limited(requested - velocity_, s.acceleration * dt);
    const Vector3 position = limitPosition(robot_.tool() + velocity_ * dt);
    const double width = widest_grip * std::clamp((hand_->pinch - s.closed) / (s.open - s.closed), 0.0, 1.0);
    const double old = robot_.targetWidth();
    move(position, rotation, grip_ ? old + std::clamp(width - old, -s.grip_speed * dt, s.grip_speed * dt) : old);
}

void HandControl::move(const Vector3 &position, const std::array<double, 4> &rotation, double width) {
    const Joints previous = robot_.target();
    const double old_width = robot_.targetWidth();
    auto &data = robot_.data();
    mju_copy3(data.mocap_pos + 3 * marker_, position.data());
    mju_copy4(data.mocap_quat + 4 * marker_, rotation.data());
    robot_.setTargetWidth(width);
    robot_.followMarker(1e-6, 1e-5);
    error_ = (position - robot_.tool()).norm();
    Vector3 turn;
    mju_subQuat(turn.data(), rotation.data(), quaternion(robot_.toolRotation().data()).data());
    auto problem = robot_.checkTarget();
    if (!robot_.target().allFinite() || !(error_ < 0.0001 && turn.norm() < 0.001) ||
        (robot_.target() - previous).cwiseAbs().maxCoeff() > radians(2)) problem = "IK failed";
    if (problem) {
        warning_ = *problem;
        robot_.setTarget(previous);
        robot_.setTargetWidth(old_width);
        robot_.apply();
        pause();
    } else {
        mju_copy3(data.mocap_pos + 3 * marker_, goal_.data());
        mj_kinematics(&robot_.model(), &data);
    }
}
}
