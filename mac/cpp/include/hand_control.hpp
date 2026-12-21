#pragma once
#include "controller.hpp"
#include "hand_receiver.hpp"

namespace ur10 {
struct HandSettings {
    int port = 9876;
    double timeout = 0.2, confidence = 0.6, hz = 60;
    Vector3 right{-0.8660254, -0.5, 0}, up{0, 0, 0.65};
    Vector3 forward{0.175, -0.3031089, 0};
    Vector3 lower{-1.1, -0.7, 0.025}, upper{0.25, 0.85, 1.1};
    bool planar = true, depth = false, roll = false;
    double roll_speed = 1.2, dead_zone = 0.002, acceleration = 0.8;
    double speed = 0.2, closed = 0.12, open = 1.05, grip_speed = 0.12;

    static HandSettings read(const Json &config);
};

enum class HandAction { toggle, center, reset, grip, depth, roll, faster, slower };

class HandControl {
public:
    explicit HandControl(HandSettings settings);
    Controller &robot() { return robot_; }
    bool enabled() const { return enabled_; }
    bool tracking() const { return hand_ && hand_->tracking; }
    bool gripping() const { return grip_; }
    bool depth() const { return settings_.depth; }
    bool rolling() const { return settings_.roll; }
    double gain() const { return gain_; }
    const Vector3 &goal() const { return goal_; }
    double error() const { return error_; }
    const std::string &warning() const { return warning_; }

    // Anchor the next activation to measured joints, never the simulation home.
    void synchronize(const Joints &joints, double width);
    void receive(const HandInput &input);
    void action(HandAction key);
    void step(double dt);

private:
    void reset();
    void center();
    void pause();
    Vector3 limitPosition(const Vector3 &wanted);
    std::array<double, 4> orientation(double dt);
    void move(const Vector3 &position, const std::array<double, 4> &rotation, double width);

    HandSettings settings_;
    Controller robot_{0.05, true, true};
    int marker_;
    std::optional<HandSample> hand_;
    HandSample reference_;
    Vector3 origin_, goal_, velocity_ = Vector3::Zero();
    double gain_ = 1, roll_ = 0, desired_roll_ = 0, last_roll_ = 0;
    std::array<double, 4> rotation_;
    bool enabled_ = false, grip_ = true;
    double error_ = 0;
    std::string warning_;
};
}
