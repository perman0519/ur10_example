#pragma once
#include <array>
#include <stdexcept>
#include <string>
#include <vector>
#include <nlohmann/json.hpp>

namespace bridge {
using Json = nlohmann::json;
using Joints = std::array<double, 6>;

inline const std::array<std::string, 6> joint_names{
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"};

struct Rejected : std::runtime_error {
    using std::runtime_error::runtime_error;
};

struct Trajectory {
    std::vector<Joints> points;
    double dt;    // s between two points
    double peak;  // rad/s, fastest joint

    std::vector<Joints> velocities() const;
};

struct Grip {
    double width, force;  // m between the fingertips, N
};

struct TimedGrip : Grip {
    size_t index;  // trajectory point at which the robot rests and the gripper moves
};

double degrees(double radians);
double largestDifference(const Joints &first, const Joints &second);
Joints parsePoint(const Json &value);
Trajectory parseTrajectory(const Json &points, const Json &dt, double max_velocity);
Grip parseGrip(const Json &value);
std::vector<TimedGrip> parseGrips(const Json &value, const Trajectory &trajectory);
void checkStart(const Trajectory &trajectory, const Joints &current);
}
