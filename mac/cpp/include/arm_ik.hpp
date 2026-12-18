#pragma once
#include "controller.hpp"

namespace ur10 {
// Joint angles of the uncalibrated UR10 for a flange pose, up to eight. Starting points for Controller::solve.
std::vector<Joints> armPoses(const Vector3 &position, const Rotation &rotation);
}
