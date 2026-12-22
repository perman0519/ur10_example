#include "arm_ik.hpp"
#include <algorithm>

namespace {
double input[12], output[48];
}

extern "C" {
double *arm_ik_input() { return input; }
double *arm_ik_output() { return output; }
int arm_ik_solve() {
    const auto poses = ur10::armPoses(ur10::Vector3(input), ur10::Rotation(input + 3));
    for (size_t index = 0; index < poses.size(); ++index) std::copy_n(poses[index].data(), 6, output + 6 * index);
    return static_cast<int>(poses.size());
}
}
