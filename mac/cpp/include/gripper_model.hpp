#pragma once
#include <array>
#include <string>
#include <mujoco/mujoco.h>

namespace ur10 {
inline constexpr double widest_grip = 0.1;  // m between the standard fingertips of the RG2

double fingertipRise(double width);   // m, how much higher the fingertips are than with a closed gripper
double gripperAngle(double width);  // joint angle of all six finger joints, rad
void attachGripper(mjSpec &scene, const std::string &robot);  // models/rg2.xml at <robot>tool0, named <robot>rg2_*
void addGripperSlider(mjSpec &scene, const std::string &robot);

// The fingers of one gripper in the scene.
class GripperModel {
public:
    GripperModel(const mjModel &model, const std::string &robot);
    void place(mjData &data, double width) const;

private:
    std::array<int, 6> addresses_;
};
}
