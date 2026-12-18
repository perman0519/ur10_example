#include "gripper_model.hpp"
#include "controller.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ur10 {
namespace {
constexpr double link = 0.055, rest_angle = 0.7672;       // m, rad: outer link of a finger in models/rg2.xml
constexpr double pivot = 0.017178, fingertip = 0.0189;    // m
constexpr double pads = 0.0092;                           // m, both rubber fingertips, they are not part of the meshes
constexpr const char *joints[] = {"left_outer", "left_finger", "left_inner", "right_outer", "right_finger", "right_inner"};
}

double fingertipRise(double width) {
    return link * (std::sin(gripperAngle(0) + rest_angle) - std::sin(gripperAngle(width) + rest_angle));
}

double gripperAngle(double width) {
    const double side = ((std::clamp(width, 0.0, widest_grip) + pads) / 2 + fingertip - pivot) / link;
    return std::acos(std::min(side, 1.0)) - rest_angle;
}

void attachGripper(mjSpec &scene, const std::string &robot) {
    char error[1000] = "";
    mjSpec *gripper = mj_parseXML(MODELS_DIR "/rg2.xml", nullptr, error, sizeof(error));
    if (!gripper) throw std::runtime_error(std::string("cannot load rg2.xml: ") + error);
    mjsElement *flange = mjs_findElement(&scene, mjOBJ_SITE, (robot + "tool0").c_str());
    const bool attached = flange && mjs_attach(flange, mjs_findBody(gripper, "base")->element, (robot + "rg2_").c_str(), "");
    mj_deleteSpec(gripper);
    if (!attached) throw std::runtime_error("cannot attach the gripper to " + robot + "tool0: " + mjs_getError(&scene));
}

void addGripperSlider(mjSpec &scene, const std::string &robot) {
    mjsActuator *slider = mjs_addActuator(&scene, nullptr);
    mjs_setName(slider->element, "grip mm");
    mjs_setString(slider->target, (robot + "rg2_left_outer").c_str());
    slider->trntype = mjTRN_JOINT;
    slider->gainprm[0] = 0;
    slider->ctrllimited = mjLIMITED_TRUE;
    slider->ctrlrange[0] = 0;
    slider->ctrlrange[1] = widest_grip * 1000;
}

GripperModel::GripperModel(const mjModel &model, const std::string &robot) {
    for (size_t index = 0; index < addresses_.size(); ++index)
        addresses_[index] = model.jnt_qposadr[findId(model, mjOBJ_JOINT, robot + "rg2_" + joints[index])];
}

void GripperModel::place(mjData &data, double width) const {
    const double angle = gripperAngle(width);
    for (int address : addresses_) data.qpos[address] = angle;
}
}
