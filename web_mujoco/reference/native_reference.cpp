#include "arm_ik.hpp"
#include "pick_plan.hpp"
#include <iostream>
#include <random>

using namespace ur10;

namespace {
std::mt19937 generator(20261222);

double uniform(double low, double high) {
    return low + (high - low) * (generator() / 4294967296.0);
}

std::vector<double> list(const Joints &joints) { return {joints.data(), joints.data() + 6}; }
std::vector<double> list(const Vector3 &vector) { return {vector.data(), vector.data() + 3}; }
std::vector<double> list(const Rotation &rotation) { return {rotation.data(), rotation.data() + 9}; }

Joints randomJoints(double span) {
    Joints joints;
    for (int joint = 0; joint < 6; ++joint) joints[joint] = uniform(-span, span);
    return joints;
}

Joints workingJoints() {
    const Joints home{{radians(-20), radians(-100), radians(57), radians(-47), radians(-90), radians(-45)}};
    return home + randomJoints(0.5);
}

Joints limitedStep(const Joints &joints, const Joints &step) {
    return joints + step.cwiseMax(-0.2).cwiseMin(0.2);
}
}

int main() {
    Controller controller;
    mjModel &model = controller.model();
    for (const char *wall : {"green_wall", "white_wall"}) {
        const int geom = findId(model, mjOBJ_GEOM, wall);
        model.geom_contype[geom] = model.geom_conaffinity[geom] = 0;
    }

    Json result;
    result["mujoco"] = mj_versionString();
    for (int index = 0; index < 60; ++index) {
        const Joints joints = randomJoints(3);
        controller.placeTarget(joints);
        result["fk"].push_back({{"joints", list(joints)}, {"position", list(controller.tool())}, {"rotation", list(controller.toolRotation())}});
    }
    for (int index = 0; index < 60; ++index) {
        controller.placeTarget(index % 2 ? workingJoints() : randomJoints(3));
        const Rotation rotation = controller.toolRotation();
        const Vector3 position = controller.tool() - 0.2312 * rotation.col(2);
        Json poses = Json::array();
        for (const Joints &joints : armPoses(position, rotation)) poses.push_back(list(joints));
        result["armPoses"].push_back({{"position", list(position)}, {"rotation", list(rotation)}, {"poses", poses}});
    }
    for (int index = 0; index < 60; ++index) {
        const Joints goal = workingJoints(), seed = goal + randomJoints(0.3);
        controller.placeTarget(goal);
        Vector3 position = controller.tool();
        const Rotation rotation = controller.toolRotation();
        if (index % 6 == 5) position *= 3;
        const auto solved = controller.solve(seed, position, quaternion(rotation.data()), {60, 2e-5, 2e-4, 1e-4, limitedStep});
        result["ik"].push_back({{"seed", list(seed)}, {"position", list(position)}, {"rotation", list(rotation)},
                                {"joints", list(solved.joints)}, {"error", solved.error}});
    }
    for (int index = 0; index < 8; ++index) {
        Path path{workingJoints()};
        for (int point = 0; point < 6; ++point) path.push_back(path.back() + randomJoints(0.3));
        path.push_back(path.back());
        Json points = Json::array(), samples = Json::array();
        for (const Joints &joints : path) points.push_back(list(joints));
        for (const auto &[joints, point] : interpolate(path, plan_step)) samples.push_back({{"joints", list(joints)}, {"point", point}});
        result["interpolate"].push_back({{"step", plan_step}, {"path", points}, {"samples", samples}});
    }
    for (int index = 0; index < 400; ++index) {
        const Joints joints = index % 2 ? Joints(workingJoints() + randomJoints(0.4)) : randomJoints(3);
        const double width = uniform(0, widest_grip);
        controller.setTarget(joints);
        controller.setTargetWidth(width);
        controller.apply();
        const auto problem = controller.checkTarget();
        result["check"].push_back({{"joints", list(joints)}, {"width", width}, {"problem", problem ? Json(*problem) : Json(nullptr)}});
    }
    for (double width : {0.0, 0.01, 0.03, 0.045, 0.07, 0.09, 0.1})
        result["gripper"].push_back({{"width", width}, {"angle", gripperAngle(width)}, {"rise", fingertipRise(width)}});
    std::cout << result.dump() << "\n";
}
