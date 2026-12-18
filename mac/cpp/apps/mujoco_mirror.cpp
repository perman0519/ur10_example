// Mirrors the real UR10 in MuJoCo. Read-only: nothing is ever sent to the robot.
#include "controller.hpp"
#include "robot_link.hpp"
#include "viewer.hpp"
#include <format>
#include <iostream>
#include <Eigen/Geometry>

using namespace ur10;

namespace {
constexpr const char *help = "mujoco_mirror [--demo] [--no-gripper] [--foxglove ws://127.0.0.1:8765]\n"
                             "  --demo         no robot: sine-wave motion\n"
                             "  --no-gripper   the RG2 is not mounted\n";

Joints demoPose(double time) {
    constexpr double frequencies[] = {0.5, 0.4, 0.6, 0.7, 0.8, 0.9};
    Joints joints{{0, -pi / 2, 0, -pi / 2, 0, 0}};
    for (int joint = 0; joint < 6; ++joint) joints[joint] += 0.5 * std::sin(0.3 * time * frequencies[joint]);
    return joints;
}

void print(const std::string &status, const Joints &joints, const mjData &data, int tool) {
    const double *position = data.site_xpos + 3 * tool;
    const Eigen::AngleAxisd rotation{Eigen::Matrix3d(Rotation(data.site_xmat + 9 * tool))};
    const Vector3 vector = rotation.angle() * rotation.axis();  // same convention as RX, RY, RZ on the pendant
    std::string angles;
    for (double angle : joints) angles += std::format("{:.1f} ", degrees(angle));
    std::cout << std::format("[{:>8}] q(deg)= {} flange mm=({:.1f}, {:.1f}, {:.1f})  rotvec=({:.3f}, {:.3f}, {:.3f})",
                             status, angles, position[0] * 1000, position[1] * 1000, position[2] * 1000,
                             vector.x(), vector.y(), vector.z()) << std::endl;
}

void mirror(bool demo, bool gripper, const std::string &url) {
    const auto model = loadModel("ur10_table_scene.xml", gripper ? std::vector<std::string>{"ur_"}
                                                                : std::vector<std::string>{});
    const DataPointer data(mj_makeData(model.get()));
    const int tool = findId(*model, mjOBJ_SITE, "ur_tool0");
    std::array<int, 6> addresses;
    for (int joint = 0; joint < 6; ++joint)
        addresses[joint] = model->jnt_qposadr[findId(*model, mjOBJ_JOINT, "ur_" + joint_names[joint])];
    std::optional<GripperModel> fingers;
    if (gripper) fingers.emplace(*model, "ur_");
    Viewer viewer(*model, *data);
    std::optional<RobotLink> link;
    if (!demo) link.emplace(url);

    viewer.run([&] {
        viewer.setCamera({-0.3, 0, 0.6}, 3.0, -60, -20);
        Joints joints = demoPose(0);
        const double started = wallTime();
        double received = 0, printed = 0, width = widest_grip;
        int count = 0;
        while (viewer.running()) {
            const double now = wallTime();
            if (demo) {
                joints = demoPose(now - started);
                width = widest_grip * (0.5 + 0.5 * std::cos(now - started));
            } else if (const auto update = link->poll(); update.joints) {
                joints = *update.joints;
                width = update.grip.value_or(width);
                received = now;
                ++count;
            }
            {
                const auto guard = viewer.lock();
                for (int joint = 0; joint < 6; ++joint) data->qpos[addresses[joint]] = joints[joint];
                if (fingers) fingers->place(*data, width);
                mj_forward(model.get(), data.get());
            }
            viewer.sync();
            if (now - printed > 1.0) {
                const std::string status = demo ? "demo" : now - received > 1.0 ? "NO DATA: " + link->note()
                    : std::format("{:.0f} Hz", count / (now - printed));
                print(status, joints, *data, tool);
                printed = now;
                count = 0;
            }
            viewer.pace(now);
        }
    });
}
}

int main(int count, char **arguments) {
    bool demo = false, gripper = true;
    std::string url = default_url;
    for (int index = 1; index < count; ++index) {
        const std::string name = arguments[index];
        if (name == "--demo") demo = true;
        else if (name == "--no-gripper") gripper = false;
        else if (name == "--foxglove" && index + 1 < count) url = arguments[++index];
        else {
            std::cerr << help;
            return name == "--help" ? 0 : 2;
        }
    }
    try {
        mirror(demo, gripper, url);
    } catch (const std::exception &error) {
        std::cerr << "mujoco_mirror: " << error.what() << "\n";
        return 1;
    }
}
