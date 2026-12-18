#include "hand_control.hpp"
#include "viewer.hpp"
#include <format>
#include <fstream>
#include <iostream>
#include <thread>
#include <GLFW/glfw3.h>

using namespace ur10;

namespace {
std::string xyz(const Vector3 &v) {
    return std::format("{:+.3f} {:+.3f} {:+.3f}", v.x(), v.y(), v.z());
}

std::vector<Panel> panels(HandControl &control, const HandInput &input, int port) {
    const auto &robot = control.robot();
    Panel status{Corner::top_left, {
        {"HAND TELEOP", "SIMULATION ONLY"},
        {control.tracking() ? "TRACKING" : "LOST", control.enabled() ? "ENABLED" : "PAUSED"},
        {"UDP", std::format("127.0.0.1:{} {}", port, input.latest ? "OK" : "TIMEOUT")},
        {"TCP m", xyz(robot.tool())},
        {"Target m", xyz(control.goal())},
        {"RG2", std::format("{:.1f} mm  {}", 1000 * robot.targetWidth(), control.gripping() ? "ON" : "HOLD")},
        {"IK error", std::format("{:.3f} mm", 1000 * control.error())},
        {"Mode", std::format("{}  {}  x{:.2f}", control.depth() ? "XYZ" : "XY",
                             control.rolling() ? "ROLL" : "FIXED", control.gain())}
    }};
    if (!control.warning().empty())
        for (const auto &line : wrap(control.warning(), 35)) status.rows.emplace_back("Warning", line);
    return {status, {Corner::bottom_left, {
        {"Space", "enable / pause    C center    R home"},
        {"G T D", "grip / roll / depth    +/- gain    Esc quit"}
    }}};
}

void run(const HandSettings &settings) {
    HandReceiver receiver(settings.port, settings.timeout, settings.confidence);
    HandControl control(settings);
    auto &robot = control.robot();
    Viewer viewer(robot.model(), robot.data(), {GLFW_KEY_SPACE, 'C', 'R', 'G', 'T', 'D', GLFW_KEY_ESCAPE,
                                               GLFW_KEY_EQUAL, GLFW_KEY_MINUS, GLFW_KEY_KP_ADD, GLFW_KEY_KP_SUBTRACT});
    viewer.run([&] {
        viewer.setCamera({-0.3, 0, 0.5}, 2.65, -60, -20);
        double previous = monotonicSeconds(), next = previous, paint = 0;
        while (viewer.running()) {
            double now;
            HandInput input;
            {
                const auto guard = viewer.lock();
                now = monotonicSeconds();
                input = receiver.poll(now);
                // The passive viewer may write joint sliders or reset data during Sync.
                robot.apply();
                control.receive(input);
                while (auto key = viewer.nextKey()) {
                    switch (*key) {
                        case GLFW_KEY_ESCAPE: return;
                        case GLFW_KEY_SPACE: control.action(HandAction::toggle); break;
                        case 'C': control.action(HandAction::center); break;
                        case 'R': control.action(HandAction::reset); break;
                        case 'G': control.action(HandAction::grip); break;
                        case 'T': control.action(HandAction::roll); break;
                        case 'D': control.action(HandAction::depth); break;
                        case GLFW_KEY_EQUAL:
                        case GLFW_KEY_KP_ADD: control.action(HandAction::faster); break;
                        case GLFW_KEY_MINUS:
                        case GLFW_KEY_KP_SUBTRACT: control.action(HandAction::slower); break;
                    }
                }
                control.step(now - previous);
                previous = now;
                if (!control.enabled()) {
                    robot.snapMarker();
                    mj_kinematics(&robot.model(), &robot.data());
                }
            }
            viewer.sync();
            if (now >= paint) {
                viewer.showPanels(panels(control, input, settings.port));
                paint = now + 0.1;
            }
            // Keep the original phase across timer overshoot, without replaying missed ticks.
            next += 1 / settings.hz;
            if (next <= now) next = now + 1 / settings.hz;
            std::this_thread::sleep_for(std::chrono::duration<double>(next - monotonicSeconds()));
        }
    });
}
}

int main() {
    try {
        run(HandSettings::read(Json::parse(std::ifstream(HAND_CONFIG))));
    } catch (const std::exception &error) {
        std::cerr << "mujoco_hand: " << error.what() << "\n";
        return 2;
    }
}
