#include "hand_control.hpp"
#include "viewer.hpp"
#include <fstream>
#include <iostream>
#include <thread>
#include <GLFW/glfw3.h>

using namespace ur10;

int main() {
    try {
        const auto settings = HandSettings::read(Json::parse(std::ifstream(HAND_CONFIG)));
        HandReceiver receiver(settings.port, settings.timeout, settings.confidence);
        HandControl control(settings);
        Viewer viewer(control.robot().model(), control.robot().data(), {GLFW_KEY_SPACE, 'C', 'R', 'G', GLFW_KEY_ESCAPE});
        viewer.run([&] {
            viewer.setCamera({-0.3, 0, 0.5}, 2.65, -60, -20);
            double previous = monotonicSeconds();
            while (viewer.running()) {
                const double now = monotonicSeconds();
                {
                    const auto guard = viewer.lock();
                    control.receive(receiver.poll(now));
                    while (auto key = viewer.nextKey()) {
                        switch (*key) {
                            case GLFW_KEY_ESCAPE: return;
                            case GLFW_KEY_SPACE: control.action(HandAction::toggle); break;
                            case 'C': control.action(HandAction::center); break;
                            case 'R': control.action(HandAction::reset); break;
                            case 'G': control.action(HandAction::grip); break;
                        }
                    }
                    control.step(now - previous);
                    previous = now;
                }
                viewer.sync();
                std::this_thread::sleep_for(std::chrono::duration<double>(now + 1 / settings.hz - monotonicSeconds()));
            }
        });
    } catch (const std::exception &error) {
        std::cerr << "mujoco_hand: " << error.what() << "\n";
        return 2;
    }
}
