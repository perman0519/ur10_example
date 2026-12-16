#include "control_app.hpp"
#include <iostream>

int main(int count, char **arguments) {
    try {
        const auto options = ur10::parseOptions(count, arguments);
        if (!options) return 0;
        ur10::ControlApp(*options).run();
    } catch (const std::exception &error) {
        std::cerr << "mujoco_control: " << error.what() << "\n";
        return 2;
    }
}
