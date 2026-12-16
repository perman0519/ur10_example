// Prints what arrives from the Jetson: robot state and detected objects. Sends nothing.
#include "object_stream.hpp"
#include "robot_link.hpp"
#include <format>
#include <iostream>

using namespace ur10;

int main(int count, char **arguments) {
    const std::string url = count > 1 ? arguments[1] : default_url;
    RobotLink link(url);
    ObjectStream stream(url);
    std::optional<Joints> joints;
    Json status;
    std::optional<std::vector<Detection>> objects;
    int messages = 0;
    for (double printed = wallTime();;) {
        auto update = link.poll();
        messages += update.joints.has_value();
        if (update.joints) joints = update.joints;
        if (update.status) status = *update.status;
        if (auto found = stream.poll()) objects = std::move(found);
        std::this_thread::sleep_for(std::chrono::milliseconds(4));
        if (wallTime() - printed < 1) continue;
        printed = wallTime();

        std::string text;
        if (joints) for (double angle : *joints) text += std::format("{:.1f} ", degrees(angle));
        else text = link.note();
        std::cout << std::format("{} Hz | {}| {}\n", messages, text, status.dump());
        if (!objects) std::cout << "  " << stream.note() << "\n";
        else for (const auto &object : *objects)
            std::cout << std::format("  #{} {} {:.2f} ({:.0f}, {:.0f}) mm, {:.0f}x{:.0f}x{:.0f}, {:.0f} deg, {} cam\n",
                                     object.id, object.name.value_or("?"), object.confidence, object.x * 1000,
                                     object.y * 1000, object.length * 1000, object.width * 1000, object.z * 1000,
                                     degrees(object.yaw), object.views);
        std::cout << std::flush;
        objects.reset();
        messages = 0;
    }
}
