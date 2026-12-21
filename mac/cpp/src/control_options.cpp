#include "control_options.hpp"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace ur10 {
namespace {
constexpr const char *help = R"(Control the real UR10 from MuJoCo.

  mujoco_control                      sliders or dragging the orange ball, Enter = send
  mujoco_control --demo [--amp 15] [--duration 30]
  mujoco_control --vision [--target mouse] [--hover 0.05] [--approach 0.15] [--go-back]
  mujoco_control --into-box [--target mouse] [--go-back]
  mujoco_control --pick [--at -0.70,-0.16,0.30] [--turn -90] [--lift 0.15] [--cycles 2] [--object 0.05]

  --into-box       Enter: measure the object with the wrist camera from above, grip it, turn it upright
                   and lower it into the object named "box"
  --opening M      how far the gripper is open while it is not connected (default 0.075)
  --force N        gripping force, 3..40 (default 20, into-box 35)
  --no-gripper     the RG2 is not mounted: no gripper model, positions are those of the flange
  --foxglove URL   use Foxglove (Mac default: ws://127.0.0.1:8765, Jetson build default: native ROS 2)
  --zmin M         lowest allowed height of the wrist (default 0.05)
  --speed F        fraction of the joint speed limit, 0.2..0.95 (default 0.7, vision 0.9, into-box 0.3)
  --zspeed V       peak speed of vertical moves, 0.01..0.5 m/s (default 0.1, vision 0.3, into-box 0.08)

--at is the point between the fingertips (middle of the object), --object its width between the fingers.
Slider "grip mm": opening of the gripper, Enter sends it when the arm is already at its target.

Keys: Enter = send the motion, Space = STOP, ` = target back to the real pose
With --vision type a number, a class name or "any" in this terminal to choose the target.
Nothing moves unless you press Enter. Keep the pendant speed slider low and the e-stop at hand.
)";

double number(const std::string &name, const std::string &text) {
    size_t used = 0;
    double value = NAN;
    try {
        value = std::stod(text, &used);
    } catch (const std::exception &) {
    }
    if (used != text.size() || !std::isfinite(value)) throw std::invalid_argument(name + ": not a number: " + text);
    return value;
}

void require(bool condition, const char *message) {
    if (!condition) throw std::invalid_argument(message);
}
}

std::optional<ControlOptions> parseOptions(int count, const char *const *arguments) {
    ControlOptions options;
    std::optional<double> speed, cart_speed, force;
    const std::vector<std::string> words(arguments + 1, arguments + count);
    for (size_t index = 0; index < words.size(); ++index) {
        std::string name = words[index];
        std::optional<std::string> attached;
        if (const size_t equals = name.find('='); equals != std::string::npos) {
            attached = name.substr(equals + 1);
            name.resize(equals);
        }
        auto text = [&] {
            if (attached) return *attached;
            if (index + 1 == words.size()) throw std::invalid_argument(name + " needs a value");
            return words[++index];
        };
        auto value = [&] { return number(name, text()); };
        auto choose = [&](Mode mode) {
            require(options.mode == Mode::manual || options.mode == mode, "use only one of --demo, --pick, --vision");
            options.mode = mode;
        };
        if (name == "--help" || name == "-h") {
            std::cout << help;
            return std::nullopt;
        }
        else if (name == "--demo") choose(Mode::demo);
        else if (name == "--pick") choose(Mode::pick);
        else if (name == "--vision") choose(Mode::vision);
        else if (name == "--into-box") {
            choose(Mode::vision);
            options.into_box = true;
        }
        else if (name == "--opening") options.opening = value();
        else if (name == "--go-back") options.go_back = true;
        else if (name == "--no-gripper") options.gripper = false;
        else if (name == "--force") force = value();
        else if (name == "--object") options.object = value();
        else if (name == "--foxglove") options.url = text();
        else if (name == "--zmin") options.lowest = value();
        else if (name == "--amp") options.amplitude = value();
        else if (name == "--duration") options.duration = value();
        else if (name == "--turn") options.turn = value();
        else if (name == "--lift") options.lift = value();
        else if (name == "--zspeed") cart_speed = value();
        else if (name == "--speed") speed = value();
        else if (name == "--hover") options.hover = value();
        else if (name == "--approach") options.approach = value();
        else if (name == "--target") options.target = text();
        else if (name == "--cycles") {
            const double cycles = value();
            require(cycles == std::floor(cycles), "--cycles must be a whole number");
            options.cycles = static_cast<int>(cycles);
        }
        else if (name == "--at") {
            const std::string at = text();
            const size_t first = at.find(','), second = at.find(',', first + 1);
            require(first != std::string::npos && second != std::string::npos,
                    "--at must be x,y,z in metres, e.g. -0.70,-0.16,0.30");
            options.pick = {number(name, at.substr(0, first)), number(name, at.substr(first + 1, second - first - 1)),
                            number(name, at.substr(second + 1))};
        }
        else throw std::invalid_argument("unknown option " + name + " (see --help)");
    }
    const bool vision = options.mode == Mode::vision;
    options.speed = speed.value_or(options.into_box ? 0.3 : vision ? 0.9 : 0.7);
    options.force = force.value_or(options.into_box ? 35 : 20);
    options.cart_speed = cart_speed.value_or(options.into_box ? 0.08 : vision ? 0.3 : 0.1);
    std::ranges::transform(options.target, options.target.begin(), [](unsigned char letter) { return std::tolower(letter); });

    require(options.speed >= 0.2 && options.speed <= 0.95 && options.cart_speed >= 0.01 && options.cart_speed <= 0.5,
            "--speed 0.2..0.95, --zspeed 0.01..0.5 m/s");
    require(options.force >= 3 && options.force <= 40, "--force 3..40 N");
    require(options.opening >= 0 && options.opening <= 0.1, "--opening 0..0.1 m");
    require(!options.into_box || options.gripper, "--into-box needs the gripper");
    require(options.object >= 0.005 && options.object <= 0.08, "--object 0.005..0.08 m");
    require(!vision || (options.hover >= 0.03 && options.approach >= 0.05 && options.approach <= 0.4),
            "--hover >= 0.03 m, --approach 0.05..0.4 m");
    require(options.mode != Mode::demo || (options.amplitude > 0 && options.amplitude <= 25 &&
                                           options.duration >= 8 && options.duration <= 120),
            "--amp must be in (0, 25] deg and --duration in [8, 120] s");
    require(options.mode != Mode::pick || (options.turn != 0 && std::abs(options.turn) <= 120 && options.lift >= 0.05 &&
                                           options.lift <= 0.6 && options.cycles >= 1 && options.cycles <= 3),
            "--turn -120..120 deg (not 0), --lift [0.05,0.6] m, --cycles 1..3");
    return options;
}
}
