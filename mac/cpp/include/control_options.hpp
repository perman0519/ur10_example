#pragma once
#include "foxglove.hpp"
#include <array>
#include <optional>
#include <string>

namespace ur10 {
enum class Mode { manual, demo, pick, vision };

struct ControlOptions {
    Mode mode = Mode::manual;
    std::string url = default_url;
    double lowest = 0.05;  // m
    double amplitude = 15, duration = 30;  // deg, s
    std::array<double, 3> pick{-0.70, -0.16, 0.30};  // m
    double turn = -90, lift = 0.15;  // deg, m
    int cycles = 2;
    double cart_speed = 0.1, speed = 0.7;  // m/s, fraction of the joint speed limit
    bool gripper = true;
    double object = 0.05, force = 20;  // m, N
    double hover = 0.05, approach = 0.15;  // m
    std::string target = "mouse";
    bool go_back = false;
    bool into_box = false;
    double opening = 0.075;  // m, of the gripper while it is not connected
};

// Throws std::invalid_argument; nullopt: --help was printed.
std::optional<ControlOptions> parseOptions(int count, const char *const *arguments);
}
