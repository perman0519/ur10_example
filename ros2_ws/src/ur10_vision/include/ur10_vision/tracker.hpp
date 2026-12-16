#pragma once
#include "ur10_vision/calibration.hpp"
#include <functional>

namespace vision {
struct Tracker {
    std::string state = "WAITING_FOR_CAMERA", reason;
    std::vector<Sample> samples;
    Result result;
    int moved = 0;
    double last_seen = 0;
    std::function<void(const std::string &)> log;
    bool valid() const { return state == "CALIBRATED"; }
    void transition(std::string next, std::string message = {});
    void reset(std::string next, std::string message);
    void observe(const Pixels &pixels, double now, double timeout,
                 const Lens &lens, const Settings &settings);
};
}
