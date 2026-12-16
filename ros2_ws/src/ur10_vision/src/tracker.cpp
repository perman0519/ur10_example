#include "ur10_vision/tracker.hpp"

namespace vision {
void Tracker::transition(std::string next, std::string message) {
    if (log && (next != state || message != reason)) log(next + " " + message);
    state = next;
    reason = message;
}

void Tracker::reset(std::string next, std::string message) {
    samples.clear();
    moved = 0;
    result = {};
    last_seen = 0;
    transition(next, message);
}

bool Tracker::restore(const Pixels &pixels, double now, const Lens &lens, const Settings &settings) {
    for (const auto &earlier : known) {
        if (displaced(pixels, earlier, settings.restore_px) ||
            steady(pixels, earlier, settings.restore_px) < settings.min_visible) continue;
        if (++matched < settings.restore_frames) return false;
        const Result candidate = estimate(earlier, lens, settings);
        matched = 0;
        if (!candidate.failure.empty()) return false;
        samples.clear();
        moved = 0;
        result = candidate;
        last_seen = now;
        transition("CALIBRATED", "restored, camera has not moved");
        return true;
    }
    matched = 0;
    return false;
}

void Tracker::observe(const Pixels &pixels, double now, double timeout,
                      const Lens &lens, const Settings &settings) {
    bool visible = complete(pixels, settings.fit);
    if (valid()) {
        int shifted = displaced(pixels, result.observed, settings.movement_px);
        if (now - last_seen > timeout) {
            reset("RECALIBRATION_REQUIRED", "marker visibility timeout");
            return;
        }
        if (shifted >= 2) {
            if (++moved >= settings.movement_frames)
                reset("RECALIBRATION_REQUIRED", "persistent marker displacement");
            else transition("CALIBRATED", "checking displacement");
        } else if (visible && !shifted) {
            last_seen = now;
            moved = 0;
            transition("CALIBRATED");
        } else if (!shifted && steady(pixels, result.observed, settings.movement_px) >= settings.min_visible) {
            last_seen = now;
            moved = 0;
            transition("CALIBRATED", "partly occluded");
        } else {
            moved = 0;
            transition("CALIBRATED", "occluded or isolated marker shift");
        }
        return;
    }
    if (last_seen && now - last_seen > timeout)
        reset("DETECTING_MARKERS", "sample window expired");
    if (!visible && settings.validation.empty() && restore(pixels, now, lens, settings)) return;
    if (!visible || !complete(pixels, settings.validation)) {
        transition("DETECTING_MARKERS", visible ? "missing validation marker" : "missing or duplicate fit marker");
        return;
    }
    if (!samples.empty() && displaced(pixels, median(samples), settings.outlier_px)) {
        if (++moved >= settings.movement_frames)
            reset("RECALIBRATION_REQUIRED", "inconsistent observations");
        else transition("COLLECTING_SAMPLES", "pixel outlier rejected");
        return;
    }
    moved = 0;
    Result single = estimate(pixels, lens, settings);
    if (!single.failure.empty()) {
        result = single;
        transition("CALIBRATION_FAILED", single.failure);
        return;
    }
    last_seen = now;
    samples.push_back({pixels, single.pose});
    result = single;
    transition("COLLECTING_SAMPLES");
    if (samples.size() < size_t(settings.samples)) return;
    transition("CALIBRATING");
    result = calibrate(samples, lens, settings);
    transition("VALIDATING");
    if (!result.failure.empty()) {
        samples.clear();
        transition("CALIBRATION_FAILED", result.failure);
    } else {
        known.insert(known.begin(), result.observed);
        if (known.size() > 10) known.pop_back();
        transition("CALIBRATED");
    }
}
}
