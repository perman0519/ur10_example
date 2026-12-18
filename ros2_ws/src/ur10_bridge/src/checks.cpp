#include "ur10_bridge/checks.hpp"
#include <algorithm>
#include <cmath>
#include <format>
#include <numbers>

namespace bridge {
namespace {
constexpr double pi = std::numbers::pi;
constexpr Joints limits{2*pi, 2*pi, pi, 2*pi, 2*pi, 2*pi};
constexpr double rest_tolerance = 1e-4;  // rad
constexpr size_t max_points = 1500;
constexpr double max_seconds = 360;
constexpr double rest_velocity = 0.05;  // rad/s
constexpr double start_tolerance = pi / 180;
constexpr double max_width = 0.11, min_force = 3, max_force = 40;  // m, N
}

double degrees(double radians) {
    return radians * 180 / pi;
}

double largestDifference(const Joints &first, const Joints &second) {
    double largest = 0;
    for (size_t joint = 0; joint < first.size(); ++joint)
        largest = std::max(largest, std::abs(first[joint] - second[joint]));
    return largest;
}

Joints parsePoint(const Json &value) {
    Joints result;
    if (!value.is_array() || value.size() != result.size())
        throw Rejected("target must be 6 joint values");
    for (size_t joint = 0; joint < result.size(); ++joint) {
        if (!value[joint].is_number()) throw Rejected("non-numeric target");
        result[joint] = value[joint].get<double>();
        if (!std::isfinite(result[joint])) throw Rejected("NaN/inf in target");
    }
    for (size_t joint = 0; joint < result.size(); ++joint)
        if (std::abs(result[joint]) > limits[joint])
            throw Rejected(std::format("{} = {:.1f} deg out of range", joint_names[joint], degrees(result[joint])));
    return result;
}

Trajectory parseTrajectory(const Json &points, const Json &dt, double max_velocity) {
    if (!dt.is_number()) throw Rejected("dt missing");
    Trajectory result{{}, dt.get<double>(), 0};
    if (!(result.dt >= 0.02 && result.dt <= 0.5)) throw Rejected("dt must be 0.02..0.5 s");
    if (!points.is_array() || points.size() < 2 || points.size() > max_points)
        throw Rejected(std::format("need 2..{} points", max_points));
    if ((points.size() - 1) * result.dt > max_seconds)
        throw Rejected(std::format("longer than {:.0f} s", max_seconds));

    result.points.reserve(points.size());
    for (size_t index = 0; index < points.size(); ++index) {
        try {
            result.points.push_back(parsePoint(points[index]));
        } catch (const Rejected &error) {
            throw Rejected(std::format("point {}: {}", index, error.what()));
        }
    }
    double last = 0;
    for (size_t index = 1; index < result.points.size(); ++index) {
        last = largestDifference(result.points[index], result.points[index - 1]) / result.dt;
        result.peak = std::max(result.peak, last);
    }
    if (result.peak > max_velocity * 1.05)
        throw Rejected(std::format("{:.1f} deg/s > limit {:.1f} deg/s", degrees(result.peak), degrees(max_velocity)));
    if (last > rest_velocity) throw Rejected("must end at rest");
    return result;
}

Grip parseGrip(const Json &value) {
    if (!value.is_object() || !value.contains("width") || !value.contains("force") ||
        !value["width"].is_number() || !value["force"].is_number())
        throw Rejected("grip needs width (m) and force (N)");
    const Grip grip{value["width"].get<double>(), value["force"].get<double>()};
    if (!(grip.width >= 0 && grip.width <= max_width))
        throw Rejected(std::format("grip width must be 0..{:.0f} mm", max_width * 1000));
    if (!(grip.force >= min_force && grip.force <= max_force))
        throw Rejected(std::format("grip force must be {:.0f}..{:.0f} N", min_force, max_force));
    return grip;
}

std::vector<TimedGrip> parseGrips(const Json &value, const Trajectory &trajectory) {
    std::vector<TimedGrip> result;
    if (value.is_null()) return result;
    if (!value.is_array()) throw Rejected("grips must be a list");
    for (const Json &entry : value) {
        const Grip grip = parseGrip(entry);
        if (!entry.contains("index") || !entry["index"].is_number_unsigned()) throw Rejected("grip without an index");
        const size_t index = entry["index"].get<size_t>();
        if (index < 1 || index >= trajectory.points.size() || (!result.empty() && index <= result.back().index))
            throw Rejected(std::format("grip index {} out of order", index));
        if (largestDifference(trajectory.points[index], trajectory.points[index - 1]) > rest_tolerance)
            throw Rejected(std::format("point {}: the robot must rest while the gripper moves", index));
        result.push_back({grip, index});
    }
    return result;
}

void checkStart(const Trajectory &trajectory, const Joints &current) {
    const double offset = largestDifference(trajectory.points.front(), current);
    if (offset > start_tolerance)
        throw Rejected(std::format("starts {:.1f} deg away from current pose", degrees(offset)));
}

std::vector<Joints> Trajectory::velocities() const {
    std::vector<Joints> result(points.size(), Joints{});
    for (size_t index = 1; index + 1 < points.size(); ++index)
        for (size_t joint = 0; joint < joint_names.size(); ++joint)
            result[index][joint] = (points[index + 1][joint] - points[index - 1][joint]) / (2 * dt);
    return result;
}
}
