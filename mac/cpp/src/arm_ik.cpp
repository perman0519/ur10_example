#include "arm_ik.hpp"
#include <cmath>
#include <Eigen/Geometry>

namespace ur10 {
namespace {
constexpr double d1 = 0.1273, a2 = -0.612, a3 = -0.5723, d4 = 0.163941, d5 = 0.1157, d6 = 0.0922;
using Pose4 = Eigen::Isometry3d;

Pose4 link(double theta, double d, double a, double alpha) {
    return Eigen::AngleAxisd(theta, Vector3::UnitZ()) * Eigen::Translation3d(a, 0, d) *
           Eigen::AngleAxisd(alpha, Vector3::UnitX());
}

double wrapped(double angle) {
    return std::remainder(angle, 2 * pi);
}
}

std::vector<Joints> armPoses(const Vector3 &position, const Rotation &rotation) {
    std::vector<Joints> result;
    Pose4 flange = Pose4::Identity();
    flange.linear() = rotation;
    flange.translation() = position;
    const Vector3 wrist = position - d6 * rotation.col(2);
    const double radius = std::hypot(wrist.x(), wrist.y());
    if (radius < d4) return result;
    for (double side : {1.0, -1.0}) {
        const double q1 = std::atan2(wrist.y(), wrist.x()) + side * std::acos(d4 / radius) + pi / 2;
        const double s1 = std::sin(q1), c1 = std::cos(q1);
        const double cosine5 = (position.x() * s1 - position.y() * c1 - d4) / d6;
        if (std::abs(cosine5) > 1) continue;
        for (double flip : {1.0, -1.0}) {
            const double q5 = flip * std::acos(cosine5), s5 = std::sin(q5);
            if (std::abs(s5) < 1e-4) continue;
            const double q6 = std::atan2((-rotation(0, 1) * s1 + rotation(1, 1) * c1) / s5,
                                         (rotation(0, 0) * s1 - rotation(1, 0) * c1) / s5);
            const Pose4 middle = link(q1, d1, 0, pi / 2).inverse() * flange *
                                 (link(q5, d5, 0, -pi / 2) * link(q6, d6, 0, 0)).inverse();
            const Vector3 elbow = middle * Vector3(0, -d4, 0);
            const double reach = elbow.head<2>().norm();
            const double cosine3 = (reach * reach - a2 * a2 - a3 * a3) / (2 * a2 * a3);
            if (std::abs(cosine3) > 1) continue;
            for (double bend : {1.0, -1.0}) {
                const double q3 = bend * std::acos(cosine3);
                const double q2 = -std::atan2(elbow.y(), -elbow.x()) + std::asin(a3 * std::sin(q3) / reach);
                const Pose4 last = (link(q2, 0, a2, 0) * link(q3, 0, a3, 0)).inverse() * middle;
                const double q4 = std::atan2(last(1, 0), last(0, 0));
                result.push_back(Joints{{wrapped(q1), wrapped(q2), wrapped(q3), wrapped(q4), wrapped(q5), wrapped(q6)}});
            }
        }
    }
    return result;
}
}
