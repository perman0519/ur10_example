#pragma once
#include <array>
#include <optional>
#include <vector>
#include <opencv2/core.hpp>

namespace classifier {
using Outline = std::vector<cv::Point2f>;

// Position and direction of one frame in another.
struct Transform {
    cv::Matx33d rotation = cv::Matx33d::eye();
    cv::Vec3d position;

    static Transform fromQuaternion(const cv::Vec3d &position, double x, double y, double z, double w);
    Transform operator*(const Transform &inner) const;
};

struct Camera {
    cv::Matx33d matrix;
    std::vector<double> distortion;
    Transform pose;  // in the robot base frame

    std::vector<cv::Point2d> project(const std::vector<cv::Point3d> &points) const;
    std::vector<cv::Point2d> onPlane(const Outline &pixels, double height) const;  // base x, y of the pixels there
};

struct Footprint {
    double x, y, yaw, length, width;  // m, rad
};

double halfTurn(double angle);  // the same line in [-pi/2, pi/2)
std::optional<Footprint> footprint(const Camera &camera, const Outline &outline, double height);

// Seen from above: the rectangle around the outline on a level plane.
std::optional<Footprint> fromAbove(const Camera &camera, const Outline &outline, double level);

using Size = std::array<double, 3>;  // m, length, width, height
std::vector<cv::Point3d> boxCorners(const Footprint &place, double height);
// Place of a box of known size standing on the table, whose silhouette covers the outline best.
std::optional<Footprint> fitBox(const Camera &camera, const Outline &outline, const Size &size);
}
