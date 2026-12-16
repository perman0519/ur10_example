#pragma once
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
}
