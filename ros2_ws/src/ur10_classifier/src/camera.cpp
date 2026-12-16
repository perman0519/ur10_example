#include "ur10_classifier/camera.hpp"
#include <cmath>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace classifier {
Transform Transform::fromQuaternion(const cv::Vec3d &position, double x, double y, double z, double w) {
    return {{1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w),
             2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w),
             2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)}, position};
}

Transform Transform::operator*(const Transform &inner) const {
    return {rotation * inner.rotation, rotation * inner.position + position};
}

std::vector<cv::Point2d> Camera::project(const std::vector<cv::Point3d> &points) const {
    cv::Vec3d rotation;
    cv::Rodrigues(pose.rotation.t(), rotation);
    std::vector<cv::Point2d> pixels;
    cv::projectPoints(points, rotation, -(pose.rotation.t() * pose.position), matrix, distortion, pixels);
    return pixels;
}

std::vector<cv::Point2d> Camera::onPlane(const Outline &pixels, double height) const {
    std::vector<cv::Point2d> rays;
    cv::undistortPoints(std::vector<cv::Point2d>(pixels.begin(), pixels.end()), rays, matrix, distortion);
    for (auto &point : rays) {
        const cv::Vec3d ray = pose.rotation * cv::Vec3d(point.x, point.y, 1);
        const cv::Vec3d hit = pose.position + ray * ((height - pose.position[2]) / ray[2]);
        point = {hit[0], hit[1]};
    }
    return rays;
}

double halfTurn(double angle) {
    const double shifted = std::fmod(angle + CV_PI/2, CV_PI);
    return (shifted < 0 ? shifted + CV_PI : shifted) - CV_PI/2;
}

// The outline also shows the sides of the object, so only the area covered both near the table and near the top counts.
std::optional<Footprint> footprint(const Camera &camera, const Outline &outline, double height) {
    auto hull = [&](double level) {
        Outline points, result;
        for (const auto &point : camera.onPlane(outline, level)) points.emplace_back(point * 1000);
        cv::convexHull(points, result);
        return result;
    };
    Outline common;
    const float area = cv::intersectConvexConvex(hull(height * 0.1), hull(height * 0.9), common);
    if (area < 100 || common.empty()) return std::nullopt;
    const cv::RotatedRect box = cv::minAreaRect(common);
    const double length = std::max(box.size.width, box.size.height), width = std::min(box.size.width, box.size.height);
    const double angle = box.size.width >= box.size.height ? box.angle : box.angle + 90;
    return Footprint{box.center.x / 1000.0, box.center.y / 1000.0, halfTurn(angle * CV_PI / 180), length / 1000, width / 1000};
}
}
