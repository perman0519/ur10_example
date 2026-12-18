#include "ur10_classifier/camera.hpp"
#include <cmath>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/optim.hpp>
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

std::optional<Footprint> fromAbove(const Camera &camera, const Outline &outline, double level) {
    if (outline.size() < 5) return std::nullopt;
    Outline flat;
    for (const auto &point : camera.onPlane(outline, level)) flat.emplace_back(point * 1000);
    const cv::RotatedRect box = cv::minAreaRect(flat);
    const double length = std::max(box.size.width, box.size.height), width = std::min(box.size.width, box.size.height);
    const double angle = box.size.width >= box.size.height ? box.angle : box.angle + 90;
    return Footprint{box.center.x / 1000.0, box.center.y / 1000.0, halfTurn(angle * CV_PI / 180), length / 1000, width / 1000};
}

std::vector<cv::Point3d> boxCorners(const Footprint &place, double height) {
    const double cosine = std::cos(place.yaw), sine = std::sin(place.yaw);
    std::vector<cv::Point3d> corners;
    for (double z : {0.0, height})
        for (double along : {-place.length / 2, place.length / 2})
            for (double across : {-place.width / 2, place.width / 2})
                corners.emplace_back(place.x + cosine * along - sine * across, place.y + sine * along + cosine * across, z);
    return corners;
}

namespace {
constexpr double enough_overlap = 0.7;
constexpr double metres = 0.01, radians = 0.1;  // one unit of the solver

struct Mismatch : cv::MinProblemSolver::Function {
    const Camera &camera;
    const Outline seen;
    const Size size;
    const double seen_area;

    Mismatch(const Camera &camera, const Outline &seen, const Size &size)
        : camera(camera), seen(seen), size(size), seen_area(cv::contourArea(seen)) {}

    Footprint place(const double *values) const {
        return {values[0] * metres, values[1] * metres, values[2] * radians, size[0], size[1]};
    }
    int getDims() const override { return 3; }
    double calc(const double *values) const override {
        const auto pixels = camera.project(boxCorners(place(values), size[2]));
        Outline hull, common;
        cv::convexHull(Outline(pixels.begin(), pixels.end()), hull);
        const double shared = cv::intersectConvexConvex(hull, seen, common);
        return -shared / (cv::contourArea(hull) + seen_area - shared);
    }
};
}

std::optional<Footprint> fitBox(const Camera &camera, const Outline &outline, const Size &size) {
    Outline hull;
    cv::convexHull(outline, hull);
    if (hull.size() < 3 || cv::contourArea(hull) < 50) return std::nullopt;
    cv::Point2d middle;
    for (const auto &point : camera.onPlane(hull, size[2] / 2)) middle += point * (1.0 / hull.size());
    const auto mismatch = cv::makePtr<Mismatch>(camera, hull, size);
    const bool square = std::abs(size[0] - size[1]) < 1e-3;
    const double turn = square ? CV_PI / 2 : CV_PI;
    double best = -enough_overlap;
    std::optional<Footprint> result;
    for (int start = 0; start < (square ? 3 : 6); ++start) {
        const auto solver = cv::DownhillSolver::create(mismatch, cv::Mat(cv::Vec3d(2, 2, 3)).t(),
            cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 150, 1e-4));
        cv::Mat values = (cv::Mat_<double>(1, 3) << middle.x / metres, middle.y / metres, start * CV_PI / 6 / radians);
        const double score = solver->minimize(values);
        if (score >= best) continue;
        best = score;
        result = mismatch->place(values.ptr<double>());
    }
    if (result) result->yaw = std::remainder(result->yaw, turn);
    return result;
}
}
