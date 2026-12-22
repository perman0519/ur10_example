#include "ur10_classifier/wrist_depth.hpp"
#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>

namespace classifier {
namespace {
constexpr double nearest = 0.1, farthest = 1.2;  // m
constexpr double plane_band = 0.006;             // m
constexpr int plane_step = 4;                    // px between the pixels used for the table
constexpr int plane_tries = 200;
constexpr double least_table = 0.4;              // share of the pixels on the table
constexpr int outline_margin = 15;               // px kept free around the objects
constexpr double least_height = 0.010;           // m, lower points belong to the table
constexpr double most_height = 0.20;             // m
constexpr int least_points = 150;
constexpr double top_share = 0.95, side_share = 0.02;  // quantiles

cv::Vec3d pointAt(const cv::Matx33d &matrix, int column, int row, double z) {
    return {(column - matrix(0, 2)) / matrix(0, 0) * z, (row - matrix(1, 2)) / matrix(1, 1) * z, z};
}

double quantile(std::vector<double> &values, double share) {
    const auto place = values.begin() + std::ptrdiff_t(share * double(values.size() - 1));
    std::nth_element(values.begin(), place, values.end());
    return *place;
}

cv::Mat maskOf(const cv::Size &size, const std::vector<Outline> &outlines) {
    cv::Mat mask = cv::Mat::zeros(size, CV_8UC1);
    std::vector<std::vector<cv::Point>> pixels;
    for (const auto &outline : outlines)
        if (outline.size() >= 3) pixels.emplace_back(outline.begin(), outline.end());
    if (!pixels.empty()) cv::fillPoly(mask, pixels, cv::Scalar(255));
    return mask;
}

Plane towardsCamera(const cv::Vec3d &normal, const cv::Vec3d &point) {
    const double distance = -normal.dot(point);
    return distance < 0 ? Plane{-normal, -distance} : Plane{normal, distance};
}

std::vector<cv::Vec3d> near(const std::vector<cv::Vec3d> &points, const Plane &plane) {
    std::vector<cv::Vec3d> result;
    for (const auto &point : points)
        if (std::abs(plane.height(point)) < plane_band) result.push_back(point);
    return result;
}

cv::Rect areaOf(const cv::Mat &depth, const Outline &outline) {
    return outline.empty() ? cv::Rect() : cv::boundingRect(outline) & cv::Rect({}, depth.size());
}

bool usable(const cv::Mat &depth) { return !depth.empty() && depth.type() == CV_16UC1; }
}

std::optional<Plane> tablePlane(const cv::Mat &depth, const cv::Matx33d &matrix, const std::vector<Outline> &objects) {
    if (!usable(depth)) return std::nullopt;
    cv::Mat objects_mask = maskOf(depth.size(), objects);
    cv::dilate(objects_mask, objects_mask, cv::Mat::ones(2 * outline_margin + 1, 2 * outline_margin + 1, CV_8U));
    std::vector<cv::Vec3d> points;
    int looked = 0;
    for (int row = 0; row < depth.rows; row += plane_step)
        for (int column = 0; column < depth.cols; column += plane_step) {
            if (objects_mask.at<uint8_t>(row, column)) continue;
            ++looked;
            const double z = depth.at<uint16_t>(row, column) * 1e-3;
            if (z > nearest && z < farthest) points.push_back(pointAt(matrix, column, row, z));
        }
    if (points.size() < size_t(least_points)) return std::nullopt;

    cv::RNG random(1);
    std::optional<Plane> best;
    size_t most = 0;
    for (int attempt = 0; attempt < plane_tries; ++attempt) {
        const cv::Vec3d &first = points[random.uniform(0, int(points.size()))];
        const cv::Vec3d normal = (points[random.uniform(0, int(points.size()))] - first)
                                     .cross(points[random.uniform(0, int(points.size()))] - first);
        const double size = cv::norm(normal);
        if (size < 1e-4) continue;
        const Plane plane = towardsCamera(normal / size, first);
        const size_t count = std::ranges::count_if(points, [&](const auto &point) { return std::abs(plane.height(point)) < plane_band; });
        if (count > most) {
            most = count;
            best = plane;
        }
    }
    if (!best || double(most) < least_table * looked) return std::nullopt;
    for (int turn = 0; turn < 3; ++turn) {
        const auto close = near(points, *best);
        if (close.size() < size_t(least_points)) return std::nullopt;
        cv::Vec3d middle;
        for (const auto &point : close) middle += point / double(close.size());
        cv::Matx33d spread = cv::Matx33d::zeros();
        for (const auto &point : close) spread += (point - middle) * (point - middle).t();
        cv::Vec3d values;
        cv::Matx33d vectors;
        cv::eigen(spread, values, vectors);
        best = towardsCamera({vectors(2, 0), vectors(2, 1), vectors(2, 2)}, middle);
    }
    return best;
}

std::optional<double> depthOf(const cv::Mat &depth, const Outline &outline) {
    if (!usable(depth)) return std::nullopt;
    const cv::Mat mask = maskOf(depth.size(), {outline});
    const cv::Rect area = areaOf(depth, outline);
    std::vector<double> values;
    for (int row = area.y; row < area.br().y; ++row)
        for (int column = area.x; column < area.br().x; ++column) {
            const double z = depth.at<uint16_t>(row, column) * 1e-3;
            if (mask.at<uint8_t>(row, column) && z > nearest && z < farthest) values.push_back(z);
        }
    if (values.size() < size_t(least_points)) return std::nullopt;
    return quantile(values, 0.5);
}

std::optional<DepthSize> measureDepth(const cv::Mat &depth, const cv::Matx33d &matrix, const Outline &outline, const Plane &table) {
    const auto distance = depthOf(depth, outline);
    if (!distance) return std::nullopt;
    const cv::Mat mask = maskOf(depth.size(), {outline});
    const cv::Rect area = areaOf(depth, outline);
    const cv::Vec3d across = cv::normalize(cv::Vec3d(0, 1, 0).cross(table.normal)), along = table.normal.cross(across);
    std::vector<double> heights;
    Outline flat;
    for (int row = area.y; row < area.br().y; ++row)
        for (int column = area.x; column < area.br().x; ++column) {
            const double z = depth.at<uint16_t>(row, column) * 1e-3;
            if (!mask.at<uint8_t>(row, column) || z <= nearest || z >= farthest) continue;
            const cv::Vec3d point = pointAt(matrix, column, row, z);
            const double height = table.height(point);
            if (height < least_height || height > most_height) continue;
            heights.push_back(height);
            flat.emplace_back(float(across.dot(point) * 1000), float(along.dot(point) * 1000));
        }
    if (heights.size() < size_t(least_points)) return std::nullopt;

    const double angle = cv::minAreaRect(flat).angle * CV_PI / 180;
    const cv::Point2d first(std::cos(angle), std::sin(angle)), second(-first.y, first.x);
    auto range = [&](const cv::Point2d &direction) {
        std::vector<double> places;
        for (const auto &point : flat) places.push_back(cv::Point2d(point).dot(direction));
        const double low = quantile(places, side_share), high = quantile(places, 1 - side_share);
        return std::pair{(low + high) / 2, high - low};
    };
    const auto [first_middle, first_size] = range(first);
    const auto [second_middle, second_size] = range(second);
    const cv::Point2d middle = (first * first_middle + second * second_middle) / 1000;
    const double height = quantile(heights, top_share);
    return DepthSize{*distance, height, std::max(first_size, second_size) / 1000, std::min(first_size, second_size) / 1000,
                     across * middle.x + along * middle.y + table.normal * (height - table.distance), int(heights.size())};
}
}
