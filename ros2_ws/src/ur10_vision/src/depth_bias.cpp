#include "ur10_vision/depth_bias.hpp"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>

namespace vision {
void BiasConfig::validate() const {
    if (frames < 5 || frames > 60 || !(band_m >= 0.01 && band_m <= 0.2 &&
        max_bias_m > 0 && max_bias_m <= 0.05 && exclusion_m > 0 && exclusion_m < 0.5 &&
        max_height_m > 0 && max_height_m <= 0.1 &&
        min_signal_sigma > 0 && std::isfinite(min_signal_sigma)))
        throw std::invalid_argument("invalid table depth bias settings");
}

DepthBias::DepthBias(BiasConfig settings) : config(settings) {
    config.validate();
}

static double middle(std::vector<double> &values) {
    auto center = values.begin() + values.size()/2;
    std::nth_element(values.begin(), center, values.end());
    return *center;
}

bool refineMarkerDepth(Location &location, const cv::Mat &depth, cv::Point pixel,
                       const Lens &lens, const Pose &pose, const DepthOptions &options,
                       double marker_size, double max_mad_m) {
    // Call only after locate() and identification of a fixed, flat marker.
    const Eigen::Vector3d ray = location.optical / location.optical.z();
    const Eigen::Vector3d direction = pose.linear() * ray;
    if (direction.z() >= -0.1 || std::abs(location.base.z()) > 0.015) return false;
    const double distance = -pose.translation().z() / direction.z();
    if (distance < options.near_m || distance > options.far_m) return false;
    const double outer = 0.45 * marker_size;
    const double inner = 0.25 * marker_size;
    const double focal = std::max(lens.matrix(0,0), lens.matrix(1,1));
    const int radius = cvRound(std::min(80.0, 2 * outer * focal / distance + 2));
    std::vector<cv::Point2d> pixels, rays;
    for (int row = pixel.y-radius; row <= pixel.y+radius; ++row)
        for (int col = pixel.x-radius; col <= pixel.x+radius; ++col)
            pixels.emplace_back(col, row);
    cv::undistortPoints(pixels, rays, lens.matrix, lens.distortion);
    std::vector<double> estimates;
    size_t total = 0;
    int coverage[4] = {};
    for (size_t index = 0; index < rays.size(); ++index) {
        const auto &sample = rays[index];
        Eigen::Vector3d neighbor = pose.linear() * Eigen::Vector3d(sample.x, sample.y, 1);
        if (neighbor.z() >= -0.1) continue;
        const double ratio = neighbor.z() / direction.z();
        Eigen::Vector3d offset = distance * (neighbor / ratio - direction);
        if (offset.squaredNorm() < inner*inner || offset.squaredNorm() > outer*outer) continue;
        ++total;
        cv::Point point = pixels[index];
        if (!cv::Rect({}, depth.size()).contains(point)) continue;
        double measured = depth.at<uint16_t>(point) * options.scale;
        // Transport measured heights along the table normal to the query ray.
        double axial = measured * ratio;
        if (measured < options.near_m || measured > options.far_m ||
            std::abs(axial - distance) > std::min(options.tolerance_m, 2 * max_mad_m)) continue;
        estimates.push_back(axial);
        ++coverage[(offset.x() > 0) + 2*(offset.y() > 0)];
    }
    if (estimates.size() < 40 || estimates.size()*2 <= total ||
        *std::min_element(coverage, coverage+4) < int(total/20)) return false;
    double axial = middle(estimates);
    for (auto &value : estimates) value = std::abs(value - axial);
    if (middle(estimates) > max_mad_m || axial < options.near_m || axial > options.far_m ||
        std::abs(axial-distance) >= std::abs(location.optical.z()-distance)) return false;
    location.optical = ray * axial;
    location.base = pose * location.optical;
    location.samples = static_cast<unsigned>(estimates.size());
    return true;
}

void DepthBias::prepare(const Lens &lens, const Pose &pose, const Points &markers) {
    *this = DepthBias(config);
    if (!config.enabled || markers.size() != 4 || !lens.valid()) return;
    std::vector<cv::Point2f> corners;
    for (const auto &[id, point] : markers)
        corners.emplace_back(point.x, point.y);
    cv::convexHull(corners, polygon);
    if (polygon.size() != 4) return;
    std::vector<cv::Point2d> pixels, rays;
    for (int row = 0; row < lens.size.height; row += 4)
        for (int col = 0; col < lens.size.width; col += 4)
            pixels.emplace_back(col, row);
    cv::undistortPoints(pixels, rays, lens.matrix, lens.distortion);
    for (size_t index = 0; index < pixels.size(); ++index) {
        auto ray = rays[index];
        Eigen::Vector3d direction = pose.linear() * Eigen::Vector3d(ray.x, ray.y, 1);
        if (direction.z() >= -1e-6) continue;
        double axial = -pose.translation().z() / direction.z();
        Eigen::Vector3d hit = pose.translation() + axial * direction;
        cv::Point2f xy(hit.x(), hit.y());
        if (axial <= 0 || cv::pointPolygonTest(polygon, xy, false) < 0) continue;
        if (std::any_of(corners.begin(), corners.end(), [&](auto corner) {
            return cv::norm(xy - corner) < config.exclusion_m;
        })) continue;
        cv::Point pixel = pixels[index];
        references.push_back({pixel, axial, (pixel.x/32 + pixel.y/32) % 4 == 0, {}});
    }
}

void DepthBias::observe(const cv::Mat &depth, double scale) {
    if (finished()) return;
    if (depth.type() != CV_16UC1) throw std::invalid_argument("expected 16UC1");
    for (auto &ref : references) {
        if (!cv::Rect({}, depth.size()).contains(ref.pixel)) throw std::invalid_argument("depth size changed");
        double raw = depth.at<uint16_t>(ref.pixel) * scale;
        if (raw > 0 && std::abs(ref.expected - raw) <= 1.5 * config.max_bias_m)
            ref.values.push_back(raw);
    }
    if (++count == config.frames) finish();
}

double DepthBias::correction(double axial) const {
    if (bands.empty()) return 0;
    double position = axial / config.band_m - 0.5;
    int lower = static_cast<int>(std::floor(position));
    auto right = bands.upper_bound(lower);
    if (right == bands.begin() || right == bands.end()) {
        auto edge = right == bands.begin() ? right : std::prev(right);
        double distance = std::abs(position - edge->first);
        return edge->second * std::clamp(2.0 - distance, 0.0, 1.0);
    }
    auto left = std::prev(right);
    if (right->first - left->first > 2) return 0;
    double weight = (position - left->first) / (right->first - left->first);
    return left->second + weight * (right->second - left->second);
}

void DepthBias::finish() {
    std::map<int, std::vector<double>> bins;
    std::vector<std::pair<double,double>> check;
    size_t usable = 0;
    for (auto &ref : references) {
        if (ref.values.size() * 2 <= size_t(config.frames)) continue;
        ++usable;
        double raw = middle(ref.values);
        double offset = ref.expected - raw;
        if (ref.holdout) check.emplace_back(raw, offset);
        else bins[int(ref.expected / config.band_m)].push_back(offset);
    }
    const bool coverage = usable >= 300 && usable * 2 >= references.size() && check.size() >= 60;
    references.clear();
    if (!coverage) return;
    for (auto &[index, values] : bins) {
        if (values.size() < 24) continue;
        double bias = middle(values);
        for (auto &value : values) value = std::abs(value - bias);
        double mad = middle(values);
        bool confident = std::abs(bias) <= config.max_bias_m &&
            std::abs(bias) > config.min_signal_sigma * 1.4826 * mad;
        bands[index] = confident ? std::copysign(std::abs(bias) - mad, bias) : 0;
    }
    std::vector<double> raw_errors, corrected_errors;
    for (auto [raw, offset] : check) {
        double delta = correction(raw);
        if (delta == 0) continue;
        raw_errors.push_back(std::abs(offset));
        corrected_errors.push_back(std::abs(offset - delta));
    }
    checked = raw_errors.size();
    if (checked < 24) {
        bands.clear();
        return;
    }
    before = middle(raw_errors);
    after = middle(corrected_errors);
    if (bands.size() < 4 || after >= before * 0.9) bands.clear();
}

double DepthBias::apply(Location &location, const Pose &pose) const {
    if (!active()) return 0;
    cv::Point2f xy(location.base.x(), location.base.y());
    if (cv::pointPolygonTest(polygon, xy, true) < -config.max_bias_m) return 0;
    double weight = std::clamp(2.0 * (1 - std::abs(location.base.z()) / config.max_height_m), 0.0, 1.0);
    double delta = weight * correction(location.optical.z());
    location.optical *= 1 + delta / location.optical.z();
    location.base = pose * location.optical;
    return delta;
}
}
