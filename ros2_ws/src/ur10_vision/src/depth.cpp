#include "ur10_vision/depth.hpp"
#include <algorithm>
#include <stdexcept>

namespace vision {
void DepthOptions::validate() const {
    if (!(scale > 0 && near_m > 0 && far_m > near_m && tolerance_m > 0 &&
          std::isfinite(scale + far_m + tolerance_m)) || radius < 0 || radius > 16 ||
          min_samples < 1 || min_samples > (2 * radius + 1) * (2 * radius + 1))
        throw std::invalid_argument("invalid depth filter settings");
}

Location locate(const cv::Mat &depth, cv::Point pixel, const Lens &lens,
                const Pose &base_from_optical, const DepthOptions &options) {
    options.validate();
    if (!lens.valid() || depth.size() != lens.size || depth.type() != CV_16UC1)
        throw std::invalid_argument("incompatible depth image or CameraInfo");
    if (!cv::Rect({}, lens.size).contains(pixel))
        throw std::out_of_range("pixel outside D435i color image");
    auto valid = [&](double meters) {
        return meters >= options.near_m && meters <= options.far_m;
    };
    const double center = depth.at<uint16_t>(pixel) * options.scale;
    if (!valid(center)) throw std::runtime_error("invalid center depth");
    std::vector<double> values;
    for (int row = std::max(0, pixel.y - options.radius);
         row <= std::min(depth.rows - 1, pixel.y + options.radius); ++row) {
        for (int col = std::max(0, pixel.x - options.radius);
             col <= std::min(depth.cols - 1, pixel.x + options.radius); ++col) {
            double meters = depth.at<uint16_t>(row, col) * options.scale;
            if (valid(meters) && std::abs(meters - center) <= options.tolerance_m)
                values.push_back(meters);
        }
    }
    if (values.size() < size_t(options.min_samples))
        throw std::runtime_error("insufficient depth support near center");
    std::sort(values.begin(), values.end());
    double axial = 0.5 * (values[(values.size()-1)/2] + values[values.size()/2]);
    std::vector<cv::Point2d> normalized;
    cv::undistortPoints(std::vector<cv::Point2d>{cv::Point2d(pixel)}, normalized,
                        lens.matrix, lens.distortion);
    Eigen::Vector3d point(normalized[0].x * axial, normalized[0].y * axial, axial);
    Eigen::Vector3d base = base_from_optical * point;
    if (!base.allFinite()) throw std::runtime_error("nonfinite position");
    return {point, base, static_cast<unsigned>(values.size())};
}
}
