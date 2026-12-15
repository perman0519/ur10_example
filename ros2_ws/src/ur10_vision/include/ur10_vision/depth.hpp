#pragma once
#include "ur10_vision/calibration.hpp"

namespace vision {
struct DepthOptions {
    double scale = 0.001;
    double near_m = 0.1;
    double far_m = 4.0;
    double tolerance_m = 0.02;
    int radius = 2;
    int min_samples = 5;
    void validate() const;
};

struct Location {
    Eigen::Vector3d optical;
    Eigen::Vector3d base;
    unsigned samples;
};

Location locate(const cv::Mat &depth, cv::Point pixel, const Lens &lens,
                const Pose &base_from_optical, const DepthOptions &options);
}
