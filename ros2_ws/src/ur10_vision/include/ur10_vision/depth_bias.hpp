#pragma once
#include "ur10_vision/depth.hpp"

namespace vision {
bool refineMarkerDepth(Location &location, const cv::Mat &depth, cv::Point pixel,
                       const Lens &lens, const Pose &pose, const DepthOptions &options,
                       double marker_size, double max_mad_m = 0.006);

struct BiasConfig {
    bool enabled = true;
    int frames = 15;
    double band_m = 0.05;
    double max_bias_m = 0.025;
    double exclusion_m = 0.065;
    double max_height_m = 0.03;
    double min_signal_sigma = 3.0;
    void validate() const;
};

class DepthBias {
    struct Reference {
        cv::Point pixel;
        double expected;
        bool holdout;
        std::vector<double> values;
    };
    BiasConfig config;
    std::vector<Reference> references;
    std::map<int, double> bands;
    std::vector<cv::Point2f> polygon;
    int count = 0;
    void finish();
    double correction(double axial) const;
public:
    double before = 0, after = 0;
    size_t checked = 0;
    explicit DepthBias(BiasConfig settings = {});
    void prepare(const Lens &lens, const Pose &pose, const Points &markers);
    void observe(const cv::Mat &depth, double scale);
    bool finished() const { return !config.enabled || count >= config.frames; }
    bool active() const { return finished() && !bands.empty(); }
    double apply(Location &location, const Pose &pose) const;
};
}
