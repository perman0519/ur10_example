#pragma once
#include "ur10_vision/tracker.hpp"

namespace vision {
YAML::Node transform(const Pose &pose);
YAML::Node report(const Tracker &tracker, const Lens &lens, const Settings &settings);
void annotate(cv::Mat &image, const Detection &found, const Tracker &tracker,
              const Lens &lens, const Settings &settings, bool valid);
}
