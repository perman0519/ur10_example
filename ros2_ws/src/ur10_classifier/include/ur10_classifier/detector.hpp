#pragma once
#include <memory>
#include "ur10_classifier/labels.hpp"

namespace classifier {
// YOLO segmentation with LibTorch, model exported by training/export.py.
class Detector {
public:
    Detector(const std::string &model, const std::string &device);  // device: GPU number or "cpu"
    ~Detector();

    // All images must have the same size. size: longer side of the network input in pixels.
    std::vector<std::vector<Found>> detect(const std::vector<cv::Mat> &images, int size, float confidence);

private:
    struct Network;
    std::unique_ptr<Network> network_;
};
}
