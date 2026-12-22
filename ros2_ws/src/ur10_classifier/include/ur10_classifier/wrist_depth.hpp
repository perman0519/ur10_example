#pragma once
#include <optional>
#include <vector>
#include <opencv2/core.hpp>
#include "ur10_classifier/camera.hpp"

namespace classifier {
// Plane in the optical frame of the depth camera, the normal points to the camera.
struct Plane {
    cv::Vec3d normal;
    double distance;  // m, from the camera

    double height(const cv::Vec3d &point) const { return normal.dot(point) + distance; }
};

struct DepthSize {
    double distance;               // m, along the optical axis to the visible surface, median
    double height;                 // m, top above the table
    double length, width;          // m, seen from above the table
    cv::Vec3d top;                 // m, middle of the object at its top in the optical frame
    int points;
};

// depth: CV_16UC1 in mm, aligned to the colour picture with this camera matrix. Pixels inside the outlines are left out.
std::optional<Plane> tablePlane(const cv::Mat &depth, const cv::Matx33d &matrix, const std::vector<Outline> &objects);
std::optional<double> depthOf(const cv::Mat &depth, const Outline &outline);  // m, median inside the outline
std::optional<DepthSize> measureDepth(const cv::Mat &depth, const cv::Matx33d &matrix, const Outline &outline, const Plane &table);
}
