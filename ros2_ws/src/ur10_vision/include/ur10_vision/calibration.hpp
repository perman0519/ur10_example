#pragma once
#include <Eigen/Geometry>
#include <opencv2/calib3d.hpp>
#if CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR < 7
#include <opencv2/aruco.hpp>
#else
#include <opencv2/objdetect/aruco_detector.hpp>
#endif
#include <yaml-cpp/yaml.h>
#include <map>
#include <optional>

namespace vision {
using Pose = Eigen::Isometry3d;
using Pixels = std::map<int, cv::Point2d>;
using Points = std::map<int, cv::Point3d>;
using Corners = std::vector<std::vector<cv::Point2f>>;

struct Lens {
    cv::Size size;
    cv::Matx33d matrix;
    std::vector<double> distortion;
    std::string model;
    bool valid() const;
};

struct Settings {
    Points fit, validation;
    int samples, movement_frames, min_visible, restore_frames;
    double min_edge_px, outlier_px, max_rms_px, max_error_px, max_table_mm,
        max_validation_mm, max_translation_std_mm, max_rotation_deg, min_height_m,
        max_range_m, ambiguity_gap_px, distinct_pose_deg, movement_px, restore_px;
    Settings(const YAML::Node &config, const YAML::Node &table);
};

struct Detection {
    Corners corners;
    std::vector<int> ids;
    Pixels centers;
};

class Detector {
#if CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR < 7
    cv::Ptr<cv::aruco::Dictionary> dictionary;
    cv::Ptr<cv::aruco::DetectorParameters> parameters;
#else
    cv::aruco::ArucoDetector detector;
#endif
    void find(const cv::Mat &gray, Detection &found);
public:
    Detector();
    Detection detect(const cv::Mat &gray, const Lens &lens, const Settings &settings);
    Corners readable(const cv::Mat &gray);
};

struct Result {
    Pose pose = Pose::Identity();
    Pixels observed, projected;
    std::map<int, double> pixels, table_mm, validation_mm;
    double mean = 0, rms = 0, maximum = 0, std_mm = 0, rotation_deg = 0;
    std::string failure;
};

struct Sample {
    Pixels centers;
    Pose pose;
};

Pixels centers(const Corners &corners, const std::vector<int> &ids,
               const Lens &lens, const Settings &settings);
bool complete(const Pixels &pixels, const Points &points);
Pixels project(const Points &points, const Pose &pose, const Lens &lens);
Pixels median(const std::vector<Sample> &samples);
int displaced(const Pixels &pixels, const Pixels &reference, double threshold);
int steady(const Pixels &pixels, const Pixels &reference, double threshold);
Result estimate(const Pixels &pixels, const Lens &lens, const Settings &settings);
Result calibrate(const std::vector<Sample> &samples, const Lens &lens, const Settings &settings);
Pose relative(const Pose &base_first, const Pose &base_second);
}
