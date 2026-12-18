#pragma once
#include "ur10_vision/calibration.hpp"

namespace vision {
struct ObjectOptions {
    double scale = 0.001;
    double min_excess_m = 0.010;
    double min_height_m = 0.012;
    double max_height_m = 0.15;
    double min_size_m = 0.02;
    double max_size_m = 0.30;
    double border_m = 0.02;
    double max_view_gap_m = 0.03;
    double min_fill = 0.5;
    double marker_height_m = 0.020;
    int table_window_px = 240;
    int max_objects = 5;
    void validate() const;
};

struct View {
    cv::Mat color;
    Lens lens;
    Pose pose;
};

struct Object {
    Eigen::Vector3d center;
    Eigen::Vector3d size;
    double yaw = 0;
    double height = 0, top_z = 0, table_z = 0;
    double view_gap = 0;
    int views = 1;
    std::vector<cv::Point> outline, second_outline;
};

struct Track {
    unsigned id = 0;
    Object object;
    unsigned observations = 0;
    double seen = 0;
    int hits = 0;
    bool confirmed = false;
};

std::vector<cv::Point2d> projectPoints(const std::vector<cv::Point3d> &points, const View &view);
std::vector<cv::Point3d> boxCorners(const Object &object);

class OutlineCache {
    struct Entry {
        int camera, uses;
        bool fresh;
        cv::Rect box, window;
        cv::Mat patch;
        std::vector<cv::Point> outline;
    };
    std::vector<Entry> entries;
public:
    int refresh = 15;
    unsigned computed = 0;
    void begin();
    void finish();
    std::vector<cv::Point> outline(const cv::Mat &color, const std::vector<cv::Point> &seed, int camera);
};

class ObjectLocalizer {
    ObjectOptions options;
    std::vector<cv::Point2f> polygon;
    Lens cached_lens{};
    Pose cached_pose = Pose::Identity();
    cv::Mat slopes, workspace;
    Detector detector;
    OutlineCache cache;
    void prepare(const View &view);
    bool onMarker(const cv::Mat &color, const std::vector<cv::Point> &outline);
public:
    ObjectLocalizer(ObjectOptions settings, const Points &markers);
    std::vector<Object> localize(const cv::Mat &depth, const View &primary, const View *secondary);
    unsigned outlinesComputed() const { return cache.computed; }
};

class ObjectTracker {
    double gate, still, smoothing;
    int confirm;
    unsigned next = 1;
    std::vector<Track> tracks;
public:
    ObjectTracker(double gate_m, double still_m, double gain, int confirm_frames = 1);
    const std::vector<Track> &update(const std::vector<Object> &objects, double stamp);
    const std::vector<Track> &latest() const { return tracks; }
    void clear() { tracks.clear(); }
};
}
