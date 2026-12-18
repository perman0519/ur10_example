#pragma once
#include <memory>
#include "ur10_classifier/labels.hpp"

namespace classifier {
constexpr double search_period = 0.4;      // s between searches of one camera, the two take turns
constexpr float keep_confidence = 0.2f;    // enough where the same object was a moment ago

// An object measured with the depth camera.
struct Measured {
    int64_t id;
    cv::Rect box;         // px in the D435i picture
    double x, y, height;  // m
    std::optional<std::string> name = {};  // known from its size
};

struct Track : Footprint {
    int64_t id;
    std::optional<int64_t> match;  // the measured object at this place
    std::string name;
    double confidence;
    double height;  // m
    int hits;
    double seen;    // s
    Outline outline;
};

// Height of each class: typical values, replaced by the last one the depth camera measured.
using Heights = std::map<std::string, double>;
Heights typicalHeights();

// Objects found in the whole picture of one camera, followed from search to search.
class TableSearch {
public:
    TableSearch(std::string camera, int64_t first_id, std::vector<cv::Point2d> markers, std::shared_ptr<Heights> heights,
                std::map<std::string, Size> sizes = {});

    const std::string &camera() const { return camera_; }
    const std::vector<Track> &tracks() const { return tracks_; }
    cv::Rect area(const Camera &camera, const cv::Size &image) const;  // the table and a few centimetres above it
    void update(const Camera &camera, std::vector<Found> found, const std::vector<Measured> &measured, double now);
    void forget(double now);
    void clear() { tracks_.clear(); }
    std::vector<Track> confirmed() const;

private:
    std::optional<Track> locate(const Camera &camera, const Found &found, const std::vector<Measured> &measured) const;

    const std::string camera_;
    const std::vector<cv::Point2d> markers_;
    std::vector<cv::Point2f> hull_;
    std::shared_ptr<Heights> heights_;
    const std::map<std::string, Size> sizes_;
    std::vector<Track> tracks_;
    int64_t next_;
};
}
