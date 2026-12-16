#pragma once
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>
#include <opencv2/core.hpp>
#include "ur10_classifier/camera.hpp"

namespace classifier {
constexpr int crop_size = 320;            // px, network input for one object
constexpr float crop_confidence = 0.25f;  // weakest detection that counts as a look

// What the network found in a picture.
struct Found {
    std::string name;
    double confidence;
    cv::Rect2f box;
    Outline outline;
};

struct Name {
    std::optional<std::string> name;
    double confidence = 0;
};

struct Crop {
    cv::Mat image;
    cv::Rect2f object;  // the object inside it
};

Crop crop(const cv::Mat &image, const cv::Rect &object);
double overlap(const cv::Rect2f &first, const cv::Rect2f &second);  // intersection / union
Name bestName(const std::vector<Found> &found, const cv::Rect2f &object);

// Smoothed class confidence of every object. An object has a name when several looks agree.
class Labels {
public:
    bool due(int64_t id, double now) const;
    void look(int64_t id, const Name &seen, double now);
    void keep(const std::vector<int64_t> &ids, double now);
    Name name(int64_t id) const;
    int looks(int64_t id) const;

private:
    struct Track {
        std::map<std::string, double> scores;
        int looks = 0;
        double looked = 0, seen = 0;
    };
    std::map<int64_t, Track> tracks_;
};
}
