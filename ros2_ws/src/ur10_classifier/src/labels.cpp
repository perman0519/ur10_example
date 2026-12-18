#include "ur10_classifier/labels.hpp"
#include <algorithm>
#include <cmath>
#include <utility>
#include <opencv2/imgproc.hpp>

namespace classifier {
namespace {
constexpr double context = 2.5;       // crop side / longer side of the object
constexpr double min_overlap = 0.4;
constexpr int min_looks = 2;
constexpr double accept = 0.5;        // smoothed confidence needed for a name
constexpr double gain = 0.4;          // weight of a new look
constexpr double known_period = 2.0, new_period = 0.3;  // s between looks at a named / unnamed object
constexpr double forget_after = 3.0;  // s
constexpr double nearly_square = 1.2; // longer / shorter side
}

Crop crop(const cv::Mat &image, const cv::Rect &object) {
    const double scale = crop_size / (std::max(object.width, object.height) * context), middle = crop_size / 2.0;
    const double x = object.x + object.width / 2.0, y = object.y + object.height / 2.0;
    const cv::Matx23f matrix(scale, 0, middle - x * scale, 0, scale, middle - y * scale);
    Crop result;
    cv::warpAffine(image, result.image, matrix, {crop_size, crop_size}, cv::INTER_LINEAR, cv::BORDER_CONSTANT,
                   cv::Scalar::all(114));
    const double width = object.width * scale, height = object.height * scale;
    result.object = cv::Rect2f(middle - width / 2, middle - height / 2, width, height);
    return result;
}

double overlap(const cv::Rect2f &first, const cv::Rect2f &second) {
    const double common = (first & second).area();
    return common > 0 ? common / (first.area() + second.area() - common) : 0;
}

cv::RotatedRect knownRectangle(const Outline &outline, double proportion) {
    const cv::RotatedRect tight = cv::minAreaRect(outline);
    const double angle = tight.angle * CV_PI / 180;
    cv::Point2d along(std::cos(angle), std::sin(angle)), across(-along.y, along.x);
    double length = tight.size.width, width = tight.size.height;
    const bool unclear = std::max(length, width) < nearly_square * std::min(length, width);
    if (unclear ? std::abs(across.y) > std::abs(along.y) : width > length) {
        std::swap(length, width);
        along = std::exchange(across, -along);
    }
    if (along.y > 0) along = -along;
    const cv::Point2d end = cv::Point2d(tight.center) + along * (length / 2);
    width = std::max(width, length / proportion);
    length = width * proportion;
    const cv::Point2d center = end - along * (length / 2);
    return {center, cv::Size2f(length, width), float(std::atan2(along.y, along.x) * 180 / CV_PI)};
}

bool plausibleSize(const Outline &outline, double width, double focal, double distance) {
    if (distance <= 0) return false;
    const cv::Size2f size = cv::minAreaRect(outline).size;
    const double ratio = std::min(size.width, size.height) * distance / (width * focal);
    return ratio > 0.55 && ratio < 1.6;
}

bool inside(const cv::Rect2f &box, const cv::Rect2f &area) {
    return (box & area).area() > 0.85f * box.area();
}

Name bestName(const std::vector<Found> &found, const cv::Rect2f &object) {
    Name best;
    for (const auto &entry : found)
        if (entry.confidence >= crop_confidence && overlap(entry.box, object) >= min_overlap &&
            entry.confidence > best.confidence) best = {entry.name, entry.confidence};
    return best;
}

bool Labels::due(int64_t id, double now) const {
    const auto track = tracks_.find(id);
    return track == tracks_.end() || now - track->second.looked >= (name(id).name ? known_period : new_period);
}

void Labels::look(int64_t id, const Name &seen, double now) {
    Track &track = tracks_[id];
    if (!track.looks) track.seen = now;
    if (seen.name) track.scores.try_emplace(*seen.name, 0.0);
    for (auto &[name, score] : track.scores)
        score += (track.looks ? gain : 1.0) * ((seen.name == name ? seen.confidence : 0.0) - score);
    ++track.looks;
    track.looked = now;
}

void Labels::keep(const std::vector<int64_t> &ids, double now) {
    for (int64_t id : ids)
        if (const auto track = tracks_.find(id); track != tracks_.end()) track->second.seen = now;
    std::erase_if(tracks_, [&](const auto &entry) { return now - entry.second.seen >= forget_after; });
}

Name Labels::name(int64_t id) const {
    const auto track = tracks_.find(id);
    if (track == tracks_.end() || track->second.looks < min_looks || track->second.scores.empty()) return {};
    const auto best = std::ranges::max_element(track->second.scores, {}, [](const auto &entry) { return entry.second; });
    return {best->second >= accept ? std::optional(best->first) : std::nullopt, best->second};
}

int Labels::looks(int64_t id) const {
    const auto track = tracks_.find(id);
    return track == tracks_.end() ? 0 : track->second.looks;
}
}
