#include "ur10_classifier/table_search.hpp"
#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>

namespace classifier {
namespace {
constexpr double new_confidence = 0.5;   // for a new object
constexpr int confirm_hits = 3;          // searches in a row
constexpr double margin = 0.05;          // m around the marker rectangle
constexpr double default_height = 0.03;  // m
constexpr double same_object = 0.05;     // m between the two cameras' centres
constexpr double at_rest = 0.008;        // m, smaller changes are smoothed
constexpr double smoothing = 0.3;
constexpr double tall_height = 0.06;     // m, known objects above this are fitted as a box

struct Range {
    double shortest = 0, longest = 1;
};
const std::map<std::string, Range> lengths{{"mouse", {0.06, 0.14}}};  // m, anything else is a false detection
}

Heights typicalHeights() {
    return {{"mouse", 0.028}, {"cup", 0.09}, {"bottle", 0.20}, {"cell phone", 0.010}, {"remote", 0.02},
            {"keyboard", 0.02}, {"book", 0.02}, {"scissors", 0.012}};
}

TableSearch::TableSearch(std::string camera, int64_t first_id, std::vector<cv::Point2d> markers,
                         std::shared_ptr<Heights> heights, std::map<std::string, Size> sizes)
    : camera_(std::move(camera)), markers_(std::move(markers)), heights_(std::move(heights)),
      sizes_(std::move(sizes)), next_(first_id) {
    cv::convexHull(std::vector<cv::Point2f>(markers_.begin(), markers_.end()), hull_);
}

cv::Rect TableSearch::area(const Camera &camera, const cv::Size &image) const {
    cv::Point2d middle;
    for (const auto &marker : markers_) middle += marker * (1.0 / markers_.size());
    std::vector<cv::Point3d> corners;
    for (double height : {0.0, 0.12})
        for (const auto &marker : markers_) {
            const cv::Point2d wide = middle + (marker - middle) * 1.12;
            corners.emplace_back(wide.x, wide.y, height);
        }
    cv::Point2d low(INFINITY, INFINITY), high(-INFINITY, -INFINITY);
    for (const auto &pixel : camera.project(corners)) {
        low = {std::min(low.x, pixel.x), std::min(low.y, pixel.y)};
        high = {std::max(high.x, pixel.x), std::max(high.y, pixel.y)};
    }
    const cv::Point first(std::clamp(low.x, 0.0, image.width - 1.0), std::clamp(low.y, 0.0, image.height - 1.0));
    const cv::Point last(std::clamp(high.x, 1.0, double(image.width)), std::clamp(high.y, 1.0, double(image.height)));
    if (last.x <= first.x || last.y <= first.y) return {};
    return {first, last};
}

std::optional<Track> TableSearch::locate(const Camera &camera, const Found &found,
                                         const std::vector<Measured> &measured) const {
    const auto known = heights_->find(found.name);
    const auto size = sizes_.find(found.name);
    const bool tall = size != sizes_.end() && size->second[2] > tall_height;
    const double typical = tall ? size->second[2] : known == heights_->end() ? default_height : known->second;
    const auto pose = tall ? fitBox(camera, found.body.empty() ? found.outline : found.body, size->second)
                           : footprint(camera, found.outline, typical);
    if (!pose) return std::nullopt;
    Track track{*pose, 0, {}, found.name, found.confidence, typical, 1, 0, found.outline};
    double nearest = same_object;
    for (const auto &object : measured) {
        const double distance = std::hypot(object.x - pose->x, object.y - pose->y);
        if (distance >= nearest) continue;
        nearest = distance;
        track.match = object.id;
        if (!tall) track.height = object.height;
    }
    if (track.match && !tall)
        static_cast<Footprint &>(track) = footprint(camera, found.outline, track.height).value_or(*pose);
    return track;
}

void TableSearch::update(const Camera &camera, std::vector<Found> found, const std::vector<Measured> &measured,
                         double now) {
    std::ranges::stable_sort(found, std::greater(), &Found::confidence);
    std::vector<Track> current;
    std::vector<bool> used(tracks_.size());
    for (const auto &entry : found) {
        auto located = locate(camera, entry, measured);
        if (!located) continue;
        Track &track = *located;
        if (track.match) (*heights_)[track.name] = track.height;
        const auto length = lengths.find(track.name);
        const Range range = length == lengths.end() ? Range() : length->second;
        if (track.length < range.shortest || track.length > range.longest ||
            cv::pointPolygonTest(hull_, cv::Point2f(track.x, track.y), true) < -margin) continue;

        std::optional<size_t> old;
        double nearest = same_object;
        for (size_t index = 0; index < tracks_.size(); ++index) {
            const double distance = std::hypot(tracks_[index].x - track.x, tracks_[index].y - track.y);
            if (used[index] || tracks_[index].name != track.name || distance >= nearest) continue;
            nearest = distance;
            old = index;
        }
        if (old) {
            const Track &previous = tracks_[*old];
            used[*old] = true;
            track.id = previous.id;
            track.hits = previous.hits + 1;
            if (std::abs(track.length - track.width) < 1e-6)
                track.yaw = previous.yaw + std::remainder(track.yaw - previous.yaw, CV_PI / 2);
            if (nearest < at_rest) {
                auto blend = [](double before, double after) { return before + smoothing * (after - before); };
                track.x = blend(previous.x, track.x);
                track.y = blend(previous.y, track.y);
                track.length = blend(previous.length, track.length);
                track.width = blend(previous.width, track.width);
                track.yaw = halfTurn(previous.yaw + smoothing * halfTurn(track.yaw - previous.yaw));
            }
        } else if (track.confidence < new_confidence) {
            continue;
        } else {
            track.id = next_++;
        }
        track.seen = now;
        current.push_back(std::move(track));
    }
    for (size_t index = 0; index < tracks_.size(); ++index)
        if (!used[index]) current.push_back(std::move(tracks_[index]));
    tracks_ = std::move(current);
    forget(now);
}

// One missed search does not end a track.
void TableSearch::forget(double now) {
    std::erase_if(tracks_, [&](const Track &track) { return now - track.seen >= 2.5 * search_period; });
}

std::vector<Track> TableSearch::confirmed() const {
    std::vector<Track> result;
    std::ranges::copy_if(tracks_, std::back_inserter(result), [](const Track &track) { return track.hits >= confirm_hits; });
    return result;
}
}
