#include "ur10_vision/objects.hpp"
#include <Eigen/Eigenvalues>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace vision {
void ObjectOptions::validate() const {
    if (!(scale > 0 && min_excess_m > 0 && min_height_m > 0 && max_height_m > min_height_m &&
          min_fill >= 0 && min_fill <= 1 && marker_height_m >= 0 && min_size_m > 0 && max_size_m > min_size_m && max_size_m <= 1 && border_m >= 0 &&
          max_view_gap_m > 0 && std::isfinite(scale + max_height_m + border_m + max_view_gap_m)) ||
        table_window_px < 32 || max_objects < 1 || max_objects > 50)
        throw std::invalid_argument("invalid object localization settings");
}

static double quantile(std::vector<double> values, double fraction) {
    auto position = values.begin() + std::lround((values.size() - 1) * fraction);
    std::nth_element(values.begin(), position, values.end());
    return *position;
}

static cv::Mat ellipse(int radius) {
    return cv::getStructuringElement(cv::MORPH_ELLIPSE, {2*radius+1, 2*radius+1});
}

static std::vector<Eigen::Vector3d> directions(const std::vector<cv::Point2d> &pixels, const View &view) {
    std::vector<cv::Point2d> rays;
    cv::undistortPoints(pixels, rays, view.lens.matrix, view.lens.distortion);
    std::vector<Eigen::Vector3d> result;
    result.reserve(rays.size());
    for (const auto &ray : rays)
        result.push_back(view.pose.linear() * Eigen::Vector3d(ray.x, ray.y, 1));
    return result;
}

std::vector<cv::Point2d> projectPoints(const std::vector<cv::Point3d> &points, const View &view) {
    const Pose inverse = view.pose.inverse();
    std::vector<cv::Point3d> local;
    for (const auto &point : points) {
        Eigen::Vector3d value = inverse * Eigen::Vector3d(point.x, point.y, point.z);
        if (value.z() <= 0.05) return {};
        local.emplace_back(value.x(), value.y(), value.z());
    }
    std::vector<cv::Point2d> pixels;
    if (!local.empty())
        cv::projectPoints(local, cv::Vec3d(), cv::Vec3d(), view.lens.matrix, view.lens.distortion, pixels);
    return pixels;
}

std::vector<cv::Point3d> boxCorners(const Object &object) {
    std::vector<cv::Point3d> corners;
    const double cosine = std::cos(object.yaw), sine = std::sin(object.yaw);
    for (double z : {-0.5, 0.5})
        for (auto [x, y] : {std::pair{-0.5,-0.5}, {0.5,-0.5}, {0.5,0.5}, {-0.5,0.5}}) {
            double along = x * object.size.x(), across = y * object.size.y();
            corners.emplace_back(object.center.x() + cosine*along - sine*across,
                                 object.center.y() + sine*along + cosine*across,
                                 object.center.z() + z * object.size.z());
        }
    return corners;
}

static cv::Mat within(const cv::Mat &mask, double radius) {
    cv::Mat distance;
    cv::distanceTransform(mask == 0, distance, cv::DIST_L2, cv::DIST_MASK_5);
    return distance <= radius;
}

static std::vector<cv::Point3d> slice(const std::vector<cv::Point> &outline, const View &view, double height) {
    std::vector<cv::Point2d> pixels(outline.begin(), outline.end());
    std::vector<cv::Point3d> points;
    for (const auto &direction : directions(pixels, view)) {
        if (direction.z() >= -0.1) return {};
        Eigen::Vector3d hit = view.pose.translation() +
            direction * ((height - view.pose.translation().z()) / direction.z());
        points.emplace_back(hit.x(), hit.y(), height);
    }
    return points;
}

static std::vector<cv::Point> largest(const cv::Mat &mask) {
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask.clone(), contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
    if (contours.empty()) return {};
    return *std::max_element(contours.begin(), contours.end(), [](const auto &left, const auto &right) {
        return cv::contourArea(left) < cv::contourArea(right);
    });
}

static std::vector<cv::Point> segment(const cv::Mat &color, const std::vector<cv::Point> &seed) {
    const cv::Rect image({}, color.size());
    const cv::Rect box = cv::boundingRect(seed);
    const int span = std::max(box.width, box.height), narrow = std::min(box.width, box.height);
    if (narrow < 6 || (box & image).area() < box.area() * 0.9) return {};
    const int reach = std::max(4, cvRound(span * 0.3)), padding = reach + 6;
    const cv::Rect window = cv::Rect(box.x-padding, box.y-padding,
                                     box.width+2*padding, box.height+2*padding) & image;
    cv::Mat filled = cv::Mat::zeros(window.size(), CV_8U), near, core;
    cv::fillPoly(filled, std::vector<std::vector<cv::Point>>{seed}, 1, cv::LINE_8, 0, -window.tl());
    near = within(filled, reach);
    cv::erode(filled, core, ellipse(std::max(1, cvRound(narrow * 0.2))), {-1,-1}, 1,
              cv::BORDER_CONSTANT, 0);
    if (!cv::countNonZero(core) || cv::countNonZero(near) == int(near.total())) return {};
    cv::Mat labels(window.size(), CV_8U, cv::Scalar(cv::GC_BGD));
    labels.setTo(cv::GC_PR_BGD, near);
    labels.setTo(cv::GC_PR_FGD, filled);
    labels.setTo(cv::GC_FGD, core);
    cv::Mat background, foreground;
    cv::theRNG().state = 1;
    cv::grabCut(color(window).clone(), labels, {}, background, foreground, 2, cv::GC_INIT_WITH_MASK);
    cv::Mat mask = (labels == cv::GC_FGD) | (labels == cv::GC_PR_FGD);
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, ellipse(std::max(1, cvRound(narrow * 0.12))),
                     {-1,-1}, 1, cv::BORDER_CONSTANT, 0);
    auto outline = largest(mask);
    const double ratio = outline.empty() ? 0 : cv::contourArea(outline) / std::max(1.0, cv::contourArea(seed));
    if (ratio < 0.35 || ratio > 3) return {};
    for (auto &point : outline) point += window.tl();
    return outline;
}

using Polygon = std::vector<cv::Point2f>;

static std::vector<cv::Point> silhouette(const cv::Mat &color, const std::vector<cv::Point> &seed) {
    constexpr double target = 100;
    const cv::Rect box = cv::boundingRect(seed);
    const int span = std::max(box.width, box.height);
    if (span <= target) return segment(color, seed);
    const cv::Rect window = cv::Rect(box.x-span/2, box.y-span/2, box.width+span, box.height+span) &
        cv::Rect({}, color.size());
    if (window.empty()) return {};
    const double scale = target / span;
    cv::Mat reduced;
    cv::resize(color(window), reduced, {}, scale, scale, cv::INTER_AREA);
    auto shrink = [&](cv::Point point) {
        return cv::Point(cvRound((point.x-window.x+0.5)*scale-0.5), cvRound((point.y-window.y+0.5)*scale-0.5));
    };
    std::vector<cv::Point> small;
    for (const auto &point : seed) small.push_back(shrink(point));
    auto outline = segment(reduced, small);
    for (auto &point : outline)
        point = {cvRound((point.x+0.5)/scale-0.5) + window.x, cvRound((point.y+0.5)/scale-0.5) + window.y};
    return outline;
}

void OutlineCache::begin() {
    for (auto &entry : entries) entry.fresh = false;
}

void OutlineCache::finish() {
    entries.erase(std::remove_if(entries.begin(), entries.end(),
                                 [](const Entry &entry) { return !entry.fresh; }), entries.end());
}

std::vector<cv::Point> OutlineCache::outline(const cv::Mat &color, const std::vector<cv::Point> &seed, int camera) {
    const cv::Rect box = cv::boundingRect(seed);
    const int span = std::max(box.width, box.height), slack = std::max(4, cvRound(span * 0.12));
    auto reduce = [&](const cv::Rect &window) {
        cv::Mat patch;
        cv::resize(color(window), patch, {32, 32}, 0, 0, cv::INTER_AREA);
        return patch;
    };
    for (auto &entry : entries) {
        if (entry.camera != camera || entry.fresh || std::abs(entry.box.x - box.x) > slack ||
            std::abs(entry.box.y - box.y) > slack || std::abs(entry.box.br().x - box.br().x) > slack ||
            std::abs(entry.box.br().y - box.br().y) > slack) continue;
        cv::Mat change;
        cv::absdiff(reduce(entry.window), entry.patch, change);
        const cv::Scalar mean = cv::mean(change);
        const int altered = cv::countNonZero(change.reshape(1) > 24);
        if (entry.uses >= refresh + 5 * camera || std::max({mean[0], mean[1], mean[2]}) > 5 || altered > 60) {
            entry.box = {};
            continue;
        }
        ++entry.uses;
        entry.fresh = true;
        return entry.outline;
    }
    const cv::Rect window = cv::Rect(box.x-span/4, box.y-span/4, box.width+span/2, box.height+span/2) &
        cv::Rect({}, color.size());
    if (window.empty()) return {};
    ++computed;
    entries.push_back({camera, 0, true, box, window, reduce(window), silhouette(color, seed)});
    return entries.back().outline;
}

static double overlap(const Polygon &first, const std::vector<Polygon> &others, std::vector<cv::Point2d> &cells) {
    constexpr double step = 0.002;
    size_t total = 0;
    cells.clear();
    if (first.size() < 3) return 0;
    cv::Point2f low = first[0], high = first[0];
    for (const auto &point : first) {
        low = {std::min(low.x, point.x), std::min(low.y, point.y)};
        high = {std::max(high.x, point.x), std::max(high.y, point.y)};
    }
    if (high.x - low.x > 1 || high.y - low.y > 1) return 0;
    for (double x = low.x; x <= high.x; x += step)
        for (double y = low.y; y <= high.y; y += step) {
            cv::Point2f point(x, y);
            if (cv::pointPolygonTest(first, point, false) < 0) continue;
            ++total;
            if (std::all_of(others.begin(), others.end(), [&](const Polygon &other) {
                return cv::pointPolygonTest(other, point, false) >= 0;
            })) cells.emplace_back(x, y);
        }
    return total ? double(cells.size()) / total : 0;
}

static Polygon flat(const std::vector<cv::Point3d> &points) {
    Polygon result;
    for (const auto &point : points) result.emplace_back(point.x, point.y);
    return result;
}

static cv::Point2d centroid(const std::vector<cv::Point2f> &contour) {
    const auto moments = cv::moments(contour);
    if (std::abs(moments.m00) < 1e-9) return {NAN, NAN};
    return {moments.m10 / moments.m00, moments.m01 / moments.m00};
}

static void fitBox(const std::vector<cv::Point2d> &cells, Object &object) {
    Eigen::Vector2d mean = Eigen::Vector2d::Zero();
    for (const auto &cell : cells) mean += Eigen::Vector2d(cell.x, cell.y);
    mean /= cells.size();
    Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero();
    for (const auto &cell : cells) {
        Eigen::Vector2d offset = Eigen::Vector2d(cell.x, cell.y) - mean;
        covariance += offset * offset.transpose();
    }
    const Eigen::Matrix2d vectors = Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d>(covariance).eigenvectors();
    const Eigen::Vector2d major = vectors.col(1), minor(-major.y(), major.x());
    Eigen::Vector2d low(INFINITY, INFINITY), high(-INFINITY, -INFINITY);
    for (const auto &cell : cells) {
        Eigen::Vector2d local(major.dot(Eigen::Vector2d(cell.x, cell.y)), minor.dot(Eigen::Vector2d(cell.x, cell.y)));
        low = low.cwiseMin(local);
        high = high.cwiseMax(local);
    }
    const Eigen::Vector2d middle = 0.5 * (low + high);
    const Eigen::Vector2d center = major * middle.x() + minor * middle.y();
    object.yaw = std::atan2(major.y(), major.x());
    if (object.yaw <= -CV_PI/2) object.yaw += CV_PI;
    if (object.yaw > CV_PI/2) object.yaw -= CV_PI;
    object.size = {high.x() - low.x(), high.y() - low.y(), object.height};
    object.center = {center.x(), center.y(), object.height / 2};
}

ObjectLocalizer::ObjectLocalizer(ObjectOptions settings, const Points &markers) : options(settings) {
    options.validate();
    std::vector<cv::Point2f> corners;
    for (const auto &[id, point] : markers) corners.emplace_back(point.x, point.y);
    if (corners.size() >= 3) cv::convexHull(corners, polygon);
    if (polygon.size() < 3) throw std::invalid_argument("workspace needs at least three markers");
}

void ObjectLocalizer::prepare(const View &view) {
    if (!slopes.empty() && cached_lens.size == view.lens.size && cached_lens.matrix == view.lens.matrix &&
        cached_lens.distortion == view.lens.distortion && cached_pose.isApprox(view.pose, 1e-6)) return;
    cached_lens = view.lens;
    cached_pose = view.pose;
    std::vector<cv::Point2d> pixels;
    for (int row = 0; row < view.lens.size.height; ++row)
        for (int col = 0; col < view.lens.size.width; ++col) pixels.emplace_back(col, row);
    const auto rays = directions(pixels, view);
    slopes.create(view.lens.size, CV_32F);
    workspace = cv::Mat::zeros(view.lens.size, CV_8U);
    const auto &origin = view.pose.translation();
    for (size_t index = 0; index < rays.size(); ++index) {
        const auto &ray = rays[index];
        cv::Point pixel = pixels[index];
        slopes.at<float>(pixel) = ray.z();
        if (ray.z() >= -0.1) continue;
        Eigen::Vector3d hit = origin - ray * (origin.z() / ray.z());
        workspace.at<uint8_t>(pixel) =
            cv::pointPolygonTest(polygon, {float(hit.x()), float(hit.y())}, true) >= -options.border_m;
    }
}

bool ObjectLocalizer::onMarker(const cv::Mat &color, const std::vector<cv::Point> &outline) {
    const cv::Rect box = cv::boundingRect(outline);
    const int margin = std::max(40, std::max(box.width, box.height));
    const cv::Rect window = cv::Rect(box.x-margin, box.y-margin, box.width+2*margin, box.height+2*margin) &
        cv::Rect({}, color.size());
    cv::Mat gray;
    cv::cvtColor(color(window), gray, cv::COLOR_BGR2GRAY);
    const cv::Point2f middle(box.x + box.width/2.0f - window.x, box.y + box.height/2.0f - window.y);
    for (const auto &corners : detector.readable(gray)) {
        const cv::Point2f center = (corners[0] + corners[1] + corners[2] + corners[3]) * 0.25f;
        std::vector<cv::Point2f> paper;
        for (const auto &corner : corners) paper.push_back(center + (corner - center) * 1.5f);
        if (cv::pointPolygonTest(paper, middle, false) >= 0) return true;
    }
    return false;
}

std::vector<Object> ObjectLocalizer::localize(const cv::Mat &depth, const View &primary, const View *secondary) {
    if (!primary.lens.valid() || depth.type() != CV_16UC1 || depth.size() != primary.lens.size ||
        primary.color.size() != depth.size() || primary.color.type() != CV_8UC3)
        throw std::invalid_argument("incompatible RGB-D frame or CameraInfo");
    if (secondary && (!secondary->lens.valid() || secondary->color.size() != secondary->lens.size ||
                      secondary->color.type() != CV_8UC3)) secondary = nullptr;
    prepare(primary);
    cache.begin();
    cv::Mat heights(depth.size(), CV_32F, cv::Scalar(NAN));
    const double origin = primary.pose.translation().z();
    for (int row = 0; row < depth.rows; ++row)
        for (int col = 0; col < depth.cols; ++col)
            if (workspace.at<uint8_t>(row, col) && depth.at<uint16_t>(row, col))
                heights.at<float>(row, col) = origin + slopes.at<float>(row, col) * depth.at<uint16_t>(row, col) * options.scale;

    constexpr int stride = 8;
    const int reach = options.table_window_px / 2 / stride;
    cv::Mat coarse((depth.rows + stride - 1) / stride, (depth.cols + stride - 1) / stride, CV_32F);
    for (int row = 0; row < coarse.rows; ++row)
        for (int col = 0; col < coarse.cols; ++col)
            coarse.at<float>(row, col) = heights.at<float>(row * stride, col * stride);
    cv::Mat excess = cv::Mat::zeros(depth.size(), CV_8U);
    for (int row = 0; row < coarse.rows; ++row)
        for (int col = 0; col < coarse.cols; ++col) {
            const cv::Rect tile = cv::Rect(col*stride, row*stride, stride, stride) & cv::Rect({}, depth.size());
            if (!cv::countNonZero(workspace(tile))) continue;
            std::vector<double> values;
            for (int y = std::max(0, row-reach); y <= std::min(coarse.rows-1, row+reach); y += 2)
                for (int x = std::max(0, col-reach); x <= std::min(coarse.cols-1, col+reach); x += 2)
                    if (std::isfinite(coarse.at<float>(y, x))) values.push_back(coarse.at<float>(y, x));
            if (values.size() < 30) continue;
            const double table = quantile(values, 0.4);
            for (int y = tile.y; y < tile.br().y; ++y)
                for (int x = tile.x; x < tile.br().x; ++x)
                    if (heights.at<float>(y, x) - table > options.min_excess_m) excess.at<uint8_t>(y, x) = 255;
        }
    cv::morphologyEx(excess, excess, cv::MORPH_OPEN, ellipse(2));
    cv::morphologyEx(excess, excess, cv::MORPH_CLOSE, ellipse(2));
    std::vector<std::vector<cv::Point>> seeds;
    cv::findContours(excess.clone(), seeds, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
    std::sort(seeds.begin(), seeds.end(), [](const auto &left, const auto &right) {
        return cv::contourArea(left) > cv::contourArea(right);
    });

    std::vector<Object> objects;
    for (const auto &seed : seeds) {
        if (int(objects.size()) >= options.max_objects || cv::contourArea(seed) < 60) break;
        Object object;
        object.outline = cache.outline(primary.color, seed, 0);
        if (object.outline.empty()) object.outline = seed;

        const cv::Rect box = cv::boundingRect(object.outline);
        const int margin = std::max(10, std::max(box.width, box.height) / 3);
        const cv::Rect window = cv::Rect(box.x-margin, box.y-margin, box.width+2*margin, box.height+2*margin) &
            cv::Rect({}, depth.size());
        cv::Mat mask = cv::Mat::zeros(window.size(), CV_8U), guard, ring;
        cv::fillPoly(mask, std::vector<std::vector<cv::Point>>{object.outline}, 1, cv::LINE_8, 0, -window.tl());
        guard = within(mask, 5);
        ring = within(mask, margin);
        guard |= excess(window);
        std::vector<double> inside, around;
        for (int row = 0; row < window.height; ++row)
            for (int col = 0; col < window.width; ++col) {
                const float height = heights.at<float>(window.y + row, window.x + col);
                if (!std::isfinite(height)) continue;
                if (mask.at<uint8_t>(row, col)) inside.push_back(height);
                else if (ring.at<uint8_t>(row, col) && !guard.at<uint8_t>(row, col)) around.push_back(height);
            }
        if (inside.size() < 40 || around.size() < 40) continue;
        object.table_z = quantile(around, 0.5);
        object.top_z = quantile(inside, 0.95);
        object.height = object.top_z - object.table_z;
        if (object.height < options.min_height_m || object.height > options.max_height_m) continue;
        const auto raised = std::count_if(inside.begin(), inside.end(), [&](double height) {
            return height - object.table_z > options.min_excess_m / 2;
        });
        if (raised < options.min_fill * inside.size()) continue;
        if (object.height < options.marker_height_m && onMarker(primary.color, object.outline)) continue;

        const double middle = object.height / 2;
        const auto outline = slice(object.outline, primary, middle);
        const auto footprint = flat(outline);
        if (footprint.size() < 3) continue;
        auto limits = [&](const std::vector<cv::Point> &contour, const View &camera) {
            return std::vector<Polygon>{flat(slice(contour, camera, object.height * 0.25)),
                                        flat(slice(contour, camera, object.height * 0.75))};
        };
        const auto own = limits(object.outline, primary);
        std::vector<cv::Point2d> cells;
        if (secondary) {
            std::vector<cv::Point> projected;
            for (const auto &pixel : projectPoints(outline, *secondary)) projected.emplace_back(pixel);
            if (projected.size() >= 3) object.second_outline = cache.outline(secondary->color, projected, 1);
            if (!object.second_outline.empty()) {
                const auto other = flat(slice(object.second_outline, *secondary, middle));
                auto levels = limits(object.second_outline, *secondary);
                levels.insert(levels.end(), own.begin(), own.end());
                if (other.size() >= 3) {
                    object.view_gap = cv::norm(centroid(footprint) - centroid(other));
                    if (object.view_gap <= options.max_view_gap_m && overlap(footprint, levels, cells) >= 0.35)
                        object.views = 2;
                }
            }
        }
        if (object.views == 1) {
            object.view_gap = 0;
            object.second_outline.clear();
            overlap(footprint, own, cells);
        }
        if (cells.size() < 20) continue;
        fitBox(cells, object);
        if (object.size.y() < options.min_size_m || object.size.x() > options.max_size_m ||
            cv::pointPolygonTest(polygon, {float(object.center.x()), float(object.center.y())}, true) < -options.border_m)
            continue;
        objects.push_back(std::move(object));
    }
    cache.finish();
    return objects;
}

ObjectTracker::ObjectTracker(double gate_m, double still_m, double gain, int confirm_frames)
    : gate(gate_m), still(still_m), smoothing(gain), confirm(confirm_frames) {
    if (confirm < 1 || confirm > 100 || !(gate > 0 && still > 0 && still <= gate && smoothing > 0 && smoothing <= 1))
        throw std::invalid_argument("invalid object tracking settings");
}

const std::vector<Track> &ObjectTracker::update(const std::vector<Object> &objects, double stamp) {
    std::vector<Track> current;
    std::vector<bool> used(tracks.size());
    for (const auto &object : objects) {
        int match = -1;
        double nearest = gate;
        for (size_t index = 0; index < tracks.size(); ++index) {
            const double distance = (tracks[index].object.center - object.center).head<2>().norm();
            if (!used[index] && distance < nearest) {
                nearest = distance;
                match = int(index);
            }
        }
        Track track;
        if (match < 0) {
            track.id = next++;
        } else {
            used[match] = true;
            track = tracks[match];
        }
        const Object previous = track.object;
        const bool smooth = match >= 0 && nearest < still && previous.views == object.views;
        track.object = object;
        if (smooth) {
            auto blend = [&](auto before, auto after) { return before + smoothing * (after - before); };
            track.object.center = previous.center + smoothing * (object.center - previous.center);
            track.object.size = previous.size + smoothing * (object.size - previous.size);
            track.object.height = blend(previous.height, object.height);
            track.object.top_z = blend(previous.top_z, object.top_z);
            track.object.table_z = blend(previous.table_z, object.table_z);
            track.object.view_gap = blend(previous.view_gap, object.view_gap);
            track.object.yaw = std::remainder(previous.yaw +
                smoothing * std::remainder(object.yaw - previous.yaw, CV_PI), CV_PI);
        }
        track.observations = smooth ? track.observations + 1 : 1;
        track.seen = stamp;
        track.confirmed = ++track.hits >= confirm || track.confirmed;
        current.push_back(track);
    }
    for (size_t index = 0; index < tracks.size(); ++index)
        if (!used[index] && stamp >= tracks[index].seen && stamp - tracks[index].seen < 1.0) {
            tracks[index].hits = std::max(0, tracks[index].hits - 2);
            current.push_back(tracks[index]);
        }
    tracks = std::move(current);
    return tracks;
}
}
