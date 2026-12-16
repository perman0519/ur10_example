#include "ur10_vision/calibration.hpp"
#include <algorithm>
#include <opencv2/core/eigen.hpp>

namespace vision {
Settings::Settings(const YAML::Node &config, const YAML::Node &table) {
    auto positive = [&](const char *key) {
        double value = config[key].as<double>();
        if (!(value > 0 && std::isfinite(value))) throw std::invalid_argument(key);
        return value;
    };
    samples = config["samples"].as<int>();
    movement_frames = config["movement_frames"].as<int>();
    min_visible = config["min_visible"].as<int>();
    restore_frames = config["restore_frames"].as<int>();
    if (min_visible < 2 || restore_frames < 2 || samples < 3 || movement_frames < 2 || table["frame"].as<std::string>() != "base")
        throw std::invalid_argument("samples, movement_frames, min_visible or base frame");
    min_edge_px = positive("min_edge_px");
    outlier_px = positive("outlier_px");
    max_rms_px = positive("max_rms_px");
    max_error_px = positive("max_error_px");
    max_table_mm = positive("max_table_mm");
    max_validation_mm = positive("max_validation_mm");
    max_translation_std_mm = positive("max_translation_std_mm");
    max_rotation_deg = positive("max_rotation_deg");
    min_height_m = positive("min_height_m");
    max_range_m = positive("max_range_m");
    ambiguity_gap_px = positive("ambiguity_gap_px");
    distinct_pose_deg = positive("distinct_pose_deg");
    movement_px = positive("movement_px");
    restore_px = positive("restore_px");
    for (auto group : {"fit", "validation"}) {
        for (auto entry : table[group]) {
            int id = entry.first.as<int>();
            auto xyz = entry.second.as<std::array<double, 3>>();
            if (id < 0 || id >= 50 || fit.count(id) || validation.count(id) ||
                !std::isfinite(xyz[0] + xyz[1] + xyz[2]) ||
                (std::string(group) == "fit" && xyz[2] != 0))
                throw std::invalid_argument("invalid or duplicate table marker");
            auto &points = std::string(group) == "fit" ? fit : validation;
            points[id] = {xyz[0], xyz[1], xyz[2]};
        }
    }
    if (fit.size() != 4) throw std::invalid_argument("four coplanar centers required");
}

Pose relative(const Pose &base_first, const Pose &base_second) {
    return base_first.inverse() * base_second;
}

bool complete(const Pixels &pixels, const Points &points) {
    for (const auto &[id, point] : points)
        if (!pixels.count(id)) return false;
    return true;
}

Pixels project(const Points &points, const Pose &pose, const Lens &lens) {
    Pose inverse = pose.inverse();
    cv::Mat rotation, translation;
    cv::eigen2cv(Eigen::Matrix3d(inverse.rotation()), rotation);
    cv::eigen2cv(Eigen::Vector3d(inverse.translation()), translation);
    std::vector<cv::Point3d> world;
    for (const auto &[id, point] : points) world.push_back(point);
    std::vector<cv::Point2d> image;
    cv::projectPoints(world, rotation, translation, lens.matrix, lens.distortion, image);
    Pixels result;
    size_t index = 0;
    for (const auto &[id, point] : points) result[id] = image[index++];
    return result;
}

static double angle(const Pose &first, const Pose &second) {
    return Eigen::AngleAxisd(relative(first, second).rotation()).angle() * 180 / CV_PI;
}

static double tableError(const Pose &pose, const Lens &lens, cv::Point2d pixel, cv::Point3d point) {
    std::vector<cv::Point2d> ray;
    cv::undistortPoints(std::vector<cv::Point2d>{pixel}, ray, lens.matrix, lens.distortion);
    Eigen::Vector3d direction = pose.linear() * Eigen::Vector3d(ray[0].x, ray[0].y, 1);
    if (std::abs(direction.z()) < 1e-12) return INFINITY;
    double scale = (point.z - pose.translation().z()) / direction.z();
    if (scale <= 0) return INFINITY;
    return 1000 * (pose.translation() + scale * direction -
                   Eigen::Vector3d(point.x, point.y, point.z)).norm();
}

Result estimate(const Pixels &pixels, const Lens &lens, const Settings &settings) {
    Result best;
    best.failure = "missing markers or invalid CameraInfo";
    if (!lens.valid() || !complete(pixels, settings.fit)) return best;
    std::vector<cv::Point3d> world;
    std::vector<cv::Point2d> image;
    for (const auto &[id, point] : settings.fit) {
        world.push_back(point);
        image.push_back(pixels.at(id));
    }
    std::vector<cv::Mat> rotations, translations;
    cv::solvePnPGeneric(world, image, lens.matrix, lens.distortion, rotations, translations,
                        false, cv::SOLVEPNP_IPPE);
    best.failure = "no physically valid IPPE solution";
    std::vector<Result> candidates;
    for (size_t index = 0; index < rotations.size(); ++index) {
        auto &rotation = rotations[index], &translation = translations[index];
        if (!cv::checkRange(rotation) || !cv::checkRange(translation)) continue;
        cv::solvePnPRefineLM(world, image, lens.matrix, lens.distortion, rotation, translation);
        cv::Mat matrix;
        cv::Rodrigues(rotation, matrix);
        Pose inverse = Pose::Identity();
        Eigen::Matrix3d basis;
        Eigen::Vector3d offset;
        cv::cv2eigen(matrix, basis);
        cv::cv2eigen(translation, offset);
        inverse.linear() = basis;
        inverse.translation() = offset;
        Result candidate;
        candidate.pose = inverse.inverse();
        if (!candidate.pose.matrix().allFinite() ||
            candidate.pose.translation().z() < settings.min_height_m ||
            candidate.pose.translation().norm() > settings.max_range_m ||
            candidate.pose.linear()(2,2) >= 0) continue;
        if (!std::all_of(world.begin(), world.end(), [&](auto point) {
            return (inverse * Eigen::Vector3d(point.x, point.y, point.z)).z() > 0;
        })) continue;
        candidate.projected = project(settings.fit, candidate.pose, lens);
        for (auto [id, point] : settings.fit) {
            candidate.observed[id] = pixels.at(id);
            double error = cv::norm(candidate.projected.at(id) - pixels.at(id));
            candidate.pixels[id] = error;
            candidate.mean += error / world.size();
            candidate.rms += error * error / world.size();
            candidate.maximum = std::max(candidate.maximum, error);
            candidate.table_mm[id] = tableError(candidate.pose, lens, pixels.at(id), point);
        }
        candidate.rms = std::sqrt(candidate.rms);
        if (std::isfinite(candidate.rms)) candidates.push_back(candidate);
    }
    if (candidates.empty()) return best;
    std::sort(candidates.begin(), candidates.end(), [](const Result &first, const Result &second) {
        return first.rms < second.rms;
    });
    best = candidates.front();
    if (candidates.size() > 1 && candidates[1].rms - best.rms < settings.ambiguity_gap_px &&
        angle(best.pose, candidates[1].pose) > settings.distinct_pose_deg)
        best.failure = "ambiguous planar pose";
    if (best.rms > settings.max_rms_px || best.maximum > settings.max_error_px)
        best.failure = "reprojection limit";
    for (auto [id, error] : best.table_mm)
        if (!(error <= settings.max_table_mm)) best.failure = "table residual limit";
    return best;
}

Pixels median(const std::vector<Sample> &samples) {
    Pixels result;
    if (samples.empty()) return result;
    for (auto [id, point] : samples.front().centers) {
        std::vector<double> horizontal, vertical;
        for (const auto &sample : samples) {
            if (!sample.centers.count(id)) continue;
            horizontal.push_back(sample.centers.at(id).x);
            vertical.push_back(sample.centers.at(id).y);
        }
        if (horizontal.size() != samples.size()) continue;
        std::sort(horizontal.begin(), horizontal.end());
        std::sort(vertical.begin(), vertical.end());
        result[id] = {horizontal[samples.size()/2], vertical[samples.size()/2]};
    }
    return result;
}

int displaced(const Pixels &pixels, const Pixels &reference, double threshold) {
    int count = 0;
    for (auto [id, point] : reference)
        if (pixels.count(id) && cv::norm(pixels.at(id) - point) > threshold) ++count;
    return count;
}

int steady(const Pixels &pixels, const Pixels &reference, double threshold) {
    int count = 0;
    for (auto [id, point] : reference)
        if (pixels.count(id) && cv::norm(pixels.at(id) - point) <= threshold) ++count;
    return count;
}

Result calibrate(const std::vector<Sample> &samples, const Lens &lens, const Settings &settings) {
    Result result;
    result.failure = "insufficient inliers";
    if (samples.size() < size_t(settings.samples)) return result;
    Pixels reference = median(samples), average;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    for (const auto &sample : samples) {
        if (!complete(sample.centers, settings.fit) ||
            displaced(sample.centers, reference, settings.outlier_px)) return result;
        for (auto [id, point] : reference)
            average[id] += sample.centers.at(id) * (1.0 / samples.size());
        position += sample.pose.translation() / samples.size();
    }
    result = estimate(average, lens, settings);
    if (!result.failure.empty()) return result;
    for (const auto &sample : samples) {
        result.std_mm += (position - sample.pose.translation()).squaredNorm() / samples.size();
        result.rotation_deg = std::max(result.rotation_deg, angle(result.pose, sample.pose));
    }
    result.std_mm = std::sqrt(result.std_mm) * 1000;
    if (!(result.std_mm <= settings.max_translation_std_mm &&
          result.rotation_deg <= settings.max_rotation_deg)) result.failure = "unstable pose";
    for (auto [id, point] : settings.validation) {
        if (!average.count(id)) {
            result.failure = "validation marker missing";
            continue;
        }
        double error = tableError(result.pose, lens, average.at(id), point);
        result.validation_mm[id] = error;
        if (!(error <= settings.max_validation_mm)) result.failure = "independent validation limit";
    }
    return result;
}
}
