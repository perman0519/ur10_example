#include "ur10_vision/report.hpp"
#include <opencv2/imgproc.hpp>

namespace vision {
YAML::Node transform(const Pose &pose) {
    YAML::Node node;
    Eigen::Quaterniond quaternion(pose.rotation());
    for (int row = 0; row < 4; ++row) {
        YAML::Node line, rotation;
        for (int col = 0; col < 4; ++col) {
            line.push_back(pose.matrix()(row,col));
            if (row < 3 && col < 3) rotation.push_back(pose.matrix()(row,col));
        }
        node["matrix"].push_back(line);
        node["quaternion_xyzw"].push_back(quaternion.coeffs()[row]);
        if (row < 3) {
            node["rotation"].push_back(rotation);
            node["translation_m"].push_back(pose.translation()[row]);
        }
    }
    return node;
}

YAML::Node report(const Tracker &tracker, const Lens &lens, const Settings &settings) {
    YAML::Node node;
    const auto &result = tracker.result;
    node["resolution"] = std::vector<int>{lens.size.width, lens.size.height};
    node["K_row_major"] = std::vector<double>(lens.matrix.val, lens.matrix.val + 9);
    node["D"] = lens.distortion;
    node["distortion_model"] = lens.model;
    node["T_base_cam"] = transform(result.pose);
    node["samples"] = tracker.samples.size();
    node["fit_reprojection_px"] = result.pixels;
    node["fit_table_mm"] = result.table_mm;
    node["mean_px"] = result.mean;
    node["rms_px"] = result.rms;
    node["max_px"] = result.maximum;
    node["translation_std_mm"] = result.std_mm;
    node["max_rotation_deg"] = result.rotation_deg;
    node["validation_mm"] = result.validation_mm;
    node["independent_validation"] = settings.validation.empty() ? "NOT_PERFORMED" :
        (tracker.valid() ? "PASSED" : "NOT_PASSED");
    for (auto [id, point] : result.observed)
        node["image_xy"][id] = std::vector<double>{point.x, point.y};
    return node;
}

void annotate(cv::Mat &image, const Detection &found, const Tracker &tracker,
              const Lens &lens, const Settings &settings, bool valid) {
    if (!found.ids.empty()) cv::aruco::drawDetectedMarkers(image, found.corners, found.ids);
    const auto &result = tracker.result;
    for (auto [id, point] : found.centers) {
        cv::circle(image, point, 4, {0,255,255}, -1);
        if (!result.projected.count(id)) continue;
        auto predicted = result.projected.at(id);
        cv::line(image, point, predicted, {0,0,255}, 2);
        cv::drawMarker(image, predicted, {255,0,255}, cv::MARKER_CROSS, 14, 2);
        cv::putText(image, cv::format("%d: %.2f px", id, cv::norm(point - predicted)),
                    point + cv::Point2d(4,20), cv::FONT_HERSHEY_SIMPLEX, 0.5, {0,255,255}, 2);
    }
    if (!result.projected.empty()) {
        cv::Point3d origin;
        for (auto [id, point] : settings.fit) origin += point * 0.25;
        auto axes = project({{0,origin}, {1,origin + cv::Point3d(0.08,0,0)},
                             {2,origin + cv::Point3d(0,0.08,0)}, {3,origin + cv::Point3d(0,0,0.08)}},
                            result.pose, lens);
        cv::arrowedLine(image, axes[0], axes[1], {0,0,255}, 3);
        cv::arrowedLine(image, axes[0], axes[2], {0,255,0}, 3);
        cv::arrowedLine(image, axes[0], axes[3], {255,0,0}, 3);
        const cv::Point center(62, image.rows - 70);
        cv::circle(image, center, 49, {20,20,20}, -1);
        const cv::Scalar colors[] = {{0,0,255}, {0,255,0}, {255,0,0}};
        for (int index = 0; index < 3; ++index) {
            const auto axis = result.pose.linear().col(index);
            cv::Point delta(cvRound(32 * (axis.x() - axis.y())),
                            cvRound(18 * (axis.x() + axis.y() - 2 * axis.z())));
            cv::arrowedLine(image, center, center + delta, colors[index], 2);
            cv::putText(image, std::string(1, "XYZ"[index]), center + delta,
                        cv::FONT_HERSHEY_SIMPLEX, 0.45, colors[index], 1);
        }
        cv::putText(image, "Optical / base", {6, image.rows - 6},
                    cv::FONT_HERSHEY_SIMPLEX, 0.43, {255,255,255}, 1);
    }
    std::string label = tracker.state + " " + std::to_string(tracker.samples.size()) + "/" +
        std::to_string(settings.samples) + (valid ? " VALID" : " INVALID");
    cv::rectangle(image, {0,0}, {image.cols, 32}, {20,20,20}, -1);
    cv::putText(image, label, {10,23}, cv::FONT_HERSHEY_SIMPLEX, 0.6, {255,255,255}, 1);
}
}
