#include "ur10_vision/calibration.hpp"
#include <opencv2/imgproc.hpp>
#include <set>

namespace vision {
bool Lens::valid() const {
    return size.width > 0 && size.height > 0 && model == "plumb_bob" &&
        distortion.size() == 5 && cv::checkRange(cv::Mat(matrix)) &&
        cv::checkRange(cv::Mat(distortion)) && matrix(0,0) > 0 && matrix(1,1) > 0 &&
        matrix(0,2) >= 0 && matrix(0,2) < size.width &&
        matrix(1,2) >= 0 && matrix(1,2) < size.height &&
        matrix(2,2) == 1 && !matrix(0,1) && !matrix(1,0) && !matrix(2,0) && !matrix(2,1);
}

#if CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR < 7
Detector::Detector() : dictionary(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50)),
                       parameters(cv::aruco::DetectorParameters::create()) {
    parameters->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
    parameters->cornerRefinementWinSize = 3;
    parameters->adaptiveThreshWinSizeMax = 45;
}

void Detector::find(const cv::Mat &gray, Detection &found) {
    cv::aruco::detectMarkers(gray, dictionary, found.corners, found.ids, parameters);
}
#else
Detector::Detector() : detector(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50)) {
    auto params = detector.getDetectorParameters();
    params.cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
    params.cornerRefinementWinSize = 3;
    params.adaptiveThreshWinSizeMax = 45;
    detector.setDetectorParameters(params);
}

void Detector::find(const cv::Mat &gray, Detection &found) {
    detector.detectMarkers(gray, found.corners, found.ids);
}
#endif

Corners Detector::readable(const cv::Mat &gray) {
    Detection found;
    find(gray, found);
    return found.corners;
}

Detection Detector::detect(const cv::Mat &gray, const Lens &lens, const Settings &settings) {
    Detection found;
    find(gray, found);
    found.centers = centers(found.corners, found.ids, lens, settings);
    if (!complete(found.centers, settings.fit)) {
        cv::Mat stretched;
        cv::resize(gray, stretched, {}, 1.0, 2.0, cv::INTER_CUBIC);
        Detection alternate;
        find(stretched, alternate);
        for (auto &quad : alternate.corners)
            for (auto &point : quad) point.y = (point.y + 0.5f) / 2 - 0.5f;
        for (size_t index = 0; index < alternate.ids.size(); ++index) {
            int id = alternate.ids[index];
            if (std::count(found.ids.begin(), found.ids.end(), id) ||
                std::count(alternate.ids.begin(), alternate.ids.end(), id) != 1) continue;
            found.ids.push_back(id);
            found.corners.push_back(alternate.corners[index]);
        }
        found.centers = centers(found.corners, found.ids, lens, settings);
    }
    return found;
}

Pixels centers(const Corners &corners, const std::vector<int> &ids,
               const Lens &lens, const Settings &settings) {
    Pixels result;
    std::set<int> seen;
    for (size_t index = 0; index < ids.size(); ++index) {
        int id = ids[index];
        if (!settings.fit.count(id) && !settings.validation.count(id)) continue;
        if (!seen.insert(id).second) {
            result.erase(id);
            continue;
        }
        const auto &quad = corners.at(index);
        if (quad.size() != 4 || !cv::isContourConvex(quad)) continue;
        double edge = INFINITY;
        for (int corner = 0; corner < 4; ++corner)
            edge = std::min(edge, cv::norm(quad[corner] - quad[(corner + 1) % 4]));
        if (edge < settings.min_edge_px) continue;
        std::vector<cv::Point2f> plane;
        cv::undistortPoints(quad, plane, lens.matrix, lens.distortion);
        auto diagonal = [&](int start) {
            auto first = plane[start], last = plane[start + 2];
            return Eigen::Vector3d(first.x, first.y, 1).cross(Eigen::Vector3d(last.x, last.y, 1));
        };
        Eigen::Vector3d center = diagonal(0).cross(diagonal(1));
        if (std::abs(center.z()) < 1e-12) continue;
        center /= center.z();
        std::vector<cv::Point2d> image;
        cv::projectPoints(std::vector<cv::Point3d>{{center.x(), center.y(), 1}},
                          cv::Vec3d(), cv::Vec3d(), lens.matrix, lens.distortion, image);
        if (cv::pointPolygonTest(quad, image.front(), false) >= 0) result[id] = image.front();
    }
    return result;
}
}
