#include "ur10_vision/depth_bias.hpp"
#include <opencv2/imgcodecs.hpp>
#include <iostream>
#include <numeric>

using namespace vision;

int main(int argc, char **argv) {
    if (argc < 5) {
        std::cerr << "check_depth_bias calibration.yaml table_markers.yaml frame001.png ...\n";
        return 2;
    }
    auto data = YAML::LoadFile(argv[1]);
    auto table = YAML::LoadFile(argv[2]);
    if (!data["valid"].as<bool>()) return 2;
    auto size = data["resolution"].as<std::array<int,2>>();
    auto matrix = data["K_row_major"].as<std::array<double,9>>();
    Lens lens{{size[0],size[1]}, cv::Matx33d(matrix.data()), data["D"].as<std::vector<double>>(),
              data["distortion_model"].as<std::string>()};
    Pose pose = Pose::Identity();
    for (int row = 0; row < 4; ++row)
        for (int col = 0; col < 4; ++col)
            pose.matrix()(row,col) = data["T_base_cam"]["matrix"][row][col].as<double>();
    Points markers;
    std::map<int, cv::Point> pixels;
    for (auto entry : table["fit"]) {
        int id = entry.first.as<int>();
        auto xyz = entry.second.as<std::array<double,3>>();
        markers[id] = {xyz[0],xyz[1],xyz[2]};
        auto image = data["image_xy"][id].as<std::array<double,2>>();
        pixels[id] = cv::Point2d(image[0],image[1]);
    }
    DepthBias bias;
    DepthOptions options;
    bias.prepare(lens, pose, markers);
    std::map<int,std::vector<double>> raw, baseline, improved;
    std::map<int,int> refined;
    for (int index = 3; index < argc; ++index) {
        auto depth = cv::imread(argv[index], cv::IMREAD_UNCHANGED);
        if (depth.size() != lens.size || depth.type() != CV_16UC1) return 2;
        if (!bias.finished()) {
            bias.observe(depth, options.scale);
            continue;
        }
        for (auto [id, point] : markers) {
            try {
                auto location = locate(depth, pixels[id], lens, pose, options);
                Eigen::Vector3d target(point.x, point.y, point.z);
                raw[id].push_back((location.base - target).norm() * 1000);
                bias.apply(location, pose);
                baseline[id].push_back((location.base - target).norm() * 1000);
                if (refineMarkerDepth(location, depth, pixels[id], lens, pose, options,
                                      table["marker_size_m"].as<double>())) ++refined[id];
                improved[id].push_back((location.base - target).norm() * 1000);
            } catch (const std::runtime_error &) {
                continue;
            }
        }
    }
    std::cout << "active=" << bias.active() << " holdout axial median mm: "
              << bias.before * 1000 << " -> " << bias.after * 1000 << '\n';
    auto mean = [](const auto &values) {
        return std::accumulate(values.begin(), values.end(), 0.0) / values.size();
    };
    for (auto [id, point] : markers) {
        if (raw[id].empty()) return 2;
        auto &errors = improved[id];
        std::sort(errors.begin(), errors.end());
        std::cout << id << " n=" << raw[id].size() << " refined=" << refined[id]
                  << " mean XYZ mm: " << mean(raw[id]) << " -> " << mean(baseline[id])
                  << " -> " << mean(errors) << " p95=" << errors[std::ceil(errors.size()*0.95)-1]
                  << " max=" << errors.back() << " >5="
                  << (errors.end()-std::upper_bound(errors.begin(), errors.end(), 5.0)) << '\n';
    }
}
