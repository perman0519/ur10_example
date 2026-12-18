#include "ur10_classifier/status.hpp"
#include <array>
#include <sstream>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

namespace classifier {
namespace {
template <size_t count>
std::array<double, count> numbers(const YAML::Node &node) {
    std::istringstream text(node.as<std::string>());
    std::array<double, count> values;
    for (double &value : values)
        if (!(text >> value)) throw std::runtime_error("expected " + std::to_string(count) + " numbers");
    return values;
}
}

Status parseStatus(const std::string &text) {
    const YAML::Node data = YAML::Load(text);
    if (!data["stamp_ns"]) return {};
    Status status{data["stamp_ns"].as<int64_t>(), {}};
    for (const auto &entry : data["objects"]) {
        const auto position = numbers<3>(entry["xyz_mm"]), size = numbers<3>(entry["size_mm"]);
        const auto box = numbers<4>(entry["box_px"]);
        status.objects.push_back({entry["id"].as<int64_t>(), cv::Rect(box[0], box[1], box[2], box[3]),
                                  position[0] / 1000, position[1] / 1000, size[2] / 1000,
                                  entry["name"] ? std::optional(entry["name"].as<std::string>()) : std::nullopt});
    }
    return status;
}
}
