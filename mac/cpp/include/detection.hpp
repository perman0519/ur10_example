#pragma once
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace ur10 {
// Box on the table in the robot base frame (m, rad). z is the top of the object, yaw the direction of its long side.
struct Footprint {
    double x = 0, y = 0, z = 0, yaw = 0, length = 0, width = 0;
};

double distance(const Footprint &first, const Footprint &second);

// The object as YOLO outlines it in the picture of one camera.
struct Outline : Footprint {
    int64_t id = 0;
    std::string camera = "C920";
    std::optional<int64_t> match;  // id of the object measured with the depth camera
    std::optional<std::string> name;
    double confidence = 0;
};

struct Detection : Footprint {
    int64_t id = 0;
    std::optional<std::string> name;
    double confidence = 0;
    bool judged = false;  // a missing name is final: not a known class
    int views = 1;
    double gap_mm = 0;
    uint32_t observations = 0;
    bool depth = true;  // measured with the depth camera
    std::vector<Outline> outlines;

    // filled in by ObjectMemory
    std::string source;  // "depth" or the camera that was used
    double first = 0, seen = 0;  // s
    bool hidden = false, settled = false;
};
}
