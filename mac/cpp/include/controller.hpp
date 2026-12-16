#pragma once
#include "common.hpp"
#include "detection.hpp"
#include "object_stream.hpp"
#include <array>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>
#include <mujoco/mujoco.h>

namespace ur10 {
using Path = std::vector<Joints>;
using Vector3 = Eigen::Vector3d;
using Rotation = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;

struct ModelDeleter {
    void operator()(mjModel *model) const { mj_deleteModel(model); }
};
struct DataDeleter {
    void operator()(mjData *data) const { mj_deleteData(data); }
};
using ModelPointer = std::unique_ptr<mjModel, ModelDeleter>;
using DataPointer = std::unique_ptr<mjData, DataDeleter>;

inline const std::array<std::string, 6> joint_names{
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"};
inline constexpr double demo_step = 0.2;  // s between two points of the demo

ModelPointer loadModel(const std::string &scene);
int findId(const mjModel &model, mjtObj type, const std::string &name);
std::array<double, 4> quaternion(const double *matrix);

Path demoPath(const Joints &start, double amplitude_deg, double duration, double step = demo_step);

struct Pose {
    Joints joints;
    size_t point;  // index of the path point this pose leads to
};
std::vector<Pose> interpolate(const Path &path, double step);

// The scene with the real robot and the green target robot. No window and no network, so it can be tested alone.
class Controller {
public:
    using Problem = std::optional<std::string>;

    struct IkOptions {
        int iterations;
        double position_tolerance, rotation_tolerance;  // m, rad
        double damping;  // added to the diagonal of J J^T
        std::function<Joints(const Joints &joints, const Joints &step)> advance;  // applies one limited step
    };
    struct IkResult {
        Joints joints;
        double error;  // m
    };

    explicit Controller(double lowest = 0.05);

    mjModel &model() { return *model_; }
    mjData &data() { return *data_; }
    const std::optional<Joints> &real() const { return real_; }
    const Joints &target() const { return target_; }
    const double *toolPosition() const { return data_->site_xpos + 3 * tool_; }

    void setReal(const Joints &joints) { real_ = joints; }
    void setTarget(const Joints &joints) { target_ = joints; }
    void apply();
    void snapMarker();
    void resetTarget();
    bool slidersMoved() const;
    void applySliders();
    bool markerSelected(const mjvPerturb &perturb) const { return perturb.active && perturb.select == marker_body_; }
    double followMarker();  // IK towards the dragged marker, returns the remaining distance (m)

    IkResult solve(const Joints &seed, const Vector3 &position, const std::array<double, 4> &rotation,
                   const IkOptions &options);
    void placeTarget(const Joints &joints);  // forward kinematics only
    Vector3 tool() const { return Vector3(toolPosition()); }
    Rotation toolRotation() const { return Rotation(data_->site_xmat + 9 * tool_); }

    Problem checkTarget() const;
    Problem checkMove(const Joints &from, const Joints &to);
    Problem checkPath(const Path &path, double step = demo_step);

    bool blocks(const Position &camera, const Footprint &object) const;
    bool hides(const std::optional<Position> &camera, const Footprint &object) const;

    // While this object lives, the walls of workspace.xml need more clearance.
    class WallClearance {
    public:
        WallClearance(Controller &controller, std::optional<double> clearance);
        ~WallClearance();
        WallClearance(const WallClearance &) = delete;
        WallClearance &operator=(const WallClearance &) = delete;

    private:
        mjModel &model_;
        std::vector<mjtNum> geoms_, bodies_;
    };

private:
    std::string bodyName(int geom) const;
    std::vector<std::string> collisions() const;
    void filterCollisions();
    bool covers(const Footprint &object) const;

    ModelPointer model_;
    DataPointer data_;
    std::array<int, 6> real_address_, target_address_, target_dof_;
    Joints lower_, upper_;
    int tool_, real_tool_, marker_body_, marker_;
    std::vector<int> height_bodies_, hand_bodies_, ghost_geoms_;
    double lowest_;
    std::optional<Joints> real_;
    Joints target_;
    std::vector<mjtNum> sliders_;
};
}
