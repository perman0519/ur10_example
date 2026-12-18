#pragma once
#include "controller.hpp"

namespace ur10 {
inline constexpr double plan_step = 0.4;  // s between two points of a plan

struct GripEvent {
    size_t index;  // path point at which the robot rests and the gripper moves
    double width;  // m
};

struct Plan {
    double step = plan_step;
    Path path;
    std::vector<bool> grip;           // the tool carries the box
    std::vector<double> width;        // m, opening of the gripper, empty: it does not move
    std::vector<GripEvent> events;
    std::vector<std::string> phases;
    std::optional<std::string> problem;
    std::optional<Detection> object;  // what the robot points at
    std::optional<Detection> box;     // where it puts it
    Vector3 held = Vector3::Zero();   // middle of the object seen from the fingertips while it is carried

    double seconds() const { return (path.size() - 1) * step; }
    double peakVelocity() const;  // rad/s
};

struct BoxMotion {
    struct Pose {
        Vector3 position;
        std::array<double, 4> rotation;
    };
    std::vector<Pose> box;
    std::array<Vector3, 2> pads;
    double size;  // m, edge of the box
};

// Plans with the tool pointing straight down: pick-and-place, and "go above an object".
class PickPlanner {
public:
    struct Settings {
        Vector3 pick;       // tool position at A, with the gripper also the middle of the object
        double turn;        // rad, base rotation from A to B
        double lift;        // m
        int cycles;
        double cart_speed;  // m/s, peak of the vertical moves
        double object = 0.05;  // m, width of the object between the fingers
    };
    struct Approach {
        double approach, hover;  // m
        bool go_back;
    };
    struct IntoBox {
        bool powered;                      // the gripper opens and closes
        bool go_back;
        std::vector<Footprint> obstacles;  // other things on the table
    };

    PickPlanner(Controller &controller, Settings settings) : controller_(controller), settings_(settings) {}

    void setMaxVelocity(double velocity) { max_velocity_ = velocity; }
    Plan pickAndPlace(const Joints &start);
    Plan pointAt(const Joints &start, const Detection &object, const Approach &approach);
    // The wrist camera hangs over the object, so that its measurement is fresh.
    bool isAbove(const Joints &joints, const Footprint &object);
    // The wrist camera above the object, to measure its place.
    Plan lookAt(const Joints &start, const Detection &object, const std::vector<Footprint> &obstacles);
    // Grips a flat object, turns it upright and lowers it into an open box.
    Plan intoBox(const Joints &start, const Detection &object, const Detection &box, const IntoBox &how);
    BoxMotion boxMotion(const Plan &plan);

private:
    enum class Route { direct, turn_first, fold_first };  // order of the base turn and the other joints
    using Option = std::function<Plan()>;

    static Route reversed(Route route);
    Controller::IkResult ik(const Joints &seed, const Vector3 &position, const Rotation &rotation, int iterations = 60);
    Rotation rotationAt(const Joints &joints);
    Vector3 positionAt(const Joints &joints);
    Plan best(const std::vector<Option> &options);
    Path jointMove(const Joints &from, const Joints &to) const;
    Path travel(const Joints &from, const Joints &to, Route route) const;
    Path vertical(const Joints &from, double height, Plan &plan);
    struct Goal {
        Vector3 tool;  // fingertips
        Rotation rotation;
    };
    std::vector<Joints> poses(const Goal &goal, const Joints &near);
    Plan pickOption(const Joints &start, const Joints &seed, Route route);
    Plan pointOption(const Joints &start, const Joints &seed, Route route, const Detection &object,
                     const Approach &approach);

    Controller &controller_;
    const Settings settings_;
    double max_velocity_ = 0.1;  // rad/s
};
}
