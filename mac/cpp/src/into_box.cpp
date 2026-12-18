#include "arm_ik.hpp"
#include "pick_plan.hpp"
#include <algorithm>
#include <format>
#include <Eigen/Geometry>

namespace ur10 {
namespace {
constexpr double tool_length = 0.2312;        // m, flange to the closed fingertips
constexpr double tip_clearance = 0.006;       // m above the table while the fingers are open
constexpr double grip_clearance = 0.005;      // m above the table while the fingers hold the object
constexpr double squeeze = 0.010;             // m, the gripper is told to close this much further than the object
constexpr double slide = 0.0;                 // m, grip behind the middle so that more of the object reaches into the box
constexpr double finger_half_width = 0.0165;  // m, widest part that comes over the rim
constexpr double rim_clearance = 0.003;       // m between the fingers and the rim
constexpr double box_clearance = 0.002;       // m the collision check keeps from the box
constexpr double transits[] = {0.22, 0.30, 0.38};  // m, fingertips above the table while travelling, the first that is clear
constexpr double carried_clearance = 0.02;    // m around the carried object
constexpr double spread = 0.03;               // m, wider than the object before and after gripping
constexpr double side_margin = 0.005;         // m on each side between the fingers and the object
constexpr double reach_tolerance = 1e-3;      // m
constexpr double agreement = 8;               // mm between the places of the box in the two fixed cameras
constexpr double pause_time = 1.2;            // s
constexpr double cable_turn = 200 * pi / 180;  // rad, the camera cable would wind around the wrist beyond
constexpr size_t most_poses = 4, most_paths = 60;
const Vector3 camera(-0.043, 0.0275, 0.101);   // m, wrist camera in the flange frame
constexpr double above_distance = 0.05;       // m
constexpr double look_height = 0.32;          // m, fingertips while the camera measures

double biggestTurn(const Joints &from, const Joints &to) {
    return (to - from).cwiseAbs().maxCoeff();
}

Joints nearest(Joints joints, const Joints &to) {
    for (int joint = 0; joint < 6; ++joint)
        if (joint != 2) joints[joint] -= 2 * pi * std::nearbyint((joints[joint] - to[joint]) / (2 * pi));
    return joints;
}

Rotation axes(const Vector3 &x, const Vector3 &z) {
    Rotation result;
    result.col(0) = x;
    result.col(1) = z.cross(x);
    result.col(2) = z;
    return result;
}

void append(Plan &plan, const Path &path, bool held, const std::string &phase) {
    plan.path.insert(plan.path.end(), path.begin(), path.end());
    plan.grip.insert(plan.grip.end(), path.size(), held);
    plan.phases.insert(plan.phases.end(), path.size(), phase);
}

Plan failed(const Joints &start, const std::string &problem) {
    Plan plan;
    append(plan, {start, start}, false, "-");
    plan.problem = problem;
    return plan;
}
}

// Arm poses for a goal that are free of collisions, the closest first.
std::vector<Joints> PickPlanner::poses(const Goal &goal, const Joints &near) {
    std::vector<Joints> result;
    for (const Joints &seed : armPoses(goal.tool - tool_length * goal.rotation.col(2), goal.rotation)) {
        const auto found = ik(seed, goal.tool, goal.rotation, 100);
        if (found.error > reach_tolerance) continue;
        Joints joints = nearest(found.joints, near);
        if (std::abs(joints[5]) > cable_turn) joints[5] -= std::copysign(2 * pi, joints[5]);
        if (std::abs(joints[5]) > cable_turn) continue;
        if (!controller_.checkPath({joints}, plan_step, {controller_.targetWidth()})) result.push_back(joints);
    }
    std::ranges::sort(result, {}, [&](const Joints &joints) { return biggestTurn(near, joints); });
    if (result.size() > most_poses) result.resize(most_poses);
    return result;
}

bool PickPlanner::isAbove(const Joints &joints, const Footprint &object) {
    const Rotation turn = rotationAt(joints);
    const Vector3 tool = positionAt(joints), eye = tool + turn * Vector3(camera.x(), camera.y(), 0);
    return turn(2, 2) < -0.98 && tool.z() > look_height - 0.05 &&
           std::hypot(eye.x() - object.x, eye.y() - object.y) < above_distance;
}

Plan PickPlanner::lookAt(const Joints &start, const Detection &object, const std::vector<Footprint> &obstacles) {
    controller_.setObstacles(obstacles);
    controller_.setTargetWidth(controller_.realWidth());
    const double table = tableHeight(object.x, object.y);
    std::vector<std::pair<double, Plan>> options;
    for (int step = 0; step < 8; ++step) {
        const double yaw = object.yaw + step * pi / 4;
        const Rotation down = axes({std::cos(yaw), std::sin(yaw), 0}, {0, 0, -1});
        Vector3 tool = Vector3(object.x, object.y, table + look_height) - down * Vector3(camera.x(), camera.y(), 0);
        tool.z() = table + look_height;
        for (const Joints &joints : poses({tool, down}, start)) {
            Plan plan;
            append(plan, {start}, false, "start");
            append(plan, jointMove(start, joints), false, "to above the object");
            append(plan, {joints, joints}, false, "measure with the wrist camera");
            options.emplace_back(biggestTurn(start, joints), std::move(plan));
        }
    }
    std::ranges::stable_sort(options, {}, [](const auto &option) { return option.first; });
    std::optional<std::string> reason;
    for (auto &[cost, plan] : options) {
        const auto problem = controller_.checkPath(plan.path, plan_step);
        if (!problem) {
            plan.object = object;
            return plan;
        }
        if (!reason) reason = problem;
    }
    Plan plan = failed(start, "cannot look at the object: " + reason.value_or("no arm pose"));
    plan.object = object;
    return plan;
}

Plan PickPlanner::intoBox(const Joints &start, const Detection &object, const Detection &box, const IntoBox &how) {
    const double open = how.powered ? std::min(widest_grip, object.width + spread) : controller_.realWidth();
    const double closed = how.powered ? object.width : open;
    auto refuse = [&](const std::string &problem) {
        Plan plan = failed(start, problem);
        plan.object = object;
        plan.box = box;
        return plan;
    };
    if (box.views < 2) return refuse("only one camera sees the box");
    if (box.gap_mm > agreement)
        return refuse(std::format("the cameras disagree about the box by {:.0f} mm", box.gap_mm));
    if (object.z > 0.06) return refuse("the object is too tall to be gripped from above");
    if (object.width + 2 * side_margin > std::min(box.length, box.width) + 1e-9 ||
        object.z + 2 * side_margin > std::min(box.length, box.width))
        return refuse("the object does not fit into the box, not even upright");
    if (how.powered && object.width + 2 * side_margin > widest_grip) return refuse("the object is too wide for the gripper");

    std::vector<Footprint> solid = how.obstacles;
    solid.push_back(box);
    controller_.setObstacles(solid, box_clearance);
    controller_.setTargetWidth(open);

    const double table = tableHeight(object.x, object.y), floor = tableHeight(box.x, box.y);
    const double grip_height = how.powered ? table + grip_clearance - fingertipRise(object.width)
                                           : table + tip_clearance - fingertipRise(open);
    const double middle = table + object.z / 2 - grip_height;  // of the object above the closed fingertips
    const Vector3 held(slide, 0, -middle);                      // in the tool frame
    const double rim = floor + box.z;
    const double release_height = rim + finger_half_width + rim_clearance;
    const double hang = object.length / 2 + slide;
    if (release_height - hang < floor + 0.005) return refuse("the object would touch the bottom of the box before it is released");

    // The wrist camera looks away from the box: tool x points down when the object is upright.
    auto carriedClear = [&](const Path &path) -> std::optional<std::string> {
        for (const auto &[joints, point] : interpolate(path, plan_step)) {
            const Rotation turn = rotationAt(joints);
            const Vector3 centre = positionAt(joints) + turn * held;
            for (double a : {-0.5, 0.5})
                for (double b : {-0.5, 0.5})
                    for (double c : {-0.5, 0.5}) {
                        const Vector3 corner = centre + turn * Vector3(a * object.length, b * object.width, c * object.z);
                        if (corner.z() < tableHeight(corner.x(), corner.y()) + carried_clearance) return "the carried object would touch the table";
                        for (const Footprint &other : solid) {
                            const double cosine = std::cos(other.yaw), sine = std::sin(other.yaw);
                            const double x = corner.x() - other.x, y = corner.y() - other.y;
                            if (std::abs(cosine * x + sine * y) < other.length / 2 + carried_clearance &&
                                std::abs(-sine * x + cosine * y) < other.width / 2 + carried_clearance &&
                                corner.z() < tableHeight(other.x, other.y) + other.z + carried_clearance / 2)
                                return "the carried object would touch something on the table";
                        }
                    }
        }
        return std::nullopt;
    };

    struct Option {
        double cost, transit;
        Goal grasp;
        Joints above, upright;
    };
    std::vector<Option> options;
    for (double transit : transits)
      for (double side : {0.0, pi}) {
        const double yaw = object.yaw + side;
        const Vector3 along(std::cos(yaw), std::sin(yaw), 0);
        const Goal grasp{Vector3(object.x, object.y, grip_height) - slide * along, axes(along, {0, 0, -1})};
        Goal above = grasp;
        above.tool.z() = table + transit;
        for (const Joints &first : poses(above, start))
            for (int quarter = 0; quarter < 4; ++quarter) {
                const double heading = box.yaw + quarter * pi / 2;
                const Vector3 ahead(std::cos(heading), std::sin(heading), 0);
                Goal upright{Vector3(box.x, box.y, floor + transit) + middle * ahead, axes({0, 0, -1}, ahead)};
                for (const Joints &second : poses(upright, first))
                    options.push_back({biggestTurn(start, first) + biggestTurn(first, second) + 5 * transit, transit, grasp, first, second});
            }
    }
    if (options.empty()) return refuse("no arm pose reaches both the object and the box");
    std::ranges::stable_sort(options, {}, &Option::cost);
    if (options.size() > most_paths) options.resize(most_paths);

    std::optional<std::string> reason;
    for (const Option &option : options) {
        const double transit = option.transit, above_box = floor + transit;
        Plan plan;
        plan.object = object;
        plan.box = box;
        plan.held = held;
        double width = open;
        auto add = [&](const Path &path, bool carried, const std::string &phase) {
            append(plan, path, carried, phase);
            plan.width.resize(plan.path.size(), width);
        };
        auto last = [&] { return plan.path.back(); };
        auto hold = [&](bool carried, const std::string &phase) {
            add(Path(static_cast<size_t>(pause_time / plan_step), last()), carried, phase);
        };
        auto gripper = [&](double command, double reached, bool carried, const std::string &phase) {
            if (how.powered) plan.events.push_back({plan.path.size(), command});
            width = reached;
            hold(carried, phase);
        };
        add({start}, false, "start");
        const double rise = table + transit - positionAt(start).z();
        if (rise > 0.01) add(vertical(start, rise, plan), false, "up first");
        if (how.powered) gripper(open, open, false, "open");
        add(jointMove(last(), option.above), false, "to above the object");
        add(vertical(last(), grip_height - table - transit, plan), false, "down around the object");
        gripper(how.powered ? object.width - squeeze : 0, closed, true, how.powered ? "grip" : "grip (gripper not connected)");
        add(vertical(last(), table + transit - grip_height, plan), true, "lift");
        const Path over = jointMove(last(), option.upright);
        auto problem = plan.problem ? plan.problem : carriedClear(over);
        if (!problem) {
            add(over, true, "turn it upright over the box");
            add(vertical(last(), release_height - above_box, plan), true, "lower it into the box");
            gripper(open, open, false,
                    how.powered ? "release" : "release (gripper not connected)");
            add(vertical(last(), above_box - release_height, plan), false, "up");
            if (how.go_back) {
                add(jointMove(last(), option.above), false, "return");
                add(jointMove(last(), start), false, "return");
            }
            hold(false, "done");
            problem = plan.problem;
        }
        if (!problem) problem = controller_.checkPath(plan.path, plan_step, plan.width);
        if (!problem) return plan;
        if (!reason) reason = problem;
    }
    return refuse(std::format("{} (none of {} ways is clear)", *reason, options.size()));
}
}
