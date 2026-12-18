#include "pick_plan.hpp"
#include <algorithm>
#include <format>
#include <Eigen/Geometry>

namespace ur10 {
namespace {
constexpr double grip_pause = 2.0, gripper_pause = 0.8;  // s without and with a gripper
constexpr double wall_clearance = 0.06;   // m preferred distance to the walls, the hard limit stays 3 cm
constexpr double lower_approaches[] = {0.12, 0.09, 0.07, 0.05, 0.03, 0.02};  // m
constexpr double max_seconds = 350;       // the robot bridge allows 360 s
constexpr double reach_tolerance = 1e-3;  // m
constexpr double box_half = 0.04;         // m, without a gripper

// Smoothstep from 0 to 1 without the first sample, for a move of this length.
std::vector<double> profile(double seconds) {
    const int count = std::max(2, static_cast<int>(std::ceil(seconds / plan_step)));
    std::vector<double> result;
    for (int index = 1; index <= count; ++index) {
        const double x = static_cast<double>(index) / count;
        result.push_back(x * x * (3 - 2 * x));
    }
    return result;
}

Path pause(const Joints &joints, double seconds) {
    return Path(static_cast<size_t>(std::nearbyint(seconds / plan_step)), joints);
}

// Both arm configurations with the tool pointing down, the one with the smallest base turn first.
std::vector<Joints> seeds(double pan, const Joints &start) {
    std::vector<Joints> result;
    for (int turns : {-1, 0, 1})
        result.push_back(Joints{{pan + turns * 2 * pi, -pi / 2, pi / 2, -pi / 2, -pi / 2, 0}});
    for (int turns : {-1, 0, 1})
        result.push_back(Joints{{pan + turns * 2 * pi + pi, -pi / 2, -pi / 2, -pi / 2, pi / 2, 0}});
    std::erase_if(result, [](const Joints &seed) { return std::abs(seed[0]) >= 2 * pi; });
    std::ranges::stable_sort(result, {}, [&](const Joints &seed) { return std::abs(seed[0] - start[0]); });
    if (result.size() > 3) result.resize(3);
    return result;
}

// The same pose with every wrist joint within half a turn of the start.
Joints unwind(Joints joints, const Joints &start) {
    for (int joint = 3; joint < 6; ++joint)
        joints[joint] -= 2 * pi * std::nearbyint((joints[joint] - start[joint]) / (2 * pi));
    return joints;
}

void append(Plan &plan, const Path &path, bool grip, const std::string &phase) {
    plan.path.insert(plan.path.end(), path.begin(), path.end());
    plan.grip.insert(plan.grip.end(), path.size(), grip);
    plan.phases.insert(plan.phases.end(), path.size(), phase);
}

Plan startingAt(const Joints &start) {
    Plan plan;
    append(plan, {start}, false, "start");
    return plan;
}
}

double Plan::peakVelocity() const {
    double peak = 0;
    for (size_t index = 1; index < path.size(); ++index)
        peak = std::max(peak, (path[index] - path[index - 1]).cwiseAbs().maxCoeff() / step);
    return peak;
}

PickPlanner::Route PickPlanner::reversed(Route route) {
    if (route == Route::turn_first) return Route::fold_first;
    if (route == Route::fold_first) return Route::turn_first;
    return Route::direct;
}

Controller::IkResult PickPlanner::ik(const Joints &seed, const Vector3 &position, const Rotation &rotation,
                                     int iterations) {
    return controller_.solve(seed, position, quaternion(rotation.data()),
                             {iterations, 2e-5, 2e-4, 1e-4, [](const Joints &joints, const Joints &step) {
        return Joints(joints + step.cwiseMax(-0.2).cwiseMin(0.2));
    }});
}

Rotation PickPlanner::rotationAt(const Joints &joints) {
    controller_.placeTarget(joints);
    return controller_.toolRotation();
}

Vector3 PickPlanner::positionAt(const Joints &joints) {
    controller_.placeTarget(joints);
    return controller_.tool();
}

// The first option that keeps the preferred distance to the walls, else the first that keeps the normal one.
// Without any, the first option with the reason as its problem.
Plan PickPlanner::best(const std::vector<Option> &options) {
    std::vector<Plan> plans;
    std::optional<std::string> reason;
    for (const std::optional<double> clearance : {std::optional(wall_clearance), std::optional<double>()}) {
        for (size_t index = 0; index < options.size(); ++index) {
            if (index == plans.size()) plans.push_back(options[index]());
            const Plan &plan = plans[index];
            auto problem = plan.problem;
            if (!problem) {
                const Controller::WallClearance distance(controller_, clearance);
                problem = controller_.checkPath(plan.path, plan_step, plan.width);
            }
            if (!problem) return plan;
            if (!clearance && !reason) reason = problem;
        }
    }
    plans[0].problem = std::format("{} (none of {} paths is clear)", *reason, options.size());
    return plans[0];
}

// ---------------- segments ----------------
Path PickPlanner::jointMove(const Joints &from, const Joints &to) const {
    const double distance = (to - from).cwiseAbs().maxCoeff();
    Path path;
    for (double x : profile(std::max(0.8, 1.5 * distance / max_velocity_))) path.push_back(from + (to - from) * x);
    return path;
}

// Turning or folding first keeps the arm from folding while it faces the wall.
Path PickPlanner::travel(const Joints &from, const Joints &to, Route route) const {
    if (route == Route::direct) return jointMove(from, to);
    Joints middle = route == Route::turn_first ? from : to;
    middle[0] = route == Route::turn_first ? to[0] : from[0];
    Path path = jointMove(from, middle);
    const Path rest = jointMove(middle, to);
    path.insert(path.end(), rest.begin(), rest.end());
    return path;
}

Path PickPlanner::vertical(const Joints &from, double height, Plan &plan) {
    const Vector3 position = positionAt(from);
    const Rotation rotation = rotationAt(from);
    Path path;
    Joints joints = from;
    for (double x : profile(std::max(0.8, 1.5 * std::abs(height) / settings_.cart_speed))) {
        const auto result = ik(joints, position + Vector3(0, 0, height * x), rotation);
        if (result.error > reach_tolerance && !plan.problem)
            plan.problem = std::format("IK failed on vertical move ({:.1f} mm)", result.error * 1000);
        joints = result.joints;
        path.push_back(joints);
    }
    return path;
}

// ---------------- pick and place ----------------
Plan PickPlanner::pickAndPlace(const Joints &start) {
    const double pan = std::atan2(-settings_.pick.y(), -settings_.pick.x());  // pan = 0 reaches along -x
    std::vector<Option> options;
    for (const auto &seed : seeds(pan, start))
        for (Route route : {Route::direct, Route::turn_first, Route::fold_first})
            options.push_back([=, this] { return pickOption(start, seed, route); });
    return best(options);
}

Plan PickPlanner::pickOption(const Joints &start, const Joints &seed, Route route) {
    Plan plan = startingAt(start);
    const auto above = ik(seed, settings_.pick + Vector3(0, 0, settings_.lift), rotationAt(seed), 200);
    const Joints first = unwind(above.joints, start);
    if (above.error > reach_tolerance)
        plan.problem = std::format("pick point not reachable ({:.0f} mm off)", above.error * 1000);

    const bool gripper = controller_.hasGripper();
    double width = controller_.realWidth();
    auto add = [&](const Path &path, bool grip, const std::string &phase) {
        append(plan, path, grip, phase);
        if (gripper) plan.width.resize(plan.path.size(), width);
    };
    auto last = [&] { return plan.path.back(); };
    auto grip = [&](double command, double reached, const std::string &phase) {
        const size_t first = plan.path.size();
        const double before = width;
        width = reached;
        if (gripper) plan.events.push_back({first, command});
        add(pause(last(), gripper ? gripper_pause : grip_pause), false, phase);
        if (gripper)
            for (size_t index = first; index < plan.path.size(); ++index)
                plan.width[index] = before + (reached - before) * (index + 1 - first) / (plan.path.size() - first);
    };
    auto release = [&](const std::string &phase) { grip(widest_grip, widest_grip, phase); };
    if (gripper) plan.width.assign(plan.path.size(), width);
    Joints turn = Joints::Zero();
    turn[0] = settings_.turn;
    add(travel(start, first, route), false, "to start of pick");
    if (gripper) release("open");
    for (int cycle = 1; cycle <= settings_.cycles; ++cycle)
        for (const auto &[from, to, sign] : {std::tuple{"A", "B", 1.0}, {"B", "A", -1.0}}) {
            const std::string tag = std::format("cycle {}/{}: ", cycle, settings_.cycles);
            add(vertical(last(), -settings_.lift, plan), false, tag + "down to " + from);
            grip(0, settings_.object, tag + "grip at " + from);
            add(vertical(last(), settings_.lift, plan), true, tag + "lift");
            add(jointMove(last(), last() + sign * turn), true, tag + "turn " + from + "->" + to);
            add(vertical(last(), -settings_.lift, plan), true, tag + "down to " + to);
            release(tag + "release at " + to);
            add(vertical(last(), settings_.lift, plan), false, tag + "lift");
        }
    add(travel(last(), start, reversed(route)), false, "return");
    add(pause(start, 1.0), false, "done");
    if (plan.seconds() > max_seconds && !plan.problem)
        plan.problem = std::format("demo is {:.0f} s > {:.0f} s: fewer --cycles, higher --zspeed / --speed",
                                   plan.seconds(), max_seconds);
    return plan;
}

// The virtual box is between the fingertips (without a gripper: under the flange) while it is carried and otherwise stays where it was put down.
BoxMotion PickPlanner::boxMotion(const Plan &plan) {
    const bool gripper = controller_.hasGripper();
    const double half = gripper ? settings_.object / 2 : box_half, below = gripper ? 0 : half;
    auto carried = [&](const Joints &joints) {
        const Rotation rotation = rotationAt(joints);
        return BoxMotion::Pose{positionAt(joints) + rotation.col(2) * below, quaternion(rotation.data())};
    };
    BoxMotion motion;
    motion.size = 2 * half;
    const auto first = std::ranges::find(plan.grip, true) - plan.grip.begin();
    auto pose = carried(plan.path[static_cast<size_t>(first) < plan.path.size() ? first : 0]);
    for (size_t index = 0; index < plan.path.size(); ++index) {
        if (plan.grip[index]) pose = carried(plan.path[index]);
        motion.box.push_back(pose);
    }
    const double height = std::max(settings_.pick.z() - below - half, 0.0045) - 0.004;
    const double cosine = std::cos(settings_.turn), sine = std::sin(settings_.turn);
    const Vector3 &pick = settings_.pick;
    motion.pads = {Vector3(pick.x(), pick.y(), height),
                   Vector3(cosine * pick.x() - sine * pick.y(), sine * pick.x() + cosine * pick.y(), height)};
    return motion;
}

// ---------------- go above an object ----------------
// Close to the base a high approach folds the elbow back into the wall: lower approaches, the flipped arm and other
// joint orders are tried until the whole path is clear.
Plan PickPlanner::pointAt(const Joints &start, const Detection &object, const Approach &approach) {
    std::vector<double> heights{approach.approach};
    for (double height : lower_approaches)
        if (height < approach.approach) heights.push_back(height);

    std::vector<Joints> usable;
    std::optional<std::string> reason;
    for (const auto &seed : seeds(std::atan2(-object.y, -object.x), start)) {
        const auto result = ik(seed, {object.x, object.y, object.z + approach.hover}, rotationAt(seed), 200);
        const auto problem = result.error > reach_tolerance
            ? std::optional(std::format("not reachable ({:.0f} mm off)", result.error * 1000))
            : controller_.checkPath({result.joints}, plan_step);
        if (!problem) usable.push_back(seed);
        else if (!reason) reason = problem;
    }
    if (usable.empty()) {
        Plan plan = startingAt(start);
        append(plan, {start}, false, "done");
        const size_t colon = reason->find(": ");
        plan.problem = "no arm pose fits at the object: " +
                       (colon == std::string::npos ? *reason : reason->substr(colon + 2));
        plan.object = object;
        return plan;
    }
    std::vector<Option> options;
    for (const auto &seed : usable)
        for (Route route : {Route::direct, Route::turn_first, Route::fold_first})
            for (double height : heights)
                options.push_back([=, this] {
                    return pointOption(start, seed, route, object, {height, approach.hover, approach.go_back});
                });
    Plan plan = best(options);
    plan.object = object;
    return plan;
}

Plan PickPlanner::pointOption(const Joints &start, const Joints &seed, Route route, const Detection &object,
                              const Approach &approach) {
    Plan plan = startingAt(start);
    const Rotation down = rotationAt(seed);
    const double turn = halfTurn(object.yaw - std::atan2(down(1, 0), down(0, 0)));
    const Rotation rotation = Eigen::AngleAxisd(turn, Vector3::UnitZ()).toRotationMatrix() * down;
    const Vector3 position(object.x, object.y, object.z + approach.hover + approach.approach);

    std::optional<Controller::IkResult> above;
    for (double sign : {1.0, -1.0}) {
        Joints turned = seed;
        turned[5] += sign * turn;
        const auto result = ik(turned, position, rotation, 200);
        if (!above || result.error < above->error) above = result;
    }
    const Joints target = unwind(above->joints, start);
    if (above->error > reach_tolerance)
        plan.problem = std::format("object not reachable ({:.0f} mm off)", above->error * 1000);

    auto add = [&](const Path &path, const std::string &phase) { append(plan, path, false, phase); };
    auto last = [&] { return plan.path.back(); };
    const double rise = position.z() - positionAt(start).z();
    if (rise > 0.01) add(vertical(start, rise, plan), "up first");
    const Path move = travel(last(), target, route);
    double low = INFINITY;
    for (const auto &joints : move) low = std::min(low, positionAt(joints).z());
    if (low < position.z() - 0.02 && !plan.problem)
        plan.problem = std::format("tool would sweep {:.0f} mm below the approach height", 1000 * (position.z() - low));
    add(move, "to above object");
    add(vertical(last(), -approach.approach, plan), "down");
    if (approach.go_back) {
        add(pause(last(), 0.8), "pointing");
        add(vertical(last(), approach.approach, plan), "up");
        add(travel(last(), start, reversed(route)), "return");
    }
    add(pause(last(), 0.4), "done");
    return plan;
}
}
