#include "ur10_bridge/checks.hpp"
#include <cmath>
#include <gtest/gtest.h>

using namespace bridge;

static std::string reason(auto &&action) {
    try {
        action();
    } catch (const Rejected &error) {
        return error.what();
    }
    return "accepted";
}

static Json line(std::initializer_list<double> pan) {
    Json points = Json::array();
    for (double angle : pan) points.push_back({angle, 0, 0, 0, 0, 0});
    return points;
}

TEST(Point, AcceptsSixNumbers) {
    EXPECT_EQ(parsePoint({0.1, -1, 2, 0, 0, 3})[2], 2.0);
}

TEST(Point, RejectsBadValues) {
    auto why = [](const Json &value) { return reason([&] { parsePoint(value); }); };
    EXPECT_EQ(why(Json()), "target must be 6 joint values");
    EXPECT_EQ(why({1, 2, 3}), "target must be 6 joint values");
    EXPECT_EQ(why({1, 2, "x", 4, 5, 6}), "non-numeric target");
    EXPECT_EQ(why({0, 0, NAN, 0, 0, 0}), "NaN/inf in target");
    EXPECT_EQ(why({0, 0, 3.2, 0, 0, 0}), "elbow_joint = 183.3 deg out of range");
    EXPECT_EQ(why({-6.2, 0, 0, 0, 0, 0}), "accepted");
}

TEST(Trajectories, RejectsUnsafeMotion) {
    auto why = [](const Json &points, const Json &dt) { return reason([&] { parseTrajectory(points, dt, 1.0); }); };
    EXPECT_EQ(why(line({0, 0.05, 0.05}), 0.1), "accepted");
    EXPECT_EQ(why(line({0, 0}), Json()), "dt missing");
    EXPECT_EQ(why(line({0, 0}), 1.0), "dt must be 0.02..0.5 s");
    EXPECT_EQ(why(line({0}), 0.1), "need 2..1500 points");
    EXPECT_EQ(why(Json(1000, {0, 0, 0, 0, 0, 0}), 0.5), "longer than 360 s");
    EXPECT_EQ(why(line({0, 7}), 0.1), "point 1: shoulder_pan_joint = 401.1 deg out of range");
    EXPECT_EQ(why(line({0, 0.2, 0.2}), 0.1), "114.6 deg/s > limit 57.3 deg/s");
    EXPECT_EQ(why(line({0, 0.05}), 0.1), "must end at rest");
}

TEST(Trajectories, StartsAtTheRobot) {
    const auto trajectory = parseTrajectory(line({0.1, 0.1}), 0.1, 1.0);
    EXPECT_EQ(reason([&] { checkStart(trajectory, {0.11, 0, 0, 0, 0, 0}); }), "accepted");
    EXPECT_EQ(reason([&] { checkStart(trajectory, {0, 0, 0, 0, 0, 0}); }), "starts 5.7 deg away from current pose");
}

TEST(Trajectories, VelocitiesAreCentralDifferences) {
    const auto velocities = parseTrajectory(line({0, 0.05, 0.1, 0.1}), 0.1, 1.0).velocities();
    EXPECT_DOUBLE_EQ(velocities[0][0], 0);
    EXPECT_DOUBLE_EQ(velocities[1][0], 0.5);
    EXPECT_DOUBLE_EQ(velocities[2][0], 0.25);
    EXPECT_DOUBLE_EQ(velocities[3][0], 0);
}

TEST(Grips, RejectsBadCommands) {
    auto why = [](const Json &value) { return reason([&] { parseGrip(value); }); };
    EXPECT_EQ(why({{"width", 0.05}, {"force", 20}}), "accepted");
    EXPECT_EQ(why({{"width", 0.05}}), "grip needs width (m) and force (N)");
    EXPECT_EQ(why({{"width", 0.12}, {"force", 20}}), "grip width must be 0..110 mm");
    EXPECT_EQ(why({{"width", 0.05}, {"force", 50}}), "grip force must be 3..40 N");
    EXPECT_EQ(why({{"width", NAN}, {"force", 20}}), "grip width must be 0..110 mm");
}

TEST(Grips, HappenOnlyAtRest) {
    const auto trajectory = parseTrajectory(line({0, 0.05, 0.05, 0.1, 0.1}), 0.1, 1.0);
    auto why = [&](std::vector<int> indices) {
        Json grips = Json::array();
        for (int index : indices) grips.push_back({{"index", index}, {"width", 0.05}, {"force", 20}});
        return reason([&] { parseGrips(Json::parse(grips.dump()), trajectory); });
    };
    EXPECT_EQ(reason([&] { parseGrips(Json(), trajectory); }), "accepted");
    EXPECT_EQ(why({2, 4}), "accepted");
    EXPECT_EQ(why({3}), "point 3: the robot must rest while the gripper moves");
    EXPECT_EQ(why({4, 2}), "grip index 2 out of order");
    EXPECT_EQ(why({0}), "grip index 0 out of order");
    EXPECT_EQ(why({5}), "grip index 5 out of order");
}
