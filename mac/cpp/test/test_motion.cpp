#include "control_options.hpp"
#include "pick_plan.hpp"
#include "text_panel.hpp"
#include <gtest/gtest.h>

using namespace ur10;

static const Joints home{{radians(-20), radians(-100), radians(57), radians(-47), radians(-90), radians(-45)}};

TEST(Control, FindsCollisionsAndLowTargets) {
    Controller controller;
    EXPECT_EQ(controller.checkTarget(), std::nullopt);
    controller.setTarget(Joints{{0, 0, 0, 0, 0, 0}});
    controller.apply();
    EXPECT_NE(controller.checkTarget(), std::nullopt);
    controller.setTarget(Joints{{0, -pi / 2, 3.1, 0, 0, 0}});
    controller.apply();
    ASSERT_NE(controller.checkTarget(), std::nullopt);
    EXPECT_NE(controller.checkMove(home, Joints::Zero()), std::nullopt);
}

TEST(Control, IkReachesTheDraggedMarker) {
    Controller controller;
    controller.setReal(home);
    controller.resetTarget();
    const int marker = controller.model().body_mocapid[findId(controller.model(), mjOBJ_BODY, "ik_target")];
    controller.data().mocap_pos[3 * marker + 2] += 0.05;
    const double wanted = controller.data().mocap_pos[3 * marker + 2];
    double error = 1;
    for (int frame = 0; frame < 10; ++frame) error = controller.followMarker();
    EXPECT_LT(error, 1e-3);
    EXPECT_NEAR(controller.toolPosition()[2], wanted, 1e-3);
}

TEST(Control, WallClearanceIsTemporary) {
    Controller controller;
    const int wall = findId(controller.model(), mjOBJ_GEOM, "green_wall");
    const double normal = controller.model().geom_margin[wall];
    {
        const Controller::WallClearance more(controller, 0.06);
        EXPECT_DOUBLE_EQ(controller.model().geom_margin[wall], 0.06);
    }
    EXPECT_DOUBLE_EQ(controller.model().geom_margin[wall], normal);
}

TEST(Planning, DemoStartsAndEndsAtTheRobot) {
    const Path path = demoPath(home, 15, 30);
    EXPECT_EQ(path.size(), 151);
    EXPECT_EQ(path.front(), home);
    EXPECT_EQ(path.back(), home);
}

TEST(Planning, StopsAboveTheObject) {
    Controller controller;
    controller.setReal(home);
    PickPlanner planner(controller, {{-0.7, -0.16, 0.3}, radians(-90), 0.15, 1, 0.3});
    planner.setMaxVelocity(1.8);
    Detection object;
    object.x = -0.55;
    object.y = 0.06;
    object.z = 0.025;
    object.yaw = 0.1;
    const Plan plan = planner.pointAt(home, object, {0.15, 0.05, false});
    ASSERT_EQ(plan.problem, std::nullopt);
    EXPECT_EQ(plan.path.front(), home);
    controller.placeTarget(plan.path.back());
    EXPECT_TRUE(controller.tool().isApprox(Vector3(-0.55, 0.06, 0.075), 1e-3));
    EXPECT_NEAR(controller.toolRotation()(2, 2), -1, 1e-4);
    EXPECT_LE(plan.peakVelocity(), 1.9);
}

TEST(Options, ChecksValues) {
    auto parse = [](std::vector<const char *> words) {
        words.insert(words.begin(), "mujoco_control");
        return parseOptions(static_cast<int>(words.size()), words.data());
    };
    EXPECT_EQ(parse({"--pick", "--at", "-0.5,0.1,0.2"})->pick[0], -0.5);
    EXPECT_DOUBLE_EQ(parse({"--vision"})->speed, 0.9);
    EXPECT_THROW(parse({"--demo", "--vision"}), std::invalid_argument);
    EXPECT_THROW(parse({"--demo", "--amp", "40"}), std::invalid_argument);
    EXPECT_THROW(parse({"--speed=fast"}), std::invalid_argument);
    EXPECT_THROW(parse({"--nonsense"}), std::invalid_argument);
}

TEST(Text, WrapsAtSpaces) {
    EXPECT_EQ(wrap("one two three", 8), (std::vector<std::string>{"one two", "three"}));
    EXPECT_EQ(wrap("abcdefghij", 4), (std::vector<std::string>{"abcd", "efgh", "ij"}));
}
