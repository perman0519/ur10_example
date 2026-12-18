#include "arm_ik.hpp"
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

TEST(Planning, GripsOnlyWhileTheArmRests) {
    Controller controller;
    controller.setReal(home);
    PickPlanner planner(controller, {{-0.7, -0.16, 0.3}, radians(-90), 0.15, 1, 0.3, 0.05});
    planner.setMaxVelocity(1.4);
    const Plan plan = planner.pickAndPlace(home);
    ASSERT_EQ(plan.problem, std::nullopt);
    ASSERT_EQ(plan.width.size(), plan.path.size());
    std::vector<double> widths;
    for (const auto &event : plan.events) {
        EXPECT_EQ(plan.path[event.index], plan.path[event.index - 1]);
        widths.push_back(event.width);
    }
    EXPECT_EQ(widths, (std::vector<double>{0.1, 0, 0.1, 0, 0.1}));
    controller.placeTarget(plan.path[plan.events[1].index]);
    EXPECT_TRUE(controller.tool().isApprox(Vector3(-0.7, -0.16, 0.3), 1e-3));
    for (size_t index = 0; index < plan.path.size(); ++index)
        if (plan.grip[index]) EXPECT_DOUBLE_EQ(plan.width[index], 0.05);
    EXPECT_DOUBLE_EQ(planner.boxMotion(plan).size, 0.05);
}

TEST(Planning, ArmPosesReachTheFlange) {
    Controller controller(0.05, false);
    controller.placeTarget(home);
    const Vector3 position = controller.tool();
    const Rotation rotation = controller.toolRotation();
    const auto poses = armPoses(position, rotation);
    ASSERT_GE(poses.size(), 4);
    for (const Joints &joints : poses) {
        controller.placeTarget(joints);
        EXPECT_LT((controller.tool() - position).norm(), 0.015);
        EXPECT_GT((controller.toolRotation().transpose() * rotation).trace(), 2.999);
    }
}

static Detection thing(const char *name, double x, double y, double yaw, double length, double width, double height) {
    Detection object;
    object.name = name;
    object.x = x;
    object.y = y;
    object.yaw = yaw;
    object.length = length;
    object.width = width;
    object.z = height;
    object.views = 2;
    return object;
}

TEST(Planning, PutsTheMouseUprightIntoTheBox) {
    Controller controller;
    controller.setReal(home);
    controller.setRealWidth(0.075);
    PickPlanner planner(controller, {{-0.7, -0.16, 0.3}, radians(-90), 0.15, 1, 0.08});
    planner.setMaxVelocity(0.8);
    for (const auto &[x, y, yaw, box_x, box_y, box_yaw] : {std::tuple{-0.55, 0.08, -0.8, -0.40, 0.20, 0.3},
                                                           {-0.45, -0.15, 0.4, -0.50, 0.10, 0.0},
                                                           {-0.40, 0.15, 1.2, -0.45, -0.15, -0.5}}) {
        const Detection mouse = thing("mouse", x, y, yaw, 0.104, 0.058, 0.032), box = thing("box", box_x, box_y, box_yaw, 0.075, 0.075, 0.105);
        for (bool powered : {false, true}) {
            const Plan plan = planner.intoBox(home, mouse, box, {powered, false, {}});
            ASSERT_EQ(plan.problem, std::nullopt) << x << " " << powered;
            EXPECT_EQ(plan.events.size(), powered ? 3 : 0);
            const auto released = std::ranges::find(plan.phases, powered ? "release" : "release (gripper not connected)") - plan.phases.begin();
            controller.placeTarget(plan.path[released]);
            const Rotation turn = controller.toolRotation();
            const Vector3 middle = controller.tool() + turn * plan.held;
            EXPECT_NEAR(middle.x(), box_x, 2e-3);
            EXPECT_NEAR(middle.y(), box_y, 2e-3);
            EXPECT_NEAR(turn(2, 0), -1, 1e-3);
            const double lower_end = middle.z() - 0.052, rim = tableHeight(box_x, box_y) + 0.105;
            EXPECT_LT(lower_end, rim - 0.02);
            EXPECT_GT(lower_end, tableHeight(box_x, box_y));
        }
    }
    Detection doubtful = thing("box", -0.40, 0.20, 0.3, 0.075, 0.075, 0.105);
    doubtful.gap_mm = 12;
    EXPECT_NE(planner.intoBox(home, thing("mouse", -0.55, 0.08, -0.8, 0.104, 0.058, 0.032), doubtful, {true, false, {}}).problem, std::nullopt);
    EXPECT_NE(planner.intoBox(home, thing("mouse", -0.5, -0.1, 0, 0.104, 0.058, 0.032), thing("box", -0.5, 0.1, 0, 0.06, 0.06, 0.1), {true, false, {}}).problem, std::nullopt);
}

TEST(Planning, LooksStraightDownAtTheObject) {
    Controller controller;
    controller.setReal(home);
    PickPlanner planner(controller, {{-0.7, -0.16, 0.3}, radians(-90), 0.15, 1, 0.08});
    planner.setMaxVelocity(0.8);
    const Plan plan = planner.lookAt(home, thing("mouse", -0.5, 0.05, 0.3, 0.104, 0.058, 0.032), {});
    ASSERT_EQ(plan.problem, std::nullopt);
    controller.placeTarget(plan.path.back());
    const Vector3 camera = controller.tool() + controller.toolRotation() * Vector3(-0.043, 0.0275, 0);
    EXPECT_NEAR(camera.x(), -0.5, 2e-3);
    EXPECT_NEAR(camera.y(), 0.05, 2e-3);
    EXPECT_TRUE(planner.isAbove(plan.path.back(), thing("mouse", -0.49, 0.06, 1.3, 0.104, 0.058, 0.032)));
    EXPECT_FALSE(planner.isAbove(plan.path.back(), thing("mouse", -0.40, 0.05, 0.3, 0.104, 0.058, 0.032)));
    EXPECT_FALSE(planner.isAbove(home, thing("mouse", -0.5, 0.05, 0.3, 0.104, 0.058, 0.032)));
}

TEST(Planning, WithoutAGripperNothingIsGripped) {
    Controller controller(0.05, false);
    controller.setReal(home);
    PickPlanner planner(controller, {{-0.7, -0.16, 0.3}, radians(-90), 0.15, 1, 0.3});
    planner.setMaxVelocity(1.4);
    const Plan plan = planner.pickAndPlace(home);
    EXPECT_EQ(plan.problem, std::nullopt);
    EXPECT_TRUE(plan.events.empty());
    EXPECT_TRUE(plan.width.empty());
}

TEST(Gripper, FingersAreAsFarApartAsCommanded) {
    Controller controller;
    const mjModel &model = controller.model();
    const mjData &data = controller.data();
    const int tool = findId(model, mjOBJ_SITE, "target_rg2_tcp");
    for (double width : {0.0, 0.03, 0.07, 0.1}) {
        controller.setTargetWidth(width);
        controller.apply();
        double inner[2] = {-1, 1}, deepest = -1;
        for (int side : {0, 1}) {
            const int body = findId(model, mjOBJ_BODY, side ? "target_rg2_right_finger" : "target_rg2_left_finger");
            const int geom = model.body_geomadr[body], mesh = model.geom_dataid[geom];
            for (int vertex = 0; vertex < model.mesh_vertnum[mesh]; ++vertex) {
                const Vector3 local = Eigen::Map<const Eigen::Vector3f>(
                    model.mesh_vert + 3 * (model.mesh_vertadr[mesh] + vertex)).cast<double>();
                const Vector3 world = Rotation(data.geom_xmat + 9 * geom) * local + Vector3(data.geom_xpos + 3 * geom);
                const Vector3 point = Rotation(data.site_xmat + 9 * tool).transpose() *
                                      (world - Vector3(data.site_xpos + 3 * tool));
                inner[side] = side ? std::min(inner[side], point.y()) : std::max(inner[side], point.y());
                deepest = std::max(deepest, point.z());
            }
        }
        if (width < 0.095) EXPECT_NEAR(inner[1] - inner[0], width + 0.0092, 5e-4);
        EXPECT_NEAR(deepest, -fingertipRise(width), 1.5e-3);
    }
}

TEST(Gripper, MayComeCloseToTheTableWithTheFingertipsOnly) {
    Controller controller;
    controller.setReal(home);
    auto check = [&](double height) {
        Joints seed{{0, -pi / 2, pi / 2, -pi / 2, -pi / 2, 0}};
        controller.placeTarget(seed);
        const Rotation down = controller.toolRotation();
        const auto result = controller.solve(seed, {-0.5, 0, height}, quaternion(down.data()),
            {300, 1e-5, 1e-4, 1e-4, [](const Joints &joints, const Joints &step) {
                return Joints(joints + step.cwiseMax(-0.2).cwiseMin(0.2));
            }});
        EXPECT_LT(result.error, 1e-3);
        controller.setTarget(result.joints);
        controller.apply();
        return controller.checkTarget();
    };
    for (double width : {0.0, 0.058, 0.1}) {
        controller.setTargetWidth(width);
        EXPECT_EQ(check(0.002 - fingertipRise(width)), std::nullopt) << width;
        EXPECT_NE(check(-0.006 - fingertipRise(width)), std::nullopt) << width;
    }
    controller.setTargetWidth(0);
    EXPECT_NE(check(-0.04), std::nullopt);
}

TEST(Gripper, SliderSetsTheOpening) {
    Controller controller;
    ASSERT_EQ(controller.model().nu, 7);
    controller.data().ctrl[6] = 30;
    EXPECT_TRUE(controller.slidersMoved());
    controller.applySliders();
    EXPECT_DOUBLE_EQ(controller.targetWidth(), 0.03);
    EXPECT_EQ(Controller(0.05, false).model().nu, 6);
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
    EXPECT_FALSE(parse({"--no-gripper"})->gripper);
    EXPECT_THROW(parse({"--force", "60"}), std::invalid_argument);
    EXPECT_THROW(parse({"--object", "0.2"}), std::invalid_argument);
    EXPECT_THROW(parse({"--nonsense"}), std::invalid_argument);
}

TEST(Text, WrapsAtSpaces) {
    EXPECT_EQ(wrap("one two three", 8), (std::vector<std::string>{"one two", "three"}));
    EXPECT_EQ(wrap("abcdefghij", 4), (std::vector<std::string>{"abcd", "efgh", "ij"}));
}
