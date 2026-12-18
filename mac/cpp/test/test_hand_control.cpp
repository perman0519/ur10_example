#include "hand_control.hpp"
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

using namespace ur10;

namespace {
constexpr double dt = 1.0 / 60;
HandSample palm() {
    return {.confidence = 0.95, .tracking = true, .x = 0.5, .y = 0.5, .scale = 0.15, .pinch = 1.05};
}

void engage(HandControl &control, HandSample hand) {
    control.receive({hand});
    EXPECT_FALSE(control.enabled());
    control.action(HandAction::toggle);
    EXPECT_TRUE(control.enabled());
}

void hold(HandControl &control, HandSample hand, int frames = 120) {
    control.receive({hand});
    for (int i = 0; i < frames; ++i) control.step(dt);
    EXPECT_TRUE(control.enabled()) << control.warning();
}

TEST(Hand, SingleVisibleRobotAndMarker) {
    HandControl control({});
    auto &robot = control.robot();
    auto &model = robot.model();
    mjvScene scene{};
    mjvOption options{};
    mjvCamera camera{};
    mjv_defaultCamera(&camera);
    mjv_defaultOption(&options);
    mjv_makeScene(&model, &scene, 2000);
    mjv_updateScene(&model, &robot.data(), &options, nullptr, &camera, mjCAT_ALL, &scene);
    bool arm = false, gripper = false, marker = false;
    for (int i = 0; i < scene.ngeom; ++i) {
        const auto &geom = scene.geoms[i];
        if (geom.objtype != mjOBJ_GEOM || geom.rgba[3] <= 0) continue;
        const int body = model.geom_bodyid[geom.objid];
        const std::string name = mj_id2name(&model, mjOBJ_BODY, body);
        EXPECT_FALSE(name.starts_with("real_")) << name;
        if (name == "target_upper_arm_link" || name == "target_forearm_link") arm = geom.rgba[3] > 0.99;
        if (name.starts_with("target_rg2_")) gripper = true;
        if (name == "ik_target") marker = true;
    }
    mjv_freeScene(&scene);
    EXPECT_TRUE(arm && gripper && marker);
    EXPECT_FALSE(robot.checkTarget());
}

TEST(Hand, RelativeDirectionsAndFixedOrientation) {
    HandSettings s;
    HandControl c(s);
    auto h = palm();
    const auto origin = c.robot().tool();
    const auto rotation = c.robot().toolRotation();
    engage(c, h);
    for (double sign : {1., -1.}) {
        h.x = 0.5 + sign * 0.06;
        h.y = 0.5 - sign * 0.09;
        h.roll = sign * 0.5;
        hold(c, h);
        const Vector3 delta = sign * (s.right * 0.06 + s.up * 0.09);
        EXPECT_LT((c.robot().tool() - origin - delta).norm(), 0.0001);
        EXPECT_TRUE(c.robot().toolRotation().isApprox(rotation, 1e-4));
        hold(c, h);
        EXPECT_LT((c.robot().tool() - origin - delta).norm(), 0.0001);
    }
    c.action(HandAction::reset);
    EXPECT_FALSE(c.enabled());
    EXPECT_EQ(c.robot().tool(), origin);
}

TEST(Hand, PlanarLockSurvivesModeKeysAndWorkspaceClipping) {
    HandSettings settings;
    settings.lower.x() = -0.59;
    HandControl c(settings);
    auto h = palm();
    engage(c, h);
    const auto start = c.robot().tool();
    const auto rotation = c.robot().toolRotation();
    c.action(HandAction::depth);
    c.action(HandAction::roll);
    h.scale *= 1.4;
    h.roll = 0.6;
    hold(c, h);
    EXPECT_EQ(c.robot().tool(), start);
    EXPECT_EQ(c.robot().toolRotation(), rotation);
    h.x += 0.25;
    h.y -= 0.1;
    hold(c, h);
    const Vector3 depth{0.5, -0.8660254, 0};
    EXPECT_NEAR((c.robot().tool() - start).dot(depth), 0, 0.0001);
    EXPECT_NEAR(c.robot().tool().x(), settings.lower.x(), 0.0001);
    EXPECT_GT(c.robot().tool().z(), start.z());
}

TEST(Hand, RelativeDepthAndRecenter) {
    HandSettings s;
    s.planar = false;
    s.depth = true;
    HandControl c(s);
    auto h = palm();
    const auto start = c.robot().tool();
    engage(c, h);
    for (double ratio : {1.2, 0.8}) {
        h.scale = palm().scale * ratio;
        hold(c, h);
        EXPECT_LT((c.robot().tool() - start - s.forward * (ratio - 1)).norm(), 0.0001);
    }
    c.action(HandAction::depth);
    const auto before = c.robot().target();
    h.scale = 0.22;
    hold(c, h);
    EXPECT_EQ(c.robot().target(), before);
    h.x += 0.1;
    c.receive({h});
    c.action(HandAction::center);
    hold(c, h);
    EXPECT_EQ(c.robot().target(), before);
}

TEST(Hand, GripProportionRateAndHold) {
    HandControl c({});
    auto h = palm();
    engage(c, h);
    const auto start = c.robot().tool();
    for (double ratio : {0., 0.25, 0.5, 0.75, 1.}) {
        h.pinch = 0.12 + ratio * 0.93;
        const double before = c.robot().targetWidth();
        hold(c, h, 1);
        EXPECT_LE(std::abs(before - c.robot().targetWidth()), 0.12 * dt + 1e-10);
        hold(c, h);
        EXPECT_NEAR(c.robot().targetWidth(), widest_grip * ratio, 1e-9);
    }
    c.action(HandAction::grip);
    h.pinch = 0;
    hold(c, h);
    EXPECT_NEAR(c.robot().targetWidth(), widest_grip, 1e-9);
    EXPECT_EQ(c.robot().tool(), start);
}

TEST(Hand, RollWrapRateAndFlipRejection) {
    HandControl c({.planar = false});
    auto h = palm();
    h.roll = pi - 0.1;
    c.action(HandAction::roll);
    engage(c, h);
    const auto initial = quaternion(c.robot().toolRotation().data());
    h.roll = -pi + 0.2;
    auto turn = [&] {
        Vector3 delta;
        mju_subQuat(delta.data(), quaternion(c.robot().toolRotation().data()).data(), initial.data());
        return delta;
    };
    hold(c, h, 1);
    EXPECT_NEAR(turn().z(), dt * 1.2, 1e-4);
    hold(c, h);
    EXPECT_NEAR(turn().z(), 0.3, 1e-4);
    const auto before = c.robot().target();
    h.roll = 0;
    c.receive({h});
    c.step(dt);
    EXPECT_FALSE(c.enabled());
    EXPECT_EQ(c.robot().target(), before);
}

TEST(Hand, DeadZoneSpeedAccelerationAndWorkspace) {
    HandSettings s;
    s.upper.z() = 0.42;
    HandControl c(s);
    auto h = palm();
    engage(c, h);
    const auto start = c.robot().tool();
    h.x += 0.001;
    hold(c, h, 5);
    EXPECT_EQ(c.robot().tool(), start);
    h.x += 0.25;
    c.receive({h});
    Vector3 velocity = Vector3::Zero();
    for (int i = 0; i < 50; ++i) {
        if (i == 22) c.receive({palm()});
        const auto before = c.robot().tool();
        c.step(dt);
        const Vector3 next = (c.robot().tool() - before) / dt;
        EXPECT_LE(next.norm(), s.speed + 1e-4);
        EXPECT_LE((next - velocity).norm() / dt, s.acceleration + 0.01);
        velocity = next;
    }
    h.y = 0;
    hold(c, h, 180);
    EXPECT_EQ(c.warning(), "Workspace limit");
    EXPECT_NEAR(c.robot().tool().z(), s.upper.z(), 0.0001);
}

TEST(Hand, LossDisarmsAndReactivationDoesNotJump) {
    HandControl c({});
    auto h = palm();
    c.action(HandAction::toggle);
    EXPECT_FALSE(c.enabled());
    engage(c, h);
    h.x += 0.1;
    h.pinch = 0;
    hold(c, h, 8);
    const auto before = c.robot().target();
    const double width = c.robot().targetWidth();
    h.tracking = false;
    c.receive({h});
    h.tracking = true;
    h.x = 0.15;
    c.receive({h});
    c.step(dt);
    EXPECT_FALSE(c.enabled());
    EXPECT_EQ(c.robot().target(), before);
    EXPECT_EQ(c.robot().targetWidth(), width);
    engage(c, h);
    hold(c, h);
    EXPECT_EQ(c.robot().target(), before);
    c.receive({h, true});
    EXPECT_FALSE(c.enabled());
}

TEST(Hand, RejectsUnreachablePoseAndJointLimits) {
    HandSettings s;
    s.lower.x() = -2;
    s.right = {-2, 0, 0};
    HandControl c(s);
    auto h = palm();
    engage(c, h);
    h.x = 1;
    c.receive({h});
    Joints last;
    for (int i = 0; i < 500 && c.enabled(); ++i) {
        last = c.robot().target();
        c.step(dt);
    }
    EXPECT_FALSE(c.enabled());
    EXPECT_EQ(c.warning(), "IK failed");
    EXPECT_EQ(c.robot().target(), last);
    EXPECT_FALSE(c.robot().checkTarget());
    last[0] = 7;
    c.robot().setTarget(last);
    c.robot().apply();
    EXPECT_EQ(c.robot().checkTarget(), "target outside joint limits");
}

TEST(Hand, CollisionRestoresJointsAndGripper) {
    HandControl c({});
    auto h = palm();
    engage(c, h);
    const auto start = c.robot().tool();
    c.robot().setObstacles({{start.x(), start.y(), 0.35, 0, 0.25, 0.25}});
    h.y = 0.85;
    c.receive({h});
    Joints last;
    double width = 0;
    for (int i = 0; i < 180 && c.enabled(); ++i) {
        last = c.robot().target();
        width = c.robot().targetWidth();
        h.pinch -= 0.005;
        c.receive({h});
        c.step(dt);
    }
    EXPECT_FALSE(c.enabled());
    EXPECT_TRUE(c.warning().starts_with("collision")) << c.warning();
    EXPECT_EQ(c.robot().target(), last);
    EXPECT_EQ(c.robot().targetWidth(), width);
    EXPECT_FALSE(c.robot().checkTarget());
}

Json packet(int seq, double time) {
    return {{"version", 1}, {"seq", seq}, {"timestamp", time}, {"tracking", true}, {"confidence", 0.99},
            {"hand", {{"x", 0.5}, {"y", 0.5}, {"roll", 0}, {"palm_scale", 0.15}, {"pinch_ratio", 1.0}}}};
}

TEST(HandUdp, Malformed) {
    EXPECT_FALSE(parseHand(packet(1, 1).dump() + std::string(1, '\0') + "junk"));
    for (const auto *bad : {"", "{", "[]", "null", "NaN", "Inf", "1e999"})
        EXPECT_FALSE(parseHand(bad));
    for (const auto &bad : {Json{{"x", 1.5}}, Json{{"roll", -4}}, Json{{"palm_scale", 0}},
                            Json{{"pinch_ratio", -1}}, Json{{"y", "NaN"}}, Json{{"x", true}}}) {
        auto data = packet(1, 1);
        data["hand"].update(bad);
        EXPECT_FALSE(parseHand(data.dump()));
    }
    for (const auto &bad : {Json{{"version", 2}}, Json{{"seq", -1}}, Json{{"confidence", 2}},
                            Json{{"tracking", 1}}, Json{{"timestamp", nullptr}}}) {
        auto data = packet(1, 1);
        data.update(bad);
        EXPECT_FALSE(parseHand(data.dump()));
    }
}

TEST(HandUdp, LatestOnlyTimeoutLossAndConfidence) {
    HandReceiver receiver(0, 0.2, 0.6);
    const int fd = socket(AF_INET, SOCK_DGRAM, 0);
    ASSERT_GE(fd, 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(receiver.port());
    auto send = [&](const Json &json) {
        const auto data = json.dump();
        ASSERT_EQ(sendto(fd, data.data(), data.size(), 0, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)),
                  static_cast<ssize_t>(data.size()));
    };
    // Loopback delivery may finish after sendto returns. Keep the simulated clock fixed.
    auto receiveThrough = [&](double now, uint64_t seq) {
        HandInput batch;
        const double end = monotonicSeconds() + 1;
        do {
            const auto input = receiver.poll(now);
            batch.interrupted |= input.interrupted;
            batch.latest = input.latest;
            if (batch.latest && batch.latest->seq >= seq) return batch;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        } while (monotonicSeconds() < end);
        ADD_FAILURE() << "no packet " << seq;
        return batch;
    };
    send(packet(1, 9));
    send(packet(2, 11));
    EXPECT_FALSE(receiver.poll(10).latest);
    send(packet(3, 10));
    send(packet(5, 10.04));
    send(packet(4, 10.02));
    send(packet(5, 10.05));
    send(packet(6, 10.01));
    send(Json::array());
    auto input = receiveThrough(10.06, 5);
    ASSERT_TRUE(input.latest);
    EXPECT_EQ(input.latest->seq, 5u);
    EXPECT_EQ(input.latest->timestamp, 10.04);
    HandControl c({});
    c.receive(input);
    c.action(HandAction::toggle);
    ASSERT_TRUE(c.enabled());
    const auto saved = c.robot().target();
    send(packet(5, 10.19));
    c.receive(receiver.poll(10.19));
    EXPECT_TRUE(c.enabled());
    c.receive(receiver.poll(10.27));
    EXPECT_FALSE(c.enabled());
    send(packet(7, 10.28));
    c.receive(receiveThrough(10.28, 7));
    EXPECT_FALSE(c.enabled());
    EXPECT_EQ(c.robot().target(), saved);
    c.action(HandAction::toggle);
    auto lost = packet(8, 10.29);
    lost["tracking"] = false;
    send(lost);
    send(packet(9, 10.30));
    c.receive(receiveThrough(10.31, 9));
    EXPECT_TRUE(c.tracking());
    EXPECT_FALSE(c.enabled());
    auto weak = packet(10, 10.32);
    weak["confidence"] = 0.2;
    send(weak);
    c.receive(receiveThrough(10.33, 10));
    EXPECT_FALSE(c.tracking());
    auto resumed = packet(11, 10.34);
    resumed["track"] = 11;
    send(resumed);
    c.receive(receiveThrough(10.35, 11));
    c.action(HandAction::toggle);
    ASSERT_TRUE(c.enabled());
    auto new_hand = packet(12, 10.36);
    new_hand["track"] = 12;
    send(new_hand);
    c.receive(receiveThrough(10.37, 12));
    EXPECT_FALSE(c.enabled());
    close(fd);
}
}
