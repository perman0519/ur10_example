#include "ur10_vision/tracker.hpp"
#include <gtest/gtest.h>

namespace vision {
class Calibration : public testing::Test {
protected:
    Settings settings{YAML::LoadFile(CONFIG_DIR "calibration.yaml"),
                      YAML::LoadFile(CONFIG_DIR "table_markers.yaml")};
    Lens lens{{900,700}, {750,0,450,0,750,350,0,0,1}, {0,0,0,0,0}, "plumb_bob"};
    Pose pose = Pose::Identity();
    Pixels pixels;
    void SetUp() override {
        pose.linear() = Eigen::AngleAxisd(CV_PI - 0.35, Eigen::Vector3d::UnitX()).toRotationMatrix();
        pose.translation() = Eigen::Vector3d(-0.4, 0.35, 1);
        pixels = project(settings.fit, pose, lens);
    }
};

TEST_F(Calibration, Projection) {
    auto point = pose * Eigen::Vector3d(0.1, 0.2, 1);
    auto output = project({{0, {point.x(), point.y(), point.z()}}}, pose, lens);
    EXPECT_NEAR(output.at(0).x, 525, 1e-6);
    EXPECT_NEAR(output.at(0).y, 500, 1e-6);
}

TEST_F(Calibration, RecoveryAndInverse) {
    auto result = estimate(pixels, lens, settings);
    ASSERT_TRUE(result.failure.empty()) << result.failure;
    EXPECT_TRUE(result.pose.matrix().isApprox(pose.matrix(), 1e-6));
    EXPECT_TRUE((result.pose.inverse() * pose).matrix().isApprox(Eigen::Matrix4d::Identity(), 1e-6));
    EXPECT_LT(result.rms, 1e-6);
}

TEST_F(Calibration, Relative) {
    Pose second = pose;
    second.translate(Eigen::Vector3d(0.2, 0, 0));
    EXPECT_NEAR(relative(pose, second).translation().x(), 0.2, 1e-9);
    EXPECT_TRUE((pose * relative(pose, second)).matrix().isApprox(second.matrix()));
}

TEST_F(Calibration, MissingAndDuplicate) {
    pixels.erase(1);
    EXPECT_FALSE(estimate(pixels, lens, settings).failure.empty());
    Corners quad{{{0,0},{80,0},{60,40},{20,40}}};
    EXPECT_NEAR(centers(quad, {0}, lens, settings).at(0).y, 80.0 / 3, 1e-3);
    EXPECT_TRUE(centers({quad[0], quad[0], quad[0]}, {0,0,45}, lens, settings).empty());
}

TEST_F(Calibration, InvalidCameraInfo) {
    ASSERT_TRUE(lens.valid());
    lens.matrix(0,0) = 0;
    EXPECT_FALSE(lens.valid());
    lens.matrix(0,0) = 750;
    lens.distortion[1] = NAN;
    EXPECT_FALSE(lens.valid());
    lens.distortion.clear();
    EXPECT_FALSE(lens.valid());
}

TEST_F(Calibration, OutliersAndStability) {
    std::vector<Sample> samples(settings.samples, Sample{pixels, pose});
    EXPECT_TRUE(calibrate(samples, lens, settings).failure.empty());
    samples.back().centers[1].x += 25;
    EXPECT_EQ(displaced(samples.back().centers, median(samples), settings.outlier_px), 1);
    EXPECT_FALSE(calibrate(samples, lens, settings).failure.empty());
    samples.back().centers = pixels;
    samples.back().pose.translation().x() += 0.1;
    EXPECT_EQ(calibrate(samples, lens, settings).failure, "unstable pose");
    samples.pop_back();
    EXPECT_FALSE(calibrate(samples, lens, settings).failure.empty());
}

TEST_F(Calibration, OcclusionAndMovement) {
    Tracker tracker;
    double time = 1;
    auto observe = [&](const Pixels &points) {
        tracker.observe(points, time, 8, lens, settings);
        time += 0.1;
    };
    observe(pixels);
    auto shifted = pixels;
    for (auto &[id, point] : shifted) point.x += 15;
    observe(shifted);
    EXPECT_EQ(tracker.samples.size(), 1u);
    for (int index = 1; index < settings.samples; ++index) observe(pixels);
    ASSERT_TRUE(tracker.valid());
    observe({});
    EXPECT_TRUE(tracker.valid());
    observe(shifted);
    observe(pixels);
    EXPECT_EQ(tracker.moved, 0);
    for (int index = 0; index < settings.movement_frames; ++index) observe(shifted);
    EXPECT_FALSE(tracker.valid());
    EXPECT_EQ(tracker.state, "RECALIBRATION_REQUIRED");
    for (int index = 0; index < settings.samples; ++index) observe(pixels);
    ASSERT_TRUE(tracker.valid());
    time += 10;
    observe({});
    EXPECT_FALSE(tracker.valid());
}

TEST_F(Calibration, PartialOcclusionKeepsCalibration) {
    Tracker tracker;
    double time = 1;
    auto observe = [&](const Pixels &points, double step = 0.1) {
        tracker.observe(points, time, 8, lens, settings);
        time += step;
    };
    for (int index = 0; index < settings.samples; ++index) observe(pixels);
    ASSERT_TRUE(tracker.valid());
    Pixels two = pixels, one = pixels, moved = pixels;
    two.erase(0);
    two.erase(1);
    one = {*pixels.begin()};
    for (int index = 0; index < 60; ++index) observe(two, 1);
    EXPECT_TRUE(tracker.valid());
    for (auto &[id, point] : two) moved[id].x = point.x + 15;
    moved.erase(0);
    moved.erase(1);
    for (int index = 0; index < settings.movement_frames; ++index) observe(moved);
    EXPECT_FALSE(tracker.valid());
    for (int index = 0; index < settings.samples; ++index) observe(pixels);
    ASSERT_TRUE(tracker.valid());
    for (int index = 0; index < 10; ++index) observe(one, 1);
    EXPECT_FALSE(tracker.valid());
}

TEST_F(Calibration, RestoresEarlierCalibrationOnlyWithoutCameraMotion) {
    Tracker first;
    double time = 1;
    for (int index = 0; index < settings.samples; ++index) first.observe(pixels, time += 0.1, 8, lens, settings);
    ASSERT_TRUE(first.valid());
    ASSERT_EQ(first.known.size(), 1u);
    Pixels two = pixels, one = {*pixels.begin()}, shifted;
    two.erase(0);
    two.erase(1);
    for (auto [id, point] : two) shifted[id] = {point.x + 4, point.y};
    auto restart = [&](const Pixels &seen) {
        Tracker tracker;
        tracker.known = first.known;
        for (int index = 0; index < settings.restore_frames * 2; ++index)
            tracker.observe(seen, time += 0.1, 8, lens, settings);
        return tracker;
    };
    const auto restored = restart(two);
    ASSERT_TRUE(restored.valid());
    EXPECT_LT((restored.result.pose.translation() - first.result.pose.translation()).norm(), 1e-6);
    EXPECT_FALSE(restart(shifted).valid());
    EXPECT_FALSE(restart(one).valid());
    Tracker unknown;
    for (int index = 0; index < 40; ++index) unknown.observe(two, time += 0.1, 8, lens, settings);
    EXPECT_FALSE(unknown.valid());
}

TEST_F(Calibration, InvalidPhysicalPose) {
    settings.min_height_m = 1.2;
    EXPECT_FALSE(estimate(pixels, lens, settings).failure.empty());
}

TEST_F(Calibration, DistortionAndExtrinsicChain) {
    lens.distortion = {0.075, -0.14, 0.001, 0.001, 0.01};
    auto result = estimate(project(settings.fit, pose, lens), lens, settings);
    ASSERT_TRUE(result.failure.empty()) << result.failure;
    EXPECT_TRUE(result.pose.matrix().isApprox(pose.matrix(), 1e-5));
    Pose link_color = Pose::Identity();
    link_color.rotate(Eigen::AngleAxisd(-1.56, Eigen::Vector3d::UnitX()));
    link_color.translate(Eigen::Vector3d(0.01, 0.02, 0.03));
    Pose base_link = result.pose * link_color.inverse();
    EXPECT_TRUE((base_link * link_color).matrix().isApprox(pose.matrix(), 1e-5));
}

TEST_F(Calibration, RotationAndResidualLimits) {
    std::vector<Sample> samples(settings.samples, Sample{pixels, pose});
    samples.front().pose.rotate(Eigen::AngleAxisd(0.15, Eigen::Vector3d::UnitY()));
    EXPECT_EQ(calibrate(samples, lens, settings).failure, "unstable pose");
    pixels[0].x += 60;
    EXPECT_FALSE(estimate(pixels, lens, settings).failure.empty());
}

TEST_F(Calibration, IndependentCheck) {
    settings.validation[4] = {-0.4,0,0};
    std::vector<Sample> samples(settings.samples, Sample{pixels, pose});
    EXPECT_EQ(calibrate(samples, lens, settings).failure, "validation marker missing");
    for (auto &sample : samples) sample.centers[4] = project(settings.validation, pose, lens).at(4);
    EXPECT_TRUE(calibrate(samples, lens, settings).failure.empty());
    for (auto &sample : samples) sample.centers[4].x += 40;
    EXPECT_EQ(calibrate(samples, lens, settings).failure, "independent validation limit");
}
}
