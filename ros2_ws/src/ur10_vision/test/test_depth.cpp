#include "ur10_vision/depth_bias.hpp"
#include <gtest/gtest.h>

namespace vision {
class Depth : public testing::Test {
protected:
    Lens lens{{21, 21}, {100,0,10,0,200,10,0,0,1}, {0,0,0,0,0}, "plumb_bob"};
    cv::Mat image = cv::Mat(21, 21, CV_16UC1, cv::Scalar(1500));
    Pose pose = Pose::Identity();
    DepthOptions options;
};

TEST_F(Depth, AxialNotRangeAndBaseDirection) {
    pose.linear() = Eigen::AngleAxisd(CV_PI/2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    pose.translation() = Eigen::Vector3d(-1, 0.2, 0.3);
    auto point = locate(image, {18,6}, lens, pose, options);
    EXPECT_TRUE(point.optical.isApprox(Eigen::Vector3d(0.12,-0.03,1.5)));
    EXPECT_TRUE(point.base.isApprox(Eigen::Vector3d(-0.97,0.32,1.8)));
    EXPECT_EQ(point.samples, 25u);
}

TEST_F(Depth, DistortedPixelRoundTrip) {
    lens.distortion = {0.1,-0.04,0.002,-0.001,0.01};
    auto point = locate(image, {20,20}, lens, pose, options);
    EXPECT_EQ(point.samples, 9u);
    const auto &xyz = point.base;
    auto pixels = project({{0,{xyz.x(),xyz.y(),xyz.z()}}}, pose, lens);
    EXPECT_NEAR(cv::norm(pixels.at(0) - cv::Point2d(20,20)), 0, 1e-7);
}

TEST_F(Depth, MedianRejectsBackgroundAndHoles) {
    image.at<uint16_t>(10,10) = 1510;
    image.at<uint16_t>(11,10) = 2500;
    image.at<uint16_t>(10,11) = 0;
    auto result = locate(image, {10,10}, lens, pose, options);
    EXPECT_DOUBLE_EQ(result.optical.z(), 1.5);
    EXPECT_EQ(result.samples, 23u);
    image.at<uint16_t>(10,10) = 0;
    EXPECT_THROW(locate(image, {10,10}, lens, pose, options), std::runtime_error);
    image.at<uint16_t>(10,10) = 900;
    EXPECT_THROW(locate(image, {10,10}, lens, pose, options), std::runtime_error);
}

TEST_F(Depth, InvalidInputs) {
    EXPECT_THROW(locate(image, {-1,10}, lens, pose, options), std::out_of_range);
    EXPECT_THROW(locate(image, {10,21}, lens, pose, options), std::out_of_range);
    options.scale = 0;
    EXPECT_THROW(options.validate(), std::invalid_argument);
    options.scale = 0.001;
    lens.size.width = 19;
    EXPECT_THROW(locate(image, {1,1}, lens, pose, options), std::invalid_argument);
}

TEST(DepthBias, MarkerRingHandlesInclinationAndRejectsMissingSupport) {
    Lens lens{{121,121}, {800,0,60,0,800,60,0,0,1}, {0,0,0,0,0}, "plumb_bob"};
    Pose pose = Pose::Identity();
    pose.linear() = Eigen::AngleAxisd(CV_PI-0.5, Eigen::Vector3d::UnitX()).toRotationMatrix();
    pose.translation().z() = std::cos(0.5);
    cv::Mat depth(121,121,CV_16UC1);
    for (int row = 0; row < depth.rows; ++row) {
        double slope = pose.linear()(2,1)*(row-60)/800 + pose.linear()(2,2);
        depth.row(row).setTo(cvRound(-998 * pose.translation().z()/slope));
    }
    cv::Point center(60,60);
    cv::Rect patch(55,55,11,11);
    depth(patch).setTo(989);
    auto point = locate(depth, center, lens, pose, {});
    ASSERT_TRUE(refineMarkerDepth(point, depth, center, lens, pose, {}, 0.08));
    EXPECT_NEAR(point.optical.z(), 0.998, 0.0005);
    EXPECT_GT(point.samples, 40u);
    depth(patch).setTo(920);
    point = locate(depth, center, lens, pose, {});
    EXPECT_FALSE(refineMarkerDepth(point, depth, center, lens, pose, {}, 0.08));
    depth.setTo(0);
    depth(patch).setTo(989);
    point = locate(depth, center, lens, pose, {});
    EXPECT_FALSE(refineMarkerDepth(point, depth, center, lens, pose, {}, 0.08));
    EXPECT_NEAR(point.optical.z(), 0.989, 1e-9);
}

TEST(DepthBias, LearnsOffMarkerAndProtectsElevatedObjects) {
    Lens lens{{640,480}, {500,0,320,0,500,240,0,0,1}, {0,0,0,0,0}, "plumb_bob"};
    Pose pose = Pose::Identity();
    pose.linear() = Eigen::AngleAxisd(CV_PI - 0.55, Eigen::Vector3d::UnitX()).toRotationMatrix();
    pose.translation() = Eigen::Vector3d(0, 0.45, 0.7);
    Points markers{{0,{-0.35,0.3,0}}, {1,{0.35,0.3,0}}, {2,{-0.35,-0.3,0}}, {3,{0.35,-0.3,0}}};
    cv::Mat image(lens.size, CV_16UC1);
    for (int row = 0; row < image.rows; ++row) {
        double axial = -0.7 / (pose.linear()(2,1) * (row-240)/500.0 + pose.linear()(2,2));
        image.row(row).setTo(std::round((axial - 0.018) * 1000));
    }
    DepthBias model;
    model.prepare(lens, pose, markers);
    for (int index = 0; index < 15; ++index) model.observe(image, 0.001);
    ASSERT_TRUE(model.active());
    EXPECT_LT(model.after, 0.001);
    auto point = locate(image, {320,240}, lens, pose, {});
    EXPECT_NEAR(model.apply(point, pose), 0.018, 0.001);
    EXPECT_NEAR(point.base.z(), 0, 0.001);
    image.setTo(755);
    auto elevated = locate(image, {320,240}, lens, pose, {});
    ASSERT_GT(elevated.base.z(), 0.05);
    EXPECT_DOUBLE_EQ(model.apply(elevated, pose), 0);
    EXPECT_DOUBLE_EQ(elevated.optical.z(), 0.755);
    model.prepare(lens, pose, markers);
    ASSERT_FALSE(model.active());
    image.setTo(0);
    for (int index = 0; index < 15; ++index) model.observe(image, 0.001);
    EXPECT_TRUE(model.finished());
    EXPECT_FALSE(model.active());
}

TEST(DepthBias, DisabledAndInvalidConfiguration) {
    BiasConfig settings;
    settings.enabled = false;
    DepthBias disabled(settings);
    EXPECT_TRUE(disabled.finished());
    EXPECT_FALSE(disabled.active());
    settings.band_m = 0;
    EXPECT_THROW(settings.validate(), std::invalid_argument);
}
}
