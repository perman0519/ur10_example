#include "ur10_vision/objects.hpp"
#include <opencv2/imgproc.hpp>
#include <gtest/gtest.h>

namespace vision {
static Pose lookAt(const Eigen::Vector3d &eye, const Eigen::Vector3d &target) {
    Pose pose = Pose::Identity();
    const Eigen::Vector3d forward = (target - eye).normalized();
    const Eigen::Vector3d right = forward.cross(Eigen::Vector3d::UnitZ()).normalized();
    pose.linear().col(0) = right;
    pose.linear().col(1) = forward.cross(right);
    pose.linear().col(2) = forward;
    pose.translation() = eye;
    return pose;
}

class Objects : public testing::Test {
protected:
    Points markers{{0,{-0.2,0.25,0}}, {1,{-0.2,-0.3,0}}, {2,{-0.55,0.25,0}}, {3,{-0.55,-0.3,0}}};
    Eigen::Vector3d center{-0.42,-0.08,0.02}, size{0.11,0.06,0.04};
    double yaw = 0.6;
    bool present = true;
    double table_bias = 0.006;

    View make(cv::Size image, double focal, Eigen::Vector3d eye, cv::Mat *depth) {
        View view;
        view.lens = {image, {focal,0,image.width/2.0,0,focal,image.height/2.0,0,0,1}, {0,0,0,0,0}, "plumb_bob"};
        view.pose = lookAt(eye, {-0.38,-0.03,0});
        view.color.create(image, CV_8UC3);
        if (depth) depth->create(image, CV_16UC1);
        cv::RNG noise(3);
        const Eigen::Matrix3d turn = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        const Eigen::Vector3d origin = turn.transpose() * (eye - center);
        for (int row = 0; row < image.height; ++row)
            for (int col = 0; col < image.width; ++col) {
                Eigen::Vector3d ray = view.pose.linear() *
                    Eigen::Vector3d((col-image.width/2.0)/focal, (row-image.height/2.0)/focal, 1);
                double axial = ray.z() < 0 ? -eye.z()/ray.z() : 10;
                double measured = ray.z() < 0 ? (table_bias-eye.z())/ray.z() : 10;
                int shade = 170;
                const Eigen::Vector3d local = turn.transpose() * ray;
                double enter = 0, leave = INFINITY;
                for (int axis = 0; axis < 3; ++axis) {
                    double first = (-size[axis]/2 - origin[axis]) / local[axis];
                    double second = (size[axis]/2 - origin[axis]) / local[axis];
                    enter = std::max(enter, std::min(first, second));
                    leave = std::min(leave, std::max(first, second));
                }
                if (present && enter < leave && enter < axial) {
                    measured = enter;
                    shade = 30;
                }
                for (int channel = 0; channel < 3; ++channel)
                    view.color.at<cv::Vec3b>(row, col)[channel] = cv::saturate_cast<uint8_t>(shade + noise.gaussian(4));
                if (depth) depth->at<uint16_t>(row, col) = cvRound(measured * 1000 + noise.gaussian(1));
            }
        return view;
    }
};

TEST_F(Objects, TwoViewsRecoverBox) {
    cv::Mat depth;
    const auto primary = make({848,480}, 610, {-0.93,-0.5,0.5}, &depth);
    const auto secondary = make({1280,720}, 930, {-1.35,0.37,0.55}, nullptr);
    ObjectLocalizer localizer({}, markers);
    const auto found = localizer.localize(depth, primary, &secondary);
    ASSERT_EQ(found.size(), 1u);
    const auto &object = found[0];
    EXPECT_EQ(object.views, 2);
    EXPECT_LT((object.center - center).head<2>().norm(), 0.008);
    EXPECT_NEAR(object.table_z, table_bias, 0.002);
    EXPECT_NEAR(object.top_z, 0.04, 0.003);
    EXPECT_NEAR(object.height, 0.04 - table_bias, 0.004);
    EXPECT_NEAR(std::remainder(object.yaw - yaw, CV_PI), 0, 0.2);
    EXPECT_NEAR(object.size.x(), size.x(), 0.025);
    EXPECT_NEAR(object.size.y(), size.y(), 0.025);
}

TEST_F(Objects, SingleViewFallbackAndEmptyTable) {
    cv::Mat depth;
    auto primary = make({848,480}, 610, {-0.93,-0.5,0.5}, &depth);
    ObjectLocalizer localizer({}, markers);
    auto found = localizer.localize(depth, primary, nullptr);
    ASSERT_EQ(found.size(), 1u);
    EXPECT_EQ(found[0].views, 1);
    EXPECT_LT((found[0].center - center).head<2>().norm(), 0.015);
    present = false;
    primary = make({848,480}, 610, {-0.93,-0.5,0.5}, &depth);
    EXPECT_TRUE(localizer.localize(depth, primary, nullptr).empty());
}

TEST_F(Objects, IgnoresRaisedLookingMarkerButKeepsObjectOnIt) {
    Detector finder;
    auto scene = [&](double height, cv::Mat &depth) {
        center = {-0.42,-0.08,height/2};
        size = {0.1,0.1,height};
        yaw = 0;
        present = true;
        return make({848,480}, 610, {-0.93,-0.5,0.5}, &depth);
    };
    cv::Mat code, depth;
#if CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR < 7
    cv::aruco::drawMarker(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50), 15, 240, code);
#else
    cv::aruco::generateImageMarker(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50), 15, 240, code);
#endif
    cv::copyMakeBorder(code, code, 30, 30, 30, 30, cv::BORDER_CONSTANT, 255);
    cv::cvtColor(code, code, cv::COLOR_GRAY2BGR);
    auto paste = [&](View &view, double height) {
        const auto pixels = projectPoints({{-0.47,-0.03,height},{-0.47,-0.13,height},{-0.37,-0.13,height},{-0.37,-0.03,height}}, view);
        const std::vector<cv::Point2f> to(pixels.begin(), pixels.end()), from{{0,300},{300,300},{300,0},{0,0}};
        cv::warpPerspective(code, view.color, cv::getPerspectiveTransform(from, to), view.color.size(),
                            cv::INTER_AREA, cv::BORDER_TRANSPARENT);
    };
    ObjectLocalizer localizer({}, markers);
    auto low = scene(0.022, depth);
    EXPECT_EQ(localizer.localize(depth, low, nullptr).size(), 1u);
    paste(low, 0.022);
    cv::Mat gray;
    cv::cvtColor(low.color, gray, cv::COLOR_BGR2GRAY);
    ASSERT_EQ(finder.readable(gray).size(), 1u);
    EXPECT_TRUE(localizer.localize(depth, low, nullptr).empty());
    const auto tall = scene(0.04, depth);
    EXPECT_EQ(localizer.localize(depth, tall, nullptr).size(), 1u);
}

TEST_F(Objects, ReusesOutlineOnlyWhileTheImageIsUnchanged) {
    cv::Mat depth;
    auto primary = make({848,480}, 610, {-0.93,-0.5,0.5}, &depth);
    auto secondary = make({1280,720}, 930, {-1.35,0.37,0.55}, nullptr);
    ObjectLocalizer localizer({}, markers);
    const auto first = localizer.localize(depth, primary, &secondary);
    ASSERT_EQ(first.size(), 1u);
    EXPECT_EQ(localizer.outlinesComputed(), 2u);
    for (int index = 0; index < 10; ++index) {
        const auto again = localizer.localize(depth, primary, &secondary);
        ASSERT_EQ(again.size(), 1u);
        EXPECT_LT((again[0].center - first[0].center).norm(), 1e-9);
    }
    EXPECT_EQ(localizer.outlinesComputed(), 2u);
    for (int index = 0; index < 20; ++index) localizer.localize(depth, primary, &secondary);
    EXPECT_GT(localizer.outlinesComputed(), 2u);
    const unsigned before = localizer.outlinesComputed();
    center.x() += 0.006;
    primary = make({848,480}, 610, {-0.93,-0.5,0.5}, &depth);
    secondary = make({1280,720}, 930, {-1.35,0.37,0.55}, nullptr);
    const auto moved = localizer.localize(depth, primary, &secondary);
    ASSERT_EQ(moved.size(), 1u);
    EXPECT_EQ(localizer.outlinesComputed(), before + 2);
    EXPECT_LT((moved[0].center - center).head<2>().norm(), 0.008);
}

TEST_F(Objects, RejectsOutsideWorkspaceAndBadInput) {
    cv::Mat depth;
    center = {-0.05,-0.08,0.02};
    const auto primary = make({848,480}, 610, {-0.93,-0.5,0.5}, &depth);
    ObjectLocalizer localizer({}, markers);
    EXPECT_TRUE(localizer.localize(depth, primary, nullptr).empty());
    EXPECT_THROW(localizer.localize(cv::Mat(480, 640, CV_16UC1), primary, nullptr), std::invalid_argument);
    ObjectOptions invalid;
    invalid.max_height_m = 0.001;
    EXPECT_THROW(invalid.validate(), std::invalid_argument);
}

TEST(ObjectTracker, KeepsIdSmoothsAndFollowsMotion) {
    ObjectTracker tracker(0.08, 0.008, 0.25);
    Object object;
    object.center = {-0.4,0,0.02};
    object.size = {0.1,0.06,0.04};
    object.yaw = 1.55;
    const auto first = tracker.update({object}, 1.0)[0];
    object.center.x() += 0.004;
    object.yaw = -1.55;
    auto track = tracker.update({object}, 1.2)[0];
    EXPECT_EQ(track.id, first.id);
    EXPECT_NEAR(track.object.center.x(), -0.399, 1e-9);
    EXPECT_GT(std::abs(track.object.yaw), 1.5);
    object.center.x() += 0.05;
    track = tracker.update({object}, 1.4)[0];
    EXPECT_EQ(track.id, first.id);
    EXPECT_NEAR(track.object.center.x(), object.center.x(), 1e-9);
    EXPECT_EQ(track.observations, 1u);
    EXPECT_EQ(tracker.update({}, 1.6).size(), 1u);
    EXPECT_TRUE(tracker.update({}, 3.0).empty());
    EXPECT_NE(tracker.update({object}, 3.2)[0].id, first.id);
}

TEST(ObjectTracker, ConfirmsOnlyPersistentDetections) {
    ObjectTracker tracker(0.08, 0.008, 0.25, 4);
    Object object;
    object.center = {-0.4,0,0.02};
    object.size = {0.1,0.06,0.04};
    double time = 1;
    for (int index = 0; index < 20; ++index) {
        const auto &tracks = index % 2 ? tracker.update({}, time) : tracker.update({object}, time);
        for (const auto &track : tracks) EXPECT_FALSE(track.confirmed);
        time += 0.1;
    }
    tracker.clear();
    for (int index = 0; index < 4; ++index) {
        EXPECT_EQ(tracker.update({object}, time)[0].confirmed, index == 3);
        time += 0.1;
    }
    tracker.update({}, time);
    EXPECT_TRUE(tracker.update({object}, time + 0.1)[0].confirmed);
}
}
