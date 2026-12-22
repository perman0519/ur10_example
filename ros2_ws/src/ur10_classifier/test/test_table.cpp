#include "ur10_classifier/status.hpp"
#include "ur10_classifier/wrist_depth.hpp"
#include <cmath>
#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>

using namespace classifier;

static const std::vector<cv::Point2d> markers{{-0.211, 0.255}, {-0.226, -0.316}, {-0.555, 0.273}, {-0.561, -0.315}};

// 1.1 m above the table, looking down at its middle from the front.
static Camera testCamera() {
    const cv::Vec3d position(-1.2, 0, 0.9), target(-0.39, 0, 0);
    const cv::Vec3d forward = cv::normalize(target - position), right = cv::normalize(forward.cross(cv::Vec3d(0, 0, 1)));
    const cv::Vec3d down = forward.cross(right);
    const cv::Matx33d rotation(right[0], down[0], forward[0], right[1], down[1], forward[1], right[2], down[2], forward[2]);
    return {{900, 0, 640, 0, 900, 360, 0, 0, 1}, {0.05, -0.1, 0, 0, 0}, {rotation, position}};
}

static Outline outlineOf(const Camera &camera, double x, double y, double yaw, double height = 0.027) {
    std::vector<cv::Point3d> corners;
    for (double a : {-0.05, 0.05})
        for (double b : {-0.03, 0.03})
            for (double z : {0.0, height})
                corners.emplace_back(x + std::cos(yaw)*a - std::sin(yaw)*b, y + std::sin(yaw)*a + std::cos(yaw)*b, z);
    const auto pixels = camera.project(corners);
    Outline hull;
    cv::convexHull(Outline(pixels.begin(), pixels.end()), hull);
    return hull;
}

static Found mouse(double confidence, double x = -0.44, double y = 0.155) {
    return {"mouse", confidence, {}, outlineOf(testCamera(), x, y, 0.8)};
}

class Search : public testing::Test {
protected:
    void show(std::vector<Found> found, double now, std::vector<Measured> measured = {}) {
        search.update(testCamera(), std::move(found), measured, now);
    }
    std::shared_ptr<Heights> heights = std::make_shared<Heights>(typicalHeights());
    TableSearch search{"C920", 1001, markers, heights};
};

TEST(Geometry, FitsStandingBox) {
    const Size size{0.075, 0.075, 0.110};
    for (const auto &[x, y, yaw] : {std::tuple{-0.45, 0.15, 0.3}, {-0.35, -0.2, -0.6}, {-0.5, 0.0, 0.0}}) {
        const auto pixels = testCamera().project(boxCorners({x, y, yaw, size[0], size[1]}, size[2]));
        const Outline outline(pixels.begin(), pixels.end());
        const auto place = fitBox(testCamera(), outline, size);
        ASSERT_TRUE(place);
        EXPECT_LT(std::hypot(place->x - x, place->y - y), 0.002);
        EXPECT_LT(std::abs(std::remainder(place->yaw - yaw, CV_PI / 2)), 0.05);
    }
    EXPECT_FALSE(fitBox(testCamera(), outlineOf(testCamera(), -0.4, 0, 0.2), size));
}

TEST(Geometry, SizeAtDistance) {
    auto upright = [](float width, float height) { return Outline{{0, 0}, {width, 0}, {width, height}, {0, height}}; };
    EXPECT_TRUE(plausibleSize(upright(165, 200), 0.058, 614, 0.217));
    EXPECT_TRUE(plausibleSize(upright(60, 108), 0.058, 614, 0.6));
    EXPECT_FALSE(plausibleSize(upright(46, 25), 0.058, 614, 0.217));
    EXPECT_FALSE(plausibleSize(upright(400, 400), 0.058, 614, 0.217));
    EXPECT_FALSE(plausibleSize(upright(165, 200), 0.058, 614, -0.1));
}

TEST(Geometry, FingerArea) {
    const cv::Rect2f finger(110, 240, 220, 240);
    EXPECT_TRUE(inside({251, 258, 66, 41}, finger));
    EXPECT_FALSE(inside({346, 104, 194, 198}, finger));
    EXPECT_FALSE(inside({200, 100, 120, 200}, finger));
}

TEST(Geometry, KnownRectangle) {
    const double proportion = 104.0 / 58;
    for (double degrees : {0.0, 35.0, 90.0, -60.0}) {
        const cv::RotatedRect whole({300, 200}, {208, 116}, float(degrees));
        Outline corners(4);
        whole.points(corners.data());
        const auto box = knownRectangle(corners, proportion);
        EXPECT_LT(cv::norm(box.center - whole.center), 1);
        EXPECT_NEAR(box.size.area(), whole.size.area(), 200);
    }
    for (double visible : {200.0, 150.0, 120.0}) {
        const float top = 100, left = 250;
        const auto box = knownRectangle({{left, top}, {left + 116, top}, {left + 116, float(top + visible)},
                                         {left, float(top + visible)}}, proportion);
        EXPECT_NEAR(box.center.x, left + 58, 1);
        EXPECT_NEAR(box.center.y, top + 104, 1);
        EXPECT_NEAR(box.size.width, 208, 1);
    }
}

TEST(Geometry, PoseFromOneOutline) {
    for (const auto &[x, y, yaw] : {std::tuple{-0.45, 0.15, 0.8}, {-0.35, -0.2, -0.4}, {-0.5, 0.0, 1.4}}) {
        const auto pose = footprint(testCamera(), outlineOf(testCamera(), x, y, yaw), 0.027);
        ASSERT_TRUE(pose);
        EXPECT_LT(std::hypot(pose->x - x, pose->y - y), 0.008);
        EXPECT_LT(std::abs(halfTurn(pose->yaw - yaw)), 0.3);
        EXPECT_NEAR(pose->length, 0.10, 0.02);
        EXPECT_NEAR(pose->width, 0.06, 0.02);
    }
}

TEST_F(Search, ConfirmsMatchesAndForgets) {
    const std::vector<Measured> depth{{24, {}, -0.455, 0.18, 0.026}};
    for (int turn = 0; turn < 4; ++turn) {
        EXPECT_EQ(search.confirmed().size(), turn >= 3);
        show({mouse(0.88)}, turn * 0.4, depth);
    }
    const Track track = search.confirmed().at(0);
    EXPECT_EQ(track.match, 24);
    EXPECT_EQ(track.height, 0.026);
    show({mouse(0.88)}, 1.6);
    EXPECT_EQ(search.confirmed().at(0).id, track.id);
    EXPECT_EQ(search.confirmed().at(0).match, std::nullopt);
    EXPECT_EQ(heights->at("mouse"), 0.026);
    show({}, 2.0);
    EXPECT_EQ(search.confirmed().size(), 1);
    show({}, 4.0);
    EXPECT_TRUE(search.confirmed().empty());
}

TEST_F(Search, IgnoresWhatIsNotOnTheTable) {
    for (int turn = 0; turn < 4; ++turn) show({mouse(0.9, -0.1, 0.1)}, turn * 0.4);
    EXPECT_TRUE(search.tracks().empty());
}

TEST_F(Search, WeakDetectionOnlyKeepsAKnownObject) {
    for (int turn = 0; turn < 4; ++turn) show({mouse(0.3)}, turn * 0.4);
    EXPECT_TRUE(search.tracks().empty());
    for (int turn = 4; turn < 16; ++turn) show({mouse(turn < 8 ? 0.8 : 0.3)}, turn * 0.4);
    EXPECT_EQ(search.confirmed().size(), 1);
}

TEST(Names, CropKeepsTheObjectWhereItSays) {
    cv::Mat image = cv::Mat::zeros(480, 848, CV_8UC3);
    const cv::Rect object(700, 40, 60, 30);
    image(object).setTo(cv::Scalar::all(255));
    const Crop result = crop(image, object);
    const cv::Rect inside(result.object.x + 2, result.object.y + 2, result.object.width - 4, result.object.height - 4);
    EXPECT_EQ(result.image.size(), cv::Size(crop_size, crop_size));
    EXPECT_GT(cv::mean(result.image(inside))[0], 250);
    EXPECT_FLOAT_EQ(result.object.width, crop_size / 2.5f);
    for (const cv::Rect &edge : {cv::Rect(0, 0, 40, 30), cv::Rect(820, 460, 28, 20)})
        EXPECT_EQ(crop(image, edge).image.size(), cv::Size(crop_size, crop_size));
}

TEST(Names, OnlyADetectionOnTheObjectCounts) {
    const cv::Rect2f object(100, 100, 100, 100);
    EXPECT_EQ(bestName({{"cup", 0.9, {0, 0, 50, 50}, {}}, {"mouse", 0.6, {105, 100, 100, 100}, {}}}, object).name, "mouse");
    EXPECT_EQ(bestName({{"mouse", 0.1, object, {}}}, object).name, std::nullopt);
}

TEST(Names, SingleMisfireIsNoName) {
    Labels labels;
    for (int look = 0; look < 10; ++look) {
        labels.look(5, look == 3 ? Name{"mouse", 0.6} : Name{}, look);
        EXPECT_EQ(labels.name(5).name, std::nullopt);
    }
}

TEST(StatusText, ObjectsInMetres) {
    const Status status = parseStatus("state: TRACKING\nstamp_ns: 5\nobjects:\n"
                                      "  - {id: 1, xyz_mm: 1 2 3, size_mm: 90 60 27, box_px: 267 236 78 56, views: 2}\n");
    EXPECT_EQ(status.stamp, 5);
    ASSERT_EQ(status.objects.size(), 1);
    EXPECT_EQ(status.objects[0].id, 1);
    EXPECT_EQ(status.objects[0].box, cv::Rect(267, 236, 78, 56));
    EXPECT_DOUBLE_EQ(status.objects[0].y, 0.002);
    EXPECT_DOUBLE_EQ(status.objects[0].height, 0.027);
    EXPECT_TRUE(parseStatus("state: NO_OBJECTS\nstamp_ns: 7\nobjects:\n  []").objects.empty());
    EXPECT_EQ(parseStatus("state: INVALID\nreason: x").stamp, std::nullopt);
    EXPECT_ANY_THROW(parseStatus("stamp_ns: 5\nobjects: [{id: 1, xyz_mm: 1 2, size_mm: 1 2 3, box_px: 1 2 3 4}]"));
}

TEST(Names, NeedAgreeingLooks) {
    Labels labels;
    labels.look(1, {"mouse", 0.9}, 0);
    EXPECT_EQ(labels.name(1).name, std::nullopt);
    labels.look(1, {"mouse", 0.8}, 0.3);
    EXPECT_EQ(labels.name(1).name, "mouse");
    EXPECT_FALSE(labels.due(1, 1.0));
    for (double time : {2.3, 4.3}) labels.look(1, {}, time);
    EXPECT_EQ(labels.name(1).name, std::nullopt);
    labels.keep({}, 10);
    EXPECT_EQ(labels.looks(1), 0);
}

static const cv::Matx33d wrist_matrix(614, 0, 331, 0, 614, 234, 0, 0, 1);

// Depth picture of a tilted table 0.51 m away with a block on it, outlines as the network would give them.
static std::pair<cv::Mat, Outline> wristView(double length, double width, double height, double noise = 0) {
    const cv::Vec3d normal = cv::normalize(cv::Vec3d(-0.06, -0.02, -1));
    const Plane table{normal, 0.51};
    const cv::Vec3d across = cv::normalize(cv::Vec3d(0, 1, 0).cross(normal)), along = normal.cross(across);
    cv::Mat depth(480, 640, CV_16UC1), block = cv::Mat::zeros(480, 640, CV_8UC1);
    cv::RNG random(3);
    for (int row = 0; row < depth.rows; ++row)
        for (int column = 0; column < depth.cols; ++column) {
            const cv::Vec3d ray((column - 331) / 614.0, (row - 234) / 614.0, 1);
            const double top = -(table.distance - height) / normal.dot(ray), floor = -table.distance / normal.dot(ray);
            const cv::Vec3d hit = ray * top;
            const bool on = std::abs(across.dot(hit) - 0.05) < length / 2 && std::abs(along.dot(hit)) < width / 2;
            depth.at<uint16_t>(row, column) = uint16_t(std::lround(((on ? top : floor) + random.gaussian(noise)) * 1000));
            if (on) block.at<uint8_t>(row, column) = 255;
        }
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(block, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    return {depth, Outline(contours.at(0).begin(), contours.at(0).end())};
}

TEST(WristDepth, MeasuresMouseAndBox) {
    for (const Size &size : {Size{0.104, 0.058, 0.032}, Size{0.075, 0.075, 0.105}}) {
        const auto [depth, outline] = wristView(size[0], size[1], size[2], 0.002);
        const auto table = tablePlane(depth, wrist_matrix, {outline});
        ASSERT_TRUE(table);
        EXPECT_NEAR(table->distance, 0.51, 0.001);
        const auto seen = measureDepth(depth, wrist_matrix, outline, *table);
        ASSERT_TRUE(seen);
        EXPECT_NEAR(seen->height, size[2], 0.005);
        EXPECT_NEAR(seen->length, size[0], 0.008);
        EXPECT_NEAR(seen->width, size[1], 0.008);
        EXPECT_NEAR(table->height(seen->top), seen->height, 1e-6);
        EXPECT_NEAR(seen->distance, 0.51 - size[2], 0.01);
    }
}

TEST(WristDepth, NothingWithoutDepth) {
    const auto [depth, outline] = wristView(0.104, 0.058, 0.032);
    EXPECT_FALSE(tablePlane({}, wrist_matrix, {}));
    EXPECT_FALSE(tablePlane(cv::Mat::zeros(depth.size(), CV_16UC1), wrist_matrix, {}));
    EXPECT_FALSE(depthOf({}, outline));
    const auto table = tablePlane(depth, wrist_matrix, {outline});
    ASSERT_TRUE(table);
    EXPECT_FALSE(measureDepth(cv::Mat::zeros(depth.size(), CV_16UC1), wrist_matrix, outline, *table));
}

TEST(WristDepth, FlatPictureHasNoSize) {
    const auto [depth, outline] = wristView(0.104, 0.058, 0.0);
    const auto table = tablePlane(depth, wrist_matrix, {});
    ASSERT_TRUE(table);
    EXPECT_FALSE(measureDepth(depth, wrist_matrix, outline, *table));
}
