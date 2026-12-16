#include "cdr.hpp"
#include "object_memory.hpp"
#include "object_stream.hpp"
#include <set>
#include <gtest/gtest.h>

using namespace ur10;

static Detection thing(int64_t id, double x, double y, std::optional<std::string> name = {}, double length = 0.1,
                       double width = 0.06) {
    Detection object;
    object.id = id;
    object.x = x;
    object.y = y;
    object.z = 0.03;
    object.length = length;
    object.width = width;
    object.name = name;
    object.judged = name.has_value();
    return object;
}

class Memory : public testing::Test {
protected:
    void show(const std::vector<Detection> &found, double seconds = 2, bool labelled = true) {
        for (const double end = now + seconds; now < end;) {
            now += 0.1;
            for (const auto &[number, old] : memory.update(found, {
                .hidden = [&](const Footprint &object) { return covered && distance(object, *covered) < 0.1; },
                .clear = [](const Outline &) { return true; }, .labelled = labelled}, now)) renamed[number] = old;
        }
    }

    std::set<int64_t> numbers() const {
        std::set<int64_t> result;
        for (const auto &object : memory.objects()) result.insert(object.id);
        return result;
    }

    Detection get(int64_t number) const {
        for (const auto &object : memory.objects())
            if (object.id == number) return object;
        throw std::out_of_range("no object " + std::to_string(number));
    }

    using Set = std::set<int64_t>;
    ObjectMemory memory;
    std::optional<Detection> covered;
    ObjectMemory::Renamed renamed;
    double now = 0;
};

TEST_F(Memory, HiddenObjectIsKeptForAMinute) {
    show({thing(1, -0.4, 0)});
    covered = thing(0, -0.4, 0);
    show({}, 50);
    EXPECT_EQ(numbers(), Set{1});
    EXPECT_TRUE(get(1).hidden);
    show({}, 12);
    EXPECT_EQ(numbers(), Set{});
}

TEST_F(Memory, TakenAwayInPlainView) {
    show({thing(1, -0.4, 0)});
    show({}, 1.2);
    EXPECT_EQ(numbers(), Set{1});
    show({}, 1);
    EXPECT_EQ(numbers(), Set{});
}

TEST_F(Memory, MouseGetsItsNumberBack) {
    show({thing(7, -0.4, 0, "mouse")});
    show({}, 3);
    show({thing(30, -0.2, 0.2, "mouse")});
    EXPECT_EQ(numbers(), Set{1});
}

TEST_F(Memory, MovedWhileTheArmCoversTheOldPlace) {
    show({thing(20, -0.44, -0.31, "mouse")});
    covered = thing(0, -0.44, -0.31);
    show({thing(31, -0.3, 0.1, "mouse", 0.06, 0.04)});
    EXPECT_EQ(numbers(), Set{1});
    EXPECT_DOUBLE_EQ(get(1).x, -0.3);
}

TEST_F(Memory, AnotherClassIsAnotherObject) {
    show({thing(20, -0.44, -0.31, "mouse")});
    covered = thing(0, -0.44, -0.31);
    show({thing(31, -0.3, 0.1, "cup")});
    EXPECT_EQ(numbers(), (Set{1, 2}));
}

TEST_F(Memory, TakingOneMouseAwayDoesNotRenameTheOther) {
    show({thing(20, -0.44, -0.31, "mouse"), thing(21, -0.3, 0.1, "mouse")});
    show({thing(21, -0.3, 0.1, "mouse")}, 3);
    EXPECT_EQ(numbers(), Set{2});
    EXPECT_TRUE(renamed.empty());
}

TEST_F(Memory, NameSurvivesAClassifierPause) {
    show({thing(1, -0.4, 0, "mouse")});
    show({thing(1, -0.4, 0)});
    EXPECT_EQ(get(1).name, "mouse");
}

TEST_F(Memory, NameIsDroppedOnceItIsJudgedUnknown) {
    show({thing(1, -0.4, 0, "mouse")});
    Detection unknown = thing(1, -0.4, 0);
    unknown.judged = true;
    show({unknown});
    EXPECT_EQ(get(1).name, std::nullopt);
}

TEST_F(Memory, NumberStaysWhateverTheJetsonCounts) {
    show({thing(47, -0.5, 0.2, "mouse")});
    show({thing(57, -0.5, 0.2, "mouse")}, 1);
    show({thing(57, -0.3, 0.1, "mouse")}, 1);
    EXPECT_EQ(numbers(), Set{1});
}

TEST_F(Memory, TheChosenNumberFollows) {
    show({thing(5, -0.4, 0, "mouse")});
    covered = thing(0, -0.4, 0);
    show({});
    show({thing(6, -0.5, 0.2)}, 0.3);
    EXPECT_EQ(numbers(), (Set{1, 2}));
    show({thing(6, -0.5, 0.2, "mouse")}, 0.2);
    EXPECT_EQ(numbers(), Set{1});
    EXPECT_EQ(renamed, (ObjectMemory::Renamed{{2, 1}}));
}

TEST_F(Memory, SizeDecidesWithoutClasses) {
    show({thing(20, -0.44, -0.31)});
    covered = thing(0, -0.44, -0.31);
    show({});
    Detection big = thing(30, -0.54, 0.07, {}, 0.2, 0.15);
    big.z = 0.1;
    show({big}, 0.3);
    EXPECT_EQ(numbers(), (Set{1, 2}));
    show({thing(31, -0.3, 0.1), big}, 0.3, false);
    EXPECT_EQ(numbers().size(), 2);
}

TEST_F(Memory, TwoMiceStayTwo) {
    const Detection first = thing(20, -0.44, -0.31, "mouse");
    show({first, thing(21, -0.3, 0.1, "mouse")});
    covered = first;
    show({thing(21, -0.3, 0.1, "mouse")});
    show({thing(40, -0.3, 0.1, "mouse")});
    EXPECT_EQ(numbers(), (Set{1, 2}));
    EXPECT_TRUE(get(1).hidden);
    EXPECT_FALSE(get(2).hidden);
}

TEST_F(Memory, TwoCandidatesKeepTheMemory) {
    show({thing(20, -0.44, -0.31, "mouse")});
    covered = thing(0, -0.44, -0.31);
    show({});
    show({thing(50, -0.3, 0.1, "mouse"), thing(51, -0.5, 0.2, "mouse")});
    EXPECT_TRUE(get(1).hidden);
}

TEST_F(Memory, RobotMeasuredAsAnObjectIsIgnored) {
    show({thing(1, -0.4, 0)});
    covered = thing(0, -0.4, 0);
    show({thing(5, -0.41, 0.01, {}, 0.2, 0.2)});
    EXPECT_EQ(numbers(), Set{1});
    EXPECT_DOUBLE_EQ(get(1).x, -0.4);
}

TEST_F(Memory, NoDoubleEntryAtOnePlace) {
    show({thing(2, -0.43, 0.15, "mouse"), thing(3, -0.3, 0.1, "mouse")});
    covered = thing(0, -0.3, 0.1);
    show({thing(2, -0.43, 0.15, "mouse")});
    EXPECT_EQ(numbers(), (Set{1, 2}));
    covered.reset();
    show({thing(2, -0.301, 0.101, "mouse")}, 0.2);
    EXPECT_EQ(numbers(), Set{1});
}

static Outline outline(const std::string &camera, int64_t id, double confidence) {
    Outline result;
    static_cast<Footprint &>(result) = {-0.433, 0.156, 0.026, 0.8, 0.095, 0.061};
    result.camera = camera;
    result.id = id;
    result.name = "mouse";
    result.confidence = confidence;
    return result;
}

// What the program sees of one mouse when only these cameras have a free view of it.
static std::vector<Detection> seenBy(const std::set<std::string> &clear, std::vector<Detection> measured, bool covered = false,
                                     std::vector<Outline> outlines = {outline("C920", 1001, 0.95), outline("D435i", 2001, 0.87)},
                                     bool depth_live = true) {
    Labels labels;
    labels.outlines = std::move(outlines);
    ObjectMemory memory;
    memory.update(combine(std::move(measured), labels), {
        .hidden = [&](const Footprint &) { return covered; },
        .clear = [&](const Outline &entry) { return clear.contains(entry.camera); }, .depth_live = depth_live}, 1);
    return memory.objects();
}

TEST(SingleView, OneCameraWithAFreeViewIsEnough) {
    for (const std::string camera : {"C920", "D435i"}) {
        const auto objects = seenBy({camera}, {});
        ASSERT_EQ(objects.size(), 1);
        EXPECT_EQ(objects[0].source, camera);
    }
    EXPECT_TRUE(seenBy({}, {}).empty());
    EXPECT_EQ(seenBy({"C920", "D435i"}, {}).size(), 1);
}

TEST(SingleView, OutlineTakesOverWhereTheArmHidesTheObject) {
    const Detection piece = thing(24, -0.455, 0.18, "mouse", 0.07, 0.03);
    const auto objects = seenBy({"C920"}, {piece}, true);
    ASSERT_EQ(objects.size(), 1);
    EXPECT_EQ(objects[0].source, "C920");
    EXPECT_DOUBLE_EQ(objects[0].x, -0.433);
    EXPECT_DOUBLE_EQ(objects[0].length, 0.095);
    EXPECT_TRUE(seenBy({}, {piece}, true).empty());
    EXPECT_EQ(seenBy({"C920"}, {piece}).at(0).source, "depth");
}

TEST(SingleView, ClearOutlineNamesAMeasuredObject) {
    const auto objects = seenBy({"D435i"}, {thing(24, -0.433, 0.156)});
    ASSERT_EQ(objects.size(), 1);
    EXPECT_EQ(objects[0].source, "depth");
    EXPECT_EQ(objects[0].name, "mouse");
    EXPECT_DOUBLE_EQ(objects[0].confidence, 0.87);
}

TEST(SingleView, UnsureOutlineCountsOnlyWithoutDepthCamera) {
    EXPECT_TRUE(seenBy({"C920"}, {}, false, {outline("C920", 1001, 0.52)}).empty());
    EXPECT_EQ(seenBy({"C920"}, {}, false, {outline("C920", 1001, 0.52)}, false).size(), 1);
}

TEST(Combine, OutlineNamesTheObjectOrStandsAlone) {
    Labels labels;
    labels.objects[5] = {"mouse", 0.9, 6};
    Outline near, far;
    near.x = -0.41;
    near.match = 5;
    far.x = -0.2;
    far.id = 1001;
    far.name = "cup";
    labels.outlines = {near, far};
    const auto objects = combine({thing(5, -0.4, 0)}, labels);
    ASSERT_EQ(objects.size(), 2);
    EXPECT_EQ(objects[0].name, "mouse");
    EXPECT_EQ(objects[0].outlines.size(), 1);
    EXPECT_EQ(objects[1].name, "cup");
    EXPECT_FALSE(objects[1].depth);
}

TEST(CdrReader, AlignsValuesAndRejectsShortMessages) {
    const std::string message("\0\1\0\0" "\5\0\0\0" "mous\0\0\0\0" "\0\0\0\0" "\0\0\0\0\0\0\xf0\x3f", 28);
    Cdr cdr(message);
    EXPECT_EQ(cdr.string(), "mous");
    EXPECT_DOUBLE_EQ(cdr.get<double>(), 1.0);
    EXPECT_THROW(cdr.get<uint8_t>(), std::runtime_error);
}
