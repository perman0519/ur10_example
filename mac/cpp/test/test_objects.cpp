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
