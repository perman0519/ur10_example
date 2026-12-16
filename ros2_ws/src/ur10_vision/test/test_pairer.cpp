#include "ur10_vision/pairer.hpp"
#include <gtest/gtest.h>

namespace vision {
TEST(Pairer, NearestOnEitherSide) {
    Pairer<int> sync(35, 350, 6);
    sync.push(1, 969, 1, 1100);
    sync.push(0, 1000, 2, 1110);
    EXPECT_FALSE(sync.take(1110));
    sync.push(1, 1020, 3, 1120);
    auto pair = sync.take(1120);
    ASSERT_TRUE(pair);
    EXPECT_EQ(pair->second.data, 3);
    sync.push(1, 1090, 4, 1200);
    sync.push(1, 1155, 5, 1260);
    sync.push(0, 1100, 6, 1261);
    EXPECT_EQ(sync.take(1261).value().second.data, 4);
}

TEST(Pairer, StrictToleranceAndNoReuse) {
    Pairer<int> sync(35, 350, 6);
    sync.push(0, 100, 0, 200);
    sync.push(1, 136, 1, 201);
    EXPECT_FALSE(sync.take(201));
    sync.push(0, 101, 2, 202);
    ASSERT_TRUE(sync.take(202));
    sync.push(0, 120, 3, 203);
    sync.push(1, 136, 4, 204);
    EXPECT_FALSE(sync.take(204));
}

TEST(Pairer, BoundedAndFresh) {
    Pairer<int> sync(35, 350, 2);
    for (int stamp : {100, 101, 102}) sync.push(0, stamp, stamp, 110);
    EXPECT_EQ(sync.dropped[0], 1u);
    sync.push(1, 101, 1, 490);
    EXPECT_FALSE(sync.take(490));
    sync.push(0, 510, 2, 500);
    sync.push(1, 510, 3, 520);
    EXPECT_FALSE(sync.take(520));
    sync.push(0, 45, 4, 50);
    sync.push(1, 45, 5, 50);
    EXPECT_TRUE(sync.take(50));
}

TEST(Pairer, ExactDepthEitherArrivalOrder) {
    Pairer<int> exact(0, 350, 6);
    exact.push(1, 100, 1, 200);
    exact.push(0, 100, 2, 201);
    EXPECT_EQ(exact.take(201).value().second.data, 1);
    exact.push(0, 200, 3, 250);
    EXPECT_FALSE(exact.take(251));
    exact.push(1, 200, 4, 260);
    EXPECT_EQ(exact.take(260).value().first.data, 3);
    exact.push(1, 200, 5, 270);
    EXPECT_EQ(exact.dropped[1], 1u);
    EXPECT_FALSE(exact.take(270));
}

TEST(Pairer, MissingDepthNeverSubstitutesAdjacentFrame) {
    Pairer<int> exact(0, 350, 6);
    exact.push(0, 100, 1, 150);
    exact.push(1, 101, 2, 151);
    EXPECT_FALSE(exact.take(151));
    EXPECT_EQ(exact.dropped[0], 1u);
    exact.push(0, 200, 3, 250);
    exact.push(1, 200, 4, 251);
    EXPECT_EQ(exact.take(251).value().second.data, 4);
    exact.push(0, 300, 5, 320);
    exact.push(1, 300, 6, 660);
    EXPECT_FALSE(exact.take(660));
}

TEST(Pairer, TenAndFifteenHz) {
    Pairer<int> sync(35000, 350000, 6);
    int pairs = 0;
    for (int tick = 1; tick <= 33; ++tick) {
        int now = 1000000 + tick * 33333;
        if (tick % 3 == 0 && tick <= 30) sync.push(0, now - 100000, tick, now);
        if (tick % 2 == 0) sync.push(1, now - 110000, tick, now);
        while (auto pair = sync.take(now)) {
            EXPECT_LE(std::abs(pair->second.stamp - pair->first.stamp), 35000);
            ++pairs;
        }
    }
    EXPECT_EQ(pairs, 10);
}
}
