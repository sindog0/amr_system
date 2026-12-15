#include "robot_pose_estimation/pose_filter.hpp"
#include <gtest/gtest.h>

namespace
{
using namespace carton;
constexpr int64_t tick = 100000000;
const Detection a{{0.82, 0.1, 0.665}, 0};

TEST(PoseFilter, FiveDistinctFramesAndMean)
{
  PoseFilter f({});
  for (int i = 1; i <= 4; ++i) {
    EXPECT_FALSE(f.update(i * tick, i * tick, {a}));
    EXPECT_FALSE(f.update(i * tick, i * tick, {a}));
  }
  auto b = a;
  b.center[1] += 0.004;
  auto result = f.update(5 * tick, 5 * tick, {b});
  ASSERT_TRUE(result);
  EXPECT_NEAR(result->center[1], 0.1008, 1e-8);
}

TEST(PoseFilter, MissingOrAmbiguousFrameResets)
{
  for (auto input : {std::vector<Detection>{}, std::vector<Detection>{a, a}}) {
    PoseFilter f({2});
    f.update(tick, tick, {a});
    EXPECT_FALSE(f.update(2 * tick, 2 * tick, input));
    EXPECT_FALSE(f.update(3 * tick, 3 * tick, {a}));
    EXPECT_TRUE(f.update(4 * tick, 4 * tick, {a}));
  }
}

TEST(PoseFilter, RejectsDriftAndYawJump)
{
  PoseFilter f({3});
  auto b = a;
  for (int i = 1; i <= 3; ++i) {
    b.center[0] += 0.003;
    EXPECT_FALSE(f.update(i * tick, i * tick, {b}));
  }
  b.yaw = 0.06;
  EXPECT_FALSE(f.update(4 * tick, 4 * tick, {b}));
  EXPECT_FALSE(f.update(5 * tick, 5 * tick, {b}));
  EXPECT_TRUE(f.update(6 * tick, 6 * tick, {b}));
}

TEST(PoseFilter, StaleFutureGapAndClockReset)
{
  PoseFilter f({2});
  f.update(tick, tick, {a});
  EXPECT_FALSE(f.update(2 * tick, 8 * tick, {a}));
  EXPECT_FALSE(f.update(9 * tick, 8 * tick, {a}));
  EXPECT_FALSE(f.update(10 * tick, 10 * tick, {a}));
  EXPECT_FALSE(f.update(14 * tick, 14 * tick, {a}));
  EXPECT_FALSE(f.update(tick, tick, {a}));
  EXPECT_TRUE(f.update(2 * tick, 2 * tick, {a}));
}

TEST(PoseFilter, CircularMean)
{
  PoseFilter f({2});
  f.update(tick, tick, {{a.center, CV_PI - 0.01}});
  auto result = f.update(2 * tick, 2 * tick, {{a.center, -CV_PI + 0.01}});
  ASSERT_TRUE(result);
  EXPECT_NEAR(std::abs(result->yaw), CV_PI, 1e-9);
}
}
