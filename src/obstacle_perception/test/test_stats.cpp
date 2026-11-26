#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

#include "obstacle_perception/stats.hpp"

using obstacle_perception::StageStats;
using obstacle_perception::StageTiming;

TEST(StageStats, FirstFrameIsNotBiasedTowardZero) {
  StageStats stats;
  StageTiming first;
  first.tf_ms = 1.0;
  first.filter_ms = 2.0;
  first.ground_ms = 3.0;
  first.cluster_ms = 4.0;
  first.features_ms = 5.0;
  first.total_ms = 20.0;
  stats.update(first, {});
  EXPECT_DOUBLE_EQ(stats.smoothed().tf_ms, 1.0);
  EXPECT_DOUBLE_EQ(stats.smoothed().filter_ms, 2.0);
  EXPECT_DOUBLE_EQ(stats.smoothed().ground_ms, 3.0);
  EXPECT_DOUBLE_EQ(stats.smoothed().cluster_ms, 4.0);
  EXPECT_DOUBLE_EQ(stats.smoothed().features_ms, 5.0);
  EXPECT_DOUBLE_EQ(stats.smoothed().total_ms, 20.0);
  EXPECT_DOUBLE_EQ(stats.averageFps(), 50.0);

  StageTiming second;
  second.total_ms = 40.0;
  stats.update(second, {});
  EXPECT_EQ(stats.frameCount(), 2U);
  EXPECT_DOUBLE_EQ(stats.smoothed().total_ms, 24.0);
  EXPECT_NEAR(stats.averageFps(), 2000.0 / 60.0, 1e-12);
}

TEST(StageStats, EmptyStatsHaveNoThroughput) {
  StageStats stats;
  EXPECT_EQ(stats.frameCount(), 0U);
  EXPECT_DOUBLE_EQ(stats.averageFps(), 0.0);
  EXPECT_DOUBLE_EQ(stats.smoothed().total_ms, 0.0);
}

TEST(StageStats, RejectsInvalidSmoothingFactor) {
  for (double alpha : {0.0, -0.1, 1.1,
                       std::numeric_limits<double>::infinity(),
                       std::numeric_limits<double>::quiet_NaN()}) {
    EXPECT_THROW(StageStats stats(alpha), std::invalid_argument);
  }
  EXPECT_NO_THROW(StageStats stats(1.0));
}
