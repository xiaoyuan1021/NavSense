// obstacle_perception / test_pipeline.cpp
// 【你写用例】端到端：一片已在目标坐标系下的点云 → 障碍物列表。W6 前应当是红的。
#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <vector>

#include "obstacle_perception/pipeline.hpp"

namespace {

using obstacle_perception::Cloud;
using obstacle_perception::CloudPtr;
using obstacle_perception::PointT;

// 地面（z=0）+ 两个立方体障碍，坐标已假设在 base_link 下
CloudPtr makeScene() {
  auto cloud = CloudPtr(new Cloud);
  // 地面：x ∈ [-1, 6], y ∈ [-1.5, 1.5]，间距 0.05
  for (float x = -1.0F; x <= 6.0F; x += 0.05F) {
    for (float y = -1.5F; y <= 1.5F; y += 0.05F) {
      PointT p; p.x = x; p.y = y; p.z = 0.0F;
      cloud->push_back(p);
    }
  }
  // 障碍 1：(2.0, 0.4)，0.4 x 0.4 x 0.8
  for (float x = 1.8F; x <= 2.2F; x += 0.03F) {
    for (float y = 0.2F; y <= 0.6F; y += 0.03F) {
      for (float z = 0.05F; z <= 0.8F; z += 0.05F) {
        PointT p; p.x = x; p.y = y; p.z = z;
        cloud->push_back(p);
      }
    }
  }
  // 障碍 2：(4.0, -0.8)，0.5 x 0.5 x 0.7
  for (float x = 3.75F; x <= 4.25F; x += 0.03F) {
    for (float y = -1.05F; y <= -0.55F; y += 0.03F) {
      for (float z = 0.05F; z <= 0.7F; z += 0.05F) {
        PointT p; p.x = x; p.y = y; p.z = z;
        cloud->push_back(p);
      }
    }
  }
  return cloud;
}

}  // namespace

TEST(Pipeline, DetectsTwoObstacles) {
  obstacle_perception::PipelineConfig cfg;
  cfg.voxel_leaf_size = 0.0F;          // 测试里不降采样，保证点数可控
  cfg.roi_min = Eigen::Vector3f(-2.0F, -1.5F, -0.30F);
  cfg.roi_max = Eigen::Vector3f(6.0F, 1.5F, 2.00F);
  cfg.ground_method = "ransac";
  cfg.cluster_method = "hand";
  cfg.random_seed = 42;

  obstacle_perception::PerceptionPipeline pipeline(cfg);
  auto result = pipeline.process(makeScene());

  ASSERT_GE(result.obstacles.size(), 2U) << "W6：端到端尚未实现";
  EXPECT_LE(result.obstacles.size(), 4U) << "不应把地面碎片也报成障碍";

  // 最近的障碍应在 x≈2 附近
  EXPECT_NEAR(result.obstacles.front().centroid.x(), 2.0, 0.3);
}

TEST(Pipeline, HandlesEmptyCloud) {
  obstacle_perception::PipelineConfig cfg;
  obstacle_perception::PerceptionPipeline pipeline(cfg);

  auto empty = CloudPtr(new Cloud);
  auto result = pipeline.process(empty);
  EXPECT_TRUE(result.obstacles.empty());
  EXPECT_EQ(result.points_in, 0U);
}

TEST(Pipeline, HandlesNullCloud) {
  obstacle_perception::PipelineConfig cfg;
  obstacle_perception::PerceptionPipeline pipeline(cfg);

  obstacle_perception::CloudConstPtr null_cloud;
  auto result = pipeline.process(null_cloud);
  EXPECT_TRUE(result.obstacles.empty());
}

TEST(Pipeline, RecordsStageTiming) {
  obstacle_perception::PipelineConfig cfg;
  cfg.voxel_leaf_size = 0.0F;
  obstacle_perception::PerceptionPipeline pipeline(cfg);

  auto result = pipeline.process(makeScene());
  const auto& timing = pipeline.lastTiming();
  EXPECT_GT(timing.total_ms, 0.0) << "W7：分阶段计时尚未实现";
  EXPECT_GT(timing.total_ms, timing.filter_ms + timing.ground_ms +
                                timing.cluster_ms + timing.features_ms);
}

TEST(Pipeline, NullInputClearsPreviousDebugClouds) {
  obstacle_perception::PerceptionPipeline pipeline({});
  pipeline.process(makeScene());
  ASSERT_FALSE(pipeline.filteredCloud()->empty());
  ASSERT_FALSE(pipeline.groundCloud()->empty());
  ASSERT_FALSE(pipeline.nongroundCloud()->empty());

  const auto result = pipeline.process(nullptr);
  EXPECT_TRUE(result.obstacles.empty());
  EXPECT_EQ(result.points_in, 0U);
  EXPECT_TRUE(pipeline.filteredCloud()->empty());
  EXPECT_TRUE(pipeline.groundCloud()->empty());
  EXPECT_TRUE(pipeline.nongroundCloud()->empty());
  EXPECT_EQ(pipeline.lastTiming().filter_ms, 0.0);
  EXPECT_EQ(pipeline.lastTiming().cluster_ms, 0.0);
}

TEST(Pipeline, InvalidConfigUpdatePreservesWorkingConfiguration) {
  obstacle_perception::PipelineConfig config;
  obstacle_perception::PerceptionPipeline pipeline(config);
  const auto cloud = makeScene();
  const auto before = pipeline.process(cloud);
  ASSERT_FALSE(before.obstacles.empty());

  config.cluster_tolerance = -1.0F;
  EXPECT_THROW(pipeline.setConfig(config), std::invalid_argument);
  const auto after = pipeline.process(cloud);
  ASSERT_EQ(after.obstacles.size(), before.obstacles.size());
  EXPECT_EQ(after.points_after_filter, before.points_after_filter);
  EXPECT_FLOAT_EQ(after.obstacles.front().distance, before.obstacles.front().distance);
  EXPECT_THROW(obstacle_perception::PerceptionPipeline invalid(config),
               std::invalid_argument);
}
