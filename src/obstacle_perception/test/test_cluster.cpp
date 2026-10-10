// obstacle_perception / test_cluster.cpp
// 【你写用例】W5 实现完成前应当是红的。
#include <gtest/gtest.h>

#include <numeric>
#include <vector>

#include "obstacle_perception/kdtree_cluster.hpp"

namespace {

using obstacle_perception::Cloud;
using obstacle_perception::CloudPtr;
using obstacle_perception::PointT;

// 两团点：一团位于 x≈1，另一团位于 x≈3，两团间距 2 m
CloudPtr makeTwoBlobs() {
  auto cloud = CloudPtr(new Cloud);
  for (int i = 0; i < 100; ++i) {
    PointT p;
    p.x = 1.0F + 0.02F * static_cast<float>(i % 10);
    p.y = 0.02F * static_cast<float>(i / 10);
    p.z = 0.0F;
    cloud->push_back(p);
  }
  for (int i = 0; i < 100; ++i) {
    PointT p;
    p.x = 3.0F + 0.02F * static_cast<float>(i % 10);
    p.y = 0.02F * static_cast<float>(i / 10);
    p.z = 0.0F;
    cloud->push_back(p);
  }
  return cloud;
}

std::vector<int> allIndices(const Cloud& cloud) {
  std::vector<int> idx(cloud.size());
  std::iota(idx.begin(), idx.end(), 0);
  return idx;
}

}  // namespace

TEST(Clustering, SplitsTwoSeparatedBlobs) {
  auto cloud = makeTwoBlobs();
  const auto idx = allIndices(*cloud);

  obstacle_perception::ClusterExtractor::Params params;
  params.tolerance = 0.10F;
  params.min_points = 20;
  params.max_points = 1000;
  params.use_kdtree = true;
  obstacle_perception::ClusterExtractor extractor(params);

  auto result = extractor.extractHand(*cloud, idx);
  ASSERT_EQ(result.clusters.size(), 2U) << "W5：BFS 聚类尚未实现";
  EXPECT_GT(result.clusters[0].indices.size(), 50U);
  EXPECT_GT(result.clusters[1].indices.size(), 50U);
}

TEST(Clustering, MergesWhenToleranceTooLarge) {
  auto cloud = makeTwoBlobs();
  const auto idx = allIndices(*cloud);

  obstacle_perception::ClusterExtractor::Params params;
  params.tolerance = 5.0F;      // 过大 → 两团应被合并成一簇
  params.min_points = 20;
  params.max_points = 100000;
  params.use_kdtree = true;
  obstacle_perception::ClusterExtractor extractor(params);

  auto result = extractor.extractHand(*cloud, idx);
  ASSERT_EQ(result.clusters.size(), 1U) << "W5：聚类半径过大时应合并";
}

TEST(Clustering, RegionQueryFindsLocalNeighborsOnly) {
  auto cloud = makeTwoBlobs();
  const auto idx = allIndices(*cloud);

  obstacle_perception::ClusterExtractor::Params params;
  params.tolerance = 0.10F;
  params.use_kdtree = true;
  obstacle_perception::ClusterExtractor extractor(params);

  // 用第 0 个点查询：应只找到第一团里的点（第一团下标 0..99）
  auto neighbors = extractor.regionQuery(*cloud, idx, 0);
  ASSERT_FALSE(neighbors.empty()) << "W5：regionQuery 尚未实现";
  for (int nb : neighbors) {
    EXPECT_LT(nb, 100) << "不应把第二团的点算作邻居";
  }
}

TEST(Clustering, FiltersOutTooSmallClusters) {
  auto cloud = CloudPtr(new Cloud);
  // 一堆 5 个点的孤立小簇 + 一堆 50 个点的簇
  for (int i = 0; i < 5; ++i) {
    PointT p; p.x = 10.0F + 0.01F * static_cast<float>(i); p.y = 0.0F; p.z = 0.0F;
    cloud->push_back(p);
  }
  for (int i = 0; i < 50; ++i) {
    PointT p; p.x = 1.0F + 0.01F * static_cast<float>(i); p.y = 0.0F; p.z = 0.0F;
    cloud->push_back(p);
  }
  const auto idx = allIndices(*cloud);

  obstacle_perception::ClusterExtractor::Params params;
  params.tolerance = 0.10F;
  params.min_points = 15;
  params.max_points = 1000;
  obstacle_perception::ClusterExtractor extractor(params);

  auto result = extractor.extractHand(*cloud, idx);
  ASSERT_EQ(result.clusters.size(), 1U) << "W5：应只保留大簇";
}
