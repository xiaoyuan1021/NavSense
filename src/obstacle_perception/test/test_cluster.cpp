// obstacle_perception / test_cluster.cpp
// 【你写用例】W5 实现完成前应当是红的。
#include <gtest/gtest.h>

#include <algorithm>
#include <limits>
#include <numeric>
#include <string>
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

TEST(Clustering, DuplicateIndicesDoNotInflateClusterSize) {
  auto cloud = CloudPtr(new Cloud);
  cloud->push_back(PointT(1.0F, 0.0F, 0.0F));
  cloud->push_back(PointT(1.02F, 0.0F, 0.0F));
  const std::vector<int> indices{0, 1, 0, -1, 1, 99};
  obstacle_perception::ClusterExtractor::Params params;
  params.min_points = 3;
  for (const std::string method : {"hand", "pcl"}) {
    SCOPED_TRACE(method);
    EXPECT_TRUE(obstacle_perception::ClusterExtractor(params)
                    .extract(cloud, indices, method).clusters.empty());
  }

  params.min_points = 2;
  params.max_points = 2;
  for (const std::string method : {"hand", "pcl"}) {
    SCOPED_TRACE(method);
    const auto result = obstacle_perception::ClusterExtractor(params)
                            .extract(cloud, indices, method);
    ASSERT_EQ(result.clusters.size(), 1U);
    auto actual = result.clusters.front().indices;
    std::sort(actual.begin(), actual.end());
    EXPECT_EQ(actual, (std::vector<int>{0, 1}));
    EXPECT_NEAR(result.clusters.front().centroid.x(), 1.01F, 1e-6F);
  }
}

TEST(Clustering, SkipsNonFinitePointsAndPreservesOriginalIndices) {
  auto cloud = CloudPtr(new Cloud);
  cloud->push_back(PointT(std::numeric_limits<float>::quiet_NaN(), 0, 0));
  cloud->push_back(PointT(1.0F, 0, 0));
  cloud->push_back(PointT(0, std::numeric_limits<float>::infinity(), 0));
  cloud->push_back(PointT(1.02F, 0, 0));
  cloud->push_back(PointT(3.0F, 0, 0));
  cloud->is_dense = true;  // Do not trust an incorrect producer hint.
  const std::vector<int> indices{3, 0, 1, 2, 4, 3, -1, 99};
  obstacle_perception::ClusterExtractor::Params params;
  params.min_points = 1;
  for (const std::string method : {"hand", "pcl"}) {
    SCOPED_TRACE(method);
    const auto result = obstacle_perception::ClusterExtractor(params)
                            .extract(cloud, indices, method);
    std::vector<std::vector<int>> actual;
    for (const auto& cluster : result.clusters) {
      auto sorted = cluster.indices;
      std::sort(sorted.begin(), sorted.end());
      actual.push_back(sorted);
      EXPECT_TRUE(cluster.centroid.allFinite());
      EXPECT_TRUE(cluster.min_pt.allFinite());
      EXPECT_TRUE(cluster.max_pt.allFinite());
    }
    std::sort(actual.begin(), actual.end());
    EXPECT_EQ(actual, (std::vector<std::vector<int>>{{1, 3}, {4}}));
  }
  params.use_kdtree = false;
  const auto brute = obstacle_perception::ClusterExtractor(params).extractHand(*cloud, indices);
  ASSERT_EQ(brute.clusters.size(), 2U);
  for (const auto& cluster : brute.clusters) {
    EXPECT_TRUE(cluster.centroid.allFinite());
  }
}

TEST(Clustering, EmptyOrEntirelyInvalidSubsetsProduceNoClusters) {
  obstacle_perception::ClusterExtractor::Params params;
  params.min_points = 1;
  const obstacle_perception::ClusterExtractor extractor(params);
  auto cloud = CloudPtr(new Cloud);
  for (const std::string method : {"hand", "pcl"}) {
    SCOPED_TRACE(method);
    EXPECT_TRUE(extractor.extract(cloud, {-1, 0, 9}, method).clusters.empty());
  }
  cloud->push_back(PointT(0, 0, std::numeric_limits<float>::quiet_NaN()));
  for (const std::string method : {"hand", "pcl"}) {
    SCOPED_TRACE(method);
    EXPECT_TRUE(extractor.extract(cloud, {-1, 0, 9}, method).clusters.empty());
    EXPECT_TRUE(extractor.extract(cloud, {}, method).clusters.empty());
  }
}

TEST(Clustering, QueryIgnoresDuplicatesAndInvalidPointsInBothSearchModes) {
  Cloud cloud;
  cloud.push_back(PointT(0, 0, 0));
  cloud.push_back(PointT(0.02F, 0, 0));
  cloud.push_back(PointT(std::numeric_limits<float>::quiet_NaN(), 0, 0));
  const std::vector<int> indices{1, 1, 2, -1, 99};
  for (bool use_kdtree : {false, true}) {
    SCOPED_TRACE(use_kdtree);
    obstacle_perception::ClusterExtractor::Params params;
    params.use_kdtree = use_kdtree;
    const obstacle_perception::ClusterExtractor extractor(params);
    // A finite query may lie outside the subset; only returned neighbors must belong to it.
    EXPECT_EQ(extractor.regionQuery(cloud, indices, 0), (std::vector<int>{1}));
    EXPECT_TRUE(extractor.regionQuery(cloud, indices, 2).empty());
    EXPECT_TRUE(extractor.regionQuery(cloud, indices, -1).empty());
    EXPECT_TRUE(extractor.regionQuery(cloud, indices, 99).empty());
  }
}

TEST(Clustering, UnselectedBridgeCannotJoinSeparateClusters) {
  auto cloud = CloudPtr(new Cloud);
  cloud->push_back(PointT(0, 0, 0));
  cloud->push_back(PointT(0.1F, 0, 0));  // Excluded bridge between selected endpoints.
  cloud->push_back(PointT(0.2F, 0, 0));
  obstacle_perception::ClusterExtractor::Params params;
  params.min_points = 1;
  params.tolerance = 0.15F;
  for (const std::string method : {"hand", "pcl"}) {
    SCOPED_TRACE(method);
    const auto result = obstacle_perception::ClusterExtractor(params)
                            .extract(cloud, {0, 2}, method);
    ASSERT_EQ(result.clusters.size(), 2U);
    for (const auto& cluster : result.clusters) {
      ASSERT_EQ(cluster.indices.size(), 1U);
      EXPECT_NE(cluster.indices.front(), 1);
    }
  }
}
