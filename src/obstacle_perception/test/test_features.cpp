#include <gtest/gtest.h>

#include <cmath>
#include <initializer_list>
#include <limits>

#include "obstacle_perception/obstacle_features.hpp"

namespace {
using obstacle_perception::Cloud;
using obstacle_perception::Cluster;
using obstacle_perception::ClusterResult;
using obstacle_perception::FeatureExtractor;
using obstacle_perception::PlaneModel;
using obstacle_perception::PointT;

Cluster clusterWith(std::initializer_list<int> indices) {
  Cluster cluster;
  cluster.indices = indices;
  return cluster;
}
}  // namespace

TEST(Features, MeasuresHeightAboveSlopedGroundAtCentroid) {
  Cloud cloud;
  cloud.push_back(PointT(4.0F, 2.0F, 1.5F));
  cloud.push_back(PointT(6.0F, 2.0F, 1.7F));
  FeatureExtractor::Params params;
  // z = 0.1*x + 0.05*y + 0.2; at (5,2), ground z is 0.8, not 0.2.
  const float norm = std::sqrt(1.0125F);
  params.ground_plane = PlaneModel{-0.1F / norm, -0.05F / norm,
                                  1.0F / norm, -0.2F / norm};
  params.ground_z = -10.0F;  // A supplied plane takes precedence.
  params.reference_origin = Eigen::Vector3f(2.0F, -2.0F, 20.0F);
  const auto result = FeatureExtractor(params).computeFeature(cloud, clusterWith({0, 1}), 7);
  EXPECT_NEAR(result.height, 0.8F, 1e-6F);
  EXPECT_NEAR(result.distance, 5.0F, 1e-6F);
  EXPECT_EQ(result.id, 7U);
}

TEST(Features, PreservesHorizontalGroundFallbackAndUntrustedGroundBehavior) {
  Cloud cloud;
  cloud.push_back(PointT(1.0F, 0.0F, 1.5F));
  FeatureExtractor::Params params;
  params.ground_z = 0.3F;
  EXPECT_NEAR(FeatureExtractor(params).computeFeature(cloud, clusterWith({0}), 0).height,
              1.2F, 1e-6F);
  params.has_ground = false;
  params.ground_plane = PlaneModel{0, 0, 1, -0.1F};
  EXPECT_FLOAT_EQ(FeatureExtractor(params).computeFeature(cloud, clusterWith({0}), 0).height,
                  0.0F);
}

TEST(Features, DoesNotPublishHeightFromInvalidGroundPlane) {
  Cloud cloud;
  cloud.push_back(PointT(1.0F, 0.0F, 1.5F));
  FeatureExtractor::Params params;
  params.ground_plane = PlaneModel{1, 0, 0, 0};
  EXPECT_FLOAT_EQ(FeatureExtractor(params).computeFeature(cloud, clusterWith({0}), 0).height,
                  0.0F);
  params.ground_plane = PlaneModel{0, 0, 1, std::numeric_limits<float>::quiet_NaN()};
  EXPECT_FLOAT_EQ(FeatureExtractor(params).computeFeature(cloud, clusterWith({0}), 0).height,
                  0.0F);
}

TEST(Features, CountsOnlyValidFinitePointsInCentroidAndConfidence) {
  Cloud cloud;
  cloud.push_back(PointT(2.0F, 4.0F, 1.0F));
  cloud.push_back(PointT(4.0F, 6.0F, 3.0F));
  cloud.push_back(PointT(std::numeric_limits<float>::quiet_NaN(), 0, 0));
  cloud.push_back(PointT(0, std::numeric_limits<float>::infinity(), 0));
  const FeatureExtractor extractor(FeatureExtractor::Params{});
  const auto expected = extractor.computeFeature(cloud, clusterWith({0, 1}), 0);
  const auto actual = extractor.computeFeature(cloud, clusterWith({-1, 0, 2, 1, 4, 3}), 0);
  EXPECT_EQ(actual.point_count, 2U);
  EXPECT_TRUE(actual.centroid.isApprox(Eigen::Vector3f(3, 5, 2)));
  EXPECT_TRUE(actual.min_pt.isApprox(expected.min_pt));
  EXPECT_TRUE(actual.max_pt.isApprox(expected.max_pt));
  EXPECT_TRUE(actual.dimensions.isApprox(expected.dimensions));
  EXPECT_FLOAT_EQ(actual.confidence, expected.confidence);
}

TEST(Features, OmitsEmptyAndEntirelyInvalidClustersEvenAtZeroConfidenceThreshold) {
  Cloud cloud;
  cloud.push_back(PointT(0, 0, std::numeric_limits<float>::infinity()));
  FeatureExtractor::Params params;
  params.min_confidence = 0.0F;
  const FeatureExtractor extractor(params);
  const auto feature = extractor.computeFeature(cloud, clusterWith({-1, 0, 1}), 3);
  EXPECT_EQ(feature.point_count, 0U);
  EXPECT_FLOAT_EQ(feature.confidence, 0.0F);
  EXPECT_TRUE(feature.dimensions.isZero());
  ClusterResult clusters;
  clusters.clusters = {clusterWith({}), clusterWith({-1, 0, 1})};
  EXPECT_TRUE(extractor.extract(cloud, clusters, 10).empty());
}

TEST(Features, OrdersAndLimitsValidObstaclesAfterDiscardingInvalidCluster) {
  Cloud cloud;
  cloud.push_back(PointT(5, 0, 1));
  cloud.push_back(PointT(1, 0, 1));
  cloud.push_back(PointT(3, 0, 1));
  ClusterResult clusters;
  clusters.clusters = {clusterWith({0}), clusterWith({-1}),
                       clusterWith({1}), clusterWith({2})};
  FeatureExtractor::Params params;
  params.min_confidence = 0.0F;
  const auto features = FeatureExtractor(params).extract(cloud, clusters, 2);
  ASSERT_EQ(features.size(), 2U);
  EXPECT_FLOAT_EQ(features[0].distance, 1.0F);
  EXPECT_FLOAT_EQ(features[1].distance, 3.0F);
  EXPECT_EQ(features[0].id, 0U);
  EXPECT_EQ(features[1].id, 1U);
}
