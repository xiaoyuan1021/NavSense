// obstacle_perception / test_ground_segmentation.cpp
// 【你写用例】这些用例在 W4 实现完成前应当是红的。
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "obstacle_perception/ground_segmentation.hpp"

namespace {

using obstacle_perception::Cloud;
using obstacle_perception::CloudPtr;
using obstacle_perception::PointT;

// 水平地面（z=0，10m x 10m 网格）+ 一个立在 (5,5) 的 0.5m 立方体
CloudPtr makeGroundWithBox() {
  auto cloud = CloudPtr(new Cloud);
  for (float x = 0.0F; x <= 10.0F; x += 0.1F) {
    for (float y = 0.0F; y <= 10.0F; y += 0.1F) {
      PointT p;
      p.x = x; p.y = y; p.z = 0.0F;
      cloud->push_back(p);
    }
  }
  for (float x = 4.75F; x <= 5.25F; x += 0.05F) {
    for (float y = 4.75F; y <= 5.25F; y += 0.05F) {
      for (float z = 0.05F; z <= 0.50F; z += 0.05F) {
        PointT p;
        p.x = x; p.y = y; p.z = z;
        cloud->push_back(p);
      }
    }
  }
  return cloud;
}

}  // namespace

TEST(GroundSegmentation, FitsHorizontalPlane) {
  auto cloud = makeGroundWithBox();
  obstacle_perception::GroundSegmenter::Params params;
  params.distance_threshold = 0.02F;
  params.max_iterations = 200;
  obstacle_perception::GroundSegmenter seg(params);

  obstacle_perception::PlaneModel plane;
  std::vector<int> inliers;
  ASSERT_TRUE(seg.fitPlaneRansac(*cloud, plane, inliers)) << "W4：RANSAC 尚未实现";
  EXPECT_GT(plane.c, 0.98F) << "地面平面法向应接近 +Z";
  EXPECT_GT(inliers.size(), 5000U);
}

TEST(GroundSegmentation, SeparatesGroundFromObstacle) {
  auto cloud = makeGroundWithBox();
  obstacle_perception::GroundSegmenter::Params params;
  params.distance_threshold = 0.02F;
  params.max_iterations = 200;
  obstacle_perception::GroundSegmenter seg(params);

  auto result = seg.segment(cloud, "ransac");
  ASSERT_TRUE(result.valid) << "W4：segment() 尚未实现";
  EXPECT_GT(result.ground_indices.size(), 5000U);
  EXPECT_GT(result.nonground_indices.size(), 500U) << "障碍物点应被判为非地面";
  EXPECT_LT(result.nonground_indices.size(), 3000U) << "不应把大量地面点误判为非地面";
}

TEST(GroundSegmentation, RejectsCollinearPoints) {
  obstacle_perception::PointT a{}, b{}, c{};
  a.x = 0.0F; a.y = 0.0F; a.z = 0.0F;
  b.x = 1.0F; b.y = 0.0F; b.z = 0.0F;
  c.x = 2.0F; c.y = 0.0F; c.z = 0.0F;
  obstacle_perception::PlaneModel plane;
  EXPECT_FALSE(obstacle_perception::GroundSegmenter::planeFrom3Points(a, b, c, plane))
      << "三点共线时应返回 false";
}

TEST(GroundSegmentation, NormalAngleCheckPassesForFlatGround) {
  auto cloud = makeGroundWithBox();
  obstacle_perception::GroundSegmenter::Params params;
  params.distance_threshold = 0.02F;
  params.max_iterations = 200;
  obstacle_perception::GroundSegmenter seg(params);

  obstacle_perception::PlaneModel plane;
  std::vector<int> inliers;
  ASSERT_TRUE(seg.fitPlaneRansac(*cloud, plane, inliers)) << "W4：RANSAC 尚未实现";
  EXPECT_TRUE(seg.normalIsVertical(plane, 10.0F));
}
