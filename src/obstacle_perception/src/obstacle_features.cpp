// obstacle_perception / obstacle_features.cpp
// 【你手写】W6。置信度公式要能解释每一项（SPEC §5.3）。
#include "obstacle_perception/obstacle_features.hpp"

#include <algorithm>
#include <cmath>

namespace obstacle_perception {

FeatureExtractor::FeatureExtractor(const Params& params) : params_(params) {}

ObstacleFeature FeatureExtractor::computeFeature(const Cloud& cloud,
                                                 const Cluster& cluster,
                                                 uint32_t id) const {
  ObstacleFeature f;
  f.id = id;

  // TODO(你, W6)：
  //   1) 质心：遍历 cluster.indices 求均值 → f.centroid
  //   2) 包围盒：min/max 逐分量 → f.min_pt / f.max_pt / f.dimensions
  //   3) 水平距离：f.distance = hypot(centroid.x - ref.x, centroid.y - ref.y)
  //   4) 高度：f.height = centroid.z - params_.ground_z（!has_ground 时置 0）
  //   5) 点数：f.point_count = cluster.indices.size()
  //   6) 置信度：f.confidence = computeConfidence(f.point_count, f.dimensions)
  (void)cloud;
  (void)cluster;
  return f;
}

std::vector<ObstacleFeature> FeatureExtractor::extract(const Cloud& cloud,
                                                       const ClusterResult& clusters,
                                                       int max_obstacles) const {
  std::vector<ObstacleFeature> out;

  // TODO(你, W6)：
  //   1) 对每个 cluster 调 computeFeature，id 依次 0,1,2...
  //   2) 丢弃 confidence < params_.min_confidence 的
  //   3) 按 distance 升序排序（近的障碍物优先）
  //   4) 截断到 max_obstacles
  (void)cloud;
  (void)clusters;
  (void)max_obstacles;
  return out;
}

float FeatureExtractor::computeConfidence(uint32_t point_count,
                                          const Eigen::Vector3f& dimensions) {
  // TODO(你, W6)：下面是一种合理实现 —— 请先读懂，再决定是否改成你自己的定义。
  //   size_score  = 1 - exp(-point_count / 200)
  //   shape_score = 1 - max(0, (min(dx,dy) - 1.5) / 1.5)
  //   return clamp(0.7*size_score + 0.3*shape_score, 0, 1)
  (void)point_count;
  (void)dimensions;
  return 0.0F;
}

}  // namespace obstacle_perception
