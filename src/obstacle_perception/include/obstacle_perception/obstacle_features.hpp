// obstacle_perception / obstacle_features.hpp
// 由聚类结果计算障碍物特征（质心、包围盒、距离、高度、置信度）
#pragma once

#include <vector>

#include "obstacle_perception/types.hpp"

namespace obstacle_perception {

class FeatureExtractor {
 public:
  struct Params {
    float min_confidence{0.3F};        // 低于此值不输出
    Eigen::Vector3f reference_origin{0, 0, 0};
    float ground_z{0.0F};              // 地面在参考点处的 z（由地面平面求得）
    bool has_ground{true};             // false 时 height 置 0
  };

  explicit FeatureExtractor(const Params& params);

  // 对单个簇计算特征
  ObstacleFeature computeFeature(const Cloud& cloud,
                                 const Cluster& cluster,
                                 uint32_t id) const;

  // 批量：过滤掉低置信度的，并按距离升序排列，最多保留 max_obstacles 个
  std::vector<ObstacleFeature> extract(const Cloud& cloud,
                                       const ClusterResult& clusters,
                                       int max_obstacles) const;

  // 置信度：size_score 看点数，shape_score 看宽度（太宽像墙/地面残留，扣分）
  // size_score  = 1 - exp(-point_count / 200)
  // shape_score = 1 - max(0, (min(dx,dy) - 1.5) / 1.5)
  // confidence  = clamp(0.7*size_score + 0.3*shape_score, 0, 1)
  // TODO(你)：上面是一种合理定义。你要能解释每一项，允许你改成自己的定义并在此注明。
  static float computeConfidence(uint32_t point_count,
                                 const Eigen::Vector3f& dimensions);

 private:
  Params params_;
};

}  // namespace obstacle_perception
