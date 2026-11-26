// obstacle_perception / obstacle_features.cpp
// 障碍物特征：质心 / 包围盒 / 距离 / 高度 / 置信度（SPEC §5.3）。
#include "obstacle_perception/obstacle_features.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace obstacle_perception {

FeatureExtractor::FeatureExtractor(const Params& params) : params_(params) {}

ObstacleFeature FeatureExtractor::computeFeature(const Cloud& cloud,
                                                 const Cluster& cluster,
                                                 uint32_t id) const {
  ObstacleFeature f;
  f.id = id;

  if (cluster.indices.empty()) {
    return f;
  }

  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  Eigen::Vector3f mn = Eigen::Vector3f::Constant(std::numeric_limits<float>::max());
  Eigen::Vector3f mx = Eigen::Vector3f::Constant(std::numeric_limits<float>::lowest());

  for (int idx : cluster.indices) {
    if (idx < 0 || static_cast<std::size_t>(idx) >= cloud.size()) {
      continue;
    }
    const auto& p = cloud[idx];
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      continue;
    }
    const Eigen::Vector3f v(p.x, p.y, p.z);
    sum += v.cast<double>();
    mn = mn.cwiseMin(v);
    mx = mx.cwiseMax(v);
    ++f.point_count;
  }

  if (f.point_count == 0) {
    return f;
  }
  f.centroid = (sum / static_cast<double>(f.point_count)).cast<float>();
  f.min_pt = mn;
  f.max_pt = mx;
  f.dimensions = mx - mn;

  // 水平距离（到参考原点）
  f.distance = std::hypot(f.centroid.x() - params_.reference_origin.x(),
                          f.centroid.y() - params_.reference_origin.y());

  // 高度是质心到地面的竖直距离；斜面必须在质心处求 z，不能用参考原点的 z。
  if (params_.has_ground) {
    double ground_z = params_.ground_z;
    if (params_.ground_plane) {
      const auto& plane = *params_.ground_plane;
      if (std::isfinite(plane.a) && std::isfinite(plane.b) &&
          std::isfinite(plane.c) && std::isfinite(plane.d) &&
          std::fabs(plane.c) > 1e-6F) {
        ground_z = -(static_cast<double>(plane.a) * f.centroid.x() +
                     static_cast<double>(plane.b) * f.centroid.y() + plane.d) /
                   plane.c;
      } else {
        ground_z = std::numeric_limits<double>::quiet_NaN();
      }
    }
    const double height = static_cast<double>(f.centroid.z()) - ground_z;
    if (std::isfinite(height) &&
        std::fabs(height) <= std::numeric_limits<float>::max()) {
      f.height = static_cast<float>(height);
    }
  }

  f.confidence = computeConfidence(f.point_count, f.dimensions);
  return f;
}

std::vector<ObstacleFeature> FeatureExtractor::extract(
    const Cloud& cloud,
    const ClusterResult& clusters,
    int max_obstacles) const {
  std::vector<ObstacleFeature> out;
  out.reserve(clusters.clusters.size());

  for (std::size_t i = 0; i < clusters.clusters.size(); ++i) {
    ObstacleFeature f =
        computeFeature(cloud, clusters.clusters[i], static_cast<uint32_t>(i));
    if (f.point_count > 0 && f.confidence >= params_.min_confidence) {
      out.push_back(f);
    }
  }

  // 近的优先
  std::sort(out.begin(), out.end(),
            [](const ObstacleFeature& a, const ObstacleFeature& b) {
              return a.distance < b.distance;
            });

  if (max_obstacles > 0 && static_cast<int>(out.size()) > max_obstacles) {
    out.resize(static_cast<std::size_t>(max_obstacles));
  }

  // 发布出去的障碍物 id 从 0 连续编号（按距离序）
  for (std::size_t i = 0; i < out.size(); ++i) {
    out[i].id = static_cast<uint32_t>(i);
  }
  return out;
}

float FeatureExtractor::computeConfidence(uint32_t point_count,
                                          const Eigen::Vector3f& dimensions) {
  // 点越多越可信，按饱和曲线（200 点时 ≈ 0.63）
  const float size_score =
      1.0F - std::exp(-static_cast<float>(point_count) / 200.0F);

  // 水平尺寸过大 → 像墙 / 地面残留，扣分；min(dx,dy) ≤ 1.5m 不扣
  const float min_xy = std::min(dimensions.x(), dimensions.y());
  const float shape_score =
      1.0F - std::max(0.0F, (min_xy - 1.5F) / 1.5F);

  const float score = 0.7F * size_score + 0.3F * shape_score;
  return std::max(0.0F, std::min(score, 1.0F));
}

}  // namespace obstacle_perception
