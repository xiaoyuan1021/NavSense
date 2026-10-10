// obstacle_perception / pipeline.cpp
// 【你手写】流水线编排（SPEC §8 实现顺序）。核心算法在各自模块里，这里负责串起来 + 计时。
#include "obstacle_perception/pipeline.hpp"

#include <chrono>

namespace obstacle_perception {

PerceptionPipeline::PerceptionPipeline(const PipelineConfig& config)
    : cfg_(config),
      filter_(PointFilter::Params{}),
      ground_(GroundSegmenter::Params{}),
      cluster_(ClusterExtractor::Params{}),
      features_(FeatureExtractor::Params{}) {
  // TODO(你, W2-W3)：把 cfg_ 映射到各子模块的 Params。
  //   建议单独写一个私有函数 rebuildModules()，setConfig() 里也调它，
  //   这样 ros2 param set 之后重新生效。
}

void PerceptionPipeline::setConfig(const PipelineConfig& config) {
  cfg_ = config;
  // TODO(你, W3)：这里调用 rebuildModules()
}

PipelineResult PerceptionPipeline::process(const CloudConstPtr& cloud) {
  PipelineResult result;

  // TODO(你, W2-W6)：按 SPEC §2.1 的数据流实现：
  //   t0 = steady_clock::now()
  //   1) filter_ .apply(cloud)                       → filtered_，计时 → timing_.filter_ms
  //   2) ground_.segment(filtered_, cfg_.ground_method)
  //        计时 → timing_.ground_ms
  //        按 ground_indices / nonground_indices 拆出 ground_cloud_ / nonground_cloud_
  //   3) cluster_.extract(nonground_cloud_, nonground_indices, cfg_.cluster_method)
  //        计时 → timing_.cluster_ms
  //        result.total_clusters = clusters.size()
  //   4) features_.extract(...)  计时 → timing_.features_ms
  //        result.obstacles = 结果
  //   5) 填 points_in / points_after_filter / points_ground / total_ms = 各阶段之和

  if (!cloud) {
    return result;
  }
  result.points_in = static_cast<uint32_t>(cloud->size());
  result.tf_ok = true;
  return result;
}

}  // namespace obstacle_perception
