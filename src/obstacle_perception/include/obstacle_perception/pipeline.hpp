// obstacle_perception / pipeline.hpp
// 感知流水线编排：纯算法，不依赖 ROS（输入点云已在目标坐标系下表达）
#pragma once

#include "obstacle_perception/ground_segmentation.hpp"
#include "obstacle_perception/kdtree_cluster.hpp"
#include "obstacle_perception/obstacle_features.hpp"
#include "obstacle_perception/point_filter.hpp"
#include "obstacle_perception/types.hpp"

namespace obstacle_perception {

class PerceptionPipeline {
 public:
  explicit PerceptionPipeline(const PipelineConfig& config);

  // 主入口：一帧点云 → 障碍物列表
  // 注意：cloud 必须已经在 output_frame 下（tf 由节点负责，不在这里做）
  PipelineResult process(const CloudConstPtr& cloud);

  // 最近一帧的耗时（不含 tf，tf 由节点计时）
  const StageTiming& lastTiming() const { return timing_; }

  // 调试用：取中间结果（滤波后点云、地面点、非地面点）
  CloudPtr filteredCloud() const { return filtered_; }
  CloudPtr groundCloud() const { return ground_cloud_; }
  CloudPtr nongroundCloud() const { return nonground_cloud_; }

  // 运行时改参数（对应 ros2 param set）
  void setConfig(const PipelineConfig& config);

 private:
  PipelineConfig cfg_;
  PointFilter filter_;
  GroundSegmenter ground_;
  ClusterExtractor cluster_;
  FeatureExtractor features_;

  // 中间结果缓存
  CloudPtr filtered_;
  CloudPtr ground_cloud_;
  CloudPtr nonground_cloud_;
  StageTiming timing_;
};

}  // namespace obstacle_perception
