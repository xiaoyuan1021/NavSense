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

  // 最近一帧的耗时（含调试点云拆分；不含 tf、ROS 转换及发布）
  const StageTiming& lastTiming() const { return timing_; }

  // 调试用：取中间结果（滤波后点云、地面点、非地面点）
  CloudPtr filteredCloud() const { return filtered_; }
  CloudPtr groundCloud() const { return ground_cloud_; }
  CloudPtr nongroundCloud() const { return nonground_cloud_; }

  // 算法调用方更新配置；非法参数抛出 invalid_argument，保留原配置。
  // ROS 节点尚未接入动态更新回调，参数仅在启动时加载。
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
