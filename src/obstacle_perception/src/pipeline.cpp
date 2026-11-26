// obstacle_perception / pipeline.cpp
// 流水线编排：filter → ground → cluster → features + 分阶段计时。
// 纯算法层，不依赖 ROS；tf 由节点负责（SPEC §2.1）。
#include "obstacle_perception/pipeline.hpp"
#include "obstacle_perception/pipeline_config.hpp"

#include <chrono>

namespace obstacle_perception {

namespace {

double elapsedMs(const std::chrono::steady_clock::time_point& t0) {
  return std::chrono::duration<double, std::milli>(
             std::chrono::steady_clock::now() - t0)
      .count();
}

PointFilter::Params makeFilterParams(const PipelineConfig& c) {
  PointFilter::Params p;
  p.voxel_leaf_size = c.voxel_leaf_size;
  p.roi_min = c.roi_min;
  p.roi_max = c.roi_max;
  return p;
}

GroundSegmenter::Params makeGroundParams(const PipelineConfig& c) {
  GroundSegmenter::Params p;
  p.distance_threshold = c.ground_distance_threshold;
  p.max_iterations = c.ground_max_iterations;
  p.angle_tol_deg = c.ground_angle_tol_deg;
  p.min_inlier_ratio = c.ground_min_inlier_ratio;
  p.seed = c.random_seed;
  return p;
}

ClusterExtractor::Params makeClusterParams(const PipelineConfig& c) {
  ClusterExtractor::Params p;
  p.tolerance = c.cluster_tolerance;
  p.min_points = c.cluster_min_points;
  p.max_points = c.cluster_max_points;
  return p;
}

}  // namespace

PerceptionPipeline::PerceptionPipeline(const PipelineConfig& config)
    : cfg_(config),
      filter_(makeFilterParams(config)),
      ground_(makeGroundParams(config)),
      cluster_(makeClusterParams(config)),
      features_(FeatureExtractor::Params{}),
      filtered_(new Cloud),
      ground_cloud_(new Cloud),
      nonground_cloud_(new Cloud) {
  validatePipelineConfig(config);
}

void PerceptionPipeline::setConfig(const PipelineConfig& config) {
  validatePipelineConfig(config);
  cfg_ = config;
  // 重建子模块；ROS 节点当前仅在启动时加载参数。
  filter_ = PointFilter(makeFilterParams(config));
  ground_ = GroundSegmenter(makeGroundParams(config));
  cluster_ = ClusterExtractor(makeClusterParams(config));
}

PipelineResult PerceptionPipeline::process(const CloudConstPtr& cloud) {
  const auto process_start = std::chrono::steady_clock::now();
  PipelineResult result;
  timing_ = StageTiming{};

  if (!cloud) {
    filtered_.reset(new Cloud);
    ground_cloud_.reset(new Cloud);
    nonground_cloud_.reset(new Cloud);
    timing_.total_ms = elapsedMs(process_start);
    return result;
  }
  result.points_in = static_cast<uint32_t>(cloud->size());
  result.tf_ok = true;

  if (cloud->empty()) {
    filtered_.reset(new Cloud);
    ground_cloud_.reset(new Cloud);
    nonground_cloud_.reset(new Cloud);
    timing_.total_ms = elapsedMs(process_start);
    return result;
  }

  // ① 降采样 + ROI
  auto t0 = std::chrono::steady_clock::now();
  filtered_ = filter_.apply(cloud);
  timing_.filter_ms = elapsedMs(t0);

  result.points_after_filter = static_cast<uint32_t>(filtered_->size());
  if (filtered_->empty()) {
    ground_cloud_.reset(new Cloud);
    nonground_cloud_.reset(new Cloud);
    timing_.total_ms = elapsedMs(process_start);
    return result;
  }

  // ② 地面分割（ground / nonground 索引指向 filtered_）
  t0 = std::chrono::steady_clock::now();
  const GroundResult ground =
      ground_.segment(filtered_, cfg_.ground_method);
  timing_.ground_ms = elapsedMs(t0);
  result.points_ground = static_cast<uint32_t>(ground.ground_indices.size());

  // 拆出调试用点云（ground 绿 / nonground 白，由节点发布）
  ground_cloud_.reset(new Cloud);
  nonground_cloud_.reset(new Cloud);
  ground_cloud_->reserve(ground.ground_indices.size());
  nonground_cloud_->reserve(ground.nonground_indices.size());
  for (int idx : ground.ground_indices) {
    ground_cloud_->push_back((*filtered_)[static_cast<std::size_t>(idx)]);
  }
  for (int idx : ground.nonground_indices) {
    nonground_cloud_->push_back((*filtered_)[static_cast<std::size_t>(idx)]);
  }

  // ③ 欧氏聚类（在整片 filtered_ 上做，索引语义与测试一致）
  t0 = std::chrono::steady_clock::now();
  const ClusterResult clusters =
      cluster_.extract(filtered_, ground.nonground_indices, cfg_.cluster_method);
  timing_.cluster_ms = elapsedMs(t0);
  result.total_clusters = static_cast<uint32_t>(clusters.clusters.size());

  // ④ 特征提取
  // 传入完整地面模型，由特征模块在每个簇的质心处计算地面高度。
  FeatureExtractor::Params fparams;
  fparams.min_confidence = cfg_.min_confidence;
  fparams.reference_origin = cfg_.reference_origin;
  fparams.has_ground = ground.valid;
  if (ground.valid) {
    fparams.ground_plane = ground.plane;
  }
  features_ = FeatureExtractor(fparams);

  t0 = std::chrono::steady_clock::now();
  result.obstacles = features_.extract(*filtered_, clusters, cfg_.max_obstacles);
  timing_.features_ms = elapsedMs(t0);

  // 包含调试点云拆分、分配与编排开销，不用阶段耗时之和冒充整帧耗时。
  timing_.total_ms = elapsedMs(process_start);
  return result;
}

}  // namespace obstacle_perception
