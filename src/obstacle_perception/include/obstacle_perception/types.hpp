// obstacle_perception / types.hpp
// 公共类型定义。所有模块共用，改动需谨慎（会影响全部实现与测试）。
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace obstacle_perception {

// ---------- 点云别名 ----------
using PointT = pcl::PointXYZ;
using Cloud = pcl::PointCloud<PointT>;
using CloudPtr = Cloud::Ptr;
using CloudConstPtr = Cloud::ConstPtr;

// ---------- 平面模型 ----------
// 平面方程： a*x + b*y + c*z + d = 0，法向 n = (a, b, c)（单位向量）
struct PlaneModel {
  float a{0.0F};
  float b{0.0F};
  float c{1.0F};
  float d{0.0F};

  Eigen::Vector3f normal() const { return Eigen::Vector3f(a, b, c); }

  // 点到平面的有符号距离
  float distanceTo(const PointT& p) const {
    return a * p.x + b * p.y + c * p.z + d;
  }
};

// ---------- 地面分割结果 ----------
struct GroundResult {
  std::vector<int> ground_indices;      // 地面点索引
  std::vector<int> nonground_indices;   // 非地面点索引
  PlaneModel plane;                     // 拟合出的地面平面
  bool valid{false};                    // false 表示本帧地面不可信（未做剔除）
  double elapsed_ms{0.0};
};

// ---------- 聚类结果 ----------
struct Cluster {
  std::vector<int> indices;   // 指向输入点云的点索引
  Eigen::Vector3f min_pt{0, 0, 0};
  Eigen::Vector3f max_pt{0, 0, 0};
  Eigen::Vector3f centroid{0, 0, 0};
};

struct ClusterResult {
  std::vector<Cluster> clusters;
  double elapsed_ms{0.0};
};

// ---------- 障碍物特征 ----------
struct ObstacleFeature {
  uint32_t id{0};
  Eigen::Vector3f centroid{0, 0, 0};
  Eigen::Vector3f min_pt{0, 0, 0};
  Eigen::Vector3f max_pt{0, 0, 0};
  Eigen::Vector3f dimensions{0, 0, 0};
  float distance{0.0F};     // 到参考原点的水平距离
  float height{0.0F};       // 相对地面高度
  uint32_t point_count{0};
  float confidence{0.0F};   // 0~1
};

// ---------- 一轮处理结果（纯算法，无 ROS 依赖）----------
struct PipelineResult {
  std::vector<ObstacleFeature> obstacles;
  uint32_t total_clusters{0};              // 聚类总数（过滤前）
  uint32_t points_in{0};
  uint32_t points_after_filter{0};
  uint32_t points_ground{0};
  bool tf_ok{true};
};

// ---------- 分阶段耗时 ----------
struct StageTiming {
  double tf_ms{0.0};
  double filter_ms{0.0};
  double ground_ms{0.0};
  double cluster_ms{0.0};
  double features_ms{0.0};
  double total_ms{0.0};  // pipeline 墙钟耗时（含拆云）；节点另加 tf，不含 ROS 转换/发布
};

// ---------- 配置（由 ROS2 参数填充，算法层不感知 ROS）----------
struct PipelineConfig {
  // 滤波
  float voxel_leaf_size{0.05F};            // 0 表示不降采样，负值非法
  Eigen::Vector3f roi_min{-2.0F, -1.5F, -0.30F};
  Eigen::Vector3f roi_max{6.0F, 1.5F, 2.00F};

  // 地面分割
  std::string ground_method{"ransac"};     // ransac | pcl_sac | none
  float ground_distance_threshold{0.03F};
  int ground_max_iterations{100};
  float ground_angle_tol_deg{10.0F};
  float ground_min_inlier_ratio{0.15F};
  uint32_t random_seed{42};

  // 聚类
  std::string cluster_method{"hand"};      // hand | pcl
  float cluster_tolerance{0.15F};
  int cluster_min_points{15};
  int cluster_max_points{5000};

  // 输出
  int max_obstacles{64};
  float min_confidence{0.3F};

  // 参考原点（算距离用），一般在车体中心
  Eigen::Vector3f reference_origin{0, 0, 0};
};

}  // namespace obstacle_perception
