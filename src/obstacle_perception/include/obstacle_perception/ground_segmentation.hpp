// obstacle_perception / ground_segmentation.hpp
// 地面分割：RANSAC 平面拟合（手写，主线） / PCL SACSegmentation（基准）
#pragma once

#include <cstdint>
#include <random>
#include <vector>

#include "obstacle_perception/types.hpp"

namespace obstacle_perception {

class GroundSegmenter {
 public:
  struct Params {
    float distance_threshold{0.03F};    // 点到平面距离阈值 (m)
    int max_iterations{100};            // RANSAC 迭代次数
    float angle_tol_deg{10.0F};         // 平面法向与 Z 轴最大夹角
    float min_inlier_ratio{0.15F};      // 最低内点率，低于则判为不可信
    uint32_t seed{42};                  // 固定种子，保证可复现
  };

  explicit GroundSegmenter(const Params& params);

  // 主入口：输入一整片点云，输出地面 / 非地面索引与平面模型。
  // - method == "ransac"  → 走 fitPlaneRansac（你手写）
  // - method == "pcl_sac" → 走 fitPlanePcl（PCL 基准）
  // - method == "none"    → 全部点判为非地面，valid=false
  GroundResult segment(const CloudConstPtr& cloud, const std::string& method) const;

  // 供单元测试直接调用：纯 RANSAC 平面拟合
  // 返回：平面模型；inliers 填内点索引。若点太少（<3）返回 valid=false。
  bool fitPlaneRansac(const Cloud& cloud, PlaneModel& out_plane,
                      std::vector<int>& out_inliers) const;

  // 三点确定平面（叉积法），退化（共线/面积过小）返回 false
  static bool planeFrom3Points(const PointT& p1, const PointT& p2, const PointT& p3,
                               PlaneModel& out_plane);

  // 校验：法向与 Z 轴夹角是否在容差内
  bool normalIsVertical(const PlaneModel& plane, float tol_deg) const;

 private:
  // PCL 基准实现（调用级，不要求你手写）
  bool fitPlanePcl(const Cloud& cloud, PlaneModel& out_plane,
                   std::vector<int>& out_inliers) const;

  Params params_;
  mutable std::mt19937 rng_;
};

}  // namespace obstacle_perception
