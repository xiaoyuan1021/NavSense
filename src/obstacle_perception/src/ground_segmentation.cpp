// obstacle_perception / ground_segmentation.cpp
// 【你手写】W4 的核心任务。实现前请先读 docs/SPEC.md §5.1。
#include "obstacle_perception/ground_segmentation.hpp"

#include <cmath>

namespace obstacle_perception {

GroundSegmenter::GroundSegmenter(const Params& params)
    : params_(params), rng_(params.seed) {}

GroundResult GroundSegmenter::segment(const CloudConstPtr& cloud,
                                      const std::string& method) const {
  GroundResult result;
  (void)method;

  // TODO(你, W4)：按下面 4 步实现
  // 1) 空点云 / 点数 < 3 → result.valid = false，所有点给 nonground_indices，直接返回
  // 2) method == "ransac"  → fitPlaneRansac(*cloud, result.plane, inliers)
  //    method == "pcl_sac" → fitPlanePcl(*cloud, result.plane, inliers)
  //    method == "none"    → 全部点视为非地面，valid = false，返回
  // 3) 校验：normalIsVertical(plane, angle_tol) 且 内点率 >= min_inlier_ratio → valid = true
  // 4) valid 时：按 |distanceTo(p)| < distance_threshold 分 ground / nonground；
  //    不 valid 时：所有点给 nonground，valid 保持 false（保守策略，见 SPEC §5.1）
  //
  // 计时：用 std::chrono::steady_clock 记录，写入 result.elapsed_ms

  if (!cloud || cloud->size() < 3) {
    result.valid = false;
    if (cloud) {
      for (std::size_t i = 0; i < cloud->size(); ++i) {
        result.nonground_indices.push_back(static_cast<int>(i));
      }
    }
    return result;
  }

  // TODO：删除下面这行占位，开始写真正的实现
  for (std::size_t i = 0; i < cloud->size(); ++i) {
    result.nonground_indices.push_back(static_cast<int>(i));
  }
  return result;
}

bool GroundSegmenter::fitPlaneRansac(const Cloud& cloud,
                                     PlaneModel& out_plane,
                                     std::vector<int>& out_inliers) const {
  // TODO(你, W4)：SPEC §5.1 步骤 1
  // 循环 max_iterations 次：
  //   - 随机取 3 个不重复的点（用 rng_）
  //   - planeFrom3Points(...)，失败则 continue
  //   - 统计内点数，保留内点最多的平面与内点索引
  (void)cloud;
  (void)out_plane;
  out_inliers.clear();
  return false;
}

bool GroundSegmenter::planeFrom3Points(const PointT& p1, const PointT& p2,
                                       const PointT& p3, PlaneModel& out_plane) {
  // TODO(你, W4)：
  //   1) 向量 v1 = p2 - p1, v2 = p3 - p1
  //   2) 法向 n = v1 × v2；若 |n| 过小（三点共线）返回 false
  //   3) 归一化 n；d = -(n · p1)
  //   4) 写入 out_plane.a/b/c/d 并返回 true —— 注意：让 c >= 0，便于后续夹角判断
  (void)p1; (void)p2; (void)p3; (void)out_plane;
  return false;
}

bool GroundSegmenter::normalIsVertical(const PlaneModel& plane,
                                       float tol_deg) const {
  // TODO(你, W4)：法向与 (0,0,1) 的夹角 = acos(clamp(|c|,0,1))，转成度后与 tol_deg 比较
  (void)plane; (void)tol_deg;
  return false;
}

bool GroundSegmenter::fitPlanePcl(const Cloud& cloud, PlaneModel& out_plane,
                                  std::vector<int>& out_inliers) const {
  // TODO(你, W4, 对比实验用)：调用 pcl::SACSegmentation<pcl::PointXYZ>
  //   model = SACMODEL_PLANE, method = SAC_RANSAC, distanceThreshold = params_.distance_threshold
  //   然后 pcl::ExtractIndices 取内点
  (void)cloud; (void)out_plane; out_inliers.clear();
  return false;
}

}  // namespace obstacle_perception
