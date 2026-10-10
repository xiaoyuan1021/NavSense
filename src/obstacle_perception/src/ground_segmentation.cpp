// obstacle_perception / ground_segmentation.cpp
// 地面分割：手写 RANSAC 平面拟合（主线） / PCL SACSegmentation（基准）。
// 实现契约见 docs/SPEC.md §5.1。
#include "obstacle_perception/ground_segmentation.hpp"

#include <pcl/segmentation/sac_segmentation.h>

#include <chrono>
#include <cmath>

namespace obstacle_perception {

namespace {
constexpr float kRadToDeg = 57.29577951F;
// 三点共线判定阈值：叉积模长小于该值认为退化
constexpr float kDegenerateNorm = 1e-6F;
}  // namespace

GroundSegmenter::GroundSegmenter(const Params& params)
    : params_(params), rng_(params.seed) {}

GroundResult GroundSegmenter::segment(const CloudConstPtr& cloud,
                                      const std::string& method) const {
  GroundResult result;
  const auto t0 = std::chrono::steady_clock::now();

  const auto fill_nonground_all = [&]() {
    result.ground_indices.clear();
    result.nonground_indices.clear();
    if (cloud) {
      result.nonground_indices.reserve(cloud->size());
      for (std::size_t i = 0; i < cloud->size(); ++i) {
        result.nonground_indices.push_back(static_cast<int>(i));
      }
    }
    result.valid = false;
    result.elapsed_ms = std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - t0)
                            .count();
    return result;
  };

  // 空点云 / 点数不足 → 全部归入非地面
  if (!cloud || cloud->size() < 3) {
    return fill_nonground_all();
  }

  if (method == "none") {
    return fill_nonground_all();
  }

  PlaneModel plane;
  std::vector<int> inliers;
  bool fitted = false;
  if (method == "ransac") {
    fitted = fitPlaneRansac(*cloud, plane, inliers);
  } else if (method == "pcl_sac") {
    fitted = fitPlanePcl(*cloud, plane, inliers);
  } else {
    // 未知 method：保守处理，不剔除
    return fill_nonground_all();
  }

  // 校验：法向接近竖直 + 内点率足够，否则本帧地面不可信（保守：不剔除）
  const double inlier_ratio =
      static_cast<double>(inliers.size()) / static_cast<double>(cloud->size());
  const bool trusted = fitted &&
                       normalIsVertical(plane, params_.angle_tol_deg) &&
                       inlier_ratio >= static_cast<double>(params_.min_inlier_ratio);

  if (!trusted) {
    return fill_nonground_all();
  }

  result.plane = plane;
  result.ground_indices.reserve(inliers.size());
  result.nonground_indices.reserve(cloud->size() - inliers.size());
  for (std::size_t i = 0; i < cloud->size(); ++i) {
    if (std::fabs(plane.distanceTo((*cloud)[i])) < params_.distance_threshold) {
      result.ground_indices.push_back(static_cast<int>(i));
    } else {
      result.nonground_indices.push_back(static_cast<int>(i));
    }
  }
  result.valid = true;
  result.elapsed_ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0)
                          .count();
  return result;
}

bool GroundSegmenter::fitPlaneRansac(const Cloud& cloud,
                                     PlaneModel& out_plane,
                                     std::vector<int>& out_inliers) const {
  out_inliers.clear();
  const std::size_t n = cloud.size();
  if (n < 3) {
    return false;
  }

  // 每次调用重置种子 → 同一输入永远同一输出（可复现，测试才能断言）
  rng_.seed(params_.seed);
  std::uniform_int_distribution<std::size_t> dist(0, n - 1);

  PlaneModel best_plane;
  std::vector<int> best_inliers;

  for (int iter = 0; iter < params_.max_iterations; ++iter) {
    // 1) 随机取 3 个不同点（索引不同即可，坐标重合由 planeFrom3Points 兜底）
    const std::size_t i = dist(rng_);
    std::size_t j = dist(rng_);
    std::size_t k = dist(rng_);
    if (i == j || i == k || j == k) {
      continue;
    }

    // 2) 叉积求平面；三点共线时返回 false 跳过
    PlaneModel plane;
    if (!planeFrom3Points(cloud[i], cloud[j], cloud[k], plane)) {
      continue;
    }

    // 3) 统计内点：|n·p + d| < threshold
    std::vector<int> inliers;
    inliers.reserve(n / 2);
    for (std::size_t idx = 0; idx < n; ++idx) {
      if (std::fabs(plane.distanceTo(cloud[idx])) < params_.distance_threshold) {
        inliers.push_back(static_cast<int>(idx));
      }
    }

    // 4) 保留内点最多的平面
    if (inliers.size() > best_inliers.size()) {
      best_plane = plane;
      best_inliers.swap(inliers);
    }
  }

  if (best_inliers.empty()) {
    return false;
  }
  out_plane = best_plane;
  out_inliers.swap(best_inliers);
  return true;
}

bool GroundSegmenter::planeFrom3Points(const PointT& p1, const PointT& p2,
                                       const PointT& p3, PlaneModel& out_plane) {
  // v1 × v2 求法向
  const float v1x = p2.x - p1.x;
  const float v1y = p2.y - p1.y;
  const float v1z = p2.z - p1.z;
  const float v2x = p3.x - p1.x;
  const float v2y = p3.y - p1.y;
  const float v2z = p3.z - p1.z;

  float nx = v1y * v2z - v1z * v2y;
  float ny = v1z * v2x - v1x * v2z;
  float nz = v1x * v2y - v1y * v2x;

  const float norm = std::sqrt(nx * nx + ny * ny + nz * nz);
  if (norm < kDegenerateNorm) {
    return false;  // 共线 / 重合，退化
  }
  nx /= norm;
  ny /= norm;
  nz /= norm;

  // 统一让 c >= 0：地面法向朝 +Z，便于后续夹角判断
  if (nz < 0.0F) {
    nx = -nx;
    ny = -ny;
    nz = -nz;
  }

  out_plane.a = nx;
  out_plane.b = ny;
  out_plane.c = nz;
  out_plane.d = -(nx * p1.x + ny * p1.y + nz * p1.z);
  return true;
}

bool GroundSegmenter::normalIsVertical(const PlaneModel& plane,
                                       float tol_deg) const {
  // 法向为单位向量 → |c| = |cos(与 Z 轴夹角)|
  const float cos_theta = std::min(1.0F, std::fabs(plane.c));
  const float angle_deg = std::acos(cos_theta) * kRadToDeg;
  return angle_deg < tol_deg;
}

bool GroundSegmenter::fitPlanePcl(const Cloud& cloud, PlaneModel& out_plane,
                                  std::vector<int>& out_inliers) const {
  out_inliers.clear();
  if (cloud.size() < 3) {
    return false;
  }

  pcl::SACSegmentation<PointT> seg;
  seg.setOptimizeCoefficients(true);
  seg.setModelType(pcl::SACMODEL_PLANE);
  seg.setMethodType(pcl::SAC_RANSAC);
  seg.setDistanceThreshold(params_.distance_threshold);
  seg.setMaxIterations(params_.max_iterations);
  seg.setRandomSeed(params_.seed);

  // setInputCloud 需要 shared_ptr；用不拷贝的别名指针
  Cloud::ConstPtr cloud_ptr(&cloud, [](const Cloud*) {});
  seg.setInputCloud(cloud_ptr);

  pcl::ModelCoefficients coeff;
  pcl::PointIndices inliers_pcl;
  seg.segment(inliers_pcl, coeff);

  if (inliers_pcl.indices.empty() || coeff.values.size() < 4) {
    return false;
  }

  float a = coeff.values[0];
  float b = coeff.values[1];
  float c = coeff.values[2];
  float d = coeff.values[3];
  const float norm = std::sqrt(a * a + b * b + c * c);
  if (norm < kDegenerateNorm) {
    return false;
  }
  a /= norm;
  b /= norm;
  c /= norm;
  d /= norm;
  if (c < 0.0F) {
    a = -a;
    b = -b;
    c = -c;
    d = -d;
  }

  out_plane.a = a;
  out_plane.b = b;
  out_plane.c = c;
  out_plane.d = d;
  out_inliers = inliers_pcl.indices;
  return true;
}

}  // namespace obstacle_perception
