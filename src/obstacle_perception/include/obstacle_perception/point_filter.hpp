// obstacle_perception / point_filter.hpp
// 预处理：体素降采样 + ROI 直通滤波（PCL 调用层，AI 辅助）
#pragma once

#include "obstacle_perception/types.hpp"

namespace obstacle_perception {

class PointFilter {
 public:
  struct Params {
    float voxel_leaf_size{0.05F};       // <=0 表示跳过降采样
    Eigen::Vector3f roi_min{-2.0F, -1.5F, -0.30F};
    Eigen::Vector3f roi_max{6.0F, 1.5F, 2.00F};
  };

  explicit PointFilter(const Params& params);

  // 依次执行：体素降采样 → ROI 直通（x/y/z 三轴）
  CloudPtr apply(const CloudConstPtr& input) const;

 private:
  Params params_;
};

}  // namespace obstacle_perception
