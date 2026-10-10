// obstacle_perception / point_filter.cpp
// 【AI 辅助】PCL 调用层胶水。实现已给出，你只需看懂。
#include "obstacle_perception/point_filter.hpp"

#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>

namespace obstacle_perception {

PointFilter::PointFilter(const Params& params) : params_(params) {}

CloudPtr PointFilter::apply(const CloudConstPtr& input) const {
  if (!input || input->empty()) {
    return CloudPtr(new Cloud);
  }

  CloudPtr working(new Cloud(*input));

  // ① 体素降采样：每个体素保留一个代表点，点数大幅下降
  if (params_.voxel_leaf_size > 0.0F) {
    pcl::VoxelGrid<PointT> voxel;
    voxel.setInputCloud(working);
    voxel.setLeafSize(params_.voxel_leaf_size,
                      params_.voxel_leaf_size,
                      params_.voxel_leaf_size);
    CloudPtr downsampled(new Cloud);
    voxel.filter(*downsampled);
    working = downsampled;
  }

  // ② ROI 直通滤波：x / y / z 三轴各裁一次
  {
    pcl::PassThrough<PointT> pass;
    pass.setInputCloud(working);
    pass.setFilterFieldName("x");
    pass.setFilterLimits(params_.roi_min.x(), params_.roi_max.x());
    CloudPtr tmp(new Cloud);
    pass.filter(*tmp);
    working = tmp;
  }
  {
    pcl::PassThrough<PointT> pass;
    pass.setInputCloud(working);
    pass.setFilterFieldName("y");
    pass.setFilterLimits(params_.roi_min.y(), params_.roi_max.y());
    CloudPtr tmp(new Cloud);
    pass.filter(*tmp);
    working = tmp;
  }
  {
    pcl::PassThrough<PointT> pass;
    pass.setInputCloud(working);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(params_.roi_min.z(), params_.roi_max.z());
    CloudPtr tmp(new Cloud);
    pass.filter(*tmp);
    working = tmp;
  }

  return working;
}

}  // namespace obstacle_perception
