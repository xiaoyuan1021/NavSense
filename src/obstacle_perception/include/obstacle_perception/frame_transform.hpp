// obstacle_perception / frame_transform.hpp
// tf2 坐标变换封装
#pragma once

#include <memory>
#include <string>

#include <Eigen/Core>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "obstacle_perception/types.hpp"

namespace obstacle_perception {

class FrameTransformer {
 public:
  // node 用于创建 buffer/listener 的时钟与节点句柄；timeout 是单次 lookup 的超时
  FrameTransformer(rclcpp::Node* node,
                   const std::string& target_frame,
                   double timeout_s = 0.05);

  // 查 sensor -> target 的变换矩阵（4x4）
  // 失败返回 false（并在内部按限流打 warning，不抛异常）
  bool lookup(const std::string& source_frame,
              const rclcpp::Time& stamp,
              Eigen::Matrix4f& out_matrix);

  // 查变换并把整片点云一次性变换到 target_frame
  bool transformCloud(const CloudConstPtr& in,
                      CloudPtr& out,
                      const std::string& source_frame,
                      const rclcpp::Time& stamp);

  const std::string& targetFrame() const { return target_frame_; }

 private:
  std::string target_frame_;
  double timeout_s_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Time last_warn_time_;   // warning 限流用
};

}  // namespace obstacle_perception
