// obstacle_perception / frame_transform.cpp
// 【你手写】tf2 用法是 ROS2 核心技能（SPEC §5.4）。构造部分已给出，查变换逻辑留给你。
#include "obstacle_perception/frame_transform.hpp"

#include <pcl/common/transforms.h>

#include <cmath>

namespace obstacle_perception {

FrameTransformer::FrameTransformer(rclcpp::Node* node,
                                   const std::string& target_frame,
                                   double timeout_s)
    : target_frame_(target_frame),
      timeout_s_(timeout_s),
      buffer_(node->get_clock()),
      listener_(buffer_),
      clock_(node->get_clock()),
      last_warn_time_(0, 0, clock_->get_clock_type()) {}

bool FrameTransformer::lookup(const std::string& source_frame,
                              const rclcpp::Time& stamp,
                              Eigen::Matrix4f& out_matrix) {
  // TODO(你, W3)：
  //   1) buffer_.lookupTransform(target_frame_, source_frame, stamp, timeout_s_)  → tf2::Transform → Eigen::Matrix4f
  //      或用 tf2::eigenToTransform 反向；推荐：直接拿 transformStamped，按行填 4x4
  //   2) 成功 → 填 out_matrix，返回 true
  //   3) 失败 → catch (const tf2::TransformException& e)
  //        - 限流打 warning：距离 last_warn_time_ 超过 1 秒才打（用 clock_->now()）
  //        - 返回 false，不抛异常
  (void)source_frame;
  (void)stamp;
  out_matrix = Eigen::Matrix4f::Identity();
  return false;
}

bool FrameTransformer::transformCloud(const CloudConstPtr& in,
                                      CloudPtr& out,
                                      const std::string& source_frame,
                                      const rclcpp::Time& stamp) {
  // TODO(你, W3)：
  //   1) lookup(source_frame, stamp, mat)，失败 → out = nullptr，返回 false
  //   2) pcl::transformPointCloud(*in, *out, mat)
  //   3) out->header.frame_id = target_frame_（保住 frame 名，方便调试）
  (void)in; (void)source_frame; (void)stamp;
  out.reset();
  return false;
}

}  // namespace obstacle_perception
