// obstacle_perception / frame_transform.cpp
// tf2 用法是 ROS2 核心技能（SPEC §5.4）。
#include "obstacle_perception/frame_transform.hpp"

#include <pcl/common/transforms.h>
#include <tf2/exceptions.h>

#include <cmath>
#include <string>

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
  try {
    const auto tf_stamped = buffer_.lookupTransform(
        target_frame_, source_frame, stamp,
        rclcpp::Duration::from_seconds(timeout_s_));

    // geometry_msgs Transform → Eigen 4x4（旋转来自四元数，平移直填）
    const auto& t = tf_stamped.transform.translation;
    const auto& q = tf_stamped.transform.rotation;
    const Eigen::Quaternionf quat(static_cast<float>(q.w), static_cast<float>(q.x),
                                 static_cast<float>(q.y), static_cast<float>(q.z));

    out_matrix = Eigen::Matrix4f::Identity();
    out_matrix.block<3, 3>(0, 0) = quat.toRotationMatrix();
    out_matrix(0, 3) = static_cast<float>(t.x);
    out_matrix(1, 3) = static_cast<float>(t.y);
    out_matrix(2, 3) = static_cast<float>(t.z);
    return true;
  } catch (const tf2::TransformException& ex) {
    // 限流 warning（≥1 s 才打一次），避免输入断流时刷屏
    const auto now = clock_->now();
    if (last_warn_time_.nanoseconds() == 0 ||
        (now - last_warn_time_).seconds() >= 1.0) {
      RCLCPP_WARN(rclcpp::get_logger("frame_transform"),
                  "tf lookup failed (%s -> %s): %s", source_frame.c_str(),
                  target_frame_.c_str(), ex.what());
      last_warn_time_ = now;
    }
    out_matrix = Eigen::Matrix4f::Identity();
    return false;
  }
}

bool FrameTransformer::transformCloud(const CloudConstPtr& in,
                                      CloudPtr& out,
                                      const std::string& source_frame,
                                      const rclcpp::Time& stamp) {
  out.reset();
  if (!in) {
    return false;
  }

  Eigen::Matrix4f mat = Eigen::Matrix4f::Identity();
  if (!lookup(source_frame, stamp, mat)) {
    return false;
  }

  out.reset(new Cloud);
  pcl::transformPointCloud(*in, *out, mat);
  out->header.frame_id = target_frame_;
  return true;
}

}  // namespace obstacle_perception
