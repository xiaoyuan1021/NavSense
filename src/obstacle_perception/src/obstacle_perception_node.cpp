// obstacle_perception / obstacle_perception_node.cpp
// ROS2 节点：参数 / 话题 / QoS 样板 + cloudCallback 完整流程（SPEC §2.1）。
// 输入默认 BestEffort，可为可靠的仿真相机启用 Reliable；输出使用 Reliable。
#include <chrono>
#include <cstdio>
#include <functional>
#include <memory>
#include <string>

#include <obstacle_perception_interfaces/msg/obstacle.hpp>
#include <obstacle_perception_interfaces/msg/obstacle_array.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "obstacle_perception/frame_transform.hpp"
#include "obstacle_perception/pipeline.hpp"
#include "obstacle_perception/stats.hpp"

namespace obstacle_perception {

class ObstaclePerceptionNode : public rclcpp::Node {
 public:
  ObstaclePerceptionNode() : Node("obstacle_perception") {
    declareParameters();
    loadConfig();

    transformer_ = std::make_unique<FrameTransformer>(this, output_frame_, tf_timeout_s_);
    pipeline_ = std::make_unique<PerceptionPipeline>(config_);
    stats_ = std::make_unique<StageStats>();

    // 只保留最新输入帧，避免低速处理时积压。Reliable 输入要求发布端也支持它。
    const auto sensor_qos = rclcpp::SensorDataQoS();
    auto input_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
    if (get_parameter("input_reliable").as_bool()) {
      input_qos.reliable();
    }
    const auto reliable_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();

    pub_obstacles_ = create_publisher<obstacle_perception_interfaces::msg::ObstacleArray>(
        "~/output/obstacles", reliable_qos);
    pub_markers_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        "~/output/markers", reliable_qos);

    if (publish_debug_clouds_) {
      pub_filtered_ = create_publisher<sensor_msgs::msg::PointCloud2>(
          "~/output/filtered_cloud", sensor_qos);
      pub_ground_ = create_publisher<sensor_msgs::msg::PointCloud2>(
          "~/output/ground_cloud", sensor_qos);
      pub_nonground_ = create_publisher<sensor_msgs::msg::PointCloud2>(
          "~/output/nonground_cloud", sensor_qos);
    }

    sub_points_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic_, input_qos,
        std::bind(&ObstaclePerceptionNode::cloudCallback, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "obstacle_perception started. input=%s target_frame=%s",
                input_topic_.c_str(), output_frame_.c_str());
  }

 private:
  // ─────────────────────────── 参数（样板） ───────────────────────────
  void declareParameters() {
    declare_parameter<std::string>("input_mode", "pointcloud");
    declare_parameter<std::string>("input_topic", "/camera/depth/points");
    declare_parameter<bool>("input_reliable", false);
    declare_parameter<std::string>("depth_topic", "/camera/depth/image_rect_raw");
    declare_parameter<std::string>("camera_info_topic", "/camera/camera_info");
    declare_parameter<std::string>("output_frame", "base_link");
    declare_parameter<double>("tf_timeout_s", 0.05);

    declare_parameter<double>("voxel_leaf_size", 0.05);

    declare_parameter<std::vector<double>>("roi_min", {-2.0, -1.5, -0.30});
    declare_parameter<std::vector<double>>("roi_max", {6.0, 1.5, 2.00});

    declare_parameter<std::string>("ground_method", "ransac");
    declare_parameter<double>("ground_distance_threshold", 0.03);
    declare_parameter<int>("ground_max_iterations", 100);
    declare_parameter<double>("ground_angle_tol_deg", 10.0);
    declare_parameter<double>("ground_min_inlier_ratio", 0.15);
    declare_parameter<int>("random_seed", 42);

    declare_parameter<std::string>("cluster_method", "hand");
    declare_parameter<double>("cluster_tolerance", 0.15);
    declare_parameter<int>("cluster_min_points", 15);
    declare_parameter<int>("cluster_max_points", 5000);

    declare_parameter<int>("max_obstacles", 64);
    declare_parameter<double>("min_confidence", 0.3);
    declare_parameter<bool>("publish_debug_clouds", true);
    declare_parameter<bool>("publish_markers", true);

    declare_parameter<int>("thread_count", 1);
    declare_parameter<double>("log_stats_period_s", 1.0);
  }

  void loadConfig() {
    input_topic_ = get_parameter("input_topic").as_string();
    output_frame_ = get_parameter("output_frame").as_string();
    tf_timeout_s_ = get_parameter("tf_timeout_s").as_double();
    publish_debug_clouds_ = get_parameter("publish_debug_clouds").as_bool();
    publish_markers_ = get_parameter("publish_markers").as_bool();
    log_stats_period_s_ = get_parameter("log_stats_period_s").as_double();

    config_.voxel_leaf_size = static_cast<float>(get_parameter("voxel_leaf_size").as_double());
    const auto rmin = get_parameter("roi_min").as_double_array();
    const auto rmax = get_parameter("roi_max").as_double_array();
    config_.roi_min = Eigen::Vector3f(static_cast<float>(rmin[0]), static_cast<float>(rmin[1]),
                                      static_cast<float>(rmin[2]));
    config_.roi_max = Eigen::Vector3f(static_cast<float>(rmax[0]), static_cast<float>(rmax[1]),
                                      static_cast<float>(rmax[2]));

    config_.ground_method = get_parameter("ground_method").as_string();
    config_.ground_distance_threshold =
        static_cast<float>(get_parameter("ground_distance_threshold").as_double());
    config_.ground_max_iterations = get_parameter("ground_max_iterations").as_int();
    config_.ground_angle_tol_deg =
        static_cast<float>(get_parameter("ground_angle_tol_deg").as_double());
    config_.ground_min_inlier_ratio =
        static_cast<float>(get_parameter("ground_min_inlier_ratio").as_double());
    config_.random_seed = static_cast<uint32_t>(get_parameter("random_seed").as_int());

    config_.cluster_method = get_parameter("cluster_method").as_string();
    config_.cluster_tolerance = static_cast<float>(get_parameter("cluster_tolerance").as_double());
    config_.cluster_min_points = static_cast<int>(get_parameter("cluster_min_points").as_int());
    config_.cluster_max_points = static_cast<int>(get_parameter("cluster_max_points").as_int());

    config_.max_obstacles = static_cast<int>(get_parameter("max_obstacles").as_int());
    config_.min_confidence = static_cast<float>(get_parameter("min_confidence").as_double());
  }

  // ─────────────────────────── 回调 ───────────────────────────
  void cloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    const rclcpp::Time stamp(msg->header.stamp);

    // 1) PointCloud2 → pcl
    auto cloud = std::make_shared<Cloud>();
    pcl::fromROSMsg(*msg, *cloud);

    // 2) tf：整片点云一次性变换到 base_link；失败丢帧（warning 已限流）
    const auto tf_t0 = std::chrono::steady_clock::now();
    CloudPtr transformed;
    const bool tf_ok =
        transformer_->transformCloud(cloud, transformed, msg->header.frame_id, stamp);
    const double tf_ms = std::chrono::duration<double, std::milli>(
                             std::chrono::steady_clock::now() - tf_t0)
                             .count();
    if (!tf_ok || !transformed) {
      return;
    }

    // 3) 纯算法流水线
    const PipelineResult res = pipeline_->process(transformed);

    // 4) 统计（补上 tf 阶段耗时）+ 周期打印
    StageTiming timing = pipeline_->lastTiming();
    timing.tf_ms = tf_ms;
    timing.total_ms += tf_ms;
    stats_->update(timing, res);

    const auto now = get_clock()->now();
    if (last_stats_log_.nanoseconds() == 0 ||
        (now - last_stats_log_).seconds() >= log_stats_period_s_) {
      RCLCPP_INFO(get_logger(), "%s", stats_->summary().c_str());
      last_stats_log_ = now;
    }

    // 5) ObstacleArray
    obstacle_perception_interfaces::msg::ObstacleArray arr;
    arr.header.frame_id = output_frame_;
    arr.header.stamp = msg->header.stamp;
    arr.total_clusters = res.total_clusters;
    arr.obstacles.reserve(res.obstacles.size());
    for (const auto& f : res.obstacles) {
      obstacle_perception_interfaces::msg::Obstacle o;
      o.header = arr.header;
      o.id = f.id;
      o.centroid.x = f.centroid.x();
      o.centroid.y = f.centroid.y();
      o.centroid.z = f.centroid.z();
      o.dimensions.x = f.dimensions.x();
      o.dimensions.y = f.dimensions.y();
      o.dimensions.z = f.dimensions.z();
      o.min_pt.x = f.min_pt.x();
      o.min_pt.y = f.min_pt.y();
      o.min_pt.z = f.min_pt.z();
      o.max_pt.x = f.max_pt.x();
      o.max_pt.y = f.max_pt.y();
      o.max_pt.z = f.max_pt.z();
      o.distance = f.distance;
      o.height = f.height;
      o.point_count = f.point_count;
      o.confidence = f.confidence;
      arr.obstacles.push_back(o);
    }
    pub_obstacles_->publish(arr);

    // 6) rviz 标记：包围盒 + ID 文本
    if (publish_markers_) {
      pub_markers_->publish(buildMarkers(arr));
    }

    // 7) 调试点云
    if (publish_debug_clouds_) {
      publishDebugCloud(pub_filtered_, pipeline_->filteredCloud(), msg->header.stamp);
      publishDebugCloud(pub_ground_, pipeline_->groundCloud(), msg->header.stamp);
      publishDebugCloud(pub_nonground_, pipeline_->nongroundCloud(), msg->header.stamp);
    }
  }

  visualization_msgs::msg::MarkerArray buildMarkers(
      const obstacle_perception_interfaces::msg::ObstacleArray& arr) const {
    visualization_msgs::msg::MarkerArray ma;

    // 先清空上一帧的标记，避免障碍物减少后残留旧框
    visualization_msgs::msg::Marker del;
    del.action = visualization_msgs::msg::Marker::DELETEALL;
    ma.markers.push_back(del);

    for (const auto& o : arr.obstacles) {
      visualization_msgs::msg::Marker box;
      box.header = arr.header;
      box.ns = "obstacle_boxes";
      box.id = static_cast<int>(o.id);
      box.type = visualization_msgs::msg::Marker::CUBE;
      box.action = visualization_msgs::msg::Marker::ADD;
      box.pose.position = o.centroid;
      box.pose.orientation.w = 1.0;
      // 尺寸过小的包围盒给个下限，保证远处障碍在 rviz 里仍可见
      box.scale.x = std::max(0.05, o.dimensions.x);
      box.scale.y = std::max(0.05, o.dimensions.y);
      box.scale.z = std::max(0.05, o.dimensions.z);
      box.color.r = 1.0F;
      box.color.g = 0.45F;
      box.color.b = 0.1F;
      box.color.a = 0.55F;
      ma.markers.push_back(box);

      visualization_msgs::msg::Marker text;
      text.header = arr.header;
      text.ns = "obstacle_labels";
      text.id = static_cast<int>(o.id);
      text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      text.action = visualization_msgs::msg::Marker::ADD;
      text.pose.position.x = o.centroid.x;
      text.pose.position.y = o.centroid.y;
      text.pose.position.z = o.max_pt.z + 0.12;
      text.pose.orientation.w = 1.0;
      text.scale.z = 0.18;
      text.color.r = 1.0F;
      text.color.g = 1.0F;
      text.color.b = 1.0F;
      text.color.a = 0.95F;
      char buf[64];
      std::snprintf(buf, sizeof(buf), "#%u %.2fm", o.id, o.distance);
      text.text = buf;
      ma.markers.push_back(text);
    }
    return ma;
  }

  void publishDebugCloud(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pub,
                         const CloudConstPtr& cloud,
                         const builtin_interfaces::msg::Time& stamp) {
    if (!pub || !cloud) {
      return;
    }
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(*cloud, msg);
    msg.header.frame_id = output_frame_;
    msg.header.stamp = stamp;
    pub->publish(msg);
  }

  // ─────────────────────────── 成员 ───────────────────────────
  std::string input_topic_;
  std::string output_frame_;
  double tf_timeout_s_{0.05};
  double log_stats_period_s_{1.0};
  bool publish_debug_clouds_{true};
  bool publish_markers_{true};
  rclcpp::Time last_stats_log_{0, 0, RCL_ROS_TIME};

  PipelineConfig config_;
  std::unique_ptr<FrameTransformer> transformer_;
  std::unique_ptr<PerceptionPipeline> pipeline_;
  std::unique_ptr<StageStats> stats_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_points_;
  rclcpp::Publisher<obstacle_perception_interfaces::msg::ObstacleArray>::SharedPtr pub_obstacles_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_filtered_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_ground_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_nonground_;
};

}  // namespace obstacle_perception

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  auto node = std::make_shared<obstacle_perception::ObstaclePerceptionNode>();

  // TODO(W9 强化)：thread_count > 1 时改用 MultiThreadedExecutor + CallbackGroup
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
