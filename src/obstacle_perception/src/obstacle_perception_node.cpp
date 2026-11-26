// obstacle_perception / obstacle_perception_node.cpp
// ROS2 节点：参数 / 话题 / QoS 样板 + cloudCallback 完整流程（SPEC §2.1）。
// 输入默认 BestEffort，可为可靠的仿真相机启用 Reliable；输出使用 Reliable。
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include <obstacle_perception_interfaces/msg/obstacle.hpp>
#include <obstacle_perception_interfaces/msg/obstacle_array.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "obstacle_perception/frame_transform.hpp"
#include "obstacle_perception/pipeline.hpp"
#include "obstacle_perception/pipeline_config.hpp"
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
  template <typename T>
  void declareStartupParameter(const std::string& name, const T& value) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    descriptor.description = "Startup-only parameter; restart the node to change it.";
    declare_parameter<T>(name, value, descriptor);
  }

  static float checkedFloat(double value, const std::string& name) {
    const double limit = static_cast<double>(std::numeric_limits<float>::max());
    if (!std::isfinite(value) || value < -limit || value > limit) {
      throw std::invalid_argument(name + " must be finite and fit in float32");
    }
    const float narrowed = static_cast<float>(value);
    if (value != 0.0 && narrowed == 0.0F) {
      throw std::invalid_argument(name + " is too small to represent in float32");
    }
    return narrowed;
  }

  float floatParameter(const std::string& name) const {
    return checkedFloat(get_parameter(name).as_double(), name);
  }

  template <typename T>
  T integerParameter(const std::string& name) const {
    const auto value = get_parameter(name).as_int();
    if (value < static_cast<int64_t>(std::numeric_limits<T>::lowest()) ||
        value > static_cast<int64_t>(std::numeric_limits<T>::max())) {
      throw std::invalid_argument(name + " is outside the supported integer range");
    }
    return static_cast<T>(value);
  }

  void declareParameters() {
    declareStartupParameter<std::string>("input_mode", "pointcloud");
    declareStartupParameter<std::string>("input_topic", "/camera/depth/points");
    declareStartupParameter<bool>("input_reliable", false);
    declareStartupParameter<std::string>("depth_topic", "/camera/depth/image_rect_raw");
    declareStartupParameter<std::string>("camera_info_topic", "/camera/camera_info");
    declareStartupParameter<std::string>("output_frame", "base_link");
    declareStartupParameter<double>("tf_timeout_s", 0.05);

    declareStartupParameter<double>("voxel_leaf_size", 0.05);

    declareStartupParameter<std::vector<double>>("roi_min", {-2.0, -1.5, -0.30});
    declareStartupParameter<std::vector<double>>("roi_max", {6.0, 1.5, 2.00});

    declareStartupParameter<std::string>("ground_method", "ransac");
    declareStartupParameter<double>("ground_distance_threshold", 0.03);
    declareStartupParameter<int>("ground_max_iterations", 100);
    declareStartupParameter<double>("ground_angle_tol_deg", 10.0);
    declareStartupParameter<double>("ground_min_inlier_ratio", 0.15);
    declareStartupParameter<int>("random_seed", 42);

    declareStartupParameter<std::string>("cluster_method", "hand");
    declareStartupParameter<double>("cluster_tolerance", 0.15);
    declareStartupParameter<int>("cluster_min_points", 15);
    declareStartupParameter<int>("cluster_max_points", 5000);

    declareStartupParameter<int>("max_obstacles", 64);
    declareStartupParameter<double>("min_confidence", 0.3);
    declareStartupParameter<bool>("publish_debug_clouds", true);
    declareStartupParameter<bool>("publish_markers", true);

    declareStartupParameter<int>("thread_count", 1);
    declareStartupParameter<double>("log_stats_period_s", 1.0);
  }

  void loadConfig() {
    if (get_parameter("input_mode").as_string() != "pointcloud") {
      throw std::invalid_argument("input_mode must be pointcloud; depth mode is not implemented");
    }
    if (get_parameter("thread_count").as_int() != 1) {
      throw std::invalid_argument("thread_count must be 1; parallel execution is not implemented");
    }
    input_topic_ = get_parameter("input_topic").as_string();
    output_frame_ = get_parameter("output_frame").as_string();
    if (input_topic_.empty() || output_frame_.empty()) {
      throw std::invalid_argument("input_topic and output_frame must not be empty");
    }
    tf_timeout_s_ = get_parameter("tf_timeout_s").as_double();
    publish_debug_clouds_ = get_parameter("publish_debug_clouds").as_bool();
    publish_markers_ = get_parameter("publish_markers").as_bool();
    log_stats_period_s_ = get_parameter("log_stats_period_s").as_double();
    // rclcpp represents durations as signed int64 nanoseconds.
    const double max_duration_s =
        static_cast<double>(std::numeric_limits<int64_t>::max()) / 1e9;
    if (!std::isfinite(tf_timeout_s_) || tf_timeout_s_ < 0.0 ||
        tf_timeout_s_ >= max_duration_s) {
      throw std::invalid_argument("tf_timeout_s must be finite, >= 0 and fit in a ROS duration");
    }
    if (!std::isfinite(log_stats_period_s_) || log_stats_period_s_ <= 0.0) {
      throw std::invalid_argument("log_stats_period_s must be finite and > 0");
    }

    config_.voxel_leaf_size = floatParameter("voxel_leaf_size");
    const auto rmin = get_parameter("roi_min").as_double_array();
    const auto rmax = get_parameter("roi_max").as_double_array();
    if (rmin.size() != 3 || rmax.size() != 3) {
      throw std::invalid_argument("roi_min and roi_max must each contain exactly 3 coordinates");
    }
    for (int axis = 0; axis < 3; ++axis) {
      config_.roi_min[axis] = checkedFloat(rmin[axis], "roi_min");
      config_.roi_max[axis] = checkedFloat(rmax[axis], "roi_max");
    }

    config_.ground_method = get_parameter("ground_method").as_string();
    config_.ground_distance_threshold = floatParameter("ground_distance_threshold");
    config_.ground_max_iterations = integerParameter<int>("ground_max_iterations");
    config_.ground_angle_tol_deg = floatParameter("ground_angle_tol_deg");
    config_.ground_min_inlier_ratio = floatParameter("ground_min_inlier_ratio");
    config_.random_seed = integerParameter<uint32_t>("random_seed");

    config_.cluster_method = get_parameter("cluster_method").as_string();
    config_.cluster_tolerance = floatParameter("cluster_tolerance");
    config_.cluster_min_points = integerParameter<int>("cluster_min_points");
    config_.cluster_max_points = integerParameter<int>("cluster_max_points");

    config_.max_obstacles = integerParameter<int>("max_obstacles");
    config_.min_confidence = floatParameter("min_confidence");
    validatePipelineConfig(config_);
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
      // A point-density-weighted centroid need not be the center of its AABB.
      box.pose.position.x = (o.min_pt.x + o.max_pt.x) * 0.5;
      box.pose.position.y = (o.min_pt.y + o.max_pt.y) * 0.5;
      box.pose.position.z = (o.min_pt.z + o.max_pt.z) * 0.5;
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
  try {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<obstacle_perception::ObstaclePerceptionNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("obstacle_perception"), "%s", error.what());
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  }
}
