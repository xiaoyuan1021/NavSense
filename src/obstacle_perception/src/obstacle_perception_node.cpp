// obstacle_perception / obstacle_perception_node.cpp
// 【骨架 AI 辅助 / 回调逻辑你手写】
//   - 参数声明、话题与 QoS 创建、tf/pipeline 成员构造 —— 已给出（样板代码）
//   - cloudCallback 的完整流程 + 消息填充 + MarkerArray —— 你手写（W2–W6）
//
// W2 过关动作：能逐行讲清这个文件在干什么（尤其两个 QoS 为什么不同）。
#include <functional>
#include <memory>
#include <string>

#include <obstacle_perception_interfaces/msg/obstacle_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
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

    // ── QoS：传感器数据用 BestEffort（低延迟、允许丢帧）；决策数据用 Reliable（不可丢）──
    const auto sensor_qos = rclcpp::SensorDataQoS();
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
        input_topic_, sensor_qos,
        std::bind(&ObstaclePerceptionNode::cloudCallback, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "obstacle_perception started. input=%s target_frame=%s",
                input_topic_.c_str(), output_frame_.c_str());
  }

 private:
  // ─────────────────────────── 参数（样板） ───────────────────────────
  void declareParameters() {
    declare_parameter<std::string>("input_mode", "pointcloud");
    declare_parameter<std::string>("input_topic", "/camera/depth/points");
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

    declare_parameter<bool>("use_sim_time", false);
    declare_parameter<int>("thread_count", 1);
    declare_parameter<double>("log_stats_period_s", 1.0);
  }

  void loadConfig() {
    input_topic_ = get_parameter("input_topic").as_string();
    output_frame_ = get_parameter("output_frame").as_string();
    tf_timeout_s_ = get_parameter("tf_timeout_s").as_double();
    publish_debug_clouds_ = get_parameter("publish_debug_clouds").as_bool();
    publish_markers_ = get_parameter("publish_markers").as_bool();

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

  // ─────────────────────── 回调（你手写，W2–W6） ───────────────────────
  void cloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    // TODO(你, W2–W6)：完整流程如下 —— 每一步都可以先打印日志确认走通，再往下接
    //
    // 0) 记录入口时间戳 rclcpp::Time stamp(msg->header.stamp)
    // 1) sensor_msgs::PointCloud2 → pcl::PointCloud<PointXYZ>
    //      pcl::fromROSMsg(*msg, *cloud)
    // 2) CloudPtr transformed;
    //      transformer_->transformCloud(cloud, transformed, msg->header.frame_id, stamp)
    //      失败 → 直接 return（限流 warning 已在 FrameTransformer 里）
    // 3) PipelineResult res = pipeline_->process(transformed);
    // 4) stats_->update(pipeline_->lastTiming(), res);
    //      按 log_stats_period_s 周期打印 stats_->summary()
    // 5) 组装 obstacle_perception_interfaces::msg::ObstacleArray 并发布到 pub_obstacles_
    //      （header.frame_id = output_frame_，stamp 用入口时间戳）
    // 6) 组装 visualization_msgs::msg::MarkerArray（CUBE + TEXT_VIEW_FACING）发布到 pub_markers_
    // 7) 若 publish_debug_clouds_：把 pipeline_->filteredCloud() / groundCloud() /
    //      nongroundCloud() 用 pcl::toROSMsg 转回去并发布
    //
    // 提示：先把 1)→2)→3) 打印出来，确认数据在流动，再做 5)/6)/7)。

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                         "received cloud: %u points, frame='%s' (TODO: 接入 pipeline)",
                         msg->width * msg->height, msg->header.frame_id.c_str());
  }

  // ─────────────────────────── 成员 ───────────────────────────
  std::string input_topic_;
  std::string output_frame_;
  double tf_timeout_s_{0.05};
  bool publish_debug_clouds_{true};
  bool publish_markers_{true};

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

  // TODO(你, W9 强化)：thread_count > 1 时改用 MultiThreadedExecutor + CallbackGroup
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
