#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <limits>
#include <locale>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <obstacle_perception_interfaces/msg/obstacle_array.hpp>
#include "depth_debug_core/depth_video_worker.hpp"
#include "depth_debug_core/mjpeg_server.hpp"

namespace {
using Clock = std::chrono::steady_clock;
namespace video = depth_debug_core;
std::string quote(const std::string& value) {
  std::ostringstream out;
  out << '"';
  for (unsigned char c : value) {
    if (c == '"' || c == '\\') out << '\\' << c;
    else if (c < 32) out << "\\u" << std::hex << std::setw(4) << std::setfill('0') << unsigned(c) << std::dec;
    else out << c;
  }
  return out.str() + '"';
}
int64_t timestamp(const builtin_interfaces::msg::Time& time) {
  if (time.nanosec >= 1'000'000'000) throw std::invalid_argument("source timestamp nanoseconds out of range");
  return int64_t(time.sec) * 1'000'000'000 + time.nanosec;
}

class DepthVideoNode final : public rclcpp::Node {
 public:
  DepthVideoNode() : Node("depth_debug_video") {
    const auto topic = parameter<std::string>("image_topic", "/camera/depth/image_raw");
    const auto obstacle_topic = parameter<std::string>("obstacle_topic", "/obstacle_perception/output/obstacles");
    video::VideoWorkerOptions worker_options;
    worker_options.colorizer.min_depth_m = parameter<double>("min_depth_m", 0.1);
    worker_options.colorizer.max_depth_m = parameter<double>("max_depth_m", 4.5);
    worker_options.encoder.quality = bounded("jpeg_quality", 90, 1, 100);
    worker_options.stale_after = std::chrono::milliseconds(bounded("stale_after_ms", 2000, 1, 3600000));
    stale_after_ = worker_options.stale_after;
    min_depth_ = worker_options.colorizer.min_depth_m;
    max_depth_ = worker_options.colorizer.max_depth_m;
    video::MjpegServerOptions http;
    http.bind_address = parameter<std::string>("bind_address", "127.0.0.1");
    http.port = static_cast<uint16_t>(bounded("port", 8080, 0, 65535));
    http.max_clients = bounded("max_clients", 4, 1, 64);
    worker_ = std::make_unique<video::DepthVideoWorker>(worker_options);
    // The HTTP thread captures this; all state is initialized before starting it.
    server_ = std::make_unique<video::MjpegServer>(http,
      [this]() -> std::shared_ptr<const video::HttpFrame> {
        const auto frame = worker_->latest();
        if (!frame) return {};
        return std::make_shared<video::HttpFrame>(video::HttpFrame{frame->sequence, frame->jpeg});
      }, [this] { return status(); });
    images_ = create_subscription<sensor_msgs::msg::Image>(topic,
      rclcpp::SensorDataQoS().keep_last(1), [this](sensor_msgs::msg::Image::ConstSharedPtr message) {
        try {
          video::DepthFrame frame;
          frame.width = message->width; frame.height = message->height;
          frame.step_bytes = message->step; frame.big_endian = message->is_bigendian != 0;
          frame.encoding = video::parseDepthEncoding(message->encoding);
          // Alias the message's vector. Its shared owner remains alive while queued/encoded.
          frame.data = std::shared_ptr<const std::vector<uint8_t>>(message, &message->data);
          frame.source_stamp_ns = timestamp(message->header.stamp);
          frame.frame_id = message->header.frame_id;
          worker_->submit(std::move(frame));
        } catch (const std::exception& error) {
          const auto count = ++invalid_images_;
          if (count == 1 || count % 100 == 0)
            RCLCPP_WARN(get_logger(), "Rejected depth image (%lu): %s", static_cast<unsigned long>(count), error.what());
        }
      });
    obstacles_ = create_subscription<obstacle_perception_interfaces::msg::ObstacleArray>(
      obstacle_topic, rclcpp::QoS(1), [this](obstacle_perception_interfaces::msg::ObstacleArray::ConstSharedPtr message) {
        int64_t stamp;
        try { stamp = timestamp(message->header.stamp); } catch (...) { return; }
        double nearest = std::numeric_limits<double>::infinity();
        for (const auto& obstacle : message->obstacles)
          if (std::isfinite(obstacle.distance) && obstacle.distance >= 0)
            nearest = std::min(nearest, double(obstacle.distance));
        const auto generation = worker_->snapshot().generation;
        std::lock_guard<std::mutex> lock(obstacle_mutex_);
        obstacle_info_ = {true, message->obstacles.size(), nearest, stamp, Clock::now(), generation};
      });
    RCLCPP_INFO(get_logger(), "Depth video: http://%s:%u/ image=%s", http.bind_address.c_str(),
                unsigned(server_->port()), topic.c_str());
  }
  ~DepthVideoNode() override {
    // spin() has ended before destruction; stop HTTP providers before worker storage.
    images_.reset(); obstacles_.reset();
    if (server_) server_->stop();
    if (worker_) worker_->stop();
  }
 private:
  template<typename T> T parameter(const std::string& name, const T& value) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    descriptor.description = "Startup-only depth video setting";
    return declare_parameter<T>(name, value, descriptor);
  }
  int bounded(const std::string& name, int value, int minimum, int maximum) {
    const auto result = parameter<int64_t>(name, value);
    if (result < minimum || result > maximum) throw std::invalid_argument(name + " is out of range");
    return static_cast<int>(result);
  }
  std::string status() const {
    const auto state = worker_->snapshot();
    const auto frame = state.latest_frame;
    ObstacleInfo obstacle;
    { std::lock_guard<std::mutex> lock(obstacle_mutex_); obstacle = obstacle_info_; }
    const auto age = obstacle.available ? std::chrono::duration<double, std::milli>(Clock::now()-obstacle.received).count() : -1.;
    const auto delta = frame && obstacle.available ? double(frame->source_stamp_ns - obstacle.stamp)/1e6 : 0.;
    const bool synchronized = frame && obstacle.available && age < stale_after_.count() &&
                              state.state == "live" && obstacle.generation == frame->generation &&
                              std::abs(delta) <= 100.;
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(12) << "{\"state\":" << quote(state.state)
        << ",\"source_age_ms\":" << state.source_age_ms << ",\"output_age_ms\":" << state.output_age_ms
        << ",\"sequence\":" << (frame ? frame->sequence : 0)
        << ",\"source_stamp_ns\":" << quote(frame ? std::to_string(frame->source_stamp_ns) : "")
        << ",\"input_stamp_ns\":" << quote(std::to_string(state.source_stamp_ns))
        << ",\"frame_id\":" << quote(frame ? frame->frame_id : state.frame_id)
        << ",\"generation\":" << state.generation
        << ",\"width\":" << (frame ? frame->width : 0) << ",\"height\":" << (frame ? frame->height : 0)
        << ",\"input_width\":" << state.width << ",\"input_height\":" << state.height
        << ",\"rx_fps\":" << state.rx_fps << ",\"encoded_fps\":" << state.encoded_fps
        << ",\"encode_ms\":" << state.encode_ms << ",\"min_depth_m\":" << min_depth_ << ",\"max_depth_m\":" << max_depth_
        << ",\"received\":" << state.received << ",\"encoded\":" << state.encoded
        << ",\"invalid_images\":" << invalid_images_.load() << ",\"overwritten\":" << state.overwritten
        << ",\"encoding_errors\":" << state.encoding_errors << ",\"backoff_dropped\":" << state.backoff_dropped
        << ",\"obsolete_dropped\":" << state.obsolete_dropped << ",\"shutdown_dropped\":" << state.shutdown_dropped
        << ",\"last_error\":" << quote(state.last_error)
        << ",\"obstacles\":{\"available\":" << (obstacle.available ? "true" : "false")
        << ",\"synchronized\":" << (synchronized ? "true" : "false") << ",\"count\":" << obstacle.count
        << ",\"nearest_horizontal_m\":";
    if (std::isfinite(obstacle.nearest)) out << obstacle.nearest; else out << "null";
    out << ",\"stamp_ns\":" << quote(std::to_string(obstacle.stamp)) << ",\"age_ms\":" << age
        << ",\"image_delta_ms\":";
    if (frame && obstacle.available) out << delta; else out << "null";
    return out.str() + "}}";
  }
  struct ObstacleInfo {
    bool available{false}; std::size_t count{0};
    double nearest{std::numeric_limits<double>::infinity()}; int64_t stamp{0}; Clock::time_point received{};
    uint64_t generation{0};
  };
  mutable std::mutex obstacle_mutex_;
  ObstacleInfo obstacle_info_;
  std::atomic<uint64_t> invalid_images_{0};
  std::chrono::milliseconds stale_after_{2000};
  double min_depth_{0.1}, max_depth_{4.5};
  std::unique_ptr<video::DepthVideoWorker> worker_;
  std::unique_ptr<video::MjpegServer> server_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr images_;
  rclcpp::Subscription<obstacle_perception_interfaces::msg::ObstacleArray>::SharedPtr obstacles_;
};
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try { rclcpp::spin(std::make_shared<DepthVideoNode>()); }
  catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("depth_debug_video"), "%s", error.what()); result = 1;
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  return result;
}
