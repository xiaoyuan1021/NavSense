// obstacle_perception / stats.cpp
// 分阶段耗时统计 + EWMA 平滑（SPEC §5.5）
#include "obstacle_perception/stats.hpp"

#include <cmath>
#include <sstream>
#include <stdexcept>

namespace obstacle_perception {

StageStats::StageStats(double alpha) : alpha_(alpha) {
  if (!std::isfinite(alpha) || alpha <= 0.0 || alpha > 1.0) {
    throw std::invalid_argument("stats alpha must be finite and in (0, 1]");
  }
}

void StageStats::update(const StageTiming& timing, const PipelineResult& result) {
  ++frame_count_;
  total_ms_sum_ += timing.total_ms;

  // EWMA：smoothed = alpha * new + (1 - alpha) * smoothed
  // 首帧直接初始化，避免以零作历史值导致初始耗时低估。
  const double a = frame_count_ == 1 ? 1.0 : alpha_;
  smoothed_.tf_ms = a * timing.tf_ms + (1.0 - a) * smoothed_.tf_ms;
  smoothed_.filter_ms = a * timing.filter_ms + (1.0 - a) * smoothed_.filter_ms;
  smoothed_.ground_ms = a * timing.ground_ms + (1.0 - a) * smoothed_.ground_ms;
  smoothed_.cluster_ms = a * timing.cluster_ms + (1.0 - a) * smoothed_.cluster_ms;
  smoothed_.features_ms = a * timing.features_ms + (1.0 - a) * smoothed_.features_ms;
  smoothed_.total_ms = a * timing.total_ms + (1.0 - a) * smoothed_.total_ms;

  last_ = timing;
  last_result_ = result;
}

double StageStats::averageFps() const {
  if (frame_count_ == 0 || total_ms_sum_ <= 0.0) {
    return 0.0;
  }
  // fps = 帧数 / 总时间(s) = frame_count * 1000 / total_ms_sum
  return static_cast<double>(frame_count_) * 1000.0 / total_ms_sum_;
}

std::string StageStats::summary() const {
  std::ostringstream oss;
  oss.setf(std::ios::fixed);
  oss.precision(1);
  oss << "[stats] pts_in=" << last_result_.points_in
      << " after_filter=" << last_result_.points_after_filter
      << " ground=" << last_result_.points_ground
      << " clusters=" << last_result_.total_clusters
      << " | tf " << smoothed_.tf_ms
      << " | filter " << smoothed_.filter_ms
      << " | ground " << smoothed_.ground_ms
      << " | cluster " << smoothed_.cluster_ms
      << " | feat " << smoothed_.features_ms
      << " | total " << smoothed_.total_ms << " ms"
      << " (compute_fps " << averageFps() << ")";
  return oss.str();
}

}  // namespace obstacle_perception
