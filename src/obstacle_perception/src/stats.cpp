// obstacle_perception / stats.cpp
// 【你手写】分阶段耗时统计 + EWMA 平滑（SPEC §5.5）
#include "obstacle_perception/stats.hpp"

#include <cmath>
#include <sstream>

namespace obstacle_perception {

StageStats::StageStats(double alpha) : alpha_(alpha) {}

void StageStats::update(const StageTiming& timing, const PipelineResult& result) {
  // TODO(你, W7)：
  //   - frame_count_++
  //   - total_ms_sum_ += timing.total_ms
  //   - 对每个阶段做 EWMA： smoothed_.x = alpha*timing.x + (1-alpha)*smoothed_.x
  //   - last_ = timing; last_result_ = result;
  (void)timing;
  (void)result;
}

double StageStats::averageFps() const {
  // TODO(你, W7)：frame_count_ == 0 或 total_ms_sum_ <= 0 → 0；
  //               否则 fps = frame_count_ * 1000.0 / (total_ms_sum_ / frame_count_ * frame_count_)
  //               即 fps = 1000.0 / 平均单帧耗时
  return 0.0;
}

std::string StageStats::summary() const {
  // TODO(你, W7)：拼出下面这种一行摘要（示例）：
  // [stats] pts_in=32140 after_filter=2899 ground=8120 clusters=7
  //         | tf 1.2 | filter 8.4 | ground 12.7 | cluster 18.3 | feat 1.1 | total 41.7 ms (fps 23.9)
  std::ostringstream oss;
  oss << "[stats] TODO: 尚未实现（W7 任务）";
  return oss.str();
}

}  // namespace obstacle_perception
