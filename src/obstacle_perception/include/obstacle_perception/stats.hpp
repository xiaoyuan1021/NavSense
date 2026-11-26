// obstacle_perception / stats.hpp
// 分阶段耗时统计（EWMA 平滑 + 周期打印）
#pragma once

#include <array>
#include <cstdint>
#include <string>

#include "obstacle_perception/types.hpp"

namespace obstacle_perception {

class StageStats {
 public:
  explicit StageStats(double alpha = 0.2);

  // 记录一帧的分阶段耗时（一次调用传整帧数据）
  void update(const StageTiming& timing, const PipelineResult& result);

  // EWMA 平滑后的耗时
  const StageTiming& smoothed() const { return smoothed_; }

  // 帧计数与按处理耗时折算的吞吐率（不代表接收/发布帧率）
  uint64_t frameCount() const { return frame_count_; }
  double averageFps() const;

  // 生成一行摘要字符串（给节点打印用）
  std::string summary() const;

 private:
  double alpha_;
  StageTiming smoothed_;
  uint64_t frame_count_{0};
  double total_ms_sum_{0.0};
  // 最近一次原始数据，用于摘要显示
  StageTiming last_;
  PipelineResult last_result_;
};

}  // namespace obstacle_perception
