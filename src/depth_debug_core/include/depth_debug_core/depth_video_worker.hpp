#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "depth_debug_core/depth_colorizer.hpp"
#include "depth_debug_core/gstreamer_jpeg_encoder.hpp"

namespace depth_debug_core {

struct DepthFrame {
  uint32_t width{0}, height{0};
  std::size_t step_bytes{0};
  DepthEncoding encoding{DepthEncoding::Float32Meters};
  bool big_endian{false};
  std::shared_ptr<const std::vector<uint8_t>> data;
  int64_t source_stamp_ns{0};
  std::string frame_id;
};

struct EncodedDepthFrame {
  uint64_t sequence{0}, generation{0}, pts_ns{0};
  uint32_t width{0}, height{0};
  int64_t source_stamp_ns{0};
  std::string frame_id;
  std::chrono::steady_clock::time_point received_at, encoded_at;
  std::shared_ptr<const std::vector<uint8_t>> jpeg;
};

struct VideoWorkerOptions {
  ColorizerConfig colorizer;
  JpegEncoderOptions encoder;
  std::chrono::milliseconds stale_after{2000};
  std::chrono::milliseconds retry_after{1000};
};

struct VideoWorkerSnapshot {
  std::shared_ptr<const EncodedDepthFrame> latest_frame;
  std::string state, last_error;
  uint64_t received{0}, rejected{0}, encoded{0}, overwritten{0};
  uint64_t encoding_errors{0}, backoff_dropped{0}, obsolete_dropped{0}, shutdown_dropped{0};
  uint64_t sequence{0}, generation{0};
  int64_t source_stamp_ns{0};
  uint32_t width{0}, height{0};
  std::string frame_id;
  // -1 means no such sample. Ages and rates use steady time, never ROS time.
  double source_age_ms{-1}, output_age_ms{-1}, encode_ms{0};
  double rx_fps{0}, encoded_fps{0};  // Average since worker creation.
  bool pending{false}, processing{false};
};

// Injectable only at construction, allowing deterministic worker failure tests.
// All encoder operations, including destruction, occur on the worker thread.
class VideoEncoder {
 public:
  virtual ~VideoEncoder() = default;
  virtual JpegFrame encode(const BgrImage&) = 0;
};
using VideoEncoderFactory = std::function<std::unique_ptr<VideoEncoder>(
    uint32_t, uint32_t, const JpegEncoderOptions&)>;

class DepthVideoWorker {
 public:
  explicit DepthVideoWorker(const VideoWorkerOptions& options = {},
                            VideoEncoderFactory factory = {});
  ~DepthVideoWorker();
  DepthVideoWorker(const DepthVideoWorker&) = delete;
  DepthVideoWorker& operator=(const DepthVideoWorker&) = delete;
  // Thread-safe. Validates metadata only; retains immutable input ownership.
  // Returns false after stop; invalid input throws and increments rejected.
  bool submit(DepthFrame frame);
  std::shared_ptr<const EncodedDepthFrame> latest() const;
  VideoWorkerSnapshot snapshot() const;
  // Close input, discard pending work and join. Safe to repeat/concurrently call.
  // Does not hard-bound a faulty GStreamer plugin's encode/close operation.
  void stop();
 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace depth_debug_core
