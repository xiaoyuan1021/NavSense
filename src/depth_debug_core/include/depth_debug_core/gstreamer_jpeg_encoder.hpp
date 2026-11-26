#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "depth_debug_core/depth_colorizer.hpp"

namespace depth_debug_core {

struct JpegEncoderOptions {
  int quality{90};
  std::size_t max_input_bytes{4 * 1024 * 1024};
  std::size_t max_jpeg_bytes{4 * 1024 * 1024};
  std::chrono::milliseconds pull_timeout{1000};  // Must be in (0, 30 seconds].
};

struct JpegFrame {
  uint32_t width{0};
  uint32_t height{0};
  uint64_t pts_ns{0};  // Encoder-local steady time, never a ROS/capture timestamp.
  std::vector<uint8_t> data;
};

// Optional GStreamer component. One caller thread owns the instance: encode,
// close and destruction must not run concurrently. Dimensions are fixed;
// create a new encoder when dimensions change. Public headers require no Gst.
class GstreamerJpegEncoder {
 public:
  GstreamerJpegEncoder(uint32_t width, uint32_t height,
                       const JpegEncoderOptions& options = JpegEncoderOptions{});
  ~GstreamerJpegEncoder();
  GstreamerJpegEncoder(const GstreamerJpegEncoder&) = delete;
  GstreamerJpegEncoder& operator=(const GstreamerJpegEncoder&) = delete;
  GstreamerJpegEncoder(GstreamerJpegEncoder&&) = delete;
  GstreamerJpegEncoder& operator=(GstreamerJpegEncoder&&) = delete;

  // Accepts packed or row-padded BGR8. Malformed input/configuration throws
  // invalid_argument; input budgets throw length_error, preserving the encoder.
  // Gst errors, output budget failures or timeouts throw runtime_error and
  // close the instance so delayed samples cannot be mistaken for another frame.
  JpegFrame encode(const BgrImage& image);
  void close() noexcept;
  bool isClosed() const noexcept;

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace depth_debug_core
