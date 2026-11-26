#include "depth_debug_core/depth_video_worker.hpp"
#include "depth_debug_core/latest_frame_buffer.hpp"

#include <mutex>
#include <stdexcept>
#include <thread>
#include <utility>

namespace depth_debug_core {
namespace {
using Clock = std::chrono::steady_clock;
class GstEncoder final : public VideoEncoder {
 public:
  GstEncoder(uint32_t w, uint32_t h, const JpegEncoderOptions& o) : encoder_(w, h, o) {}
  JpegFrame encode(const BgrImage& image) override { return encoder_.encode(image); }
 private:
  GstreamerJpegEncoder encoder_;
};
DepthImageView viewOf(const DepthFrame& frame) {
  return {frame.width, frame.height, frame.step_bytes, frame.encoding, frame.big_endian,
          frame.data ? frame.data->data() : nullptr, frame.data ? frame.data->size() : 0};
}
double milliseconds(Clock::duration value) {
  return std::chrono::duration<double, std::milli>(value).count();
}
}

class DepthVideoWorker::Impl {
 public:
  struct Pending {
    DepthFrame frame;
    uint64_t sequence, generation;
    Clock::time_point received_at;
  };
  Impl(const VideoWorkerOptions& options, VideoEncoderFactory factory)
      : options_(options), factory_(std::move(factory)) {
    if (options.stale_after.count() <= 0 || options.stale_after > std::chrono::hours(1) ||
        options.retry_after.count() <= 0 || options.retry_after > std::chrono::seconds(30))
      throw std::invalid_argument("stale_after must be in (0, 1h], retry_after in (0, 30s]");
    // Validate colorizer configuration now, rather than repeatedly failing live input.
    const uint8_t sample[2]{1, 0};
    colorizeDepth({1, 1, 2, DepthEncoding::Uint16Millimeters, false, sample, 2}, options.colorizer);
    if (options.encoder.quality < 1 || options.encoder.quality > 100 ||
        options.encoder.max_input_bytes == 0 || options.encoder.max_jpeg_bytes == 0 ||
        options.encoder.pull_timeout.count() <= 0 ||
        options.encoder.pull_timeout > std::chrono::seconds(30))
      throw std::invalid_argument("invalid JPEG encoder options");
    if (!factory_) factory_ = [](uint32_t w, uint32_t h, const JpegEncoderOptions& o) {
      return std::make_unique<GstEncoder>(w, h, o);
    };
    thread_ = std::thread([this] { run(); });
  }
  ~Impl() { stop(); }

  bool submit(DepthFrame frame) {
    try {
      if (frame.frame_id.size() > 128) throw std::invalid_argument("frame_id exceeds 128 bytes");
      validateDepthImage(viewOf(frame), options_.colorizer.limits);
    } catch (...) {
      std::lock_guard<std::mutex> lock(mutex_);
      ++stats_.rejected;
      throw;
    }
    // Serialize sequence allocation, timestamp rollback and queue replacement.
    std::lock_guard<std::mutex> lock(mutex_);
    if (stopped_) return false;
    const auto now = Clock::now();
    const bool rollback = stats_.received && frame.source_stamp_ns < stats_.source_stamp_ns;
    const auto generation = stats_.generation + (rollback ? 1 : 0);
    auto next = std::make_shared<Pending>(Pending{std::move(frame), stats_.sequence + 1, generation, now});
    if (rollback) {
      latest_.reset();
      stats_.last_error.clear();
      failed_ = false;
    }
    queue_.publish(next);
    ++stats_.received;
    stats_.sequence = next->sequence;
    stats_.generation = generation;
    stats_.source_stamp_ns = next->frame.source_stamp_ns;
    stats_.frame_id = next->frame.frame_id;
    stats_.width = next->frame.width;
    stats_.height = next->frame.height;
    last_received_ = now;
    return true;
  }

  std::shared_ptr<const EncodedDepthFrame> latest() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return latest_;
  }
  VideoWorkerSnapshot snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto result = stats_;
    result.latest_frame = latest_;
    const auto queue = queue_.stats();
    result.overwritten = queue.overwritten;
    result.shutdown_dropped += queue.discarded_on_close;
    result.pending = queue.pending;
    const auto now = Clock::now();
    if (stats_.received) result.source_age_ms = milliseconds(now - last_received_);
    if (latest_) result.output_age_ms = milliseconds(now - latest_->received_at);
    const double elapsed = std::chrono::duration<double>(now - started_).count();
    if (elapsed > 0) {
      result.rx_fps = result.received / elapsed;
      result.encoded_fps = result.encoded / elapsed;
    }
    if (stopped_) result.state = "stopped";
    else if (!stats_.received) result.state = "no_input";
    else if (now - last_received_ >= options_.stale_after) result.state = "stale";
    else if (failed_) result.state = "encoding_error";
    else if (!latest_) result.state = "waiting_for_output";
    else if (now - latest_->received_at >= options_.stale_after) result.state = "stale";
    else result.state = "live";
    return result;
  }
  void stop() {
    std::lock_guard<std::mutex> join_lock(join_mutex_);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopped_ = true;
      latest_.reset();
      queue_.close();
    }
    if (thread_.joinable()) thread_.join();
  }
 private:
  void run() {
    std::unique_ptr<VideoEncoder> encoder;
    uint32_t width = 0, height = 0;
    uint64_t encoder_generation = 0, attempt_generation = 0;
    Clock::time_point retry_at{};
    for (;;) {
      const auto pending = queue_.takeFor(std::chrono::milliseconds(100));
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stopped_) { if (pending) ++stats_.shutdown_dropped; break; }
        if (!pending) continue;
        if (pending->generation != stats_.generation) { ++stats_.obsolete_dropped; continue; }
        if (pending->generation != attempt_generation) {
          retry_at = {};
          attempt_generation = pending->generation;
        }
        if (Clock::now() < retry_at) { ++stats_.backoff_dropped; continue; }
        stats_.processing = true;
      }
      const auto begin = Clock::now();
      std::string error;
      std::shared_ptr<EncodedDepthFrame> output;
      try {
        auto bgr = colorizeDepth(viewOf(pending->frame), options_.colorizer);
        if (!encoder || width != bgr.width || height != bgr.height ||
            encoder_generation != pending->generation) {
          encoder.reset();
          encoder = factory_(bgr.width, bgr.height, options_.encoder);
          if (!encoder) throw std::runtime_error("encoder factory returned null");
          width = bgr.width; height = bgr.height; encoder_generation = pending->generation;
        }
        auto jpeg = encoder->encode(bgr);
        if (jpeg.data.empty() || jpeg.data.size() > options_.encoder.max_jpeg_bytes ||
            jpeg.width != bgr.width || jpeg.height != bgr.height)
          throw std::runtime_error("encoder returned invalid JPEG size or dimensions");
        output = std::make_shared<EncodedDepthFrame>();
        output->sequence = pending->sequence; output->generation = pending->generation;
        output->width = jpeg.width; output->height = jpeg.height; output->pts_ns = jpeg.pts_ns;
        output->source_stamp_ns = pending->frame.source_stamp_ns;
        output->frame_id = pending->frame.frame_id;
        output->received_at = pending->received_at; output->encoded_at = Clock::now();
        output->jpeg = std::make_shared<const std::vector<uint8_t>>(std::move(jpeg.data));
      } catch (const std::exception& failure) { error = std::string(failure.what()).substr(0, 512); }
        catch (...) { error = "unknown video encoding failure"; }
      if (!error.empty()) {
        encoder.reset();
        retry_at = Clock::now() + options_.retry_after;
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        stats_.processing = false;
        stats_.encode_ms = milliseconds(Clock::now() - begin);
        if (stopped_) { ++stats_.shutdown_dropped; break; }
        if (pending->generation != stats_.generation) { ++stats_.obsolete_dropped; continue; }
        if (!error.empty()) {
          failed_ = true; stats_.last_error = std::move(error); ++stats_.encoding_errors;
        } else {
          latest_ = std::move(output); ++stats_.encoded;
          failed_ = false; stats_.last_error.clear();
        }
      }
    }
  }
  VideoWorkerOptions options_;
  VideoEncoderFactory factory_;
  LatestFrameBuffer<Pending> queue_;
  mutable std::mutex mutex_;
  std::mutex join_mutex_;
  std::thread thread_;
  VideoWorkerSnapshot stats_;
  std::shared_ptr<const EncodedDepthFrame> latest_;
  Clock::time_point started_{Clock::now()}, last_received_{};
  bool stopped_{false}, failed_{false};
};

DepthVideoWorker::DepthVideoWorker(const VideoWorkerOptions& options, VideoEncoderFactory factory)
    : impl_(std::make_unique<Impl>(options, std::move(factory))) {}
DepthVideoWorker::~DepthVideoWorker() = default;
bool DepthVideoWorker::submit(DepthFrame frame) { return impl_->submit(std::move(frame)); }
std::shared_ptr<const EncodedDepthFrame> DepthVideoWorker::latest() const { return impl_->latest(); }
VideoWorkerSnapshot DepthVideoWorker::snapshot() const { return impl_->snapshot(); }
void DepthVideoWorker::stop() { impl_->stop(); }
}  // namespace depth_debug_core
