#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "depth_debug_core/depth_video_worker.hpp"

namespace {
using namespace std::chrono_literals;
using namespace depth_debug_core;
using Clock = std::chrono::steady_clock;

bool eventually(const std::function<bool()>& condition,
                std::chrono::milliseconds timeout = 3000ms) {
  const auto deadline = Clock::now() + timeout;
  while (!condition()) {
    if (Clock::now() >= deadline) return false;
    std::this_thread::sleep_for(2ms);
  }
  return true;
}

DepthFrame depthFrame(int64_t stamp = 100, uint32_t width = 8, uint32_t height = 6) {
  DepthFrame frame;
  frame.width = width;
  frame.height = height;
  frame.step_bytes = width * 2;
  frame.encoding = DepthEncoding::Uint16Millimeters;
  frame.source_stamp_ns = stamp;
  frame.frame_id = "camera_depth_optical_frame";
  auto pixels = std::make_shared<std::vector<uint8_t>>(frame.step_bytes * height);
  // 2300 mm, little endian. At the fixed 0.1..4.5 m scale this is green.
  for (std::size_t i = 0; i < pixels->size(); i += 2) {
    (*pixels)[i] = 0xfc;
    (*pixels)[i + 1] = 0x08;
  }
  frame.data = std::move(pixels);
  return frame;
}

struct EncoderControl {
  std::atomic<int> factories{0}, calls{0}, destructors{0};
  int block_call{0};
  int fail_factory{0};
  int fail_call{0};
  std::mutex mutex;
  std::condition_variable changed;
  bool entered{false}, released{false};
  std::vector<std::pair<uint32_t, uint32_t>> sizes;
  std::vector<std::thread::id> owner_threads;

  void release() {
    std::lock_guard<std::mutex> lock(mutex);
    released = true;
    changed.notify_all();
  }
  bool waitEntered() {
    std::unique_lock<std::mutex> lock(mutex);
    return changed.wait_for(lock, 3s, [this] { return entered; });
  }
};

// Declare after the worker: any fatal ASSERT releases the gate before the
// worker destructor joins. The gate also has a deadline as a second safeguard.
struct ReleaseGate {
  std::shared_ptr<EncoderControl> control;
  ~ReleaseGate() { control->release(); }
};

class ControlledEncoder final : public VideoEncoder {
 public:
  explicit ControlledEncoder(std::shared_ptr<EncoderControl> control)
      : control_(std::move(control)) {}
  ~ControlledEncoder() override {
    std::lock_guard<std::mutex> lock(control_->mutex);
    control_->owner_threads.push_back(std::this_thread::get_id());
    ++control_->destructors;
  }
  JpegFrame encode(const BgrImage& image) override {
    const int call = ++control_->calls;
    {
      std::unique_lock<std::mutex> lock(control_->mutex);
      control_->owner_threads.push_back(std::this_thread::get_id());
      if (call == control_->block_call) {
        control_->entered = true;
        control_->changed.notify_all();
        if (!control_->changed.wait_for(lock, 5s, [this] { return control_->released; }))
          throw std::runtime_error("test encoder gate timed out");
      }
    }
    if (call == control_->fail_call) throw std::runtime_error("injected encode failure");
    // Fake bytes are deliberate: concurrency tests exercise orchestration.
    // The separate real-GStreamer test below verifies actual JPEG dimensions.
    return {image.width, image.height, static_cast<uint64_t>(call),
            {0xff, 0xd8, image.data[0], image.data[1], image.data[2], 0xff, 0xd9}};
  }
 private:
  std::shared_ptr<EncoderControl> control_;
};

VideoEncoderFactory factory(const std::shared_ptr<EncoderControl>& control) {
  return [control](uint32_t width, uint32_t height, const JpegEncoderOptions&) {
    const int attempt = ++control->factories;
    {
      std::lock_guard<std::mutex> lock(control->mutex);
      control->sizes.emplace_back(width, height);
      control->owner_threads.push_back(std::this_thread::get_id());
    }
    if (attempt == control->fail_factory) throw std::runtime_error("injected factory failure");
    return std::make_unique<ControlledEncoder>(control);
  };
}

uint64_t completedCount(const VideoWorkerSnapshot& value) {
  return value.encoded + value.overwritten + value.encoding_errors +
         value.backoff_dropped + value.obsolete_dropped + value.shutdown_dropped;
}

TEST(DepthVideoWorker, StartsWithoutInputAndPreservesMetadataAndIndependentOutputStorage) {
  auto control = std::make_shared<EncoderControl>();
  DepthVideoWorker worker({}, factory(control));
  EXPECT_EQ(worker.snapshot().state, "no_input");
  EXPECT_EQ(worker.snapshot().source_age_ms, -1);
  EXPECT_FALSE(worker.latest());
  auto frame = depthFrame(123456789);
  const std::weak_ptr<const std::vector<uint8_t>> input_lifetime = frame.data;
  ASSERT_TRUE(worker.submit(std::move(frame)));
  ASSERT_TRUE(eventually([&] { return worker.snapshot().encoded == 1; }));
  const auto output = worker.latest();
  ASSERT_TRUE(output);
  EXPECT_EQ(output->sequence, 1);
  EXPECT_EQ(output->generation, 0);
  EXPECT_EQ(output->source_stamp_ns, 123456789);
  EXPECT_EQ(output->frame_id, "camera_depth_optical_frame");
  EXPECT_EQ(output->width, 8);
  EXPECT_EQ(output->height, 6);
  EXPECT_GE(output->encoded_at, output->received_at);
  ASSERT_TRUE(output->jpeg);
  ASSERT_EQ(output->jpeg->size(), 7);
  EXPECT_NEAR((*output->jpeg)[2], 0, 1);
  EXPECT_NEAR((*output->jpeg)[3], 255, 1);
  EXPECT_NEAR((*output->jpeg)[4], 0, 1);
  const auto stats = worker.snapshot();
  EXPECT_EQ(stats.state, "live");
  EXPECT_GE(stats.source_age_ms, 0);
  EXPECT_GE(stats.output_age_ms, 0);
  EXPECT_GT(stats.rx_fps, 0);
  EXPECT_GT(stats.encoded_fps, 0);
  worker.stop();
  EXPECT_TRUE(input_lifetime.expired());
  EXPECT_FALSE(worker.latest());
  EXPECT_EQ(output->jpeg->at(0), 0xff);  // Returned bytes survive stop.
  EXPECT_EQ(worker.snapshot().state, "stopped");
  EXPECT_FALSE(worker.submit(depthFrame()));
}

TEST(DepthVideoWorker, BlockedFirstFrameKeepsOnlyNewestPendingFrameWithoutBlockingSubmit) {
  auto control = std::make_shared<EncoderControl>();
  control->block_call = 1;
  DepthVideoWorker worker({}, factory(control));
  ReleaseGate release{control};
  ASSERT_TRUE(worker.submit(depthFrame(100)));
  ASSERT_TRUE(control->waitEntered());
  ASSERT_TRUE(worker.snapshot().processing);
  // encode cannot finish before release, so successful submissions demonstrate
  // that the callback does not wait for the encoder or grow a FIFO.
  EXPECT_TRUE(worker.submit(depthFrame(101)));
  EXPECT_TRUE(worker.submit(depthFrame(102)));
  EXPECT_TRUE(worker.submit(depthFrame(103)));
  const auto blocked = worker.snapshot();
  EXPECT_EQ(blocked.received, 4);
  EXPECT_EQ(blocked.overwritten, 2);
  EXPECT_TRUE(blocked.pending);
  EXPECT_EQ(control->calls, 1);
  control->release();
  ASSERT_TRUE(eventually([&] { return worker.snapshot().encoded == 2; }));
  const auto output = worker.latest();
  ASSERT_TRUE(output);
  EXPECT_EQ(output->sequence, 4);
  EXPECT_EQ(output->source_stamp_ns, 103);
  EXPECT_EQ(control->calls, 2);
  worker.stop();
  const auto stopped = worker.snapshot();
  EXPECT_EQ(stopped.received, completedCount(stopped));
}

TEST(DepthVideoWorker, RollbackDiscardsInFlightOldGenerationAndRebuildsEncoder) {
  auto control = std::make_shared<EncoderControl>();
  control->block_call = 1;
  DepthVideoWorker worker({}, factory(control));
  ReleaseGate release{control};
  ASSERT_TRUE(worker.submit(depthFrame(1000)));
  ASSERT_TRUE(control->waitEntered());
  ASSERT_TRUE(worker.submit(depthFrame(10)));
  EXPECT_EQ(worker.snapshot().generation, 1);
  EXPECT_FALSE(worker.latest());
  control->release();
  ASSERT_TRUE(eventually([&] { return worker.snapshot().encoded == 1; }));
  const auto output = worker.latest();
  ASSERT_TRUE(output);
  EXPECT_EQ(output->sequence, 2);
  EXPECT_EQ(output->generation, 1);
  EXPECT_EQ(output->source_stamp_ns, 10);
  EXPECT_EQ(control->factories, 2);
  EXPECT_EQ(worker.snapshot().obsolete_dropped, 1);
  worker.stop();
  EXPECT_EQ(worker.snapshot().received, completedCount(worker.snapshot()));
}

TEST(DepthVideoWorker, SteadyAgeMarksAFrameStaleEvenWhenSourceTimeDoesNotAdvance) {
  VideoWorkerOptions options;
  options.stale_after = 40ms;
  auto control = std::make_shared<EncoderControl>();
  DepthVideoWorker worker(options, factory(control));
  ASSERT_TRUE(worker.submit(depthFrame(555)));
  ASSERT_TRUE(eventually([&] { return worker.snapshot().encoded == 1; }));
  ASSERT_TRUE(eventually([&] { return worker.snapshot().state == "stale"; }));
  const auto old = worker.latest();
  ASSERT_TRUE(old);
  EXPECT_EQ(old->source_stamp_ns, 555);
  EXPECT_GE(worker.snapshot().output_age_ms, 40);
  // An independently received frame can carry the same simulation timestamp.
  ASSERT_TRUE(worker.submit(depthFrame(555)));
  ASSERT_TRUE(eventually([&] { return worker.snapshot().encoded == 2; }));
  EXPECT_EQ(worker.latest()->generation, 0);
  EXPECT_GT(worker.latest()->received_at, old->received_at);
}

TEST(DepthVideoWorker, FailedFactoryAfterRollbackHonorsBackoffThenRecoversOnNewInput) {
  VideoWorkerOptions options;
  options.retry_after = 250ms;
  auto control = std::make_shared<EncoderControl>();
  control->fail_factory = 2;
  DepthVideoWorker worker(options, factory(control));
  ASSERT_TRUE(worker.submit(depthFrame(100)));
  ASSERT_TRUE(eventually([&] { return worker.snapshot().encoded == 1; }));
  ASSERT_TRUE(worker.submit(depthFrame(10)));
  ASSERT_TRUE(eventually([&] { return worker.snapshot().encoding_errors == 1; }));
  EXPECT_EQ(worker.snapshot().state, "encoding_error");
  EXPECT_EQ(worker.snapshot().last_error, "injected factory failure");
  EXPECT_FALSE(worker.latest());
  ASSERT_TRUE(worker.submit(depthFrame(11)));
  ASSERT_TRUE(eventually([&] { return worker.snapshot().backoff_dropped == 1; }));
  EXPECT_EQ(control->factories, 2);  // No factory retry inside its deadline.
  std::this_thread::sleep_for(options.retry_after + 10ms);
  ASSERT_TRUE(worker.submit(depthFrame(12)));
  ASSERT_TRUE(eventually([&] { return worker.snapshot().encoded == 2; }));
  EXPECT_EQ(control->factories, 3);
  EXPECT_EQ(worker.snapshot().state, "live");
  EXPECT_TRUE(worker.snapshot().last_error.empty());
  ASSERT_TRUE(worker.latest());
  EXPECT_EQ(worker.latest()->generation, 1);
  EXPECT_EQ(worker.latest()->source_stamp_ns, 12);
  worker.stop();
  EXPECT_EQ(worker.snapshot().received, completedCount(worker.snapshot()));
}

TEST(DepthVideoWorker, EncodeFailureClosesTheEncoderAndNewInputCanRecover) {
  VideoWorkerOptions options;
  options.retry_after = 30ms;
  auto control = std::make_shared<EncoderControl>();
  control->fail_call = 1;
  DepthVideoWorker worker(options, factory(control));
  ASSERT_TRUE(worker.submit(depthFrame(1)));
  ASSERT_TRUE(eventually([&] { return worker.snapshot().encoding_errors == 1; }));
  EXPECT_EQ(control->destructors, 1);
  EXPECT_EQ(worker.snapshot().last_error, "injected encode failure");
  std::this_thread::sleep_for(options.retry_after + 10ms);
  ASSERT_TRUE(worker.submit(depthFrame(2)));
  ASSERT_TRUE(eventually([&] { return worker.snapshot().encoded == 1; }));
  EXPECT_EQ(control->factories, 2);
  worker.stop();
  EXPECT_EQ(control->destructors, 2);
  std::lock_guard<std::mutex> lock(control->mutex);
  ASSERT_FALSE(control->owner_threads.empty());
  EXPECT_NE(control->owner_threads.front(), std::this_thread::get_id());
  for (const auto& owner : control->owner_threads)
    EXPECT_EQ(owner, control->owner_threads.front());
}

TEST(DepthVideoWorker, DimensionChangesRebuildEncoderWithoutChangingGeneration) {
  auto control = std::make_shared<EncoderControl>();
  DepthVideoWorker worker({}, factory(control));
  ASSERT_TRUE(worker.submit(depthFrame(1, 8, 6)));
  ASSERT_TRUE(eventually([&] { return worker.snapshot().encoded == 1; }));
  ASSERT_TRUE(worker.submit(depthFrame(2, 9, 7)));
  ASSERT_TRUE(eventually([&] { return worker.snapshot().encoded == 2; }));
  const auto output = worker.latest();
  ASSERT_TRUE(output);
  EXPECT_EQ(output->width, 9);
  EXPECT_EQ(output->height, 7);
  EXPECT_EQ(output->generation, 0);
  worker.stop();
  EXPECT_EQ(control->factories, 2);
  const std::vector<std::pair<uint32_t, uint32_t>> expected{{8, 6}, {9, 7}};
  EXPECT_EQ(control->sizes, expected);
}

TEST(DepthVideoWorker, RejectsMalformedInputBeforeItReachesEncoder) {
  auto control = std::make_shared<EncoderControl>();
  DepthVideoWorker worker({}, factory(control));
  auto missing = depthFrame(); missing.data.reset();
  EXPECT_THROW(worker.submit(missing), std::invalid_argument);
  auto stride = depthFrame(); stride.step_bytes = 1;
  EXPECT_THROW(worker.submit(stride), std::invalid_argument);
  auto id = depthFrame(); id.frame_id.assign(129, 'a');
  EXPECT_THROW(worker.submit(id), std::invalid_argument);
  auto size = depthFrame(); size.width = 1000001;
  EXPECT_THROW(worker.submit(size), std::length_error);
  EXPECT_EQ(worker.snapshot().received, 0);
  EXPECT_EQ(worker.snapshot().rejected, 4);
  EXPECT_EQ(control->factories, 0);
  EXPECT_EQ(worker.snapshot().state, "no_input");
}

TEST(DepthVideoWorker, ConcurrentStopDiscardsPendingAndInFlightFramesThenJoinsOwner) {
  auto control = std::make_shared<EncoderControl>();
  control->block_call = 1;
  DepthVideoWorker worker({}, factory(control));
  ReleaseGate release{control};
  ASSERT_TRUE(worker.submit(depthFrame(1)));
  ASSERT_TRUE(control->waitEntered());
  ASSERT_TRUE(worker.submit(depthFrame(2)));
  std::atomic<int> stopped{0};
  std::thread first([&] { worker.stop(); ++stopped; });
  std::thread second([&] { worker.stop(); ++stopped; });
  // No fatal assertions while joinable thread objects exist.
  const bool stop_requested = eventually([&] { return worker.snapshot().state == "stopped"; });
  EXPECT_TRUE(stop_requested);
  EXPECT_EQ(stopped, 0);  // stop must join, rather than detach an active encoder.
  EXPECT_FALSE(worker.submit(depthFrame(3)));
  control->release();
  first.join();
  second.join();
  EXPECT_EQ(stopped, 2);
  EXPECT_EQ(control->destructors, 1);
  EXPECT_FALSE(worker.latest());
  const auto stats = worker.snapshot();
  EXPECT_EQ(stats.received, 2);
  EXPECT_EQ(stats.encoded, 0);
  EXPECT_EQ(stats.shutdown_dropped, 2);
  EXPECT_FALSE(stats.processing);
  EXPECT_FALSE(stats.pending);
  EXPECT_EQ(stats.received, completedCount(stats));
  EXPECT_NO_THROW(worker.stop());
}

std::pair<uint32_t, uint32_t> jpegDimensions(const std::vector<uint8_t>& bytes) {
  if (bytes.size() < 4 || bytes[0] != 0xff || bytes[1] != 0xd8)
    throw std::runtime_error("missing JPEG SOI");
  std::size_t offset = 2;
  while (offset + 3 < bytes.size()) {
    if (bytes[offset++] != 0xff) throw std::runtime_error("invalid JPEG marker");
    while (offset < bytes.size() && bytes[offset] == 0xff) ++offset;
    if (offset >= bytes.size()) break;
    const auto marker = bytes[offset++];
    if (marker == 0xda || marker == 0xd9) break;
    if (offset + 2 > bytes.size()) break;
    const auto length = (static_cast<std::size_t>(bytes[offset]) << 8) | bytes[offset + 1];
    if (length < 2 || length > bytes.size() - offset) break;
    if (marker == 0xc0 && length >= 8) {
      return {(static_cast<uint32_t>(bytes[offset + 5]) << 8) | bytes[offset + 6],
              (static_cast<uint32_t>(bytes[offset + 3]) << 8) | bytes[offset + 4]};
    }
    offset += length;
  }
  throw std::runtime_error("JPEG contains no baseline SOF dimensions");
}

TEST(DepthVideoWorker, DefaultFactoryProducesReal160By120JpegFromDepthInput) {
  DepthVideoWorker worker;
  ASSERT_TRUE(worker.submit(depthFrame(900000000, 160, 120)));
  ASSERT_TRUE(eventually([&] {
    const auto stats = worker.snapshot();
    return stats.encoded == 1 || stats.encoding_errors != 0;
  }));
  ASSERT_EQ(worker.snapshot().encoding_errors, 0) << worker.snapshot().last_error;
  const auto output = worker.latest();
  ASSERT_TRUE(output);
  ASSERT_TRUE(output->jpeg);
  const std::pair<uint32_t, uint32_t> expected{160, 120};
  EXPECT_EQ(jpegDimensions(*output->jpeg), expected);
  EXPECT_GT(output->pts_ns, 0);
  EXPECT_EQ(output->source_stamp_ns, 900000000);
  EXPECT_GE(output->encoded_at, output->received_at);
  worker.stop();
  EXPECT_EQ(jpegDimensions(*output->jpeg), expected);
}

}  // namespace
