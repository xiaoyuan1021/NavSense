#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <utility>

namespace depth_debug_core {

struct LatestFrameStats {
  uint64_t accepted{0};
  uint64_t taken{0};
  uint64_t overwritten{0};
  uint64_t discarded_on_close{0};
  bool pending{false};
  bool closed{false};
};

// Single pending slot; consumers keep immutable shared ownership after take.
// Producers must not mutate a published object through another alias.
// Call close(), then join all users before destroying this buffer.
template <typename T>
class LatestFrameBuffer {
 public:
  using Frame = std::shared_ptr<const T>;
  // Keep wait_for duration conversion and deadline addition well within range.
  static constexpr std::chrono::milliseconds kMaxWait{86'400'000};  // 24 hours.

  LatestFrameBuffer() = default;
  LatestFrameBuffer(const LatestFrameBuffer&) = delete;
  LatestFrameBuffer& operator=(const LatestFrameBuffer&) = delete;

  // Returns false after close; rejected publications do not change counters.
  // A null frame is always an argument error. Does not wait for a consumer.
  bool publish(Frame frame) {
    if (!frame) throw std::invalid_argument("cannot publish a null frame");
    Frame replaced;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (stats_.closed) return false;
      ++stats_.accepted;
      if (pending_) ++stats_.overwritten;
      replaced = std::move(pending_);
      pending_ = std::move(frame);
      stats_.pending = true;
    }
    ready_.notify_one();
    // Release old ownership outside the lock: a destructor may do real work.
    return true;
  }

  // Null means timeout or closed; stats().closed distinguishes these states.
  // Zero timeout polls; waits above kMaxWait (24 hours) are rejected.
  // A successful take empties the single pending slot.
  Frame takeFor(std::chrono::milliseconds timeout) {
    if (timeout.count() < 0 || timeout > kMaxWait) {
      throw std::invalid_argument("timeout must be between 0 milliseconds and 24 hours");
    }
    std::unique_lock<std::mutex> lock(mutex_);
    ready_.wait_for(lock, timeout, [this] { return pending_ || stats_.closed; });
    if (!pending_) return {};
    Frame result = std::move(pending_);
    ++stats_.taken;
    stats_.pending = false;
    return result;
  }

  // Idempotent. Drops pending work and wakes every waiter; no reopen operation.
  void close() {
    Frame discarded;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (pending_) ++stats_.discarded_on_close;
      discarded = std::move(pending_);
      stats_.pending = false;
      stats_.closed = true;
    }
    ready_.notify_all();
  }

  LatestFrameStats stats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stats_;
  }

 private:
  mutable std::mutex mutex_;
  std::condition_variable ready_;
  Frame pending_;
  LatestFrameStats stats_;
};

}  // namespace depth_debug_core
