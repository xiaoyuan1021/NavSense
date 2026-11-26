#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace depth_debug_core {

struct HttpFrame {
  uint64_t sequence{0};
  std::shared_ptr<const std::vector<uint8_t>> jpeg;
};

struct MjpegServerOptions {
  std::string bind_address{"127.0.0.1"};  // IPv4 literal; no DNS lookup.
  uint16_t port{8080};                    // Zero chooses an available port.
  std::size_t max_clients{4};             // 1..64, including partial requests.
  std::size_t max_jpeg_bytes{4 * 1024 * 1024};
  std::size_t max_status_bytes{16 * 1024};
  std::chrono::milliseconds request_timeout{2000};
  std::chrono::milliseconds send_timeout{2000};
};

struct HttpServerStats {
  uint64_t accepted_clients{0};
  uint64_t rejected_clients{0};
  uint64_t active_clients{0};
  uint64_t frames_sent{0};
  uint64_t request_timeouts{0};
  uint64_t send_timeouts{0};
  uint64_t provider_errors{0};
  uint64_t server_errors{0};
  bool running{false};
};

// Linux-only HTTP/1.x debug server. Construction binds and starts one poll
// thread. Providers execute on that thread: they must be fast, thread-safe,
// non-blocking and must not call stop(). Returned JPEG storage is immutable.
// max_clients bounds both connected clients and retained frame references;
// there is no per-client frame queue. A frame send has an absolute deadline.
class MjpegServer {
 public:
  using FrameProvider = std::function<std::shared_ptr<const HttpFrame>()>;
  using StatusProvider = std::function<std::string()>;
  MjpegServer(const MjpegServerOptions& options, FrameProvider frames, StatusProvider status);
  ~MjpegServer();
  MjpegServer(const MjpegServer&) = delete;
  MjpegServer& operator=(const MjpegServer&) = delete;
  uint16_t port() const noexcept;
  HttpServerStats stats() const noexcept;
  // Idempotent. Call from the owning thread after providers' owners are ready
  // to shut down; joins before their storage can be destroyed. No detached work.
  void stop() noexcept;
 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace depth_debug_core
