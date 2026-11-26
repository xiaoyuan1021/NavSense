#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "depth_debug_core/mjpeg_server.hpp"

namespace {
using depth_debug_core::HttpFrame;
using depth_debug_core::MjpegServer;
using depth_debug_core::MjpegServerOptions;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

class Socket {
 public:
  explicit Socket(int descriptor) : fd_(descriptor) {
    if (fd_ < 0) throw std::runtime_error("socket allocation failed");
  }
  ~Socket() { if (fd_ >= 0) ::close(fd_); }
  Socket(const Socket&) = delete;
  Socket& operator=(const Socket&) = delete;
  Socket(Socket&& other) noexcept : fd_(std::exchange(other.fd_, -1)) {}
  int get() const { return fd_; }
 private:
  int fd_;
};

bool ready(int fd, short events, Clock::time_point deadline) {
  for (;;) {
    auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now());
    if (left.count() <= 0) return false;
    pollfd descriptor{fd, events, 0};
    const int count = ::poll(&descriptor, 1, static_cast<int>(left.count()));
    if (count > 0) return (descriptor.revents & (events | POLLHUP | POLLERR)) != 0;
    if (count < 0 && errno == EINTR) continue;
    return false;
  }
}

Socket connectTo(uint16_t port, int receive_buffer = 0) {
  Socket socket(::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0));
  if (receive_buffer != 0 &&
      ::setsockopt(socket.get(), SOL_SOCKET, SO_RCVBUF, &receive_buffer, sizeof(receive_buffer)) != 0) {
    throw std::runtime_error("setting client receive buffer failed");
  }
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(port);
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (::connect(socket.get(), reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) {
    if (errno != EINPROGRESS || !ready(socket.get(), POLLOUT, Clock::now() + 3s)) {
      throw std::runtime_error("connection to test server failed");
    }
    int error = 0;
    socklen_t size = sizeof(error);
    if (::getsockopt(socket.get(), SOL_SOCKET, SO_ERROR, &error, &size) != 0 || error != 0) {
      throw std::runtime_error("test connection was refused");
    }
  }
  return socket;
}

void sendAll(int fd, const std::string& text) {
  const auto deadline = Clock::now() + 3s;
  std::size_t offset = 0;
  while (offset < text.size()) {
    const auto count = ::send(fd, text.data() + offset, text.size() - offset, MSG_NOSIGNAL);
    if (count > 0) {
      offset += static_cast<std::size_t>(count);
    } else if (count < 0 && errno == EINTR) {
      continue;
    } else if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK) && ready(fd, POLLOUT, deadline)) {
      continue;
    } else {
      throw std::runtime_error("sending test request failed or timed out");
    }
  }
}

class Reader {
 public:
  explicit Reader(int fd) : fd_(fd) {}
  std::string through(const std::string& delimiter) {
    const auto deadline = Clock::now() + 3s;
    for (;;) {
      const auto at = pending_.find(delimiter);
      if (at != std::string::npos) {
        auto result = pending_.substr(0, at + delimiter.size());
        pending_.erase(0, result.size());
        return result;
      }
      if (pending_.size() > 32 * 1024 || !readMore(deadline)) {
        throw std::runtime_error("missing or oversized response header");
      }
    }
  }
  std::string exactly(std::size_t size) {
    const auto deadline = Clock::now() + 3s;
    while (pending_.size() < size) {
      if (!readMore(deadline)) throw std::runtime_error("truncated response body");
    }
    auto result = pending_.substr(0, size);
    pending_.erase(0, size);
    return result;
  }
  std::string toClose(std::size_t maximum = 64 * 1024) {
    const auto deadline = Clock::now() + 3s;
    while (readMore(deadline)) {
      if (pending_.size() > maximum) throw std::runtime_error("response exceeds test limit");
    }
    return std::exchange(pending_, {});
  }
 private:
  bool readMore(Clock::time_point deadline) {
    for (;;) {
      char bytes[8192];
      const auto count = ::recv(fd_, bytes, sizeof(bytes), 0);
      if (count > 0) {
        pending_.append(bytes, static_cast<std::size_t>(count));
        return true;
      }
      if (count == 0) return false;
      if (errno == EINTR) continue;
      if ((errno == EAGAIN || errno == EWOULDBLOCK) && ready(fd_, POLLIN, deadline)) continue;
      throw std::runtime_error("reading test response failed or timed out");
    }
  }
  int fd_;
  std::string pending_;
};

template <typename Predicate>
bool eventually(Predicate predicate, std::chrono::milliseconds timeout = 3s) {
  const auto deadline = Clock::now() + timeout;
  do {
    if (predicate()) return true;
    std::this_thread::sleep_for(10ms);
  } while (Clock::now() < deadline);
  return predicate();
}

MjpegServerOptions options() {
  MjpegServerOptions result;
  result.port = 0;
  return result;
}

std::shared_ptr<const HttpFrame> frame(uint64_t sequence, std::size_t size = 14) {
  auto bytes = std::make_shared<std::vector<uint8_t>>(size, 0x3f);
  if (size >= 6) {
    (*bytes)[0] = 0xff;
    (*bytes)[1] = 0xd8;
    (*bytes)[2] = 0;
    (*bytes)[3] = '\n';
    (*bytes)[size - 2] = 0xff;
    (*bytes)[size - 1] = 0xd9;
  }
  // These are transport fixtures, not JPEG decoding test images. The HTTP
  // layer must preserve binary bytes; actual codec tests use jpegdec separately.
  return std::make_shared<HttpFrame>(HttpFrame{sequence, bytes});
}

class LatestFrame {
 public:
  void set(std::shared_ptr<const HttpFrame> value) {
    std::lock_guard<std::mutex> lock(mutex_);
    frame_ = std::move(value);
  }
  std::shared_ptr<const HttpFrame> get() {
    std::lock_guard<std::mutex> lock(mutex_);
    return frame_;
  }
 private:
  std::mutex mutex_;
  std::shared_ptr<const HttpFrame> frame_;
};

std::string request(uint16_t port, const std::string& text) {
  auto socket = connectTo(port);
  sendAll(socket.get(), text);
  return Reader(socket.get()).toClose();
}

constexpr const char* kStreamRequest = "GET /stream.mjpg HTTP/1.1\r\nHost: localhost\r\n\r\n";
constexpr const char* kStatusRequest = "GET /status.json HTTP/1.1\r\nHost: localhost\r\n\r\n";

void expectPart(Reader& reader, const HttpFrame& expected) {
  const auto header = reader.through("\r\n\r\n");
  EXPECT_NE(header.find("--navsense-frame\r\n"), std::string::npos);
  EXPECT_NE(header.find("Content-Type: image/jpeg\r\n"), std::string::npos);
  EXPECT_NE(header.find("Content-Length: " + std::to_string(expected.jpeg->size()) + "\r\n"), std::string::npos);
  EXPECT_NE(header.find("X-Sequence: " + std::to_string(expected.sequence) + "\r\n"), std::string::npos);
  const auto payload = reader.exactly(expected.jpeg->size());
  EXPECT_EQ(payload, std::string(expected.jpeg->begin(), expected.jpeg->end()));
  EXPECT_EQ(reader.exactly(2), "\r\n");
}

TEST(MjpegServer, ServesPageAndFreshStatusWithoutAnyImage) {
  MjpegServer server(options(), [] { return std::shared_ptr<const HttpFrame>{}; },
                     [] { return R"({"state":"waiting","sequence":0})"; });
  EXPECT_NE(server.port(), 0);
  const auto page = request(server.port(), "GET / HTTP/1.1\r\nHost: localhost\r\n\r\n");
  EXPECT_NE(page.find("200 OK"), std::string::npos);
  EXPECT_NE(page.find("/stream.mjpg"), std::string::npos);
  EXPECT_NE(page.find("/status.json"), std::string::npos);
  EXPECT_NE(page.find("textContent"), std::string::npos);
  const auto status = request(server.port(), kStatusRequest);
  EXPECT_NE(status.find("200 OK"), std::string::npos);
  EXPECT_NE(status.find("Cache-Control: no-store"), std::string::npos);
  EXPECT_NE(status.find(R"({"state":"waiting","sequence":0})"), std::string::npos);
}

TEST(MjpegServer, MultipartPreservesBinaryPayloadAndPicksLatestFrameOnNextSend) {
  LatestFrame source;
  const auto first = frame(1);
  source.set(first);
  MjpegServer server(options(), [&] { return source.get(); }, [] { return "{}"; });
  auto socket = connectTo(server.port());
  sendAll(socket.get(), kStreamRequest);
  Reader reader(socket.get());
  const auto header = reader.through("\r\n\r\n");
  ASSERT_NE(header.find("multipart/x-mixed-replace; boundary=navsense-frame"), std::string::npos);
  expectPart(reader, *first);
  const auto latest = frame(1000, 29);
  source.set(latest);
  expectPart(reader, *latest);
  EXPECT_TRUE(eventually([&] { return server.stats().frames_sent == 2; }));
}

TEST(MjpegServer, TwoStreamClientsReceiveTheSameLatestFrameIndependently) {
  const auto latest = frame(8);
  MjpegServer server(options(), [=] { return latest; }, [] { return "{}"; });
  auto first = connectTo(server.port());
  auto second = connectTo(server.port());
  sendAll(first.get(), kStreamRequest);
  sendAll(second.get(), kStreamRequest);
  Reader first_reader(first.get()), second_reader(second.get());
  (void)first_reader.through("\r\n\r\n");
  (void)second_reader.through("\r\n\r\n");
  expectPart(first_reader, *latest);
  expectPart(second_reader, *latest);
  EXPECT_TRUE(eventually([&] { return server.stats().frames_sent == 2; }));
}

TEST(MjpegServer, RejectsUnknownPathMethodMalformedAndOversizedRequests) {
  MjpegServer server(options(), [] { return std::shared_ptr<const HttpFrame>{}; }, [] { return "{}"; });
  EXPECT_NE(request(server.port(), "GET /missing HTTP/1.1\r\n\r\n").find("404"), std::string::npos);
  EXPECT_NE(request(server.port(), "POST /status.json HTTP/1.1\r\nContent-Length: 0\r\n\r\n").find("405"), std::string::npos);
  EXPECT_NE(request(server.port(), "this is not HTTP\r\n\r\n").find("400"), std::string::npos);
  const auto too_large = request(server.port(), "GET / HTTP/1.1\r\nX-Large: " + std::string(4100, 'x') + "\r\n\r\n");
  EXPECT_NE(too_large.find("431"), std::string::npos);
}

TEST(MjpegServer, IncompleteHeaderTimesOutAndReleasesTheConnection) {
  auto config = options();
  config.request_timeout = 150ms;
  MjpegServer server(config, [] { return std::shared_ptr<const HttpFrame>{}; }, [] { return "{}"; });
  auto socket = connectTo(server.port());
  sendAll(socket.get(), "GET /status.json HTTP/1.1\r\n");
  ASSERT_TRUE(eventually([&] { return server.stats().request_timeouts == 1; }));
  EXPECT_TRUE(eventually([&] { return server.stats().active_clients == 0; }));
  const auto status = request(server.port(), kStatusRequest);
  EXPECT_NE(status.find("200 OK"), std::string::npos);
}

TEST(MjpegServer, ClientLimitIncludesPartialRequestsAndIsReleasedAfterDisconnect) {
  auto config = options();
  config.max_clients = 1;
  MjpegServer server(config, [] { return std::shared_ptr<const HttpFrame>{}; }, [] { return "{}"; });
  {
    auto occupied = connectTo(server.port());
    sendAll(occupied.get(), "GET / HTTP/1.1\r\n");
    ASSERT_TRUE(eventually([&] { return server.stats().active_clients == 1; }));
    // The limit is enforced at accept(), before HTTP parsing. Read the small
    // rejection directly rather than racing a request against the close.
    auto excess = connectTo(server.port());
    const auto denied = Reader(excess.get()).through("\r\n\r\n");
    EXPECT_NE(denied.find("503"), std::string::npos);
    EXPECT_EQ(server.stats().rejected_clients, 1);
    EXPECT_EQ(server.stats().active_clients, 1);
  }
  ASSERT_TRUE(eventually([&] { return server.stats().active_clients == 0; }));
  EXPECT_NE(request(server.port(), kStatusRequest).find("200 OK"), std::string::npos);
}

TEST(MjpegServer, SlowStreamClientTimesOutWithoutBlockingStatusClient) {
  auto config = options();
  config.send_timeout = 250ms;
  const auto large = frame(1, config.max_jpeg_bytes);
  MjpegServer server(config, [=] { return large; }, [] { return R"({"state":"streaming"})"; });
  auto slow = connectTo(server.port(), 1024);
  sendAll(slow.get(), kStreamRequest);
  ASSERT_TRUE(eventually([&] { return server.stats().active_clients == 1; }));
  // The stream peer deliberately never reads. Its small TCP window prevents
  // a 4 MiB part from fitting in the OS buffers; another client must progress.
  const auto status = request(server.port(), kStatusRequest);
  EXPECT_NE(status.find("200 OK"), std::string::npos);
  EXPECT_NE(status.find(R"({"state":"streaming"})"), std::string::npos);
  ASSERT_TRUE(eventually([&] { return server.stats().send_timeouts == 1; }));
  EXPECT_TRUE(eventually([&] { return server.stats().active_clients == 0; }));
}

TEST(MjpegServer, StopIsIdempotentAndClosesIdleStreamingClients) {
  MjpegServer server(options(), [] { return std::shared_ptr<const HttpFrame>{}; }, [] { return "{}"; });
  auto socket = connectTo(server.port());
  sendAll(socket.get(), kStreamRequest);
  Reader reader(socket.get());
  EXPECT_NE(reader.through("\r\n\r\n").find("200 OK"), std::string::npos);
  const auto started = Clock::now();
  server.stop();
  server.stop();
  EXPECT_LT(Clock::now() - started, 1s);
  EXPECT_EQ(server.stats().active_clients, 0);
  EXPECT_FALSE(server.stats().running);
  EXPECT_EQ(server.stats().server_errors, 0);
  EXPECT_TRUE(reader.toClose().empty());
}

TEST(MjpegServer, ProviderFailuresAndBudgetsAreContainedPerConnection) {
  auto config = options();
  config.max_jpeg_bytes = 64;
  config.max_status_bytes = 32;
  const auto oversized = frame(4, 65);
  MjpegServer server(config, [=] { return oversized; }, [] { return std::string(33, 'x'); });
  const auto status = request(server.port(), kStatusRequest);
  EXPECT_NE(status.find("503"), std::string::npos);
  auto socket = connectTo(server.port());
  sendAll(socket.get(), kStreamRequest);
  const auto response = Reader(socket.get()).toClose();
  EXPECT_LT(response.size(), 1024);
  EXPECT_TRUE(eventually([&] { return server.stats().provider_errors >= 2; }));
  server.stop();

  MjpegServer throwing(options(), []() -> std::shared_ptr<const HttpFrame> {
    throw std::runtime_error("fixture provider error");
  }, []() -> std::string { throw std::runtime_error("fixture status error"); });
  EXPECT_NE(request(throwing.port(), kStatusRequest).find("503"), std::string::npos);
  auto stream = connectTo(throwing.port());
  sendAll(stream.get(), kStreamRequest);
  EXPECT_LT(Reader(stream.get()).toClose().size(), 1024);
  EXPECT_TRUE(eventually([&] { return throwing.stats().provider_errors >= 2; }));
}

TEST(MjpegServer, InvalidResourceBudgetsTimeoutsAddressesAndProvidersAreRejected) {
  const auto no_frames = [] { return std::shared_ptr<const HttpFrame>{}; };
  const auto status = [] { return "{}"; };
  const std::vector<std::function<void(MjpegServerOptions&)>> invalid{
      [](auto& value) { value.max_clients = 0; },
      [](auto& value) { value.max_clients = 65; },
      [](auto& value) { value.max_jpeg_bytes = 0; },
      [](auto& value) { value.max_jpeg_bytes = 64 * 1024 * 1024 + 1; },
      [](auto& value) { value.max_status_bytes = 0; },
      [](auto& value) { value.max_status_bytes = 1024 * 1024 + 1; },
      [](auto& value) { value.request_timeout = 0ms; },
      [](auto& value) { value.request_timeout = -1ms; },
      [](auto& value) { value.request_timeout = 30s + 1ms; },
      [](auto& value) { value.request_timeout = std::chrono::milliseconds::max(); },
      [](auto& value) { value.send_timeout = 0ms; },
      [](auto& value) { value.send_timeout = 30s + 1ms; },
      [](auto& value) { value.send_timeout = std::chrono::milliseconds::max(); },
      [](auto& value) { value.bind_address = "localhost"; },
      [](auto& value) { value.bind_address = "999.1.1.1"; },
  };
  for (std::size_t index = 0; index < invalid.size(); ++index) {
    SCOPED_TRACE(index);
    auto config = options();
    invalid[index](config);
    EXPECT_THROW((MjpegServer(config, no_frames, status)), std::invalid_argument);
  }
  EXPECT_THROW((MjpegServer(options(), MjpegServer::FrameProvider{}, status)), std::invalid_argument);
  EXPECT_THROW((MjpegServer(options(), no_frames, MjpegServer::StatusProvider{})), std::invalid_argument);
}

}  // namespace
