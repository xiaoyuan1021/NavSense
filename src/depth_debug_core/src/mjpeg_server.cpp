#include "depth_debug_core/mjpeg_server.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <thread>
#include <utility>

#include <arpa/inet.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <unistd.h>

namespace depth_debug_core {
namespace {
using Clock = std::chrono::steady_clock;
constexpr std::size_t kRequestLimit = 4096;
constexpr const char* kBoundary = "navsense-frame";

class Fd {
 public:
  explicit Fd(int value = -1) : value_(value) {}
  ~Fd() { if (value_ >= 0) ::close(value_); }
  Fd(const Fd&) = delete;
  Fd& operator=(const Fd&) = delete;
  Fd(Fd&& other) noexcept : value_(std::exchange(other.value_, -1)) {}
  Fd& operator=(Fd&& other) noexcept {
    if (this != &other) {
      if (value_ >= 0) ::close(value_);
      value_ = std::exchange(other.value_, -1);
    }
    return *this;
  }
  int get() const { return value_; }
 private:
  int value_;
};

[[noreturn]] void socketError(const char* action) {
  throw std::runtime_error(std::string(action) + ": " + std::strerror(errno));
}

const char* page() {
  return R"HTML(<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>NavSense 深度调试</title>
<style>body{margin:0;background:#111827;color:#e5e7eb;font:16px system-ui,sans-serif}main{max-width:880px;margin:32px auto;padding:0 20px}h1{font-size:24px}p{line-height:1.6;color:#cbd5e1}.view{position:relative;min-height:260px;background:#030712;display:grid;place-items:center;border-radius:12px;overflow:hidden}img{width:100%;image-rendering:pixelated}#notice{position:absolute;inset:0;background:#111827e8;display:grid;place-items:center;padding:24px;text-align:center;white-space:pre-line}#notice.hidden{display:none}.scale{height:18px;background:linear-gradient(to right,red,yellow,lime,cyan,blue);border-radius:6px;margin-top:18px}.labels{display:flex;justify-content:space-between;font-variant-numeric:tabular-nums}.invalid{display:inline-block;background:#f0f;width:16px;height:16px;margin-right:8px}pre{white-space:pre-wrap;line-height:1.6;background:#1f2937;padding:16px;border-radius:8px}</style>
<main><h1>NavSense · 深度调试</h1><p>伪彩仅用于观察距离分布；无效深度显示为紫红色。</p>
<div class="view"><img id="video" alt="深度伪彩图"><div id="notice">正在连接，等待有效图像…</div></div>
<div class="scale" aria-label="距离色标：近红远蓝"></div><div class="labels"><span id="near">0.1 m（近）</span><span id="far">4.5 m（远）</span></div>
<p><span class="invalid"></span>无效深度 · 显示原始深度全幅，三维 ROI 未投影</p><pre id="status">等待状态…</pre><pre id="obstacles">等待障碍物状态…</pre></main>
<script>'use strict';const image=document.getElementById('video'),notice=document.getElementById('notice'),details=document.getElementById('status');let imageReady=false,retry=null,lastStatus=null;
function render(){const live=lastStatus&&lastStatus.state==='live'&&imageReady;notice.classList.toggle('hidden',Boolean(live));if(!live)notice.textContent=!lastStatus?'服务不可用或连接已断开，当前画面不可视为实时图像':lastStatus.state==='live'?'等待视频连接…':'图像不可用或已过期\n状态：'+String(lastStatus.state);}
image.onload=()=>{imageReady=true;render();};image.onerror=()=>{imageReady=false;render();if(!retry)retry=setTimeout(()=>{retry=null;image.src='/stream.mjpg';},1500);};image.src='/stream.mjpg';
async function update(){const controller=new AbortController();const timer=setTimeout(()=>controller.abort(),1500);try{const response=await fetch('/status.json',{cache:'no-store',signal:controller.signal});if(!response.ok)throw new Error('status unavailable');const s=await response.json();lastStatus=s;details.textContent='状态：'+String(s.state)+'\n帧序号：'+String(s.sequence)+'\n源时间戳 (ns)：'+String(s.source_stamp_ns)+'\n输入年龄 (ms)：'+String(s.source_age_ms)+'\n输出年龄 (ms)：'+String(s.output_age_ms)+'\n平均接收 / 平均编码 FPS：'+String(s.rx_fps)+' / '+String(s.encoded_fps);if(Number.isFinite(s.min_depth_m)&&Number.isFinite(s.max_depth_m)){document.getElementById('near').textContent=s.min_depth_m+' m（近）';document.getElementById('far').textContent=s.max_depth_m+' m（远）';}const o=s.obstacles;document.getElementById('obstacles').textContent=o&&o.available?'障碍物：'+(o.synchronized===true?'与当前图像同步':'未同步')+'\n数量：'+String(o.count)+'\n最近水平距离 (m)：'+(o.nearest_horizontal_m===null?'无':String(o.nearest_horizontal_m))+'\n结果时间戳 (ns)：'+String(o.stamp_ns)+'\n结果年龄 / 图像时间差 (ms)：'+String(o.age_ms)+' / '+String(o.image_delta_ms):'暂无有效障碍物状态';render();}catch(e){lastStatus=null;details.textContent='服务繁忙或无法取得状态。恢复前请勿将旧画面视为实时数据。';document.getElementById('obstacles').textContent='障碍物状态不可用';render();}finally{clearTimeout(timer);setTimeout(update,500);}}update();</script></html>)HTML";
}

std::string response(int code, const char* reason, const char* type, const std::string& body) {
  return "HTTP/1.1 " + std::to_string(code) + " " + reason + "\r\nContent-Type: " + type +
      "\r\nCache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\n" +
      (code == 405 ? "Allow: GET\r\n" : "") + "Connection: close\r\nContent-Length: " +
      std::to_string(body.size()) + "\r\n\r\n" + body;
}

std::string lowercase(std::string text) {
  for (char& c : text) if (c >= 'A' && c <= 'Z') c = static_cast<char>(c + ('a' - 'A'));
  return text;
}
std::string trim(std::string text) {
  const auto begin = text.find_first_not_of(" \t");
  if (begin == std::string::npos) return {};
  return text.substr(begin, text.find_last_not_of(" \t") - begin + 1);
}
}  // namespace

class MjpegServer::Impl {
 public:
  Impl(const MjpegServerOptions& options, FrameProvider frames, StatusProvider status)
      : options_(options), frames_(std::move(frames)), status_(std::move(status)) {
    if (!frames_ || !status_ || options.max_clients < 1 || options.max_clients > 64 ||
        options.max_jpeg_bytes < 1 || options.max_jpeg_bytes > 64 * 1024 * 1024 ||
        options.max_status_bytes < 1 || options.max_status_bytes > 1024 * 1024 ||
        options.request_timeout.count() <= 0 || options.request_timeout > std::chrono::seconds(30) ||
        options.send_timeout.count() <= 0 || options.send_timeout > std::chrono::seconds(30)) {
      throw std::invalid_argument("HTTP providers/budgets/timeouts are invalid");
    }
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(options.port);
    if (inet_pton(AF_INET, options.bind_address.c_str(), &address.sin_addr) != 1) {
      throw std::invalid_argument("HTTP bind_address must be an IPv4 literal");
    }
    listener_ = Fd(socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0));
    if (listener_.get() < 0) socketError("create HTTP socket");
    const int yes = 1;
    if (setsockopt(listener_.get(), SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes)) < 0) socketError("set reuse address");
    if (bind(listener_.get(), reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0) socketError("bind HTTP socket");
    if (listen(listener_.get(), static_cast<int>(options.max_clients)) < 0) socketError("listen HTTP socket");
    socklen_t size = sizeof(address);
    if (getsockname(listener_.get(), reinterpret_cast<sockaddr*>(&address), &size) < 0) socketError("read HTTP port");
    port_ = ntohs(address.sin_port);
    wake_ = Fd(eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC));
    if (wake_.get() < 0) socketError("create HTTP wake event");
    running_ = true;
    worker_ = std::thread([this] { run(); });
  }

  ~Impl() { stop(); }
  uint16_t port() const noexcept { return port_; }
  HttpServerStats stats() const noexcept {
    return {accepted_, rejected_, active_, frames_sent_, request_timeouts_, send_timeouts_, provider_errors_, server_errors_, running_};
  }
  void stop() noexcept {
    stopping_ = true;
    const uint64_t value = 1;
    if (wake_.get() >= 0) {
      const auto notified = write(wake_.get(), &value, sizeof(value));
      (void)notified;  // poll also has a 50 ms timeout if notification is interrupted.
    }
    if (worker_.joinable()) worker_.join();
    listener_ = Fd();
    wake_ = Fd();
  }

 private:
  enum class Stage { Request, Reply, Stream };
  struct Client {
    explicit Client(Fd socket) : fd(std::move(socket)), deadline(Clock::now()) {}
    Fd fd;
    Stage stage{Stage::Request};
    std::string request;
    std::string header;
    std::size_t header_offset{0}, jpeg_offset{0}, tail_offset{0};
    std::shared_ptr<const HttpFrame> frame;
    uint64_t last_sequence{0};
    bool has_sequence{false};
    Clock::time_point deadline;
    bool pending() const { return header_offset < header.size() || frame; }
  };

  void reply(Client& client, int code, const char* reason, const char* body) {
    client.stage = Stage::Reply;
    client.header = response(code, reason, "text/plain; charset=utf-8", body);
    client.header_offset = 0;
    client.deadline = Clock::now() + options_.send_timeout;
  }

  void parse(Client& client, std::size_t end) {
    const auto line_end = client.request.find("\r\n");
    const std::string first = client.request.substr(0, line_end);
    const auto one = first.find(' '), two = one == std::string::npos ? one : first.find(' ', one + 1);
    if (one == std::string::npos || two == std::string::npos ||
        (first.substr(two + 1) != "HTTP/1.1" && first.substr(two + 1) != "HTTP/1.0")) {
      reply(client, 400, "Bad Request", "Malformed request\n"); return;
    }
    if (first.substr(0, one) != "GET") {
      reply(client, 405, "Method Not Allowed", "Only GET is supported\n"); return;
    }
    for (std::size_t at = line_end + 2; at < end;) {
      const auto next = client.request.find("\r\n", at);
      const auto line = client.request.substr(at, next - at);
      const auto colon = line.find(':');
      if (colon == std::string::npos || colon == 0 || line.front() == ' ' || line.front() == '\t') {
        reply(client, 400, "Bad Request", "Malformed header\n"); return;
      }
      const auto name = lowercase(line.substr(0, colon));
      const auto value = trim(line.substr(colon + 1));
      if (name == "transfer-encoding" || (name == "content-length" && value != "0")) {
        reply(client, 400, "Bad Request", "Request body is not supported\n"); return;
      }
      at = next + 2;
    }
    const auto path = first.substr(one + 1, two - one - 1);
    if (path == "/stream.mjpg") {
      client.stage = Stage::Stream;
      client.header = "HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=" +
          std::string(kBoundary) + "\r\nCache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\nConnection: close\r\n\r\n";
    } else if (path == "/status.json") {
      try {
        const std::string body = status_();
        if (body.size() > options_.max_status_bytes) throw std::length_error("status size exceeds budget");
        client.stage = Stage::Reply;
        client.header = response(200, "OK", "application/json; charset=utf-8", body);
      } catch (...) {
        ++provider_errors_;
        reply(client, 503, "Service Unavailable", "Status unavailable\n");
      }
    } else if (path == "/") {
      client.stage = Stage::Reply;
      client.header = response(200, "OK", "text/html; charset=utf-8", page());
    } else {
      reply(client, 404, "Not Found", "Not found\n");
    }
    client.request.clear();
    client.header_offset = 0;
    client.deadline = Clock::now() + options_.send_timeout;
  }

  bool readRequest(Client& client) {
    char buffer[1024];
    // At most five small reads per iteration. Even a malicious sender cannot
    // monopolize the worker or grow the request beyond this fixed budget.
    for (int count = 0; count < 5; ++count) {
      const auto received = recv(client.fd.get(), buffer, sizeof(buffer), 0);
      if (received == 0) return false;
      if (received < 0) return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR;
      if (client.request.size() + static_cast<std::size_t>(received) > kRequestLimit) {
        reply(client, 431, "Request Header Fields Too Large", "Request exceeds 4096 bytes\n"); return true;
      }
      client.request.append(buffer, static_cast<std::size_t>(received));
      const auto end = client.request.find("\r\n\r\n");
      if (end != std::string::npos) { parse(client, end); return true; }
    }
    return true;
  }

  bool prepareFrame(Client& client) {
    if (client.stage != Stage::Stream || client.pending()) return true;
    std::shared_ptr<const HttpFrame> frame;
    try { frame = frames_(); } catch (...) { ++provider_errors_; return false; }
    if (!frame) return true;
    if (!frame->jpeg || frame->jpeg->empty() || frame->jpeg->size() > options_.max_jpeg_bytes) {
      ++provider_errors_; return false;
    }
    if (client.has_sequence && frame->sequence == client.last_sequence) return true;
    client.header = "--" + std::string(kBoundary) + "\r\nContent-Type: image/jpeg\r\nContent-Length: " +
        std::to_string(frame->jpeg->size()) + "\r\nX-Sequence: " + std::to_string(frame->sequence) + "\r\n\r\n";
    client.header_offset = client.jpeg_offset = client.tail_offset = 0;
    client.frame = std::move(frame);
    client.deadline = Clock::now() + options_.send_timeout;
    return true;
  }

  bool writePending(Client& client) {
    std::size_t budget = 64 * 1024;
    while (budget > 0 && client.pending()) {
      const uint8_t* bytes = nullptr;
      std::size_t size = 0;
      std::size_t* offset = nullptr;
      if (client.header_offset < client.header.size()) {
        bytes = reinterpret_cast<const uint8_t*>(client.header.data());
        size = client.header.size(); offset = &client.header_offset;
      } else if (client.frame && client.jpeg_offset < client.frame->jpeg->size()) {
        bytes = client.frame->jpeg->data(); size = client.frame->jpeg->size(); offset = &client.jpeg_offset;
      } else if (client.frame && client.tail_offset < 2) {
        bytes = reinterpret_cast<const uint8_t*>("\r\n"); size = 2; offset = &client.tail_offset;
      } else {
        client.last_sequence = client.frame->sequence;
        client.has_sequence = true;
        client.frame.reset();
        ++frames_sent_;
        continue;
      }
      const auto sent = send(client.fd.get(), bytes + *offset, std::min(budget, size - *offset), MSG_NOSIGNAL);
      if (sent < 0) return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR;
      if (sent == 0) return false;
      *offset += static_cast<std::size_t>(sent);
      budget -= static_cast<std::size_t>(sent);
    }
    return client.stage != Stage::Reply || client.pending();
  }

  void acceptClients(std::vector<Client>& clients) {
    for (int count = 0; count < 8; ++count) {
      Fd fd(accept4(listener_.get(), nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC));
      if (fd.get() < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) return;
        socketError("accept HTTP client");
      }
      if (clients.size() >= options_.max_clients) {
        ++rejected_;
        constexpr char busy[] = "HTTP/1.1 503 Service Unavailable\r\nCache-Control: no-store\r\nConnection: close\r\nContent-Length: 0\r\n\r\n";
        (void)send(fd.get(), busy, sizeof(busy) - 1, MSG_NOSIGNAL);
        continue;
      }
      const int buffer_bytes = 64 * 1024;
      if (setsockopt(fd.get(), SOL_SOCKET, SO_SNDBUF, &buffer_bytes, sizeof(buffer_bytes)) < 0) socketError("bound client send buffer");
      Client client(std::move(fd));
      client.deadline = Clock::now() + options_.request_timeout;
      clients.push_back(std::move(client));
      ++accepted_;
      active_ = clients.size();
    }
  }

  void run() noexcept {
    try {
      std::vector<Client> clients;
      clients.reserve(options_.max_clients);
      while (!stopping_) {
        for (std::size_t i = clients.size(); i-- > 0;) {
          auto& client = clients[i];
          bool remove = false;
          if (client.stage == Stage::Request && Clock::now() >= client.deadline) {
            ++request_timeouts_; remove = true;
          } else if (client.pending() && Clock::now() >= client.deadline) {
            ++send_timeouts_; remove = true;
          } else if (!prepareFrame(client)) remove = true;
          if (remove) clients.erase(clients.begin() + static_cast<std::ptrdiff_t>(i));
        }
        active_ = clients.size();
        std::vector<pollfd> events{{listener_.get(), POLLIN, 0}, {wake_.get(), POLLIN, 0}};
        for (const auto& client : clients) {
          short interests = client.stage == Stage::Reply ? 0 : POLLIN;
          if (client.pending()) interests |= POLLOUT;
          events.push_back({client.fd.get(), interests, 0});
        }
        const int result = poll(events.data(), static_cast<nfds_t>(events.size()), 50);
        if (result < 0) { if (errno == EINTR) continue; socketError("poll HTTP clients"); }
        if (stopping_) break;
        for (std::size_t i = clients.size(); i-- > 0;) {
          auto& client = clients[i];
          const short ready = events[i + 2].revents;
          bool alive = !(ready & (POLLERR | POLLNVAL | POLLHUP));
          if (alive && (ready & POLLIN)) {
            if (client.stage == Stage::Request) alive = readRequest(client);
            else { char extra; const auto n = recv(client.fd.get(), &extra, 1, 0); alive = n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR); }
          }
          if (alive && (ready & POLLOUT)) alive = writePending(client);
          if (!alive) clients.erase(clients.begin() + static_cast<std::ptrdiff_t>(i));
        }
        active_ = clients.size();
        if (events[0].revents & POLLIN) acceptClients(clients);
      }
    } catch (...) { ++server_errors_; }
    active_ = 0;
    running_ = false;
  }

  MjpegServerOptions options_;
  FrameProvider frames_;
  StatusProvider status_;
  Fd listener_, wake_;
  uint16_t port_{0};
  std::thread worker_;
  std::atomic<bool> stopping_{false}, running_{false};
  std::atomic<uint64_t> accepted_{0}, rejected_{0}, active_{0}, frames_sent_{0},
      request_timeouts_{0}, send_timeouts_{0}, provider_errors_{0}, server_errors_{0};
};

MjpegServer::MjpegServer(const MjpegServerOptions& options, FrameProvider frames, StatusProvider status)
    : impl_(std::make_unique<Impl>(options, std::move(frames), std::move(status))) {}
MjpegServer::~MjpegServer() = default;
uint16_t MjpegServer::port() const noexcept { return impl_->port(); }
HttpServerStats MjpegServer::stats() const noexcept { return impl_->stats(); }
void MjpegServer::stop() noexcept { impl_->stop(); }

}  // namespace depth_debug_core
