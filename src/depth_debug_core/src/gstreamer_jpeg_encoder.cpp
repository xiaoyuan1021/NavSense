#include "depth_debug_core/gstreamer_jpeg_encoder.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>

#include <gst/app/gstappsink.h>
#include <gst/app/gstappsrc.h>
#include <gst/gst.h>
#include <gst/video/video.h>

namespace depth_debug_core {
namespace {

struct ObjectUnref {
  template <typename T> void operator()(T* object) const noexcept {
    if (object) gst_object_unref(object);
  }
};
struct PipelineUnref {
  void operator()(GstElement* pipeline) const noexcept {
    if (pipeline) {
      gst_element_set_state(pipeline, GST_STATE_NULL);
      gst_object_unref(pipeline);
    }
  }
};
struct BufferUnref {
  void operator()(GstBuffer* buffer) const noexcept { if (buffer) gst_buffer_unref(buffer); }
};
struct SampleUnref {
  void operator()(GstSample* sample) const noexcept { if (sample) gst_sample_unref(sample); }
};
struct CapsUnref {
  void operator()(GstCaps* caps) const noexcept { if (caps) gst_caps_unref(caps); }
};
struct MessageUnref {
  void operator()(GstMessage* message) const noexcept { if (message) gst_message_unref(message); }
};
struct ErrorFree {
  void operator()(GError* error) const noexcept { if (error) g_error_free(error); }
};
struct StringFree {
  void operator()(gchar* value) const noexcept { g_free(value); }
};
using ElementPtr = std::unique_ptr<GstElement, ObjectUnref>;
using BufferPtr = std::unique_ptr<GstBuffer, BufferUnref>;
using SamplePtr = std::unique_ptr<GstSample, SampleUnref>;
using CapsPtr = std::unique_ptr<GstCaps, CapsUnref>;
using MessagePtr = std::unique_ptr<GstMessage, MessageUnref>;

class BufferMap {
 public:
  BufferMap(GstBuffer* buffer, GstMapFlags flags) : buffer_(buffer) {
    if (!gst_buffer_map(buffer_, &map_, flags)) {
      throw std::runtime_error("GStreamer could not map a video buffer");
    }
  }
  ~BufferMap() { gst_buffer_unmap(buffer_, &map_); }
  BufferMap(const BufferMap&) = delete;
  BufferMap& operator=(const BufferMap&) = delete;
  uint8_t* data() const { return map_.data; }
  std::size_t size() const { return map_.size; }
 private:
  GstBuffer* buffer_;
  GstMapInfo map_{};
};

void initializeGstreamer() {
  static std::once_flag initialized;
  std::call_once(initialized, [] {
    GError* raw_error = nullptr;
    const bool success = gst_init_check(nullptr, nullptr, &raw_error);
    const std::unique_ptr<GError, ErrorFree> error(raw_error);
    if (!success) {
      throw std::runtime_error(std::string("GStreamer initialization failed: ") +
                               (error ? error->message : "unknown error"));
    }
  });
  // Do not gst_deinit here: other components may share the process runtime.
}

ElementPtr makeElement(const char* factory, const char* name) {
  ElementPtr element(gst_element_factory_make(factory, name));
  if (!element) throw std::runtime_error(std::string("GStreamer element unavailable: ") + factory);
  return element;
}

}  // namespace

class GstreamerJpegEncoder::Impl {
 public:
  Impl(uint32_t width, uint32_t height, const JpegEncoderOptions& options)
      : width_(width), height_(height), options_(options) {
    if (width == 0 || height == 0 ||
        width > static_cast<uint32_t>(std::numeric_limits<gint>::max()) ||
        height > static_cast<uint32_t>(std::numeric_limits<gint>::max())) {
      throw std::invalid_argument("JPEG dimensions must be positive and fit GStreamer integers");
    }
    if (options.quality < 1 || options.quality > 100 || options.max_input_bytes == 0 ||
        options.max_jpeg_bytes == 0 || options.pull_timeout.count() <= 0 ||
        options.pull_timeout > std::chrono::seconds(30)) {
      throw std::invalid_argument("JPEG options require quality 1..100, positive budgets and timeout in (0, 30s]");
    }
    if (width > options.max_input_bytes / 3) {
      throw std::length_error("BGR row exceeds max_input_bytes");
    }
    row_bytes_ = static_cast<std::size_t>(width) * 3;
    if (height > options.max_input_bytes / row_bytes_) {
      throw std::length_error("BGR dimensions exceed max_input_bytes");
    }
    initializeGstreamer();
    gst_video_info_init(&video_info_);
    if (!gst_video_info_set_format(&video_info_, GST_VIDEO_FORMAT_BGR, width, height)) {
      throw std::length_error("GStreamer cannot represent this BGR frame layout");
    }
    const auto stride = GST_VIDEO_INFO_PLANE_STRIDE(&video_info_, 0);
    const auto offset = GST_VIDEO_INFO_PLANE_OFFSET(&video_info_, 0);
    if (stride <= 0 || static_cast<std::size_t>(stride) < row_bytes_ ||
        video_info_.size > options.max_input_bytes || offset > video_info_.size ||
        static_cast<std::size_t>(stride) > (video_info_.size - offset) / height) {
      throw std::length_error("aligned GStreamer BGR frame exceeds max_input_bytes or has invalid stride");
    }
    pipeline_.reset(gst_pipeline_new("depth_debug_jpeg_encoder"));
    if (!pipeline_) throw std::runtime_error("GStreamer could not allocate a pipeline");
    source_ = addElement(makeElement("appsrc", "bgr_input"));
    auto* convert = addElement(makeElement("videoconvert", "bgr_convert"));
    auto* jpeg_format = addElement(makeElement("capsfilter", "jpeg_yuv_format"));
    auto* encoder = addElement(makeElement("jpegenc", "jpeg_encoder"));
    sink_ = addElement(makeElement("appsink", "jpeg_output"));
    // Produce conventional YCbCr JPEG, rather than allowing jpegenc to choose
    // RGB JPEG from our BGR input. JPEG uses full-range BT.601 values; the
    // default limited-range I420 conversion would shift decoded colors.
    const GstVideoColorimetry jpeg_color{
        GST_VIDEO_COLOR_RANGE_0_255, GST_VIDEO_COLOR_MATRIX_BT601,
        GST_VIDEO_TRANSFER_UNKNOWN, GST_VIDEO_COLOR_PRIMARIES_UNKNOWN};
    const std::unique_ptr<gchar, StringFree> jpeg_color_name(
        gst_video_colorimetry_to_string(&jpeg_color));
    if (!jpeg_color_name) throw std::runtime_error("GStreamer could not describe JPEG colorimetry");
    const CapsPtr jpeg_caps(gst_caps_new_simple(
        "video/x-raw", "format", G_TYPE_STRING, "I420",
        "colorimetry", G_TYPE_STRING, jpeg_color_name.get(),
        "chroma-site", G_TYPE_STRING, "jpeg", nullptr));
    if (!jpeg_caps) throw std::runtime_error("GStreamer could not create JPEG input caps");
    g_object_set(jpeg_format, "caps", jpeg_caps.get(), nullptr);
    if (!gst_element_link_many(source_, convert, jpeg_format, encoder, sink_, nullptr)) {
      throw std::runtime_error("GStreamer could not link appsrc -> videoconvert -> I420 -> jpegenc -> appsink");
    }
    const CapsPtr input_caps(gst_video_info_to_caps(&video_info_));
    if (!input_caps) throw std::runtime_error("GStreamer could not create BGR caps");
    gst_app_src_set_caps(GST_APP_SRC(source_), input_caps.get());
    g_object_set(source_, "format", GST_FORMAT_TIME, "is-live", TRUE,
                 "do-timestamp", FALSE, "block", FALSE, "emit-signals", FALSE,
                 "stream-type", GST_APP_STREAM_TYPE_STREAM,
                 "max-bytes", static_cast<guint64>(options.max_input_bytes),
                 "max-buffers", static_cast<guint64>(1),
                 "leaky-type", GST_APP_LEAKY_TYPE_DOWNSTREAM, nullptr);
    g_object_set(encoder, "quality", options.quality, nullptr);
    g_object_set(sink_, "max-buffers", static_cast<guint>(1), "drop", TRUE,
                 "sync", FALSE, "emit-signals", FALSE, "wait-on-eos", FALSE,
                 "enable-last-sample", FALSE, nullptr);
    bus_.reset(gst_element_get_bus(pipeline_.get()));
    if (!bus_) throw std::runtime_error("GStreamer pipeline has no bus");
    if (gst_element_set_state(pipeline_.get(), GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE) {
      checkBus();
      throw std::runtime_error("GStreamer pipeline failed to enter PLAYING");
    }
    epoch_ = Clock::now();
  }

  void validateInput(const BgrImage& image) const {
    if (image.width != width_ || image.height != height_) {
      throw std::invalid_argument("BGR dimensions changed; create a new JPEG encoder");
    }
    if (image.step_bytes < row_bytes_) {
      throw std::invalid_argument("BGR step_bytes is shorter than width * 3");
    }
    if (height_ > options_.max_input_bytes / image.step_bytes) {
      throw std::length_error("BGR input including padding exceeds max_input_bytes");
    }
    if (image.data.size() != image.step_bytes * height_) {
      throw std::invalid_argument("BGR data length must equal step_bytes * height");
    }
  }

  JpegFrame encode(const BgrImage& image) {
    checkBus();
    BufferPtr input(gst_buffer_new_allocate(nullptr, video_info_.size, nullptr));
    if (!input) throw std::runtime_error("GStreamer could not allocate the input frame");
    {
      BufferMap mapped(input.get(), GST_MAP_WRITE);
      if (mapped.size() != video_info_.size) throw std::runtime_error("GStreamer input map has an inconsistent size");
      std::memset(mapped.data(), 0, mapped.size());
      const auto stride = static_cast<std::size_t>(GST_VIDEO_INFO_PLANE_STRIDE(&video_info_, 0));
      const auto offset = GST_VIDEO_INFO_PLANE_OFFSET(&video_info_, 0);
      for (std::size_t row = 0; row < height_; ++row) {
        std::memcpy(mapped.data() + offset + row * stride,
                    image.data.data() + row * image.step_bytes, row_bytes_);
      }
    }
    const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - epoch_).count();
    if (elapsed < 0 || last_pts_ >= GST_CLOCK_TIME_NONE - 1) {
      throw std::runtime_error("encoder monotonic timestamp is outside the supported range");
    }
    const uint64_t pts = std::max(static_cast<uint64_t>(elapsed), last_pts_ + 1);
    last_pts_ = pts;
    GST_BUFFER_PTS(input.get()) = pts;
    GST_BUFFER_DTS(input.get()) = GST_CLOCK_TIME_NONE;
    GST_BUFFER_DURATION(input.get()) = GST_CLOCK_TIME_NONE;
    // The C push API takes ownership even when it returns an error.
    const auto flow = gst_app_src_push_buffer(GST_APP_SRC(source_), input.release());
    if (flow != GST_FLOW_OK) {
      checkBus();
      throw std::runtime_error(std::string("GStreamer appsrc push failed: ") + gst_flow_get_name(flow));
    }
    const auto deadline = Clock::now() + options_.pull_timeout;
    SamplePtr sample;
    while (!sample) {
      checkBus();
      const auto remaining = deadline - Clock::now();
      if (remaining <= Clock::duration::zero()) {
        throw std::runtime_error("GStreamer JPEG pull timeout after " +
                                 std::to_string(options_.pull_timeout.count()) + " ms");
      }
      const auto wait = std::min(std::chrono::duration_cast<std::chrono::nanoseconds>(remaining),
                                std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::milliseconds(20)));
      sample.reset(gst_app_sink_try_pull_sample(GST_APP_SINK(sink_), static_cast<GstClockTime>(wait.count())));
      if (!sample && gst_app_sink_is_eos(GST_APP_SINK(sink_))) {
        checkBus();
        throw std::runtime_error("GStreamer JPEG output reached EOS before producing a frame");
      }
    }
    checkBus();
    GstBuffer* output = gst_sample_get_buffer(sample.get());  // Borrowed from sample.
    if (!output) throw std::runtime_error("GStreamer JPEG sample contains no buffer");
    if (GST_BUFFER_PTS(output) != pts) {
      throw std::runtime_error("GStreamer returned a JPEG with an unexpected frame timestamp");
    }
    const std::size_t size = gst_buffer_get_size(output);
    if (size == 0 || size > options_.max_jpeg_bytes) {
      throw std::runtime_error("GStreamer JPEG size is empty or exceeds max_jpeg_bytes");
    }
    BufferMap mapped(output, GST_MAP_READ);
    if (mapped.size() != size) throw std::runtime_error("GStreamer JPEG map has an inconsistent size");
    JpegFrame result;
    result.width = width_;
    result.height = height_;
    result.pts_ns = pts;
    result.data.assign(mapped.data(), mapped.data() + size);
    return result;
  }

  void close() noexcept {
    source_ = nullptr;
    sink_ = nullptr;
    bus_.reset();
    pipeline_.reset();  // Deleter stops the graph before releasing its children.
  }
  bool isClosed() const noexcept { return !pipeline_; }

 private:
  using Clock = std::chrono::steady_clock;

  GstElement* addElement(ElementPtr element) {
    auto* raw = element.get();
    if (!gst_bin_add(GST_BIN(pipeline_.get()), raw)) {
      throw std::runtime_error("GStreamer could not add an element to the pipeline");
    }
    element.release();  // GstBin now owns the element reference.
    return raw;
  }

  void checkBus() const {
    MessagePtr message(gst_bus_pop_filtered(bus_.get(),
        static_cast<GstMessageType>(GST_MESSAGE_ERROR | GST_MESSAGE_EOS)));
    if (!message) return;
    if (GST_MESSAGE_TYPE(message.get()) == GST_MESSAGE_EOS) {
      throw std::runtime_error("GStreamer encoder reported unexpected EOS");
    }
    GError* raw_error = nullptr;
    gchar* raw_debug = nullptr;
    gst_message_parse_error(message.get(), &raw_error, &raw_debug);
    const std::unique_ptr<GError, ErrorFree> error(raw_error);
    const std::unique_ptr<gchar, StringFree> debug(raw_debug);
    const char* element = GST_MESSAGE_SRC(message.get())
        ? GST_OBJECT_NAME(GST_MESSAGE_SRC(message.get())) : "unknown element";
    std::string detail = std::string("GStreamer error from ") + element + ": " +
                         (error ? error->message : "unknown error");
    if (debug) detail += " (" + std::string(debug.get()).substr(0, 1024) + ")";
    throw std::runtime_error(detail);
  }

  uint32_t width_;
  uint32_t height_;
  JpegEncoderOptions options_;
  std::size_t row_bytes_{0};
  GstVideoInfo video_info_{};
  std::unique_ptr<GstElement, PipelineUnref> pipeline_;
  std::unique_ptr<GstBus, ObjectUnref> bus_;
  GstElement* source_{nullptr};  // Borrowed from pipeline_.
  GstElement* sink_{nullptr};
  Clock::time_point epoch_;
  uint64_t last_pts_{0};
};

GstreamerJpegEncoder::GstreamerJpegEncoder(uint32_t width, uint32_t height,
                                         const JpegEncoderOptions& options)
    : impl_(std::make_unique<Impl>(width, height, options)) {}
GstreamerJpegEncoder::~GstreamerJpegEncoder() = default;

JpegFrame GstreamerJpegEncoder::encode(const BgrImage& image) {
  if (isClosed()) throw std::logic_error("JPEG encoder is closed");
  impl_->validateInput(image);  // Caller errors do not poison an otherwise healthy graph.
  try {
    return impl_->encode(image);
  } catch (...) {
    impl_->close();
    throw;
  }
}
void GstreamerJpegEncoder::close() noexcept { if (impl_) impl_->close(); }
bool GstreamerJpegEncoder::isClosed() const noexcept { return !impl_ || impl_->isClosed(); }

}  // namespace depth_debug_core
