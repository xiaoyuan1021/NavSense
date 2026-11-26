#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstring>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <gst/app/gstappsink.h>
#include <gst/app/gstappsrc.h>
#include <gst/gst.h>
#include <gst/video/video.h>

#include "depth_debug_core/gstreamer_jpeg_encoder.hpp"

namespace {
using depth_debug_core::BgrImage;
using depth_debug_core::GstreamerJpegEncoder;
using depth_debug_core::JpegEncoderOptions;
using depth_debug_core::JpegFrame;
using namespace std::chrono_literals;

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
  void operator()(GstBuffer* value) const noexcept { if (value) gst_buffer_unref(value); }
};
struct SampleUnref {
  void operator()(GstSample* value) const noexcept { if (value) gst_sample_unref(value); }
};
struct CapsUnref {
  void operator()(GstCaps* value) const noexcept { if (value) gst_caps_unref(value); }
};
struct MessageUnref {
  void operator()(GstMessage* value) const noexcept { if (value) gst_message_unref(value); }
};
struct ErrorFree {
  void operator()(GError* value) const noexcept { if (value) g_error_free(value); }
};
struct StringFree {
  void operator()(gchar* value) const noexcept { g_free(value); }
};

std::string decodeError(GstElement* pipeline, const std::string& fallback) {
  const std::unique_ptr<GstBus, ObjectUnref> bus(gst_element_get_bus(pipeline));
  if (!bus) return fallback;
  const std::unique_ptr<GstMessage, MessageUnref> message(
      gst_bus_pop_filtered(bus.get(), GST_MESSAGE_ERROR));
  if (!message) return fallback;
  GError* raw_error = nullptr;
  gchar* raw_debug = nullptr;
  gst_message_parse_error(message.get(), &raw_error, &raw_debug);
  const std::unique_ptr<GError, ErrorFree> error(raw_error);
  const std::unique_ptr<gchar, StringFree> debug(raw_debug);
  return fallback + ": " + (error ? error->message : "unknown GStreamer error") +
         (debug ? std::string(" (") + debug.get() + ")" : "");
}

class VideoFrameMap {
 public:
  VideoFrameMap(const GstVideoInfo& info, GstBuffer* buffer) {
    if (!gst_video_frame_map(&frame_, &info, buffer, GST_MAP_READ)) {
      throw std::runtime_error("independent JPEG decoder could not map its BGR frame");
    }
  }
  ~VideoFrameMap() { gst_video_frame_unmap(&frame_); }
  VideoFrameMap(const VideoFrameMap&) = delete;
  VideoFrameMap& operator=(const VideoFrameMap&) = delete;
  const uint8_t* data() const {
    return static_cast<const uint8_t*>(GST_VIDEO_FRAME_PLANE_DATA(&frame_, 0));
  }
  int stride() const { return GST_VIDEO_FRAME_PLANE_STRIDE(&frame_, 0); }
 private:
  GstVideoFrame frame_{};
};

// This separate graph decodes the actual JPEG bytes. Its caps carry no expected
// width/height, so dimensions come from the JPEG rather than encoder metadata.
// Request planar output from jpegdec, then convert it to BGR explicitly. The
// target's GStreamer 1.20.3 direct BGR path also fails in a stock gst-launch
// control pipeline with a libjpeg state error; this avoids that decoder path.
BgrImage decodeJpeg(const JpegFrame& jpeg) {
  gst_init(nullptr, nullptr);
  GError* raw_error = nullptr;
  const std::unique_ptr<GstElement, PipelineUnref> pipeline(gst_parse_launch(
      "appsrc name=jpeg_in is-live=true format=time block=false max-buffers=1 "
      "! jpegdec ! video/x-raw,format=I420 ! videoconvert ! video/x-raw,format=BGR "
      "! appsink name=bgr_out sync=false max-buffers=1 drop=true "
      "wait-on-eos=false enable-last-sample=false", &raw_error));
  const std::unique_ptr<GError, ErrorFree> error(raw_error);
  if (error || !pipeline) {
    throw std::runtime_error(std::string("independent JPEG decoder construction failed: ") +
                             (error ? error->message : "no pipeline"));
  }
  const std::unique_ptr<GstElement, ObjectUnref> source(
      gst_bin_get_by_name(GST_BIN(pipeline.get()), "jpeg_in"));
  const std::unique_ptr<GstElement, ObjectUnref> sink(
      gst_bin_get_by_name(GST_BIN(pipeline.get()), "bgr_out"));
  if (!source || !sink) throw std::runtime_error("independent decoder app elements missing");
  const std::unique_ptr<GstCaps, CapsUnref> caps(gst_caps_new_empty_simple("image/jpeg"));
  if (!caps) throw std::runtime_error("independent decoder JPEG caps allocation failed");
  gst_app_src_set_caps(GST_APP_SRC(source.get()), caps.get());  // Copies caps.
  if (gst_element_set_state(pipeline.get(), GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE) {
    throw std::runtime_error(decodeError(pipeline.get(), "decoder failed to start"));
  }
  std::unique_ptr<GstBuffer, BufferUnref> input(
      gst_buffer_new_allocate(nullptr, jpeg.data.size(), nullptr));
  if (!input || gst_buffer_fill(input.get(), 0, jpeg.data.data(), jpeg.data.size()) != jpeg.data.size()) {
    throw std::runtime_error("independent decoder JPEG input allocation/copy failed");
  }
  GST_BUFFER_PTS(input.get()) = jpeg.pts_ns;
  // push_buffer takes ownership, including when its flow return is an error.
  if (gst_app_src_push_buffer(GST_APP_SRC(source.get()), input.release()) != GST_FLOW_OK) {
    throw std::runtime_error(decodeError(pipeline.get(), "decoder input push failed"));
  }
  if (gst_app_src_end_of_stream(GST_APP_SRC(source.get())) != GST_FLOW_OK) {
    throw std::runtime_error(decodeError(pipeline.get(), "decoder input EOS failed"));
  }
  const std::unique_ptr<GstSample, SampleUnref> sample(
      gst_app_sink_try_pull_sample(GST_APP_SINK(sink.get()), 3 * GST_SECOND));
  if (!sample) throw std::runtime_error(decodeError(pipeline.get(), "decoder produced no frame in 3s"));
  GstCaps* output_caps = gst_sample_get_caps(sample.get());  // Borrowed from sample.
  GstBuffer* output_buffer = gst_sample_get_buffer(sample.get());  // Borrowed from sample.
  GstVideoInfo info;
  gst_video_info_init(&info);
  if (!output_caps || !output_buffer || !gst_video_info_from_caps(&info, output_caps) ||
      GST_VIDEO_INFO_FORMAT(&info) != GST_VIDEO_FORMAT_BGR) {
    throw std::runtime_error("independent decoder did not negotiate a BGR frame");
  }
  VideoFrameMap mapped(info, output_buffer);
  BgrImage output;
  output.width = GST_VIDEO_INFO_WIDTH(&info);
  output.height = GST_VIDEO_INFO_HEIGHT(&info);
  output.step_bytes = static_cast<std::size_t>(output.width) * 3;
  if (mapped.stride() <= 0 || static_cast<std::size_t>(mapped.stride()) < output.step_bytes) {
    throw std::runtime_error("independent decoder returned invalid BGR stride");
  }
  output.data.resize(output.step_bytes * output.height);
  for (std::size_t row = 0; row < output.height; ++row) {
    std::memcpy(output.data.data() + row * output.step_bytes,
                mapped.data() + row * static_cast<std::size_t>(mapped.stride()), output.step_bytes);
  }
  return output;
}

BgrImage makePattern(uint32_t width, uint32_t height, std::size_t padding = 0) {
  static constexpr std::array<std::array<uint8_t, 3>, 4> colors{{
      {{20, 35, 220}}, {{25, 210, 45}}, {{210, 45, 35}}, {{60, 160, 220}},
  }};
  BgrImage image;
  image.width = width;
  image.height = height;
  image.step_bytes = static_cast<std::size_t>(width) * 3 + padding;
  image.data.resize(image.step_bytes * height, 0xE7);
  for (std::size_t y = 0; y < height; ++y) {
    for (std::size_t x = 0; x < width; ++x) {
      const auto& color = colors[(y >= height / 2 ? 2 : 0) + (x >= width / 2 ? 1 : 0)];
      std::copy(color.begin(), color.end(), image.data.begin() + y * image.step_bytes + x * 3);
    }
  }
  return image;
}

BgrImage solidImage(uint32_t width, uint32_t height, std::array<uint8_t, 3> color) {
  auto image = makePattern(width, height);
  for (std::size_t i = 0; i < image.data.size(); i += 3) {
    std::copy(color.begin(), color.end(), image.data.begin() + i);
  }
  return image;
}

void expectDecodedColors(const BgrImage& actual, const BgrImage& expected) {
  ASSERT_EQ(actual.width, expected.width);
  ASSERT_EQ(actual.height, expected.height);
  ASSERT_EQ(actual.data.size(), static_cast<std::size_t>(actual.width) * actual.height * 3);
  // Avoid quadrant boundaries where JPEG chroma subsampling blends colors;
  // include both ends of the image to expose incorrect row-stride handling.
  for (uint32_t y : {2U, actual.height / 4, 3 * actual.height / 4, actual.height - 3}) {
    for (uint32_t x : {2U, actual.width / 4, 3 * actual.width / 4, actual.width - 3}) {
      for (std::size_t channel = 0; channel < 3; ++channel) {
        SCOPED_TRACE(x);
        SCOPED_TRACE(y);
        SCOPED_TRACE(channel);
        EXPECT_NEAR(static_cast<int>(actual.data[y * actual.step_bytes + x * 3 + channel]),
                    static_cast<int>(expected.data[y * expected.step_bytes + x * 3 + channel]), 20);
      }
    }
  }
}

TEST(GstreamerJpegEncoder, Encodes160By120AsDecodableJpegWithExpectedColors) {
  const auto input = makePattern(160, 120);
  GstreamerJpegEncoder encoder(input.width, input.height);
  const auto jpeg = encoder.encode(input);
  EXPECT_EQ(jpeg.width, input.width);
  EXPECT_EQ(jpeg.height, input.height);
  ASSERT_FALSE(jpeg.data.empty());
  expectDecodedColors(decodeJpeg(jpeg), input);
  EXPECT_FALSE(encoder.isClosed());
}

TEST(GstreamerJpegEncoder, HandlesOddDimensionsAndCallerRowPadding) {
  for (std::size_t padding : {0U, 7U}) {
    SCOPED_TRACE(padding);
    const auto input = makePattern(161, 121, padding);
    const auto original = input.data;
    GstreamerJpegEncoder encoder(input.width, input.height);
    const auto jpeg = encoder.encode(input);
    expectDecodedColors(decodeJpeg(jpeg), input);
    EXPECT_EQ(input.data, original);
  }
}

TEST(GstreamerJpegEncoder, ConsecutiveFramesHaveIncreasingPtsAndDistinctDecodedContents) {
  GstreamerJpegEncoder encoder(160, 120);
  uint64_t previous_pts = 0;
  for (const auto color : {std::array<uint8_t, 3>{20, 35, 220},
                           std::array<uint8_t, 3>{210, 45, 35},
                           std::array<uint8_t, 3>{25, 210, 45}}) {
    const auto input = solidImage(160, 120, color);
    const auto jpeg = encoder.encode(input);
    EXPECT_GT(jpeg.pts_ns, previous_pts);
    previous_pts = jpeg.pts_ns;
    expectDecodedColors(decodeJpeg(jpeg), input);
  }
}

TEST(GstreamerJpegEncoder, ChangedDimensionsRequireNewEncoderWithoutPoisoningOldOne) {
  GstreamerJpegEncoder original(160, 120);
  const auto resized_input = makePattern(161, 121);
  EXPECT_THROW(original.encode(resized_input), std::invalid_argument);
  EXPECT_FALSE(original.isClosed());
  const auto original_input = makePattern(160, 120);
  expectDecodedColors(decodeJpeg(original.encode(original_input)), original_input);
  GstreamerJpegEncoder resized(161, 121);
  expectDecodedColors(decodeJpeg(resized.encode(resized_input)), resized_input);
}

TEST(GstreamerJpegEncoder, InvalidLayoutsAreRejectedAndHealthyEncoderCanRecover) {
  GstreamerJpegEncoder encoder(160, 120);
  const auto input = makePattern(160, 120);
  const std::vector<std::function<void(BgrImage&)>> changes{
      [](auto& image) { image.step_bytes = 0; },
      [](auto& image) { image.step_bytes = 479; },
      [](auto& image) { image.data.pop_back(); },
      [](auto& image) { image.data.push_back(0); },
      [](auto& image) { image.width = 0; },
      [](auto& image) { image.height = 0; },
  };
  for (std::size_t index = 0; index < changes.size(); ++index) {
    SCOPED_TRACE(index);
    auto invalid = input;
    changes[index](invalid);
    EXPECT_THROW(encoder.encode(invalid), std::invalid_argument);
    EXPECT_FALSE(encoder.isClosed());
  }
  expectDecodedColors(decodeJpeg(encoder.encode(input)), input);
}

TEST(GstreamerJpegEncoder, ConstructorEnforcesInputBudgetIncludingGstreamerAlignment) {
  JpegEncoderOptions options;
  options.max_input_bytes = 160 * 120 * 3 - 1;
  EXPECT_THROW((GstreamerJpegEncoder(160, 120, options)), std::length_error);
  // Packed 161-pixel BGR rows have 483 bytes, while GstVideoInfo aligns to 484.
  options.max_input_bytes = 161 * 121 * 3;
  EXPECT_THROW((GstreamerJpegEncoder(161, 121, options)), std::length_error);
}

TEST(GstreamerJpegEncoder, OversizedCallerPaddingIsRejectedBeforeEncoding) {
  JpegEncoderOptions options;
  options.max_input_bytes = 160 * 120 * 3;
  GstreamerJpegEncoder encoder(160, 120, options);
  EXPECT_THROW(encoder.encode(makePattern(160, 120, 1)), std::length_error);
  auto overflow = makePattern(160, 120);
  overflow.step_bytes = std::numeric_limits<std::size_t>::max();
  EXPECT_THROW(encoder.encode(overflow), std::length_error);
  EXPECT_FALSE(encoder.isClosed());
  const auto input = makePattern(160, 120);
  expectDecodedColors(decodeJpeg(encoder.encode(input)), input);
}

TEST(GstreamerJpegEncoder, OutputBudgetFailureClosesEncoderAndExplainsCause) {
  JpegEncoderOptions options;
  options.max_jpeg_bytes = 64;
  GstreamerJpegEncoder encoder(160, 120, options);
  const auto input = makePattern(160, 120);
  try {
    (void)encoder.encode(input);
    FAIL() << "An actual JPEG cannot fit the configured 64-byte output budget";
  } catch (const std::runtime_error& error) {
    EXPECT_NE(std::string(error.what()).find("max_jpeg_bytes"), std::string::npos);
  }
  EXPECT_TRUE(encoder.isClosed());
  EXPECT_THROW(encoder.encode(input), std::logic_error);
  EXPECT_NO_THROW(encoder.close());
}

TEST(GstreamerJpegEncoder, CloseIsIdempotentAndReturnedJpegOwnsItsStorage) {
  const auto input = makePattern(160, 120);
  JpegFrame jpeg;
  {
    GstreamerJpegEncoder encoder(160, 120);
    jpeg = encoder.encode(input);
    encoder.close();
    encoder.close();
    EXPECT_TRUE(encoder.isClosed());
    EXPECT_THROW(encoder.encode(input), std::logic_error);
  }
  expectDecodedColors(decodeJpeg(jpeg), input);
}

TEST(GstreamerJpegEncoder, RejectsInvalidDimensionsOptionsAndExtremeTimeouts) {
  EXPECT_THROW((GstreamerJpegEncoder(0, 120)), std::invalid_argument);
  EXPECT_THROW((GstreamerJpegEncoder(160, 0)), std::invalid_argument);
  EXPECT_THROW((GstreamerJpegEncoder(std::numeric_limits<uint32_t>::max(), 120)),
               std::invalid_argument);
  const std::vector<std::function<void(JpegEncoderOptions&)>> changes{
      [](auto& options) { options.quality = 0; },
      [](auto& options) { options.quality = 101; },
      [](auto& options) { options.max_input_bytes = 0; },
      [](auto& options) { options.max_jpeg_bytes = 0; },
      [](auto& options) { options.pull_timeout = 0ms; },
      [](auto& options) { options.pull_timeout = -1ms; },
      [](auto& options) { options.pull_timeout = 30s + 1ms; },
      [](auto& options) { options.pull_timeout = std::chrono::milliseconds::max(); },
  };
  for (std::size_t index = 0; index < changes.size(); ++index) {
    SCOPED_TRACE(index);
    JpegEncoderOptions options;
    changes[index](options);
    EXPECT_THROW((GstreamerJpegEncoder(160, 120, options)), std::invalid_argument);
  }
}

}  // namespace
