#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <limits>
#include <stdexcept>
#include <vector>

#include "depth_debug_core/depth_colorizer.hpp"

namespace {
using namespace depth_debug_core;

struct OwnedImage {
  uint32_t width;
  uint32_t height;
  std::size_t step;
  DepthEncoding encoding;
  bool big_endian;
  std::vector<uint8_t> bytes;

  DepthImageView view() const {
    return {width, height, step, encoding, big_endian, bytes.data(), bytes.size()};
  }
};

OwnedImage imageOf(const std::vector<double>& meters, uint32_t width,
                   DepthEncoding encoding = DepthEncoding::Float32Meters,
                   bool big_endian = false, std::size_t padding = 0) {
  const std::size_t sample_bytes = encoding == DepthEncoding::Float32Meters ? 4 : 2;
  OwnedImage image{width, static_cast<uint32_t>(meters.size() / width),
                   width * sample_bytes + padding, encoding, big_endian, {}};
  image.bytes.resize(image.step * image.height, 0xCC);
  for (std::size_t i = 0; i < meters.size(); ++i) {
    uint32_t bits;
    if (encoding == DepthEncoding::Float32Meters) {
      const float value = static_cast<float>(meters[i]);
      std::memcpy(&bits, &value, sizeof(value));
    } else {
      bits = static_cast<uint16_t>(std::lround(meters[i] * 1000.0));
    }
    const auto offset = (i / width) * image.step + (i % width) * sample_bytes;
    for (std::size_t byte = 0; byte < sample_bytes; ++byte) {
      image.bytes[offset + byte] = static_cast<uint8_t>(
          bits >> ((big_endian ? sample_bytes - 1 - byte : byte) * 8));
    }
  }
  return image;
}

ColorizerConfig testScale() {
  ColorizerConfig config;
  config.min_depth_m = 1;
  config.max_depth_m = 5;
  return config;
}

TEST(DepthColorizer, AcceptsOnlyExplicitDepthEncodings) {
  EXPECT_EQ(parseDepthEncoding("32FC1"), DepthEncoding::Float32Meters);
  EXPECT_EQ(parseDepthEncoding("16UC1"), DepthEncoding::Uint16Millimeters);
  for (const auto* value : {"", "rgb8", "mono16", "32fc1"}) {
    EXPECT_THROW(parseDepthEncoding(value), std::invalid_argument);
  }
}

TEST(DepthColorizer, BothEncodingsByteOrdersAndPaddedRowsProduceKnownColors) {
  const std::vector<uint8_t> expected{
      0, 0, 255,    0, 255, 255,    0, 255, 0,
      255, 255, 0,  255, 0, 0,      255, 0, 255};
  for (auto encoding : {DepthEncoding::Float32Meters, DepthEncoding::Uint16Millimeters}) {
    for (bool big_endian : {false, true}) {
      for (std::size_t padding : {0U, 5U}) {
        SCOPED_TRACE(static_cast<int>(encoding));
        SCOPED_TRACE(big_endian);
        SCOPED_TRACE(padding);
        const auto image = imageOf({1, 2, 3, 4, 5, 0}, 3, encoding, big_endian, padding);
        const auto before = image.bytes;
        const auto output = colorizeDepth(image.view(), testScale());
        EXPECT_EQ(output.width, 3U);
        EXPECT_EQ(output.height, 2U);
        EXPECT_EQ(output.step_bytes, 9U);
        EXPECT_EQ(output.data, expected);
        EXPECT_EQ(output.valid_pixels, 5U);
        EXPECT_EQ(output.invalid_pixels, 1U);
        EXPECT_EQ(output.below_range_pixels, 0U);
        EXPECT_EQ(output.above_range_pixels, 0U);
        EXPECT_EQ(image.bytes, before);
      }
    }
  }
}

TEST(DepthColorizer, MarksNonPositiveAndNonFiniteDepthAsInvalid) {
  const auto image = imageOf({0, -0.0, -1, std::numeric_limits<double>::quiet_NaN(),
                             std::numeric_limits<double>::infinity(),
                             -std::numeric_limits<double>::infinity()}, 3);
  auto config = testScale();
  config.invalid_bgr = {11, 22, 33};
  const auto output = colorizeDepth(image.view(), config);
  EXPECT_EQ(output.valid_pixels, 0U);
  EXPECT_EQ(output.invalid_pixels, 6U);
  EXPECT_EQ(output.below_range_pixels, 0U);
  EXPECT_EQ(output.above_range_pixels, 0U);
  for (std::size_t i = 0; i < output.data.size(); ++i) {
    EXPECT_EQ(output.data[i], config.invalid_bgr[i % 3]);
  }
}

TEST(DepthColorizer, SaturatesValidOutOfRangeValuesWithoutCountingThemInvalid) {
  const auto image = imageOf({0.5, 1, 5, 6}, 4);
  const auto output = colorizeDepth(image.view(), testScale());
  EXPECT_EQ(output.data, (std::vector<uint8_t>{0, 0, 255, 0, 0, 255,
                                             255, 0, 0, 255, 0, 0}));
  EXPECT_EQ(output.valid_pixels, 4U);
  EXPECT_EQ(output.invalid_pixels, 0U);
  EXPECT_EQ(output.below_range_pixels, 1U);
  EXPECT_EQ(output.above_range_pixels, 1U);
}

TEST(DepthColorizer, DefaultScaleIsFixedAndDoesNotStretchEachFrame) {
  const auto first = imageOf({0.1, 4.5}, 2, DepthEncoding::Uint16Millimeters);
  const auto second = imageOf({4.5}, 1, DepthEncoding::Uint16Millimeters);
  const auto a = colorizeDepth(first.view());
  const auto b = colorizeDepth(second.view());
  EXPECT_EQ(a.data, (std::vector<uint8_t>{0, 0, 255, 255, 0, 0}));
  EXPECT_EQ(b.data, (std::vector<uint8_t>{255, 0, 0}));
  EXPECT_EQ(a.below_range_pixels, 0U);
  EXPECT_EQ(a.above_range_pixels, 0U);
}

TEST(DepthColorizer, HandlesUnalignedSourceAndOwnsOutputBytes) {
  auto image = imageOf({1, 5}, 2, DepthEncoding::Float32Meters, true);
  image.bytes.insert(image.bytes.begin(), 0xAB);
  auto view = image.view();
  ++view.data;
  --view.data_size;
  const auto output = colorizeDepth(view, testScale());
  std::fill(image.bytes.begin(), image.bytes.end(), 0);
  EXPECT_EQ(output.data, (std::vector<uint8_t>{0, 0, 255, 255, 0, 0}));
}

TEST(DepthColorizer, RejectsMalformedLayoutsBeforeDecoding) {
  const auto image = imageOf({1, 2, 3, 4}, 2);
  const std::vector<std::function<void(DepthImageView&)>> changes{
      [](auto& v) { v.width = 0; },
      [](auto& v) { v.height = 0; },
      [](auto& v) { v.step_bytes = 0; },
      [](auto& v) { v.step_bytes = 7; },
      [](auto& v) { --v.data_size; },
      [](auto& v) { ++v.data_size; },
      [](auto& v) { v.data = nullptr; },
      [](auto& v) { v.encoding = static_cast<DepthEncoding>(99); },
  };
  for (std::size_t i = 0; i < changes.size(); ++i) {
    SCOPED_TRACE(i);
    auto view = image.view();
    changes[i](view);
    EXPECT_THROW(colorizeDepth(view), std::invalid_argument);
  }
}

TEST(DepthColorizer, EnforcesPixelInputAndOutputBudgetsIncludingPadding) {
  const auto image = imageOf({1, 2, 3, 4}, 2, DepthEncoding::Float32Meters, false, 5);
  ImageLimits exact;
  exact.max_pixels = 4;
  exact.max_input_bytes = 26;
  exact.max_output_bytes = 12;
  EXPECT_NO_THROW(validateDepthImage(image.view(), exact));
  auto limits = exact;
  limits.max_pixels = 3;
  EXPECT_THROW(validateDepthImage(image.view(), limits), std::length_error);
  limits = exact;
  limits.max_input_bytes = 25;
  EXPECT_THROW(validateDepthImage(image.view(), limits), std::length_error);
  limits = exact;
  limits.max_output_bytes = 11;
  EXPECT_THROW(validateDepthImage(image.view(), limits), std::length_error);
}

TEST(DepthColorizer, RejectsSizeOverflowWithoutAllocatingOrReadingSource) {
  auto image = imageOf({1}, 1);
  auto view = image.view();
  view.width = std::numeric_limits<uint32_t>::max();
  view.height = std::numeric_limits<uint32_t>::max();
  EXPECT_THROW(validateDepthImage(view), std::length_error);
  view = image.view();
  view.height = 2;
  view.step_bytes = std::numeric_limits<std::size_t>::max();
  ImageLimits limits;
  limits.max_input_bytes = std::numeric_limits<std::size_t>::max();
  EXPECT_THROW(validateDepthImage(view, limits), std::length_error);
}

TEST(DepthColorizer, RejectsInvalidScaleAndZeroBudgets) {
  const auto image = imageOf({1}, 1);
  const std::vector<std::function<void(ColorizerConfig&)>> changes{
      [](auto& c) { c.min_depth_m = 0; },
      [](auto& c) { c.min_depth_m = -1; },
      [](auto& c) { c.min_depth_m = c.max_depth_m; },
      [](auto& c) { c.min_depth_m = c.max_depth_m + 1; },
      [](auto& c) { c.min_depth_m = std::numeric_limits<double>::quiet_NaN(); },
      [](auto& c) { c.max_depth_m = std::numeric_limits<double>::infinity(); },
      [](auto& c) { c.limits.max_pixels = 0; },
      [](auto& c) { c.limits.max_input_bytes = 0; },
      [](auto& c) { c.limits.max_output_bytes = 0; },
  };
  for (std::size_t i = 0; i < changes.size(); ++i) {
    SCOPED_TRACE(i);
    auto config = testScale();
    changes[i](config);
    EXPECT_THROW(colorizeDepth(image.view(), config), std::invalid_argument);
  }
}

}  // namespace
