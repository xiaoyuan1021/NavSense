#include "depth_debug_core/depth_colorizer.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace depth_debug_core {
namespace {

static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559,
              "32FC1 requires IEEE-754 binary32 floats");

std::size_t bytesPerPixel(DepthEncoding encoding) {
  switch (encoding) {
    case DepthEncoding::Float32Meters: return 4;
    case DepthEncoding::Uint16Millimeters: return 2;
  }
  throw std::invalid_argument("unsupported depth encoding");
}

double readDepth(const uint8_t* bytes, DepthEncoding encoding, bool big_endian) {
  if (encoding == DepthEncoding::Uint16Millimeters) {
    const uint16_t millimeters = big_endian
        ? static_cast<uint16_t>((uint16_t{bytes[0]} << 8) | bytes[1])
        : static_cast<uint16_t>((uint16_t{bytes[1]} << 8) | bytes[0]);
    return static_cast<double>(millimeters) * 0.001;
  }
  uint32_t bits = 0;
  for (std::size_t i = 0; i < 4; ++i) {
    bits |= uint32_t{bytes[i]} << ((big_endian ? 3 - i : i) * 8);
  }
  float meters;
  std::memcpy(&meters, &bits, sizeof(meters));
  return static_cast<double>(meters);
}

std::array<uint8_t, 3> depthColor(double depth, double near, double far) {
  static constexpr std::array<std::array<uint8_t, 3>, 5> colors{{
      {{0, 0, 255}}, {{0, 255, 255}}, {{0, 255, 0}},
      {{255, 255, 0}}, {{255, 0, 0}},
  }};
  const double position = std::clamp((depth - near) / (far - near), 0.0, 1.0) * 4.0;
  const std::size_t segment = std::min<std::size_t>(static_cast<std::size_t>(position), 3);
  const double fraction = position - static_cast<double>(segment);
  std::array<uint8_t, 3> result{};
  for (std::size_t channel = 0; channel < 3; ++channel) {
    result[channel] = static_cast<uint8_t>(std::lround(
        (1.0 - fraction) * colors[segment][channel] +
        fraction * colors[segment + 1][channel]));
  }
  return result;
}

}  // namespace

DepthEncoding parseDepthEncoding(const std::string& encoding) {
  if (encoding == "32FC1") return DepthEncoding::Float32Meters;
  if (encoding == "16UC1") return DepthEncoding::Uint16Millimeters;
  throw std::invalid_argument("depth encoding must be 32FC1 (metres) or 16UC1 (millimetres)");
}

void validateDepthImage(const DepthImageView& image, const ImageLimits& limits) {
  if (limits.max_pixels == 0 || limits.max_input_bytes == 0 || limits.max_output_bytes == 0) {
    throw std::invalid_argument("image budgets must be positive");
  }
  const std::size_t bytes_per_pixel = bytesPerPixel(image.encoding);
  if (image.width == 0 || image.height == 0 || image.step_bytes == 0) {
    throw std::invalid_argument("width, height and step_bytes must be positive");
  }
  // Division checks precede every size product, including on 32-bit hosts.
  if (image.width > limits.max_pixels / image.height) {
    throw std::length_error("depth image exceeds max_pixels");
  }
  if (image.width > std::numeric_limits<std::size_t>::max() / bytes_per_pixel) {
    throw std::length_error("depth row size overflows size_t");
  }
  const std::size_t row_bytes = static_cast<std::size_t>(image.width) * bytes_per_pixel;
  if (image.step_bytes < row_bytes) {
    throw std::invalid_argument("step_bytes is shorter than one depth row");
  }
  if (image.height > limits.max_input_bytes / image.step_bytes) {
    throw std::length_error("depth image including row padding exceeds max_input_bytes");
  }
  const std::size_t expected_bytes = image.step_bytes * image.height;
  if (image.data_size != expected_bytes || image.data == nullptr) {
    throw std::invalid_argument("depth data must be non-null with exactly step_bytes * height bytes");
  }
  const std::size_t pixels = static_cast<std::size_t>(image.width) * image.height;
  if (pixels > limits.max_output_bytes / 3) {
    throw std::length_error("BGR image exceeds max_output_bytes");
  }
}

BgrImage colorizeDepth(const DepthImageView& image, const ColorizerConfig& config) {
  if (!std::isfinite(config.min_depth_m) || !std::isfinite(config.max_depth_m) ||
      config.min_depth_m <= 0.0F || config.max_depth_m <= config.min_depth_m) {
    throw std::invalid_argument("depth range must be finite with 0 < min_depth_m < max_depth_m");
  }
  validateDepthImage(image, config.limits);
  BgrImage output;
  output.width = image.width;
  output.height = image.height;
  output.step_bytes = static_cast<std::size_t>(image.width) * 3;
  output.data.resize(output.step_bytes * image.height);
  const std::size_t bytes_per_pixel = bytesPerPixel(image.encoding);
  for (std::size_t row = 0; row < image.height; ++row) {
    for (std::size_t column = 0; column < image.width; ++column) {
      const auto* sample = image.data + row * image.step_bytes + column * bytes_per_pixel;
      const double depth = readDepth(sample, image.encoding, image.big_endian);
      auto color = config.invalid_bgr;
      if (std::isfinite(depth) && depth > 0.0) {
        ++output.valid_pixels;
        output.below_range_pixels += depth < config.min_depth_m;
        output.above_range_pixels += depth > config.max_depth_m;
        color = depthColor(depth, config.min_depth_m, config.max_depth_m);
      } else {
        ++output.invalid_pixels;
      }
      const std::size_t offset = row * output.step_bytes + column * 3;
      std::copy(color.begin(), color.end(), output.data.begin() + offset);
    }
  }
  return output;
}

}  // namespace depth_debug_core
