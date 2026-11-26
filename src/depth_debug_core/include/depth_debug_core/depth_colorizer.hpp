#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace depth_debug_core {

enum class DepthEncoding { Float32Meters, Uint16Millimeters };

// Accepts exactly the ROS encoding names; no ROS dependency is required.
DepthEncoding parseDepthEncoding(const std::string& encoding);

// Borrows bytes only for the duration of validateDepthImage/colorizeDepth.
struct DepthImageView {
  uint32_t width{0};
  uint32_t height{0};
  std::size_t step_bytes{0};
  DepthEncoding encoding{DepthEncoding::Float32Meters};
  bool big_endian{false};
  const uint8_t* data{nullptr};
  std::size_t data_size{0};
};

struct ImageLimits {
  std::size_t max_pixels{1'000'000};
  std::size_t max_input_bytes{8 * 1024 * 1024};
  std::size_t max_output_bytes{4 * 1024 * 1024};
};

struct ColorizerConfig {
  double min_depth_m{0.1};
  double max_depth_m{4.5};
  std::array<uint8_t, 3> invalid_bgr{255, 0, 255};  // Magenta.
  ImageLimits limits;
};

struct BgrImage {
  uint32_t width{0};
  uint32_t height{0};
  std::size_t step_bytes{0};
  std::vector<uint8_t> data;
  std::size_t valid_pixels{0};
  std::size_t invalid_pixels{0};
  std::size_t below_range_pixels{0};
  std::size_t above_range_pixels{0};
};

// Rejects malformed layouts before accessing bytes. Row padding is supported;
// data_size must equal step_bytes * height. Budget failures throw length_error,
// malformed metadata/configuration throws invalid_argument.
void validateDepthImage(const DepthImageView& image,
                        const ImageLimits& limits = ImageLimits{});

// Fixed scale: near red -> yellow -> green -> cyan -> far blue (BGR8).
// Finite positive out-of-range samples saturate at the endpoints; zero,
// negative, NaN and infinite samples use invalid_bgr. Output owns its bytes.
BgrImage colorizeDepth(const DepthImageView& image,
                       const ColorizerConfig& config = ColorizerConfig{});

}  // namespace depth_debug_core
