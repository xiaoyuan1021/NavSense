// Fixed-input, ROS-free comparison of the two perception implementations.
#include "obstacle_perception/pipeline.hpp"

#include <pcl/pcl_config.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {
namespace fs = std::filesystem;
using namespace obstacle_perception;
using Clock = std::chrono::steady_clock;
constexpr std::size_t kGroundPoints = 141 * 61;
constexpr std::size_t kScenePoints = kGroundPoints + 14 * 14 * 16 + 17 * 17 * 14;
constexpr double kNoiseHalfWidth = 0.002;
constexpr float kCentroidTolerance = 0.02F;

struct Options {
  fs::path output;
  std::size_t samples{30};
  std::size_t warmup{5};
  uint32_t seed{42};
};

uint64_t integer(const std::string& value, uint64_t maximum, const std::string& name) {
  if (value.empty() || value.find_first_not_of("0123456789") != std::string::npos) {
    throw std::invalid_argument(name + " must be an unsigned integer");
  }
  const auto number = std::stoull(value);
  if (number > maximum) throw std::invalid_argument(name + " exceeds its supported limit");
  return number;
}

Options parse(int argc, char** argv) {
  Options o;
  for (int i = 1; i < argc; ++i) {
    const std::string key(argv[i]);
    if (i + 1 == argc) throw std::invalid_argument("missing value for " + key);
    const std::string value(argv[++i]);
    if (key == "--output-dir") o.output = fs::u8path(value);
    else if (key == "--samples") o.samples = integer(value, 10000, key);
    else if (key == "--warmup") o.warmup = integer(value, 1000, key);
    else if (key == "--seed") o.seed = static_cast<uint32_t>(integer(value, UINT32_MAX, key));
    else throw std::invalid_argument("unknown option " + key);
  }
  if (o.output.empty()) throw std::invalid_argument("--output-dir is required");
  if (!o.samples) throw std::invalid_argument("--samples must be at least 1");
  return o;
}

CloudPtr scene(uint32_t seed) {
  auto cloud = CloudPtr(new Cloud);
  cloud->reserve(kScenePoints);
  std::mt19937 random(seed);
  // Avoid implementation-dependent uniform_real_distribution mappings.
  const auto noise = [&random]() {
    return static_cast<float>((static_cast<double>(random()) / 4294967295.0 * 2.0 - 1.0) *
                              kNoiseHalfWidth);
  };
  const auto add = [&](float x, float y, float z) {
    PointT point;
    point.x = x + noise();
    point.y = y + noise();
    point.z = z + noise();
    cloud->push_back(point);
  };
  for (int x = 0; x <= 140; ++x)
    for (int y = 0; y <= 60; ++y)
      add(-1.0F + x * 0.05F, -1.5F + y * 0.05F, 0.0F);
  for (int x = 0; x < 14; ++x)
    for (int y = 0; y < 14; ++y)
      for (int z = 1; z <= 16; ++z)
        add(1.8F + x * 0.03F, 0.2F + y * 0.03F, z * 0.05F);
  for (int x = 0; x < 17; ++x)
    for (int y = 0; y < 17; ++y)
      for (int z = 1; z <= 14; ++z)
        add(3.75F + x * 0.03F, -1.05F + y * 0.03F, z * 0.05F);
  return cloud;
}

std::string fingerprint(const Cloud& cloud) {
  uint64_t hash = 14695981039346656037ULL;
  for (const auto& point : cloud) {
    for (float value : {point.x, point.y, point.z}) {
      uint32_t bits;
      static_assert(sizeof(bits) == sizeof(value), "float32 required");
      std::memcpy(&bits, &value, sizeof(bits));
      for (int shift = 0; shift < 32; shift += 8) {
        hash ^= (bits >> shift) & 0xffU;
        hash *= 1099511628211ULL;
      }
    }
  }
  std::ostringstream text;
  text << std::hex << std::setfill('0') << std::setw(16) << hash;
  return text.str();
}

std::string json(const std::string& value) {
  std::ostringstream text;
  text << '"';
  for (unsigned char character : value) {
    if (character == '"' || character == '\\') text << '\\' << character;
    else if (character < 0x20)
      text << "\\u" << std::hex << std::setfill('0') << std::setw(4)
           << static_cast<unsigned int>(character) << std::dec;
    else text << character;
  }
  text << '"';
  return text.str();
}

std::string runtimeKernel() {
  std::string kernel;
#ifdef __linux__
  std::ifstream source("/proc/sys/kernel/osrelease");
  std::getline(source, kernel);
#endif
  return kernel.empty() ? "unavailable" : kernel;
}

struct Row {
  StageTiming timing;
  double call_ms;
  PipelineResult result;
};
struct Run {
  std::string name;
  PipelineConfig config;
  std::vector<Row> rows;
};

const std::array<const char*, 7> kTimingNames = {
    "tf_ms", "filter_ms", "ground_ms", "cluster_ms", "features_ms", "total_ms", "call_ms"};

std::array<double, 7> timings(const Row& row) {
  return {row.timing.tf_ms, row.timing.filter_ms, row.timing.ground_ms,
          row.timing.cluster_ms, row.timing.features_ms, row.timing.total_ms, row.call_ms};
}

void validate(const Row& row) {
  for (double duration : timings(row)) {
    if (!std::isfinite(duration) || duration < 0)
      throw std::runtime_error("invalid timing measurement");
  }
  const auto& result = row.result;
  if (result.points_in != kScenePoints || result.points_after_filter != kScenePoints ||
      result.points_ground != kGroundPoints || result.total_clusters != 2 ||
      result.obstacles.size() != 2)
    throw std::runtime_error("scene point/ground/obstacle count did not match the fixture");
  // One-to-one matching against independently specified ideal grid centers.
  const std::array<Eigen::Vector3f, 2> truth = {
      Eigen::Vector3f(1.995F, 0.395F, 0.425F), Eigen::Vector3f(3.99F, -0.81F, 0.375F)};
  std::array<bool, 2> used{false, false};
  for (const auto& expected : truth) {
    bool matched = false;
    for (std::size_t i = 0; i < result.obstacles.size(); ++i) {
      const auto& obstacle = result.obstacles[i];
      if (!used[i] && obstacle.centroid.allFinite() &&
          (obstacle.centroid - expected).norm() <= kCentroidTolerance) {
        used[i] = true;
        matched = true;
        break;
      }
    }
    if (!matched) throw std::runtime_error("an expected obstacle failed 3D centroid matching");
  }
}

Run measure(const Options& options, const CloudConstPtr& input, bool pcl) {
  Run run;
  run.name = pcl ? "pcl" : "hand";
  run.config.voxel_leaf_size = 0.0F;
  run.config.roi_min = Eigen::Vector3f(-2.0F, -1.6F, -0.30F);
  run.config.roi_max = Eigen::Vector3f(6.1F, 1.6F, 2.0F);
  run.config.random_seed = options.seed;
  run.config.ground_method = pcl ? "pcl_sac" : "ransac";
  run.config.cluster_method = pcl ? "pcl" : "hand";
  PerceptionPipeline pipeline(run.config);
  run.rows.reserve(options.samples);
  for (std::size_t i = 0; i < options.warmup + options.samples; ++i) {
    const auto start = Clock::now();
    auto result = pipeline.process(input);
    const double call_ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    Row row{pipeline.lastTiming(), call_ms, std::move(result)};
    validate(row);
    if (i >= options.warmup) run.rows.push_back(std::move(row));
  }
  return run;
}

void vectorJson(std::ostream& output, const Eigen::Vector3f& v) {
  output << '[' << v.x() << ',' << v.y() << ',' << v.z() << ']';
}

void configJson(std::ostream& output, const PipelineConfig& c) {
  output << "{\"voxel_leaf_size\":" << c.voxel_leaf_size << ",\"roi_min\":";
  vectorJson(output, c.roi_min);
  output << ",\"roi_max\":";
  vectorJson(output, c.roi_max);
  output << ",\"ground_method\":" << json(c.ground_method)
         << ",\"ground_distance_threshold\":" << c.ground_distance_threshold
         << ",\"ground_max_iterations\":" << c.ground_max_iterations
         << ",\"ground_angle_tol_deg\":" << c.ground_angle_tol_deg
         << ",\"ground_min_inlier_ratio\":" << c.ground_min_inlier_ratio
         << ",\"random_seed\":" << c.random_seed
         << ",\"cluster_method\":" << json(c.cluster_method)
         << ",\"cluster_tolerance\":" << c.cluster_tolerance
         << ",\"cluster_min_points\":" << c.cluster_min_points
         << ",\"cluster_max_points\":" << c.cluster_max_points
         << ",\"max_obstacles\":" << c.max_obstacles
         << ",\"min_confidence\":" << c.min_confidence << ",\"reference_origin\":";
  vectorJson(output, c.reference_origin);
  output << '}';
}

void summarize(std::ostream& output, std::vector<double> values) {
  std::sort(values.begin(), values.end());
  const auto n = values.size();
  const double median = n % 2 ? values[n / 2] : (values[n / 2 - 1] + values[n / 2]) / 2.0;
  // Nearest-rank percentile, including the single-sample case.
  const auto p95 = (95 * n + 99) / 100 - 1;
  output << "{\"median\":" << median << ",\"p95\":" << values[p95]
         << ",\"max\":" << values.back() << '}';
}

void reports(const Options& options, const Cloud& input, const std::vector<Run>& runs) {
  std::ofstream csv(options.output / "frames.csv");
  csv.exceptions(std::ios::failbit | std::ios::badbit);
  csv.imbue(std::locale::classic());
  csv << std::setprecision(17) << "implementation,sample,points_in,points_after_filter,points_ground,clusters,obstacles";
  for (const char* name : kTimingNames) csv << ',' << name;
  csv << '\n';
  for (const auto& run : runs) {
    for (std::size_t i = 0; i < run.rows.size(); ++i) {
      const auto& row = run.rows[i];
      csv << run.name << ',' << i << ',' << row.result.points_in << ','
          << row.result.points_after_filter << ',' << row.result.points_ground << ','
          << row.result.total_clusters << ',' << row.result.obstacles.size();
      for (double duration : timings(row)) csv << ',' << duration;
      csv << '\n';
    }
  }
  csv.close();

  // The summary is written last: an absent summary means an incomplete run.
  const auto temporary = options.output / "summary.json.tmp";
  std::ofstream output(temporary);
  output.exceptions(std::ios::failbit | std::ios::badbit);
  output.imbue(std::locale::classic());
  const auto kernel = runtimeKernel();
  auto lowercase_kernel = kernel;
  std::transform(lowercase_kernel.begin(), lowercase_kernel.end(), lowercase_kernel.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  output << std::setprecision(17)
         << "{\n\"schema_version\":1,\n\"complete\":true,\n\"scope\":\"synthetic_core_only\",\n"
         << "\"samples_per_implementation\":" << options.samples
         << ",\n\"warmup_per_implementation\":" << options.warmup
         << ",\n\"seed\":" << options.seed
         << ",\n\"seed_usage\":\"scene xyz noise and hand RANSAC; PCL uses its internal default seed\",\n"
         << "\"scene\":{\"id\":\"ground_two_boxes_v1\",\"points\":" << input.size()
         << ",\"ground_points\":" << kGroundPoints
         << ",\"fingerprint_fnv1a64_xyz_float32\":" << json(fingerprint(input))
         << ",\"uniform_xyz_half_width_m\":" << kNoiseHalfWidth
         << ",\"noise_rng\":\"mt19937 uint32 / 4294967295 mapped to [-half_width,+half_width]\","
         << "\"ground_grid\":{\"origin_m\":[-1,-1.5,0],\"count_xy\":[141,61],\"step_xy_m\":[0.05,0.05]},"
         << "\"box_grids\":[{\"origin_m\":[1.8,0.2,0.05],\"count_xyz\":[14,14,16],\"step_xyz_m\":[0.03,0.03,0.05]},"
         << "{\"origin_m\":[3.75,-1.05,0.05],\"count_xyz\":[17,17,14],\"step_xyz_m\":[0.03,0.03,0.05]}],"
         << "\"truth_centroids_m\":[[1.995,0.395,0.425],[3.99,-0.81,0.375]],"
         << "\"centroid_tolerance_m\":" << kCentroidTolerance << "},\n"
         << "\"environment\":{\"compiler\":" << json(NAVSENSE_COMPILER)
         << ",\"compiler_version\":" << json(NAVSENSE_COMPILER_VERSION)
         << ",\"build_type\":" << json(NAVSENSE_BUILD_TYPE)
         << ",\"system\":" << json(NAVSENSE_SYSTEM)
         << ",\"processor\":" << json(NAVSENSE_PROCESSOR)
         << ",\"git_revision_at_configure\":" << json(NAVSENSE_REVISION)
         << ",\"git_dirty_at_configure\":" << json(NAVSENSE_SOURCE_DIRTY)
         << ",\"runtime_kernel\":" << json(kernel)
         << ",\"runtime_hint\":" << json(lowercase_kernel.find("microsoft") != std::string::npos ?
                                               "WSL" : "unspecified; record host or VM separately")
         << ",\"cpp_standard\":" << __cplusplus
         << ",\"pcl_version\":" << json(PCL_VERSION_PRETTY)
         << ",\"hardware_threads\":" << std::thread::hardware_concurrency()
         << "},\n\"timing\":{\"unit\":\"ms\",\"clock\":\"steady_clock\","
         << "\"p95_method\":\"nearest_rank\",\"median_method\":\"middle_or_mean_of_two_middle\","
         << "\"total_ms\":\"pipeline process including debug cloud copies\","
         << "\"call_ms\":\"caller wall time including process return\","
         << "\"excluded\":\"input generation, validation, report I/O, TF, ROS conversion/publication\"},\n"
         << "\"run_order\":[\"hand\",\"pcl\"],\n\"runs\":[\n";
  for (std::size_t r = 0; r < runs.size(); ++r) {
    if (r) output << ",\n";
    const auto& run = runs[r];
    output << "{\"implementation\":" << json(run.name) << ",\"config\":";
    configJson(output, run.config);
    output << ",\"timing_statistics\":{";
    for (std::size_t field = 0; field < kTimingNames.size(); ++field) {
      if (field) output << ',';
      output << json(kTimingNames[field]) << ':';
      std::vector<double> values;
      values.reserve(run.rows.size());
      for (const auto& row : run.rows) values.push_back(timings(row)[field]);
      summarize(output, std::move(values));
    }
    output << "},\"validated_frames\":" << options.warmup + options.samples << '}';
  }
  output << "\n]}\n";
  output.close();
  fs::rename(temporary, options.output / "summary.json");
}
}  // namespace

int main(int argc, char** argv) {
  if (argc == 2 && std::string(argv[1]) == "--help") {
    std::cout << "benchmark_core --output-dir NEW_DIRECTORY [--samples 30] [--warmup 5] [--seed 42]\n"
              << "samples: 1..10000; warmup: 0..1000; seed: 0..4294967295\n";
    return 0;
  }
  try {
    const auto options = parse(argc, argv);
    if (!options.output.parent_path().empty()) fs::create_directories(options.output.parent_path());
    if (!fs::create_directory(options.output))
      throw std::runtime_error("output directory already exists; refusing to overwrite");
    const auto input = scene(options.seed);
    std::vector<Run> runs;
    runs.push_back(measure(options, input, false));
    runs.push_back(measure(options, input, true));
    reports(options, *input, runs);
    std::cout << "Completed synthetic core baseline: " << options.output.u8string() << '\n';
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "benchmark failed: " << error.what() << '\n';
    return 1;
  }
}
