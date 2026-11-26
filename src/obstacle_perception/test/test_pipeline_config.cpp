#include <gtest/gtest.h>

#include <functional>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "obstacle_perception/pipeline_config.hpp"

namespace {

using obstacle_perception::PipelineConfig;
using obstacle_perception::validatePipelineConfig;

void expectRejected(const PipelineConfig& config, const std::string& field) {
  try {
    validatePipelineConfig(config);
    FAIL() << "Accepted invalid " << field;
  } catch (const std::invalid_argument& error) {
    EXPECT_NE(std::string(error.what()).find(field), std::string::npos)
        << "The diagnostic should identify the invalid parameter: " << error.what();
  }
}

TEST(PipelineConfig, AcceptsDefaultsAndSupportedMethods) {
  PipelineConfig config;
  EXPECT_NO_THROW(validatePipelineConfig(config));
  for (const auto* ground : {"ransac", "pcl_sac", "none"}) {
    for (const auto* cluster : {"hand", "pcl"}) {
      config.ground_method = ground;
      config.cluster_method = cluster;
      EXPECT_NO_THROW(validatePipelineConfig(config));
    }
  }
}

TEST(PipelineConfig, AcceptsExplicitBoundaryValues) {
  PipelineConfig config;
  config.voxel_leaf_size = 0.0F;
  config.roi_min = config.roi_max;
  config.ground_angle_tol_deg = 0.0F;
  config.ground_min_inlier_ratio = 0.0F;
  config.ground_max_iterations = 1;
  config.cluster_min_points = 1;
  config.cluster_max_points = 1;
  config.max_obstacles = 1;
  config.min_confidence = 0.0F;
  config.random_seed = std::numeric_limits<uint32_t>::max();
  EXPECT_NO_THROW(validatePipelineConfig(config));
  config.ground_min_inlier_ratio = 1.0F;
  config.min_confidence = 1.0F;
  EXPECT_NO_THROW(validatePipelineConfig(config));
}

TEST(PipelineConfig, RejectsInvalidRangesAndMethodTypos) {
  struct InvalidCase {
    const char* field;
    std::function<void(PipelineConfig&)> change;
  };
  const std::vector<InvalidCase> cases{
      {"voxel_leaf_size", [](auto& c) { c.voxel_leaf_size = -0.01F; }},
      {"roi_min", [](auto& c) { c.roi_min.y() = c.roi_max.y() + 1.0F; }},
      {"ground_method", [](auto& c) { c.ground_method = "RANSAC"; }},
      {"cluster_method", [](auto& c) { c.cluster_method = "hands"; }},
      {"ground_distance_threshold", [](auto& c) { c.ground_distance_threshold = 0.0F; }},
      {"ground_distance_threshold", [](auto& c) { c.ground_distance_threshold = -0.1F; }},
      {"ground_max_iterations", [](auto& c) { c.ground_max_iterations = 0; }},
      {"ground_max_iterations", [](auto& c) { c.ground_max_iterations = -1; }},
      {"ground_angle_tol_deg", [](auto& c) { c.ground_angle_tol_deg = -1.0F; }},
      {"ground_angle_tol_deg", [](auto& c) { c.ground_angle_tol_deg = 90.0F; }},
      {"ground_min_inlier_ratio", [](auto& c) { c.ground_min_inlier_ratio = -0.01F; }},
      {"ground_min_inlier_ratio", [](auto& c) { c.ground_min_inlier_ratio = 1.01F; }},
      {"cluster_tolerance", [](auto& c) { c.cluster_tolerance = 0.0F; }},
      {"cluster_tolerance", [](auto& c) { c.cluster_tolerance = -0.1F; }},
      {"cluster_min_points", [](auto& c) { c.cluster_min_points = 0; }},
      {"cluster_max_points", [](auto& c) { c.cluster_max_points = 14; }},
      {"max_obstacles", [](auto& c) { c.max_obstacles = 0; }},
      {"max_obstacles", [](auto& c) { c.max_obstacles = -1; }},
      {"min_confidence", [](auto& c) { c.min_confidence = -0.1F; }},
      {"min_confidence", [](auto& c) { c.min_confidence = 1.1F; }},
  };
  for (const auto& item : cases) {
    SCOPED_TRACE(item.field);
    PipelineConfig config;
    item.change(config);
    expectRejected(config, item.field);
  }
}

TEST(PipelineConfig, RejectsAllNonFiniteScalarParameters) {
  struct Field {
    const char* name;
    float PipelineConfig::*member;
  };
  const Field fields[]{
      {"voxel_leaf_size", &PipelineConfig::voxel_leaf_size},
      {"ground_distance_threshold", &PipelineConfig::ground_distance_threshold},
      {"ground_angle_tol_deg", &PipelineConfig::ground_angle_tol_deg},
      {"ground_min_inlier_ratio", &PipelineConfig::ground_min_inlier_ratio},
      {"cluster_tolerance", &PipelineConfig::cluster_tolerance},
      {"min_confidence", &PipelineConfig::min_confidence},
  };
  for (const auto& field : fields) {
    for (float value : {std::numeric_limits<float>::quiet_NaN(),
                        std::numeric_limits<float>::infinity(),
                        -std::numeric_limits<float>::infinity()}) {
      SCOPED_TRACE(field.name);
      PipelineConfig config;
      config.*(field.member) = value;
      expectRejected(config, field.name);
    }
  }
}

TEST(PipelineConfig, RejectsNonFiniteCoordinatesOnEveryAxis) {
  struct Field {
    const char* name;
    Eigen::Vector3f PipelineConfig::*member;
  };
  const Field fields[]{
      {"roi_min", &PipelineConfig::roi_min},
      {"roi_max", &PipelineConfig::roi_max},
      {"reference_origin", &PipelineConfig::reference_origin},
  };
  for (const auto& field : fields) {
    for (int axis = 0; axis < 3; ++axis) {
      for (float value : {std::numeric_limits<float>::quiet_NaN(),
                          std::numeric_limits<float>::infinity(),
                          -std::numeric_limits<float>::infinity()}) {
        SCOPED_TRACE(field.name);
        SCOPED_TRACE(axis);
        PipelineConfig config;
        (config.*(field.member))[axis] = value;
        expectRejected(config, field.name);
      }
    }
  }
}

}  // namespace
