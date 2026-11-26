#include "obstacle_perception/pipeline_config.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace obstacle_perception {
namespace {

void require(bool condition, const char* message) {
  if (!condition) {
    throw std::invalid_argument(message);
  }
}

bool finiteInRange(float value, float minimum, float maximum) {
  return std::isfinite(value) && value >= minimum && value <= maximum;
}

}  // namespace

void validatePipelineConfig(const PipelineConfig& c) {
  require(std::isfinite(c.voxel_leaf_size) && c.voxel_leaf_size >= 0.0F,
          "voxel_leaf_size must be finite and >= 0 (0 disables downsampling)");
  require(c.roi_min.allFinite(), "roi_min must contain finite coordinates");
  require(c.roi_max.allFinite(), "roi_max must contain finite coordinates");
  require((c.roi_min.array() <= c.roi_max.array()).all(),
          "roi_min must be <= roi_max on every axis");
  require(c.ground_method == "ransac" || c.ground_method == "pcl_sac" ||
              c.ground_method == "none",
          "ground_method must be ransac, pcl_sac or none");
  require(std::isfinite(c.ground_distance_threshold) &&
              c.ground_distance_threshold > 0.0F,
          "ground_distance_threshold must be finite and > 0");
  require(c.ground_max_iterations > 0, "ground_max_iterations must be > 0");
  require(std::isfinite(c.ground_angle_tol_deg) &&
              c.ground_angle_tol_deg >= 0.0F && c.ground_angle_tol_deg < 90.0F,
          "ground_angle_tol_deg must be finite and in [0, 90)");
  require(finiteInRange(c.ground_min_inlier_ratio, 0.0F, 1.0F),
          "ground_min_inlier_ratio must be finite and in [0, 1]");
  require(c.cluster_method == "hand" || c.cluster_method == "pcl",
          "cluster_method must be hand or pcl");
  require(std::isfinite(c.cluster_tolerance) && c.cluster_tolerance > 0.0F,
          "cluster_tolerance must be finite and > 0");
  require(c.cluster_min_points >= 1, "cluster_min_points must be >= 1");
  require(c.cluster_max_points >= c.cluster_min_points,
          "cluster_max_points must be >= cluster_min_points");
  require(c.max_obstacles > 0, "max_obstacles must be > 0");
  require(finiteInRange(c.min_confidence, 0.0F, 1.0F),
          "min_confidence must be finite and in [0, 1]");
  require(c.reference_origin.allFinite(), "reference_origin must be finite");
}

}  // namespace obstacle_perception
