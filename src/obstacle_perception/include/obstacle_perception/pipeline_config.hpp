#pragma once

#include "obstacle_perception/types.hpp"

namespace obstacle_perception {

// Throws std::invalid_argument with the offending parameter name on failure.
// Validate before constructing modules or replacing an active configuration.
void validatePipelineConfig(const PipelineConfig& config);

}  // namespace obstacle_perception
