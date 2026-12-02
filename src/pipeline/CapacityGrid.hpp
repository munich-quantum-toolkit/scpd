/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#pragma once

#include "mqt-scpd/flatbuffers/geometry.hpp"
#include "mqt-scpd/grid/GridMetrics.hpp"
#include "mqt-scpd/grid/Watershed.hpp"
#include "mqt-scpd/pipeline/CapacityPlanner.hpp"
#include "mqt-scpd/pipeline/Report.hpp"
#include "mqt-scpd/pipeline/Stages.hpp"

#include <cstdint>
#include <string_view>
#include <vector>

namespace mqt::scpd::pipeline {

/// Checks a partition label before narrowing it to the grid label type.
[[nodiscard]] grid::PartitionLabel checkedPartitionLabel(std::uint32_t label);

/// Converts a layout point to corner coordinates and checks the grid bounds.
[[nodiscard]] grid::Point
checkedCorner(const grid::GridMetrics& grid,
              const flatbuffers::geometry::Point& point, std::string_view kind);

/// Checks that the saved grid and blocked cells match the current scene.
void requireCapacityGrid(const CapacityPlanT& plan, const CapacityScene& scene);

/// Rasterizes the checked partition outlines on the detail grid.
[[nodiscard]] std::vector<grid::PartitionLabel>
partitionLabelsOf(const CapacityPlanT& plan, const grid::GridMetrics& detail,
                  const Report& report);

} // namespace mqt::scpd::pipeline
