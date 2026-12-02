/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "CapacityGrid.hpp"

#include "mqt-scpd/flatbuffers/artifacts.hpp"
#include "mqt-scpd/flatbuffers/geometry.hpp"
#include "mqt-scpd/grid/BitGrid.hpp"
#include "mqt-scpd/grid/GridMetrics.hpp"
#include "mqt-scpd/grid/Partitions.hpp"
#include "mqt-scpd/grid/Watershed.hpp"
#include "mqt-scpd/pipeline/CapacityPlanner.hpp"
#include "mqt-scpd/pipeline/Report.hpp"
#include "mqt-scpd/pipeline/Stages.hpp"

#include <cstdint>
#include <format>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <vector>

namespace mqt::scpd::pipeline {

grid::PartitionLabel checkedPartitionLabel(const std::uint32_t label) {
  if (label < grid::FIRST_PARTITION_LABEL ||
      label >= std::numeric_limits<grid::PartitionLabel>::max()) {
    throw std::invalid_argument(
        std::format("partition label {} of the capacity plan is outside the "
                    "supported range",
                    label));
  }
  return static_cast<grid::PartitionLabel>(label);
}

grid::Point checkedCorner(const grid::GridMetrics& grid,
                          const flatbuffers::geometry::Point& point,
                          const std::string_view kind) {
  const auto corner = grid::layoutToCorner(grid, point);
  // Leave room for round-off at the grid edges.
  if (corner.x() > -0.5 && corner.x() < grid.width + 0.5 && corner.y() > -0.5 &&
      corner.y() < grid.height + 0.5) {
    return corner;
  }
  throw std::invalid_argument(
      std::format("the capacity plan has a {} outside the detail grid", kind));
}

void requireCapacityGrid(const CapacityPlanT& plan,
                         const CapacityScene& scene) {
  const auto& detail = scene.detail;
  const auto* extent = plan.detail_grid.get();
  if (extent == nullptr) {
    throw std::invalid_argument("the capacity plan has no detail grid");
  }
  if (extent->width != detail.width || extent->height != detail.height ||
      extent->origin != detail.origin ||
      extent->cell_width != detail.cellWidth ||
      extent->cell_height != detail.cellHeight) {
    throw std::invalid_argument(std::format(
        "the capacity plan was made on a detail grid of {}x{} cells of "
        "{:.6g}x{:.6g} and the configuration asks for {}x{} cells of "
        "{:.6g}x{:.6g}",
        extent->width, extent->height, extent->cell_width, extent->cell_height,
        detail.width, detail.height, detail.cellWidth, detail.cellHeight));
  }
  if (plan.blocked_words != scene.blocked.words()) {
    throw std::invalid_argument(
        "the blocked cells of the capacity plan do not match the chip and "
        "configuration; run the capacity step again");
  }
}

std::vector<grid::PartitionLabel>
partitionLabelsOf(const CapacityPlanT& plan, const grid::GridMetrics& detail,
                  const Report& report) {
  const auto progress = [&] {
    report.progress("rasterizing the partitions", "", 0, 0);
  };
  std::vector<grid::PartitionOutline> outlines;
  for (const auto& partition : plan.partitions) {
    if (partition == nullptr) {
      throw std::invalid_argument("the capacity plan has a missing partition");
    }
    const auto label = checkedPartitionLabel(partition->label);
    for (const auto& ring : partition->outlines) {
      if (ring == nullptr) {
        throw std::invalid_argument(
            std::format("partition {} has a missing outline", label));
      }
      grid::PartitionOutline outline{.label = label, .ring = {}};
      outline.ring.reserve(ring->vertices.size());
      for (const auto& vertex : ring->vertices) {
        if (outline.ring.size() % 1024 == 0) {
          progress();
        }
        outline.ring.push_back(
            checkedCorner(detail, vertex, "partition outline"));
      }
      outlines.push_back(std::move(outline));
    }
  }
  return grid::rasterizePartitions(outlines, detail, progress);
}

} // namespace mqt::scpd::pipeline
