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

#include "mqt-scpd/grid/mqt_scpd_grid_export.hpp"

#include <array>
#include <cstdint>
#include <utility>
#include <vector>

namespace mqt::scpd::grid {

/**
 * @brief The offsets of a disc of cells, and the offsets that enter the disc
 * on each step.
 *
 * A caller that stamps the disc around every cell of a path stamps the full
 * disc at the first cell only. Two consecutive cells of an eight-connected
 * path lie one step apart, so the disc of the next cell differs from the disc
 * of the last one only by a leading edge. The caller stamps that edge on each
 * step after the first.
 */
struct Stencil {
  /// A list of cell offsets, x first.
  using Offsets = std::vector<std::pair<std::int32_t, std::int32_t>>;
  /// Every offset of the disc.
  Offsets full;
  /// The offsets of the disc whose cell was not in the disc before a step of
  /// (dx, dy), indexed `[dy + 1][dx + 1]`. The entry of the zero step is
  /// empty.
  std::array<std::array<Offsets, 3>, 3> edge;
};

/**
 * @brief Returns the disc of the offsets within a distance of the center.
 * @param reach How far the disc may reach along an axis, in whole cells.
 * @param radius The distance, in cells. An offset at exactly this distance
 * lies in the disc.
 * @return The offsets in the square of @p reach cells to each side whose
 * distance from the center is at most @p radius, and the leading edge of
 * every step.
 */
[[nodiscard]] MQT_SCPD_GRID_EXPORT Stencil stencilOf(std::uint32_t reach,
                                                     double radius);

} // namespace mqt::scpd::grid
