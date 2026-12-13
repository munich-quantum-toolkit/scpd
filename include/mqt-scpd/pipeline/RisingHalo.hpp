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

#include "mqt-scpd/pipeline/BandWalk.hpp"
#include "mqt-scpd/pipeline/mqt_scpd_pipeline_export.hpp"
#include "mqt-scpd/routing/Path.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace mqt::scpd::pipeline {

/// The cells a rising halo prices beyond a way, on each side of it, and
/// their prices (`risingHaloOf`).
///
/// The feedline pass of the Final stage prices the room past a wire it let
/// go of: a way that crosses the wire pays, and pays more the farther it runs
/// from the wire. Only the side of the way that the wire being drawn does not
/// lie on is priced, so the halo holds both sides and the caller takes one.
struct MQT_SCPD_PIPELINE_EXPORT RisingHalo {
  /// The side of the way left of its heading, and the side right of it.
  static constexpr std::size_t LEFT = 0;
  static constexpr std::size_t RIGHT = 1;

  /// The box of the way grown by the reach and cut to the grid.
  BandWalk::Box box;
  /// The cells of each side, as row-major grid indices in ascending order.
  std::array<std::vector<std::uint32_t>, 2> cells;
  /// The price of each cell of `cells`, in the same order.
  std::array<std::vector<std::uint16_t>, 2> prices;
  /// The box of the cells of each side; empty when the side has none.
  std::array<BandWalk::Box, 2> boxes;

  /// +1 when the cell with the row-major grid index `cell` lies left of the
  /// way, -1 when it lies right of it, and 0 when it lies on neither side.
  [[nodiscard]] int sideOf(std::uint32_t cell) const;
};

/**
 * @brief The rising halo of a way: the cells within the reach of it on each
 * side, priced from `base` at the way to `peak` at the reach.
 *
 * The cells of the way are the cells of the straight lines between its
 * consecutive points (`grid::lineCells`), and each takes the heading of the
 * last line through it. The side of a cell is the side of the way at the
 * nearest cell of the way, as the feature transform over the box of the halo
 * names it (`grid::nearestBlocked`): left of that cell's heading or right of
 * it. A cell on the way, a cell whose nearest cell of the way is an end of
 * the way, a cell in line with that cell's heading, and a cell farther than
 * `reach` from the way lie on neither side. A cell at the distance `d` costs
 * `base + (peak - min(peak, base)) * d / reach`, rounded to the nearest whole
 * number with a half away from zero.
 *
 * @param way The way. With fewer than two points the halo holds no cell.
 * @param width The number of columns of the grid. Every point of the way lies
 * on the grid.
 * @param height The number of rows of the grid.
 * @param reach How far the halo reaches from the way, in cells.
 * @param base The price at the way.
 * @param peak The price at the reach.
 */
[[nodiscard]] MQT_SCPD_PIPELINE_EXPORT RisingHalo
risingHaloOf(std::span<const routing::PathPoint> way, std::uint32_t width,
             std::uint32_t height, std::uint32_t reach, std::uint16_t base,
             std::uint16_t peak);

} // namespace mqt::scpd::pipeline
