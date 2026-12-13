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
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace mqt::scpd::grid {

/// The offsets of one disc of cells, and what enters it on each step.
///
/// Charging the disc around every cell of a path costs the disc for every
/// cell, and a disc of nineteen cells holds eleven hundred of them. Two
/// consecutive cells of a path differ by one step, so all but a leading edge
/// of the disc is already charged: the full disc is stamped once, at the first
/// cell, and one edge per step after that.
struct Stencil {
  using Offsets = std::vector<std::pair<std::int32_t, std::int32_t>>;
  /// Every offset of the disc.
  Offsets full;
  /// The offsets that enter the disc on a step, indexed `[dy + 1][dx + 1]`.
  std::array<std::array<Offsets, 3>, 3> edge;
};

/**
 * @brief The disc of the offsets within a distance of the centre.
 * @param reach How far the disc may reach along an axis, in whole cells.
 * @param radius The distance, in cells. An offset at exactly this distance is
 * in the disc. Not above `reach`.
 * @return The offsets in the square `reach` cells to either side whose
 * distance from the centre is at most `radius`, and the edge of every step.
 */
[[nodiscard]] MQT_SCPD_GRID_EXPORT Stencil stencilOf(std::uint32_t reach,
                                                     double radius);

/**
 * @brief Apply something to every cell of a disc around every cell of a path,
 * once per step: the full disc at the first cell and the leading edge of the
 * disc at each step after it.
 *
 * A cell equal to the one before it is skipped, and after a step of more than
 * one cell along an axis the full disc is applied again.
 *
 * @param path The cells of the path: anything with an `x` and a `y`.
 * @param stencil The disc.
 * @param width The number of columns of the grid. Cells off the grid are
 * skipped.
 * @param height The number of rows of the grid.
 * @param apply Called with the x and the y of every cell, as `std::int64_t`.
 */
template <typename Cell, typename Apply>
void alongDisc(const std::span<const Cell> path, const Stencil& stencil,
               const std::int64_t width, const std::int64_t height,
               Apply&& apply) {
  const auto stamp = [&](const Stencil::Offsets& offsets, const std::int64_t cx,
                         const std::int64_t cy) {
    for (const auto& [dx, dy] : offsets) {
      const auto x = cx + dx;
      const auto y = cy + dy;
      if (x >= 0 && y >= 0 && x < width && y < height) {
        apply(x, y);
      }
    }
  };
  bool started = false;
  std::int64_t lastX = 0;
  std::int64_t lastY = 0;
  for (const auto& cell : path) {
    const auto x = static_cast<std::int64_t>(cell.x);
    const auto y = static_cast<std::int64_t>(cell.y);
    if (started) {
      const auto sx = x - lastX;
      const auto sy = y - lastY;
      if (sx == 0 && sy == 0) {
        continue;
      }
      if (sx >= -1 && sx <= 1 && sy >= -1 && sy <= 1) {
        stamp(stencil.edge[static_cast<std::size_t>(sy + 1)]
                          [static_cast<std::size_t>(sx + 1)],
              x, y);
        lastX = x;
        lastY = y;
        continue;
      }
    }
    stamp(stencil.full, x, y);
    started = true;
    lastX = x;
    lastY = y;
  }
}

/**
 * @brief Call `visit` with every run of a path whose discs may reach a box.
 *
 * A run is a longest stretch of consecutive cells of the path that lie at
 * most `reach` cells from the box along each axis. A disc that reaches no
 * farther than `reach` along an axis holds no cell of the box around any
 * other cell of the path. So `alongDisc` along every run applies to each cell
 * of the box as often as `alongDisc` along the whole path does: where the
 * path steps into a run, the whole path applies the leading edge of the disc
 * and the run the full disc, and the two differ only by cells of a disc that
 * misses the box. A cell outside the box may be applied to more often or less
 * often.
 *
 * @param path The cells of the path: anything with an `x` and a `y`.
 * @param reach How far the disc reaches along an axis, in cells.
 * @param minX The box: the cells with `minX <= x <= maxX` and
 * `minY <= y <= maxY`.
 * @param minY See `minX`.
 * @param maxX See `minX`.
 * @param maxY See `minX`.
 * @param visit Called in the order of the path with the index of the first
 * cell of every run and one past the index of its last cell.
 */
template <typename Cell, typename Visit>
void forEachRunNear(const std::span<const Cell> path, const std::int64_t reach,
                    const std::int64_t minX, const std::int64_t minY,
                    const std::int64_t maxX, const std::int64_t maxY,
                    Visit&& visit) {
  const auto near = [&](const Cell& cell) {
    const auto x = static_cast<std::int64_t>(cell.x);
    const auto y = static_cast<std::int64_t>(cell.y);
    return x >= minX - reach && x <= maxX + reach && y >= minY - reach &&
           y <= maxY + reach;
  };
  std::size_t at = 0;
  while (at < path.size()) {
    if (!near(path[at])) {
      ++at;
      continue;
    }
    auto end = at + 1;
    while (end < path.size() && near(path[end])) {
      ++end;
    }
    visit(at, end);
    at = end;
  }
}

} // namespace mqt::scpd::grid
