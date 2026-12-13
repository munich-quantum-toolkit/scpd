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

#include <algorithm>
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

/**
 * @brief The cells within the discs around the cells of a path, as runs along
 * the rows of the grid, each cell once.
 *
 * `alongDisc` reaches a cell once for every step whose disc newly holds it,
 * so a cell that two parts of a path come near is reached twice. A cover
 * reaches every cell that some disc holds exactly once: it grows a run per row
 * from the discs of consecutive cells of the path and joins the runs of a row
 * that meet. The memory of the runs stays with the cover, so a later call
 * allocates little.
 */
class MQT_SCPD_GRID_EXPORT DiscCover {
public:
  /// The cells of row `y` with `from <= x <= to`.
  struct Run {
    std::int64_t y = 0;
    std::int64_t from = 0;
    std::int64_t to = -1;
    [[nodiscard]] bool empty() const { return to < from; }
  };

  /// The cover of the disc of `stencil`.
  explicit DiscCover(const Stencil& stencil);

  /**
   * @brief Call `visit` with every run of cells of a grid that lie within the
   * disc around some cell of a path.
   *
   * Each such cell lies in exactly one run. The runs come row by row from the
   * top and along a row from the left, and no two runs of a row meet.
   *
   * @param path The cells of the path: anything with an `x` and a `y`, in
   * any order.
   * @param width The number of columns of the grid. Cells off the grid are
   * left out.
   * @param height The number of rows of the grid.
   * @param visit Called with each `Run`.
   */
  template <typename Cell, typename Visit>
  void forEachRun(std::span<const Cell> path, std::int64_t width,
                  std::int64_t height, Visit&& visit);

private:
  /// The disc as runs of offsets, a run per row of offsets: `y` is the
  /// offset across the rows, `from` and `to` along them.
  std::vector<Run> disc_;
  /// How far the disc reaches across the rows.
  std::int64_t reach_ = 0;
  /// Per row the discs of the path reach, the run it grows.
  std::vector<Run> open_;
  /// The runs a run of another place in the row cut off, row by row.
  std::vector<Run> cut_;
};

template <typename Cell, typename Visit>
void DiscCover::forEachRun(const std::span<const Cell> path,
                           const std::int64_t width, const std::int64_t height,
                           Visit&& visit) {
  if (path.empty() || disc_.empty() || width <= 0 || height <= 0) {
    return;
  }
  auto top = static_cast<std::int64_t>(path.front().y);
  auto bottom = top;
  for (const auto& cell : path) {
    top = std::min(top, static_cast<std::int64_t>(cell.y));
    bottom = std::max(bottom, static_cast<std::int64_t>(cell.y));
  }
  top = std::max<std::int64_t>(0, top - reach_);
  bottom = std::min(height - 1, bottom + reach_);
  if (top > bottom) {
    return;
  }
  open_.assign(static_cast<std::size_t>(bottom - top + 1), Run{});
  cut_.clear();
  // The disc of each cell grows the run of every row it reaches, where the
  // two meet; where they do not, the run grown so far is cut off and the
  // disc starts a new one.
  for (const auto& cell : path) {
    const auto x = static_cast<std::int64_t>(cell.x);
    const auto y = static_cast<std::int64_t>(cell.y);
    for (const auto& part : disc_) {
      const auto row = y + part.y;
      if (row < top || row > bottom) {
        continue;
      }
      const auto from = std::max<std::int64_t>(0, x + part.from);
      const auto to = std::min(width - 1, x + part.to);
      if (from > to) {
        continue;
      }
      auto& open = open_[static_cast<std::size_t>(row - top)];
      if (!open.empty() && from <= open.to + 1 && to + 1 >= open.from) {
        open.from = std::min(open.from, from);
        open.to = std::max(open.to, to);
        continue;
      }
      if (!open.empty()) {
        cut_.push_back(open);
      }
      open = {.y = row, .from = from, .to = to};
    }
  }
  // Each row's runs in order along it, the runs that meet joined.
  std::ranges::sort(cut_, [](const Run& a, const Run& b) {
    return a.y != b.y ? a.y < b.y : a.from < b.from;
  });
  Run joined;
  const auto take = [&](const Run& run) {
    if (!joined.empty() && run.from <= joined.to + 1) {
      joined.to = std::max(joined.to, run.to);
      return;
    }
    if (!joined.empty()) {
      visit(joined);
    }
    joined = run;
  };
  std::size_t next = 0;
  for (auto row = top; row <= bottom; ++row) {
    auto open = open_[static_cast<std::size_t>(row - top)];
    for (; next < cut_.size() && cut_[next].y == row; ++next) {
      if (!open.empty() && open.from < cut_[next].from) {
        take(open);
        open = {};
      }
      take(cut_[next]);
    }
    if (!open.empty()) {
      take(open);
    }
    if (!joined.empty()) {
      visit(joined);
      joined = {};
    }
  }
}

} // namespace mqt::scpd::grid
