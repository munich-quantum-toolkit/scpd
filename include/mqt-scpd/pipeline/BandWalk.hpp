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

#include "mqt-scpd/grid/BitGrid.hpp"
#include "mqt-scpd/pipeline/mqt_scpd_pipeline_export.hpp"
#include "mqt-scpd/routing/Path.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace mqt::scpd::pipeline {

/// The band of a way: the cells of a box that are not closed and that a walk
/// of at most `reach` steps from a cell of the way reaches, each step onto one
/// of the eight neighbours and over such cells only.
///
/// This is the prototype's `expand_path`, the corridor a search of the Final
/// stage may enter: it follows the way rather than boxing it and does not
/// reach around an obstacle. The walk is breadth-first, level by level, over a
/// byte map of the box with a border of closed cells round it, so that no step
/// needs a bounds check. It enters every cell at the least number of steps, so
/// a cell entered from a neighbour is not offered the three cells that
/// neighbour touches: each is closed or was entered a level earlier at the
/// latest. The closed cells go into the byte map a word at a time and the open
/// cells come out of it the same way.
///
/// A walk of the same way with the same reach over the same closed cells of
/// the same box gives the same band, so `open` does not walk it again: it
/// opens the cells of the last walk once more. The relaxation levels of the
/// Final stage build the band of one wire up to nine times in a row.
class MQT_SCPD_PIPELINE_EXPORT BandWalk {
public:
  /// A box of grid cells: the cells with `minX <= x <= maxX` and
  /// `minY <= y <= maxY`. A box whose maximum lies below its minimum on an
  /// axis holds no cell.
  struct Box {
    std::int64_t minX = 0;
    std::int64_t minY = 0;
    std::int64_t maxX = -1;
    std::int64_t maxY = -1;
    [[nodiscard]] bool empty() const { return maxX < minX || maxY < minY; }
    [[nodiscard]] bool operator==(const Box&) const = default;
  };

  /// Walks the band of `way` within `box` and opens its cells in `corridor`,
  /// where a set bit closes a cell.
  ///
  /// A cell is closed to the walk where `blocked` is set, and where `bodies`
  /// is set when it is given. Every cell of `box` lies in the grids, which
  /// are of one size. Under `depths` every cell of the box that the walk
  /// does not enter is at zero steps (`depthAt`).
  ///
  /// @return The box of the cells opened; empty when none.
  Box open(const grid::BitGrid& blocked, const grid::BitGrid* bodies,
           const Box& box, const routing::Path& way, std::uint32_t reach,
           bool depths, grid::BitGrid& corridor);

  /// The steps from the way at which the last walk entered a cell of its
  /// box, or none for a cell outside the box.
  [[nodiscard]] std::optional<std::uint32_t>
  depthAt(const routing::PathPoint& at) const;

  /// Calls `visit(cell)` with the row-major grid index of every cell the
  /// last walk entered more than `limit` steps from the way, level by level.
  template <typename Visit>
  void forEachBeyond(const std::uint32_t limit, Visit&& visit) const {
    if (limit >= levelEnds_.size()) {
      return;
    }
    for (auto at = static_cast<std::size_t>(levelEnds_[limit]); at < entered_;
         ++at) {
      visit(gridCellOf(queue_[at] >> 4U));
    }
  }

  /// How many cells the last walk entered.
  [[nodiscard]] std::size_t entered() const { return entered_; }

private:
  /// Fills `chunks_` with the closed cells of `box`, a word for every run of
  /// 64 cells of a row.
  void readChunks(const grid::BitGrid& blocked, const grid::BitGrid* bodies,
                  const Box& box);
  /// The walk itself, over the closed cells of `chunks_`.
  void walk(const routing::Path& way, std::uint32_t reach, bool depths);
  /// Opens the cells the last walk entered in `corridor`.
  [[nodiscard]] Box openEntered(grid::BitGrid& corridor) const;
  /// The row-major grid index of a cell of the byte map.
  [[nodiscard]] std::size_t gridCellOf(std::size_t index) const;

  /// The grid the walk ran on, its box and the stride of its byte map: the
  /// columns of the box and its border.
  std::uint32_t gridWidth_ = 0;
  Box box_;
  std::size_t stride_ = 0;
  /// The cells of the box with their border: free, entered or closed.
  std::vector<std::uint8_t> cells_;
  /// The steps at which the walk entered each cell of `cells_`.
  std::vector<std::uint16_t> depths_;
  /// The cells the walk entered, in order, each as its index in `cells_`
  /// and the step back onto the neighbour it was entered from: the first
  /// `entered_` entries. The vector only grows, so that no walk clears it.
  std::vector<std::uint32_t> queue_;
  std::size_t entered_ = 0;
  /// How many cells the walk entered at most `d` steps from the way, for
  /// every `d` up to its reach.
  std::vector<std::uint32_t> levelEnds_;

  /// What the last walk read: the closed cells of the box, a word for every
  /// run of 64 cells of a row with the cells past the box clear, the way and
  /// the reach; and whether it left the depths of the cells it did not
  /// enter at zero. `chunks_` holds the words of the walk asked for now.
  std::vector<std::uint64_t> chunks_;
  std::vector<std::uint64_t> walkedChunks_;
  routing::Path walkedWay_;
  std::uint32_t walkedReach_ = 0;
  bool walkedDepths_ = false;
  bool walked_ = false;
};

} // namespace mqt::scpd::pipeline
