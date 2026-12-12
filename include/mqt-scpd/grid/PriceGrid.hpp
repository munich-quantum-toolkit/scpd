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

#include <cstddef>
#include <cstdint>
#include <vector>

namespace mqt::scpd::grid {

/// A grid of prices, one per cell, that is filled whole and then written in
/// small parts, over and over.
///
/// A fill rewrites only the tiles of `TILE` by `TILE` cells that were written
/// since the fill before. A writer says which cells it may write with `mark`,
/// before the next fill. The grid keeps a second buffer for a second value: a
/// fill with the value of the other buffer swaps the two, so fills with two
/// values in turn cost what fills with one value cost.
class MQT_SCPD_GRID_EXPORT PriceGrid {
public:
  /// The side of a tile, in cells.
  static constexpr std::uint32_t TILE = 32;

  PriceGrid(std::uint32_t width, std::uint32_t height, std::uint16_t value);

  /// The prices, row by row. The vector stays the same object for the life
  /// of the grid, so a pointer to it stays valid; a fill may change the
  /// storage it holds.
  [[nodiscard]] const std::vector<std::uint16_t>& values() const {
    return values_;
  }
  /// A cell's price. A cell written through it has to lie in a box marked
  /// since the last fill.
  [[nodiscard]] std::uint16_t& operator[](const std::size_t cell) {
    return values_[cell];
  }
  [[nodiscard]] std::uint16_t operator[](const std::size_t cell) const {
    return values_[cell];
  }
  [[nodiscard]] std::size_t size() const { return values_.size(); }

  /// Every cell takes `value`.
  void fill(std::uint16_t value);

  /// Say that the cells with x in [minX, maxX] and y in [minY, maxY] may be
  /// written before the next fill. The box is cut to the grid.
  void mark(std::int64_t minX, std::int64_t minY, std::int64_t maxX,
            std::int64_t maxY);

private:
  /// What a buffer holds besides its prices: the value of its last fill and
  /// the tiles written since then, as a list and as a flag per tile.
  struct Written {
    std::uint16_t value = 0;
    std::vector<std::uint32_t> tiles;
    std::vector<std::uint8_t> flags;
  };

  /// Rewrite the written tiles of the current buffer with its value.
  void restore();

  std::uint32_t width_ = 0;
  std::uint32_t height_ = 0;
  std::uint32_t tilesX_ = 0;
  std::uint32_t tilesY_ = 0;
  std::vector<std::uint16_t> values_;
  Written written_;
  /// The second buffer, empty until a fill asks for a second value.
  std::vector<std::uint16_t> spare_;
  Written spareWritten_;
};

} // namespace mqt::scpd::grid
