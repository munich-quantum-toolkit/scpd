/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/pipeline/EdgeBox.hpp"

#include "mqt-scpd/grid/BitGrid.hpp"
#include "mqt-scpd/pipeline/BandWalk.hpp"

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>

namespace mqt::scpd::pipeline {

namespace {

/// The bits of the cells `from` to `to` of a word whose first cell is `x`,
/// all three columns of one row and `from` at most `to`.
[[nodiscard]] std::uint64_t columnsOf(const std::int64_t from,
                                      const std::int64_t to,
                                      const std::int64_t x) {
  return (~std::uint64_t{0} >> (63 - (to - from))) << (from - x);
}

} // namespace

void writeEdgeBox(grid::BitGrid& corridor, const BandWalk::Box& box,
                  const EdgeBoxClosed& closed) {
  const auto width = static_cast<std::int64_t>(corridor.width());
  const auto height = static_cast<std::int64_t>(corridor.height());
  const auto row = [width](const std::int64_t y, const std::int64_t x) {
    return static_cast<std::size_t>((y * width) + x);
  };
  corridor.setRange(0, row(box.minY, 0));
  corridor.setRange(row(box.maxY + 1, 0), row(height, 0));
  const auto& held = closed.held;
  for (std::int64_t y = box.minY; y <= box.maxY; ++y) {
    corridor.setRange(row(y, 0), row(y, box.minX));
    corridor.setRange(row(y, box.maxX + 1), row(y + 1, 0));
    const bool rowHeld =
        !held.has_value() || (y >= held->minY && y <= held->maxY);
    for (std::int64_t x = box.minX; x <= box.maxX; x += 64) {
      const auto first = row(y, x);
      const auto last = std::min(x + 63, box.maxX);
      const auto cells = columnsOf(x, last, x);
      std::uint64_t shut = 0;
      for (const auto* grid : closed.grids) {
        if (grid != nullptr) {
          shut |= grid->bitsAt(first);
        }
      }
      if (held.has_value()) {
        const auto from = std::max(x, held->minX);
        const auto to = std::min(last, held->maxX);
        shut |=
            rowHeld && from <= to ? ~columnsOf(from, to, x) : ~std::uint64_t{0};
      }
      if (closed.keepOut != nullptr) {
        for (auto kept = closed.keepOut->bitsAt(first) & cells & ~shut;
             kept != 0; kept &= kept - 1) {
          const auto k = std::countr_zero(kept);
          if (!closed.exempt || !closed.exempt(x + k, y)) {
            shut |= std::uint64_t{1} << k;
          }
        }
      }
      corridor.setBits(first, shut & cells);
      corridor.setBits(first, ~shut & cells, false);
    }
  }
}

} // namespace mqt::scpd::pipeline
