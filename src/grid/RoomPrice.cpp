/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/grid/RoomPrice.hpp"

#include "mqt-scpd/grid/BitGrid.hpp"
#include "mqt-scpd/grid/PriceGrid.hpp"

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <utility>
#include <vector>

namespace mqt::scpd::grid {

void priceRoom(const BitGrid& closed, const std::int64_t minX,
               const std::int64_t minY, const std::int64_t maxX,
               const std::int64_t maxY, const std::uint8_t price,
               RoomFields& fields, PriceGrid& prices) {
  if (minX > maxX || minY > maxY) {
    return;
  }
  const auto width = static_cast<std::int64_t>(closed.width());
  const auto height = static_cast<std::int64_t>(closed.height());
  if (minX < 0 || minY < 0 || maxX >= width || maxY >= height) {
    throw std::invalid_argument(
        "priceRoom: the box does not lie inside the grid");
  }
  if (prices.size() != closed.size()) {
    throw std::invalid_argument(
        "priceRoom: the prices do not hold a price per cell of the grid");
  }
  constexpr std::int32_t FAR = 1000000;
  // Every pass below reads and writes the box alone, so the two fields are
  // sized once and set inside the box only.
  fields.wall.resize(closed.size());
  fields.middle.resize(closed.size());
  const auto rowOf = [width](std::vector<std::int32_t>& field,
                             const std::int64_t y) {
    return field.data() + static_cast<std::size_t>(y * width);
  };

  // Per row of the box, the first and the last open cell inside its
  // border, or none. Every other cell of the row is a wall, which no pass
  // changes, so the passes start at the wall before the first open cell
  // and stop at the wall after the last: the fields come out as the passes
  // over the whole box give them. A band that runs at a slant across the
  // chip opens a small share of its box.
  auto& first = fields.first;
  auto& last = fields.last;
  const auto rows = static_cast<std::size_t>(maxY - minY + 1);
  first.assign(rows, maxX);
  last.assign(rows, minX);
  bool anyOpen = false;
  for (std::int64_t y = minY + 1; y < maxY; ++y) {
    auto& from = first[static_cast<std::size_t>(y - minY)];
    auto& to = last[static_cast<std::size_t>(y - minY)];
    auto cell = static_cast<std::size_t>((y * width) + minX + 1);
    for (std::int64_t x = minX + 1; x < maxX; x += 64, cell += 64) {
      const auto count = std::min<std::int64_t>(64, maxX - x);
      auto open = ~closed.bitsAt(cell);
      if (count < 64) {
        open &= (std::uint64_t{1} << static_cast<unsigned>(count)) - 1U;
      }
      if (open == 0) {
        continue;
      }
      if (from == maxX) {
        from = x + std::countr_zero(open);
      }
      to = x + 63 - std::countl_zero(open);
    }
    anyOpen = anyOpen || from <= to;
  }
  if (!anyOpen) {
    return;
  }

  // A row is read from the wall before the first open cell of the rows
  // beside it to the wall after their last, so it is set that far.
  const auto spanOf = [&](const std::int64_t y) {
    std::pair<std::int64_t, std::int64_t> span{maxX + 1, minX - 1};
    for (auto row = std::max(minY, y - 1); row <= std::min(maxY, y + 1);
         ++row) {
      const auto at = static_cast<std::size_t>(row - minY);
      if (first[at] <= last[at]) {
        span.first = std::min(span.first, first[at] - 1);
        span.second = std::max(span.second, last[at] + 1);
      }
    }
    return span;
  };
  for (std::int64_t y = minY; y <= maxY; ++y) {
    const auto [from, to] = spanOf(y);
    if (from > to) {
      continue;
    }
    auto* const wall = rowOf(fields.wall, y);
    auto* const middle = rowOf(fields.middle, y);
    const bool edge = y == minY || y == maxY;
    auto cell = static_cast<std::size_t>((y * width) + from);
    for (std::int64_t x = from; x <= to; x += 64, cell += 64) {
      const auto bits = closed.bitsAt(cell);
      const auto count = std::min<std::int64_t>(64, to + 1 - x);
      for (std::int64_t k = 0; k < count; ++k) {
        const bool border = edge || x + k == minX || x + k == maxX;
        wall[x + k] = (((bits >> k) & 1U) != 0U || border) ? 0 : FAR;
        middle[x + k] = FAR;
      }
    }
  }

  // The two chamfer passes over a field, down the box and then up it:
  // every cell takes the least of its own value and one more than each of
  // the four neighbours before it in the pass, except a wall under the
  // middle distance, which keeps its own. The three neighbours in the row
  // before go into `least` in one sweep along the row, which the compiler
  // runs several cells at once, and the one beside comes in on a second
  // sweep, cell after cell, which carries the last value along rather
  // than reading it back. A wall of the wall distance needs no exception:
  // it holds 0, and nothing is less.
  fields.least.resize(static_cast<std::size_t>(width));
  auto* const least = fields.least.data();
  const auto sweep = [&](const std::int64_t y, std::int32_t* const row,
                         const std::int32_t* const before,
                         const std::int32_t* const walls, const bool down) {
    const auto from = first[static_cast<std::size_t>(y - minY)];
    const auto to = last[static_cast<std::size_t>(y - minY)];
    if (from > to) {
      return;
    }
    for (std::int64_t x = from; x <= to; ++x) {
      least[x] = std::min({before[x - 1], before[x], before[x + 1]}) + 1;
    }
    const std::int64_t by = down ? 1 : -1;
    const auto start = down ? from : to;
    auto carried = row[start - by];
    for (std::int64_t x = start; x >= from && x <= to; x += by) {
      const auto own = row[x];
      const auto lowest = std::min({own, least[x], carried + 1});
      carried = walls != nullptr && walls[x] == 0 ? own : lowest;
      row[x] = carried;
    }
  };
  const auto chamfer = [&](std::vector<std::int32_t>& field,
                           const bool middle) {
    for (std::int64_t y = minY + 1; y < maxY; ++y) {
      sweep(y, rowOf(field, y), rowOf(field, y - 1),
            middle ? rowOf(fields.wall, y) : nullptr, true);
    }
    for (std::int64_t y = maxY - 1; y > minY; --y) {
      sweep(y, rowOf(field, y), rowOf(field, y + 1),
            middle ? rowOf(fields.wall, y) : nullptr, false);
    }
  };
  chamfer(fields.wall, false);

  // The middle: the open cells that no neighbour exceeds in the distance
  // to the wall.
  for (std::int64_t y = minY + 1; y < maxY; ++y) {
    const auto* const above = rowOf(fields.wall, y - 1);
    const auto* const wall = rowOf(fields.wall, y);
    const auto* const below = rowOf(fields.wall, y + 1);
    auto* const middle = rowOf(fields.middle, y);
    const auto from = first[static_cast<std::size_t>(y - minY)];
    const auto to = last[static_cast<std::size_t>(y - minY)];
    for (std::int64_t x = from; x <= to; ++x) {
      const auto here = wall[x];
      const bool peak = here != 0 && above[x - 1] <= here && above[x] <= here &&
                        above[x + 1] <= here && wall[x - 1] <= here &&
                        wall[x + 1] <= here && below[x - 1] <= here &&
                        below[x] <= here && below[x + 1] <= here;
      middle[x] = peak ? 0 : middle[x];
    }
  }
  chamfer(fields.middle, true);

  for (std::int64_t y = minY + 1; y < maxY; ++y) {
    const auto from = first[static_cast<std::size_t>(y - minY)];
    const auto to = last[static_cast<std::size_t>(y - minY)];
    if (from > to) {
      continue;
    }
    prices.mark(from, y, to, y);
    for (std::int64_t x = from; x <= to; ++x) {
      const auto cell = static_cast<std::size_t>((y * width) + x);
      const auto dw = fields.wall[cell];
      const auto dc = fields.middle[cell];
      if (dw == 0 || dc >= FAR) {
        continue;
      }
      prices[cell] = static_cast<std::uint8_t>(
          ((dc * price) + ((dc + dw) / 2)) / (dc + dw));
    }
  }
}

} // namespace mqt::scpd::grid
