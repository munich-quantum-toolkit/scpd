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
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <utility>
#include <vector>

namespace mqt::scpd::grid {

namespace {

/// The distance a cell no pass reaches holds in a field of `Distance`, and
/// a value above it, which no cell takes.
template <typename Distance> struct Limits;

template <> struct Limits<std::uint16_t> {
  static constexpr std::uint16_t FAR = 65000;
  static constexpr std::uint16_t NONE = 65500;
};

template <> struct Limits<std::int32_t> {
  static constexpr std::int32_t FAR = 1000000;
  static constexpr std::int32_t NONE = 2 * FAR;
};

/// A box of the grid, both corners included.
struct Box {
  std::int64_t minX;
  std::int64_t minY;
  std::int64_t maxX;
  std::int64_t maxY;
};

/// The passes of `priceRoom` over a box with an open cell inside its border,
/// in fields of `Distance`. `first` and `last` hold the first and the last
/// open cell of each row of the box, the last before the first in a row
/// without one.
template <typename Distance>
void pricePasses(const BitGrid& closed, const Box& box,
                 const std::uint8_t price, RoomFields::Fields<Distance>& fields,
                 const std::vector<std::int64_t>& first,
                 const std::vector<std::int64_t>& last, PriceGrid& prices) {
  constexpr Distance FAR = Limits<Distance>::FAR;
  const auto minX = box.minX;
  const auto minY = box.minY;
  const auto maxX = box.maxX;
  const auto maxY = box.maxY;
  const auto width = static_cast<std::int64_t>(closed.width());
  // The fields hold the box alone, row by row, so that the rows a pass
  // reads lie next to each other in memory.
  const auto columns = maxX - minX + 1;
  const auto size = static_cast<std::size_t>(columns * (maxY - minY + 1));
  if (fields.wall.size() < size) {
    fields.wall.resize(size);
    fields.middle.resize(size);
  }
  fields.least.resize(static_cast<std::size_t>(columns));
  const auto rowOf = [&](std::vector<Distance>& field, const std::int64_t y) {
    return field.data() + ((y - minY) * columns);
  };
  // The open cells of a row, as columns of the box.
  const auto openIn = [&](const std::int64_t y) {
    const auto row = static_cast<std::size_t>(y - minY);
    return std::pair{first[row] - minX, last[row] - minX};
  };

  // A row is read from the wall before the first open cell of the rows
  // beside it to the wall after their last, so it is set that far: the wall
  // distance of a closed cell and of a cell of the border is 0, of every
  // other cell far, and the middle distance of every cell is far.
  const auto spanOf = [&](const std::int64_t y) {
    std::pair<std::int64_t, std::int64_t> span{columns, -1};
    for (auto row = std::max(minY, y - 1); row <= std::min(maxY, y + 1);
         ++row) {
      const auto [from, to] = openIn(row);
      if (from <= to) {
        span.first = std::min(span.first, from - 1);
        span.second = std::max(span.second, to + 1);
      }
    }
    return span;
  };
  const auto setRow = [&](const std::int64_t y) {
    const auto [from, to] = spanOf(y);
    if (from > to) {
      return;
    }
    auto* const wall = rowOf(fields.wall, y);
    auto* const middle = rowOf(fields.middle, y);
    const bool edge = y == minY || y == maxY;
    auto cell = static_cast<std::size_t>((y * width) + minX + from);
    for (std::int64_t x = from; x <= to; x += 64, cell += 64) {
      const auto bits = closed.bitsAt(cell);
      const auto count = std::min<std::int64_t>(64, to + 1 - x);
      for (std::int64_t k = 0; k < count; ++k) {
        const bool border = edge || x + k == 0 || x + k == columns - 1;
        wall[x + k] = (((bits >> k) & 1U) != 0U || border) ? 0 : FAR;
        middle[x + k] = FAR;
      }
    }
  };

  // The chamfer pass over a row, down the box or up it: every cell takes
  // the least of its own value and one more than each of the four
  // neighbours before it in the pass, except a wall under the middle
  // distance, which keeps its own. A wall of the wall distance needs no
  // exception: it holds 0, and nothing is less.
  //
  // The three neighbours in the row before go into `least` in one sweep
  // along the row, which the compiler runs several cells at once. The cell
  // beside comes in on a second sweep, which carries the last value along:
  // each cell takes the least of its value in `least` and one more than
  // the cell before it. A long row is cut into four parts, which are
  // carried along at once, each from its own first cell alone. Then the
  // last value of each part is carried into the next part, up to its first
  // wall or the first cell it does not lower: a value carried along grows
  // by one a cell, so beyond that cell it lowers nothing either.
  auto* const least = fields.least.data();
  const auto sweep = [&](const std::int64_t y, Distance* const row,
                         const Distance* const before,
                         const Distance* const walls, const bool down) {
    const auto [from, to] = openIn(y);
    if (from > to) {
      return;
    }
    for (std::int64_t x = from; x <= to; ++x) {
      const auto own = row[x];
      const auto above = static_cast<Distance>(
          std::min({before[x - 1], before[x], before[x + 1]}) + 1);
      least[x] = walls != nullptr && walls[x] == 0 ? own : std::min(own, above);
    }
    const std::int64_t by = down ? 1 : -1;
    const auto start = down ? from : to;
    const auto cells = to - from + 1;
    const auto carry = [&](const std::int64_t at, const Distance prior) {
      const auto x = start + (by * at);
      const auto value =
          walls != nullptr && walls[x] == 0
              ? least[x]
              : std::min(least[x], static_cast<Distance>(prior + 1));
      row[x] = value;
      return value;
    };
    constexpr std::int64_t PARTS = 4;
    if (cells < 16 * PARTS) {
      auto carried = row[start - by];
      for (std::int64_t at = 0; at < cells; ++at) {
        carried = carry(at, carried);
      }
      return;
    }
    // A part starts from a value above every distance, which its first
    // cell does not take.
    constexpr Distance NONE = Limits<Distance>::NONE;
    const auto part = cells / PARTS;
    std::array<Distance, PARTS> carried{row[start - by], NONE, NONE, NONE};
    for (std::int64_t at = 0; at < part; ++at) {
      for (std::size_t k = 0; k < carried.size(); ++k) {
        carried[k] =
            carry((static_cast<std::int64_t>(k) * part) + at, carried[k]);
      }
    }
    for (auto at = PARTS * part; at < cells; ++at) {
      carried[PARTS - 1] = carry(at, carried[PARTS - 1]);
    }
    for (std::int64_t k = 1; k < PARTS; ++k) {
      const auto begin = k * part;
      const auto end = k + 1 == PARTS ? cells : begin + part;
      auto value = row[start + (by * (begin - 1))];
      for (auto at = begin; at < end; ++at) {
        const auto x = start + (by * at);
        ++value;
        if ((walls != nullptr && walls[x] == 0) || value >= row[x]) {
          break;
        }
        row[x] = value;
      }
    }
  };

  // The middle of a row: its open cells that no neighbour exceeds in the
  // distance to the wall.
  const auto findMiddle = [&](const std::int64_t y) {
    const auto [from, to] = openIn(y);
    const auto* const above = rowOf(fields.wall, y - 1);
    const auto* const wall = rowOf(fields.wall, y);
    const auto* const below = rowOf(fields.wall, y + 1);
    auto* const middle = rowOf(fields.middle, y);
    for (std::int64_t x = from; x <= to; ++x) {
      const auto here = wall[x];
      const bool peak = here != 0 && above[x - 1] <= here && above[x] <= here &&
                        above[x + 1] <= here && wall[x - 1] <= here &&
                        wall[x + 1] <= here && below[x - 1] <= here &&
                        below[x] <= here && below[x + 1] <= here;
      middle[x] = peak ? 0 : middle[x];
    }
  };

  // The prices of the open cells of a row. Every cell of the row from its
  // first open cell to its last is written, a wall and a cell the middle
  // does not reach with the price it has.
  const auto priceRow = [&](const std::int64_t y) {
    const auto [from, to] = openIn(y);
    if (from > to) {
      return;
    }
    prices.mark(minX + from, y, minX + to, y);
    const auto* const wall = rowOf(fields.wall, y);
    const auto* const middle = rowOf(fields.middle, y);
    auto* const out = &prices[static_cast<std::size_t>((y * width) + minX)];
    for (std::int64_t x = from; x <= to; ++x) {
      const std::int32_t dw = wall[x];
      const std::int32_t dc = middle[x];
      // The sum is above 0: a wall holds far in the middle distance. The
      // dividend and the divisor are whole numbers below 2^31 and the
      // quotient is at most 255, so the quotient in doubles rounds down to
      // the quotient in whole numbers.
      const auto sum = dc + dw;
      const auto quotient = static_cast<std::int32_t>(
          static_cast<double>((dc * price) + (sum / 2)) /
          static_cast<double>(sum));
      out[x] =
          dw == 0 || dc >= FAR ? out[x] : static_cast<std::uint16_t>(quotient);
    }
  };

  // The passes run a row at a time, each as soon as the rows it reads are
  // done, so that a row is read while it is still in the cache: the rows
  // are set and the wall distance passes down the box; the wall distance
  // passes up it and the middle is found a row behind; the middle distance
  // passes down the box; and it passes up, and each row is priced.
  for (std::int64_t y = minY; y <= maxY; ++y) {
    setRow(y);
    if (y > minY && y < maxY) {
      sweep(y, rowOf(fields.wall, y), rowOf(fields.wall, y - 1), nullptr, true);
    }
  }
  for (std::int64_t y = maxY - 1; y > minY; --y) {
    sweep(y, rowOf(fields.wall, y), rowOf(fields.wall, y + 1), nullptr, false);
    if (y + 1 < maxY) {
      findMiddle(y + 1);
    }
  }
  if (minY + 1 < maxY) {
    findMiddle(minY + 1);
  }
  for (std::int64_t y = minY + 1; y < maxY; ++y) {
    sweep(y, rowOf(fields.middle, y), rowOf(fields.middle, y - 1),
          rowOf(fields.wall, y), true);
  }
  for (std::int64_t y = maxY - 1; y > minY; --y) {
    sweep(y, rowOf(fields.middle, y), rowOf(fields.middle, y + 1),
          rowOf(fields.wall, y), false);
    priceRow(y);
  }
}

} // namespace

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
  // A box without a cell inside its border has no open cell to price.
  if (maxX - minX < 2 || maxY - minY < 2) {
    return;
  }

  // Per row of the box, the first and the last open cell inside its
  // border, or none. Every other cell of the row is a wall, which no pass
  // changes, so the passes start at the wall before the first open cell
  // and stop at the wall after the last: the fields come out as the passes
  // over the whole box give them. A band that runs at a slant across the
  // chip opens a small share of its box.
  auto& first = fields.first;
  auto& last = fields.last;
  const auto rows = maxY - minY + 1;
  first.assign(static_cast<std::size_t>(rows), maxX);
  last.assign(static_cast<std::size_t>(rows), minX);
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

  // A distance below far counts the steps of a way that runs down the box,
  // each step to the row below or to the right, and then up it, each step
  // to the row above or to the left. Each half of the way has at most twice
  // as many steps as the box has rows, plus as many as it has columns, so a
  // box whose rows times four and columns times two stay below the far of
  // 16 bits has every distance in 16 bits.
  const Box box{.minX = minX, .minY = minY, .maxX = maxX, .maxY = maxY};
  const auto columns = maxX - minX + 1;
  if ((4 * rows) + (2 * columns) < Limits<std::uint16_t>::FAR) {
    pricePasses(closed, box, price, fields.narrow, first, last, prices);
  } else {
    pricePasses(closed, box, price, fields.wide, first, last, prices);
  }
}

} // namespace mqt::scpd::grid
