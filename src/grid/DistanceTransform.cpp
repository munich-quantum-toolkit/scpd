/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/grid/DistanceTransform.hpp"

#include "mqt-scpd/grid/BitGrid.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace mqt::scpd::grid {

std::vector<uint32_t> squaredDistanceTransform(const BitGrid& blocked) {
  const uint32_t width = blocked.width();
  const uint32_t height = blocked.height();
  std::vector<uint32_t> distance(blocked.size(), DISTANCE_UNBOUNDED);
  if (width == 0 || height == 0) {
    return distance;
  }
  for (std::size_t i = 0; i < distance.size(); ++i) {
    if (blocked.test(i)) {
      distance[i] = 0;
    }
  }

  // Along each row: the distance to the nearest blocked cell of the row,
  // then squared in 64 bits and capped at the public DISTANCE_UNBOUNDED
  // sentinel before conversion to 32 bits.
  for (uint32_t y = 0; y < height; ++y) {
    const std::size_t row = static_cast<std::size_t>(y) * width;
    for (uint32_t x = 1; x < width; ++x) {
      if (distance[row + x - 1] < DISTANCE_UNBOUNDED) {
        distance[row + x] =
            std::min(distance[row + x], distance[row + x - 1] + 1);
      }
    }
    for (int64_t x = static_cast<int64_t>(width) - 2; x >= 0; --x) {
      const std::size_t i = row + static_cast<std::size_t>(x);
      if (distance[i + 1] < DISTANCE_UNBOUNDED) {
        distance[i] = std::min(distance[i], distance[i + 1] + 1);
      }
    }
    for (uint32_t x = 0; x < width; ++x) {
      const uint64_t value = distance[row + x];
      distance[row + x] = static_cast<uint32_t>(
          std::min<uint64_t>(value * value, DISTANCE_UNBOUNDED));
    }
  }

  // Down each column: the minimum over the rows s of the squared row distance
  // of row s plus (y - s)^2. Every row s gives a parabola over y, and the
  // lower envelope of the parabolas gives the minimum for every row at once
  // (Felzenszwalb and Huttenlocher). The envelope lists the rows whose
  // parabolas take part in it, bottom to top, and the first row at which each
  // one is the lowest. These first rows are whole numbers, so the arithmetic
  // is exact in int64 for every height below 2^31. The minimum of a row is at
  // most its own squared row distance, which fits in 32 bits.
  const auto rows = static_cast<int64_t>(height);
  std::vector<int64_t> column(height);
  std::vector<int64_t> apex(height);
  std::vector<int64_t> first(height);
  const auto offset = [&](const int64_t s) {
    return column[static_cast<std::size_t>(s)];
  };
  const auto parabola = [&](const int64_t s, const int64_t y) {
    return offset(s) + ((y - s) * (y - s));
  };
  for (uint32_t x = 0; x < width; ++x) {
    for (uint32_t y = 0; y < height; ++y) {
      column[y] = distance[(static_cast<std::size_t>(y) * width) + x];
    }
    std::size_t size = 1;
    apex[0] = 0;
    first[0] = 0;
    for (int64_t s = 1; s < rows; ++s) {
      // Drop every parabola that the new one undercuts at its first row.
      while (size > 0 && parabola(apex[size - 1], first[size - 1]) >
                             parabola(s, first[size - 1])) {
        --size;
      }
      if (size == 0) {
        apex[0] = s;
        first[0] = 0;
        size = 1;
        continue;
      }
      // The new parabola is the lowest from the first row after its
      // intersection with the top parabola. The numerator is not negative,
      // because the new parabola does not undercut the top one at its first
      // row.
      const int64_t top = apex[size - 1];
      const int64_t numerator =
          offset(s) - offset(top) + ((s - top) * (s + top));
      const int64_t from = 1 + (numerator / (2 * (s - top)));
      if (from < rows) {
        apex[size] = s;
        first[size] = from;
        ++size;
      }
    }
    std::size_t k = size - 1;
    for (int64_t y = rows - 1; y >= 0; --y) {
      distance[(static_cast<std::size_t>(y) * width) + x] =
          static_cast<uint32_t>(parabola(apex[k], y));
      if (y == first[k] && k > 0) {
        --k;
      }
    }
  }
  return distance;
}

NearestBlocked nearestBlocked(const BitGrid& blocked) {
  const uint32_t width = blocked.width();
  const uint32_t height = blocked.height();
  NearestBlocked result{
      .squared = std::vector<uint32_t>(blocked.size(), DISTANCE_UNBOUNDED),
      .cell = std::vector<std::size_t>(blocked.size(), NO_NEAREST)};
  if (width == 0 || height == 0) {
    return result;
  }
  // Along each row: the column of the nearest blocked cell of the row.
  constexpr auto NONE = static_cast<uint32_t>(-1);
  std::vector<uint32_t> column(blocked.size(), NONE);
  for (uint32_t y = 0; y < height; ++y) {
    const std::size_t row = static_cast<std::size_t>(y) * width;
    uint32_t last = NONE;
    for (uint32_t x = 0; x < width; ++x) {
      if (blocked.test(row + x)) {
        last = x;
      }
      column[row + x] = last;
    }
    last = NONE;
    for (uint32_t x = width; x-- > 0;) {
      if (blocked.test(row + x)) {
        last = x;
      }
      auto& own = column[row + x];
      if (last != NONE && (own == NONE || last - x < x - own)) {
        own = last;
      }
    }
  }
  // Down each column: the lower envelope of one parabola per row that has a
  // blocked cell, as in `squaredDistanceTransform`. The columns go TILE at a
  // time, each with an envelope of its own: the TILE cells of a row lie side
  // by side in memory, so the pass uses whole cache lines rather than one
  // value of each line it loads.
  constexpr uint32_t TILE = 16;
  std::vector<int64_t> rowCost(static_cast<std::size_t>(height) * TILE);
  std::vector<uint32_t> root(static_cast<std::size_t>(height) * TILE);
  std::vector<double> from((static_cast<std::size_t>(height) + 1) * TILE);
  std::array<std::size_t, TILE> parabolas{};
  std::array<std::size_t, TILE> at{};
  const auto cost = [&](const uint32_t r, const uint32_t c) {
    return static_cast<double>(
               rowCost[(static_cast<std::size_t>(r) * TILE) + c]) +
           (static_cast<double>(r) * static_cast<double>(r));
  };
  for (uint32_t left = 0; left < width; left += TILE) {
    const uint32_t columns = std::min(TILE, width - left);
    parabolas.fill(0);
    for (uint32_t y = 0; y < height; ++y) {
      const uint32_t* const nearestInRow =
          column.data() + (static_cast<std::size_t>(y) * width) + left;
      for (uint32_t c = 0; c < columns; ++c) {
        const auto nearest = nearestInRow[c];
        if (nearest == NONE) {
          continue;
        }
        const auto dx =
            static_cast<int64_t>(nearest) - static_cast<int64_t>(left + c);
        rowCost[(static_cast<std::size_t>(y) * TILE) + c] = dx * dx;
        auto& count = parabolas[c];
        double meets = 0.0;
        while (count > 0) {
          const auto last = root[((count - 1) * TILE) + c];
          meets = (cost(y, c) - cost(last, c)) /
                  (2.0 * (static_cast<double>(y) - static_cast<double>(last)));
          if (count == 1 || meets > from[((count - 1) * TILE) + c]) {
            break;
          }
          --count;
        }
        root[(count * TILE) + c] = y;
        from[(count * TILE) + c] =
            count == 0 ? -std::numeric_limits<double>::infinity() : meets;
        ++count;
      }
    }
    at.fill(0);
    for (uint32_t y = 0; y < height; ++y) {
      const auto row = static_cast<std::size_t>(y) * width;
      for (uint32_t c = 0; c < columns; ++c) {
        const auto count = parabolas[c];
        if (count == 0) {
          continue;
        }
        auto& k = at[c];
        while (k + 1 < count &&
               from[((k + 1) * TILE) + c] <= static_cast<double>(y)) {
          ++k;
        }
        const auto site = root[(k * TILE) + c];
        const auto dy = static_cast<int64_t>(y) - static_cast<int64_t>(site);
        const auto value =
            rowCost[(static_cast<std::size_t>(site) * TILE) + c] + (dy * dy);
        const auto cell = row + left + c;
        result.squared[cell] =
            static_cast<uint32_t>(std::min<int64_t>(value, DISTANCE_UNBOUNDED));
        result.cell[cell] =
            (static_cast<std::size_t>(site) * width) +
            column[(static_cast<std::size_t>(site) * width) + left + c];
      }
    }
  }
  return result;
}

} // namespace mqt::scpd::grid
