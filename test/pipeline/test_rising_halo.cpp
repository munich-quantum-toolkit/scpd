/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

// The rising halo of a way: its sides, its prices, and the cells it leaves
// out, against the feature transform over the box of the halo.

#include "mqt-scpd/grid/BitGrid.hpp"
#include "mqt-scpd/grid/DistanceTransform.hpp"
#include "mqt-scpd/grid/Rasterize.hpp"
#include "mqt-scpd/pipeline/RisingHalo.hpp"
#include "mqt-scpd/routing/Path.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <random>
#include <utility>
#include <vector>

namespace mqt::scpd::pipeline {
namespace {

constexpr std::uint32_t WIDTH = 120;
constexpr std::uint32_t HEIGHT = 90;

routing::Path
wayOf(const std::vector<std::pair<std::uint32_t, std::uint32_t>>& points) {
  routing::Path way;
  for (const auto& [x, y] : points) {
    way.push_back({.x = x, .y = y, .heading = 0, .primitive = 0});
  }
  return way;
}

std::uint32_t cellAt(const std::uint32_t x, const std::uint32_t y) {
  return (y * WIDTH) + x;
}

/// The price of a cell of the halo, or -1 for a cell on neither side.
int priceAt(const RisingHalo& halo, const std::uint32_t x,
            const std::uint32_t y) {
  for (const auto side : {RisingHalo::LEFT, RisingHalo::RIGHT}) {
    const auto& cells = halo.cells[side];
    const auto found = std::ranges::lower_bound(cells, cellAt(x, y));
    if (found != cells.end() && *found == cellAt(x, y)) {
      return halo.prices[side][static_cast<std::size_t>(found - cells.begin())];
    }
  }
  return -1;
}

/// The side and the price of every cell of the grid, worked out the plain
/// way: the cells of the way, the feature transform over the box of the way
/// grown by the reach, and the side of every cell of that box at its nearest
/// cell of the way.
struct Reference {
  std::vector<int> side;
  std::vector<int> price;
};

Reference referenceOf(const routing::Path& way, const std::uint32_t reach,
                      const std::uint16_t base, const std::uint16_t peak) {
  Reference out{.side = std::vector<int>(std::size_t{WIDTH} * HEIGHT, 0),
                .price = std::vector<int>(std::size_t{WIDTH} * HEIGHT, -1)};
  const auto r = static_cast<std::int64_t>(reach);
  std::int64_t minX = WIDTH;
  std::int64_t minY = HEIGHT;
  std::int64_t maxX = -1;
  std::int64_t maxY = -1;
  for (const auto& point : way) {
    minX = std::min<std::int64_t>(minX, point.x);
    minY = std::min<std::int64_t>(minY, point.y);
    maxX = std::max<std::int64_t>(maxX, point.x);
    maxY = std::max<std::int64_t>(maxY, point.y);
  }
  minX = std::max<std::int64_t>(0, minX - r);
  minY = std::max<std::int64_t>(0, minY - r);
  maxX = std::min<std::int64_t>(WIDTH - 1, maxX + r);
  maxY = std::min<std::int64_t>(HEIGHT - 1, maxY + r);
  const auto boxW = static_cast<std::uint32_t>(maxX - minX + 1);
  const auto boxH = static_cast<std::uint32_t>(maxY - minY + 1);
  grid::BitGrid on(boxW, boxH);
  std::vector<std::pair<int, int>> heading(std::size_t{boxW} * boxH, {0, 0});
  for (std::size_t at = 1; at < way.size(); ++at) {
    const auto dx = static_cast<std::int64_t>(way[at].x) - way[at - 1].x;
    const auto dy = static_cast<std::int64_t>(way[at].y) - way[at - 1].y;
    if (dx == 0 && dy == 0) {
      continue;
    }
    for (const auto cell :
         grid::lineCells(way[at - 1].x - minX, way[at - 1].y - minY,
                         way[at].x - minX, way[at].y - minY, boxW, boxH)) {
      on.set(cell);
      heading[cell] = {static_cast<int>((dx > 0) - (dx < 0)),
                       static_cast<int>((dy > 0) - (dy < 0))};
    }
  }
  const auto localOf = [&](const routing::PathPoint& point) {
    return static_cast<std::size_t>(((point.y - minY) * boxW) +
                                    (point.x - minX));
  };
  const auto nearest = grid::nearestBlocked(on);
  for (std::int64_t y = 0; y < boxH; ++y) {
    for (std::int64_t x = 0; x < boxW; ++x) {
      const auto here = static_cast<std::size_t>((y * boxW) + x);
      const auto q = nearest.cell[here];
      const auto squared = nearest.squared[here];
      if (q == grid::NO_NEAREST || q == localOf(way.front()) ||
          q == localOf(way.back()) || squared == 0 ||
          squared > static_cast<std::uint32_t>(r * r)) {
        continue;
      }
      const auto qx = static_cast<std::int64_t>(q % boxW);
      const auto qy = static_cast<std::int64_t>(q / boxW);
      const auto cross =
          (heading[q].first * (y - qy)) - (heading[q].second * (x - qx));
      if (cross == 0) {
        continue;
      }
      const auto cell =
          static_cast<std::size_t>(((y + minY) * WIDTH) + x + minX);
      out.side[cell] = cross > 0 ? 1 : -1;
      out.price[cell] = static_cast<int>(std::lround(
          base + ((peak - std::min(peak, base)) *
                  std::sqrt(static_cast<double>(squared)) / reach)));
    }
  }
  return out;
}

TEST(RisingHalo, PricesBothSidesOfAWayByTheDistanceFromIt) {
  const auto halo =
      risingHaloOf(wayOf({{10, 20}, {30, 20}}), WIDTH, HEIGHT, 5, 4, 12);
  // Left of the way, which heads along x, lies the side of larger y.
  EXPECT_EQ(halo.sideOf(cellAt(20, 23)), 1);
  EXPECT_EQ(halo.sideOf(cellAt(20, 17)), -1);
  // 4 + 8 * 3 / 5 = 8.8 at three cells, the peak at the reach.
  EXPECT_EQ(priceAt(halo, 20, 23), 9);
  EXPECT_EQ(priceAt(halo, 20, 17), 9);
  EXPECT_EQ(priceAt(halo, 20, 21), 6);
  EXPECT_EQ(priceAt(halo, 20, 25), 12);
}

TEST(RisingHalo, LeavesTheWayItsEndsAndThePlacesPastTheReachOut) {
  const auto halo =
      risingHaloOf(wayOf({{10, 20}, {30, 20}}), WIDTH, HEIGHT, 5, 4, 12);
  EXPECT_EQ(halo.sideOf(cellAt(20, 20)), 0);
  EXPECT_EQ(halo.sideOf(cellAt(20, 26)), 0);
  EXPECT_EQ(halo.sideOf(cellAt(20, 14)), 0);
  // Nearest to an end of the way: past it, or beside the end cell itself.
  EXPECT_EQ(halo.sideOf(cellAt(33, 20)), 0);
  EXPECT_EQ(halo.sideOf(cellAt(30, 22)), 0);
  EXPECT_EQ(halo.sideOf(cellAt(7, 18)), 0);
  // One cell in from the end, the side holds again.
  EXPECT_EQ(halo.sideOf(cellAt(29, 22)), 1);
  EXPECT_EQ(priceAt(halo, 33, 20), -1);
}

TEST(RisingHalo, TakesTheSideOfTheWayAtItsNearestCell) {
  // Along x, then along y: a turn to the left.
  const auto halo = risingHaloOf(wayOf({{10, 10}, {40, 10}, {40, 50}}), WIDTH,
                                 HEIGHT, 6, 4, 12);
  EXPECT_EQ(halo.sideOf(cellAt(25, 13)), 1);
  EXPECT_EQ(halo.sideOf(cellAt(25, 7)), -1);
  EXPECT_EQ(halo.sideOf(cellAt(37, 30)), 1);
  EXPECT_EQ(halo.sideOf(cellAt(43, 30)), -1);
}

TEST(RisingHalo, KeepsItsCellsInOrderInsideTheBoxOfEachSide) {
  const auto halo = risingHaloOf(wayOf({{5, 5}, {60, 40}, {20, 80}}), WIDTH,
                                 HEIGHT, 9, 3, 15);
  for (const auto side : {RisingHalo::LEFT, RisingHalo::RIGHT}) {
    const auto& cells = halo.cells[side];
    ASSERT_FALSE(cells.empty());
    EXPECT_EQ(cells.size(), halo.prices[side].size());
    EXPECT_TRUE(std::ranges::is_sorted(cells));
    EXPECT_EQ(std::ranges::adjacent_find(cells), cells.end());
    const auto& box = halo.boxes[side];
    for (const auto cell : cells) {
      const auto x = static_cast<std::int64_t>(cell % WIDTH);
      const auto y = static_cast<std::int64_t>(cell / WIDTH);
      EXPECT_TRUE(x >= box.minX && x <= box.maxX && y >= box.minY &&
                  y <= box.maxY);
      EXPECT_TRUE(x >= halo.box.minX && x <= halo.box.maxX &&
                  y >= halo.box.minY && y <= halo.box.maxY);
    }
  }
}

TEST(RisingHalo, HoldsNoCellForAWayOfOnePoint) {
  const auto halo = risingHaloOf(wayOf({{10, 20}}), WIDTH, HEIGHT, 5, 4, 12);
  EXPECT_TRUE(halo.cells[RisingHalo::LEFT].empty());
  EXPECT_TRUE(halo.cells[RisingHalo::RIGHT].empty());
  EXPECT_TRUE(halo.boxes[RisingHalo::LEFT].empty());
}

/// Random ways of straight lines and steps, some along the border of the
/// grid, some coming back over themselves: every cell of the grid takes the
/// side and the price the feature transform over the box gives it.
TEST(RisingHalo, MatchesTheFeatureTransformOverItsBox) {
  std::mt19937 random(20261213);
  const auto coordinate = [&](const std::uint32_t size) {
    return static_cast<std::uint32_t>(random() % size);
  };
  const auto offset = [&]() {
    return static_cast<std::int64_t>(random() % 5) - 2;
  };
  for (int trial = 0; trial < 60; ++trial) {
    routing::Path way;
    const auto points = 2 + (random() % 6);
    for (std::uint32_t at = 0; at < points; ++at) {
      if (at > 0 && random() % 3 == 0) {
        // A short step, as a search draws its ways.
        const auto& last = way.back();
        const auto x = std::clamp<std::int64_t>(
            static_cast<std::int64_t>(last.x) + offset(), 0, WIDTH - 1);
        const auto y = std::clamp<std::int64_t>(
            static_cast<std::int64_t>(last.y) + offset(), 0, HEIGHT - 1);
        way.push_back({.x = static_cast<std::uint32_t>(x),
                       .y = static_cast<std::uint32_t>(y),
                       .heading = 0,
                       .primitive = 0});
        continue;
      }
      way.push_back({.x = coordinate(WIDTH),
                     .y = trial % 7 == 0 ? 0U : coordinate(HEIGHT),
                     .heading = 0,
                     .primitive = 0});
    }
    const auto reach = static_cast<std::uint32_t>(1 + (random() % 14));
    const auto base = static_cast<std::uint16_t>(random() % 6);
    const auto peak = static_cast<std::uint16_t>(random() % 40);
    const auto halo = risingHaloOf(way, WIDTH, HEIGHT, reach, base, peak);
    const auto expected = referenceOf(way, reach, base, peak);
    for (std::uint32_t y = 0; y < HEIGHT; ++y) {
      for (std::uint32_t x = 0; x < WIDTH; ++x) {
        const auto cell = cellAt(x, y);
        ASSERT_EQ(halo.sideOf(cell), expected.side[cell])
            << "trial " << trial << " at (" << x << ", " << y << ")";
        ASSERT_EQ(priceAt(halo, x, y), expected.price[cell])
            << "trial " << trial << " at (" << x << ", " << y << ")";
      }
    }
  }
}

} // namespace
} // namespace mqt::scpd::pipeline
