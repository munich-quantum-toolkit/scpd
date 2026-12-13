/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "../SplitMix.hpp"
#include "mqt-scpd/routing/Path.hpp"
#include "mqt-scpd/routing/SelfIntersection.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <utility>
#include <vector>

namespace {

using namespace mqt::scpd::routing;

/// A path through the given cells, all on one heading.
Path pathOf(const std::vector<std::pair<uint32_t, uint32_t>>& cells) {
  Path path;
  for (const auto& [x, y] : cells) {
    path.push_back({.x = x, .y = y, .heading = 0, .primitive = 0});
  }
  return path;
}

TEST(SelfIntersection, AnOpenPathIsClean) {
  PathLoopScratch scratch;
  Path path;
  for (uint32_t x = 10; x < 60; ++x) {
    path.push_back({.x = x, .y = 20, .heading = 6, .primitive = 0});
  }
  for (uint32_t y = 20; y < 60; ++y) {
    path.push_back({.x = 59, .y = y, .heading = 4, .primitive = 0});
  }
  EXPECT_FALSE(pathSelfIntersects(path, 100, 100, scratch));
  EXPECT_EQ(scratch.spurRevisitsIgnored, 0U);
}

TEST(SelfIntersection, ARevisitedCellIsFound) {
  // A square loop that closes on itself.
  std::vector<std::pair<uint32_t, uint32_t>> cells;
  for (uint32_t x = 10; x <= 30; ++x) {
    cells.emplace_back(x, 10);
  }
  for (uint32_t y = 11; y <= 30; ++y) {
    cells.emplace_back(30, y);
  }
  for (uint32_t x = 29; x >= 10; --x) {
    cells.emplace_back(x, 30);
  }
  for (uint32_t y = 29; y >= 10; --y) {
    cells.emplace_back(10, y);
  }
  PathLoopScratch scratch;
  std::vector<PathLoopHit> hits;
  EXPECT_EQ(findPathSelfIntersections(pathOf(cells), 100, 100, scratch, &hits),
            1U);
  ASSERT_EQ(hits.size(), 1U);
  EXPECT_EQ(hits[0].kind, PathLoopKind::Revisit);
  EXPECT_EQ(hits[0].x, 10U);
  EXPECT_EQ(hits[0].y, 10U);
}

TEST(SelfIntersection, ADiagonalCrossingIsFoundWithoutARepeatedCell) {
  // The two legs cross inside one block while all four cells stay distinct;
  // the geometry is the one measured on the 69-qubit chip.
  const Path path = pathOf({{3700, 4307},
                            {3701, 4306},
                            {3702, 4305},
                            {3703, 4305},
                            {3703, 4306},
                            {3702, 4306},
                            {3701, 4305},
                            {3700, 4304}});
  PathLoopScratch scratch;
  std::vector<PathLoopHit> hits;
  EXPECT_EQ(findPathSelfIntersections(path, 5000, 5000, scratch, &hits), 1U);
  ASSERT_EQ(hits.size(), 1U);
  EXPECT_EQ(hits[0].kind, PathLoopKind::DiagonalCross);
}

TEST(SelfIntersection, TheSpurWindowSwallowsTheStateReEmission) {
  // The search emits a state sequence, so every heading change re-emits the
  // cell it turns on. The two visits sit two steps apart.
  Path path;
  for (uint32_t x = 10; x < 30; ++x) {
    path.push_back({.x = x, .y = 20, .heading = 6, .primitive = 0});
  }
  path.push_back({.x = 29, .y = 20, .heading = 7, .primitive = 1});
  for (uint32_t k = 1; k < 20; ++k) {
    path.push_back({.x = 29 + k, .y = 20 - k, .heading = 7, .primitive = 1});
  }
  PathLoopScratch scratch;
  EXPECT_FALSE(pathSelfIntersects(path, 100, 100, scratch));

  // A path that turns many times is still clean, and the window reports
  // that it swallowed nothing near its threshold.
  EXPECT_LE(scratch.maxSpurDistance, PATH_LOOP_SPUR_WINDOW);
}

TEST(SelfIntersection, ALongExactRetraceIsALoopNotASpur) {
  // The trap a stack collapse falls into: it pops every short backtrack and
  // so unwinds this retrace one cell at a time, reporting nothing.
  std::vector<std::pair<uint32_t, uint32_t>> cells;
  for (uint32_t x = 10; x <= 40; ++x) {
    cells.emplace_back(x, 20);
  }
  for (uint32_t x = 39; x >= 10; --x) {
    cells.emplace_back(x, 20);
  }
  PathLoopScratch scratch;
  std::vector<PathLoopHit> hits;
  EXPECT_GT(findPathSelfIntersections(pathOf(cells), 100, 100, scratch, &hits),
            0U);
  ASSERT_FALSE(hits.empty());
  EXPECT_EQ(hits[0].kind, PathLoopKind::Revisit);
}

TEST(SelfIntersection, OneCrossingIsOneEventNotOnePerCell) {
  // After a hit the detector restarts, so a stretch that runs back along
  // itself counts as the crossings it is, not as one per cell.
  std::vector<std::pair<uint32_t, uint32_t>> cells;
  for (uint32_t x = 10; x <= 60; ++x) {
    cells.emplace_back(x, 20);
  }
  for (uint32_t x = 59; x >= 10; --x) {
    cells.emplace_back(x, 20);
  }
  PathLoopScratch scratch;
  std::vector<PathLoopHit> hits;
  const uint32_t events =
      findPathSelfIntersections(pathOf(cells), 100, 100, scratch, &hits);
  EXPECT_LT(events, 10U);
  EXPECT_GT(events, 0U);
}

TEST(SelfIntersection, RasterizingFillsTheGapsAndClipsToTheGrid) {
  const Path path = pathOf({{2, 2}, {8, 5}, {8, 5}, {200, 5}});
  PathLoopScratch scratch;
  rasterizePathCells(path, 20, 20, scratch.xs, scratch.ys);
  ASSERT_FALSE(scratch.xs.empty());
  EXPECT_EQ(scratch.xs.front(), 2);
  EXPECT_EQ(scratch.ys.front(), 2);
  // Consecutive cells differ by at most one along each axis, and no cell
  // outside the grid survives.
  for (std::size_t i = 1; i < scratch.xs.size(); ++i) {
    EXPECT_LE(std::abs(scratch.xs[i] - scratch.xs[i - 1]), 1);
    EXPECT_LE(std::abs(scratch.ys[i] - scratch.ys[i - 1]), 1);
    EXPECT_LT(scratch.xs[i], 20);
    EXPECT_LT(scratch.ys[i], 20);
  }
}

TEST(SelfIntersection, AShortPathHasNothingToFind) {
  PathLoopScratch scratch;
  EXPECT_FALSE(pathSelfIntersects(Path{}, 100, 100, scratch));
  EXPECT_FALSE(pathSelfIntersects(pathOf({{5, 5}}), 100, 100, scratch));
  EXPECT_FALSE(pathSelfIntersects(pathOf({{5, 5}, {6, 5}}), 100, 100, scratch));
}

TEST(SelfIntersection, RasterizingAUnitStepKeepsBothCells) {
  // The short cut for one-cell steps gives what the interpolation gives:
  // every cell once, a repeated cell dropped, a diagonal step kept whole.
  const Path path = pathOf({{2, 2}, {3, 2}, {3, 2}, {4, 3}, {4, 3}, {4, 4}});
  PathLoopScratch scratch;
  rasterizePathCells(path, 20, 20, scratch.xs, scratch.ys);
  const std::vector<int32_t> xs{2, 3, 4, 4};
  const std::vector<int32_t> ys{2, 2, 3, 4};
  EXPECT_EQ(scratch.xs, xs);
  EXPECT_EQ(scratch.ys, ys);
}

TEST(StampedMap, FindsWhatWasPutAndNothingElse) {
  StampedMap<std::size_t> map;
  EXPECT_EQ(map.find(7), nullptr);
  EXPECT_EQ(map.size(), 0U);
  map.emplace(7, 70);
  map.emplace(8, 80);
  ASSERT_NE(map.find(7), nullptr);
  EXPECT_EQ(*map.find(7), 70U);
  ASSERT_NE(map.find(8), nullptr);
  EXPECT_EQ(*map.find(8), 80U);
  EXPECT_EQ(map.find(9), nullptr);
  EXPECT_EQ(map.size(), 2U);
  *map.find(7) = 71;
  EXPECT_EQ(*map.find(7), 71U);
}

TEST(StampedMap, AClearEmptiesItAndLaterEntriesAreFound) {
  StampedMap<std::size_t> map;
  map.emplace(7, 70);
  map.clear();
  EXPECT_EQ(map.size(), 0U);
  EXPECT_EQ(map.find(7), nullptr);
  map.emplace(8, 80);
  EXPECT_EQ(map.find(7), nullptr);
  ASSERT_NE(map.find(8), nullptr);
  EXPECT_EQ(*map.find(8), 80U);
  // Many clears in a row cost nothing and lose nothing.
  for (std::size_t round = 0; round < 100000; ++round) {
    map.clear();
  }
  EXPECT_EQ(map.find(8), nullptr);
  map.emplace(9, 90);
  ASSERT_NE(map.find(9), nullptr);
  EXPECT_EQ(*map.find(9), 90U);
}

TEST(StampedMap, EntriesSurviveGrowthAndReserve) {
  StampedMap<std::size_t> map;
  for (std::size_t key = 0; key < 5000; ++key) {
    map.emplace(key * 2654435761ULL, key);
  }
  map.reserve(20000);
  EXPECT_EQ(map.size(), 5000U);
  for (std::size_t key = 0; key < 5000; ++key) {
    const auto* value = map.find(key * 2654435761ULL);
    ASSERT_NE(value, nullptr);
    EXPECT_EQ(*value, key);
  }
  EXPECT_EQ(map.find(1), nullptr);
}

TEST(StampedMap, AStructValueStartsValueInitialized) {
  StampedMap<PathLoopScratch::DiagonalVisit> map;
  const auto& visit = map.emplace(3, PathLoopScratch::DiagonalVisit{});
  EXPECT_EQ(visit.mask, 0U);
  EXPECT_EQ(visit.at[0], 0U);
  EXPECT_EQ(visit.at[1], 0U);
}

TEST(PathsCross, PathsThatShareACellCross) {
  std::vector<std::pair<uint32_t, uint32_t>> across;
  std::vector<std::pair<uint32_t, uint32_t>> down;
  for (uint32_t at = 0; at <= 20; ++at) {
    across.emplace_back(at, 10);
    down.emplace_back(10, at);
  }
  EXPECT_TRUE(pathsCross(pathOf(across), pathOf(down)));
  EXPECT_TRUE(pathsCross(pathOf(down), pathOf(across)));
}

TEST(PathsCross, TwoDiagonalStepsThroughOneBlockCross) {
  // The two steps share no cell and still pass through each other.
  const auto rising = pathOf({{8, 8}, {9, 9}, {10, 10}, {11, 11}, {12, 12}});
  const auto falling = pathOf({{12, 8}, {11, 9}, {10, 10}});
  EXPECT_TRUE(pathsCross(rising, falling));
  const auto one = pathOf({{9, 9}, {10, 10}});
  const auto two = pathOf({{10, 9}, {9, 10}});
  EXPECT_TRUE(pathsCross(one, two));
  EXPECT_TRUE(pathsCross(two, one));
}

TEST(PathsCross, NeighbouringPathsDoNotCross) {
  // Side by side, one cell apart.
  std::vector<std::pair<uint32_t, uint32_t>> lower;
  std::vector<std::pair<uint32_t, uint32_t>> upper;
  for (uint32_t at = 0; at <= 20; ++at) {
    lower.emplace_back(at, 10);
    upper.emplace_back(at, 11);
  }
  EXPECT_FALSE(pathsCross(pathOf(lower), pathOf(upper)));
  // Two diagonals that lean the same way through neighbouring blocks.
  const auto one = pathOf({{9, 9}, {10, 10}, {11, 11}});
  const auto two = pathOf({{10, 9}, {11, 10}, {12, 11}});
  EXPECT_FALSE(pathsCross(one, two));
  // Two diagonals that lean the other way round, through two blocks that
  // share one corner cell.
  const auto rising = pathOf({{9, 9}, {10, 10}});
  const auto falling = pathOf({{11, 10}, {10, 11}});
  EXPECT_FALSE(pathsCross(rising, falling));
}

TEST(PathsCross, PathsFarApartOrEmptyDoNotCross) {
  const auto near = pathOf({{1, 1}, {2, 2}, {3, 3}});
  const auto far = pathOf({{100, 100}, {101, 101}, {102, 100}});
  EXPECT_FALSE(pathsCross(near, far));
  EXPECT_FALSE(pathsCross(near, Path{}));
  EXPECT_FALSE(pathsCross(Path{}, near));
}

TEST(PathsCross, AgreesWithEveryPairOfPointsAndSteps) {
  // Random walks of king moves on a small board, so that they meet often,
  // against a test of every pair of points and every pair of steps. Half of
  // the walks step diagonally only, so that two walks cross between cells
  // often enough.
  mqt::scpd::test::SplitMix random(20261213);
  const auto walk = [&random](const bool diagonal) {
    Path path;
    auto x = static_cast<uint32_t>(random.between(0, 9));
    auto y = static_cast<uint32_t>(random.between(0, 9));
    const auto steps = random.between(0, 16);
    path.push_back({.x = x, .y = y, .heading = 0, .primitive = 0});
    const auto move = [&random, diagonal]() {
      return diagonal ? (2 * random.between(0, 1)) - 1 : random.between(-1, 1);
    };
    for (int64_t step = 0; step < steps; ++step) {
      x = static_cast<uint32_t>(
          std::clamp<int64_t>(static_cast<int64_t>(x) + move(), 0, 9));
      y = static_cast<uint32_t>(
          std::clamp<int64_t>(static_cast<int64_t>(y) + move(), 0, 9));
      path.push_back({.x = x, .y = y, .heading = 0, .primitive = 0});
    }
    return path;
  };
  const auto share = [](const Path& one, const Path& two) {
    return std::ranges::any_of(one, [&two](const PathPoint& a) {
      return std::ranges::any_of(
          two, [&a](const PathPoint& b) { return a.samePlace(b); });
    });
  };
  // A step from (x, y) to (x + 1, y + 1) and one from (x + 1, y) to
  // (x, y + 1), either way along each.
  const auto diagonalsCross = [](const Path& one, const Path& two) {
    const auto diagonal = [](const PathPoint& a, const PathPoint& b) {
      return std::abs(static_cast<int64_t>(a.x) - b.x) == 1 &&
             std::abs(static_cast<int64_t>(a.y) - b.y) == 1;
    };
    for (std::size_t i = 0; i + 1 < one.size(); ++i) {
      for (std::size_t j = 0; j + 1 < two.size(); ++j) {
        const auto& a = one[i];
        const auto& b = one[i + 1];
        const auto& c = two[j];
        const auto& d = two[j + 1];
        if (diagonal(a, b) && diagonal(c, d) &&
            ((c.x == a.x && c.y == b.y && d.x == b.x && d.y == a.y) ||
             (c.x == b.x && c.y == a.y && d.x == a.x && d.y == b.y))) {
          return true;
        }
      }
    }
    return false;
  };
  std::size_t crossed = 0;
  std::size_t crossedBetweenCells = 0;
  for (int pair = 0; pair < 4000; ++pair) {
    const auto one = walk(pair % 2 == 0);
    const auto two = walk(pair % 4 < 2);
    const bool shared = share(one, two);
    const bool expected = shared || diagonalsCross(one, two);
    ASSERT_EQ(pathsCross(one, two), expected) << "pair " << pair;
    ASSERT_EQ(pathsCross(two, one), expected) << "pair " << pair;
    crossed += expected ? 1 : 0;
    crossedBetweenCells += expected && !shared ? 1 : 0;
  }
  // Both answers came up often, and some pairs crossed with no cell shared.
  EXPECT_GT(crossed, 400U);
  EXPECT_LT(crossed, 3600U);
  EXPECT_GT(crossedBetweenCells, 20U);
}

} // namespace
