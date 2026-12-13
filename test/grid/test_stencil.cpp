/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/grid/Stencil.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <random>
#include <set>
#include <span>
#include <utility>
#include <vector>

namespace {

using namespace mqt::scpd::grid;

using Cell = std::pair<std::int32_t, std::int32_t>;

[[nodiscard]] bool holds(const Stencil& stencil, const std::int32_t dx,
                         const std::int32_t dy) {
  return std::ranges::find(stencil.full, Cell{dx, dy}) != stencil.full.end();
}

/// A cell of a path, as `alongDisc` and `forEachRunNear` read it.
struct PathCell {
  std::int64_t x = 0;
  std::int64_t y = 0;
};

constexpr std::int64_t WIDTH = 48;
constexpr std::int64_t HEIGHT = 36;

/// How often `alongDisc` along every part of `parts` applies to each cell of
/// the grid, row by row.
[[nodiscard]] std::vector<int>
countsOf(const std::vector<std::span<const PathCell>>& parts,
         const Stencil& stencil) {
  std::vector<int> counts(static_cast<std::size_t>(WIDTH * HEIGHT), 0);
  for (const auto part : parts) {
    alongDisc(part, stencil, WIDTH, HEIGHT,
              [&](const std::int64_t x, const std::int64_t y) {
                ASSERT_TRUE(x >= 0 && y >= 0 && x < WIDTH && y < HEIGHT);
                ++counts[static_cast<std::size_t>((y * WIDTH) + x)];
              });
  }
  return counts;
}

/// A rule of 185 layout units on cells of 9.95 is 18.6 cells. The disc
/// reaches the 19 cells the rule rounds up to, but holds only the cells
/// within the rule: a wire 19 cells beside another along an axis keeps it.
TEST(Stencil, HoldsTheCellsWithinTheRadiusAndNoOthers) {
  const auto stencil = stencilOf(19, 185.0 / 9.95);
  EXPECT_TRUE(holds(stencil, 0, 0));
  EXPECT_TRUE(holds(stencil, 18, 0));
  EXPECT_TRUE(holds(stencil, 0, -18));
  EXPECT_TRUE(holds(stencil, 13, 13));
  EXPECT_FALSE(holds(stencil, 19, 0));
  EXPECT_FALSE(holds(stencil, 0, -19));
  EXPECT_FALSE(holds(stencil, 14, 13));
  for (const auto& [dx, dy] : stencil.full) {
    EXPECT_LE((dx * dx) + (dy * dy), 345) << dx << ", " << dy;
  }
}

/// A whole radius holds the cell at exactly that distance.
TEST(Stencil, HoldsTheCellsAtAWholeRadius) {
  const auto stencil = stencilOf(5, 5.0);
  EXPECT_TRUE(holds(stencil, 5, 0));
  EXPECT_TRUE(holds(stencil, -3, 4));
  EXPECT_FALSE(holds(stencil, 4, 4));
  EXPECT_FALSE(holds(stencil, 6, 0));
}

/// The full disc at the first cell of a path and the edge of every step
/// after it cover what the full disc at every cell covers, through a turn
/// and along a diagonal.
TEST(Stencil, TheEdgesOfThePathsStepsCoverItsDiscs) {
  const auto stencil = stencilOf(7, 6.4);
  const std::vector<Cell> path{{0, 0},  {0, -1}, {0, -2}, {1, -3},
                               {2, -4}, {3, -4}, {4, -4}, {4, -3}};
  std::set<Cell> everyDisc;
  for (const auto& [x, y] : path) {
    for (const auto& [dx, dy] : stencil.full) {
      everyDisc.emplace(x + dx, y + dy);
    }
  }
  std::set<Cell> edges;
  for (const auto& [dx, dy] : stencil.full) {
    edges.emplace(path.front().first + dx, path.front().second + dy);
  }
  for (std::size_t at = 1; at < path.size(); ++at) {
    const auto sx = path[at].first - path[at - 1].first;
    const auto sy = path[at].second - path[at - 1].second;
    for (const auto& [dx, dy] : stencil.edge[static_cast<std::size_t>(
             sy + 1)][static_cast<std::size_t>(sx + 1)]) {
      edges.emplace(path[at].first + dx, path[at].second + dy);
    }
  }
  EXPECT_EQ(edges, everyDisc);
}

/// A walk along a path reaches the disc of every cell of it on the grid,
/// past a cell repeated and over a jump, and no other cell; along a straight
/// run it reaches every cell once.
TEST(Stencil, TheWalkAlongAPathReachesItsDiscsOnTheGrid) {
  const auto stencil = stencilOf(4, 3.6);
  const std::vector<PathCell> path{{.x = 1, .y = 2},   {.x = 2, .y = 2},
                                   {.x = 2, .y = 2},   {.x = 3, .y = 1},
                                   {.x = 20, .y = 20}, {.x = 21, .y = 20},
                                   {.x = 22, .y = 20}, {.x = 23, .y = 20}};
  std::set<Cell> everyDisc;
  for (const auto& cell : path) {
    for (const auto& [dx, dy] : stencil.full) {
      const auto x = cell.x + dx;
      const auto y = cell.y + dy;
      if (x >= 0 && y >= 0 && x < WIDTH && y < HEIGHT) {
        everyDisc.emplace(static_cast<std::int32_t>(x),
                          static_cast<std::int32_t>(y));
      }
    }
  }
  const auto counts = countsOf({path}, stencil);
  std::set<Cell> reached;
  for (std::int64_t y = 0; y < HEIGHT; ++y) {
    for (std::int64_t x = 0; x < WIDTH; ++x) {
      if (counts[static_cast<std::size_t>((y * WIDTH) + x)] > 0) {
        reached.emplace(static_cast<std::int32_t>(x),
                        static_cast<std::int32_t>(y));
      }
    }
  }
  EXPECT_EQ(reached, everyDisc);
  for (std::int64_t y = 14; y <= 26; ++y) {
    for (std::int64_t x = 14; x <= 29; ++x) {
      EXPECT_LE(counts[static_cast<std::size_t>((y * WIDTH) + x)], 1)
          << x << ", " << y;
    }
  }
}

/// A path that stays farther from a box than its disc reaches has no run
/// near the box; one that passes by it has one, from the first cell within
/// the reach to the last.
TEST(Stencil, TheRunsNearABoxAreTheStretchesWithinTheReach) {
  const std::vector<PathCell> path{
      {.x = 0, .y = 0}, {.x = 1, .y = 0}, {.x = 2, .y = 0},  {.x = 3, .y = 0},
      {.x = 4, .y = 0}, {.x = 5, .y = 0}, {.x = 6, .y = 0},  {.x = 7, .y = 0},
      {.x = 8, .y = 0}, {.x = 9, .y = 0}, {.x = 10, .y = 0}, {.x = 11, .y = 0}};
  std::vector<std::pair<std::size_t, std::size_t>> runs;
  const auto collect = [&](const std::size_t begin, const std::size_t end) {
    runs.emplace_back(begin, end);
  };
  forEachRunNear(std::span<const PathCell>(path), 2, 4, 3, 7, 6, collect);
  EXPECT_TRUE(runs.empty());
  forEachRunNear(std::span<const PathCell>(path), 3, 4, 3, 7, 6, collect);
  ASSERT_EQ(runs.size(), 1U);
  EXPECT_EQ(runs.front(), (std::pair<std::size_t, std::size_t>{1, 11}));
}

/// Random paths of steps, repeats and jumps, coming back past a box: the
/// walks along their runs near the box give every cell of the box what the
/// walk along the whole path gives it.
TEST(Stencil, TheRunsNearABoxGiveItWhatTheWholePathGivesIt) {
  std::mt19937 random(20261213);
  const auto below = [&](const std::int64_t bound) {
    return static_cast<std::int64_t>(random() %
                                     static_cast<std::uint64_t>(bound));
  };
  for (int trial = 0; trial < 200; ++trial) {
    const auto reach = 1 + below(6);
    // A whole radius reaches the full reach along the axes.
    const auto stencil =
        stencilOf(static_cast<std::uint32_t>(reach),
                  static_cast<double>(reach) - (trial % 2 == 0 ? 0.0 : 0.3));
    std::vector<PathCell> path{{.x = below(WIDTH), .y = below(HEIGHT)}};
    const auto length = 1 + below(120);
    for (std::int64_t at = 1; at < length; ++at) {
      const auto& last = path.back();
      if (below(25) == 0) {
        path.push_back({.x = below(WIDTH), .y = below(HEIGHT)});
        continue;
      }
      path.push_back(
          {.x = std::clamp<std::int64_t>(last.x + below(3) - 1, 0, WIDTH - 1),
           .y =
               std::clamp<std::int64_t>(last.y + below(3) - 1, 0, HEIGHT - 1)});
    }
    const auto minX = below(WIDTH);
    const auto minY = below(HEIGHT);
    const auto maxX = std::min(WIDTH - 1, minX + below(12));
    const auto maxY = std::min(HEIGHT - 1, minY + below(12));
    const std::span<const PathCell> whole(path);
    std::vector<std::span<const PathCell>> runs;
    std::size_t after = 0;
    forEachRunNear(whole, reach, minX, minY, maxX, maxY,
                   [&](const std::size_t begin, const std::size_t end) {
                     EXPECT_LE(after, begin);
                     EXPECT_LT(begin, end);
                     after = end;
                     runs.push_back(whole.subspan(begin, end - begin));
                   });
    const auto expected = countsOf({whole}, stencil);
    const auto counts = countsOf(runs, stencil);
    for (auto y = minY; y <= maxY; ++y) {
      for (auto x = minX; x <= maxX; ++x) {
        const auto cell = static_cast<std::size_t>((y * WIDTH) + x);
        ASSERT_EQ(counts[cell], expected[cell])
            << "trial " << trial << " at (" << x << ", " << y << ")";
      }
    }
  }
}

/// The runs a cover gives for a path, in the order it gives them.
[[nodiscard]] std::vector<DiscCover::Run>
coverOf(DiscCover& cover, const std::vector<PathCell>& path) {
  std::vector<DiscCover::Run> runs;
  cover.forEachRun(std::span<const PathCell>(path), WIDTH, HEIGHT,
                   [&](const DiscCover::Run& run) { runs.push_back(run); });
  return runs;
}

/// A path that runs out and comes back over itself is covered once: the
/// cells within the disc of a cell of it, each in one run.
TEST(DiscCover, CoversAPathThatComesBackOverItselfOnce) {
  const auto stencil = stencilOf(2, 2.0);
  DiscCover cover(stencil);
  std::vector<PathCell> path;
  for (std::int64_t x = 10; x <= 14; ++x) {
    path.push_back({.x = x, .y = 10});
  }
  for (std::int64_t x = 14; x >= 10; --x) {
    path.push_back({.x = x, .y = 10});
  }
  const auto runs = coverOf(cover, path);
  // Rows 8 and 12 hold the tips of the discs, rows 9 to 11 their sides.
  const std::vector<
      std::pair<std::int64_t, std::pair<std::int64_t, std::int64_t>>>
      expected{{8, {10, 14}},
               {9, {9, 15}},
               {10, {8, 16}},
               {11, {9, 15}},
               {12, {10, 14}}};
  ASSERT_EQ(runs.size(), expected.size());
  for (std::size_t at = 0; at < runs.size(); ++at) {
    EXPECT_EQ(runs[at].y, expected[at].first);
    EXPECT_EQ(runs[at].from, expected[at].second.first);
    EXPECT_EQ(runs[at].to, expected[at].second.second);
  }
}

/// Random paths of steps, repeats and jumps, partly off the grid: the runs
/// of the cover hold every cell of the grid within the disc of a cell of the
/// path once, and no other cell. They come row by row and along each row,
/// and no two runs of a row meet.
TEST(DiscCover, HoldsEveryCellWithinTheDiscsOnceInOrder) {
  std::mt19937 random(20261214);
  const auto below = [&](const std::int64_t bound) {
    return static_cast<std::int64_t>(random() %
                                     static_cast<std::uint64_t>(bound));
  };
  for (int trial = 0; trial < 300; ++trial) {
    const auto reach = 1 + below(7);
    const auto stencil = stencilOf(static_cast<std::uint32_t>(reach),
                                   static_cast<double>(reach) -
                                       (0.1 * static_cast<double>(below(6))));
    DiscCover cover(stencil);
    std::vector<PathCell> path{
        {.x = below(WIDTH + 8) - 4, .y = below(HEIGHT + 8) - 4}};
    const auto length = 1 + below(150);
    for (std::int64_t at = 1; at < length; ++at) {
      const auto& last = path.back();
      if (below(20) == 0) {
        path.push_back({.x = below(WIDTH + 8) - 4, .y = below(HEIGHT + 8) - 4});
        continue;
      }
      path.push_back({.x = last.x + below(3) - 1, .y = last.y + below(3) - 1});
    }
    std::vector<int> expected(static_cast<std::size_t>(WIDTH * HEIGHT), 0);
    for (const auto& cell : path) {
      for (const auto& [dx, dy] : stencil.full) {
        const auto x = cell.x + dx;
        const auto y = cell.y + dy;
        if (x >= 0 && y >= 0 && x < WIDTH && y < HEIGHT) {
          expected[static_cast<std::size_t>((y * WIDTH) + x)] = 1;
        }
      }
    }
    std::vector<int> counts(expected.size(), 0);
    const auto runs = coverOf(cover, path);
    for (std::size_t at = 0; at < runs.size(); ++at) {
      const auto& run = runs[at];
      ASSERT_FALSE(run.empty()) << "trial " << trial;
      ASSERT_TRUE(run.y >= 0 && run.y < HEIGHT && run.from >= 0 &&
                  run.to < WIDTH)
          << "trial " << trial;
      if (at > 0) {
        const auto& before = runs[at - 1];
        EXPECT_TRUE(before.y < run.y ||
                    (before.y == run.y && before.to + 1 < run.from))
            << "trial " << trial << ", run " << at;
      }
      for (auto x = run.from; x <= run.to; ++x) {
        ++counts[static_cast<std::size_t>((run.y * WIDTH) + x)];
      }
    }
    ASSERT_EQ(counts, expected) << "trial " << trial;
  }
}

} // namespace
