/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

// The band of a way against a plain breadth-first walk over the same cells.

#include "mqt-scpd/grid/BitGrid.hpp"
#include "mqt-scpd/pipeline/BandWalk.hpp"
#include "mqt-scpd/routing/Path.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <random>
#include <utility>
#include <vector>

namespace mqt::scpd::pipeline {
namespace {

using Box = BandWalk::Box;

constexpr std::uint32_t WIDTH = 160;
constexpr std::uint32_t HEIGHT = 120;
/// No step count: the cell is outside the band.
constexpr std::int32_t NONE = -1;

/// The steps from `way` to every cell of `box` that is free in `closed`, by a
/// plain breadth-first walk onto the eight neighbours; `NONE` past `reach`.
std::vector<std::int32_t> stepsOf(const grid::BitGrid& closed, const Box& box,
                                  const routing::Path& way,
                                  const std::uint32_t reach) {
  std::vector<std::int32_t> steps(std::size_t{WIDTH} * HEIGHT, NONE);
  const auto inside = [&](const std::int64_t x, const std::int64_t y) {
    return x >= box.minX && x <= box.maxX && y >= box.minY && y <= box.maxY &&
           !closed.test(static_cast<std::size_t>((y * WIDTH) + x));
  };
  std::deque<std::size_t> queue;
  for (const auto& point : way) {
    const auto cell = (std::size_t{point.y} * WIDTH) + point.x;
    if (inside(point.x, point.y) && steps[cell] == NONE) {
      steps[cell] = 0;
      queue.push_back(cell);
    }
  }
  while (!queue.empty()) {
    const auto cell = queue.front();
    queue.pop_front();
    if (steps[cell] == static_cast<std::int32_t>(reach)) {
      continue;
    }
    const auto x = static_cast<std::int64_t>(cell % WIDTH);
    const auto y = static_cast<std::int64_t>(cell / WIDTH);
    for (std::int64_t dy = -1; dy <= 1; ++dy) {
      for (std::int64_t dx = -1; dx <= 1; ++dx) {
        const auto next =
            static_cast<std::size_t>(((y + dy) * WIDTH) + (x + dx));
        if (inside(x + dx, y + dy) && steps[next] == NONE) {
          steps[next] = steps[cell] + 1;
          queue.push_back(next);
        }
      }
    }
  }
  return steps;
}

/// A grid with rectangles of closed cells strewn over it.
grid::BitGrid strewn(const std::uint32_t seed, const int rectangles) {
  grid::BitGrid closed{WIDTH, HEIGHT};
  std::mt19937 random(seed);
  std::uniform_int_distribution<std::uint32_t> corner(0, WIDTH - 1);
  std::uniform_int_distribution<std::uint32_t> side(2, 14);
  for (int r = 0; r < rectangles; ++r) {
    const auto x0 = corner(random);
    const auto y0 = corner(random) % HEIGHT;
    const auto w = side(random);
    const auto h = side(random);
    for (auto y = y0; y < std::min(HEIGHT, y0 + h); ++y) {
      for (auto x = x0; x < std::min(WIDTH, x0 + w); ++x) {
        closed.set((std::size_t{y} * WIDTH) + x);
      }
    }
  }
  return closed;
}

/// A way of straight runs and diagonal turns from (20, 30).
routing::Path wayOf(const std::vector<std::pair<int, int>>& runs) {
  routing::Path way;
  std::int64_t x = 20;
  std::int64_t y = 30;
  constexpr std::int64_t DX[] = {1, 1, 0, -1, 1};
  constexpr std::int64_t DY[] = {0, 1, 1, 1, -1};
  for (const auto& [direction, length] : runs) {
    for (int step = 0; step < length; ++step) {
      x += DX[direction];
      y += DY[direction];
      way.push_back({.x = static_cast<std::uint32_t>(x),
                     .y = static_cast<std::uint32_t>(y)});
    }
  }
  return way;
}

const routing::Path WAY = wayOf({{0, 40}, {1, 20}, {2, 25}, {0, 30}, {4, 15}});

/// Every cell `open` opened in `corridor` (a clear bit) and the steps the
/// reference walk gives it agree, and the box returned spans those cells.
void expectBand(const grid::BitGrid& corridor, const Box& opened,
                const std::vector<std::int32_t>& steps) {
  Box spanned;
  for (std::uint32_t y = 0; y < HEIGHT; ++y) {
    for (std::uint32_t x = 0; x < WIDTH; ++x) {
      const auto cell = (std::size_t{y} * WIDTH) + x;
      ASSERT_EQ(!corridor.test(cell), steps[cell] != NONE)
          << "cell (" << x << ", " << y << ")";
      if (steps[cell] == NONE) {
        continue;
      }
      if (spanned.empty()) {
        spanned = {.minX = x, .minY = y, .maxX = x, .maxY = y};
      }
      spanned.minX = std::min<std::int64_t>(spanned.minX, x);
      spanned.maxX = std::max<std::int64_t>(spanned.maxX, x);
      spanned.minY = std::min<std::int64_t>(spanned.minY, y);
      spanned.maxY = std::max<std::int64_t>(spanned.maxY, y);
    }
  }
  EXPECT_EQ(opened, spanned);
}

TEST(BandWalk, OpensTheFreeCellsWithinTheReachOfTheWay) {
  for (const std::uint32_t seed : {1U, 2U, 3U}) {
    const auto closed = strewn(seed, 60);
    for (const std::uint32_t reach : {0U, 1U, 7U, 30U}) {
      const Box box{.minX = 5, .minY = 8, .maxX = 150, .maxY = 110};
      grid::BitGrid corridor{WIDTH, HEIGHT, true};
      BandWalk band;
      const auto opened =
          band.open(closed, nullptr, box, WAY, reach, false, corridor);
      expectBand(corridor, opened, stepsOf(closed, box, WAY, reach));
    }
  }
}

TEST(BandWalk, CountsTheStepsFromTheWay) {
  const auto closed = strewn(4, 60);
  const Box box{.minX = 0, .minY = 0, .maxX = WIDTH - 1, .maxY = HEIGHT - 1};
  grid::BitGrid corridor{WIDTH, HEIGHT, true};
  BandWalk band;
  (void)band.open(closed, nullptr, box, WAY, 25, true, corridor);
  const auto steps = stepsOf(closed, box, WAY, 25);
  for (std::uint32_t y = 0; y < HEIGHT; ++y) {
    for (std::uint32_t x = 0; x < WIDTH; ++x) {
      const auto cell = (std::size_t{y} * WIDTH) + x;
      EXPECT_EQ(band.depthAt({.x = x, .y = y}),
                static_cast<std::uint32_t>(std::max(0, steps[cell])))
          << "cell (" << x << ", " << y << ")";
    }
  }
  EXPECT_FALSE(band.depthAt({.x = WIDTH, .y = 0}).has_value());
}

TEST(BandWalk, ClosesTheBodiesToo) {
  const auto closed = strewn(5, 40);
  const auto bodies = strewn(6, 40);
  grid::BitGrid both = closed;
  for (std::size_t cell = 0; cell < std::size_t{WIDTH} * HEIGHT; ++cell) {
    if (bodies.test(cell)) {
      both.set(cell);
    }
  }
  const Box box{.minX = 3, .minY = 2, .maxX = 140, .maxY = 100};
  grid::BitGrid corridor{WIDTH, HEIGHT, true};
  BandWalk band;
  const auto opened = band.open(closed, &bodies, box, WAY, 20, false, corridor);
  expectBand(corridor, opened, stepsOf(both, box, WAY, 20));
}

TEST(BandWalk, DoesNotReachAroundAWall) {
  // A wall three cells below a straight way, past whose end it runs on for
  // eleven cells: a cell just below the wall lies four steps from the way
  // straight across it, but the walk has to go round the end of the wall.
  grid::BitGrid closed{WIDTH, HEIGHT};
  for (std::uint32_t x = 0; x < 72; ++x) {
    closed.set((std::size_t{33} * WIDTH) + x);
  }
  const routing::Path way = wayOf({{0, 40}});
  const Box box{.minX = 0, .minY = 0, .maxX = WIDTH - 1, .maxY = HEIGHT - 1};
  grid::BitGrid corridor{WIDTH, HEIGHT, true};
  BandWalk band;
  (void)band.open(closed, nullptr, box, way, 10, true, corridor);
  EXPECT_TRUE(corridor.test((std::size_t{34} * WIDTH) + 40));
  EXPECT_FALSE(corridor.test((std::size_t{32} * WIDTH) + 40));
  EXPECT_EQ(band.depthAt({.x = 40, .y = 32}), 2U);
}

TEST(BandWalk, VisitsTheCellsBeyondALimitLevelByLevel) {
  const auto closed = strewn(7, 50);
  const Box box{.minX = 0, .minY = 0, .maxX = WIDTH - 1, .maxY = HEIGHT - 1};
  grid::BitGrid corridor{WIDTH, HEIGHT, true};
  BandWalk band;
  (void)band.open(closed, nullptr, box, WAY, 12, true, corridor);
  const auto steps = stepsOf(closed, box, WAY, 12);
  for (const std::uint32_t limit : {0U, 5U, 11U, 12U, 13U}) {
    std::vector<std::size_t> visited;
    std::int32_t last = 0;
    band.forEachBeyond(limit, [&](const std::size_t cell) {
      EXPECT_GE(steps[cell], last);
      last = steps[cell];
      visited.push_back(cell);
    });
    std::vector<std::size_t> beyond;
    for (std::size_t cell = 0; cell < steps.size(); ++cell) {
      if (steps[cell] > static_cast<std::int32_t>(limit)) {
        beyond.push_back(cell);
      }
    }
    std::ranges::sort(visited);
    EXPECT_EQ(visited, beyond) << "limit " << limit;
  }
}

TEST(BandWalk, WalksAgainOnceACellOfTheBoxChanges) {
  auto bodies = strewn(8, 20);
  const auto closed = strewn(9, 30);
  const Box box{.minX = 0, .minY = 0, .maxX = 150, .maxY = 110};
  BandWalk band;
  for (int change = 0; change < 3; ++change) {
    grid::BitGrid corridor{WIDTH, HEIGHT, true};
    const auto opened =
        band.open(closed, &bodies, box, WAY, 15, true, corridor);
    grid::BitGrid both = closed;
    for (std::size_t cell = 0; cell < std::size_t{WIDTH} * HEIGHT; ++cell) {
      if (bodies.test(cell)) {
        both.set(cell);
      }
    }
    const auto steps = stepsOf(both, box, WAY, 15);
    expectBand(corridor, opened, steps);
    EXPECT_EQ(band.depthAt({.x = 61, .y = 43}),
              static_cast<std::uint32_t>(
                  std::max(0, steps[(std::size_t{43} * WIDTH) + 61])));
    // A body next to the way's first turn, then gone again.
    for (std::uint32_t y = 36; y < 46; ++y) {
      for (std::uint32_t x = 58; x < 64; ++x) {
        bodies.set((std::size_t{y} * WIDTH) + x, change == 0);
      }
    }
  }
}

TEST(BandWalk, OpensTheSameBandForTheSameWayAgain) {
  const auto closed = strewn(10, 40);
  const Box box{.minX = 10, .minY = 10, .maxX = 140, .maxY = 100};
  BandWalk band;
  grid::BitGrid first{WIDTH, HEIGHT, true};
  const auto openedFirst =
      band.open(closed, nullptr, box, WAY, 9, false, first);
  grid::BitGrid again{WIDTH, HEIGHT, true};
  const auto openedAgain =
      band.open(closed, nullptr, box, WAY, 9, false, again);
  EXPECT_EQ(openedFirst, openedAgain);
  for (std::size_t cell = 0; cell < std::size_t{WIDTH} * HEIGHT; ++cell) {
    ASSERT_EQ(first.test(cell), again.test(cell)) << "cell " << cell;
  }
  // Another reach, another way, and the depths asked for: each its own band.
  for (const auto& [way, reach] :
       {std::pair{WAY, 4U}, std::pair{wayOf({{0, 30}}), 4U}}) {
    grid::BitGrid corridor{WIDTH, HEIGHT, true};
    const auto opened =
        band.open(closed, nullptr, box, way, reach, true, corridor);
    const auto steps = stepsOf(closed, box, way, reach);
    expectBand(corridor, opened, steps);
    EXPECT_EQ(band.depthAt({.x = 15, .y = 15}),
              static_cast<std::uint32_t>(
                  std::max(0, steps[(std::size_t{15} * WIDTH) + 15])));
  }
}

TEST(BandWalk, ReadsZeroStepsOffTheBandWhenTheStepsAreAskedFor) {
  // Without the steps asked for, a walk leaves the steps of the cells it
  // does not enter as they were. A walk that asks for them, of the same way
  // as the walk before it, reads zero there.
  const grid::BitGrid closed{WIDTH, HEIGHT};
  const Box box{.minX = 0, .minY = 0, .maxX = WIDTH - 1, .maxY = HEIGHT - 1};
  const auto far = wayOf({{0, 30}, {2, 60}});
  const auto near = wayOf({{0, 30}});
  BandWalk band;
  for (const auto& [way, depths] :
       {std::pair{far, false}, std::pair{near, false}, std::pair{near, true}}) {
    grid::BitGrid corridor{WIDTH, HEIGHT, true};
    (void)band.open(closed, nullptr, box, way, 5, depths, corridor);
  }
  EXPECT_EQ(band.depthAt({.x = 50, .y = 80}), 0U);
  EXPECT_EQ(band.depthAt({.x = 52, .y = 80}), 0U);
  EXPECT_EQ(band.depthAt({.x = 40, .y = 33}), 3U);
}

} // namespace
} // namespace mqt::scpd::pipeline
