/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/grid/BitGrid.hpp"
#include "mqt-scpd/grid/GridMetrics.hpp"
#include "mqt-scpd/grid/PortBands.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <initializer_list>
#include <limits>
#include <vector>

namespace {

using namespace mqt::scpd::grid;

/// A grid of 101 by 101 cells over 1000 by 1000 layout units, so a cell is
/// about ten units wide.
GridMetrics tenUnits() {
  return GridMetrics::fit(
      BoundingBox{.minX = 0.0, .minY = 0.0, .maxX = 1000.0, .maxY = 1000.0},
      101, 101);
}

TEST(PortBands, OrientationsStepAlongTheAxesAndDiagonals) {
  EXPECT_EQ(orientationStep(0.0), (Step{.x = 1, .y = 0}));
  EXPECT_EQ(orientationStep(90.0), (Step{.x = 0, .y = 1}));
  EXPECT_EQ(orientationStep(180.0), (Step{.x = -1, .y = 0}));
  EXPECT_EQ(orientationStep(270.0), (Step{.x = 0, .y = -1}));
  EXPECT_EQ(orientationStep(45.0), (Step{.x = 1, .y = 1}));
  EXPECT_EQ(orientationStep(495.0), (Step{.x = -1, .y = 1}));
  EXPECT_EQ(orientationStep(std::ldexp(360.0, 60)), (Step{.x = 1, .y = 0}));
  EXPECT_TRUE(orientationStep(225.0).diagonal());
  EXPECT_FALSE(orientationStep(90.0).diagonal());
}

TEST(PortBands, WidthsAndLengthsComeFromTheRules) {
  // 185 units on 10 unit cells: 19 cells, an odd square, half 9.
  constexpr Step straight{.x = 0, .y = 1};
  constexpr Step diagonal{.x = 1, .y = 1};
  EXPECT_EQ(bandHalfWidth(185.0, tenUnits(), straight), 9U);
  EXPECT_EQ(bandHalfWidth(185.0, tenUnits(), diagonal), 6U);
  EXPECT_EQ(bandHalfWidth(200.0, tenUnits(), straight), 10U);
  EXPECT_EQ(bandLength(100.0, tenUnits(), straight), 10U);
  EXPECT_EQ(bandLength(100.0, tenUnits(), diagonal), 7U);
  EXPECT_EQ(bandHalfWidth(185.0, tenUnits(), Step{}), 0U);
  EXPECT_EQ(bandLength(100.0, tenUnits(), Step{}), 0U);
}

TEST(PortBands, OnCellsThatAreNotSquareEachAxisCountsItsOwnStep) {
  // Cells ten units wide and five units high.
  const auto grid = GridMetrics::fit(
      BoundingBox{.minX = 0.0, .minY = 0.0, .maxX = 1000.0, .maxY = 1000.0},
      101, 201);
  constexpr Step alongX{.x = 1, .y = 0};
  constexpr Step alongY{.x = 0, .y = -1};
  // Along x a step is ten units long, and the width runs over five unit
  // cells: 185 units are 37 cells, half 18.
  EXPECT_EQ(bandLength(100.0, grid, alongX), 10U);
  EXPECT_EQ(bandHalfWidth(185.0, grid, alongX), 18U);
  // Along y the two swap: 20 steps, and 19 ten unit cells across, half 9.
  EXPECT_EQ(bandLength(100.0, grid, alongY), 20U);
  EXPECT_EQ(bandHalfWidth(185.0, grid, alongY), 9U);
  // A diagonal step is the diagonal of one cell, about 11.18 units long.
  EXPECT_EQ(bandLength(100.0, grid, Step{.x = 1, .y = 1}), 8U);
}

TEST(PortBands, BoundsTheCellCountsOfLongAndWideBands) {
  const auto distance = std::numeric_limits<double>::max();
  constexpr auto maxCells = std::numeric_limits<std::uint32_t>::max();
  for (const auto step : {Step{.x = 1, .y = 0}, Step{.x = -1, .y = 1}}) {
    EXPECT_EQ(bandLength(distance, tenUnits(), step), maxCells);
    EXPECT_EQ(bandHalfWidth(distance, tenUnits(), step), maxCells);
  }
}

TEST(PortBands, AStraightBandCoversItsStrips) {
  BitGrid mask(50, 50);
  const PortBand band{.center = DCoord(25, 25),
                      .step = {.x = 0, .y = 1},
                      .forward = 5,
                      .backward = 3,
                      .halfWidth = 2};
  const StampedBand stamped = stampBand(mask, band);
  EXPECT_EQ(stamped.cells.size(), 9U * 5U);
  EXPECT_EQ(mask.count(), 45U);
  EXPECT_EQ(stamped.lastForwardCenter, DCoord(25, 30));
  EXPECT_TRUE(mask.testCell(23, 30));
  EXPECT_TRUE(mask.testCell(27, 22));
  EXPECT_FALSE(mask.testCell(28, 25));
  EXPECT_FALSE(mask.testCell(25, 31));
  EXPECT_FALSE(mask.testCell(25, 21));
}

TEST(PortBands, ADiagonalBandHasNoGaps) {
  BitGrid mask(60, 60);
  const PortBand band{.center = DCoord(20, 20),
                      .step = {.x = 1, .y = 1},
                      .forward = 10,
                      .backward = 0,
                      .halfWidth = 1};
  const StampedBand stamped = stampBand(mask, band);
  EXPECT_EQ(stamped.lastForwardCenter, DCoord(30, 30));
  // Every strip center and the joining cell between diagonal neighbors.
  for (uint32_t d = 0; d <= 10; ++d) {
    EXPECT_TRUE(mask.testCell(20 + d, 20 + d));
    if (d > 0) {
      EXPECT_TRUE(mask.testCell(20 + d, 20 + d - 1));
    }
  }
}

TEST(PortBands, PlacingKeepsObstaclesThatWereThereBefore) {
  BitGrid before(50, 50);
  BitGrid mask = before;
  const PortBand band{.center = DCoord(25, 25),
                      .step = {.x = 1, .y = 0},
                      .forward = 4,
                      .backward = 0,
                      .halfWidth = 1};
  StampedBand stamped = stampBand(mask, band);
  auto target = placeTargetBeyondBand(mask, before, stamped, band.step);
  ASSERT_TRUE(target.has_value());
  EXPECT_EQ(*target, (static_cast<std::size_t>(25) * 50) + 30);
  EXPECT_EQ(mask.count(), stamped.cells.size());

  // An obstacle on the ideal target: the band is undone and the target
  // moves past the obstacle.
  before.setCell(30, 25);
  before.setCell(31, 25);
  mask = before;
  stamped = stampBand(mask, band);
  target = placeTargetBeyondBand(mask, before, stamped, band.step);
  ASSERT_TRUE(target.has_value());
  EXPECT_FALSE(before.test(*target));
  EXPECT_FALSE(mask.test(*target));
  EXPECT_FALSE(mask.testCell(27, 25));
  EXPECT_TRUE(mask.testCell(30, 25));
}

TEST(PortBands, ADiagonalBandHasNoGapsBehindThePortEither) {
  BitGrid mask(60, 60);
  const PortBand band{.center = DCoord(30, 30),
                      .step = {.x = -1, .y = 1},
                      .forward = 0,
                      .backward = 4,
                      .halfWidth = 0};
  static_cast<void>(stampBand(mask, band));
  for (uint32_t d = 1; d <= 4; ++d) {
    EXPECT_TRUE(mask.testCell(30 + d, 30 - d));
    EXPECT_TRUE(mask.testCell(30 + d, 30 - d + 1));
  }
}

TEST(PortBands, ABandAtTheEdgeStopsAtTheGrid) {
  BitGrid mask(20, 20);
  const PortBand band{.center = DCoord(1, 10),
                      .step = {.x = 0, .y = 1},
                      .forward = 2,
                      .backward = 0,
                      .halfWidth = 3};
  const StampedBand stamped = stampBand(mask, band);
  // Of each strip of seven cells, the two left of x = 0 are not on the grid.
  EXPECT_EQ(stamped.cells.size(), 5U * 3U);
  EXPECT_TRUE(mask.testCell(0, 12));
  EXPECT_TRUE(mask.testCell(4, 10));
}

TEST(PortBands, PlacingWithoutAStepTakesTheNearestFreeCell) {
  BitGrid before(50, 50);
  before.setCell(30, 25);
  BitGrid mask = before;
  const PortBand band{.center = DCoord(25, 25),
                      .step = {.x = 1, .y = 0},
                      .forward = 5,
                      .backward = 0,
                      .halfWidth = 0};
  const StampedBand stamped = stampBand(mask, band);
  const auto target =
      placeTargetBeyondBand(mask, before, stamped, Step{.x = 0, .y = 0});
  ASSERT_TRUE(target.has_value());
  EXPECT_FALSE(before.test(*target));
  // The obstacle is one cell, so a free cell touches it.
  EXPECT_LE(std::abs(static_cast<int>(*target % 50) - 30), 1);
  EXPECT_LE(std::abs(static_cast<int>(*target / 50) - 25), 1);
}

TEST(PortBands, PlacingFallsBackWhenTheWalkLeavesTheGrid) {
  // Everything from x = 28 to the edge was blocked before the band, so the
  // walk past the obstacle reaches the edge and the nearest free cell lies
  // behind the port.
  BitGrid before(50, 50);
  for (uint32_t y = 0; y < 50; ++y) {
    for (uint32_t x = 28; x < 50; ++x) {
      before.setCell(x, y);
    }
  }
  BitGrid mask = before;
  const PortBand band{.center = DCoord(25, 25),
                      .step = {.x = 1, .y = 0},
                      .forward = 4,
                      .backward = 0,
                      .halfWidth = 1};
  const StampedBand stamped = stampBand(mask, band);
  const auto target = placeTargetBeyondBand(mask, before, stamped, band.step);
  ASSERT_TRUE(target.has_value());
  EXPECT_FALSE(before.test(*target));
  EXPECT_EQ(*target % 50, 27U);
  EXPECT_FALSE(mask.test(*target));
}

TEST(PortBands, PlacingBeyondABandThatRunsOffTheGridUndoesTheBand) {
  // The band reaches past the right edge, so no cell lies beyond it. The band
  // is undone, and the walk takes the cell at the edge where the band left
  // the grid, which was free before the bands.
  const BitGrid before(20, 20);
  BitGrid mask = before;
  const PortBand band{.center = DCoord(17, 10),
                      .step = {.x = 1, .y = 0},
                      .forward = 5,
                      .backward = 0,
                      .halfWidth = 1};
  const StampedBand stamped = stampBand(mask, band);
  EXPECT_FALSE(stamped.lastForwardOnGrid);
  const auto target = placeTargetBeyondBand(mask, before, stamped, band.step);
  ASSERT_TRUE(target.has_value());
  EXPECT_EQ(*target, (10U * 20U) + 19U);
  EXPECT_FALSE(mask.test(*target));
  // The band was undone, so only the target changed the mask.
  for (std::size_t cell = 0; cell < 400; ++cell) {
    if (cell != *target) {
      EXPECT_FALSE(mask.test(cell)) << cell;
    }
  }
}

TEST(PortBands, ClipsWideDiagonalStripsAndKeepsTheIntendedEnd) {
  BitGrid before(13, 7);
  before.setCell(0, 0);
  before.setCell(12, 6);
  BitGrid mask = before;
  constexpr auto maxCells = std::numeric_limits<std::uint32_t>::max();
  const PortBand band{.center = DCoord(9, 2),
                      .step = {.x = 1, .y = -1},
                      .forward = maxCells,
                      .backward = maxCells,
                      .halfWidth = maxCells};

  const auto stamped = stampBand(mask, band);
  EXPECT_EQ(mask.count(), 13U * 7U);
  EXPECT_EQ(stamped.cells.size(), mask.count());
  EXPECT_EQ(std::ranges::count(stamped.wasBlocked, true), 2);
  EXPECT_EQ(stamped.lastForwardCenter, DCoord(12, 0));
  EXPECT_FALSE(stamped.lastForwardOnGrid);

  const auto target = placeTargetBeyondBand(mask, before, stamped, band.step);
  ASSERT_TRUE(target.has_value());
  EXPECT_EQ(*target, 12U);
  EXPECT_EQ(mask, before);
}

TEST(PortBands, PlacingFindsNoTargetOnAFullGrid) {
  BitGrid before(10, 10);
  for (std::size_t cell = 0; cell < 100; ++cell) {
    before.set(cell, true);
  }
  BitGrid mask = before;
  const PortBand band{.center = DCoord(5, 5),
                      .step = {.x = 1, .y = 0},
                      .forward = 2,
                      .backward = 0,
                      .halfWidth = 0};
  const StampedBand stamped = stampBand(mask, band);
  EXPECT_FALSE(
      placeTargetBeyondBand(mask, before, stamped, band.step).has_value());
}

TEST(PortBands, TheGapBehindAnIslandRunsFromTheIslandIntoTheBody) {
  // A body of artwork fills the rows up to y = 4, and the island of the port
  // fills x 13 to 17 over y 10 to 12. The port at (15, 12) faces up, so the
  // gap runs down from the island over y 9 to 5 into the body.
  BitGrid artwork(30, 30);
  for (uint32_t y = 0; y <= 4; ++y) {
    for (uint32_t x = 0; x < 30; ++x) {
      artwork.setCell(x, y, true);
    }
  }
  for (uint32_t y = 10; y <= 12; ++y) {
    for (uint32_t x = 13; x <= 17; ++x) {
      artwork.setCell(x, y, true);
    }
  }
  IslandGap gap{.center = DCoord(15, 12),
                .step = {.x = 0, .y = 1},
                .halfWidth = 1,
                .reach = 20,
                .intoBody = 2};
  std::vector<std::size_t> expected;
  for (uint32_t y = 5; y <= 9; ++y) {
    for (uint32_t x = 14; x <= 16; ++x) {
      expected.push_back((static_cast<std::size_t>(y) * 30) + x);
    }
  }
  EXPECT_EQ(gapBehindIsland(artwork, gap), expected);

  // A port on the free cell just in front of its island has the same gap.
  auto offIsland = gap;
  offIsland.center = DCoord(15, 13);
  EXPECT_EQ(gapBehindIsland(artwork, offIsland), expected);

  // Two free cells in front of the island: the port stands on no island.
  auto freePort = gap;
  freePort.center = DCoord(15, 14);
  EXPECT_TRUE(gapBehindIsland(artwork, freePort).empty());

  // A body beyond the reach leaves no gap.
  gap.reach = 7;
  EXPECT_TRUE(gapBehindIsland(artwork, gap).empty());
}

TEST(PortBands, TheGapBehindADiagonalIslandHasNoCornerToSlipThrough) {
  // The port at (15, 15) faces up and to the right. The island is its own
  // cell and the body the cell (11, 11); the gap lies between them.
  BitGrid artwork(30, 30);
  artwork.setCell(15, 15, true);
  artwork.setCell(11, 11, true);
  const IslandGap gap{.center = DCoord(15, 15),
                      .step = {.x = 1, .y = 1},
                      .halfWidth = 0,
                      .reach = 10,
                      .intoBody = 0};
  // Along the axis lie (14, 14), (13, 13) and (12, 12), and beside each of
  // them the cell one step along x, which closes the corner between two
  // cells of the axis.
  const std::vector<std::size_t> expected{(12U * 30U) + 12U, (12U * 30U) + 13U,
                                          (13U * 30U) + 13U, (13U * 30U) + 14U,
                                          (14U * 30U) + 14U, (14U * 30U) + 15U};
  EXPECT_EQ(gapBehindIsland(artwork, gap), expected);
}

TEST(PortBands, DiggingFreesTheFirstCellBeyondTheBandAndItsNeighbors) {
  BitGrid mask(50, 50, true);
  const PortBand band{.center = DCoord(25, 25),
                      .step = {.x = 1, .y = 0},
                      .forward = 5,
                      .backward = 2,
                      .halfWidth = 1};
  const StampedBand stamped = stampBand(mask, band);
  EXPECT_FALSE(digTargetBeyondBand(mask, stamped, {}).has_value());
  BitGrid empty;
  EXPECT_FALSE(digTargetBeyondBand(empty, stamped, band.step).has_value());
  const auto target = digTargetBeyondBand(mask, stamped, band.step);
  ASSERT_TRUE(target.has_value());
  EXPECT_EQ(*target, (25U * 50U) + 31U);
  BitGrid obstacles(50, 50);
  obstacles.setCell(31, 24, true);
  mask.setCell(31, 24, true);
  EXPECT_EQ(digTargetBeyondBand(mask, stamped, band.step, &obstacles), target);
  EXPECT_TRUE(mask.testCell(31, 24));
  obstacles.set(*target, true);
  EXPECT_FALSE(
      digTargetBeyondBand(mask, stamped, band.step, &obstacles).has_value());
  // The target and its neighbors are free, except the cells of the band,
  // which keep the approach closed up to the target.
  EXPECT_FALSE(mask.testCell(31, 25));
  EXPECT_FALSE(mask.testCell(32, 24));
  EXPECT_FALSE(mask.testCell(32, 26));
  EXPECT_TRUE(mask.testCell(30, 25));
  EXPECT_TRUE(mask.testCell(30, 24));
}

TEST(PortBands, DiggingWalksOutOfTheJoiningCellsOfADiagonalBand) {
  BitGrid mask(60, 60);
  const PortBand band{.center = DCoord(20, 20),
                      .step = {.x = 1, .y = 1},
                      .forward = 6,
                      .backward = 0,
                      .halfWidth = 2};
  const StampedBand stamped = stampBand(mask, band);
  const auto target = digTargetBeyondBand(mask, stamped, band.step);
  ASSERT_TRUE(target.has_value());
  // The target lies on the axis of the band, beyond every cell of it.
  const auto x = *target % 60;
  const auto y = *target / 60;
  EXPECT_EQ(x, y);
  EXPECT_GE(x, 27U);
  EXPECT_TRUE(std::ranges::find(stamped.cells, *target) == stamped.cells.end());
  EXPECT_FALSE(mask.test(*target));
}

TEST(PortBands, DiggingThroughABandThatRunsOffTheGridTakesAFreedCell) {
  // The band reaches past the right edge of a grid that is closed
  // everywhere, so no cell lies beyond it. The walk frees the band cells it
  // crosses until it leaves the grid, and the nearest of them is the target.
  BitGrid mask(10, 10, true);
  const PortBand band{.center = DCoord(5, 5),
                      .step = {.x = 1, .y = 0},
                      .forward = 10,
                      .backward = 0,
                      .halfWidth = 0};
  const StampedBand stamped = stampBand(mask, band);
  const auto target = digTargetBeyondBand(mask, stamped, band.step);
  ASSERT_TRUE(target.has_value());
  EXPECT_EQ(*target, (5U * 10U) + 9U);
  EXPECT_FALSE(mask.test(*target));
  EXPECT_EQ(mask.count(), 99U);
}

} // namespace
