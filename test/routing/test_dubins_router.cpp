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
#include "mqt-scpd/routing/DubinsRouter.hpp"
#include "mqt-scpd/routing/Heading.hpp"
#include "mqt-scpd/routing/Path.hpp"
#include "mqt-scpd/routing/PathGeometry.hpp"
#include "mqt-scpd/routing/Primitives.hpp"
#include "mqt-scpd/routing/SearchScratch.hpp"
#include "mqt-scpd/routing/SelfIntersection.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <random>
#include <stdexcept>
#include <vector>

namespace {

using namespace mqt::scpd;
using namespace mqt::scpd::routing;

constexpr uint32_t WIDTH = 300;
constexpr uint32_t HEIGHT = 200;

/// A router over an empty grid, with its scratch and its grids.
struct Fixture {
  std::shared_ptr<const MovePrimitives> primitives =
      std::make_shared<const MovePrimitives>(5);
  SearchScratch scratch{WIDTH, HEIGHT};
  grid::BitGrid obstacles{WIDTH, HEIGHT};
  grid::BitGrid corridor{WIDTH, HEIGHT};
  std::vector<uint16_t> wire =
      std::vector<uint16_t>(static_cast<std::size_t>(WIDTH) * HEIGHT, 0);
  DubinsRouter router{primitives,
                      scratch,
                      {.startStraightLength = 10,
                       .endStraightLength = 10,
                       .minRadius = 5,
                       .bendPenalty = 500}};

  Fixture() {
    router.attachObstacles(&obstacles);
    router.attachCorridor(&corridor);
    router.attachWireProximity(&wire);
  }

  /// Block a rectangle of the corridor, both bounds included.
  void block(const uint32_t x0, const uint32_t y0, const uint32_t x1,
             const uint32_t y1) {
    for (uint32_t y = y0; y <= y1; ++y) {
      for (uint32_t x = x0; x <= x1; ++x) {
        corridor.setCell(x, y);
        obstacles.setCell(x, y);
      }
    }
    router.attachCorridor(&corridor);
  }
};

/// Whether every cell of a path is clear of a mask.
bool avoids(const Path& path, const grid::BitGrid& mask) {
  for (const PathPoint& point : path) {
    if (point.x < mask.width() && point.y < mask.height() &&
        mask.testCell(point.x, point.y)) {
      return false;
    }
  }
  return true;
}

const RoutingObjective ACROSS{
    {.x = 30, .y = 100, .heading = 6, .primitive = 0},
    {.x = 260, .y = 100, .heading = 6, .primitive = 0}};

TEST(DubinsRouter, RoutesFromTheSourceToTheTarget) {
  Fixture f;
  const Path path = f.router.route(ACROSS);
  ASSERT_FALSE(path.empty());
  EXPECT_EQ(path.front().x, ACROSS.source.x);
  EXPECT_EQ(path.front().y, ACROSS.source.y);
  EXPECT_EQ(path.front().heading, ACROSS.source.heading);
  EXPECT_EQ(path.back().x, ACROSS.target.x);
  EXPECT_EQ(path.back().y, ACROSS.target.y);
  EXPECT_EQ(path.back().heading, ACROSS.target.heading);
  // A clear grid gives the straight line, so no bend is paid for.
  EXPECT_EQ(countBends(path), 0U);
}

TEST(DubinsRouter, TheStubsOutOfTheEndsAreStraight) {
  Fixture f;
  // The two ends face each other across a wall with one gap, so the path
  // has to bend in the middle while both ends still leave straight.
  f.block(140, 0, 150, 80);
  f.block(140, 120, 150, HEIGHT - 1);
  const Path path = f.router.route(ACROSS);
  ASSERT_FALSE(path.empty());
  for (uint32_t i = 0; i <= 10; ++i) {
    EXPECT_EQ(path[i].heading, ACROSS.source.heading) << i;
    EXPECT_EQ(path[i].y, ACROSS.source.y) << i;
  }
  const std::size_t n = path.size();
  for (std::size_t i = n - 11; i < n; ++i) {
    EXPECT_EQ(path[i].heading, ACROSS.target.heading) << i;
    EXPECT_EQ(path[i].y, ACROSS.target.y) << i;
  }
}

TEST(DubinsRouter, TheCorridorIsNeverEntered) {
  Fixture f;
  f.block(120, 60, 180, 140);
  const Path path = f.router.route(ACROSS);
  ASSERT_FALSE(path.empty());
  EXPECT_TRUE(avoids(path, f.corridor));
  EXPECT_GT(countBends(path), 0U);
}

TEST(DubinsRouter, AnUnreachableTargetGivesAnEmptyPath) {
  Fixture f;
  for (uint32_t y = 0; y < HEIGHT; ++y) {
    f.corridor.setCell(150, y);
  }
  f.router.attachCorridor(&f.corridor);
  EXPECT_TRUE(f.router.route(ACROSS).empty());
}

TEST(DubinsRouter, ATargetNoMoveCanArriveOnEndsTheSearchAtOnce) {
  Fixture f;
  // A wall just west of the target's stub end, across every row an arc
  // that ends eastward on the target could sweep, with the ends of the wall
  // open: the target cell is reachable from the east, but no move ends on
  // it at its heading.
  const uint32_t stubEnd = ACROSS.target.x - 10;
  f.block(stubEnd - 12, ACROSS.target.y - 12, stubEnd - 1,
          ACROSS.target.y + 12);
  EXPECT_TRUE(f.router.route(ACROSS).empty());
  // The search finds that out before it exhausts the corridor: it expands
  // fewer states than the corridor has cells.
  EXPECT_LT(f.router.lastSearchExpansions(), 1000U);
  // The same wall with a gap in front of the stub end leaves a way.
  for (uint32_t x = stubEnd - 12; x < stubEnd; ++x) {
    f.corridor.setCell(x, ACROSS.target.y, false);
    f.obstacles.setCell(x, ACROSS.target.y, false);
  }
  f.router.attachCorridor(&f.corridor);
  EXPECT_FALSE(f.router.route(ACROSS).empty());
}

/// A router that routes one corridor after another finds, for the last of
/// them, the way a fresh router finds, whether or not the static proximity
/// changed between the two.
TEST(DubinsRouter, AReusedRouterRoutesAsAFreshOne) {
  for (const bool newProximity : {false, true}) {
    Fixture reused;
    reused.block(100, 60, 110, HEIGHT - 1);
    ASSERT_FALSE(reused.router.route(ACROSS, true).empty());
    for (uint32_t y = 60; y < HEIGHT; ++y) {
      for (uint32_t x = 100; x <= 110; ++x) {
        reused.corridor.setCell(x, y, false);
        reused.obstacles.setCell(x, y, false);
      }
    }
    reused.block(180, 0, 190, 140);
    Fixture fresh;
    fresh.block(180, 0, 190, 140);
    if (newProximity) {
      reused.router.computeStaticProximity(4, 20);
      fresh.router.computeStaticProximity(4, 20);
    }
    fresh.router.attachCorridor(&fresh.corridor);
    const Path again = reused.router.route(ACROSS, true);
    ASSERT_FALSE(again.empty()) << newProximity;
    EXPECT_EQ(again, fresh.router.route(ACROSS, true)) << newProximity;
  }
}

TEST(DubinsRouter, AStubThatLeavesTheGridIsNotRoutable) {
  Fixture f;
  // The source sits closer to the edge than its own straight stub.
  const RoutingObjective offGrid{
      {.x = 3, .y = 100, .heading = 2, .primitive = 0},
      {.x = 260, .y = 100, .heading = 6, .primitive = 0}};
  EXPECT_TRUE(f.router.route(offGrid).empty());
}

TEST(DubinsRouter, EveryTurnOfThePathIsAnArcOfThePrimitives) {
  Fixture f;
  f.block(120, 0, 130, 120);
  const Path path = f.router.route(ACROSS);
  ASSERT_FALSE(path.empty());
  const SegmentedPath segmented = reconstructSegments(*f.primitives, path);
  ASSERT_GE(segmented.segments.size(), 3U);
  // Every segment is a move of the primitive table, and its exit heading is
  // the heading of the next segment. A path can therefore only turn by
  // running an arc of the bend radius; there is no corner anywhere.
  for (std::size_t i = 0; i + 1 < segmented.segments.size(); ++i) {
    const PathSegment& segment = segmented.segments[i];
    const Primitive* move =
        f.primitives->find(segment.heading, segment.primitive);
    ASSERT_NE(move, nullptr) << i;
    EXPECT_EQ(move->exitHeading, segmented.segments[i + 1].heading) << i;
  }
  // A turn spans at least the bend radius along the axis it turns into.
  for (const PathSegment& segment : segmented.segments) {
    if (segment.straight) {
      continue;
    }
    const Primitive* move =
        f.primitives->find(segment.heading, segment.primitive);
    ASSERT_NE(move, nullptr);
    EXPECT_GE(std::max(std::abs(move->dx), std::abs(move->dy)), 4);
  }
}

TEST(DubinsRouter, TheOctileHeuristicFindsAPathOfTheSameCost) {
  Fixture f;
  f.block(120, 60, 180, 140);
  const Path field = f.router.route(ACROSS);
  f.router.setHeuristic(Heuristic::Octile);
  const Path octile = f.router.route(ACROSS);
  ASSERT_FALSE(field.empty());
  ASSERT_FALSE(octile.empty());
  EXPECT_EQ(countBends(field), countBends(octile));
  EXPECT_EQ(f.router.heuristic(), Heuristic::Octile);
}

TEST(DubinsRouter, ASearchFromAClosedCellLeavesThroughItsOpenNeighbours) {
  // The search may start on a closed cell, which the field never reaches:
  // the moves out of it run over its open neighbours. The way costs what
  // the search with the octile distance finds.
  Fixture f;
  f.block(120, 60, 180, 140);
  // The fixture's start stub is ten cells long: the search starts at its
  // end.
  f.corridor.setCell(ACROSS.source.x + 10, ACROSS.source.y);
  f.router.attachCorridor(&f.corridor);
  ASSERT_FALSE(f.router.route(ACROSS).empty());
  const auto cost = f.router.lastSearchCost();
  f.router.setHeuristic(Heuristic::Octile);
  ASSERT_FALSE(f.router.route(ACROSS).empty());
  EXPECT_EQ(f.router.lastSearchCost(), cost);
}

TEST(DubinsRouter, AWayThatTurnsFarFromTheTargetIsFound) {
  // The source faces away from the target in a channel too narrow to turn
  // in. Behind the source, a zigzag of cells joins the channel to the room
  // of the target: the field passes it, a move does not. The way runs to a
  // room at the far end of the channel, turns there and comes back through
  // a second channel. The search reads the field far beyond the source, and
  // the way costs what the search with the octile distance finds.
  Fixture f;
  f.block(0, 0, WIDTH - 1, HEIGHT - 1);
  const auto open = [&](const uint32_t x0, const uint32_t y0, const uint32_t x1,
                        const uint32_t y1) {
    for (uint32_t y = y0; y <= y1; ++y) {
      for (uint32_t x = x0; x <= x1; ++x) {
        f.corridor.setCell(x, y, false);
        f.obstacles.setCell(x, y, false);
      }
    }
  };
  open(20, 20, 80, 180);
  open(250, 20, 290, 180);
  open(96, 97, 249, 103);
  open(81, 30, 249, 38);
  for (uint32_t x = 81; x < 96; ++x) {
    open(x, 100 + ((x - 81) % 2), x, 100 + ((x - 81) % 2));
  }
  f.router.attachCorridor(&f.corridor);
  const RoutingObjective back{
      {.x = 100, .y = 100, .heading = 6, .primitive = 0},
      {.x = 40, .y = 100, .heading = 2, .primitive = 0}};
  const Path way = f.router.route(back);
  ASSERT_FALSE(way.empty());
  EXPECT_TRUE(avoids(way, f.corridor));
  EXPECT_TRUE(std::any_of(way.begin(), way.end(),
                          [](const PathPoint& p) { return p.x >= 250; }));
  const auto cost = f.router.lastSearchCost();
  f.router.setHeuristic(Heuristic::Octile);
  ASSERT_FALSE(f.router.route(back).empty());
  EXPECT_EQ(f.router.lastSearchCost(), cost);
}

TEST(DubinsRouter, BothSearchesFindAWayAlongTheEdgeOfTheGrid) {
  // A corridor of one row on the edge of the grid: the field reaches the
  // source over cells on the edge only.
  Fixture f;
  f.block(0, 0, WIDTH - 1, HEIGHT - 1);
  for (uint32_t x = 10; x < WIDTH - 10; ++x) {
    f.corridor.setCell(x, 0, false);
    f.obstacles.setCell(x, 0, false);
  }
  f.router.attachCorridor(&f.corridor);
  const RoutingObjective along{
      {.x = 20, .y = 0, .heading = 6, .primitive = 0},
      {.x = WIDTH - 20, .y = 0, .heading = 6, .primitive = 0}};
  const Path free = f.router.route(along);
  ASSERT_FALSE(free.empty());
  EXPECT_TRUE(avoids(free, f.corridor));
  const Path orthogonal = f.router.routeOrthogonal(along);
  ASSERT_FALSE(orthogonal.empty());
  EXPECT_TRUE(avoids(orthogonal, f.corridor));
}

TEST(DubinsRouter, WireProximitySteersThePathAway) {
  Fixture f;
  const Path plain = f.router.route(ACROSS, true);
  ASSERT_FALSE(plain.empty());
  EXPECT_EQ(countBends(plain), 0U);

  // A ridge of penalty along the straight line makes the search go round it.
  for (uint32_t x = 100; x < 200; ++x) {
    for (uint32_t y = 95; y <= 105; ++y) {
      f.wire[(static_cast<std::size_t>(y) * WIDTH) + x] = 60;
    }
  }
  const Path steered = f.router.route(ACROSS, true);
  ASSERT_FALSE(steered.empty());
  bool leftTheRidge = false;
  for (const PathPoint& point : steered) {
    if (point.x > 120 && point.x < 180 && (point.y < 95 || point.y > 105)) {
      leftTheRidge = true;
    }
  }
  EXPECT_TRUE(leftTheRidge);
}

TEST(DubinsRouter, RoutingWithPenaltiesNeedsTheGrids) {
  Fixture f;
  f.router.attachWireProximity(nullptr);
  EXPECT_THROW(static_cast<void>(f.router.route(ACROSS, true)),
               std::logic_error);
  f.router.attachCorridor(nullptr);
  EXPECT_THROW(static_cast<void>(f.router.route(ACROSS)), std::logic_error);
  EXPECT_THROW(static_cast<void>(f.router.routeOrthogonal(ACROSS)),
               std::logic_error);
}

TEST(DubinsRouter, GridsMustMatchTheRouterGrid) {
  Fixture f;
  const grid::BitGrid wrong(10, 10);
  EXPECT_THROW(f.router.attachObstacles(&wrong), std::invalid_argument);
  EXPECT_THROW(f.router.attachCorridor(&wrong), std::invalid_argument);
  const std::vector<uint16_t> small(100, 0);
  EXPECT_THROW(f.router.attachWireProximity(&small), std::invalid_argument);
  EXPECT_THROW(f.router.setStaticProximity(std::vector<uint8_t>(100, 0)),
               std::invalid_argument);
  std::vector<uint8_t> tooLarge(f.router.cells(), 200);
  EXPECT_THROW(f.router.setStaticProximity(tooLarge), std::invalid_argument);
}

TEST(DubinsRouter, TheStaticProximityDecaysAwayFromAnObstacle) {
  Fixture f;
  f.obstacles.setCell(150, 100);
  f.router.attachObstacles(&f.obstacles);
  f.router.computeStaticProximity(10, 40);
  const std::vector<uint8_t>& penalty = f.router.staticProximity();
  const auto at = [&](const uint32_t x, const uint32_t y) {
    return penalty[(static_cast<std::size_t>(y) * WIDTH) + x];
  };
  EXPECT_EQ(at(150, 100), 40);
  EXPECT_GT(at(151, 100), 0);
  EXPECT_LT(at(151, 100), 40);
  EXPECT_LT(at(155, 100), at(151, 100));
  EXPECT_EQ(at(200, 100), 0);
  // The growth is four-connected, so the penalty spreads by Manhattan steps.
  EXPECT_EQ(at(153, 102), at(155, 100));
}

TEST(DubinsRouter, TheWindowedProximityMatchesTheFullOne) {
  Fixture f;
  for (uint32_t x = 100; x < 110; ++x) {
    f.obstacles.setCell(x, 100);
  }
  f.router.attachObstacles(&f.obstacles);
  f.router.computeStaticProximity(8, 30);
  const std::vector<uint8_t> full = f.router.staticProximity();

  // Recomputing a window around the obstacle reproduces the same values.
  f.router.computeStaticProximityWindow(
      8, 30, {.minX = 90, .maxX = 120, .minY = 90, .maxY = 110});
  const std::vector<uint8_t>& windowed = f.router.staticProximity();
  for (uint32_t y = 90; y <= 110; ++y) {
    for (uint32_t x = 90; x <= 120; ++x) {
      const std::size_t index = (static_cast<std::size_t>(y) * WIDTH) + x;
      EXPECT_EQ(full[index], windowed[index]) << x << "," << y;
    }
  }
}

TEST(DubinsRouter, ACrossingOfAStraightWireMustBeOrthogonal) {
  Fixture f;
  // A wire running north to south across the middle of the grid.
  Path wire;
  for (uint32_t y = 20; y < 180; ++y) {
    wire.push_back({.x = 150,
                    .y = y,
                    .heading = 4,
                    .primitive = f.primitives->straight(4)});
  }
  f.router.buildOrthogonalConstraints({wire}, {false}, 6);

  // A route travelling east crosses it at a right angle and is allowed.
  EXPECT_TRUE(f.router.crossingAllowedOrthogonal(150, 100, 6));
  EXPECT_TRUE(f.router.crossingAllowedOrthogonal(150, 100, 2));
  // A route travelling at 45 degrees is not.
  EXPECT_FALSE(f.router.crossingAllowedOrthogonal(150, 100, 5));
  EXPECT_FALSE(f.router.crossingAllowedOrthogonal(150, 100, 4));
  EXPECT_EQ(f.router.constraintMaskAt(150, 100), 1U << 4U);
  // Away from the wire nothing is constrained.
  EXPECT_TRUE(f.router.crossingAllowedOrthogonal(50, 50, 5));
  EXPECT_EQ(f.router.constraintMaskAt(50, 50), 0U);
  // The ends of the wire may not be crossed at all.
  EXPECT_FALSE(f.router.crossingAllowedOrthogonal(150, 21, 6));

  f.router.clearOrthogonalConstraints();
  EXPECT_TRUE(f.router.crossingAllowedOrthogonal(150, 100, 5));
}

TEST(DubinsRouter, TheOrthogonalSearchCrossesAWireAtARightAngle) {
  Fixture f;
  Path wire;
  for (uint32_t y = 20; y < 180; ++y) {
    wire.push_back({.x = 150,
                    .y = y,
                    .heading = 4,
                    .primitive = f.primitives->straight(4)});
  }
  f.router.buildOrthogonalConstraints({wire}, {false}, 6);
  const Path path = f.router.routeOrthogonal(ACROSS);
  ASSERT_FALSE(path.empty());
  // Every step onto a constrained cell is one the search's own test admits.
  for (std::size_t i = 1; i < path.size(); ++i) {
    EXPECT_TRUE(f.router.crossingAllowedOrthogonal(path[i].x, path[i].y,
                                                   path[i - 1].heading))
        << i << " at " << path[i].x << "," << path[i].y;
  }
}

/// Whether every cell of a path passes the crossing rule **on the heading
/// the cell carries** — the reading the final router's count and the
/// design-rule check make of a committed path.
std::size_t cellsAgainstTheRule(const DubinsRouter& router, const Path& path) {
  std::size_t against = 0;
  for (const PathPoint& point : path) {
    against += router.crossingAllowedOrthogonal(point.x, point.y, point.heading)
                   ? 0
                   : 1;
  }
  return against;
}

TEST(DubinsRouter, TheExitHeadingCheckMakesTheSearchAgreeWithTheCount) {
  // The same wire as above, and routes that have to cross it and turn
  // north soon after. The search tests the cells a move sweeps with the
  // heading the move entered on, while `reconstruct` records a move's end
  // cell with the heading it leaves on — so a route that crosses straight
  // and begins its turn on the last cell of the halo passes the search and
  // fails the count that reads the path (12 of the 22 crossing wires of the
  // 2026-10-04 baseline). With the exit heading tested as well, the search
  // refuses what the count refuses, and still finds a way.
  Path wire;
  for (uint32_t y = 20; y < 180; ++y) {
    wire.push_back({.x = 150, .y = y, .heading = 4, .primitive = 0});
  }
  std::size_t violationsWithout = 0;
  std::size_t routedWith = 0;
  std::size_t routedWithout = 0;
  for (const uint32_t targetX : {158U, 160U, 163U, 166U, 170U}) {
    for (const uint32_t targetY : {60U, 70U, 80U, 120U, 130U, 140U}) {
      for (const Heading heading : {Heading{4}, Heading{0}, Heading{6}}) {
        const RoutingObjective objective{
            {.x = 30, .y = 100, .heading = 6, .primitive = 0},
            {.x = targetX, .y = targetY, .heading = heading, .primitive = 0}};
        Fixture plain;
        plain.router.buildOrthogonalConstraints({wire}, {false}, 6);
        const Path without = plain.router.routeOrthogonal(objective);
        if (!without.empty()) {
          ++routedWithout;
          violationsWithout +=
              cellsAgainstTheRule(plain.router, without) == 0 ? 0 : 1;
        }
        Fixture strict;
        strict.router.buildOrthogonalConstraints({wire}, {false}, 6);
        strict.router.setOrthogonalExitCheck(true);
        const Path with = strict.router.routeOrthogonal(objective);
        if (!with.empty()) {
          ++routedWith;
          // What the search returns under the check is what the count
          // accepts, cell by cell.
          EXPECT_EQ(cellsAgainstTheRule(strict.router, with), 0U)
              << "target " << targetX << "," << targetY << " heading "
              << heading;
        }
      }
    }
  }
  // The check costs no route: every objective the plain search joins, the
  // strict one joins too.
  EXPECT_EQ(routedWith, routedWithout);
  EXPECT_GT(routedWith, 0U);
  // And the defect is real: without the check, some of these routes break
  // the rule the count reads.
  EXPECT_GT(violationsWithout, 0U);
}

TEST(DubinsRouter, ASingleCrossingWireCannotComeBack) {
  Fixture f;
  // The feedline splits the grid; the wire has to cross it once.
  Path feedline;
  for (uint32_t y = 0; y < HEIGHT; ++y) {
    feedline.push_back({.x = 150,
                        .y = y,
                        .heading = 4,
                        .primitive = f.primitives->straight(4)});
  }
  f.router.setSingleCrossingFeedline(&feedline, 19, 1);
  const Path path = f.router.routeOrthogonal(ACROSS);
  ASSERT_FALSE(path.empty());

  // Once past the feedline the wire only moves away from it.
  std::size_t crossings = 0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    if ((path[i - 1].x < 150) != (path[i].x < 150)) {
      ++crossings;
    }
  }
  EXPECT_EQ(crossings, 1U);

  // The overlay is undone after the search, so the next route is free.
  f.router.setSingleCrossingFeedline(nullptr, 0, 0);
  EXPECT_TRUE(f.router.crossingAllowedOrthogonal(160, 100, 4));
}

TEST(DubinsRouter, ARoutedPathNeverCrossesItself) {
  Fixture f;
  // A corridor with two pockets, where a search over states could return to
  // a cell it already used on another heading.
  f.block(80, 0, 90, 150);
  f.block(150, 50, 160, HEIGHT - 1);
  f.block(220, 0, 230, 150);
  const Path path = f.router.route(ACROSS, true);
  if (!path.empty()) {
    PathLoopScratch scratch;
    EXPECT_FALSE(pathSelfIntersects(path, WIDTH, HEIGHT, scratch));
  }
  // Nothing was rejected here, but the guard is the reason a caller may
  // trust the result.
  EXPECT_EQ(f.router.loopGuardRejections(), 0U);
}

TEST(DubinsRouter, TheSanitizedEndsAreTheStraightStubsOwnEnds) {
  Fixture f;
  const PathPoint source{.x = 100, .y = 100, .heading = 6, .primitive = 0};
  const PathPoint moved = f.router.sanitize(source, false);
  EXPECT_EQ(moved.x, 110U);
  EXPECT_EQ(moved.y, 100U);
  const Path stub = f.router.straightStub(source, false, 10);
  ASSERT_EQ(stub.size(), 11U);
  EXPECT_EQ(stub.front().x, 100U);
  EXPECT_EQ(stub.back().x, 110U);

  const PathPoint target{.x = 200, .y = 100, .heading = 6, .primitive = 0};
  const PathPoint back = f.router.sanitize(target, true);
  EXPECT_EQ(back.x, 190U);
  const Path tail = f.router.straightStub(target, true, 10);
  ASSERT_EQ(tail.size(), 11U);
  EXPECT_EQ(tail.front().x, 200U);
  EXPECT_EQ(tail.back().x, 190U);
}

TEST(DubinsRouter, TheFreeStripGrowsToTheNearestObstacle) {
  Fixture f;
  for (uint32_t x = 50; x < 250; ++x) {
    f.obstacles.setCell(x, 60);
    f.obstacles.setCell(x, 140);
  }
  f.router.attachObstacles(&f.obstacles);
  const CellBox box = f.router.freeStripAlong(
      {.x = 100, .y = 100, .heading = 6, .primitive = 0},
      {.x = 200, .y = 100, .heading = 6, .primitive = 0});
  EXPECT_GT(box.minY, 60U);
  EXPECT_LT(box.maxY, 140U);
  EXPECT_LE(box.minX, 100U);
  EXPECT_GE(box.maxX, 200U);
}

/// A memo shared by many strips gives every strip the box the search
/// without it gives, on segments along either axis, in either direction,
/// and on the diagonal.
TEST(DubinsRouter, TheFreeStripWithAMemoIsTheFreeStripWithoutOne) {
  Fixture f;
  std::mt19937 random(7);
  std::uniform_int_distribution<uint32_t> anyX(0, WIDTH - 1);
  std::uniform_int_distribution<uint32_t> anyY(0, HEIGHT - 1);
  for (int obstacle = 0; obstacle < 400; ++obstacle) {
    f.obstacles.setCell(anyX(random), anyY(random));
  }
  f.router.attachObstacles(&f.obstacles);
  DubinsRouter::FreeStripMemo memo;
  std::uniform_int_distribution<uint32_t> length(0, 80);
  std::uniform_int_distribution<int> direction(0, 5);
  for (int segment = 0; segment < 600; ++segment) {
    const uint32_t x = anyX(random);
    const uint32_t y = anyY(random);
    const uint32_t run = length(random);
    uint32_t toX = x;
    uint32_t toY = y;
    switch (direction(random)) {
    case 0:
      toX = std::min(WIDTH - 1, x + run);
      break;
    case 1:
      toX = x > run ? x - run : 0;
      break;
    case 2:
      toY = std::min(HEIGHT - 1, y + run);
      break;
    case 3:
      toY = y > run ? y - run : 0;
      break;
    default:
      toX = std::min(WIDTH - 1, x + run);
      toY = std::min(HEIGHT - 1, y + run);
      break;
    }
    const PathPoint from{.x = x, .y = y, .heading = 0, .primitive = 0};
    const PathPoint to{.x = toX, .y = toY, .heading = 0, .primitive = 0};
    const CellBox plain = f.router.freeStripAlong(from, to);
    const CellBox remembered = f.router.freeStripAlong(from, to, memo);
    EXPECT_EQ(remembered.minX, plain.minX) << segment;
    EXPECT_EQ(remembered.maxX, plain.maxX) << segment;
    EXPECT_EQ(remembered.minY, plain.minY) << segment;
    EXPECT_EQ(remembered.maxY, plain.maxY) << segment;
  }
}

TEST(DubinsRouter, ABendPenaltyChangeRebuildsTheTables) {
  Fixture f;
  f.block(120, 0, 130, 120);
  const Path cheap = f.router.route(ACROSS);
  f.router.setParams({.startStraightLength = 10,
                      .endStraightLength = 10,
                      .minRadius = 5,
                      .bendPenalty = 20000});
  const Path expensive = f.router.route(ACROSS);
  ASSERT_FALSE(cheap.empty());
  ASSERT_FALSE(expensive.empty());
  EXPECT_EQ(f.router.params().bendPenalty, 20000);
  // A high bend penalty never buys more bends than a low one.
  EXPECT_LE(countBends(expensive), countBends(cheap));
}

TEST(DubinsRouter, ACorridorChangedAfterAttachingIsSeenByTheNextSearch) {
  // Each search reads the corridor afresh when it builds its records, so a
  // caller may change the corridor between two routes without attaching it
  // again.
  Fixture f;
  f.obstacles.setCell(200, 90);
  f.router.attachObstacles(&f.obstacles);
  f.router.computeStaticProximity(12, 30);
  f.router.attachCorridor(&f.corridor);
  const Path open = f.router.route(ACROSS, true);
  ASSERT_FALSE(open.empty());
  f.block(120, 60, 180, 140);
  const Path around = f.router.route(ACROSS, true);
  ASSERT_FALSE(around.empty());
  EXPECT_NE(open, around);
  for (const PathPoint& p : around) {
    EXPECT_FALSE(f.corridor.testCell(p.x, p.y)) << p.x << ' ' << p.y;
  }
  for (uint32_t y = 0; y < HEIGHT; ++y) {
    f.corridor.setCell(150, y);
  }
  EXPECT_TRUE(f.router.route(ACROSS, true).empty());
}

TEST(DubinsRouter, AnIncumbentBoundsASearchWithoutChangingItsWay) {
  // The way a search found before, priced under the corridor and the
  // penalties of the day, is an upper bound on the search: the states it
  // drops are never expanded before the way's cost is reached. The way, the
  // cost and the expansions come out the same.
  Fixture f;
  f.block(120, 60, 180, 140);
  f.obstacles.setCell(200, 90);
  f.router.attachObstacles(&f.obstacles);
  f.router.computeStaticProximity(12, 30);
  for (uint32_t y = 90; y < 110; ++y) {
    for (uint32_t x = 60; x < 120; ++x) {
      f.wire[(static_cast<std::size_t>(y) * WIDTH) + x] = 3;
    }
  }
  f.router.attachCorridor(&f.corridor);
  const Path first = f.router.route(ACROSS, true);
  ASSERT_FALSE(first.empty());
  const auto expansions = f.router.lastSearchExpansions();
  const auto cost = f.router.lastSearchCost();

  f.router.setIncumbent(&first);
  EXPECT_EQ(f.router.route(ACROSS, true), first);
  EXPECT_EQ(f.router.lastSearchExpansions(), expansions);
  EXPECT_EQ(f.router.lastSearchCost(), cost);
  EXPECT_EQ(f.router.boundRetries(), 0U);

  // A way that is no longer open gives no bound, and a way of another
  // objective none either: the search finds what it finds without one.
  const auto onTheWay =
      std::find_if(first.begin(), first.end(),
                   [](const PathPoint& p) { return p.x == 200; });
  ASSERT_NE(onTheWay, first.end());
  const uint32_t x0 = onTheWay->x - 3;
  const uint32_t y0 = onTheWay->y - 3;
  const uint32_t x1 = onTheWay->x + 3;
  const uint32_t y1 = onTheWay->y + 3;
  f.block(x0, y0, x1, y1);
  const Path around = f.router.route(ACROSS, true);
  f.router.setIncumbent(nullptr);
  EXPECT_EQ(f.router.route(ACROSS, true), around);
  EXPECT_NE(around, first);
  const RoutingObjective lower{
      {.x = 30, .y = 150, .heading = 6, .primitive = 0},
      {.x = 260, .y = 150, .heading = 6, .primitive = 0}};
  const Path elsewhere = f.router.route(lower, true);
  f.router.setIncumbent(&elsewhere);
  EXPECT_EQ(f.router.route(ACROSS, true), around);
  f.router.setIncumbent(nullptr);

  // A dearer way bounds the search as well as its own: the way around the
  // block bounds the search once the block is lifted again.
  for (uint32_t y = y0; y <= y1; ++y) {
    for (uint32_t x = x0; x <= x1; ++x) {
      f.corridor.setCell(x, y, false);
      f.obstacles.setCell(x, y, false);
    }
  }
  f.router.attachCorridor(&f.corridor);
  f.router.setIncumbent(&around);
  EXPECT_EQ(f.router.route(ACROSS, true), first);
  EXPECT_EQ(f.router.lastSearchExpansions(), expansions);
  EXPECT_EQ(f.router.boundRetries(), 0U);
  f.router.setIncumbent(nullptr);
}

TEST(DubinsRouter, AnIncumbentBoundsTheOrthogonalSearchToo) {
  Fixture f;
  Path wire;
  for (uint32_t y = 20; y < 180; ++y) {
    wire.push_back({.x = 150,
                    .y = y,
                    .heading = 4,
                    .primitive = f.primitives->straight(4)});
  }
  f.router.buildOrthogonalConstraints({wire}, {false}, 6);
  f.block(100, 60, 140, 140);
  const Path first = f.router.routeOrthogonal(ACROSS, true);
  ASSERT_FALSE(first.empty());
  const auto expansions = f.router.lastSearchExpansions();
  f.router.setIncumbent(&first);
  EXPECT_EQ(f.router.routeOrthogonal(ACROSS, true), first);
  EXPECT_EQ(f.router.lastSearchExpansions(), expansions);
  EXPECT_EQ(f.router.boundRetries(), 0U);
  // The free search prices the same way without the crossing rule, and
  // finds its own way all the same.
  const Path free = f.router.route(ACROSS, true);
  f.router.setIncumbent(nullptr);
  EXPECT_EQ(f.router.route(ACROSS, true), free);
}

/// The price the search charges for a way, as its expansions price the
/// moves: for every move from the end of the source stub to the start of
/// the target stub, the length and the bend, and, with the penalties, the
/// static penalty of every swept cell and of the end cell once more, and
/// the wire price of the end cell once per swept cell and once more.
uint64_t priceOfWay(const Fixture& f, const Path& way, const bool usePenalty) {
  const SearchParams& params = f.router.params();
  const std::vector<uint8_t>& statics = f.router.staticProximity();
  const auto at = [](const int64_t x, const int64_t y) {
    return static_cast<std::size_t>((y * WIDTH) + x);
  };
  // The head stub ends on the state the search starts from; the tail stub
  // starts on the state it ends on.
  std::size_t k = params.startStraightLength;
  const std::size_t goal = way.size() - 1 - params.endStraightLength;
  uint64_t price = 0;
  while (k < goal) {
    const PathPoint& state = way[k];
    const Primitive* move = f.primitives->find(state.heading, state.primitive);
    if (move == nullptr) {
      ADD_FAILURE() << "no move " << state.primitive << " leaves heading "
                    << static_cast<int>(state.heading) << " at " << k;
      return 0;
    }
    const auto length = static_cast<uint32_t>(
        static_cast<double>(static_cast<float>(move->cost)) * 100.0);
    price += length + (headingDistance(state.heading, move->exitHeading) *
                       params.bendPenalty);
    const int64_t endX = static_cast<int64_t>(state.x) + move->dx;
    const int64_t endY = static_cast<int64_t>(state.y) + move->dy;
    if (usePenalty) {
      uint64_t penalty = statics[at(endX, endY)];
      for (const CellOffset& c : move->swept) {
        penalty += statics[at(static_cast<int64_t>(state.x) + c.dx,
                              static_cast<int64_t>(state.y) + c.dy)];
      }
      penalty += static_cast<uint64_t>(f.wire[at(endX, endY)]) *
                 (1 + move->swept.size());
      price += 100 * penalty;
    }
    // The state the move reaches: the way's next point on its end cell
    // with its exit heading.
    std::size_t next = k + 1;
    while (next <= goal && !(way[next].x == endX && way[next].y == endY &&
                             way[next].heading == move->exitHeading)) {
      ++next;
    }
    if (next > goal) {
      ADD_FAILURE() << "the move at " << k << " ends off the way";
      return 0;
    }
    k = next;
  }
  return price;
}

TEST(DubinsRouter, TheCostOfASearchIsThePriceOfItsMoves) {
  // The cost a search reports is the sum of the prices of the moves of the
  // way it found: on an open grid and among obstacles, with and without the
  // penalties.
  const RoutingObjective slanted{
      {.x = 30, .y = 60, .heading = 6, .primitive = 0},
      {.x = 260, .y = 140, .heading = 6, .primitive = 0}};
  for (const bool mixed : {false, true}) {
    for (const bool usePenalty : {false, true}) {
      for (const RoutingObjective& objective : {ACROSS, slanted}) {
        Fixture f;
        // A wire price that rises and falls across the grid, so that the
        // way pays a different price on every cell it ends a move on.
        for (uint32_t y = 0; y < HEIGHT; ++y) {
          for (uint32_t x = 0; x < WIDTH; ++x) {
            f.wire[(static_cast<std::size_t>(y) * WIDTH) + x] =
                static_cast<uint16_t>(((x / 7) + (y / 5)) % 6);
          }
        }
        if (mixed) {
          f.block(120, 60, 180, 110);
          f.block(200, 0, 210, 70);
          f.obstacles.setCell(90, 130);
          f.router.attachObstacles(&f.obstacles);
          f.router.computeStaticProximity(12, 30);
        }
        const Path way = f.router.route(objective, usePenalty);
        ASSERT_FALSE(way.empty()) << mixed << usePenalty;
        EXPECT_TRUE(avoids(way, f.corridor));
        EXPECT_EQ(priceOfWay(f, way, usePenalty), f.router.lastSearchCost())
            << mixed << usePenalty;
        if (mixed) {
          EXPECT_GT(countBends(way), 0U);
        }
      }
    }
  }
}

TEST(DubinsRouter, ARouterOutlivesWhateverBuiltItsPrimitives) {
  // The prototype bound its primitives as a reference member to a caller's
  // stack local and worked around the dangling result in the callers. The
  // table is shared and owned instead, so a router that outlives the scope
  // it was built in still routes.
  SearchScratch scratch(WIDTH, HEIGHT);
  grid::BitGrid corridor(WIDTH, HEIGHT);
  auto router = [&] {
    auto primitives = std::make_shared<const MovePrimitives>(5);
    DubinsRouter built(primitives, scratch,
                       {.startStraightLength = 10,
                        .endStraightLength = 10,
                        .minRadius = 5,
                        .bendPenalty = 500});
    built.attachCorridor(&corridor);
    return built;
  }();
  EXPECT_EQ(router.primitives().minRadius(), 5U);
  EXPECT_FALSE(router.route(ACROSS).empty());
}

TEST(DubinsRouter, TheBendRadiusMustMatchThePrimitives) {
  auto primitives = std::make_shared<const MovePrimitives>(5);
  SearchScratch scratch(WIDTH, HEIGHT);
  const SearchParams wrong{.startStraightLength = 10,
                           .endStraightLength = 10,
                           .minRadius = 8,
                           .bendPenalty = 500};
  // A radius that disagrees with the table would search over arcs of one
  // radius while the caller believes it asked for another.
  EXPECT_THROW(static_cast<void>(DubinsRouter(primitives, scratch, wrong)),
               std::invalid_argument);
  DubinsRouter router(primitives, scratch);
  EXPECT_THROW(router.setParams(wrong), std::invalid_argument);
}

TEST(DubinsRouter, ThePrimitivesMustReachNoFartherThanTheWindowPads) {
  // The records of a search cover the open cells and a pad around them, so
  // a move that reaches past the pad would read a cell without a record.
  auto primitives = std::make_shared<const MovePrimitives>(9);
  SearchScratch scratch(WIDTH, HEIGHT);
  const SearchParams wide{.startStraightLength = 10,
                          .endStraightLength = 10,
                          .minRadius = 9,
                          .bendPenalty = 500};
  EXPECT_THROW(static_cast<void>(DubinsRouter(primitives, scratch, wide)),
               std::invalid_argument);
}

TEST(DubinsRouter, TheRouterGridMustFitTheSearchState) {
  auto primitives = std::make_shared<const MovePrimitives>(5);
  SearchScratch scratch(WIDTH, HEIGHT);
  EXPECT_THROW(static_cast<void>(DubinsRouter(nullptr, scratch)),
               std::invalid_argument);
  // A grid whose states do not fit a search index is refused where it is
  // allocated, not later in a search.
  EXPECT_THROW(static_cast<void>(SearchScratch(40000, 40000)),
               std::invalid_argument);
}

/// The eighth turns of a way: the heading distance summed over its points.
uint32_t eighthTurns(const Path& path) {
  uint32_t turns = 0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    turns += headingDistance(path[i - 1].heading, path[i].heading);
  }
  return turns;
}

/// One case of the turn bound tests: walls on the grid and a source and a
/// target on either side.
struct TurnCase {
  std::vector<std::array<uint32_t, 4>> walls;
  RoutingObjective objective;
};

/// Cases where the cheapest way turns, and where a tight turn bound leaves
/// a way, a cut-off or both: a wall with one gap, a winding passage, a
/// target that faces back toward the source, and random blocks.
std::vector<TurnCase> turnCases() {
  std::vector<TurnCase> cases;
  const RoutingObjective back{
      {.x = 30, .y = 100, .heading = 6, .primitive = 0},
      {.x = 200, .y = 60, .heading = 2, .primitive = 0}};
  const RoutingObjective up{{.x = 40, .y = 170, .heading = 6, .primitive = 0},
                            {.x = 250, .y = 40, .heading = 0, .primitive = 0}};
  cases.push_back({{{140, 0, 150, 80}, {140, 120, 150, HEIGHT - 1}}, ACROSS});
  cases.push_back(
      {{{80, 0, 90, 150}, {150, 50, 160, HEIGHT - 1}, {220, 0, 230, 150}},
       ACROSS});
  cases.push_back({{{120, 40, 130, 160}}, back});
  cases.push_back({{{100, 100, 200, 110}, {150, 0, 160, 60}}, up});
  std::mt19937 rng(7);
  std::uniform_int_distribution<uint32_t> x(60, 230);
  std::uniform_int_distribution<uint32_t> y(10, 180);
  std::uniform_int_distribution<uint32_t> side(4, 30);
  for (int layout = 0; layout < 4; ++layout) {
    TurnCase random{{}, layout % 2 == 0 ? ACROSS : up};
    for (int k = 0; k < 8; ++k) {
      const uint32_t x0 = x(rng);
      const uint32_t y0 = y(rng);
      random.walls.push_back({x0, y0, std::min(x0 + side(rng), 240U),
                              std::min(y0 + side(rng), HEIGHT - 1)});
    }
    cases.push_back(random);
  }
  return cases;
}

/// Each heading has one move that does not turn, the straight step along
/// it. The turn bound treats that move as a straight run of its model, so
/// the bound needs it to be one.
TEST(DubinsRouter, TheOnlyMoveThatDoesNotTurnIsTheStraightStep) {
  const MovePrimitives primitives(5);
  for (Heading heading = 0; heading < NUM_HEADINGS; ++heading) {
    std::size_t straight = 0;
    const HeadingVector v = headingVector(heading);
    for (const Primitive& p : primitives.of(heading)) {
      if (p.exitHeading != heading) {
        continue;
      }
      ++straight;
      EXPECT_EQ((v.dx * p.dy) - (v.dy * p.dx), 0) << int{heading};
      EXPECT_GT((v.dx * p.dx) + (v.dy * p.dy), 0) << int{heading};
    }
    EXPECT_EQ(straight, 1U) << int{heading};
  }
}

/// With the turn bound, a search finds a way wherever the search without it
/// does, at the same price, and never returns a way over the turn bound.
TEST(DubinsRouter, TheTurnBoundKeepsEveryWayAndItsPrice) {
  std::size_t found = 0;
  std::size_t cutOff = 0;
  for (const TurnCase& one : turnCases()) {
    for (const Heuristic heuristic :
         {Heuristic::DistanceField, Heuristic::Octile}) {
      for (const bool usePenalty : {false, true}) {
        Fixture f;
        for (const auto& wall : one.walls) {
          f.block(wall[0], wall[1], wall[2], wall[3]);
        }
        f.router.setHeuristic(heuristic);
        for (const int16_t bound : {-1, 0, 1, 2, 3, 4, 5, 6, 8}) {
          f.router.setMaxTurns(bound);
          f.router.setTurnLowerBound(false);
          const Path off = f.router.route(one.objective, usePenalty);
          const auto offCost = f.router.lastSearchCost();
          f.router.setTurnLowerBound(true);
          const Path on = f.router.route(one.objective, usePenalty);
          const auto onCost = f.router.lastSearchCost();
          const bool onCutOff = f.router.lastSearchCutOff();
          f.router.setTurnLowerBound(false);
          f.router.setMaxTurns(-1);
          if (!on.empty() && bound >= 0) {
            EXPECT_LE(eighthTurns(on), static_cast<uint32_t>(bound)) << bound;
          }
          if (off.empty()) {
            continue;
          }
          ++found;
          ASSERT_FALSE(on.empty()) << bound;
          EXPECT_EQ(onCost, offCost) << bound;
          EXPECT_TRUE(avoids(on, f.corridor)) << bound;
          cutOff += onCutOff ? 1U : 0U;
        }
      }
    }
  }
  EXPECT_GE(found, 100U);
  // Some searches that found a way still dropped moves for the bound.
  EXPECT_GT(cutOff, 0U);
}

/// A search under a turn bound in the window of another search
/// (`lastBoundWindow`) returns the same way at the same cost, and, for an
/// empty way, the same cut-off.
TEST(DubinsRouter, ASearchRunsTheSameUnderEveryBoundInItsWindow) {
  const std::vector<int16_t> bounds{-1, 0, 1, 2, 3, 4, 5, 6, 8, 12};
  const auto serves = [](const DubinsRouter::BoundWindow& window,
                         const bool empty, const int16_t bound) {
    if (bound < 0) {
      return window.below == UINT32_MAX;
    }
    const auto b = static_cast<uint32_t>(bound);
    return (empty ? window.passed : window.kept) <= b && b < window.below;
  };
  const auto same = [](const Path& a, const Path& b) {
    return std::ranges::equal(a, b, [](const PathPoint& p, const PathPoint& q) {
      return p.samePlace(q) && p.heading == q.heading &&
             p.primitive == q.primitive;
    });
  };
  std::size_t replayed = 0;
  for (const TurnCase& one : turnCases()) {
    for (const bool lowerBound : {false, true}) {
      Fixture f;
      for (const auto& wall : one.walls) {
        f.block(wall[0], wall[1], wall[2], wall[3]);
      }
      f.router.setTurnLowerBound(lowerBound);
      for (const int16_t bound : bounds) {
        f.router.setMaxTurns(bound);
        const Path way = f.router.route(one.objective, true);
        const auto cost = f.router.lastSearchCost();
        const bool cutOff = f.router.lastSearchCutOff();
        const auto window = f.router.lastBoundWindow();
        for (const int16_t other : bounds) {
          if (other == bound || !serves(window, way.empty(), other)) {
            continue;
          }
          f.router.setMaxTurns(other);
          const Path again = f.router.route(one.objective, true);
          EXPECT_TRUE(same(again, way)) << bound << " " << other;
          EXPECT_EQ(f.router.lastSearchCost(), cost) << bound << " " << other;
          if (way.empty()) {
            EXPECT_EQ(f.router.lastSearchCutOff(), cutOff)
                << bound << " " << other;
          }
          ++replayed;
        }
      }
      f.router.setMaxTurns(-1);
    }
  }
  EXPECT_GT(replayed, 20U);
}

/// A search with the turn bound that finds no way under a turn bound says
/// that it was cut off wherever a way exists without the bound.
TEST(DubinsRouter, TheTurnBoundCutsOffWhatTheTurnLimitCutsOff) {
  for (const TurnCase& one : turnCases()) {
    Fixture f;
    for (const auto& wall : one.walls) {
      f.block(wall[0], wall[1], wall[2], wall[3]);
    }
    const Path free = f.router.route(one.objective, true);
    f.router.setTurnLowerBound(true);
    for (const int16_t bound : {0, 1, 2, 3}) {
      f.router.setMaxTurns(bound);
      const Path bounded = f.router.route(one.objective, true);
      if (bounded.empty() && !free.empty()) {
        EXPECT_TRUE(f.router.lastSearchCutOff()) << bound;
      }
    }
  }
}

/// What a search returns for one placement of a problem.
struct Placed {
  Path way;
  uint32_t cost = 0;
  uint64_t expansions = 0;
  bool cutOff = false;
  DubinsRouter::BoundWindow window;
};

/// The turn bounds of a free search: see `DubinsRouter::setMaxTurns` and
/// `DubinsRouter::setTurnLowerBound`.
struct TurnBounds {
  int16_t maxTurns = -1;
  bool lowerBound = false;
};

constexpr uint32_t ROOM_WIDTH = 90;
constexpr uint32_t ROOM_HEIGHT = 60;

/// A room of 90 x 60 cells with its corner at (`ox`, `oy`), every cell
/// outside it closed: a wall to go round, a wire price that varies across
/// the room and, for the orthogonal search, a wire to cross. The search runs
/// from the west side of the room to the east side.
Placed solveInRoom(const uint32_t ox, const uint32_t oy, const bool orthogonal,
                   const TurnBounds turns = {}) {
  Fixture f;
  for (uint32_t y = 0; y < HEIGHT; ++y) {
    for (uint32_t x = 0; x < WIDTH; ++x) {
      const bool inside =
          x >= ox && x < ox + ROOM_WIDTH && y >= oy && y < oy + ROOM_HEIGHT;
      if (!inside) {
        f.corridor.setCell(x, y);
        continue;
      }
      f.wire[(static_cast<std::size_t>(y) * WIDTH) + x] =
          static_cast<uint16_t>((((x - ox) / 7) + ((y - oy) / 5)) % 6);
    }
  }
  for (uint32_t y = oy + 15; y < oy + ROOM_HEIGHT; ++y) {
    for (uint32_t x = ox + 40; x < ox + 45; ++x) {
      f.corridor.setCell(x, y);
    }
  }
  f.router.attachCorridor(&f.corridor);
  const RoutingObjective objective{
      {.x = ox + 2, .y = oy + 45, .heading = 6, .primitive = 0},
      {.x = ox + 87, .y = oy + 40, .heading = 6, .primitive = 0}};
  Placed placed;
  if (orthogonal) {
    Path wire;
    for (uint32_t y = oy; y < oy + ROOM_HEIGHT; ++y) {
      wire.push_back({.x = ox + 65,
                      .y = y,
                      .heading = 4,
                      .primitive = f.primitives->straight(4)});
    }
    f.router.buildOrthogonalConstraints({wire}, {false}, 6);
    placed.way = f.router.routeOrthogonal(objective, true);
  } else {
    f.router.setMaxTurns(turns.maxTurns);
    f.router.setTurnLowerBound(turns.lowerBound);
    placed.way = f.router.route(objective, true);
    placed.cost = f.router.lastSearchCost();
    placed.expansions = f.router.lastSearchExpansions();
    placed.cutOff = f.router.lastSearchCutOff();
    placed.window = f.router.lastBoundWindow();
  }
  for (PathPoint& point : placed.way) {
    point.x -= ox;
    point.y -= oy;
  }
  return placed;
}

TEST(DubinsRouter, TheWayDoesNotDependOnWhereTheProblemLies) {
  // The same problem in each corner of the grid, where the moves of many
  // states leave the grid and the distance field meets its edge, and well
  // inside it, where neither happens. Every search finds the same way, at
  // the same cost after the same expansions.
  const std::array<std::array<uint32_t, 2>, 4> corners{
      {{0, 0},
       {WIDTH - ROOM_WIDTH, 0},
       {0, HEIGHT - ROOM_HEIGHT},
       {WIDTH - ROOM_WIDTH, HEIGHT - ROOM_HEIGHT}}};
  for (const bool orthogonal : {false, true}) {
    const Placed inside = solveInRoom(110, 70, orthogonal);
    ASSERT_FALSE(inside.way.empty()) << orthogonal;
    EXPECT_GT(countBends(inside.way), 0U) << orthogonal;
    for (const auto& [ox, oy] : corners) {
      const Placed corner = solveInRoom(ox, oy, orthogonal);
      EXPECT_EQ(corner.way, inside.way) << orthogonal << ' ' << ox << ' ' << oy;
      EXPECT_EQ(corner.cost, inside.cost)
          << orthogonal << ' ' << ox << ' ' << oy;
      EXPECT_EQ(corner.expansions, inside.expansions)
          << orthogonal << ' ' << ox << ' ' << oy;
    }
  }
}

TEST(DubinsRouter, TheTurnBoundsDoNotDependOnWhereTheProblemLies) {
  // The problem of `TheWayDoesNotDependOnWhereTheProblemLies` under turn
  // bounds. Where the build targets AVX-512 with VNNI, a state whose moves
  // stay in the grid counts its turns in the lanes of one vector, and a
  // state near the edge of the grid counts them in the walk of the cell
  // trie. Every placement finds the same way at the same cost after the
  // same expansions, and reports the same cut-off and the same window of
  // bounds.
  const std::array<std::array<uint32_t, 2>, 4> corners{
      {{0, 0},
       {WIDTH - ROOM_WIDTH, 0},
       {0, HEIGHT - ROOM_HEIGHT},
       {WIDTH - ROOM_WIDTH, HEIGHT - ROOM_HEIGHT}}};
  std::size_t found = 0;
  std::size_t cutOff = 0;
  for (const int16_t maxTurns : {-1, 2, 4, 6, 8, 12}) {
    for (const bool lowerBound : {false, true}) {
      const TurnBounds turns{.maxTurns = maxTurns, .lowerBound = lowerBound};
      const Placed inside = solveInRoom(110, 70, false, turns);
      found += inside.way.empty() ? 0U : 1U;
      cutOff += inside.cutOff ? 1U : 0U;
      for (const auto& [ox, oy] : corners) {
        const Placed corner = solveInRoom(ox, oy, false, turns);
        const auto where = ::testing::Message() << maxTurns << ' ' << lowerBound
                                                << ' ' << ox << ' ' << oy;
        EXPECT_EQ(corner.way, inside.way) << where;
        EXPECT_EQ(corner.cost, inside.cost) << where;
        EXPECT_EQ(corner.expansions, inside.expansions) << where;
        EXPECT_EQ(corner.cutOff, inside.cutOff) << where;
        EXPECT_EQ(corner.window.kept, inside.window.kept) << where;
        EXPECT_EQ(corner.window.passed, inside.window.passed) << where;
        EXPECT_EQ(corner.window.below, inside.window.below) << where;
      }
    }
  }
  // Some bounds leave a way, and some cut moves off.
  EXPECT_GT(found, 0U);
  EXPECT_GT(cutOff, 0U);
}

/// A turn limit that no way reaches changes nothing: the search finds the
/// same way, and the free search at the same cost after the same
/// expansions. The search without a limit takes the expansion without the
/// turn count for the states whose moves stay in the grid; under a limit
/// those states take the expansion that counts the turns.
TEST(DubinsRouter, TheExpansionWithoutTheWalkExpandsWhatTheWalkExpands) {
  // A state whose moves stay inside the grid skips the walk of the cell
  // trie; where the build targets AVX-512 with VNNI, the moves of such a
  // state are judged in the lanes of one vector, which count the turns
  // under a limit. Without those lanes, a turn limit that no way reaches
  // makes every state take the walk. All find the same way at the same cost
  // with the same number of expansions: around walls, under a wire price
  // that changes from cell to cell, near obstacles whose static proximity
  // prices the cells around them, with and without the penalties, and with
  // the diagonal headings forbidden.
  constexpr int16_t LIMIT = 1000;
  const std::array objectives{
      ACROSS,
      RoutingObjective{{.x = 30, .y = 60, .heading = 6, .primitive = 0},
                       {.x = 260, .y = 140, .heading = 6, .primitive = 0}},
      RoutingObjective{{.x = 250, .y = 30, .heading = 3, .primitive = 0},
                       {.x = 40, .y = 170, .heading = 2, .primitive = 0}}};
  std::size_t compared = 0;
  for (const RoutingObjective& objective : objectives) {
    for (const bool usePenalty : {false, true}) {
      for (const bool onlyStraight : {false, true}) {
        Fixture f;
        for (uint32_t y = 0; y < HEIGHT; ++y) {
          for (uint32_t x = 0; x < WIDTH; ++x) {
            f.wire[(static_cast<std::size_t>(y) * WIDTH) + x] =
                static_cast<uint16_t>(((x / 3) + (y / 4) + ((x * y) % 7)) % 9);
          }
        }
        f.block(120, 60, 180, 110);
        f.block(200, 0, 210, 70);
        f.block(60, 140, 70, HEIGHT - 1);
        f.obstacles.setCell(90, 130);
        f.router.attachObstacles(&f.obstacles);
        f.router.computeStaticProximity(12, 30);
        const Path free = f.router.route(objective, usePenalty, onlyStraight);
        const auto cost = f.router.lastSearchCost();
        const auto expansions = f.router.lastSearchExpansions();
        f.router.setMaxTurns(LIMIT);
        const Path walked = f.router.route(objective, usePenalty, onlyStraight);
        EXPECT_EQ(walked, free) << usePenalty << onlyStraight;
        EXPECT_EQ(f.router.lastSearchCost(), cost)
            << usePenalty << onlyStraight;
        EXPECT_EQ(f.router.lastSearchExpansions(), expansions)
            << usePenalty << onlyStraight;
        compared += free.empty() ? 0U : 1U;
      }
    }
  }
  EXPECT_GE(compared, 10U);
}

/// The same for the orthogonal search, which reports its way only: around
/// walls, under a wire price that changes from cell to cell, near a priced
/// obstacle, and across a straight and a diagonal feedline whose halos a way
/// may cross at a right angle only. The straight feedline is either one more
/// wire of the crossing constraints or the one feedline the way may cross
/// once; the test of the exit heading is on or off.
TEST(DubinsRouter, TheOrthogonalExpansionWithoutTheWalkFindsWhatTheWalkFinds) {
  constexpr int16_t LIMIT = 1000;
  const std::array objectives{
      ACROSS,
      RoutingObjective{{.x = 30, .y = 60, .heading = 6, .primitive = 0},
                       {.x = 260, .y = 140, .heading = 6, .primitive = 0}},
      RoutingObjective{{.x = 250, .y = 30, .heading = 3, .primitive = 0},
                       {.x = 40, .y = 170, .heading = 2, .primitive = 0}},
      RoutingObjective{{.x = 100, .y = 20, .heading = 4, .primitive = 0},
                       {.x = 20, .y = 100, .heading = 4, .primitive = 0}}};
  std::size_t compared = 0;
  for (const RoutingObjective& objective : objectives) {
    for (const bool usePenalty : {false, true}) {
      for (const bool onlyStraight : {false, true}) {
        for (const bool exitCheck : {false, true}) {
          for (const bool singleCrossing : {false, true}) {
            Fixture f;
            for (uint32_t y = 0; y < HEIGHT; ++y) {
              for (uint32_t x = 0; x < WIDTH; ++x) {
                f.wire[(static_cast<std::size_t>(y) * WIDTH) + x] =
                    static_cast<uint16_t>(((x / 3) + (y / 4) + ((x * y) % 7)) %
                                          9);
              }
            }
            f.block(120, 60, 180, 110);
            f.block(200, 0, 210, 70);
            f.block(60, 140, 70, HEIGHT - 1);
            f.obstacles.setCell(90, 130);
            f.router.attachObstacles(&f.obstacles);
            f.router.computeStaticProximity(12, 30);
            Path straight;
            for (uint32_t y = 90; y < 190; ++y) {
              straight.push_back({.x = 230,
                                  .y = y,
                                  .heading = 4,
                                  .primitive = f.primitives->straight(4)});
            }
            Path diagonal;
            for (uint32_t k = 0; k < 90; ++k) {
              diagonal.push_back({.x = 20 + k,
                                  .y = 10 + k,
                                  .heading = 5,
                                  .primitive = f.primitives->straight(5)});
            }
            if (singleCrossing) {
              f.router.buildOrthogonalConstraints({diagonal}, {false}, 3);
              f.router.setSingleCrossingFeedline(&straight, 19, 1);
            } else {
              f.router.buildOrthogonalConstraints({straight, diagonal},
                                                  {false, false}, 3);
            }
            f.router.setOrthogonalExitCheck(exitCheck);
            const Path free =
                f.router.routeOrthogonal(objective, usePenalty, onlyStraight);
            f.router.setMaxTurns(LIMIT);
            EXPECT_EQ(
                f.router.routeOrthogonal(objective, usePenalty, onlyStraight),
                free)
                << objective.source.x << "," << objective.source.y << " "
                << usePenalty << onlyStraight << exitCheck << singleCrossing;
            compared += free.empty() ? 0U : 1U;
          }
        }
      }
    }
  }
  EXPECT_GE(compared, 60U);
}

TEST(DubinsRouter, ATurnLimitNoWayReachesChangesNothing) {
  // More eighth-turns than a state can record.
  constexpr int16_t LIMIT = 1000;
  std::size_t compared = 0;
  for (const TurnCase& one : turnCases()) {
    for (const bool usePenalty : {false, true}) {
      Fixture f;
      for (const auto& wall : one.walls) {
        f.block(wall[0], wall[1], wall[2], wall[3]);
      }
      const Path free = f.router.route(one.objective, usePenalty);
      const auto cost = f.router.lastSearchCost();
      const auto expansions = f.router.lastSearchExpansions();
      f.router.setMaxTurns(LIMIT);
      const Path limited = f.router.route(one.objective, usePenalty);
      EXPECT_EQ(limited, free) << usePenalty;
      EXPECT_EQ(f.router.lastSearchCost(), cost) << usePenalty;
      EXPECT_EQ(f.router.lastSearchExpansions(), expansions) << usePenalty;
      EXPECT_FALSE(f.router.lastSearchCutOff()) << usePenalty;
      compared += free.empty() ? 0U : 1U;
    }
  }
  EXPECT_GE(compared, 12U);

  // The orthogonal search across a diagonal wire with a narrow halo, which
  // an arc can sweep without ending on it, with and without the test of the
  // exit heading.
  Path wire;
  for (uint32_t k = 0; k < 150; ++k) {
    wire.push_back({.x = 80 + k, .y = 20 + k, .heading = 5, .primitive = 0});
  }
  std::size_t crossed = 0;
  for (const bool exitCheck : {false, true}) {
    for (const Heading sourceHeading : {Heading{5}, Heading{6}, Heading{7}}) {
      for (const uint32_t targetX : {170U, 200U}) {
        for (const uint32_t targetY : {60U, 120U, 170U}) {
          for (const Heading heading : {Heading{0}, Heading{6}, Heading{7}}) {
            const RoutingObjective objective{
                {.x = 30, .y = 100, .heading = sourceHeading, .primitive = 0},
                {.x = targetX,
                 .y = targetY,
                 .heading = heading,
                 .primitive = 0}};
            Fixture f;
            f.router.buildOrthogonalConstraints({wire}, {false}, 2);
            f.router.setOrthogonalExitCheck(exitCheck);
            const Path free = f.router.routeOrthogonal(objective, true);
            f.router.setMaxTurns(LIMIT);
            EXPECT_EQ(f.router.routeOrthogonal(objective, true), free)
                << exitCheck << " " << int{sourceHeading} << " " << targetX
                << "," << targetY << " " << int{heading};
            crossed += free.empty() ? 0U : 1U;
          }
        }
      }
    }
  }
  EXPECT_GE(crossed, 80U);
}

} // namespace
