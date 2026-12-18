/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/routing/Heading.hpp"
#include "mqt-scpd/routing/MeanderInsertion.hpp"
#include "mqt-scpd/routing/Path.hpp"
#include "mqt-scpd/routing/PathGeometry.hpp"
#include "mqt-scpd/routing/Primitives.hpp"
#include "mqt-scpd/routing/SelfIntersection.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>

namespace {

using namespace mqt::scpd::routing;

constexpr uint32_t SIDE = 400;
/// The heading of one step along +x.
constexpr Heading EAST = 6;

const MovePrimitives& primitives() {
  static const MovePrimitives PRIMITIVES(5);
  return PRIMITIVES;
}

/// A straight run of 200 steps east through the middle of the grid.
Path straightWay() {
  return straightRun(primitives(),
                     {.x = 100, .y = SIDE / 2, .heading = EAST, .primitive = 0},
                     200);
}

MeanderOptions optionsOf() {
  return {.width = SIDE, .height = SIDE, .legSpacing = 25, .bendPrice = 100.0};
}

uint32_t freePrice(const uint32_t /*x*/, const uint32_t /*y*/) { return 0; }
bool everywhere(const uint32_t /*x*/, const uint32_t /*y*/) { return true; }

TEST(MeanderInsertion, LeavesAWayThatIsLongEnoughAsItIs) {
  auto way = straightWay();
  way.insert(way.begin(), way.front());
  const auto before = way;
  const auto result = insertMeander(primitives(), way, 150.0, everywhere,
                                    optionsOf(), freePrice);
  EXPECT_TRUE(result.reached);
  EXPECT_FALSE(result.inserted);
  EXPECT_EQ(way, before);
  EXPECT_NEAR(result.lengthBefore, 200.0, 1e-9);
  // Without a meander, the box of the meander is empty.
  EXPECT_GT(result.meander.minX, result.meander.maxX);
  EXPECT_GT(result.meander.minY, result.meander.maxY);
}

TEST(MeanderInsertion, LengthensAWayWithOneLoopThatDoesNotMeetTheWay) {
  auto way = straightWay();
  const auto result = insertMeander(primitives(), way, 320.0, everywhere,
                                    optionsOf(), freePrice);
  ASSERT_TRUE(result.reached);
  ASSERT_TRUE(result.inserted);
  // The rendering is what a reader of the way measures.
  EXPECT_GE(renderedLength(primitives(), way), 320.0);
  EXPECT_NEAR(result.lengthAfter, renderedLength(primitives(), way), 1e-9);
  // The way keeps its two ends and does not meet itself.
  EXPECT_TRUE(way.front().samePlace(straightWay().front()));
  EXPECT_TRUE(way.back().samePlace(straightWay().back()));
  PathLoopScratch scratch;
  EXPECT_FALSE(pathSelfIntersects(way, SIDE, SIDE, scratch));
  // The box of the meander holds every cell of the way that the straight
  // way does not have, and lies inside the box of the whole way.
  const auto& box = result.meander;
  ASSERT_LE(box.minX, box.maxX);
  ASSERT_LE(box.minY, box.maxY);
  const auto straight = straightWay();
  for (const auto& point : way) {
    if (std::ranges::none_of(straight, [&](const PathPoint& cell) {
          return cell.samePlace(point);
        })) {
      EXPECT_TRUE(point.x >= box.minX && point.x <= box.maxX &&
                  point.y >= box.minY && point.y <= box.maxY);
    }
  }
  const auto [lowX, highX] = std::ranges::minmax(
      way, {}, [](const PathPoint& point) { return point.x; });
  const auto [lowY, highY] = std::ranges::minmax(
      way, {}, [](const PathPoint& point) { return point.y; });
  EXPECT_GE(box.minX, lowX.x);
  EXPECT_LE(box.maxX, highX.x);
  EXPECT_GE(box.minY, lowY.y);
  EXPECT_LE(box.maxY, highY.y);
}

TEST(MeanderInsertion, LandsWithinTheToleranceOfTheLengthInTheExactMode) {
  auto options = optionsOf();
  options.exact = true;
  options.tolerance = 3.0;
  for (const double required : {300.0, 317.0, 333.0, 360.0}) {
    auto way = straightWay();
    const auto result = insertMeander(primitives(), way, required, everywhere,
                                      options, freePrice);
    ASSERT_TRUE(result.reached) << required;
    ASSERT_TRUE(result.inserted) << required;
    EXPECT_FALSE(result.tooLong);
    EXPECT_LE(std::abs(renderedLength(primitives(), way) - required), 3.0)
        << required;
    EXPECT_NEAR(result.lengthAfter, renderedLength(primitives(), way), 1e-9);
  }
  // A way within the tolerance stays as it is, and so does a longer one,
  // which is too long.
  auto way = straightWay();
  const auto within =
      insertMeander(primitives(), way, 202.0, everywhere, options, freePrice);
  EXPECT_TRUE(within.reached);
  EXPECT_FALSE(within.inserted);
  EXPECT_FALSE(within.tooLong);
  const auto longer =
      insertMeander(primitives(), way, 190.0, everywhere, options, freePrice);
  EXPECT_FALSE(longer.reached);
  EXPECT_FALSE(longer.inserted);
  EXPECT_TRUE(longer.tooLong);
  EXPECT_EQ(way, straightWay());
}

TEST(MeanderInsertion, PrefersTheSideOfTheWayThatCostsLess) {
  auto stretched = straightWay();
  auto rectangular = optionsOf();
  rectangular.cellSize = {2.0, 1.0};
  const auto enough = insertMeander(primitives(), stretched, 320.0, everywhere,
                                    rectangular, freePrice);
  EXPECT_TRUE(enough.reached);
  EXPECT_FALSE(enough.inserted);
  EXPECT_EQ(stretched, straightWay());

  rectangular.cellSize = {1.0, 2.0};
  const CellPredicate narrow = [](const uint32_t, const uint32_t y) {
    return y >= SIDE / 2 && y <= (SIDE / 2) + 35;
  };
  const auto inserted = insertMeander(primitives(), stretched, 320.0, narrow,
                                      rectangular, freePrice);
  EXPECT_TRUE(inserted.inserted);
  EXPECT_GE(renderedLength(primitives(), stretched, rectangular.cellSize),
            320.0);
  // Every cell above the way costs, none below it.
  const CellPrice price = [](const uint32_t /*x*/, const uint32_t y) {
    return y > SIDE / 2 ? 10U : 0U;
  };
  auto way = straightWay();
  const auto result =
      insertMeander(primitives(), way, 320.0, everywhere, optionsOf(), price);
  ASSERT_TRUE(result.inserted);
  for (const auto& point : way) {
    EXPECT_LE(point.y, SIDE / 2) << "the loop runs above the way";
  }
}

TEST(MeanderInsertion, LeavesTheCellsBeforeKeepBeforeAlone) {
  auto way = straightWay();
  auto options = optionsOf();
  options.keepBefore = 150;
  const auto result =
      insertMeander(primitives(), way, 320.0, everywhere, options, freePrice);
  ASSERT_TRUE(result.inserted);
  const auto original = straightWay();
  for (std::size_t at = 0; at < 150; ++at) {
    EXPECT_EQ(way[at], original[at]) << at;
  }
  way = original;
  options.startMargin = static_cast<uint32_t>(way.size());
  const auto reserved =
      insertMeander(primitives(), way, 320.0, everywhere, options, freePrice);
  EXPECT_FALSE(reserved.inserted);
  EXPECT_EQ(way, original);
}

TEST(MeanderInsertion, SaysWhyAWayWithoutRoomStaysShort) {
  // Only the way itself and one row to either side may be entered, which
  // holds no loop.
  const CellPredicate narrow = [](const uint32_t /*x*/, const uint32_t y) {
    return y + 1 >= SIDE / 2 && y <= (SIDE / 2) + 1;
  };
  auto way = straightWay();
  const auto before = way;
  const auto result =
      insertMeander(primitives(), way, 320.0, narrow, optionsOf(), freePrice);
  EXPECT_FALSE(result.reached);
  EXPECT_FALSE(result.inserted);
  EXPECT_EQ(way, before);
  EXPECT_GT(result.candidates, 0U);
  EXPECT_GT(result.refusals.blocked, 0U);
  const auto said = result.refusals.said();
  ASSERT_FALSE(said.empty());
  // The most frequent refusal comes first.
  for (std::size_t at = 1; at < said.size(); ++at) {
    EXPECT_GE(said[at - 1].second, said[at].second);
  }
}

TEST(MeanderInsertion, LeavesAWayOfOneCellAsItIs) {
  Path way{{.x = 10, .y = 10, .heading = EAST, .primitive = 0}};
  const auto result = insertMeander(primitives(), way, 100.0, everywhere,
                                    optionsOf(), freePrice);
  EXPECT_FALSE(result.reached);
  EXPECT_FALSE(result.inserted);
  EXPECT_EQ(way.size(), 1U);
}

} // namespace
