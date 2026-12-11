/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/routing/SearchScratch.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <utility>

namespace {

using namespace mqt::scpd::routing;

TEST(SearchScratch, TheWindowIndexesTheStatesOfItsCellsRowByRow) {
  SearchScratch scratch(300, 200);
  // Without a window the states run row by row over the whole grid.
  EXPECT_EQ(scratch.index(0, 0, 0), 0U);
  EXPECT_EQ(scratch.index(7, 3, 5), (((3U * 300U) + 7U) * 8U) + 5U);
  EXPECT_EQ(scratch.cellX(scratch.index(7, 3, 5)), 7U);
  EXPECT_EQ(scratch.cellY(scratch.index(7, 3, 5)), 3U);

  // A window puts its first cell at index zero and its rows `stride` cells
  // apart, so the states of a search in the window lie close together.
  scratch.setWindow(50, 40, 100, 100);
  EXPECT_EQ(scratch.index(50, 40, 0), 0U);
  EXPECT_EQ(scratch.index(51, 40, 3), 11U);
  EXPECT_EQ(scratch.index(50, 41, 0), 800U);
  EXPECT_EQ(scratch.index(149, 139, 7), (((99U * 100U) + 99U) * 8U) + 7U);
  for (const auto& [x, y] :
       {std::pair{50U, 40U}, std::pair{149U, 139U}, std::pair{90U, 70U}}) {
    const uint32_t index = scratch.index(x, y, 2);
    EXPECT_EQ(scratch.cellX(index), x);
    EXPECT_EQ(scratch.cellY(index), y);
    EXPECT_EQ(index & 7U, 2U);
  }
  // Every state of a window within the grid fits the scratch.
  EXPECT_LT(scratch.index(149, 139, 7), scratch.size());
}

TEST(SearchScratch, AWindowChangesNoSearchState) {
  SearchScratch scratch(300, 200);
  scratch.beginSearch();
  const uint32_t before = scratch.index(60, 50, 1);
  scratch.setStart(before);
  // The same cell and heading under another window is another index; the
  // cost the scratch holds stays where it was written.
  scratch.setWindow(50, 40, 100, 100);
  EXPECT_NE(scratch.index(60, 50, 1), before);
  EXPECT_EQ(scratch.cost(before), 0U);
}

TEST(SearchScratch, TheLastStateOfASmallerWindowIsReached) {
  SearchScratch scratch(300, 200);
  scratch.setWindow(50, 40, 100, 100);
  scratch.beginSearch();
  const uint32_t last = scratch.index(149, 139, 7);
  EXPECT_FALSE(scratch.reached(last));
  scratch.reach(last, 5);
  EXPECT_TRUE(scratch.reached(last));
  EXPECT_EQ(scratch.cost(last), 5U);
}

TEST(SearchScratch, AMoveHoldsTenBitsOfPrimitiveAndThreeOfHeading) {
  SearchScratch scratch(300, 200);
  scratch.setWindow(50, 40, 100, 100);
  scratch.beginSearch();
  const uint32_t state = scratch.index(60, 45, 2);
  scratch.reach(state, 7);
  scratch.close(state, SearchScratch::packMove(0x7FF, 15));
  EXPECT_EQ(scratch.primitive(state), 0x3FFU);
  EXPECT_EQ(scratch.parentHeading(state), 7U);
}

TEST(SearchScratch, ASearchReachesClosesAndForgetsTheStatesOfItsWindow) {
  SearchScratch scratch(300, 200);
  scratch.setWindow(50, 40, 100, 100);
  scratch.beginSearch();
  const uint32_t start = scratch.index(50, 40, 0);
  scratch.setStart(start);
  EXPECT_TRUE(scratch.reached(start));
  EXPECT_EQ(scratch.cost(start), 0U);

  // A state no move has reached reads as not reached, whatever its arrays
  // hold.
  const uint32_t next = scratch.index(60, 45, 3);
  EXPECT_FALSE(scratch.reached(next));
  scratch.reach(next, 1234);
  EXPECT_TRUE(scratch.reached(next));
  EXPECT_EQ(scratch.cost(next), 1234U);

  // Closing marks the cost and records the move: a primitive and the
  // heading it set out from.
  scratch.close(next, SearchScratch::packMove(17, 2));
  EXPECT_NE(scratch.cost(next) & SearchScratch::CLOSED, 0U);
  EXPECT_EQ(scratch.cost(next) & ~SearchScratch::CLOSED, 1234U);
  EXPECT_EQ(scratch.primitive(next), 17U);
  EXPECT_EQ(scratch.parentHeading(next), 2U);

  // The next search begins with no state of the window reached.
  scratch.beginSearch();
  EXPECT_FALSE(scratch.reached(start));
  EXPECT_FALSE(scratch.reached(next));
}

} // namespace
