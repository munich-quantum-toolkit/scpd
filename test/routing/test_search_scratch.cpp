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
  scratch.setWindow(50, 40, 100);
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
  // The same cell and heading under another window is another index; what
  // the scratch holds stays where it was written.
  scratch.setWindow(50, 40, 100);
  EXPECT_NE(scratch.index(60, 50, 1), before);
  EXPECT_EQ(scratch.at(before).iteration, scratch.iteration());
  EXPECT_EQ(scratch.at(before).g, 0U);
}

} // namespace
