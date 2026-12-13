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

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

namespace {

using mqt::scpd::grid::BitGrid;

TEST(BitGrid, StoresOneBitPerCell) {
  BitGrid grid(70, 3);
  EXPECT_EQ(grid.size(), 210U);
  EXPECT_EQ(grid.words().size(), 4U);
  EXPECT_EQ(grid.count(), 0U);

  grid.setCell(69, 2);
  grid.setCell(0, 0);
  grid.set(5);
  EXPECT_TRUE(grid.testCell(69, 2));
  EXPECT_TRUE(grid.test(209));
  EXPECT_TRUE(grid.testCell(0, 0));
  EXPECT_TRUE(grid.testCell(5, 0));
  EXPECT_FALSE(grid.testCell(1, 0));
  EXPECT_EQ(grid.count(), 3U);

  grid.set(5, false);
  EXPECT_FALSE(grid.test(5));
  EXPECT_EQ(grid.count(), 2U);
}

TEST(BitGrid, FillCountsExactly) {
  BitGrid grid(70, 3, true);
  EXPECT_EQ(grid.count(), 210U);
  grid.fill(false);
  EXPECT_EQ(grid.count(), 0U);
  grid.fill(true);
  EXPECT_EQ(grid.count(), 210U);
  EXPECT_EQ(grid, BitGrid(70, 3, true));
  EXPECT_NE(grid, BitGrid(70, 3));
}

TEST(BitGrid, ReadsAndWritesWordsAcrossWordBoundaries) {
  BitGrid grid(100, 2);
  grid.setBits(60, 0b1011U);
  EXPECT_TRUE(grid.test(60));
  EXPECT_TRUE(grid.test(61));
  EXPECT_FALSE(grid.test(62));
  EXPECT_TRUE(grid.test(63));
  grid.setBits(62, std::uint64_t{1} << 63U);
  EXPECT_TRUE(grid.test(125));
  EXPECT_EQ(grid.count(), 4U);
  EXPECT_EQ(grid.bitsAt(60), 0b1011U);
  EXPECT_EQ(grid.bitsAt(62),
            (std::uint64_t{1} << 1U) | (std::uint64_t{1} << 63U));

  grid.setBits(60, 0b1011U, false);
  EXPECT_EQ(grid.count(), 1U);
  EXPECT_EQ(grid.bitsAt(62), std::uint64_t{1} << 63U);
}

TEST(BitGrid, AllSetSeesEveryCellOfARange) {
  BitGrid grid(200, 2);
  grid.setRange(10, 330);
  EXPECT_TRUE(grid.allSet(10, 330));
  EXPECT_TRUE(grid.allSet(64, 128));
  EXPECT_TRUE(grid.allSet(70, 75));
  EXPECT_FALSE(grid.allSet(9, 330));
  EXPECT_FALSE(grid.allSet(10, 331));
  // An empty range holds no clear cell.
  EXPECT_TRUE(grid.allSet(5, 5));

  grid.set(200, false);
  EXPECT_FALSE(grid.allSet(10, 330));
  EXPECT_FALSE(grid.allSet(200, 201));
  EXPECT_TRUE(grid.allSet(10, 200));
  EXPECT_TRUE(grid.allSet(201, 330));
  grid.set(127, false);
  EXPECT_FALSE(grid.allSet(64, 128));
  EXPECT_TRUE(grid.allSet(64, 127));
}

TEST(BitGrid, WordsPastTheLastCellReadClear) {
  BitGrid grid(70, 1, true);
  EXPECT_EQ(grid.bitsAt(10), ~std::uint64_t{0} >> 4U);
  EXPECT_EQ(grid.bitsAt(64), (std::uint64_t{1} << 6U) - 1U);
  grid.setBits(66, 0b1111U, false);
  EXPECT_EQ(grid.count(), 66U);
  EXPECT_EQ(grid.bitsAt(64), 0b11U);
}

} // namespace
