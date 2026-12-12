/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/grid/PriceGrid.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <random>
#include <vector>

namespace {

using namespace mqt::scpd::grid;

TEST(PriceGrid, StartsWithItsValueEverywhere) {
  const PriceGrid grid(70, 45, 9);
  ASSERT_EQ(grid.size(), 70U * 45U);
  EXPECT_TRUE(std::ranges::all_of(grid.values(),
                                  [](const std::uint16_t v) { return v == 9; }));
}

TEST(PriceGrid, AFillPutsBackEveryMarkedCell) {
  PriceGrid grid(70, 45, 0);
  grid.mark(60, 40, 69, 44);
  for (std::size_t cell = 0; cell < grid.size(); ++cell) {
    const auto x = cell % 70;
    const auto y = cell / 70;
    if (x >= 60 && y >= 40) {
      grid[cell] = 123;
    }
  }
  grid.fill(0);
  EXPECT_TRUE(std::ranges::all_of(grid.values(),
                                  [](const std::uint16_t v) { return v == 0; }));
}

TEST(PriceGrid, AMarkIsCutToTheGrid) {
  PriceGrid grid(33, 17, 4);
  grid.mark(-100, -100, 1000, 1000);
  for (std::size_t cell = 0; cell < grid.size(); ++cell) {
    grid[cell] = 77;
  }
  grid.fill(4);
  EXPECT_TRUE(std::ranges::all_of(grid.values(),
                                  [](const std::uint16_t v) { return v == 4; }));
  // A box wholly off the grid marks nothing and is no error.
  grid.mark(40, 0, 50, 5);
  grid.mark(-9, -9, -1, -1);
  grid.fill(4);
  EXPECT_TRUE(std::ranges::all_of(grid.values(),
                                  [](const std::uint16_t v) { return v == 4; }));
}

TEST(PriceGrid, APointerToTheValuesStaysValidOverFills) {
  // The router keeps a pointer to the prices and reads them at every
  // search.
  PriceGrid grid(40, 40, 0);
  const std::vector<std::uint16_t>* held = &grid.values();
  for (const std::uint16_t value : {0, 5, 0, 7, 5, 7}) {
    grid.fill(value);
    ASSERT_EQ(&grid.values(), held);
    EXPECT_TRUE(std::ranges::all_of(
        *held, [value](const std::uint16_t v) { return v == value; }));
  }
}

TEST(PriceGrid, FollowsAPlainGridUnderRandomFillsAndWrites) {
  // Fills with three values in any order, and between them writes into
  // marked boxes of every size, the edges of the grid included.
  constexpr std::uint32_t WIDTH = 101;
  constexpr std::uint32_t HEIGHT = 67;
  PriceGrid grid(WIDTH, HEIGHT, 0);
  std::vector<std::uint16_t> plain(static_cast<std::size_t>(WIDTH) * HEIGHT,
                                   0);
  std::mt19937 rng(5);
  std::uniform_int_distribution<int> coin(0, 9);
  std::uniform_int_distribution<std::int64_t> x(-20, WIDTH + 20);
  std::uniform_int_distribution<std::int64_t> y(-20, HEIGHT + 20);
  std::uniform_int_distribution<std::int64_t> side(0, 40);
  const std::vector<std::uint16_t> fills{0, 3, 3, 3, 0, 9};
  for (int step = 0; step < 3000; ++step) {
    if (coin(rng) == 0) {
      const auto value =
          fills[static_cast<std::size_t>(rng() % fills.size())];
      grid.fill(value);
      std::ranges::fill(plain, value);
      ASSERT_EQ(grid.values(), plain) << "after fill " << step;
      continue;
    }
    const auto minX = x(rng);
    const auto minY = y(rng);
    const auto maxX = minX + side(rng);
    const auto maxY = minY + side(rng);
    grid.mark(minX, minY, maxX, maxY);
    const auto value = static_cast<std::uint16_t>(1 + (rng() % 1000));
    for (auto row = std::max<std::int64_t>(minY, 0);
         row <= std::min<std::int64_t>(maxY, HEIGHT - 1); ++row) {
      for (auto column = std::max<std::int64_t>(minX, 0);
           column <= std::min<std::int64_t>(maxX, WIDTH - 1); ++column) {
        const auto cell = static_cast<std::size_t>((row * WIDTH) + column);
        grid[cell] = value;
        plain[cell] = value;
      }
    }
  }
}

} // namespace
