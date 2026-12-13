/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

// The corridor of a feedline edge's box against the rule cell by cell.

#include "mqt-scpd/grid/BitGrid.hpp"
#include "mqt-scpd/pipeline/BandWalk.hpp"
#include "mqt-scpd/pipeline/EdgeBox.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <random>

namespace mqt::scpd::pipeline {
namespace {

using Box = BandWalk::Box;

/// Wider than two words and no multiple of 64, so that rows begin inside
/// words.
constexpr std::uint32_t WIDTH = 150;
constexpr std::uint32_t HEIGHT = 40;

[[nodiscard]] bool holds(const Box& box, const std::int64_t x,
                         const std::int64_t y) {
  return x >= box.minX && x <= box.maxX && y >= box.minY && y <= box.maxY;
}

/// A grid of the test's size with about one cell in `every` set.
[[nodiscard]] grid::BitGrid randomGrid(std::mt19937& random,
                                       const std::uint32_t every) {
  grid::BitGrid grid(WIDTH, HEIGHT);
  std::uniform_int_distribution<std::uint32_t> pick(0, every - 1);
  for (std::size_t cell = 0; cell < grid.size(); ++cell) {
    grid.set(cell, pick(random) == 0);
  }
  return grid;
}

/// Whether the rule closes the cell (x, y): outside the box, set in a grid,
/// outside the held box, or set in the keep-out grid and not exempt.
[[nodiscard]] bool closedByTheRule(const Box& box, const EdgeBoxClosed& closed,
                                   const std::int64_t x, const std::int64_t y) {
  if (!holds(box, x, y)) {
    return true;
  }
  const auto cell = static_cast<std::size_t>((y * WIDTH) + x);
  for (const auto* grid : closed.grids) {
    if (grid != nullptr && grid->test(cell)) {
      return true;
    }
  }
  if (closed.held.has_value() && !holds(*closed.held, x, y)) {
    return true;
  }
  return closed.keepOut != nullptr && closed.keepOut->test(cell) &&
         !(closed.exempt && closed.exempt(x, y));
}

void expectTheRule(const grid::BitGrid& corridor, const Box& box,
                   const EdgeBoxClosed& closed) {
  for (std::int64_t y = 0; y < HEIGHT; ++y) {
    for (std::int64_t x = 0; x < WIDTH; ++x) {
      ASSERT_EQ(corridor.test(static_cast<std::size_t>((y * WIDTH) + x)),
                closedByTheRule(box, closed, x, y))
          << "cell " << x << "," << y;
    }
  }
}

/// Boxes that begin and end inside words, span a word boundary, touch the
/// sides of the grid, reach its last word and hold one column; held boxes
/// that cut them, hold them and miss them; each over grids that are not
/// empty, with every cell of the corridor set at random before.
TEST(EdgeBox, ClosesWhatTheRuleClosesAndOpensTheRest) {
  std::mt19937 random(7);
  const std::array boxes{Box{.minX = 3, .minY = 2, .maxX = 140, .maxY = 30},
                         Box{.minX = 60, .minY = 0, .maxX = 70, .maxY = 39},
                         Box{.minX = 0, .minY = 5, .maxX = 149, .maxY = 5},
                         Box{.minX = 127, .minY = 10, .maxX = 128, .maxY = 20},
                         Box{.minX = 64, .minY = 1, .maxX = 64, .maxY = 38},
                         Box{.minX = 110, .minY = 30, .maxX = 149, .maxY = 39},
                         Box{.minX = 0, .minY = 0, .maxX = 149, .maxY = 39}};
  const std::array<std::optional<Box>, 4> heldBoxes{
      std::nullopt, Box{.minX = 10, .minY = 8, .maxX = 100, .maxY = 25},
      Box{.minX = 0, .minY = 0, .maxX = 149, .maxY = 39},
      Box{.minX = 145, .minY = 35, .maxX = 149, .maxY = 39}};
  const auto artwork = randomGrid(random, 9);
  const auto bodies = randomGrid(random, 23);
  const auto keepOut = randomGrid(random, 3);
  const std::array<const grid::BitGrid*, 3> grids{&artwork, nullptr, &bodies};
  // The cells within 12 of (66, 15) are exempt.
  const auto exempt = [](const std::int64_t x, const std::int64_t y) {
    return ((x - 66) * (x - 66)) + ((y - 15) * (y - 15)) <= 144;
  };
  for (const auto& box : boxes) {
    for (const auto& held : heldBoxes) {
      const EdgeBoxClosed closed{
          .grids = grids, .held = held, .keepOut = &keepOut, .exempt = exempt};
      auto corridor = randomGrid(random, 2);
      writeEdgeBox(corridor, box, closed);
      expectTheRule(corridor, box, closed);
    }
  }
}

/// Without a held box and a keep-out grid, a cell of the box is open exactly
/// where no grid closes it; without an exemption, every cell of the keep-out
/// grid is closed.
TEST(EdgeBox, OpensEveryCellOfTheBoxThatNothingCloses) {
  std::mt19937 random(11);
  const auto artwork = randomGrid(random, 5);
  const std::array<const grid::BitGrid*, 1> grids{&artwork};
  const Box box{.minX = 20, .minY = 3, .maxX = 130, .maxY = 36};
  auto corridor = randomGrid(random, 2);
  writeEdgeBox(corridor, box, {.grids = grids});
  expectTheRule(corridor, box, {.grids = grids});

  const auto keepOut = randomGrid(random, 4);
  writeEdgeBox(corridor, box, {.grids = grids, .keepOut = &keepOut});
  for (std::size_t cell = 0; cell < corridor.size(); ++cell) {
    if (keepOut.test(cell)) {
      EXPECT_TRUE(corridor.test(cell)) << "cell " << cell;
    }
  }
  expectTheRule(corridor, box, {.grids = grids, .keepOut = &keepOut});
}

} // namespace
} // namespace mqt::scpd::pipeline
