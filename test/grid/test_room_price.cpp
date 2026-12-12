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
#include "mqt-scpd/grid/PriceGrid.hpp"
#include "mqt-scpd/grid/RoomPrice.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <random>
#include <stdexcept>
#include <utility>
#include <vector>

namespace {

using namespace mqt::scpd::grid;

/// A box of cells, both corners included.
struct Box {
  std::int64_t minX = 0;
  std::int64_t minY = 0;
  std::int64_t maxX = 0;
  std::int64_t maxY = 0;
};

/// The prices `priceRoom` gives, from passes over every cell inside the
/// border of the box, one cell after another, on a grid of `fill`.
std::vector<std::uint16_t> pricesOfWholeBox(const BitGrid& closed,
                                            const Box& box,
                                            const std::uint8_t price,
                                            const std::uint16_t fill) {
  const auto width = static_cast<std::int64_t>(closed.width());
  std::vector<std::uint16_t> prices(closed.size(), fill);
  if (box.minX > box.maxX || box.minY > box.maxY) {
    return prices;
  }
  constexpr std::int32_t FAR = 1000000;
  std::vector<std::int32_t> wall(closed.size(), 0);
  std::vector<std::int32_t> middle(closed.size(), FAR);
  const auto at = [width](std::vector<std::int32_t>& field,
                          const std::int64_t x,
                          const std::int64_t y) -> std::int32_t& {
    return field[static_cast<std::size_t>((y * width) + x)];
  };
  for (auto y = box.minY; y <= box.maxY; ++y) {
    for (auto x = box.minX; x <= box.maxX; ++x) {
      const bool border =
          x == box.minX || x == box.maxX || y == box.minY || y == box.maxY;
      const bool shut = closed.testCell(static_cast<std::uint32_t>(x),
                                        static_cast<std::uint32_t>(y));
      at(wall, x, y) = shut || border ? 0 : FAR;
    }
  }
  // Two passes over a field; with `walls`, a wall keeps its own value.
  const auto chamfer = [&](std::vector<std::int32_t>& field, const bool walls) {
    for (auto y = box.minY + 1; y < box.maxY; ++y) {
      for (auto x = box.minX + 1; x < box.maxX; ++x) {
        if (walls && at(wall, x, y) == 0) {
          continue;
        }
        at(field, x, y) =
            std::min({at(field, x, y), at(field, x - 1, y - 1) + 1,
                      at(field, x, y - 1) + 1, at(field, x + 1, y - 1) + 1,
                      at(field, x - 1, y) + 1});
      }
    }
    for (auto y = box.maxY - 1; y > box.minY; --y) {
      for (auto x = box.maxX - 1; x > box.minX; --x) {
        if (walls && at(wall, x, y) == 0) {
          continue;
        }
        at(field, x, y) =
            std::min({at(field, x, y), at(field, x - 1, y + 1) + 1,
                      at(field, x, y + 1) + 1, at(field, x + 1, y + 1) + 1,
                      at(field, x + 1, y) + 1});
      }
    }
  };
  chamfer(wall, false);
  for (auto y = box.minY + 1; y < box.maxY; ++y) {
    for (auto x = box.minX + 1; x < box.maxX; ++x) {
      const auto here = at(wall, x, y);
      bool peak = here != 0;
      for (std::int64_t dy = -1; dy <= 1; ++dy) {
        for (std::int64_t dx = -1; dx <= 1; ++dx) {
          peak = peak && at(wall, x + dx, y + dy) <= here;
        }
      }
      if (peak) {
        at(middle, x, y) = 0;
      }
    }
  }
  chamfer(middle, true);
  for (auto y = box.minY + 1; y < box.maxY; ++y) {
    for (auto x = box.minX + 1; x < box.maxX; ++x) {
      const auto dw = at(wall, x, y);
      const auto dc = at(middle, x, y);
      if (dw == 0 || dc >= FAR) {
        continue;
      }
      prices[static_cast<std::size_t>((y * width) + x)] =
          static_cast<std::uint16_t>(((dc * price) + ((dc + dw) / 2)) /
                                     (dc + dw));
    }
  }
  return prices;
}

/// A grid whose cells are closed at random, each with the chance `share`.
BitGrid noise(const std::uint32_t width, const std::uint32_t height,
              const double share, std::mt19937& random) {
  BitGrid closed(width, height);
  std::bernoulli_distribution shut(share);
  for (std::size_t cell = 0; cell < closed.size(); ++cell) {
    closed.set(cell, shut(random));
  }
  return closed;
}

/// A grid closed but for a band of 1 to 9 cells to either side of a line at
/// a random slant, with a few cells closed inside the band.
BitGrid slantedBand(const std::uint32_t width, const std::uint32_t height,
                    std::mt19937& random) {
  BitGrid closed(width, height, true);
  std::uniform_real_distribution<double> slope(-3.0, 3.0);
  std::uniform_real_distribution<double> offset(0.0, height);
  std::uniform_int_distribution<int> half(1, 9);
  std::bernoulli_distribution speck(0.02);
  const auto rise = slope(random);
  const auto start = offset(random);
  const auto reach = half(random);
  const auto length = std::hypot(1.0, rise);
  for (std::uint32_t y = 0; y < height; ++y) {
    for (std::uint32_t x = 0; x < width; ++x) {
      const auto distance = std::abs((rise * x) - y + start) / length;
      if (distance <= reach && !speck(random)) {
        closed.setCell(x, y, false);
      }
    }
  }
  return closed;
}

/// A box inside a grid of `width` by `height` cells, at most `most` cells
/// to a side.
Box randomBox(const std::uint32_t width, const std::uint32_t height,
              const std::int64_t most, std::mt19937& random) {
  std::uniform_int_distribution<std::int64_t> x(0, width - 1);
  std::uniform_int_distribution<std::int64_t> y(0, height - 1);
  std::uniform_int_distribution<std::int64_t> side(0, most - 1);
  Box box{.minX = x(random), .minY = y(random)};
  box.maxX = std::min<std::int64_t>(width - 1, box.minX + side(random));
  box.maxY = std::min<std::int64_t>(height - 1, box.minY + side(random));
  return box;
}

TEST(RoomPrice, TheMiddleOfAChannelIsFreeAndTheCellsBesideItsWallsCostMost) {
  // A channel seven cells wide between the top and the bottom border of
  // the box. Far from its ends, a cell stands as far from the wall as its
  // distance to the nearer border, and the middle row is the middle.
  const BitGrid closed(41, 9);
  PriceGrid prices(41, 9, 100);
  RoomFields fields;
  priceRoom(closed, 0, 0, 40, 8, 100, fields, prices);

  const std::vector<std::uint16_t> column{100, 75, 50, 25, 0, 25, 50, 75, 100};
  for (std::uint32_t y = 0; y < 9; ++y) {
    EXPECT_EQ(prices[(y * 41U) + 20U], column[y]) << "row " << y;
  }
}

TEST(RoomPrice, GivesThePricesOfPassesOverEveryCellOfTheBox) {
  std::mt19937 random(20261212);
  RoomFields fields;
  // Widths below one word, of one word and over two words.
  for (const auto [width, height] :
       {std::pair{37U, 29U}, std::pair{64U, 40U}, std::pair{150U, 61U}}) {
    PriceGrid prices(width, height, 0);
    for (int round = 0; round < 40; ++round) {
      const auto closed = round % 2 == 0
                              ? noise(width, height, 0.15 * (round % 5), random)
                              : slantedBand(width, height, random);
      const auto box =
          round % 4 == 1
              ? Box{.minX = 0, .minY = 0, .maxX = width - 1, .maxY = height - 1}
              : randomBox(width, height, round % 4 == 3 ? 4 : 200, random);
      const std::uint8_t price = round % 3 == 0 ? 255 : 14;
      // The fill of the round before stays in `fields`; the prices are
      // filled again, as a caller does.
      prices.fill(price);
      priceRoom(closed, box.minX, box.minY, box.maxX, box.maxY, price, fields,
                prices);
      ASSERT_EQ(prices.values(), pricesOfWholeBox(closed, box, price, price))
          << width << " by " << height << ", round " << round;
    }
  }
}

TEST(RoomPrice, KeepsThePricesOfWallsAndOfCellsOutsideTheBox) {
  std::mt19937 random(7);
  const auto closed = noise(90, 50, 0.3, random);
  PriceGrid prices(90, 50, 31);
  RoomFields fields;
  priceRoom(closed, 10, 5, 70, 44, 31, fields, prices);

  std::size_t written = 0;
  for (std::uint32_t y = 0; y < 50; ++y) {
    for (std::uint32_t x = 0; x < 90; ++x) {
      const auto value = prices[(y * 90U) + x];
      const bool inside = x > 10 && x < 70 && y > 5 && y < 44;
      if (!inside || closed.testCell(x, y)) {
        EXPECT_EQ(value, 31) << x << ", " << y;
      } else {
        written += value != 31 ? 1 : 0;
      }
    }
  }
  EXPECT_GT(written, 0U);
}

TEST(RoomPrice, AFillAfterwardsPutsBackEveryCellItWrote) {
  std::mt19937 random(11);
  PriceGrid prices(150, 61, 14);
  RoomFields fields;
  for (int round = 0; round < 10; ++round) {
    const auto closed = slantedBand(150, 61, random);
    const auto box = randomBox(150, 61, 150, random);
    priceRoom(closed, box.minX, box.minY, box.maxX, box.maxY, 14, fields,
              prices);
    prices.fill(14);
    ASSERT_TRUE(std::ranges::all_of(
        prices.values(), [](const std::uint16_t v) { return v == 14; }))
        << "round " << round;
  }
}

TEST(RoomPrice, ABoxWithoutAnOpenCellChangesNothing) {
  const BitGrid closed(20, 20, true);
  PriceGrid prices(20, 20, 9);
  RoomFields fields;
  priceRoom(closed, 0, 0, 19, 19, 9, fields, prices);
  // An empty box is no error either.
  priceRoom(closed, 5, 5, 4, 4, 9, fields, prices);
  EXPECT_TRUE(std::ranges::all_of(
      prices.values(), [](const std::uint16_t v) { return v == 9; }));
}

TEST(RoomPrice, RefusesABoxOutsideTheGridAndPricesOfAnotherSize) {
  const BitGrid closed(20, 10);
  PriceGrid prices(20, 10, 9);
  PriceGrid other(10, 21, 9);
  RoomFields fields;
  EXPECT_THROW(priceRoom(closed, -1, 0, 19, 9, 9, fields, prices),
               std::invalid_argument);
  EXPECT_THROW(priceRoom(closed, 0, 0, 20, 9, 9, fields, prices),
               std::invalid_argument);
  EXPECT_THROW(priceRoom(closed, 0, 0, 19, 10, 9, fields, prices),
               std::invalid_argument);
  EXPECT_THROW(priceRoom(closed, 0, 0, 19, 9, 9, fields, other),
               std::invalid_argument);
}

} // namespace
