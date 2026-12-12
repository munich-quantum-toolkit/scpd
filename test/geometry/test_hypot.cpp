/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/geometry/Hypot.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <random>
#include <vector>

namespace {

using namespace mqt::scpd::geometry;

/// Expects both comparisons to answer as `std::hypot` does.
void expectAsHypot(const double dx, const double dy, const double bound) {
  EXPECT_EQ(hypotAtMost(dx, dy, bound), std::hypot(dx, dy) <= bound)
      << dx << ", " << dy << " at most " << bound;
  EXPECT_EQ(hypotBelow(dx, dy, bound), std::hypot(dx, dy) < bound)
      << dx << ", " << dy << " below " << bound;
}

TEST(Hypot, AnswersAsHypotOnTheCellsAroundAPoint) {
  // Whole and half cells against the bounds the stages use, ties included:
  // (3, 4) lies exactly 5 away, (1, 1) just under 1.5.
  for (const double bound : {0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 5.0, 7.5, 12.0,
                             30.0, std::sqrt(2.0), std::sqrt(8.0)}) {
    for (int y = -40; y <= 40; ++y) {
      for (int x = -40; x <= 40; ++x) {
        expectAsHypot(x, y, bound);
        expectAsHypot(x + 0.5, y, bound);
        expectAsHypot(x * 0.25, y * 0.75, bound);
      }
    }
  }
}

TEST(Hypot, AnswersAsHypotAtTheBoundItself) {
  std::mt19937_64 random(5);
  std::uniform_real_distribution<double> angle(0.0, 6.283185307179586);
  std::uniform_real_distribution<double> radius(1e-3, 1e4);
  for (int round = 0; round < 200000; ++round) {
    const auto r = radius(random);
    const auto a = angle(random);
    const auto dx = r * std::cos(a);
    const auto dy = r * std::sin(a);
    // The hypotenuse itself and its neighbours as bounds: the comparison is
    // decided by the last bit.
    const auto exact = std::hypot(dx, dy);
    for (const double bound :
         {exact, std::nextafter(exact, 0.0), std::nextafter(exact, 1e300), r,
          std::nextafter(r, 0.0), std::nextafter(r, 1e300)}) {
      expectAsHypot(dx, dy, bound);
    }
  }
}

TEST(Hypot, AnswersAsHypotOnRandomLegs) {
  std::mt19937_64 random(17);
  std::uniform_real_distribution<double> leg(-1e3, 1e3);
  std::uniform_real_distribution<double> reach(0.0, 1.5e3);
  for (int round = 0; round < 1000000; ++round) {
    expectAsHypot(leg(random), leg(random), reach(random));
  }
}

TEST(Hypot, AnswersAsHypotAtTheEdgesOfTheRange) {
  constexpr auto INF = std::numeric_limits<double>::infinity();
  constexpr auto NOT_A_NUMBER = std::numeric_limits<double>::quiet_NaN();
  const std::vector<double> values{0.0,
                                   -0.0,
                                   1.0,
                                   -1.0,
                                   1e-310,
                                   1e-200,
                                   1e-160,
                                   1e150,
                                   1e160,
                                   1e300,
                                   std::numeric_limits<double>::max(),
                                   std::numeric_limits<double>::min(),
                                   INF,
                                   -INF,
                                   NOT_A_NUMBER};
  for (const auto dx : values) {
    for (const auto dy : values) {
      for (const auto bound : values) {
        expectAsHypot(dx, dy, bound);
        expectAsHypot(dx, dy, -bound);
      }
    }
  }
}

} // namespace
