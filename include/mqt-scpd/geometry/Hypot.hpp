/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#pragma once

#include <cmath>

namespace mqt::scpd::geometry {

/**
 * @brief The relative margin around a bound within which the sum of the
 * squares does not decide a comparison of `std::hypot` with the bound.
 *
 * The squares and their sum round to within a few units in the last place,
 * and `std::hypot` rounds to within one; the margin of 2^-40 is a thousand
 * times wider than both together.
 */
inline constexpr double HYPOT_MARGIN = 0x1p-40;

/**
 * @brief Whether `std::hypot(dx, dy) <= reach`.
 *
 * The answer is the one `std::hypot` gives, for every input. The sum of the
 * squares decides wherever it lies further from the square of @p reach than
 * rounding can bring it; only within `HYPOT_MARGIN` of that square, and for
 * a negative, huge, tiny or not finite bound, does the call itself decide.
 * @param dx The first leg.
 * @param dy The second leg.
 * @param reach The bound.
 * @return True when the hypotenuse is at most @p reach.
 */
[[nodiscard]] inline bool hypotAtMost(const double dx, const double dy,
                                      const double reach) {
  const auto squared = (dx * dx) + (dy * dy);
  const auto bound = reach * reach;
  if (reach >= 0.0 && bound >= 0x1p-900 && bound <= 0x1p900) {
    if (squared < bound * (1.0 - HYPOT_MARGIN)) {
      return true;
    }
    if (squared > bound * (1.0 + HYPOT_MARGIN)) {
      return false;
    }
  }
  return std::hypot(dx, dy) <= reach;
}

/**
 * @brief Whether `std::hypot(dx, dy) < limit`, decided as `hypotAtMost`
 * decides its comparison.
 * @param dx The first leg.
 * @param dy The second leg.
 * @param limit The bound.
 * @return True when the hypotenuse is less than @p limit.
 */
[[nodiscard]] inline bool hypotBelow(const double dx, const double dy,
                                     const double limit) {
  const auto squared = (dx * dx) + (dy * dy);
  const auto bound = limit * limit;
  if (limit >= 0.0 && bound >= 0x1p-900 && bound <= 0x1p900) {
    if (squared < bound * (1.0 - HYPOT_MARGIN)) {
      return true;
    }
    if (squared > bound * (1.0 + HYPOT_MARGIN)) {
      return false;
    }
  }
  return std::hypot(dx, dy) < limit;
}

} // namespace mqt::scpd::geometry
