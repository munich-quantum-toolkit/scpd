/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/grid/Stencil.hpp"

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <set>
#include <utility>

namespace mqt::scpd::grid {
namespace {

using Offset = std::pair<std::int32_t, std::int32_t>;

TEST(Stencil, HoldsTheOffsetsWithinTheRadius) {
  const auto stencil = stencilOf(3, 2.5);
  const std::set<Offset> full(stencil.full.begin(), stencil.full.end());
  EXPECT_EQ(full.size(), stencil.full.size());
  EXPECT_TRUE(full.contains({0, 0}));
  EXPECT_TRUE(full.contains({2, 1}));
  EXPECT_FALSE(full.contains({2, 2}));
  EXPECT_FALSE(full.contains({3, 0}));
  // An offset at exactly the radius lies in the disc.
  const auto whole = stencilOf(3, 3.0);
  const std::set<Offset> disc(whole.full.begin(), whole.full.end());
  EXPECT_TRUE(disc.contains({3, 0}));
  EXPECT_TRUE(disc.contains({0, -3}));
  // The reach bounds the disc whatever the radius.
  EXPECT_EQ(stencilOf(1, 10.0).full.size(), 9U);
}

TEST(Stencil, TheLeadingEdgeOfAStepAndTheDiscBeforeItMakeTheDiscAfterIt) {
  const auto stencil = stencilOf(4, 4.0);
  const std::set<Offset> full(stencil.full.begin(), stencil.full.end());
  for (std::size_t row = 0; row < 3; ++row) {
    for (std::size_t column = 0; column < 3; ++column) {
      const auto sy = static_cast<std::int32_t>(row) - 1;
      const auto sx = static_cast<std::int32_t>(column) - 1;
      const auto& edge = stencil.edge.at(row).at(column);
      if (sx == 0 && sy == 0) {
        EXPECT_TRUE(edge.empty());
        continue;
      }
      // The disc after a step of (sx, sy), in the frame of the new center:
      // what the disc before covered, shifted back by the step, and the edge.
      std::set<Offset> after;
      for (const auto& [dx, dy] : full) {
        if (full.contains({dx + sx, dy + sy})) {
          after.emplace(dx, dy);
        }
      }
      for (const auto& offset : edge) {
        EXPECT_FALSE(after.contains(offset));
        after.insert(offset);
      }
      EXPECT_EQ(after, full) << "step " << sx << ", " << sy;
    }
  }
}

} // namespace
} // namespace mqt::scpd::grid
