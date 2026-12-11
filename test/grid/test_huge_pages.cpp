/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/grid/HugePages.hpp"

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <numeric>
#include <vector>

namespace {

using namespace mqt::scpd::grid;

TEST(HugePages, TheAdviceKeepsWhatTheRangeHolds) {
  std::vector<uint32_t> data(1U << 20U);
  std::iota(data.begin(), data.end(), 7U);
  adviseHugePages(data.data(), data.size() * sizeof(uint32_t));
  for (std::size_t i = 0; i < data.size(); i += 4093) {
    EXPECT_EQ(data[i], 7U + i);
  }
  // A range that holds no whole page, and no range at all, are accepted.
  adviseHugePages(data.data() + 1, 3);
  adviseHugePages(nullptr, 0);
  EXPECT_EQ(data[1], 8U);
}

TEST(HugePages, AllocatingOnHugePagesGivesValueInitializedElements) {
  std::vector<uint16_t> values{1, 2, 3};
  allocateOnHugePages(values, 100'000);
  ASSERT_EQ(values.size(), 100'000U);
  for (std::size_t i = 0; i < values.size(); i += 997) {
    EXPECT_EQ(values[i], 0U);
  }
  // Allocating again drops what the vector held.
  values[5] = 9;
  allocateOnHugePages(values, 10);
  ASSERT_EQ(values.size(), 10U);
  EXPECT_EQ(values[5], 0U);
}

} // namespace
