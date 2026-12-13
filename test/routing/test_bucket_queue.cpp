/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/routing/BucketQueue.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <map>
#include <random>
#include <vector>

namespace {

using namespace mqt::scpd::routing;

struct Entry {
  uint32_t f = 0;
  uint32_t payload = 0;

  [[nodiscard]] uint32_t fine() const { return f; }
};

TEST(BucketQueue, PopsInAscendingOrder) {
  BucketQueue<Entry> queue;
  std::mt19937 rng(11);
  std::uniform_int_distribution<uint32_t> priorities(0, 500'000);
  std::vector<uint32_t> pushed;
  for (int i = 0; i < 20'000; ++i) {
    const uint32_t f = priorities(rng);
    queue.push({.f = f, .payload = static_cast<uint32_t>(i)}, f);
    pushed.push_back(f);
  }
  EXPECT_EQ(queue.size(), pushed.size());

  std::vector<uint32_t> popped;
  uint32_t previous = 0;
  while (!queue.empty()) {
    const Entry entry = queue.pop();
    // The pops never go backwards: this is what makes the search find the
    // cheapest path rather than a nearby one.
    EXPECT_GE(entry.f, previous);
    previous = entry.f;
    popped.push_back(entry.f);
  }
  std::sort(pushed.begin(), pushed.end());
  EXPECT_EQ(popped, pushed);
}

TEST(BucketQueue, TwoPrioritiesOneFineBlockApartNeverShareABucket) {
  // The defect a fine level indexed modulo its size has: a later, larger
  // priority lands in the bucket of an earlier, smaller one and is popped
  // first.
  BucketQueue<Entry, 1024> queue;
  queue.push({.f = 5, .payload = 1}, 5);
  queue.push({.f = 1029, .payload = 2}, 1029);
  queue.push({.f = 2053, .payload = 3}, 2053);
  EXPECT_EQ(queue.pop().payload, 1U);
  EXPECT_EQ(queue.pop().payload, 2U);
  EXPECT_EQ(queue.pop().payload, 3U);
  EXPECT_TRUE(queue.empty());
}

TEST(BucketQueue, APriorityBelowTheScanPositionIsClamped) {
  BucketQueue<Entry> queue;
  queue.push({.f = 100, .payload = 1}, 100);
  EXPECT_EQ(queue.pop().payload, 1U);
  // A slightly inconsistent estimate can produce this; the entry must not
  // be lost behind the scan position.
  queue.push({.f = 50, .payload = 2}, 50);
  EXPECT_EQ(queue.size(), 1U);
  EXPECT_EQ(queue.pop().payload, 2U);
}

TEST(BucketQueue, ClearingKeepsTheQueueUsable) {
  BucketQueue<Entry> queue;
  for (uint32_t f = 0; f < 5000; f += 7) {
    queue.push({.f = f, .payload = f}, f);
  }
  queue.clear();
  EXPECT_TRUE(queue.empty());
  EXPECT_EQ(queue.size(), 0U);
  EXPECT_EQ(queue.peek(), nullptr);

  // The scan position went back to zero with the entries.
  queue.push({.f = 0, .payload = 42}, 0);
  ASSERT_NE(queue.peek(), nullptr);
  EXPECT_EQ(queue.peek()->payload, 42U);
  EXPECT_EQ(queue.pop().payload, 42U);
  EXPECT_TRUE(queue.empty());
}

TEST(BucketQueue, EntriesOfOnePriorityComeOutLastPushedFirst) {
  // The search ties states of one priority by their push order, the last
  // pushed first; what the fine level holds and what comes in from the
  // coarse level are ordered the same way.
  BucketQueue<Entry> queue;
  for (uint32_t k = 1; k <= 3; ++k) {
    queue.push({.f = 10, .payload = k}, 10);
  }
  for (uint32_t k = 4; k <= 6; ++k) {
    queue.push({.f = 5000, .payload = k}, 5000);
  }
  queue.push({.f = 4999, .payload = 7}, 4999);
  EXPECT_EQ(queue.pop().payload, 3U);
  EXPECT_EQ(queue.pop().payload, 2U);
  EXPECT_EQ(queue.pop().payload, 1U);
  EXPECT_EQ(queue.pop().payload, 7U);
  EXPECT_EQ(queue.pop().payload, 6U);
  EXPECT_EQ(queue.pop().payload, 5U);
  EXPECT_EQ(queue.pop().payload, 4U);
  EXPECT_TRUE(queue.empty());
}

TEST(BucketQueue, AnEntryPushedAfterItsBlockMovedInComesOutFirst) {
  // A block moves from the coarse level into the fine level on the pop that
  // needs it. The entries that moved in and the entries pushed into the block
  // after that keep one order per priority, the last pushed first, and the
  // look-ahead shows each of them before its pop.
  BucketQueue<Entry> queue;
  for (uint32_t k = 1; k <= 3; ++k) {
    queue.push({.f = 2000, .payload = k}, 2000);
  }
  queue.push({.f = 2001, .payload = 4}, 2001);
  EXPECT_EQ(queue.pop().payload, 3U);
  queue.push({.f = 2000, .payload = 5}, 2000);
  queue.push({.f = 2001, .payload = 6}, 2001);
  for (const uint32_t expected : {5U, 2U, 1U, 6U, 4U}) {
    ASSERT_NE(queue.peek(), nullptr);
    EXPECT_EQ(queue.peek()->payload, expected);
    EXPECT_EQ(queue.pop().payload, expected);
  }
  EXPECT_TRUE(queue.empty());
}

TEST(BucketQueue, ABucketKeepsTheOrderOfAnyNumberOfEntries) {
  // A search pushes thousands of states with one priority; the bucket grows
  // to hold them and still gives them back last pushed first, in the fine
  // level and in the coarse level.
  BucketQueue<Entry> queue;
  constexpr uint32_t MANY = 5000;
  for (uint32_t k = 0; k < MANY; ++k) {
    queue.push({.f = 7, .payload = k}, 7);
    queue.push({.f = 9000, .payload = MANY + k}, 9000);
  }
  // Half of the fine bucket out, then as many in again.
  for (uint32_t k = MANY; k > MANY / 2; --k) {
    ASSERT_EQ(queue.pop().payload, k - 1);
  }
  for (uint32_t k = 0; k < MANY / 2; ++k) {
    queue.push({.f = 7, .payload = (2 * MANY) + k}, 7);
  }
  for (uint32_t k = MANY / 2; k > 0; --k) {
    ASSERT_EQ(queue.pop().payload, (2 * MANY) + k - 1);
  }
  for (uint32_t k = MANY / 2; k > 0; --k) {
    ASSERT_EQ(queue.pop().payload, k - 1);
  }
  for (uint32_t k = MANY; k > 0; --k) {
    ASSERT_EQ(queue.pop().payload, MANY + k - 1);
  }
  EXPECT_TRUE(queue.empty());
}

TEST(BucketQueue, AnEntryNeedsOnlyItsPriorityModuloTheFineSize) {
  // The search packs an entry into eight bytes and keeps only the low bits
  // of its priority: the queue sorts a block that moves into the fine level
  // by them, and the block gives the rest.
  struct LowBitsEntry {
    uint32_t low = 0;
    uint32_t payload = 0;

    [[nodiscard]] uint32_t fine() const { return low; }
  };
  constexpr uint32_t FINE_SIZE = 128;
  BucketQueue<LowBitsEntry, FINE_SIZE> queue;
  std::map<uint32_t, std::vector<uint32_t>> model;
  std::mt19937 rng(5);
  std::uniform_int_distribution<uint32_t> priorities(0, 300 * FINE_SIZE);
  for (uint32_t k = 0; k < 20'000; ++k) {
    const uint32_t f = priorities(rng);
    queue.push({.low = f % FINE_SIZE, .payload = k}, f);
    model[f].push_back(k);
  }
  for (auto& [f, payloads] : model) {
    SCOPED_TRACE(f);
    while (!payloads.empty()) {
      ASSERT_EQ(queue.pop().payload, payloads.back());
      payloads.pop_back();
    }
  }
  EXPECT_TRUE(queue.empty());
}

TEST(BucketQueue, PeekShowsTheNextPopWhileTheFineLevelHoldsIt) {
  BucketQueue<Entry> queue;
  queue.push({.f = 300, .payload = 3}, 300);
  queue.push({.f = 100, .payload = 1}, 100);
  queue.push({.f = 100, .payload = 9}, 100);
  queue.push({.f = 5000, .payload = 5}, 5000);
  // The scan position is at zero, below every entry: the look-ahead finds
  // the lowest fine bucket that holds an entry.
  ASSERT_NE(queue.peek(), nullptr);
  EXPECT_EQ(queue.peek()->payload, 9U);
  EXPECT_EQ(queue.pop().payload, 9U);
  ASSERT_NE(queue.peek(), nullptr);
  EXPECT_EQ(queue.peek()->payload, 1U);
  EXPECT_EQ(queue.pop().payload, 1U);
  ASSERT_NE(queue.peek(), nullptr);
  EXPECT_EQ(queue.peek()->payload, 3U);
  EXPECT_EQ(queue.pop().payload, 3U);
  // The entry left lies in the coarse level: the look-ahead is a hint for
  // the prefetch and shows nothing before its block moves in.
  EXPECT_EQ(queue.peek(), nullptr);
  EXPECT_EQ(queue.pop().payload, 5U);
  EXPECT_EQ(queue.peek(), nullptr);
}

/// Pushes and pops at random and checks every pop against a model: the
/// lowest priority first, the last pushed first within it, and a priority
/// below the last one popped taken as that one. Most priorities lie near the
/// last pop, some many fine blocks ahead.
template <uint32_t FINE_SIZE>
void expectTheModelOrder(const std::uint32_t seed, const uint32_t reach) {
  BucketQueue<Entry, FINE_SIZE> queue;
  std::map<uint32_t, std::vector<uint32_t>> model;
  std::mt19937 rng(seed);
  std::uniform_int_distribution<uint32_t> percent(0, 99);
  std::uniform_int_distribution<uint32_t> near(0, reach - 1);
  std::uniform_int_distribution<uint32_t> far(0, (20 * reach) - 1);
  uint32_t last = 0;
  uint32_t payload = 0;
  std::size_t held = 0;
  std::size_t shown = 0;
  const auto popOne = [&] {
    const auto lowest = model.begin();
    const uint32_t expected = lowest->second.back();
    last = lowest->first;
    lowest->second.pop_back();
    if (lowest->second.empty()) {
      model.erase(lowest);
    }
    --held;
    // What the look-ahead shows is what the pop returns.
    if (const Entry* next = queue.peek()) {
      EXPECT_EQ(next->payload, expected);
      ++shown;
    }
    EXPECT_EQ(queue.pop().payload, expected);
  };
  for (int round = 0; round < 3; ++round) {
    for (int step = 0; step < 50'000; ++step) {
      if (model.empty() || percent(rng) < 55) {
        uint32_t f = last + (percent(rng) < 2 ? far(rng) : near(rng));
        if (percent(rng) == 0 && last > 10) {
          f = last - 5;
        }
        queue.push({.f = f, .payload = payload}, f);
        model[std::max(f, last)].push_back(payload);
        ++payload;
        ++held;
      } else {
        popOne();
      }
      ASSERT_EQ(queue.size(), held);
    }
    if (round == 1) {
      queue.clear();
      model.clear();
      last = 0;
      held = 0;
      continue;
    }
    while (!model.empty()) {
      popOne();
    }
    EXPECT_TRUE(queue.empty());
  }
  // Most pops come from the fine level, where the look-ahead sees them.
  EXPECT_GT(shown, 50'000U);
}

TEST(BucketQueue, InterleavedPushesAndPopsFollowTheModel) {
  for (const std::uint32_t seed : {1U, 2U, 3U}) {
    SCOPED_TRACE(seed);
    expectTheModelOrder<128>(seed, 300);
    expectTheModelOrder<1024>(seed, 3000);
  }
}

} // namespace
