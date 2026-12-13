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

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

// The push and the pop of the queue run once or twice per state a search
// expands; left to the compiler, they become calls.
#if defined(__GNUC__) || defined(__clang__)
#define MQT_SCPD_QUEUE_INLINE [[gnu::always_inline]] inline
#define MQT_SCPD_QUEUE_OUTLINE [[gnu::noinline]]
#elif defined(_MSC_VER)
#define MQT_SCPD_QUEUE_INLINE __forceinline
#define MQT_SCPD_QUEUE_OUTLINE __declspec(noinline)
#else
#define MQT_SCPD_QUEUE_INLINE inline
#define MQT_SCPD_QUEUE_OUTLINE
#endif

namespace mqt::scpd::routing {

/// A priority queue over integer priorities with constant-time push and
/// pop, for the open list of the search.
///
/// Two levels of buckets: the fine level holds one aligned block of
/// FINE_SIZE consecutive priorities, one bucket per priority, and the coarse
/// level holds every block above it, one bucket per block. When the fine
/// block is exhausted, the next non-empty coarse block moves into it: a
/// counting sort puts its entries into one array in the order of their
/// priorities, and each fine bucket takes its range of that array. An entry
/// pushed into the fine block after that goes onto the stack of its bucket.
/// A pop takes the last entry of the lowest non-empty fine bucket: the top of
/// its stack, else the last entry of its range. Every level keeps a bitmask
/// of its non-empty buckets, so the next bucket is found by counting trailing
/// zeros rather than by scanning.
///
/// Each fine bucket holds exactly one priority, so the pops come out in
/// ascending order; within one priority, the last entry pushed comes out
/// first. The span of the priorities held at one time must stay below
/// FINE_SIZE times COARSE_SIZE. The entry type gives the low bits of the
/// priority it is pushed with by a member function named fine: the priority
/// modulo FINE_SIZE, for the counting sort of a block that moves in.
template <typename Entry, uint32_t FINE_SIZE = 1024,
          uint32_t COARSE_SIZE = 1024>
class BucketQueue {
  static_assert((FINE_SIZE & (FINE_SIZE - 1)) == 0,
                "the fine size is a power of two");
  static_assert((COARSE_SIZE & (COARSE_SIZE - 1)) == 0,
                "the coarse size is a power of two");
  static_assert(FINE_SIZE >= 64 && COARSE_SIZE >= 64, "at least one mask word");

  static constexpr uint32_t FINE_MASK = FINE_SIZE - 1;
  static constexpr uint32_t COARSE_MASK = COARSE_SIZE - 1;
  static constexpr uint32_t FINE_WORDS = FINE_SIZE / 64;
  static constexpr uint32_t COARSE_WORDS = COARSE_SIZE / 64;

  /// The entries of one bucket. A push is a store and an increment, and only
  /// the growth is a call: `std::vector::push_back` leaves that choice to
  /// the compiler, which in a large search loop makes the whole push a call.
  class Stack {
  public:
    MQT_SCPD_QUEUE_INLINE void push(Entry entry) {
      if (size_ == slots_.size()) [[unlikely]] {
        grow();
      }
      slots_[size_++] = std::move(entry);
    }
    MQT_SCPD_QUEUE_INLINE Entry pop() { return std::move(slots_[--size_]); }
    [[nodiscard]] const Entry& top() const { return slots_[size_ - 1]; }
    [[nodiscard]] bool empty() const { return size_ == 0; }
    [[nodiscard]] std::size_t size() const { return size_; }
    void clear() { size_ = 0; }
    [[nodiscard]] Entry* begin() { return slots_.data(); }
    [[nodiscard]] Entry* end() { return slots_.data() + size_; }

  private:
    MQT_SCPD_QUEUE_OUTLINE void grow() {
      slots_.resize(std::max<std::size_t>(16, 2 * slots_.size()));
    }
    /// Every slot holds an entry; the first `size_` are the stack.
    std::vector<Entry> slots_;
    std::size_t size_ = 0;
  };

public:
  BucketQueue() : stacks_(FINE_SIZE), coarse_(COARSE_SIZE) {}

  /// Remove every entry. The buckets keep their capacity.
  void clear() {
    for (std::size_t w = 0; w < FINE_WORDS; ++w) {
      uint64_t bits = fineMask_[w];
      while (bits != 0) {
        const auto index =
            (w << 6U) | static_cast<uint32_t>(std::countr_zero(bits));
        stacks_[index].clear();
        rangeEnd_[index] = rangeBegin_[index];
        bits &= bits - 1;
      }
      fineMask_[w] = 0;
    }
    for (std::size_t w = 0; w < COARSE_WORDS; ++w) {
      uint64_t bits = coarseMask_[w];
      while (bits != 0) {
        coarse_[(w << 6U) | static_cast<uint32_t>(std::countr_zero(bits))]
            .clear();
        bits &= bits - 1;
      }
      coarseMask_[w] = 0;
    }
    size_ = 0;
    currentMin_ = 0;
  }

  MQT_SCPD_QUEUE_INLINE void push(Entry entry, uint32_t priority) {
    // A slightly inconsistent heuristic can produce a priority just below
    // the current minimum. Clamp it, so that it is not lost behind the scan
    // position.
    if (priority < currentMin_) {
      priority = currentMin_;
    }
    if ((priority / FINE_SIZE) == (currentMin_ / FINE_SIZE)) {
      const uint32_t index = priority & FINE_MASK;
      stacks_[index].push(std::move(entry));
      fineMask_[index >> 6U] |= (uint64_t{1} << (index & 63U));
    } else {
      const uint32_t index = (priority / FINE_SIZE) & COARSE_MASK;
      coarse_[index].push(std::move(entry));
      coarseMask_[index >> 6U] |= (uint64_t{1} << (index & 63U));
    }
    ++size_;
  }

  /// The entry with the lowest priority. The queue must not be empty.
  MQT_SCPD_QUEUE_INLINE Entry pop() {
    Entry entry{};
    if (takeAtMinimum(entry)) {
      return entry;
    }
    return popAhead();
  }

  /// The entry the next pop returns, when the fine level holds it: the last
  /// entry of the lowest fine bucket that holds one. Nothing when the next
  /// pop moves a block in from the coarse level. Lets a search prefetch the
  /// data of the next state.
  [[nodiscard]] const Entry* peek() const {
    // The mask has the bit of a fine bucket set exactly while the bucket
    // holds an entry.
    const uint32_t index =
        nextSet(fineMask_.data(), FINE_WORDS, currentMin_ & FINE_MASK);
    if (index == NONE) {
      return nullptr;
    }
    const auto& stack = stacks_[index];
    if (!stack.empty()) {
      return &stack.top();
    }
    return &sorted_[rangeEnd_[index] - 1];
  }

  [[nodiscard]] bool empty() const { return size_ == 0; }
  [[nodiscard]] uint32_t size() const { return size_; }

private:
  static constexpr uint32_t NONE = std::numeric_limits<uint32_t>::max();

  /// Takes the last entry of the bucket of the current minimum into
  /// `entry`; false when the bucket holds none.
  MQT_SCPD_QUEUE_INLINE bool takeAtMinimum(Entry& entry) {
    const uint32_t index = currentMin_ & FINE_MASK;
    auto& stack = stacks_[index];
    if (!stack.empty()) {
      entry = stack.pop();
      if (stack.empty() && rangeEnd_[index] == rangeBegin_[index]) {
        fineMask_[index >> 6U] &= ~(uint64_t{1} << (index & 63U));
      }
      --size_;
      return true;
    }
    if (rangeEnd_[index] != rangeBegin_[index]) {
      entry = std::move(sorted_[--rangeEnd_[index]]);
      if (rangeEnd_[index] == rangeBegin_[index]) {
        fineMask_[index >> 6U] &= ~(uint64_t{1} << (index & 63U));
      }
      --size_;
      return true;
    }
    return false;
  }

  /// `pop` when the bucket of the current minimum is empty: the scan to the
  /// next bucket that holds an entry, and the refill from the coarse level.
  MQT_SCPD_QUEUE_OUTLINE Entry popAhead() {
    while (true) {
      const uint32_t index = currentMin_ & FINE_MASK;
      const uint32_t next = nextSet(fineMask_.data(), FINE_WORDS, index);
      if (next != NONE) {
        currentMin_ = (currentMin_ - index) + next;
      } else if (!refillFine()) {
        // Unreachable when size_ is kept exactly; never loop forever.
        if (size_ > 0) {
          --size_;
        }
        return Entry{};
      }
      Entry entry{};
      if (takeAtMinimum(entry)) {
        return entry;
      }
    }
  }

  /// The first set bit at or after from, or NONE.
  static uint32_t nextSet(const uint64_t* mask, const uint32_t words,
                          const uint32_t from) {
    uint32_t word = from >> 6U;
    uint64_t current = mask[word] & (~uint64_t{0} << (from & 63U));
    while (true) {
      if (current != 0) {
        return (word << 6U) | static_cast<uint32_t>(std::countr_zero(current));
      }
      if (++word >= words) {
        return NONE;
      }
      current = mask[word];
    }
  }

  /// Move the next non-empty coarse block into the fine level and set the
  /// scan position to its start. False when nothing is left. The fine level
  /// is empty here: a push lands at or above the scan position, and the scan
  /// moves on only past empty buckets.
  bool refillFine() {
    const uint32_t currentBlock = currentMin_ / FINE_SIZE;
    const uint32_t start = (currentBlock + 1) & COARSE_MASK;
    uint32_t index = nextSet(coarseMask_.data(), COARSE_WORDS, start);
    uint32_t block = 0;
    if (index != NONE) {
      block = currentBlock + 1 + (index - start);
    } else {
      index = nextSet(coarseMask_.data(), COARSE_WORDS, 0);
      if (index == NONE || index >= start) {
        return false;
      }
      block = currentBlock + 1 + (COARSE_SIZE - start) + index;
    }
    // A counting sort by priority, stable, so that the entries of one
    // priority keep the order in which they were pushed.
    auto& source = coarse_[index];
    if (sorted_.size() < source.size()) {
      sorted_.resize(source.size());
    }
    uint32_t low = FINE_SIZE;
    uint32_t high = 0;
    for (const auto& entry : source) {
      const uint32_t bucket = entry.fine() & FINE_MASK;
      ++tally_[bucket];
      low = std::min(low, bucket);
      high = std::max(high, bucket);
    }
    uint32_t at = 0;
    for (uint32_t bucket = low; bucket <= high; ++bucket) {
      const uint32_t count = tally_[bucket];
      tally_[bucket] = 0;
      rangeBegin_[bucket] = at;
      rangeEnd_[bucket] = at;
      if (count != 0) {
        fineMask_[bucket >> 6U] |= (uint64_t{1} << (bucket & 63U));
      }
      at += count;
    }
    for (auto& entry : source) {
      const uint32_t bucket = entry.fine() & FINE_MASK;
      sorted_[rangeEnd_[bucket]++] = std::move(entry);
    }
    source.clear();
    coarseMask_[index >> 6U] &= ~(uint64_t{1} << (index & 63U));
    currentMin_ = block * FINE_SIZE;
    return true;
  }

  /// The entries pushed into the fine block, one stack per priority.
  std::vector<Stack> stacks_;
  std::vector<Stack> coarse_;
  /// The entries of the coarse block that moved in last, sorted by priority;
  /// a fine bucket's range is [rangeBegin_, rangeEnd_).
  std::vector<Entry> sorted_;
  std::array<uint32_t, FINE_SIZE> rangeBegin_{};
  std::array<uint32_t, FINE_SIZE> rangeEnd_{};
  /// The counts of the counting sort; all zero between two moves.
  std::array<uint32_t, FINE_SIZE> tally_{};
  std::array<uint64_t, FINE_WORDS> fineMask_{};
  std::array<uint64_t, COARSE_WORDS> coarseMask_{};
  uint32_t currentMin_ = 0;
  uint32_t size_ = 0;
};

} // namespace mqt::scpd::routing

#undef MQT_SCPD_QUEUE_INLINE
#undef MQT_SCPD_QUEUE_OUTLINE
