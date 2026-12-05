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
#include <memory>
#include <span>
#include <utility>
#include <vector>

namespace mqt::scpd::routing {

/**
 * @brief A priority queue over integer priorities whose push and pop take
 * constant time within the reach of its two levels of buckets.
 *
 * The queue serves as the open list of the search. It has two levels of
 * buckets. The fine level holds one aligned block of @p FINE_SIZE consecutive
 * priorities, one bucket per priority. The coarse level holds the next
 * @p COARSE_SIZE blocks above it, one bucket per block. A pop takes the last
 * entry of the lowest non-empty fine bucket. When the fine block is
 * exhausted, the next non-empty coarse block moves into the fine level. Each
 * level keeps a bitmask of its non-empty buckets, so the next bucket is found
 * by counting trailing zeros instead of by a scan.
 *
 * An entry whose block lies beyond the coarse level waits in an overflow
 * store, a heap ordered by block and then by the order of the pushes. A push
 * into the store takes time logarithmic in the size of the store. A move of
 * the fine level to the next block copies the entries of that block, so a pop
 * takes constant time amortized over the entries of a block. When
 * the fine level moves on to a later block, the waiting entries that the
 * coarse level now reaches move into it, in the order they were pushed. So
 * the queue takes any priority at or above the scan position (see below). The
 * queue keeps the lowest waiting block, so a push or a move of the fine level
 * that does not touch the store costs one comparison more.
 *
 * A bucket is a stack of chunks of @c CHUNK_ENTRIES entries each, drawn from
 * one pool that the queue owns. A chunk that a pop or a clear() empties goes
 * back to the pool, so the memory of the queue is the most chunks it held at
 * any one time, whichever buckets the entries fell into. The queue never asks
 * for memory it already had. Entries do move: a block that moves from the
 * coarse level into the fine level copies its entries into fine buckets, and
 * the overflow store reorders its entries and moves them when it grows. A
 * pointer to an entry is therefore valid only until the queue changes.
 *
 * A queue cannot be copied. A move hands the chunks to the new queue and
 * leaves the old queue empty and without chunks, ready for use.
 *
 * Each fine bucket holds exactly one priority. The queue keeps a scan
 * position: the priority the next pop starts from. The scan position never
 * decreases until clear() resets it. A push whose priority lies below the
 * scan position files the entry in the bucket at the scan position, so that
 * the entry is not lost behind it. The entry keeps its own priority, so a pop
 * can return a lower priority than the pop before it. A bucket pops its
 * entries last in, first out, so among the entries at the scan position, the
 * entry pushed last comes out first, whether its priority was raised or not.
 * While no push goes below the scan position, the pops come out in ascending
 * order of priority. A search whose estimate is consistent never pushes below
 * the scan position, because no move lowers the priority of a state below
 * that of the state it leaves. An estimate that is not consistent can.
 *
 * @tparam Entry The entry type. It is default-constructible and carries its
 * own priority in an unsigned member named @c f.
 * @tparam FINE_SIZE The number of priorities in one block, a power of two and
 * at least 64.
 * @tparam COARSE_SIZE The number of buckets of the coarse level, a power of
 * two and at least 64.
 */
template <typename Entry, uint32_t FINE_SIZE = 1024,
          uint32_t COARSE_SIZE = 1024>
class BucketQueue {
  using Priority = decltype(Entry::f);
  static_assert((FINE_SIZE & (FINE_SIZE - 1)) == 0,
                "the fine size is a power of two");
  static_assert((COARSE_SIZE & (COARSE_SIZE - 1)) == 0,
                "the coarse size is a power of two");
  static_assert(FINE_SIZE >= 64 && COARSE_SIZE >= 64, "at least one mask word");

  /**
   * @brief The mask that maps a priority to its bucket in the fine level.
   */
  static constexpr uint32_t FINE_MASK = FINE_SIZE - 1;
  /**
   * @brief The mask that maps a block to its bucket in the coarse level.
   */
  static constexpr uint32_t COARSE_MASK = COARSE_SIZE - 1;
  /**
   * @brief The number of 64-bit words of the fine bitmask.
   */
  static constexpr uint32_t FINE_WORDS = FINE_SIZE / 64;
  /**
   * @brief The number of 64-bit words of the coarse bitmask.
   */
  static constexpr uint32_t COARSE_WORDS = COARSE_SIZE / 64;

public:
  /**
   * @brief The number of entries of one chunk.
   */
  static constexpr uint32_t CHUNK_ENTRIES = 256;

  /**
   * @brief Creates an empty queue that holds no chunk yet.
   */
  BucketQueue() = default;

  BucketQueue(const BucketQueue&) = delete;
  BucketQueue& operator=(const BucketQueue&) = delete;

  /**
   * @brief Takes the entries and the chunks of another queue.
   * @param other The queue to move from.
   * @post @p other is empty and holds no chunk.
   */
  BucketQueue(BucketQueue&& other) noexcept { *this = std::move(other); }

  /**
   * @brief Releases the chunks of this queue and takes the entries and the
   * chunks of another queue.
   * @param other The queue to move from.
   * @return This queue.
   * @post @p other is empty and holds no chunk, unless it is this queue.
   */
  BucketQueue& operator=(BucketQueue&& other) noexcept {
    if (this != &other) {
      // The chunks live on the heap, so the bucket tops and the pool keep
      // pointing at them when the list of owners moves.
      fine = other.fine;
      coarse = other.coarse;
      chunks = std::move(other.chunks);
      pool = other.pool;
      stackScratch = std::move(other.stackScratch);
      overflow = std::move(other.overflow);
      overflowMinBlock = other.overflowMinBlock;
      overflowPushes = other.overflowPushes;
      fineMask = other.fineMask;
      coarseMask = other.coarseMask;
      currentMin = other.currentMin;
      entryCount = other.entryCount;
      other.forget();
    }
    return *this;
  }

  ~BucketQueue() = default;

  /**
   * @brief Removes every entry.
   * @post The queue is empty and the scan position is zero. Every chunk is back
   * in the pool, so heldEntries() does not change.
   */
  void clear() {
    clearLevel(fine, fineMask);
    clearLevel(coarse, coarseMask);
    overflow.clear();
    overflowMinBlock = NO_BLOCK;
    overflowPushes = 0;
    entryCount = 0;
    currentMin = 0;
  }

  /**
   * @brief Counts the entries the queue has memory for.
   * @return The entries of every chunk the queue owns, in use or in the pool.
   * The overflow store is not counted.
   */
  [[nodiscard]] std::size_t heldEntries() const {
    return chunks.size() * std::size_t{CHUNK_ENTRIES};
  }

  /**
   * @brief Counts the bytes the queue holds outside its own object.
   * @return The bytes of every chunk the queue owns, of the lists that track
   * the chunks, and of the overflow store, each list by its capacity.
   */
  [[nodiscard]] std::size_t heldBytes() const {
    return (chunks.size() * sizeof(Chunk)) +
           (chunks.capacity() * sizeof(std::unique_ptr<Chunk>)) +
           (stackScratch.capacity() * sizeof(const Chunk*)) +
           (overflow.capacity() * sizeof(Waiting));
  }

  /**
   * @brief Adds an entry.
   *
   * The priority of the entry is its member @c f. A priority below the scan
   * position is raised to the scan position, so that the entry is not lost
   * behind it. The entry keeps its member @c f. Among the entries at the scan
   * position, it pops before every entry pushed earlier.
   *
   * @param entry The entry to add.
   */
  void push(Entry entry) {
    // An estimate that is not consistent can give an entry a priority below
    // the scan position. Raise it, so that the entry is not lost behind the
    // scan position.
    const Priority priority = std::max(entry.f, currentMin);
    const Priority block = priority / FINE_SIZE;
    const Priority currentBlock = currentMin / FINE_SIZE;
    if (block == currentBlock) {
      pushFine(std::move(entry), priority);
    } else if (block - currentBlock <= COARSE_SIZE) {
      pushCoarse(std::move(entry), block);
    } else {
      overflow.push_back({.block = block,
                          .order = overflowPushes++,
                          .entry = std::move(entry)});
      std::ranges::push_heap(overflow, laterInOverflow);
      overflowMinBlock = std::min(overflowMinBlock, block);
    }
    ++entryCount;
  }

  /**
   * @brief Removes the entry with the lowest priority.
   *
   * An entry whose priority push() raised counts at the raised priority.
   * Among the entries of the lowest priority, the pop takes the one added
   * last to their bucket.
   *
   * @pre The queue is not empty.
   * @return The removed entry. A pop from an empty queue returns a
   * default-constructed entry.
   */
  Entry pop() {
    while (true) {
      const uint32_t index = currentMin & FINE_MASK;
      if (fine[index].top != nullptr) {
        Entry entry = popFrom(fine[index]);
        if (fine[index].top == nullptr) {
          fineMask[index >> 6U] &= ~(uint64_t{1} << (index & 63U));
        }
        --entryCount;
        if (entry.f > currentMin) {
          currentMin = entry.f;
        }
        return entry;
      }
      const uint32_t next = nextSet(fineMask, index);
      if (next != NONE) {
        currentMin = (currentMin - index) + next;
        continue;
      }
      if (!refillFine()) {
        // Unreachable when entryCount is kept exactly; never loop forever.
        if (entryCount > 0) {
          --entryCount;
        }
        return Entry{};
      }
    }
  }

  /**
   * @brief Looks at the entry the next pop returns, without removing it.
   *
   * The entry is visible only when it lies in the fine bucket at the scan
   * position. A search can use the result to prefetch the data of the next
   * node.
   *
   * @return The entry, or @c nullptr when the fine bucket at the scan position
   * is empty. The pointer is valid until the queue changes.
   */
  [[nodiscard]] const Entry* peek() const {
    const Bucket& bucket = fine[currentMin & FINE_MASK];
    return bucket.top == nullptr ? nullptr
                                 : &bucket.top->entries[bucket.count - 1];
  }

  /**
   * @brief Reports whether the queue holds no entry.
   * @return @c true when the queue is empty.
   */
  [[nodiscard]] bool empty() const { return entryCount == 0; }
  /**
   * @brief Counts the entries in the queue.
   * @return The number of entries.
   */
  [[nodiscard]] uint32_t size() const { return entryCount; }

private:
  /**
   * @brief The result of nextSet() when no bit is set.
   */
  static constexpr uint32_t NONE = std::numeric_limits<uint32_t>::max();
  /**
   * @brief The lowest waiting block when the overflow store is empty.
   */
  static constexpr Priority NO_BLOCK = std::numeric_limits<Priority>::max();

  /**
   * @brief Finds the first set bit of a bitmask at or after a position.
   * @param mask The words of the bitmask.
   * @param from The position the search starts at.
   * @pre @p from is below 64 times the number of words of @p mask.
   * @return The position of the first set bit at or after @p from, or @c NONE
   * when there is none.
   */
  static uint32_t nextSet(const std::span<const uint64_t> mask,
                          const uint32_t from) {
    uint32_t word = from >> 6U;
    uint64_t current = mask[word] & (~uint64_t{0} << (from & 63U));
    while (true) {
      if (current != 0) {
        return (word << 6U) | static_cast<uint32_t>(std::countr_zero(current));
      }
      if (++word >= mask.size()) {
        return NONE;
      }
      current = mask[word];
    }
  }

  /**
   * @brief Forgets every entry and every chunk, as a moved-from queue.
   * @post The queue is empty, holds no chunk and has the scan position zero.
   */
  void forget() noexcept {
    fine = {};
    coarse = {};
    chunks.clear();
    pool = nullptr;
    stackScratch.clear();
    overflow.clear();
    overflowMinBlock = NO_BLOCK;
    overflowPushes = 0;
    fineMask = {};
    coarseMask = {};
    currentMin = 0;
    entryCount = 0;
  }

  /**
   * @brief A block of entries of one bucket.
   */
  struct Chunk {
    /// The entries, the oldest first.
    std::array<Entry, CHUNK_ENTRIES> entries{};
    /// The chunk below this one in its bucket, or the next chunk of the pool.
    Chunk* below = nullptr;
  };

  /**
   * @brief A bucket: a stack of chunks.
   */
  struct Bucket {
    /// The chunk the next entry goes into, or @c nullptr when the bucket is
    /// empty.
    Chunk* top = nullptr;
    /// The number of entries in @c top. Every chunk below it is full.
    uint32_t count = 0;
  };

  /**
   * @brief Takes a chunk from the pool, or makes one when the pool is empty.
   * @return A chunk that no bucket uses.
   */
  Chunk* takeChunk() {
    if (pool != nullptr) {
      Chunk* chunk = pool;
      pool = chunk->below;
      return chunk;
    }
    chunks.push_back(std::make_unique<Chunk>());
    return chunks.back().get();
  }

  /**
   * @brief Returns a chunk to the pool.
   * @param chunk The chunk, which no bucket uses any more.
   */
  void giveBack(Chunk* chunk) {
    chunk->below = pool;
    pool = chunk;
  }

  /**
   * @brief An entry that waits for the coarse level to reach its block.
   */
  struct Waiting {
    /// The block of the priority of the entry.
    Priority block = 0;
    /// The number of entries the store took before this one. The entries of
    /// one block that skip the store come later, because the coarse level
    /// reaches the block only once its waiting entries have left.
    uint64_t order = 0;
    /// The entry.
    Entry entry{};
  };

  /**
   * @brief Orders the overflow store as a heap whose top is the earliest
   * push of the lowest block.
   * @param a An entry of the store.
   * @param b Another entry of the store.
   * @return @c true when @p a leaves the store after @p b.
   */
  static bool laterInOverflow(const Waiting& a, const Waiting& b) {
    return a.block != b.block ? a.block > b.block : a.order > b.order;
  }

  /**
   * @brief Adds an entry to the fine level.
   * @param entry The entry.
   * @param priority The priority of @p entry, in the current block.
   */
  void pushFine(Entry&& entry, const Priority priority) {
    const uint32_t index = priority & FINE_MASK;
    pushOnto(fine[index], std::move(entry));
    fineMask[index >> 6U] |= (uint64_t{1} << (index & 63U));
  }

  /**
   * @brief Adds an entry to the coarse level.
   * @param entry The entry.
   * @param block The block of the priority of @p entry, after the current
   * block and at most @p COARSE_SIZE blocks after it.
   */
  void pushCoarse(Entry&& entry, const Priority block) {
    const uint32_t index = block & COARSE_MASK;
    pushOnto(coarse[index], std::move(entry));
    coarseMask[index >> 6U] |= (uint64_t{1} << (index & 63U));
  }

  /**
   * @brief Moves the waiting entries that the coarse level reaches out of
   * the overflow store.
   *
   * An entry of the current block goes to the fine level, a later one to the
   * coarse level. The entries of one block move in the order they were
   * pushed.
   */
  void admitWaiting() {
    const Priority currentBlock = currentMin / FINE_SIZE;
    while (!overflow.empty() &&
           overflow.front().block - currentBlock <= COARSE_SIZE) {
      std::ranges::pop_heap(overflow, laterInOverflow);
      Waiting& waiting = overflow.back();
      if (waiting.block == currentBlock) {
        const Priority priority = waiting.entry.f;
        pushFine(std::move(waiting.entry), priority);
      } else {
        pushCoarse(std::move(waiting.entry), waiting.block);
      }
      overflow.pop_back();
    }
    overflowMinBlock = overflow.empty() ? NO_BLOCK : overflow.front().block;
  }

  /**
   * @brief Pushes an entry onto a bucket.
   * @param bucket The bucket.
   * @param entry The entry.
   */
  void pushOnto(Bucket& bucket, Entry&& entry) {
    if (bucket.top == nullptr || bucket.count == CHUNK_ENTRIES) {
      Chunk* chunk = takeChunk();
      chunk->below = bucket.top;
      bucket.top = chunk;
      bucket.count = 0;
    }
    bucket.top->entries[bucket.count++] = std::move(entry);
  }

  /**
   * @brief Pops the entry pushed last onto a bucket.
   * @param bucket The bucket.
   * @pre @p bucket is not empty.
   * @return The entry.
   */
  Entry popFrom(Bucket& bucket) {
    Entry entry = std::move(bucket.top->entries[--bucket.count]);
    if (bucket.count == 0) {
      Chunk* emptied = bucket.top;
      bucket.top = emptied->below;
      bucket.count = bucket.top == nullptr ? 0 : CHUNK_ENTRIES;
      giveBack(emptied);
    }
    return entry;
  }

  /**
   * @brief Returns every chunk of a bucket to the pool.
   * @param bucket The bucket.
   * @post @p bucket is empty.
   */
  void release(Bucket& bucket) {
    while (bucket.top != nullptr) {
      Chunk* chunk = bucket.top;
      bucket.top = chunk->below;
      giveBack(chunk);
    }
    bucket.count = 0;
  }

  /**
   * @brief Empties the non-empty buckets of one level and clears its bitmask.
   *
   * The function visits only the buckets that the bitmask marks.
   *
   * @tparam Level The array type of the level.
   * @tparam Mask The array type of the bitmask.
   * @param level The buckets of the level.
   * @param mask The bitmask of the non-empty buckets of @p level.
   * @pre @p mask marks every non-empty bucket of @p level.
   * @post Every bucket of @p level is empty, its chunks are back in the pool,
   * and every word of @p mask is zero.
   */
  template <typename Level, typename Mask>
  void clearLevel(Level& level, Mask& mask) {
    for (std::size_t w = 0; w < mask.size(); ++w) {
      uint64_t bits = mask[w];
      while (bits != 0) {
        release(
            level[(w << 6U) | static_cast<uint32_t>(std::countr_zero(bits))]);
        bits &= bits - 1;
      }
      mask[w] = 0;
    }
  }

  /**
   * @brief Moves the next non-empty block into the fine level.
   *
   * The search for the block starts after the current block and wraps around
   * the coarse level once. Without a block in the coarse level, the lowest
   * block of the overflow store moves. Either way, the waiting entries that
   * the coarse level then reaches leave the overflow store.
   *
   * @return @c true when a block moved, @c false when the queue is empty.
   * @post After a move, the scan position is the first priority of the moved
   * block.
   */
  bool refillFine() {
    const Priority currentBlock = currentMin / FINE_SIZE;
    const uint32_t start = (currentBlock + 1) & COARSE_MASK;
    uint32_t index = nextSet(coarseMask, start);
    Priority block = 0;
    if (index != NONE) {
      block = currentBlock + 1 + (index - start);
    } else {
      index = nextSet(coarseMask, 0);
      if (index == NONE || index >= start) {
        if (overflow.empty()) {
          return false;
        }
        currentMin = overflowMinBlock * FINE_SIZE;
        admitWaiting();
        return true;
      }
      block = currentBlock + 1 + (COARSE_SIZE - start) + index;
    }
    // The entries move in the order they were pushed, so each fine bucket
    // stacks them as if they had been pushed onto it directly.
    Bucket& source = coarse[index];
    stackScratch.clear();
    for (const Chunk* chunk = source.top; chunk != nullptr;
         chunk = chunk->below) {
      stackScratch.push_back(chunk);
    }
    for (auto chunk = stackScratch.rbegin(); chunk != stackScratch.rend();
         ++chunk) {
      const uint32_t filled =
          (*chunk == source.top) ? source.count : CHUNK_ENTRIES;
      for (uint32_t i = 0; i < filled; ++i) {
        const Entry& entry = (*chunk)->entries[i];
        const uint32_t bucket = entry.f & FINE_MASK;
        pushOnto(fine[bucket], Entry{entry});
        fineMask[bucket >> 6U] |= (uint64_t{1} << (bucket & 63U));
      }
    }
    release(source);
    coarseMask[index >> 6U] &= ~(uint64_t{1} << (index & 63U));
    currentMin = block * FINE_SIZE;
    if (overflowMinBlock - block <= COARSE_SIZE) {
      admitWaiting();
    }
    return true;
  }

  /// The fine level: one bucket per priority of the current block.
  std::array<Bucket, FINE_SIZE> fine{};
  /// The coarse level: one bucket per block, indexed by the block number
  /// modulo @p COARSE_SIZE.
  std::array<Bucket, COARSE_SIZE> coarse{};
  /// Every chunk the queue owns.
  std::vector<std::unique_ptr<Chunk>> chunks;
  /// The chunks no bucket uses, linked through @c Chunk::below.
  Chunk* pool = nullptr;
  /// The chunks of one coarse bucket, top first, while it moves.
  std::vector<const Chunk*> stackScratch;
  /// The entries beyond the coarse level, as a heap under laterInOverflow().
  std::vector<Waiting> overflow;
  /// The lowest block of the overflow store, or NO_BLOCK when it is empty.
  Priority overflowMinBlock = NO_BLOCK;
  /// The number of entries the overflow store took since the last clear().
  uint64_t overflowPushes = 0;
  /// One bit per fine bucket, set when the bucket is not empty.
  std::array<uint64_t, FINE_WORDS> fineMask{};
  /// One bit per coarse bucket, set when the bucket is not empty.
  std::array<uint64_t, COARSE_WORDS> coarseMask{};
  /// The scan position.
  Priority currentMin = 0;
  /// The number of entries in the queue.
  uint32_t entryCount = 0;
};

} // namespace mqt::scpd::routing
