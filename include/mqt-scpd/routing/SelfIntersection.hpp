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

#include "mqt-scpd/routing/Path.hpp"
#include "mqt-scpd/routing/mqt_scpd_routing_export.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace mqt::scpd::routing {

// Whether a routed path crosses or touches itself.
//
// The search runs over (cell, heading) states, so the same cell at two
// headings is two states and a route may return to a cell it already
// occupied. In copper that is a short, and no clearance rule sees it, because
// a clearance rule compares two different wires. The router refuses such a
// path, and the design-rule check reports one; both call the functions here,
// so the two cannot drift apart.
//
// Two shapes are found. A revisit is the same cell twice. A diagonal crossing
// is two diagonal steps that cross inside one 2 by 2 block while all four
// cells stay distinct: each diagonal step is keyed on its block and its
// orientation, and both orientations in one block always meet at the center.
//
// The router emits a state sequence, so every heading change re-emits the
// cell it turns on: an A-B-A micro backtrack, hundreds per layout. They are
// suppressed by a window, never by collapsing spurs off a stack. A stack
// collapse pops any A-B-A and so unwinds a long exact retrace one cell at a
// time, removing the defect it is meant to find. A revisit is ignored only
// when the two visits are at most PATH_LOOP_SPUR_WINDOW steps apart; no real
// loop is that short, because the bend radius is five cells.

/// The window of the spur suppression, in steps.
inline constexpr std::size_t PATH_LOOP_SPUR_WINDOW = 4;

enum class PathLoopKind : uint8_t {
  /// The same grid cell is occupied twice.
  Revisit,
  /// Two diagonal steps cross inside one 2 by 2 block.
  DiagonalCross,
};

struct PathLoopHit {
  PathLoopKind kind = PathLoopKind::Revisit;
  /// Where the path meets itself, in router grid cells.
  uint32_t x = 0;
  uint32_t y = 0;
  /// The step of the earlier visit.
  std::size_t firstIndex = 0;
  /// The step of the revisit or crossing.
  std::size_t secondIndex = 0;
};

/// A map from a 64-bit key to a value that empties in constant time.
///
/// Every slot carries the stamp of the clear it was written after, and a slot
/// with an older stamp reads as empty, so a clear bumps the stamp and frees
/// nothing. The detector clears its maps for every path and after every hit,
/// and a hash map that destroys its nodes on every clear made that the cost
/// of a check. Open addressing with linear probing; the table grows when it
/// is half full and never shrinks.
template <typename Value> class StampedMap {
public:
  /// Room for `count` keys without growing. Live entries are kept.
  void reserve(const std::size_t count) {
    std::size_t capacity = 16;
    while (capacity < 2 * count) {
      capacity *= 2;
    }
    if (capacity > slots_.size()) {
      rehash(capacity);
    }
  }

  /// Empties the map in constant time.
  void clear() {
    ++stamp_;
    if (stamp_ == 0) {
      // The stamp wrapped: no slot may read as live by chance.
      for (auto& slot : slots_) {
        slot.stamp = 0;
      }
      stamp_ = 1;
    }
    size_ = 0;
  }

  [[nodiscard]] std::size_t size() const { return size_; }

  /// The value under a key, or nothing.
  [[nodiscard]] Value* find(const uint64_t key) {
    if (slots_.empty()) {
      return nullptr;
    }
    for (auto at = home(key);; at = (at + 1) & (slots_.size() - 1)) {
      auto& slot = slots_[at];
      if (slot.stamp != stamp_) {
        return nullptr;
      }
      if (slot.key == key) {
        return &slot.value;
      }
    }
  }

  /// Puts a value under a key that is not in the map, and returns it.
  Value& emplace(const uint64_t key, Value value) {
    if (2 * (size_ + 1) > slots_.size()) {
      rehash(slots_.empty() ? 16 : 2 * slots_.size());
    }
    auto at = home(key);
    while (slots_[at].stamp == stamp_) {
      at = (at + 1) & (slots_.size() - 1);
    }
    auto& slot = slots_[at];
    slot.key = key;
    slot.stamp = stamp_;
    slot.value = std::move(value);
    ++size_;
    return slot.value;
  }

private:
  struct Slot {
    uint64_t key = 0;
    uint32_t stamp = 0;
    Value value{};
  };

  [[nodiscard]] std::size_t home(const uint64_t key) const {
    // Fibonacci hashing: the top bits of the product spread the keys.
    return static_cast<std::size_t>((key * 0x9E3779B97F4A7C15ULL) >> shift_);
  }

  /// Moves the live entries into a table of `capacity` slots, a power of two.
  void rehash(const std::size_t capacity) {
    std::vector<Slot> old;
    old.swap(slots_);
    slots_.assign(capacity, Slot{});
    shift_ = 64;
    for (std::size_t bits = capacity; bits > 1; bits /= 2) {
      --shift_;
    }
    const auto live = stamp_;
    stamp_ = 1;
    size_ = 0;
    for (auto& slot : old) {
      if (slot.stamp == live) {
        emplace(slot.key, std::move(slot.value));
      }
    }
  }

  std::vector<Slot> slots_;
  uint32_t stamp_ = 1;
  unsigned shift_ = 64;
  std::size_t size_ = 0;
};

/// The working set of the detector, reused across calls so that a caller in a
/// hot loop allocates nothing.
struct MQT_SCPD_ROUTING_EXPORT PathLoopScratch {
  /// The rasterized cells of the last path checked.
  std::vector<int32_t> xs;
  std::vector<int32_t> ys;
  /// What the spur window swallowed on the last call. As long as the largest
  /// spur stays at the artifact's two steps, nothing near the window was
  /// suppressed.
  uint32_t spurRevisitsIgnored = 0;
  std::size_t maxSpurDistance = 0;

  struct DiagonalVisit {
    uint8_t mask = 0;
    std::size_t at[2] = {0, 0};
  };
  /// The step each cell was last seen on, and the diagonal steps seen in
  /// each 2 by 2 block, since the scan last restarted.
  StampedMap<std::size_t> seenCell;
  StampedMap<DiagonalVisit> seenDiagonal;
};

/// Rasterize a path onto the router grid with the same walk the obstacle
/// marking uses, so that the cells examined are the ones the corridors were
/// stamped from. Consecutive cells differ by at most one along each axis;
/// cells outside the grid are dropped.
MQT_SCPD_ROUTING_EXPORT void rasterizePathCells(const Path& path,
                                                uint32_t width, uint32_t height,
                                                std::vector<int32_t>& xs,
                                                std::vector<int32_t>& ys);

/// Scan the rasterized cells of the scratch for self-intersections.
///
/// After a hit the detector restarts from the current cell, so a stretch
/// where a path runs back along itself for two hundred cells counts as the
/// one crossing it is. Hits are appended, never cleared. With stopAtFirst the
/// scan returns at the first hit.
///
/// @returns The number of self-intersection events.
MQT_SCPD_ROUTING_EXPORT uint32_t scanCellsForSelfIntersection(
    PathLoopScratch& scratch, std::vector<PathLoopHit>* hits, bool stopAtFirst);

/// Rasterize a path and return every self-intersection event in it. The
/// scratch keeps the rasterized cells, so a caller that reports context
/// around a hit does not rasterize twice.
MQT_SCPD_ROUTING_EXPORT uint32_t findPathSelfIntersections(
    const Path& path, uint32_t width, uint32_t height, PathLoopScratch& scratch,
    std::vector<PathLoopHit>* hits);

/// Whether a path crosses or touches itself. Stops at the first hit, which
/// is written to first when given.
MQT_SCPD_ROUTING_EXPORT bool pathSelfIntersects(const Path& path,
                                                uint32_t width, uint32_t height,
                                                PathLoopScratch& scratch,
                                                PathLoopHit* first = nullptr);

/// Whether two paths cross: they share a cell, or a diagonal step of one and
/// a diagonal step of the other cross inside one 2 by 2 block.
///
/// The second shape shares no cell: a step from (x, y) to (x + 1, y + 1) and
/// one from (x + 1, y) to (x, y + 1) pass through each other without ever
/// standing on the same cell. Only the points of the paths count, not the
/// cells a longer step sweeps, and a diagonal step moves one cell along each
/// axis. Both shapes lie in the box that the boxes of the two paths share, so
/// two paths whose boxes do not overlap are clear without a cell compared.
[[nodiscard]] MQT_SCPD_ROUTING_EXPORT bool
pathsCross(std::span<const PathPoint> one, std::span<const PathPoint> two);

} // namespace mqt::scpd::routing
