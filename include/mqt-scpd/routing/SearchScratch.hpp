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

#include "mqt-scpd/routing/Heading.hpp"
#include "mqt-scpd/routing/mqt_scpd_routing_export.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace mqt::scpd::routing {

/// The per-thread scratch of the search: a record per state of a grid, a
/// state being a cell and a heading.
///
/// A record is four bytes: the cost of the state while it is open, and once
/// the search closes it the top bit (`CLOSED`) and, in place of the cost, the
/// move that reached it: the primitive and the heading it set out from. The
/// search reads no cost of a closed state, only that it is closed, so the
/// move needs no array of its own, and the close writes the record that the
/// pop of the state has just read. The predecessor is not stored: the parent
/// of a state is its cell minus the end offset of the move's primitive, at
/// the move's heading.
///
/// Whether a search has reached a state is one bit per state of the window
/// (`setWindow`), cleared when a search begins: a state the search has not
/// reached costs no read of its record, and no record is cleared between
/// searches.
///
/// This is the one large allocation of a router context, four bytes times
/// eight headings per cell, 291 MB on the router grid of the largest
/// benchmark. It belongs to the thread that searches with it and nothing
/// else is copied per thread; the grids a search reads are shared.
class MQT_SCPD_ROUTING_EXPORT SearchScratch {
public:
  /// The bit of a record that marks the state closed. A cost stays below
  /// it: a search prices a move in hundreds, so the costs of a way stay far
  /// below the bit.
  static constexpr uint32_t CLOSED = 0x80000000U;
  /// The bytes of a state's record: its cost, or once it is closed its
  /// move.
  static constexpr std::size_t BYTES_PER_STATE = sizeof(uint32_t);
  /// The bits of a move that hold the primitive; the heading follows them.
  static constexpr uint32_t MOVE_PRIMITIVE_BITS = 10;
  /// The bits of a move that hold the primitive, as a mask.
  static constexpr uint16_t MOVE_PRIMITIVE_MASK =
      (1U << MOVE_PRIMITIVE_BITS) - 1U;

  SearchScratch(uint32_t width, uint32_t height);

  [[nodiscard]] uint32_t width() const { return width_; }
  [[nodiscard]] uint32_t height() const { return height_; }

  /// The index of a state.
  [[nodiscard]] uint32_t index(const uint32_t x, const uint32_t y,
                               const Heading heading) const {
    return (((y - originY_) * stride_) + (x - originX_)) * NUM_HEADINGS +
           (heading & 7U);
  }
  /// Decodes the cell of a state index.
  [[nodiscard]] uint32_t cellX(const uint32_t index) const {
    return originX_ + ((index >> 3U) % stride_);
  }
  [[nodiscard]] uint32_t cellY(const uint32_t index) const {
    return originY_ + ((index >> 3U) / stride_);
  }
  /// Indexes the states of the next searches within the window of cells
  /// `originX .. originX + stride - 1` across and `originY .. originY + rows
  /// - 1` down, so that the records a search touches lie close together, and
  /// sizes the reached bits to the window's states. The costs and moves stay
  /// where they were written. A search over the window begins with
  /// `beginSearch`, and `reached`, `reach`, `close` and `setStart` take the
  /// indices of the window that is set.
  void setWindow(uint32_t originX, uint32_t originY, uint32_t stride,
                 uint32_t rows);

  /// Packs a move: a primitive of the heading it sets out from, and that
  /// heading.
  [[nodiscard]] static constexpr uint16_t
  packMove(const uint16_t primitive, const uint32_t parentHeading) {
    return static_cast<uint16_t>((primitive & MOVE_PRIMITIVE_MASK) |
                                 ((parentHeading & 7U) << MOVE_PRIMITIVE_BITS));
  }

  /// Whether the search in progress has reached a state of the window.
  [[nodiscard]] bool reached(const uint32_t index) const {
    return ((reached_[index >> 6U] >> (index & 63U)) & 1U) != 0U;
  }
  /// The cost of a state the search has reached, while it is open; once it
  /// is closed, `CLOSED` and its move.
  [[nodiscard]] uint32_t cost(const uint32_t index) const {
    return cost_[index];
  }
  /// Records that a move reaches a state of the window at a cost, which is
  /// below `CLOSED`.
  void reach(const uint32_t index, const uint32_t cost) {
    cost_[index] = cost;
    reached_[index >> 6U] |= uint64_t{1} << (index & 63U);
  }
  /// Closes a state the search has reached: its record keeps the move that
  /// reached it in place of its cost.
  void close(const uint32_t index, const uint16_t move) {
    cost_[index] = CLOSED | move;
  }
  /// The primitive of the move that reached a closed state.
  [[nodiscard]] uint16_t primitive(const uint32_t index) const {
    return static_cast<uint16_t>(cost_[index] & MOVE_PRIMITIVE_MASK);
  }
  /// The heading the move that reached a closed state set out from.
  [[nodiscard]] Heading parentHeading(const uint32_t index) const {
    return static_cast<Heading>((cost_[index] >> MOVE_PRIMITIVE_BITS) & 7U);
  }

  /// The number of states.
  [[nodiscard]] std::size_t size() const { return cost_.size(); }
  /// The costs, one per state, for a prefetch or a gather.
  [[nodiscard]] const uint32_t* costs() const { return cost_.data(); }
  /// The reached bits, one per state, 64 states a word, for a gather.
  [[nodiscard]] const uint64_t* reachedWords() const { return reached_.data(); }

  /// Starts a search: no state of the window is reached.
  void beginSearch();

  /// Sets the start state of a search: reached at cost zero, by no move.
  void setStart(uint32_t index);

private:
  uint32_t width_;
  uint32_t height_;
  uint32_t originX_ = 0;
  uint32_t originY_ = 0;
  uint32_t stride_;
  std::vector<uint32_t> cost_;
  std::vector<uint64_t> reached_;
};

} // namespace mqt::scpd::routing
