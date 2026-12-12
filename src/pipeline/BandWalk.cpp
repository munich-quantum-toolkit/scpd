/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/pipeline/BandWalk.hpp"

#include "mqt-scpd/grid/BitGrid.hpp"
#include "mqt-scpd/routing/Path.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>

namespace mqt::scpd::pipeline {

namespace {

/// A cell of the byte map: free, entered by the walk, or closed.
constexpr std::uint8_t FREE = 0;
constexpr std::uint8_t ENTERED = 1;
constexpr std::uint8_t CLOSED = 2;

/// The eight bits of a byte as eight bytes of 0 or 1, bit `k` as byte `k`.
[[nodiscard]] std::uint64_t bytesOfBits(const std::uint8_t bits) {
  const auto copies = static_cast<std::uint64_t>(bits) * 0x0101010101010101ULL;
  return (((copies & 0x8040201008040201ULL) + 0x7F7F7F7F7F7F7F7FULL) >> 7U) &
         0x0101010101010101ULL;
}

/// The lowest bit of each of eight bytes as eight bits, byte `k` as bit `k`.
[[nodiscard]] std::uint8_t bitsOfBytes(const std::uint64_t bytes) {
  return static_cast<std::uint8_t>(
      ((bytes & 0x0101010101010101ULL) * 0x0102040810204080ULL) >> 56U);
}

} // namespace

BandWalk::Box BandWalk::open(const grid::BitGrid& blocked,
                             const grid::BitGrid* bodies, const Box& box,
                             const routing::Path& way,
                             const std::uint32_t reach, const bool depths,
                             grid::BitGrid& corridor) {
  if (box.empty()) {
    return {};
  }
  readChunks(blocked, bodies, box);
  // The depths a walk now leaves at zero are zero only if the last walk
  // left them so.
  const bool same = walked_ && box == box_ && blocked.width() == gridWidth_ &&
                    reach == walkedReach_ && (!depths || walkedDepths_) &&
                    way == walkedWay_ && chunks_ == walkedChunks_;
  if (!same) {
    gridWidth_ = blocked.width();
    box_ = box;
    walk(way, reach, depths);
    walkedChunks_.swap(chunks_);
    walkedWay_ = way;
    walkedReach_ = reach;
    walkedDepths_ = depths;
    walked_ = true;
  }
  return openEntered(corridor);
}

std::optional<std::uint32_t>
BandWalk::depthAt(const routing::PathPoint& at) const {
  const auto x = static_cast<std::int64_t>(at.x);
  const auto y = static_cast<std::int64_t>(at.y);
  if (!walked_ || x < box_.minX || x > box_.maxX || y < box_.minY ||
      y > box_.maxY) {
    return std::nullopt;
  }
  return depths_[(static_cast<std::size_t>(y - box_.minY + 1) * stride_) +
                 static_cast<std::size_t>(x - box_.minX + 1)];
}

void BandWalk::readChunks(const grid::BitGrid& blocked,
                          const grid::BitGrid* bodies, const Box& box) {
  const auto width = static_cast<std::int64_t>(blocked.width());
  const auto columns = box.maxX - box.minX + 1;
  chunks_.clear();
  for (std::int64_t y = box.minY; y <= box.maxY; ++y) {
    auto cell = static_cast<std::size_t>((y * width) + box.minX);
    for (std::int64_t x = 0; x < columns; x += 64, cell += 64) {
      auto closed = blocked.bitsAt(cell);
      if (bodies != nullptr) {
        closed |= bodies->bitsAt(cell);
      }
      if (columns - x < 64) {
        closed &= (std::uint64_t{1} << (columns - x)) - 1U;
      }
      chunks_.push_back(closed);
    }
  }
}

void BandWalk::walk(const routing::Path& way, const std::uint32_t reach,
                    const bool depths) {
  const auto columns = box_.maxX - box_.minX + 1;
  const auto rows = box_.maxY - box_.minY + 1;
  stride_ = static_cast<std::size_t>(columns + 2);
  const auto size = stride_ * static_cast<std::size_t>(rows + 2);
  cells_.assign(size, CLOSED);
  depths_.resize(size);
  if (depths) {
    std::ranges::fill(depths_, std::uint16_t{0});
  }
  // Every cell enters the queue at most once.
  if (queue_.size() < size) {
    queue_.resize(size);
  }
  std::uint8_t* const cells = cells_.data();
  std::uint16_t* const steps = depths_.data();
  std::uint32_t* const queue = queue_.data();
  std::size_t chunk = 0;
  for (std::int64_t y = 0; y < rows; ++y) {
    auto* const row = cells + ((static_cast<std::size_t>(y) + 1) * stride_) + 1;
    for (std::int64_t x = 0; x < columns; x += 64) {
      const auto closed = chunks_[chunk++];
      std::array<std::uint8_t, 64> bytes{};
      for (std::size_t k = 0; k < 8; ++k) {
        const auto eight =
            bytesOfBits(static_cast<std::uint8_t>(closed >> (8 * k))) << 1U;
        std::memcpy(bytes.data() + (8 * k), &eight, 8);
      }
      std::memcpy(
          row + x, bytes.data(),
          static_cast<std::size_t>(std::min<std::int64_t>(64, columns - x)));
    }
  }

  // The steps onto the eight neighbours, (-1, -1) first and (1, 1) last, so
  // that step `k` and step `7 - k` are opposite; and, for a cell entered by
  // the neighbour at step `came`, the steps still to offer, as a bit per
  // step. A cell entered first, with no such neighbour, is offered all
  // eight.
  const auto across = static_cast<std::ptrdiff_t>(stride_);
  const std::array<std::ptrdiff_t, 8> offsets{
      -across - 1, -across, -across + 1, -1, 1, across - 1, across, across + 1};
  constexpr std::array<std::uint8_t, 9> OFFERED{0xF4, 0xF8, 0xE9, 0xD6, 0x6B,
                                                0x97, 0x1F, 0x2F, 0xFF};
  std::size_t tail = 0;
  for (const auto& point : way) {
    if (point.x < box_.minX || point.x > box_.maxX || point.y < box_.minY ||
        point.y > box_.maxY) {
      continue;
    }
    const auto cell =
        (static_cast<std::size_t>(point.y - box_.minY + 1) * stride_) +
        static_cast<std::size_t>(point.x - box_.minX + 1);
    if (cells[cell] == FREE) {
      cells[cell] = ENTERED;
      steps[cell] = 0;
      queue[tail++] = (static_cast<std::uint32_t>(cell) << 4U) | 8U;
    }
  }
  std::size_t head = 0;
  levelEnds_.assign(static_cast<std::size_t>(reach) + 1, 0);
  levelEnds_[0] = static_cast<std::uint32_t>(tail);
  for (std::uint32_t depth = 0; depth < reach && head < tail; ++depth) {
    const auto level = tail;
    const auto next =
        static_cast<std::uint16_t>(std::min<std::uint32_t>(depth + 1, 65535U));
    for (; head < level; ++head) {
      const auto entry = queue[head];
      const auto cell = static_cast<std::ptrdiff_t>(entry >> 4U);
      for (std::uint32_t offered = OFFERED[entry & 15U]; offered != 0;
           offered &= offered - 1U) {
        const auto k = static_cast<std::uint32_t>(std::countr_zero(offered));
        const auto neighbour = static_cast<std::size_t>(cell + offsets[k]);
        if (cells[neighbour] == FREE) {
          cells[neighbour] = ENTERED;
          steps[neighbour] = next;
          queue[tail++] =
              (static_cast<std::uint32_t>(neighbour) << 4U) | (7U - k);
        }
      }
    }
    levelEnds_[depth + 1] = static_cast<std::uint32_t>(tail);
  }
  entered_ = tail;
  // A walk that ran out of cells before its reach: the levels it never
  // reached end where it ended.
  for (std::size_t d = 1; d < levelEnds_.size(); ++d) {
    levelEnds_[d] = std::max(levelEnds_[d], levelEnds_[d - 1]);
  }
}

BandWalk::Box BandWalk::openEntered(grid::BitGrid& corridor) const {
  const auto width = static_cast<std::int64_t>(gridWidth_);
  const auto columns = box_.maxX - box_.minX + 1;
  const auto rows = box_.maxY - box_.minY + 1;
  Box opened;
  for (std::int64_t y = 0; y < rows; ++y) {
    const auto* const row =
        cells_.data() + ((static_cast<std::size_t>(y) + 1) * stride_) + 1;
    auto cell = static_cast<std::size_t>(((box_.minY + y) * width) + box_.minX);
    auto first = columns;
    std::int64_t last = -1;
    for (std::int64_t x = 0; x < columns; x += 64, cell += 64) {
      const auto count = std::min<std::int64_t>(64, columns - x);
      std::uint64_t open = 0;
      std::int64_t k = 0;
      for (; k + 8 <= count; k += 8) {
        std::uint64_t eight = 0;
        std::memcpy(&eight, row + x + k, 8);
        open |= static_cast<std::uint64_t>(bitsOfBytes(eight)) << k;
      }
      for (; k < count; ++k) {
        open |= static_cast<std::uint64_t>(row[x + k] == ENTERED) << k;
      }
      if (open == 0) {
        continue;
      }
      corridor.setBits(cell, open, false);
      first = std::min(first, x + std::countr_zero(open));
      last = x + 63 - std::countl_zero(open);
    }
    if (last < 0) {
      continue;
    }
    const auto at = box_.minY + y;
    if (opened.empty()) {
      opened = {.minX = box_.minX + first,
                .minY = at,
                .maxX = box_.minX + last,
                .maxY = at};
      continue;
    }
    opened.minX = std::min(opened.minX, box_.minX + first);
    opened.maxX = std::max(opened.maxX, box_.minX + last);
    opened.maxY = at;
  }
  return opened;
}

std::size_t BandWalk::gridCellOf(const std::size_t index) const {
  const auto row = static_cast<std::int64_t>(index / stride_) - 1;
  const auto column = static_cast<std::int64_t>(index % stride_) - 1;
  return static_cast<std::size_t>(
      ((box_.minY + row) * static_cast<std::int64_t>(gridWidth_)) + box_.minX +
      column);
}

} // namespace mqt::scpd::pipeline
