/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/grid/PriceGrid.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <utility>

namespace mqt::scpd::grid {

PriceGrid::PriceGrid(const std::uint32_t width, const std::uint32_t height,
                     const std::uint16_t value)
    : width_(width), height_(height), tilesX_((width + TILE - 1) / TILE),
      tilesY_((height + TILE - 1) / TILE),
      values_(static_cast<std::size_t>(width) * height, value) {
  written_.value = value;
  written_.flags.assign(static_cast<std::size_t>(tilesX_) * tilesY_, 0);
}

void PriceGrid::fill(const std::uint16_t value) {
  if (value != written_.value) {
    if (spare_.empty()) {
      spare_.assign(values_.size(), value);
      spareWritten_.value = value;
      spareWritten_.flags.assign(written_.flags.size(), 0);
    } else if (spareWritten_.value != value) {
      // A third value: the spare buffer takes it whole.
      std::ranges::fill(spare_, value);
      spareWritten_.value = value;
      std::ranges::fill(spareWritten_.flags, 0);
      spareWritten_.tiles.clear();
    }
    values_.swap(spare_);
    std::swap(written_, spareWritten_);
  }
  restore();
}

void PriceGrid::mark(std::int64_t minX, std::int64_t minY, std::int64_t maxX,
                     std::int64_t maxY) {
  minX = std::max<std::int64_t>(minX, 0);
  minY = std::max<std::int64_t>(minY, 0);
  maxX = std::min<std::int64_t>(maxX, static_cast<std::int64_t>(width_) - 1);
  maxY = std::min<std::int64_t>(maxY, static_cast<std::int64_t>(height_) - 1);
  if (maxX < minX || maxY < minY) {
    return;
  }
  const auto firstX = static_cast<std::uint32_t>(minX) / TILE;
  const auto lastX = static_cast<std::uint32_t>(maxX) / TILE;
  const auto lastY = static_cast<std::uint32_t>(maxY) / TILE;
  for (auto ty = static_cast<std::uint32_t>(minY) / TILE; ty <= lastY; ++ty) {
    for (auto tx = firstX; tx <= lastX; ++tx) {
      const auto tile = (ty * tilesX_) + tx;
      auto& flag = written_.flags[tile];
      if (flag == 0) {
        flag = 1;
        written_.tiles.push_back(tile);
      }
    }
  }
}

void PriceGrid::restore() {
  const auto value = written_.value;
  // Past half the tiles, one pass over the whole grid is cheaper.
  if (2 * written_.tiles.size() > written_.flags.size()) {
    std::ranges::fill(values_, value);
    std::ranges::fill(written_.flags, 0);
    written_.tiles.clear();
    return;
  }
  for (const auto tile : written_.tiles) {
    const auto x0 = (tile % tilesX_) * TILE;
    const auto x1 = std::min(x0 + TILE, width_);
    const auto y0 = (tile / tilesX_) * TILE;
    const auto y1 = std::min(y0 + TILE, height_);
    for (auto y = y0; y < y1; ++y) {
      const auto row = values_.begin() + (static_cast<std::ptrdiff_t>(y) *
                                          static_cast<std::ptrdiff_t>(width_));
      std::fill(row + x0, row + x1, value);
    }
    written_.flags[tile] = 0;
  }
  written_.tiles.clear();
}

} // namespace mqt::scpd::grid
