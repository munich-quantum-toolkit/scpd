/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/pipeline/RisingHalo.hpp"

#include "mqt-scpd/grid/BitGrid.hpp"
#include "mqt-scpd/grid/DistanceTransform.hpp"
#include "mqt-scpd/grid/Rasterize.hpp"
#include "mqt-scpd/pipeline/BandWalk.hpp"
#include "mqt-scpd/routing/Path.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace mqt::scpd::pipeline {

int RisingHalo::sideOf(const std::uint32_t cell) const {
  if (std::ranges::binary_search(cells[LEFT], cell)) {
    return 1;
  }
  if (std::ranges::binary_search(cells[RIGHT], cell)) {
    return -1;
  }
  return 0;
}

RisingHalo risingHaloOf(const std::span<const routing::PathPoint> way,
                        const std::uint32_t width, const std::uint32_t height,
                        const std::uint32_t reach, const std::uint16_t base,
                        const std::uint16_t peak) {
  RisingHalo halo;
  if (way.size() < 2 || width == 0 || height == 0) {
    return halo;
  }
  const auto gridW = static_cast<std::int64_t>(width);
  const auto gridH = static_cast<std::int64_t>(height);
  const auto r = static_cast<std::int64_t>(reach);
  std::int64_t minX = gridW;
  std::int64_t minY = gridH;
  std::int64_t maxX = -1;
  std::int64_t maxY = -1;
  for (const auto& point : way) {
    minX = std::min<std::int64_t>(minX, point.x);
    minY = std::min<std::int64_t>(minY, point.y);
    maxX = std::max<std::int64_t>(maxX, point.x);
    maxY = std::max<std::int64_t>(maxY, point.y);
  }
  minX = std::max<std::int64_t>(0, minX - r);
  minY = std::max<std::int64_t>(0, minY - r);
  maxX = std::min<std::int64_t>(gridW - 1, maxX + r);
  maxY = std::min<std::int64_t>(gridH - 1, maxY + r);
  halo.box = {.minX = minX, .minY = minY, .maxX = maxX, .maxY = maxY};
  const auto boxW = static_cast<std::uint32_t>(maxX - minX + 1);
  const auto boxH = static_cast<std::uint32_t>(maxY - minY + 1);
  const auto cells = static_cast<std::size_t>(boxW) * boxH;
  grid::BitGrid on(boxW, boxH);
  // The direction of the way at each of its cells, and its two end cells.
  std::vector<std::pair<std::int8_t, std::int8_t>> heading(cells, {0, 0});
  std::vector<bool> end(cells, false);
  const auto local = [&](const routing::PathPoint& point) {
    return static_cast<std::size_t>(
        ((static_cast<std::int64_t>(point.y) - minY) * boxW) +
        (static_cast<std::int64_t>(point.x) - minX));
  };
  for (std::size_t at = 1; at < way.size(); ++at) {
    const auto& from = way[at - 1];
    const auto& to = way[at];
    const auto dx = static_cast<std::int64_t>(to.x) - from.x;
    const auto dy = static_cast<std::int64_t>(to.y) - from.y;
    if (dx == 0 && dy == 0) {
      continue;
    }
    const std::pair<std::int8_t, std::int8_t> step{
        static_cast<std::int8_t>((dx > 0) - (dx < 0)),
        static_cast<std::int8_t>((dy > 0) - (dy < 0))};
    for (const auto cell :
         grid::lineCells(static_cast<std::int64_t>(from.x) - minX,
                         static_cast<std::int64_t>(from.y) - minY,
                         static_cast<std::int64_t>(to.x) - minX,
                         static_cast<std::int64_t>(to.y) - minY, boxW, boxH)) {
      on.set(cell);
      heading[cell] = step;
    }
  }
  end[local(way.front())] = true;
  end[local(way.back())] = true;
  const auto nearest = grid::nearestBlocked(on);
  // The side of a cell of the box: +1 left of the way, -1 right, 0 on it,
  // past an end of it or out of reach.
  const auto sideOf = [&](const std::int64_t x, const std::int64_t y) {
    const auto here = static_cast<std::size_t>((y * boxW) + x);
    const auto q = nearest.cell[here];
    if (q == grid::NO_NEAREST || end[q] ||
        nearest.squared[here] > static_cast<std::uint32_t>(r * r) ||
        nearest.squared[here] == 0) {
      return 0;
    }
    const auto qx = static_cast<std::int64_t>(q % boxW);
    const auto qy = static_cast<std::int64_t>(q / boxW);
    const auto cross =
        (heading[q].first * (y - qy)) - (heading[q].second * (x - qx));
    if (cross == 0) {
      return 0;
    }
    return cross > 0 ? 1 : -1;
  };
  const auto limit = static_cast<double>(reach);
  for (std::int64_t y = 0; y < boxH; ++y) {
    for (std::int64_t x = 0; x < boxW; ++x) {
      const auto side = sideOf(x, y);
      if (side == 0) {
        continue;
      }
      const auto d = std::sqrt(static_cast<double>(
          nearest.squared[static_cast<std::size_t>((y * boxW) + x)]));
      const auto price = std::lround(
          static_cast<double>(base) +
          (static_cast<double>(peak - std::min(peak, base)) * d / limit));
      const auto at = side > 0 ? RisingHalo::LEFT : RisingHalo::RIGHT;
      const auto gx = x + minX;
      const auto gy = y + minY;
      halo.cells[at].push_back(static_cast<std::uint32_t>((gy * gridW) + gx));
      halo.prices[at].push_back(static_cast<std::uint16_t>(price));
      auto& box = halo.boxes[at];
      if (box.empty()) {
        box = {.minX = gx, .minY = gy, .maxX = gx, .maxY = gy};
      } else {
        box.minX = std::min(box.minX, gx);
        box.maxX = std::max(box.maxX, gx);
        box.maxY = gy;
      }
    }
  }
  return halo;
}

} // namespace mqt::scpd::pipeline
