/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/routing/SelfIntersection.hpp"

#include "mqt-scpd/routing/Path.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <span>
#include <vector>

namespace mqt::scpd::routing {

namespace {

uint64_t cellKey(const int32_t x, const int32_t y) {
  return (static_cast<uint64_t>(static_cast<uint32_t>(x)) << 32U) |
         static_cast<uint32_t>(y);
}

/// The box of the points of a path: the least and the greatest coordinate
/// along each axis.
struct PointBox {
  uint32_t minX = std::numeric_limits<uint32_t>::max();
  uint32_t minY = std::numeric_limits<uint32_t>::max();
  uint32_t maxX = 0;
  uint32_t maxY = 0;
};

PointBox boxOf(const std::span<const PathPoint> path) {
  PointBox box;
  for (const auto& at : path) {
    box.minX = std::min(box.minX, at.x);
    box.minY = std::min(box.minY, at.y);
    box.maxX = std::max(box.maxX, at.x);
    box.maxY = std::max(box.maxY, at.y);
  }
  return box;
}

} // namespace

void rasterizePathCells(const Path& path, const uint32_t width,
                        const uint32_t height, std::vector<int32_t>& xs,
                        std::vector<int32_t>& ys) {
  const auto w = static_cast<int32_t>(width);
  const auto h = static_cast<int32_t>(height);
  xs.clear();
  ys.clear();
  const auto push = [&](const int32_t x, const int32_t y) {
    if (x < 0 || y < 0 || x >= w || y >= h) {
      return;
    }
    if (!xs.empty() && xs.back() == x && ys.back() == y) {
      return;
    }
    xs.push_back(x);
    ys.push_back(y);
  };
  if (path.empty()) {
    return;
  }
  if (path.size() == 1) {
    push(static_cast<int32_t>(path[0].x), static_cast<int32_t>(path[0].y));
    return;
  }
  for (std::size_t k = 0; k + 1 < path.size(); ++k) {
    const auto x1 = static_cast<int32_t>(path[k].x);
    const auto y1 = static_cast<int32_t>(path[k].y);
    const auto x2 = static_cast<int32_t>(path[k + 1].x);
    const auto y2 = static_cast<int32_t>(path[k + 1].y);
    const int32_t dx = x2 - x1;
    const int32_t dy = y2 - y1;
    const int32_t steps = std::max(std::abs(dx), std::abs(dy));
    // Nearly every step of a routed path is one cell long: the two cells
    // are what the interpolation below would round to.
    if (steps <= 1) {
      push(x1, y1);
      if (steps == 1) {
        push(x2, y2);
      }
      continue;
    }
    const double divisor = steps;
    const double xInc = dx / divisor;
    const double yInc = dy / divisor;
    double x = x1;
    double y = y1;
    for (int32_t v = 0; v <= steps; ++v) {
      push(static_cast<int32_t>(std::lround(x)),
           static_cast<int32_t>(std::lround(y)));
      x += xInc;
      y += yInc;
    }
  }
}

uint32_t scanCellsForSelfIntersection(PathLoopScratch& scratch,
                                      std::vector<PathLoopHit>* hits,
                                      const bool stopAtFirst) {
  const auto& cx = scratch.xs;
  const auto& cy = scratch.ys;
  scratch.spurRevisitsIgnored = 0;
  scratch.maxSpurDistance = 0;
  if (cx.size() < 3) {
    return 0;
  }
  scratch.seenCell.clear();
  scratch.seenCell.reserve(cx.size());
  scratch.seenDiagonal.clear();
  scratch.seenDiagonal.reserve(cx.size());
  uint32_t found = 0;

  for (std::size_t j = 0; j < cx.size(); ++j) {
    const uint64_t key = cellKey(cx[j], cy[j]);
    bool hit = false;
    PathLoopKind kind = PathLoopKind::Revisit;
    std::size_t first = j;

    // A diagonal crossing on the step that arrives at j.
    if (j > 0) {
      const int32_t dx = cx[j] - cx[j - 1];
      const int32_t dy = cy[j] - cy[j - 1];
      if (dx != 0 && dy != 0) {
        const uint64_t blockKey =
            cellKey(std::min(cx[j], cx[j - 1]), std::min(cy[j], cy[j - 1]));
        const uint8_t bit = (dx * dy > 0) ? 0x1U : 0x2U;
        const std::size_t slot = (bit == 0x1U) ? 0U : 1U;
        auto* visit = scratch.seenDiagonal.find(blockKey);
        auto& seen = visit != nullptr
                         ? *visit
                         : scratch.seenDiagonal.emplace(
                               blockKey, PathLoopScratch::DiagonalVisit{});
        if ((seen.mask & static_cast<uint8_t>(~bit)) != 0) {
          hit = true;
          kind = PathLoopKind::DiagonalCross;
          first = seen.at[1U - slot];
        } else {
          seen.mask |= bit;
          seen.at[slot] = j;
        }
      }
    }

    // A plain revisit, unless the two visits are close enough to be the
    // heading-change re-emission, in which case the newer visit replaces the
    // older one so that a chain of them cannot add up to a long-range hit.
    if (!hit) {
      auto* last = scratch.seenCell.find(key);
      if (last == nullptr) {
        scratch.seenCell.emplace(key, j);
      } else if (j - *last <= PATH_LOOP_SPUR_WINDOW) {
        ++scratch.spurRevisitsIgnored;
        scratch.maxSpurDistance = std::max(scratch.maxSpurDistance, j - *last);
        *last = j;
      } else {
        hit = true;
        kind = PathLoopKind::Revisit;
        first = *last;
      }
    }

    if (!hit) {
      continue;
    }
    if (hits != nullptr) {
      hits->push_back({.kind = kind,
                       .x = static_cast<uint32_t>(cx[j]),
                       .y = static_cast<uint32_t>(cy[j]),
                       .firstIndex = first,
                       .secondIndex = j});
    }
    ++found;
    if (stopAtFirst) {
      return found;
    }
    scratch.seenCell.clear();
    scratch.seenDiagonal.clear();
    scratch.seenCell.emplace(key, j);
  }
  return found;
}

uint32_t findPathSelfIntersections(const Path& path, const uint32_t width,
                                   const uint32_t height,
                                   PathLoopScratch& scratch,
                                   std::vector<PathLoopHit>* hits) {
  rasterizePathCells(path, width, height, scratch.xs, scratch.ys);
  return scanCellsForSelfIntersection(scratch, hits, false);
}

bool pathSelfIntersects(const Path& path, const uint32_t width,
                        const uint32_t height, PathLoopScratch& scratch,
                        PathLoopHit* first) {
  rasterizePathCells(path, width, height, scratch.xs, scratch.ys);
  std::vector<PathLoopHit> one;
  const uint32_t n = scanCellsForSelfIntersection(
      scratch, first != nullptr ? &one : nullptr, true);
  if (n != 0 && first != nullptr && !one.empty()) {
    *first = one.front();
  }
  return n != 0;
}

bool pathsCross(const std::span<const PathPoint> one,
                const std::span<const PathPoint> two) {
  if (one.empty() || two.empty()) {
    return false;
  }
  // The box the boxes of the two paths share. A shared cell lies in it, and
  // so do both ends of two crossing diagonal steps.
  const auto a = boxOf(one);
  const auto b = boxOf(two);
  const PointBox shared{.minX = std::max(a.minX, b.minX),
                        .minY = std::max(a.minY, b.minY),
                        .maxX = std::min(a.maxX, b.maxX),
                        .maxY = std::min(a.maxY, b.maxY)};
  if (shared.minX > shared.maxX || shared.minY > shared.maxY) {
    return false;
  }
  const auto inside = [&shared](const PathPoint& at) {
    return at.x >= shared.minX && at.x <= shared.maxX && at.y >= shared.minY &&
           at.y <= shared.maxY;
  };
  const auto key = [](const uint32_t x, const uint32_t y) {
    return (static_cast<uint64_t>(x) << 32U) | y;
  };
  std::vector<uint64_t> cells;
  for (const auto& at : one) {
    if (inside(at)) {
      cells.push_back(key(at.x, at.y));
    }
  }
  std::ranges::sort(cells);
  for (const auto& at : two) {
    if (inside(at) && std::ranges::binary_search(cells, key(at.x, at.y))) {
      return true;
    }
  }
  // Calls `visit(block, lean)` for every diagonal step of a path in the
  // shared box: the block by its lower-left cell, and whether the step
  // leans up to the right.
  const auto forEachDiagonal = [&](const std::span<const PathPoint> path,
                                   auto&& visit) {
    for (std::size_t at = 0; at + 1 < path.size(); ++at) {
      const auto& from = path[at];
      const auto& to = path[at + 1];
      const auto dx = static_cast<int64_t>(to.x) - from.x;
      const auto dy = static_cast<int64_t>(to.y) - from.y;
      if ((dx != 1 && dx != -1) || (dy != 1 && dy != -1) || !inside(from) ||
          !inside(to)) {
        continue;
      }
      if (visit(key(std::min(from.x, to.x), std::min(from.y, to.y)),
                dx == dy)) {
        return true;
      }
    }
    return false;
  };
  std::array<std::vector<uint64_t>, 2> leaning;
  forEachDiagonal(one, [&](const uint64_t block, const bool up) {
    leaning[up ? 1 : 0].push_back(block);
    return false;
  });
  if (leaning[0].empty() && leaning[1].empty()) {
    return false;
  }
  std::ranges::sort(leaning[0]);
  std::ranges::sort(leaning[1]);
  return forEachDiagonal(two, [&](const uint64_t block, const bool up) {
    return std::ranges::binary_search(leaning[up ? 0 : 1], block);
  });
}

} // namespace mqt::scpd::routing
