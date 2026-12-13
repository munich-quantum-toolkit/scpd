/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/routing/DubinsRouter.hpp"

#include "mqt-scpd/grid/BitGrid.hpp"
#include "mqt-scpd/grid/HugePages.hpp"
#include "mqt-scpd/routing/BucketQueue.hpp"
#include "mqt-scpd/routing/CrossingConstraints.hpp"
#include "mqt-scpd/routing/Heading.hpp"
#include "mqt-scpd/routing/Path.hpp"
#include "mqt-scpd/routing/PathGeometry.hpp"
#include "mqt-scpd/routing/Primitives.hpp"
#include "mqt-scpd/routing/SearchScratch.hpp"
#include "mqt-scpd/routing/SelfIntersection.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

// The lanes of `DubinsRouter::expandLanes`: AVX-512 with VNNI, as the build
// targets it.
#if defined(__AVX512F__) && defined(__AVX512VL__) && defined(__AVX512VNNI__)
#include <immintrin.h>
#define MQT_SCPD_ROUTING_LANES 1
#else
#define MQT_SCPD_ROUTING_LANES 0
#endif

namespace mqt::scpd::routing {

namespace {

/// The step costs of the search, in hundredths of a cell.
constexpr uint32_t STRAIGHT_COST = 100;
constexpr uint32_t DIAGONAL_COST = 141;
constexpr uint32_t PENALTY_SCALE = 100;

/// Start loading the cost the next pop will need, so that the
/// record is in the cache by the time the expansion reads it.
inline void prefetchForWrite([[maybe_unused]] const void* address) {
#if defined(__GNUC__) || defined(__clang__)
  __builtin_prefetch(address, 1, 3);
#endif
}

inline void prefetchForRead([[maybe_unused]] const void* address) {
#if defined(__GNUC__) || defined(__clang__)
  __builtin_prefetch(address, 0, 3);
#endif
}

/// Where the fields of a cell record lie in the record read as 64 bits.
constexpr uint32_t WIRE_SHIFT = 32;
constexpr uint32_t PENALTY_SHIFT = 48;
constexpr uint32_t ALLOWED_SHIFT = 56;

#if MQT_SCPD_ROUTING_LANES
/// Eight lanes of 32 bits from an array.
template <typename T>
[[nodiscard]] inline __m256i lanesOf(const std::array<T, 8>& values) {
  static_assert(sizeof(T) == 4, "a lane holds 32 bits");
  return _mm256_loadu_si256(reinterpret_cast<const __m256i*>(values.data()));
}
#endif

constexpr uint32_t octile(const uint32_t x0, const uint32_t y0,
                          const uint32_t x1, const uint32_t y1) {
  const uint32_t dx = x0 > x1 ? x0 - x1 : x1 - x0;
  const uint32_t dy = y0 > y1 ? y0 - y1 : y1 - y0;
  const uint32_t minD = std::min(dx, dy);
  const uint32_t maxD = std::max(dx, dy);
  return ((maxD - minD) * STRAIGHT_COST) + (minD * DIAGONAL_COST);
}

/// The sign of the cross product of a direction with the vector from a
/// center to a point: 1 when the point is left of the direction, -1 right, 0
/// on the line.
int sideSign(const int64_t dx, const int64_t dy, const int64_t px,
             const int64_t py, const int64_t cx, const int64_t cy) {
  const int64_t cross = (dx * (py - cy)) - (dy * (px - cx));
  return (cross > 0) - (cross < 0);
}

} // namespace

DubinsRouter::DubinsRouter(std::shared_ptr<const MovePrimitives> primitives,
                           SearchScratch& scratch, const SearchParams params)
    : primitives_(std::move(primitives)), scratch_(scratch), params_(params),
      width_(scratch.width()), height_(scratch.height()) {
  if (primitives_ == nullptr) {
    throw std::invalid_argument("a router needs primitives");
  }
  if (width_ == 0 || height_ == 0 || width_ >= 65536U || height_ >= 65536U) {
    throw std::invalid_argument(
        "a router grid needs 1 to 65535 cells per axis");
  }
  if (params_.minRadius != primitives_->minRadius()) {
    throw std::invalid_argument(
        "the bend radius must be the one the primitives were built with");
  }
  static_.assign(cells(), 0);
  buildTables();
}

void DubinsRouter::setParams(const SearchParams& params) {
  if (params.minRadius != primitives_->minRadius()) {
    throw std::invalid_argument(
        "the bend radius must be the one the primitives were built with");
  }
  const bool bendChanged = params_.bendPenalty != params.bendPenalty;
  params_ = params;
  if (bendChanged) {
    tablesValid_ = false;
    buildTables();
  }
}

// --- The analytic turn bound -------------------------------------------------

void DubinsRouter::setTurnLowerBound(const bool on) {
  turnLowerBound_ = on;
  if (on && analytic_ == nullptr) {
    analytic_ = std::make_unique<AnalyticDubins>(*primitives_);
    // The model's ways turn at most `cap()` eighths, so they hold at most
    // that many turning moves; no partial sum of their moves reaches
    // further on either axis than this.
    int32_t longest = 0;
    for (Heading heading = 0; heading < NUM_HEADINGS; ++heading) {
      for (const Primitive& p : primitives_->of(heading)) {
        if (p.exitHeading != heading) {
          longest = std::max(
              {longest, std::abs(int32_t{p.dx}), std::abs(int32_t{p.dy})});
        }
      }
    }
    turnReach_ = static_cast<int32_t>(analytic_->cap()) * longest;
  }
}

uint32_t DubinsRouter::minTurnsTo(const uint32_t x, const uint32_t y,
                                  const Heading heading,
                                  const PathPoint& goal) {
  const int32_t dx = static_cast<int32_t>(goal.x) - static_cast<int32_t>(x);
  const int32_t dy = static_cast<int32_t>(goal.y) - static_cast<int32_t>(y);
  const auto goalHeading = static_cast<Heading>(goal.heading & 7U);
  if (std::abs(dx) <= TURN_WINDOW && std::abs(dy) <= TURN_WINDOW) {
    constexpr auto SPAN = static_cast<std::size_t>((2 * TURN_WINDOW) + 1);
    auto& window = turnWindow_[goalHeading];
    if (window.empty()) {
      window.assign(SPAN * SPAN * NUM_HEADINGS, TURN_UNKNOWN);
    }
    const std::size_t at =
        ((((static_cast<std::size_t>(dy + TURN_WINDOW) * SPAN) +
           static_cast<std::size_t>(dx + TURN_WINDOW)) *
          NUM_HEADINGS) +
         (heading & 7U));
    if (window[at] == TURN_UNKNOWN) {
      const PathPoint from{.x = x, .y = y, .heading = heading, .primitive = 0};
      window[at] = static_cast<uint8_t>(analytic_->minTurns(from, goal));
    }
    return window[at];
  }
  // Far from the goal, `AnalyticDubins::minTurns` reads the displacement
  // only through the direction class of the displacement less a partial
  // sum of turning moves, which is at most `reach` on either axis. The
  // class is set by the signs of the four forms x, y, x + y and x - y, and
  // a partial sum moves each form by at most `2 * reach`. A form whose
  // value is above that keeps its sign; a form within it is "near". Beyond
  // `4 * reach` on either axis at most one form is near. So two
  // displacements with the same near form and value, and the same signs of
  // the other forms, have the same answer. The far table holds one answer
  // per such class, computed at a representative displacement.
  const int32_t reach = turnReach_;
  if (4 * reach >= TURN_WINDOW) {
    const PathPoint from{.x = x, .y = y, .heading = heading, .primitive = 0};
    return analytic_->minTurns(from, goal);
  }
  const int32_t near = 2 * reach;
  const int32_t values = (2 * near) + 1;
  const int32_t out = (2 * near) + 1;
  const std::array<int32_t, 4> forms{dx, dy, dx + dy, dx - dy};
  int32_t slot = -1;
  int32_t ox = 0;
  int32_t oy = 0;
  for (int32_t form = 0; form < 4 && slot < 0; ++form) {
    const int32_t c = forms[static_cast<std::size_t>(form)];
    if (std::abs(c) > near) {
      continue;
    }
    // The side of the line the displacement lies on, along the line.
    const int32_t side = form == 0 ? (dy > 0 ? 1 : -1) : (dx > 0 ? 1 : -1);
    const int32_t far = side * ((4 * reach) + 1);
    switch (form) {
    case 0:
      ox = c;
      oy = far;
      break;
    case 1:
      ox = far;
      oy = c;
      break;
    case 2:
      ox = far;
      oy = c - far;
      break;
    default:
      ox = far;
      oy = far - c;
      break;
    }
    slot = (((form * 2) + (side > 0 ? 1 : 0)) * values) + (c + near);
  }
  if (slot < 0) {
    // No form is near: the displacement lies inside one of the eight open
    // sectors, far from its edges.
    static constexpr std::array<std::array<int32_t, 2>, 8> SECTORS{{{2, 1},
                                                                    {1, 2},
                                                                    {-1, 2},
                                                                    {-2, 1},
                                                                    {-2, -1},
                                                                    {-1, -2},
                                                                    {1, -2},
                                                                    {2, -1}}};
    const auto sign = [](const int32_t v) { return (v > 0) - (v < 0); };
    for (int32_t k = 0; k < 8; ++k) {
      const auto& v = SECTORS[static_cast<std::size_t>(k)];
      if (sign(v[0]) == sign(dx) && sign(v[1]) == sign(dy) &&
          sign(v[0] + v[1]) == sign(dx + dy) &&
          sign(v[0] - v[1]) == sign(dx - dy)) {
        ox = v[0] * out;
        oy = v[1] * out;
        slot = (8 * values) + k;
        break;
      }
    }
  }
  auto& table = turnFarTable_[goalHeading];
  if (table.empty()) {
    table.assign(static_cast<std::size_t>((8 * values) + 8) * NUM_HEADINGS,
                 TURN_UNKNOWN);
  }
  const std::size_t at =
      (static_cast<std::size_t>(slot) * NUM_HEADINGS) + (heading & 7U);
  if (table[at] == TURN_UNKNOWN) {
    // Lifted so that both ends stay inside the unsigned coordinates.
    constexpr int32_t LIFT = 1 << 20U;
    const PathPoint from{.x = static_cast<uint32_t>(LIFT),
                         .y = static_cast<uint32_t>(LIFT),
                         .heading = heading,
                         .primitive = 0};
    const PathPoint to{.x = static_cast<uint32_t>(LIFT + ox),
                       .y = static_cast<uint32_t>(LIFT + oy),
                       .heading = goalHeading,
                       .primitive = 0};
    table[at] = static_cast<uint8_t>(analytic_->minTurns(from, to));
  }
  return table[at];
}

uint32_t DubinsRouter::turnBoundOf(const uint32_t x, const uint32_t y,
                                   const Heading heading) {
  uint32_t least = UINT32_MAX;
  for (const PathPoint& goal : turnGoals_) {
    least = std::min(least, minTurnsTo(x, y, heading, goal));
  }
  return least;
}

// --- Grids -----------------------------------------------------------------

void DubinsRouter::attachObstacles(const grid::BitGrid* obstacles) {
  if (obstacles != nullptr && obstacles->size() != cells()) {
    throw std::invalid_argument(
        "the obstacle grid does not match the router grid");
  }
  obstacles_ = obstacles;
}

void DubinsRouter::attachCorridor(const grid::BitGrid* corridor) {
  if (corridor != nullptr && corridor->size() != cells()) {
    throw std::invalid_argument("the corridor does not match the router grid");
  }
  corridor_ = corridor;
  fieldValid_ = false;
}

bool DubinsRouter::corridorBlocked(const uint32_t x, const uint32_t y) const {
  return corridor_ != nullptr && corridor_->testCell(x, y);
}

void DubinsRouter::setStaticProximity(std::vector<uint8_t> penalty) {
  if (penalty.size() != cells()) {
    throw std::invalid_argument(
        "the proximity grid does not match the router grid");
  }
  for (const uint8_t value : penalty) {
    if (value > 127U) {
      throw std::invalid_argument("a proximity penalty is at most 127");
    }
  }
  static_ = std::move(penalty);
}

void DubinsRouter::computeStaticProximity(const uint32_t distance,
                                          const uint8_t penalty) {
  std::fill(static_.begin(), static_.end(), 0);
  if (obstacles_ == nullptr || distance == 0 || penalty == 0) {
    return;
  }
  computeStaticProximityWindow(
      distance, penalty,
      {.minX = 0, .maxX = width_ - 1, .minY = 0, .maxY = height_ - 1});
}

void DubinsRouter::computeStaticProximityWindow(const uint32_t distance,
                                                const uint8_t penalty,
                                                CellBox window) {
  if (obstacles_ == nullptr || window.minX > window.maxX ||
      window.minY > window.maxY) {
    return;
  }
  window.maxX = std::min(window.maxX, width_ - 1);
  window.maxY = std::min(window.maxY, height_ - 1);
  window.minX = std::min(window.minX, window.maxX);
  window.minY = std::min(window.minY, window.maxY);
  for (uint32_t y = window.minY; y <= window.maxY; ++y) {
    std::fill(static_.begin() +
                  static_cast<std::ptrdiff_t>(
                      (static_cast<std::size_t>(y) * width_) + window.minX),
              static_.begin() +
                  static_cast<std::ptrdiff_t>(
                      (static_cast<std::size_t>(y) * width_) + window.maxX + 1),
              0);
  }
  if (distance == 0 || penalty == 0) {
    return;
  }
  if (penalty > 127U) {
    throw std::invalid_argument("a proximity penalty is at most 127");
  }

  // The halo holds the obstacles that reach into the window: a growth of
  // distance layers never needs to expand past it.
  const uint32_t haloMinX = window.minX > distance ? window.minX - distance : 0;
  const uint32_t haloMaxX = std::min(window.maxX + distance, width_ - 1);
  const uint32_t haloMinY = window.minY > distance ? window.minY - distance : 0;
  const uint32_t haloMaxY = std::min(window.maxY + distance, height_ - 1);
  const uint32_t haloWidth = haloMaxX - haloMinX + 1;
  const std::size_t haloSize =
      static_cast<std::size_t>(haloWidth) * (haloMaxY - haloMinY + 1);
  proximityVisited_.assign(haloSize, 0);
  proximityFrontA_.clear();
  proximityFrontB_.clear();

  const auto local = [&](const uint32_t x, const uint32_t y) {
    return (static_cast<std::size_t>(y - haloMinY) * haloWidth) +
           (x - haloMinX);
  };
  const auto mark = [&](const uint32_t x, const uint32_t y,
                        const uint8_t value) {
    if (x >= window.minX && x <= window.maxX && y >= window.minY &&
        y <= window.maxY) {
      static_[(static_cast<std::size_t>(y) * width_) + x] = value;
    }
  };
  for (uint32_t y = haloMinY; y <= haloMaxY; ++y) {
    for (uint32_t x = haloMinX; x <= haloMaxX; ++x) {
      if (obstacles_->testCell(x, y) && proximityVisited_[local(x, y)] == 0) {
        proximityVisited_[local(x, y)] = 1;
        mark(x, y, penalty);
        proximityFrontA_.push_back((y * width_) + x);
      }
    }
  }
  static constexpr int8_t DXS[4] = {1, -1, 0, 0};
  static constexpr int8_t DYS[4] = {0, 0, 1, -1};
  for (uint32_t d = 1; d <= distance && !proximityFrontA_.empty(); ++d) {
    proximityFrontB_.clear();
    const uint32_t decayed =
        (static_cast<uint32_t>(penalty) * (distance - d + 1U)) /
        (distance + 1U);
    const auto layerPenalty =
        static_cast<uint8_t>(std::max<uint32_t>(1U, decayed));
    for (const uint32_t current : proximityFrontA_) {
      const uint32_t cx = current % width_;
      const uint32_t cy = current / width_;
      for (int i = 0; i < 4; ++i) {
        const int64_t nx = static_cast<int64_t>(cx) + DXS[i];
        const int64_t ny = static_cast<int64_t>(cy) + DYS[i];
        if (nx < haloMinX || ny < haloMinY || nx > haloMaxX || ny > haloMaxY) {
          continue;
        }
        const auto ux = static_cast<uint32_t>(nx);
        const auto uy = static_cast<uint32_t>(ny);
        if (proximityVisited_[local(ux, uy)] != 0) {
          continue;
        }
        proximityVisited_[local(ux, uy)] = 1;
        mark(ux, uy, layerPenalty);
        proximityFrontB_.push_back((uy * width_) + ux);
      }
    }
    proximityFrontA_.swap(proximityFrontB_);
  }
}

void DubinsRouter::attachWireProximity(const std::vector<uint16_t>* penalty) {
  if (penalty != nullptr && penalty->size() != cells()) {
    throw std::invalid_argument(
        "the wire proximity grid does not match the router grid");
  }
  wire_ = penalty;
}

uint16_t DubinsRouter::wirePenalty(const std::size_t index) const {
  return wire_ != nullptr ? (*wire_)[index] : 0;
}

// --- Crossing constraints ----------------------------------------------------

void DubinsRouter::clearOrthogonalConstraints() { constraints_.clear(); }

void DubinsRouter::buildOrthogonalConstraints(const std::vector<Path>& wires,
                                              const std::vector<bool>& skip,
                                              const int expandRadius) {
  constraints_.build(width_, height_, wires, skip, expandRadius);
}

void DubinsRouter::setSingleCrossingFeedline(const Path* feedline,
                                             const int straightRadius,
                                             const int curveRadius) {
  singleCrossing_ = feedline;
  singleCrossingStraightRadius_ = straightRadius;
  singleCrossingCurveRadius_ = curveRadius;
}

bool DubinsRouter::beginSingleCrossingOverlay(const PathPoint& source,
                                              const PathPoint& target) {
  if (singleCrossing_ == nullptr || singleCrossingStraightRadius_ <= 0 ||
      singleCrossing_->size() < 2) {
    return false;
  }
  if (crossingSide_.size() != cells()) {
    crossingSide_.assign(cells(), 0);
  }
  endSingleCrossingOverlay();

  const int64_t straightRadius = singleCrossingStraightRadius_;
  const int64_t curveRadius = singleCrossingCurveRadius_;
  const SegmentedPath segmented =
      reconstructSegments(*primitives_, *singleCrossing_);
  const int64_t sx = source.x;
  const int64_t sy = source.y;
  const int64_t tx = target.x;
  const int64_t ty = target.y;
  const auto w = static_cast<int64_t>(width_);
  const auto h = static_cast<int64_t>(height_);

  // The far side of a segment is the side its line puts the target on,
  // provided the source lies on the other side. A segment with both ends
  // on one side is one the wire has no business crossing; it gets no rule.
  const auto farSideOf = [&](const int64_t cx, const int64_t cy,
                             const int64_t dx, const int64_t dy) {
    const int ss = sideSign(dx, dy, sx, sy, cx, cy);
    const int st = sideSign(dx, dy, tx, ty, cx, cy);
    if (st == 0 || ss == st) {
      return 0;
    }
    return st;
  };
  const auto mark = [&](const int64_t cx, const int64_t cy, const int64_t dx,
                        const int64_t dy, const int farSign,
                        const uint8_t value, const int64_t radius) {
    const bool isCurve = (value & SIDE_STRAIGHT) == 0U;
    for (int64_t y = std::max<int64_t>(0, cy - radius);
         y <= std::min<int64_t>(h - 1, cy + radius); ++y) {
      for (int64_t x = std::max<int64_t>(0, cx - radius);
           x <= std::min<int64_t>(w - 1, cx + radius); ++x) {
        if (sideSign(dx, dy, x, y, cx, cy) != farSign) {
          continue;
        }
        uint8_t& m = crossingSide_[(static_cast<std::size_t>(y) * width_) +
                                   static_cast<std::size_t>(x)];
        if (m == 0U) {
          m = value;
          crossingSideCells_.push_back(static_cast<uint32_t>((y * w) + x));
        } else if ((m & SIDE_STRAIGHT) != 0U && m != value) {
          // Two straights with different exit headings, a bend: block. A
          // curve over a straight's corridor: the corridor wins.
          if (!isCurve) {
            m = SIDE_FAR;
          }
        }
      }
    }
  };

  // Straight zones: the exit run travels away from the feedline, toward the
  // far side; the state heading that travels that way is its reverse.
  for (const PathSegment& segment : segmented.segments) {
    if (!segment.straight || segment.cells.empty()) {
      continue;
    }
    const HeadingVector d = headingVector(segment.heading);
    const PathPoint& mid = segment.cells[segment.cells.size() / 2];
    const int farSign = farSideOf(mid.x, mid.y, d.dx, d.dy);
    if (farSign == 0) {
      continue;
    }
    // The exit run of a crossing leaves the feedline at a right angle,
    // toward the far side. Of the two perpendiculars of the segment, the
    // one two eighths back points to the positive side.
    const Heading away = (farSign > 0) ? turned(segment.heading, -2)
                                       : turned(segment.heading, 2);
    const auto value = static_cast<uint8_t>(SIDE_FAR | SIDE_STRAIGHT | away);
    for (const PathPoint& c : segment.cells) {
      mark(c.x, c.y, d.dx, d.dy, farSign, value, straightRadius);
    }
  }

  // Curve zones and the pin zone: never enterable on the far side.
  const auto blockRun = [&](const std::vector<PathPoint>& run) {
    for (std::size_t k = 0; k < run.size(); ++k) {
      const PathPoint& a = run[k];
      int64_t dx = 0;
      int64_t dy = 0;
      if (k + 1 < run.size()) {
        dx = static_cast<int64_t>(run[k + 1].x) - a.x;
        dy = static_cast<int64_t>(run[k + 1].y) - a.y;
      } else if (k > 0) {
        dx = static_cast<int64_t>(a.x) - run[k - 1].x;
        dy = static_cast<int64_t>(a.y) - run[k - 1].y;
      }
      if (dx == 0 && dy == 0) {
        const HeadingVector d = headingVector(a.heading);
        dx = d.dx;
        dy = d.dy;
      }
      const int farSign = farSideOf(a.x, a.y, dx, dy);
      if (farSign == 0) {
        continue;
      }
      mark(a.x, a.y, dx, dy, farSign, SIDE_FAR, curveRadius);
    }
  };
  for (const PathSegment& segment : segmented.segments) {
    if (!segment.straight) {
      blockRun(segment.cells);
    }
  }
  const std::vector<PathPoint> head(
      singleCrossing_->begin(),
      singleCrossing_->begin() +
          static_cast<std::ptrdiff_t>(
              std::min<std::size_t>(10, singleCrossing_->size())));
  blockRun(head);
  crossingSideActive_ = !crossingSideCells_.empty();
  return crossingSideActive_;
}

void DubinsRouter::endSingleCrossingOverlay() {
  for (const uint32_t index : crossingSideCells_) {
    crossingSide_[index] = 0;
  }
  crossingSideCells_.clear();
  crossingSideActive_ = false;
}

void DubinsRouter::setCrossingExemption(const std::vector<uint32_t>& cells) {
  for (const uint32_t index : exemptCells_) {
    exempt_[index] = 0;
  }
  exemptCells_.clear();
  if (cells.empty()) {
    return;
  }
  if (exempt_.size() != this->cells()) {
    exempt_.assign(this->cells(), 0);
  }
  for (const uint32_t index : cells) {
    if (index < exempt_.size() && exempt_[index] == 0U) {
      exempt_[index] = 1;
      exemptCells_.push_back(index);
    }
  }
}

bool DubinsRouter::canCrossOrthogonal(const uint32_t x, const uint32_t y,
                                      const Heading heading) const {
  if (x >= width_ || y >= height_) {
    return false;
  }
  const std::size_t index = (static_cast<std::size_t>(y) * width_) + x;
  if (!exemptCells_.empty() && exempt_[index] != 0U) {
    return true;
  }
  if (crossingSideActive_) {
    const uint8_t side = crossingSide_[index];
    if (side != 0U) {
      if ((side & SIDE_STRAIGHT) == 0U) {
        return false;
      }
      if ((side & 7U) != (heading & 7U)) {
        return false;
      }
    }
  }
  return constraints_.allowed(x, y, heading);
}

bool DubinsRouter::crossingAllowedOrthogonal(const uint32_t x, const uint32_t y,
                                             const Heading heading) const {
  return canCrossOrthogonal(x, y, heading);
}

uint8_t DubinsRouter::constraintMaskAt(const uint32_t x,
                                       const uint32_t y) const {
  return constraints_.maskAt(x, y);
}

// --- Search tables
// -------------------------------------------------------------

void DubinsRouter::buildTables() {
  if (tablesValid_) {
    return;
  }
  const uint32_t bend = params_.bendPenalty;
  const auto w = static_cast<int32_t>(width_);

  struct TempNode {
    int8_t dx = 0;
    int8_t dy = 0;
    uint16_t primitives = 0;
    uint8_t completes = NO_PRIMITIVE;
    std::vector<uint32_t> children;
  };

  for (auto& moves : reversed_) {
    moves.clear();
  }
  bool distinct = true;
  for (uint32_t heading = 0; heading < NUM_HEADINGS; ++heading) {
    auto& tprims = triePrimitives_[heading];
    auto& tpaths = triePaths_[heading];
    auto& tflat = trie_[heading];
    tprims.clear();
    tpaths.clear();
    tflat.clear();
    std::vector<TempNode> nodes;
    std::vector<uint32_t> roots;
    int32_t left = 0;
    int32_t right = 0;
    int32_t up = 0;
    int32_t down = 0;

    const auto prims = primitives_->of(static_cast<Heading>(heading));
    if (prims.size() > MAX_PRIMITIVES_PER_HEADING) {
      throw std::invalid_argument(
          "a heading has more primitives than the search tables hold");
    }
    for (std::size_t li = 0; li < prims.size(); ++li) {
      const Primitive& p = prims[li];
      TriePrimitive tp;
      tp.endDx = p.dx;
      tp.endDy = p.dy;
      tp.exit = p.exitHeading & 7U;
      tp.id = p.id;
      tp.sweptCount = static_cast<uint16_t>(p.swept.size());
      tp.turn = static_cast<uint8_t>(
          headingDistance(static_cast<Heading>(heading), tp.exit));
      // The move cost as the prototype tabulated it: rounded to float first.
      const auto moveCost = static_cast<uint32_t>(
          static_cast<double>(static_cast<float>(p.cost)) * 100.0);
      tp.costBend =
          moveCost +
          (headingDistance(static_cast<Heading>(heading), tp.exit) * bend);

      left = std::max<int32_t>(left, -p.dx);
      right = std::max<int32_t>(right, p.dx);
      up = std::max<int32_t>(up, -p.dy);
      down = std::max<int32_t>(down, p.dy);
      for (const CellOffset& c : p.swept) {
        left = std::max<int32_t>(left, -c.dx);
        right = std::max<int32_t>(right, c.dx);
        up = std::max<int32_t>(up, -c.dy);
        down = std::max<int32_t>(down, c.dy);
      }

      // The normalized cell sequence: the origin first, the end last.
      std::vector<CellOffset> cellsOfMove;
      const bool sweepsOrigin = !p.swept.empty() && p.swept.front().dx == 0 &&
                                p.swept.front().dy == 0;
      if (!sweepsOrigin) {
        cellsOfMove.push_back({0, 0});
      }
      for (const CellOffset& c : p.swept) {
        cellsOfMove.push_back(c);
      }
      bool appended = false;
      if (cellsOfMove.back().dx != p.dx || cellsOfMove.back().dy != p.dy) {
        cellsOfMove.push_back({p.dx, p.dy});
        appended = true;
      }
      tp.sweepsOrigin = sweepsOrigin ? 1 : 0;
      tp.endExtra = appended ? 0 : 1;
      reversed_[tp.exit].push_back(
          {.dx = p.dx,
           .dy = p.dy,
           .heading = static_cast<uint8_t>(heading),
           .cells = std::vector<CellOffset>(cellsOfMove.begin() + 1,
                                            cellsOfMove.end())});
      if (cellsOfMove.size() > MAX_TRIE_DEPTH) {
        throw std::invalid_argument(
            "a primitive sweeps more cells than the search tables hold");
      }

      uint32_t parent = 0xFFFFFFFFU;
      for (std::size_t k = 1; k < cellsOfMove.size(); ++k) {
        const CellOffset& c = cellsOfMove[k];
        if (c.dx < -127 || c.dx > 127 || c.dy < -127 || c.dy > 127) {
          throw std::invalid_argument(
              "a primitive reaches further than the search tables hold");
        }
        const auto dx = static_cast<int8_t>(c.dx);
        const auto dy = static_cast<int8_t>(c.dy);
        uint32_t child = 0xFFFFFFFFU;
        const auto& siblings =
            (parent == 0xFFFFFFFFU) ? roots : nodes[parent].children;
        for (const uint32_t candidate : siblings) {
          if (nodes[candidate].dx == dx && nodes[candidate].dy == dy) {
            child = candidate;
            break;
          }
        }
        if (child == 0xFFFFFFFFU) {
          child = static_cast<uint32_t>(nodes.size());
          TempNode node;
          node.dx = dx;
          node.dy = dy;
          nodes.push_back(node);
          ((parent == 0xFFFFFFFFU) ? roots : nodes[parent].children)
              .push_back(child);
        }
        nodes[child].primitives |= static_cast<uint16_t>(1U << li);
        if (k + 1 == cellsOfMove.size()) {
          if (nodes[child].completes != NO_PRIMITIVE) {
            throw std::invalid_argument(
                "two primitives of a heading end on the same cell");
          }
          nodes[child].completes = static_cast<uint8_t>(li);
        }
        parent = child;
      }
      tprims.push_back(tp);
      tpaths.emplace_back(cellsOfMove.begin() + 1, cellsOfMove.end());
    }

    if (std::max({left, right, up, down}) > static_cast<int32_t>(WINDOW_PAD)) {
      throw std::invalid_argument(
          "a primitive reaches farther than the search window pads");
    }
    marginLeft_[heading] = static_cast<uint32_t>(left);
    marginRight_[heading] = static_cast<uint32_t>(right);
    marginUp_[heading] = static_cast<uint32_t>(up);
    marginDown_[heading] = static_cast<uint32_t>(down);

    // Emit the trie in preorder with the subtree size as skip.
    const auto emit = [&](const auto& self, const uint32_t n,
                          const uint32_t depth) -> uint32_t {
      const auto mine = static_cast<uint32_t>(tflat.size());
      TrieNode node;
      node.dx = nodes[n].dx;
      node.dy = nodes[n].dy;
      node.linear = (static_cast<int32_t>(nodes[n].dy) * w) + nodes[n].dx;
      node.primitives = nodes[n].primitives;
      node.completes = nodes[n].completes;
      node.depth = static_cast<uint8_t>(depth);
      tflat.push_back(node);
      uint32_t size = 1;
      for (const uint32_t child : nodes[n].children) {
        size += self(self, child, depth + 1);
      }
      tflat[mine].skip = static_cast<uint16_t>(size);
      return size;
    };
    tflat.reserve(nodes.size());
    for (const uint32_t root : roots) {
      emit(emit, root, 0);
    }
    uint32_t completed = 0;
    for (const TrieNode& tn : tflat) {
      if (tn.completes != NO_PRIMITIVE) {
        completionOrder_[heading][completed++] = tn.completes;
      }
    }
    allPrimitives_[heading] = 0;
    axisPrimitives_[heading] = 0;
    for (std::size_t li = 0; li < tprims.size(); ++li) {
      allPrimitives_[heading] |= static_cast<uint16_t>(1U << li);
      if ((tprims[li].exit & 1U) == 0U) {
        axisPrimitives_[heading] |= static_cast<uint16_t>(1U << li);
      }
      for (std::size_t lj = 0; lj < li; ++lj) {
        if (tprims[lj].endDx == tprims[li].endDx &&
            tprims[lj].endDy == tprims[li].endDy &&
            tprims[lj].exit == tprims[li].exit) {
          distinct = false;
        }
      }
    }
  }
  distinctEnds_ = distinct;
  // The longest way along the cells of a move from its origin, with the
  // steps of the distance field. A trie node lists its cell as an offset
  // from the origin, and its parent is the node before it at one depth
  // less; the roots follow the origin.
  moveReach_ = 0;
  for (const auto& tflat : trie_) {
    std::array<std::array<int32_t, 3>, MAX_TRIE_DEPTH + 2> along{};
    for (const TrieNode& tn : tflat) {
      const auto& before = along[tn.depth];
      const int32_t sx = std::abs(int32_t{tn.dx} - before[0]);
      const int32_t sy = std::abs(int32_t{tn.dy} - before[1]);
      if (std::max(sx, sy) != 1) {
        // Not a step of the field: no bound on the cells a move reads.
        moveReach_ = NO_MOVE_REACH;
        break;
      }
      const auto way = before[2] + static_cast<int32_t>((sx != 0 && sy != 0)
                                                            ? DIAGONAL_COST
                                                            : STRAIGHT_COST);
      along[tn.depth + 1U] = {tn.dx, tn.dy, way};
      moveReach_ = std::max(moveReach_, static_cast<uint32_t>(way));
    }
    if (moveReach_ == NO_MOVE_REACH) {
      break;
    }
  }
  relinkTables(static_cast<uint32_t>(w));
  tablesValid_ = true;
}

void DubinsRouter::relinkTables(const uint32_t stride) {
  const auto s = static_cast<int32_t>(stride);
  for (uint32_t heading = 0; heading < NUM_HEADINGS; ++heading) {
    for (TrieNode& tn : trie_[heading]) {
      tn.linear = (int32_t{tn.dy} * s) + tn.dx;
    }
    auto& linear = pathLinear_[heading];
    linear.clear();
    auto& tprims = triePrimitives_[heading];
    for (std::size_t li = 0; li < tprims.size(); ++li) {
      TriePrimitive& p = tprims[li];
      p.endLinear = (int32_t{p.endDy} * s) + p.endDx;
      p.endState = (p.endLinear * static_cast<int32_t>(NUM_HEADINGS)) + p.exit;
      p.pathBegin = static_cast<uint16_t>(linear.size());
      for (const CellOffset& c : triePaths_[heading][li]) {
        linear.push_back((int32_t{c.dy} * s) + c.dx);
      }
      p.pathLength = static_cast<uint16_t>(triePaths_[heading][li].size());
    }
  }
#if MQT_SCPD_ROUTING_LANES
  for (uint32_t heading = 0; heading < NUM_HEADINGS; ++heading) {
    LaneTable& table = lanes_[heading];
    table = LaneTable{};
    const auto& tprims = triePrimitives_[heading];
    if (tprims.size() > LaneTable::LANES) {
      continue;
    }
    // Lane k holds the primitive the trie completes k-th, so that the lanes
    // push in the order of the walk.
    std::vector<CellOffset> slots;
    bool fits = true;
    for (std::size_t lane = 0; lane < tprims.size() && fits; ++lane) {
      const uint32_t li = completionOrder_[heading][lane];
      const TriePrimitive& p = tprims[li];
      table.endLinear[lane] = p.endLinear;
      table.endState[lane] = p.endState;
      table.endDx[lane] = p.endDx;
      table.endDy[lane] = p.endDy;
      table.exitBit[lane] = uint64_t{1} << (ALLOWED_SHIFT + p.exit);
      table.costBend[lane] = p.costBend;
      table.exit[lane] = p.exit;
      table.turn[lane] = p.turn;
      table.endWeight[lane] = 1U + p.endExtra;
      table.wireWeight[lane] = 1U + p.sweptCount;
      table.origin[lane] = p.sweepsOrigin != 0U ? ~0U : 0U;
      table.move[lane] = SearchScratch::packMove(p.id, heading);
      if (((allPrimitives_[heading] >> li) & 1U) != 0U) {
        table.all |= static_cast<uint8_t>(1U << lane);
      }
      if (((axisPrimitives_[heading] >> li) & 1U) != 0U) {
        table.axis |= static_cast<uint8_t>(1U << lane);
      }
      const auto& path = triePaths_[heading][li];
      for (std::size_t j = 0; j + 1 < path.size(); ++j) {
        const auto found =
            std::ranges::find_if(slots, [&](const CellOffset& c) {
              return c.dx == path[j].dx && c.dy == path[j].dy;
            });
        const auto slot = static_cast<uint32_t>(found - slots.begin());
        if (found == slots.end()) {
          if (slots.size() == LaneTable::SLOTS) {
            fits = false;
            break;
          }
          slots.push_back(path[j]);
        }
        auto& weight = table.weights[slot / 4][(lane * 4) + (slot % 4)];
        // The weights enter the sum as signed bytes.
        if (weight == std::numeric_limits<int8_t>::max()) {
          fits = false;
          break;
        }
        table.swept[lane] |= 1U << slot;
        ++weight;
      }
    }
    if (!fits) {
      table = LaneTable{};
      continue;
    }
    table.slots = static_cast<uint32_t>(slots.size());
    for (std::size_t slot = 0; slot < slots.size(); ++slot) {
      table.slotLinear[slot] = (int32_t{slots[slot].dy} * s) + slots[slot].dx;
    }
    table.fits = true;
  }
#endif
  trieStride_ = stride;
}

void DubinsRouter::prefetchMoves(const uint32_t index) const {
  const std::size_t local = index / NUM_HEADINGS;
  const std::size_t cells = static_cast<std::size_t>(boxW_) * boxH_;
  for (const TriePrimitive& p : triePrimitives_[index & 7U]) {
    // A move that leaves the window wraps to a large index and is skipped.
    const std::size_t end =
        local +
        static_cast<std::size_t>(static_cast<std::ptrdiff_t>(p.endLinear));
    if (end < cells) {
      prefetchForRead(records_.data() + end);
      prefetchForRead(scratch_.costs() + (end * NUM_HEADINGS) + p.exit);
    }
  }
}

// --- Distance field
// --------------------------------------------------------------

void DubinsRouter::beginDistanceField(const uint32_t tx, const uint32_t ty,
                                      const bool orthogonal) {
  fieldValid_ = false;
  fieldQueued_ = 0;
  fieldLevel_ = 0;
  if (corridor_ == nullptr || tx >= width_ || ty >= height_) {
    return;
  }
  // Stamp 0 means never written; the stamps run 1 to 1023, then the records
  // are cleared once.
  if (++fieldStamp_ >= (1U << (32U - FIELD_DISTANCE_BITS))) {
    std::fill(records_.begin(), records_.end(), CellRecord{});
    fieldStamp_ = 1;
  }
  for (auto& bucket : fieldBuckets_) {
    bucket.clear();
  }
  fieldOrthogonal_ = orthogonal;
  fieldValid_ = true;
  const std::size_t targetCell = (static_cast<std::size_t>(ty) * width_) + tx;
  if (corridor_->test(targetCell)) {
    // A closed target has no record, so no cell has one: the search finds
    // nothing to expand.
    return;
  }
  CellRecord& r = records_[localCell(tx, ty)];
  r.field = fieldStamp_ << FIELD_DISTANCE_BITS;
  r.wire = wire_ != nullptr ? (*wire_)[targetCell] : uint16_t{0};
  r.penalty = static_[targetCell];
  r.allowed = orthogonal ? allowedMaskAt(tx, ty, targetCell) : uint8_t{0xFF};
  fieldBuckets_[0].push_back((ty << 16U) | tx);
  fieldQueued_ = 1;
}

void DubinsRouter::extendDistanceField(const uint32_t limit,
                                       const CellRecord* until) {
  if (fieldQueued_ == 0) {
    return;
  }
  const uint32_t stampHigh = fieldStamp_ << FIELD_DISTANCE_BITS;
  const bool orthogonal = fieldOrthogonal_;
  const grid::BitGrid& corridor = *corridor_;
  CellRecord* records = records_.data();
  const uint8_t* statics = static_.data();
  const uint16_t* wire = wire_ != nullptr ? wire_->data() : nullptr;
  // A record is written whole when its cell is first reached, and only its
  // distance when a shorter way to the cell turns up.
  const auto touch = [&](const std::size_t index, const uint32_t x,
                         const uint32_t y, const uint32_t distance) {
    CellRecord& r = records[localCell(x, y)];
    if ((r.field >> FIELD_DISTANCE_BITS) == fieldStamp_) {
      if ((r.field & FIELD_DISTANCE_MASK) <= distance) {
        return false;
      }
      r.field = stampHigh | distance;
      return true;
    }
    r.field = stampHigh | distance;
    r.wire = wire != nullptr ? wire[index] : uint16_t{0};
    r.penalty = statics[index];
    r.allowed = orthogonal ? allowedMaskAt(x, y, index) : uint8_t{0xFF};
    return true;
  };
  // The eight neighbours of a cell in the order the loops below visit
  // them, row by row: the step in the grid, in the records and in a packed
  // cell, and the weight.
  const auto gridRow = static_cast<std::ptrdiff_t>(width_);
  const auto boxRow = static_cast<std::ptrdiff_t>(boxW_);
  const std::array<std::ptrdiff_t, 8> gridStep{
      -gridRow - 1, -gridRow, -gridRow + 1, -1, 1,
      gridRow - 1,  gridRow,  gridRow + 1};
  const std::array<std::ptrdiff_t, 8> recordStep{
      -boxRow - 1, -boxRow, -boxRow + 1, -1, 1, boxRow - 1, boxRow, boxRow + 1};
  constexpr std::array<int32_t, 8> PACKED_STEP{
      -(1 << 16) - 1, -(1 << 16), -(1 << 16) + 1, -1, 1,
      (1 << 16) - 1,  1 << 16,    (1 << 16) + 1};
  constexpr std::array<uint32_t, 8> WEIGHT{
      DIAGONAL_COST, STRAIGHT_COST, DIAGONAL_COST, STRAIGHT_COST,
      STRAIGHT_COST, DIAGONAL_COST, STRAIGHT_COST, DIAGONAL_COST};
  std::size_t pending = fieldQueued_;
  uint32_t d = fieldLevel_;
  while (pending != 0 && d <= limit) {
    auto& bucket = fieldBuckets_[d % FIELD_BUCKETS];
    while (!bucket.empty()) {
      const uint32_t packed = bucket.back();
      bucket.pop_back();
      --pending;
      const uint32_t x = packed & 0xFFFFU;
      const uint32_t y = packed >> 16U;
      CellRecord* here = records + localCell(x, y);
      if ((here->field & FIELD_DISTANCE_MASK) != d) {
        continue;
      }
      if (x >= 1 && x + 1 < width_ && y >= 1 && y + 1 < height_) {
        // Away from the border of the grid every neighbour lies in the
        // window, which pads the open cells. A neighbour with a record of
        // this field is open; only one without is looked up in the
        // corridor.
        const std::size_t index = (static_cast<std::size_t>(y) * width_) + x;
        for (std::size_t k = 0; k < 8; ++k) {
          const uint32_t nextDistance =
              std::min(d + WEIGHT[k], FIELD_DISTANCE_MASK);
          CellRecord& r = here[recordStep[k]];
          if ((r.field >> FIELD_DISTANCE_BITS) == fieldStamp_) {
            if ((r.field & FIELD_DISTANCE_MASK) <= nextDistance) {
              continue;
            }
            r.field = stampHigh | nextDistance;
          } else {
            const auto nIndex = static_cast<std::size_t>(
                static_cast<std::ptrdiff_t>(index) + gridStep[k]);
            if (corridor.test(nIndex)) {
              continue;
            }
            r.field = stampHigh | nextDistance;
            r.wire = wire != nullptr ? wire[nIndex] : uint16_t{0};
            r.penalty = statics[nIndex];
            r.allowed =
                orthogonal
                    ? allowedMaskAt(static_cast<uint32_t>(nIndex % width_),
                                    static_cast<uint32_t>(nIndex / width_),
                                    nIndex)
                    : uint8_t{0xFF};
          }
          fieldBuckets_[nextDistance % FIELD_BUCKETS].push_back(
              static_cast<uint32_t>(static_cast<int32_t>(packed) +
                                    PACKED_STEP[k]));
          ++pending;
        }
        continue;
      }
      const uint32_t x0 = (x == 0) ? 0 : x - 1;
      const uint32_t x1 = (x + 1 >= width_) ? width_ - 1 : x + 1;
      const uint32_t y0 = (y == 0) ? 0 : y - 1;
      const uint32_t y1 = (y + 1 >= height_) ? height_ - 1 : y + 1;
      for (uint32_t ny = y0; ny <= y1; ++ny) {
        const std::size_t row = static_cast<std::size_t>(ny) * width_;
        for (uint32_t nx = x0; nx <= x1; ++nx) {
          if (nx == x && ny == y) {
            continue;
          }
          const std::size_t nIndex = row + nx;
          if (corridor.test(nIndex)) {
            continue;
          }
          const uint32_t weight =
              (nx != x && ny != y) ? DIAGONAL_COST : STRAIGHT_COST;
          uint32_t nextDistance = d + weight;
          if (nextDistance > FIELD_DISTANCE_MASK) {
            nextDistance = FIELD_DISTANCE_MASK;
          }
          if (touch(nIndex, nx, ny, nextDistance)) {
            fieldBuckets_[nextDistance % FIELD_BUCKETS].push_back((ny << 16U) |
                                                                  nx);
            ++pending;
          }
        }
      }
    }
    ++d;
    if (until != nullptr &&
        (until->field >> FIELD_DISTANCE_BITS) == fieldStamp_) {
      break;
    }
  }
  fieldQueued_ = pending;
  fieldLevel_ = d;
}

void DubinsRouter::floodRecords() {
  if (fieldQueued_ == 0) {
    return;
  }
  const uint32_t stampHigh = fieldStamp_ << FIELD_DISTANCE_BITS;
  const bool orthogonal = fieldOrthogonal_;
  const grid::BitGrid& corridor = *corridor_;
  CellRecord* records = records_.data();
  const uint8_t* statics = static_.data();
  const uint16_t* wire = wire_ != nullptr ? wire_->data() : nullptr;
  const auto write = [&](CellRecord& r, const std::size_t index,
                         const uint32_t x, const uint32_t y) {
    r.field = stampHigh;
    r.wire = wire != nullptr ? wire[index] : uint16_t{0};
    r.penalty = statics[index];
    r.allowed = orthogonal ? allowedMaskAt(x, y, index) : uint8_t{0xFF};
  };
  // The cells queued so far, the target among them, stand on one stack: a
  // cell is written and stacked when it is first reached.
  auto& stack = fieldBuckets_[0];
  for (uint32_t b = 1; b < FIELD_BUCKETS; ++b) {
    stack.insert(stack.end(), fieldBuckets_[b].begin(), fieldBuckets_[b].end());
    fieldBuckets_[b].clear();
  }
  const auto gridRow = static_cast<std::ptrdiff_t>(width_);
  const auto boxRow = static_cast<std::ptrdiff_t>(boxW_);
  const std::array<std::ptrdiff_t, 8> gridStep{
      -gridRow - 1, -gridRow, -gridRow + 1, -1, 1,
      gridRow - 1,  gridRow,  gridRow + 1};
  const std::array<std::ptrdiff_t, 8> recordStep{
      -boxRow - 1, -boxRow, -boxRow + 1, -1, 1, boxRow - 1, boxRow, boxRow + 1};
  constexpr std::array<int32_t, 8> PACKED_STEP{
      -(1 << 16) - 1, -(1 << 16), -(1 << 16) + 1, -1, 1,
      (1 << 16) - 1,  1 << 16,    (1 << 16) + 1};
  while (!stack.empty()) {
    const uint32_t packed = stack.back();
    stack.pop_back();
    const uint32_t x = packed & 0xFFFFU;
    const uint32_t y = packed >> 16U;
    if (x >= 1 && x + 1 < width_ && y >= 1 && y + 1 < height_) {
      // Away from the border of the grid every neighbour lies in the
      // window, which pads the open cells.
      CellRecord* here = records + localCell(x, y);
      const std::size_t index = (static_cast<std::size_t>(y) * width_) + x;
      for (std::size_t k = 0; k < 8; ++k) {
        CellRecord& r = here[recordStep[k]];
        if ((r.field >> FIELD_DISTANCE_BITS) == fieldStamp_) {
          continue;
        }
        const auto nIndex = static_cast<std::size_t>(
            static_cast<std::ptrdiff_t>(index) + gridStep[k]);
        if (corridor.test(nIndex)) {
          continue;
        }
        write(r, nIndex, static_cast<uint32_t>(nIndex % width_),
              static_cast<uint32_t>(nIndex / width_));
        stack.push_back(static_cast<uint32_t>(static_cast<int32_t>(packed) +
                                              PACKED_STEP[k]));
      }
      continue;
    }
    const uint32_t x0 = (x == 0) ? 0 : x - 1;
    const uint32_t x1 = (x + 1 >= width_) ? width_ - 1 : x + 1;
    const uint32_t y0 = (y == 0) ? 0 : y - 1;
    const uint32_t y1 = (y + 1 >= height_) ? height_ - 1 : y + 1;
    for (uint32_t ny = y0; ny <= y1; ++ny) {
      const std::size_t row = static_cast<std::size_t>(ny) * width_;
      for (uint32_t nx = x0; nx <= x1; ++nx) {
        CellRecord& r = records[localCell(nx, ny)];
        if ((nx == x && ny == y) ||
            (r.field >> FIELD_DISTANCE_BITS) == fieldStamp_ ||
            corridor.test(row + nx)) {
          continue;
        }
        write(r, row + nx, nx, ny);
        stack.push_back((ny << 16U) | nx);
      }
    }
  }
  fieldQueued_ = 0;
}

bool DubinsRouter::fieldReaches(const uint32_t x, const uint32_t y) {
  const CellRecord& r = records_[localCell(x, y)];
  const std::size_t index = (static_cast<std::size_t>(y) * width_) + x;
  if ((r.field >> FIELD_DISTANCE_BITS) == fieldStamp_) {
    return true;
  }
  // A closed cell gets no record, and a whole field gives no more.
  if (fieldQueued_ == 0 || corridor_->test(index)) {
    return false;
  }
  extendDistanceField(UINT32_MAX, &r);
  return (r.field >> FIELD_DISTANCE_BITS) == fieldStamp_;
}

void DubinsRouter::settleMovesFrom(const uint32_t x, const uint32_t y) {
  if (moveReach_ == NO_MOVE_REACH) {
    extendDistanceField(UINT32_MAX);
    return;
  }
  // Every cell a move reads lies on the way from the origin along the
  // move's cells. Where they are all open, the field is at most
  // `moveReach_` higher at the cell than at the origin, or at the open cell
  // next to it the move enters first when the origin is closed (the source
  // of a search may lie on a closed cell). A distance that is still too
  // high only grows the field further.
  uint32_t from = 0;
  if (fieldReaches(x, y)) {
    from = records_[localCell(x, y)].field & FIELD_DISTANCE_MASK;
  } else {
    for (uint32_t ny = y - 1; ny != y + 2; ++ny) {
      for (uint32_t nx = x - 1; nx != x + 2; ++nx) {
        if (nx < width_ && ny < height_ && (nx != x || ny != y) &&
            fieldReaches(nx, ny)) {
          from = std::max(from, records_[localCell(nx, ny)].field &
                                    FIELD_DISTANCE_MASK);
        }
      }
    }
  }
  const uint32_t limit = from + moveReach_;
  if (limit >= fieldLevel_) {
    extendDistanceField(limit);
  }
}

// --- States and paths
// ----------------------------------------------------------

PathPoint DubinsRouter::unpackState(const uint32_t index) const {
  const auto heading = static_cast<Heading>(index & 7U);
  return {.x = scratch_.cellX(index),
          .y = scratch_.cellY(index),
          .heading = heading,
          .primitive = 0};
}

void DubinsRouter::windowSearch(const PathPoint& source,
                                const PathPoint& target) {
  const std::size_t n = cells();
  if (records_.size() != n) {
    grid::allocateOnHugePages(records_, n);
    fieldStamp_ = 0;
  }
  // The box of the cells the corridor leaves open.
  std::size_t minX = width_;
  std::size_t maxX = 0;
  std::size_t minY = height_;
  std::size_t maxY = 0;
  if (corridor_ != nullptr) {
    const auto& words = corridor_->words();
    for (std::size_t at = 0; at < words.size(); ++at) {
      uint64_t open = ~words[at];
      if (open == 0) {
        continue;
      }
      const std::size_t first = at * 64;
      const std::size_t rowStart = first / width_;
      if (rowStart == (first + 63) / width_) {
        // The word lies within one row: its first and last open bit bound
        // it.
        const std::size_t low =
            first + static_cast<std::size_t>(std::countr_zero(open)) -
            (rowStart * width_);
        const std::size_t high =
            first + 63 - static_cast<std::size_t>(std::countl_zero(open)) -
            (rowStart * width_);
        minX = std::min(minX, low);
        maxX = std::max(maxX, high);
        minY = std::min(minY, rowStart);
        maxY = std::max(maxY, rowStart);
        continue;
      }
      while (open != 0) {
        const auto bit = static_cast<unsigned>(std::countr_zero(open));
        open &= open - 1;
        const std::size_t index = first + bit;
        if (index >= n) {
          break;
        }
        const std::size_t x = index % width_;
        const std::size_t y = index / width_;
        minX = std::min(minX, x);
        maxX = std::max(maxX, x);
        minY = std::min(minY, y);
        maxY = std::max(maxY, y);
      }
    }
  }
  // The ends of the search lie in the box whether or not they are open.
  for (const PathPoint* p : {&source, &target}) {
    if (p->x < width_ && p->y < height_) {
      minX = std::min<std::size_t>(minX, p->x);
      maxX = std::max<std::size_t>(maxX, p->x);
      minY = std::min<std::size_t>(minY, p->y);
      maxY = std::max<std::size_t>(maxY, p->y);
    }
  }
  if (minX > maxX) {
    minX = 0;
    maxX = 0;
    minY = 0;
    maxY = 0;
  }
  // Grown by the reach of a move on every side, within the grid.
  boxX0_ = static_cast<uint32_t>(minX >= WINDOW_PAD ? minX - WINDOW_PAD : 0);
  boxY0_ = static_cast<uint32_t>(minY >= WINDOW_PAD ? minY - WINDOW_PAD : 0);
  const auto x1 = static_cast<uint32_t>(
      std::min<std::size_t>(maxX + WINDOW_PAD, width_ - 1));
  const auto y1 = static_cast<uint32_t>(
      std::min<std::size_t>(maxY + WINDOW_PAD, height_ - 1));
  boxW_ = x1 - boxX0_ + 1;
  boxH_ = y1 - boxY0_ + 1;
  scratch_.setWindow(boxX0_, boxY0_, boxW_, boxH_);
  if (trieStride_ != boxW_) {
    relinkTables(boxW_);
  }
}

uint8_t DubinsRouter::allowedMaskAt(const uint32_t x, const uint32_t y,
                                    const std::size_t index) const {
  if (!exemptCells_.empty() && exempt_[index] != 0U) {
    return 0xFFU;
  }
  uint8_t mask = 0xFFU;
  if (crossingSideActive_) {
    const uint8_t side = crossingSide_[index];
    if (side != 0U) {
      if ((side & SIDE_STRAIGHT) == 0U) {
        return 0U;
      }
      mask = static_cast<uint8_t>(1U << (side & 7U));
    }
  }
  return static_cast<uint8_t>(mask & constraints_.allowedHeadings(x, y));
}

uint32_t DubinsRouter::parentState(const uint32_t index) const {
  const Heading parentHeading = scratch_.parentHeading(index);
  const Primitive* primitive =
      primitives_->find(parentHeading, scratch_.primitive(index));
  const int32_t dx = primitive != nullptr ? primitive->dx : 0;
  const int32_t dy = primitive != nullptr ? primitive->dy : 0;
  const PathPoint c = unpackState(index);
  const auto px = static_cast<uint32_t>(static_cast<int32_t>(c.x) - dx);
  const auto py = static_cast<uint32_t>(static_cast<int32_t>(c.y) - dy);
  return stateIndex(px, py, parentHeading);
}

Path DubinsRouter::reconstruct(const uint32_t goalIndex,
                               const uint32_t startIndex) const {
  Path path;
  uint32_t current = goalIndex;
  path.push_back(unpackState(current));
  while (current != startIndex) {
    const uint32_t parentIndex = parentState(current);
    const uint16_t edge = scratch_.primitive(current);
    PathPoint parent = unpackState(parentIndex);
    if (const Primitive* primitive = primitives_->find(parent.heading, edge)) {
      std::vector<PathPoint> segment;
      segment.reserve(primitive->swept.size());
      for (const CellOffset& off : primitive->swept) {
        segment.push_back({.x = static_cast<uint32_t>(
                               static_cast<int64_t>(parent.x) + off.dx),
                           .y = static_cast<uint32_t>(
                               static_cast<int64_t>(parent.y) + off.dy),
                           .heading = parent.heading,
                           .primitive = edge});
      }
      std::reverse(segment.begin(), segment.end());
      for (const PathPoint& c : segment) {
        if (!c.samePlace(path.back())) {
          path.push_back(c);
        }
      }
    }
    parent.primitive = edge;
    current = parentIndex;
    if (!parent.samePlace(path.back())) {
      path.push_back(parent);
    }
  }
  std::reverse(path.begin(), path.end());
  // The goal state itself belongs to the target stub.
  if (!path.empty()) {
    path.pop_back();
  }
  return path;
}

PathPoint DubinsRouter::sanitize(const PathPoint point,
                                 const bool isTarget) const {
  const int64_t length =
      isTarget ? static_cast<int64_t>(params_.endStraightLength)
               : -static_cast<int64_t>(params_.startStraightLength);
  const HeadingVector v = headingVector(point.heading);
  // The source moves along its heading, the target back along its heading.
  return {.x = static_cast<uint32_t>(static_cast<int64_t>(point.x) -
                                     (v.dx * length)),
          .y = static_cast<uint32_t>(static_cast<int64_t>(point.y) -
                                     (v.dy * length)),
          .heading = static_cast<Heading>(point.heading & 7U),
          .primitive = 0};
}

Path DubinsRouter::straightStub(const PathPoint point, const bool isTarget,
                                const uint32_t length) const {
  const int64_t signedLength =
      isTarget ? static_cast<int64_t>(length) : -static_cast<int64_t>(length);
  const HeadingVector v = headingVector(point.heading);
  const uint16_t straight = primitives_->straight(point.heading);
  Path stub;
  for (int64_t i = 0; i <= std::abs(signedLength); ++i) {
    const int64_t step = (signedLength < 0) ? i : -i;
    stub.push_back({.x = static_cast<uint32_t>(static_cast<int64_t>(point.x) +
                                               (v.dx * step)),
                    .y = static_cast<uint32_t>(static_cast<int64_t>(point.y) +
                                               (v.dy * step)),
                    .heading = static_cast<Heading>(point.heading & 7U),
                    .primitive = straight});
  }
  return stub;
}

Path DubinsRouter::assemble(Path searched, const PathPoint& source,
                            const PathPoint& target) const {
  if (searched.empty()) {
    return searched;
  }
  const Path head = straightStub(source, false, params_.startStraightLength);
  Path tail = straightStub(target, true, params_.endStraightLength);
  std::reverse(tail.begin(), tail.end());
  Path path;
  path.reserve(head.size() + searched.size() + tail.size());
  path.insert(path.end(), head.begin(), head.end());
  // The head ends on the cell the search started from, so that cell would
  // otherwise appear twice and every consumer would have to step over a
  // move of no length.
  auto first = searched.begin();
  if (!path.empty() && first != searched.end() &&
      first->samePlace(path.back())) {
    ++first;
  }
  path.insert(path.end(), first, searched.end());
  path.insert(path.end(), tail.begin(), tail.end());
  return path;
}

bool DubinsRouter::targetBoxedIn(const RoutingObjective& objective,
                                 const bool onlyStraight) {
  const PathPoint& source = objective.source;
  const PathPoint& target = objective.target;
  const uint32_t sourceIndex = stateIndex(source.x, source.y, source.heading);
  const uint32_t targetIndex = stateIndex(target.x, target.y, target.heading);
  if (sourceIndex == targetIndex) {
    return false;
  }
  const auto inWindow = [&](const int64_t x, const int64_t y) {
    return x >= boxX0_ && y >= boxY0_ && x < boxX0_ + boxW_ &&
           y < boxY0_ + boxH_;
  };
  // A cell a move may use: within the window, and reached by the field.
  // Every cell a move from a reached state touches lies within the window,
  // so a cell outside it belongs to no move the search makes.
  const auto usable = [&](const int64_t x, const int64_t y) {
    if (!inWindow(x, y)) {
      return false;
    }
    const auto cx = static_cast<uint32_t>(x);
    const auto cy = static_cast<uint32_t>(y);
    return (records_[localCell(cx, cy)].field >> FIELD_DISTANCE_BITS) ==
               fieldStamp_ ||
           fieldReaches(cx, cy);
  };
  // The states the walk reached, as a bit per state of the window. The bits
  // are cleared again when the walk ends, so that a walk costs the states it
  // reached and not the window.
  const std::size_t words =
      ((static_cast<std::size_t>(boxW_) * boxH_ * NUM_HEADINGS) + 63) / 64;
  if (probeSeen_.size() < words) {
    probeSeen_.resize(words, 0);
  }
  probeQueue_.clear();
  const auto reach = [&](const uint32_t index) {
    uint64_t& word = probeSeen_[index >> 6U];
    const uint64_t bit = uint64_t{1} << (index & 63U);
    if ((word & bit) != 0U) {
      return;
    }
    word |= bit;
    probeQueue_.push_back(index);
  };
  const auto finish = [&](const bool boxedIn) {
    for (const uint32_t index : probeQueue_) {
      probeSeen_[index >> 6U] = 0;
    }
    return boxedIn;
  };
  reach(targetIndex);
  for (std::size_t head = 0; head < probeQueue_.size(); ++head) {
    if (head >= PROBE_STATES) {
      return finish(false);
    }
    const uint32_t index = probeQueue_[head];
    const uint32_t exit = index & 7U;
    // Under `onlyStraight` no move exits on an odd heading, so a state on
    // one is reached by no move.
    if (onlyStraight && (exit & 1U) != 0U) {
      continue;
    }
    const auto x = static_cast<int64_t>(scratch_.cellX(index));
    const auto y = static_cast<int64_t>(scratch_.cellY(index));
    for (const ReversedMove& move : reversed_[exit]) {
      const int64_t fromX = x - move.dx;
      const int64_t fromY = y - move.dy;
      if (!inWindow(fromX, fromY)) {
        continue;
      }
      bool open = true;
      for (const CellOffset& cell : move.cells) {
        if (!usable(fromX + cell.dx, fromY + cell.dy)) {
          open = false;
          break;
        }
      }
      if (!open) {
        continue;
      }
      const uint32_t fromIndex =
          stateIndex(static_cast<uint32_t>(fromX), static_cast<uint32_t>(fromY),
                     static_cast<Heading>(move.heading));
      if (fromIndex == sourceIndex) {
        return finish(false);
      }
      reach(fromIndex);
    }
  }
  return finish(true);
}

template <typename Search> Path DubinsRouter::guarded(Search&& search) {
  Path path = search();
  if (path.empty()) {
    return path;
  }
  if (!pathSelfIntersects(path, width_, height_, loopScratch_)) {
    return path;
  }
  // The same empty path a search that finds nothing returns: every caller
  // handles it, and a silent short is worse than a visible failure.
  ++loopGuardRejections_;
  return {};
}

// --- The incumbent bound
// -------------------------------------------------------------

template <bool USE_PENALTY, bool ORTHOGONAL>
uint32_t DubinsRouter::priceOfIncumbent(const RoutingObjective& objective,
                                        const bool onlyStraight) {
  if (incumbent_ == nullptr || maxTurns_ >= 0) {
    return NO_BOUND;
  }
  const Path& way = *incumbent_;
  const PathPoint& from = objective.source;
  const PathPoint& to = objective.target;
  const auto inWindow = [&](const uint32_t x, const uint32_t y) {
    return x >= boxX0_ && x < boxX0_ + boxW_ && y >= boxY0_ &&
           y < boxY0_ + boxH_;
  };
  // Whether a move on `heading` may use the cell of a record: one the
  // search can use, and under the orthogonal rules one that heading may
  // cross.
  const auto open = [&](const CellRecord& r, const uint32_t heading) {
    if ((r.field >> FIELD_DISTANCE_BITS) != fieldStamp_) {
      return false;
    }
    if constexpr (ORTHOGONAL) {
      return ((r.allowed >> heading) & 1U) != 0U;
    } else {
      return true;
    }
  };
  // The way's point at the source of the search.
  std::size_t k = 0;
  while (k < way.size() && !(way[k].x == from.x && way[k].y == from.y &&
                             (way[k].heading & 7U) == (from.heading & 7U))) {
    ++k;
  }
  if (k == way.size()) {
    return NO_BOUND;
  }
  uint32_t x = from.x;
  uint32_t y = from.y;
  uint32_t heading = from.heading & 7U;
  uint64_t price = 0;
  const CellRecord* records = records_.data();
  while (!(x == to.x && y == to.y && heading == (to.heading & 7U))) {
    // The move the way makes from this state: the primitive of the heading
    // whose cells the way visits next, in order. Two primitives can share a
    // prefix of cells; the one the way's next point names wins, and either
    // gives a way the search could take, which is all a bound needs.
    const auto& tprims = triePrimitives_[heading];
    const auto& tpaths = triePaths_[heading];
    std::size_t taken = tprims.size();
    for (std::size_t li = 0; li < tprims.size(); ++li) {
      const auto& cells = tpaths[li];
      if (k + cells.size() >= way.size()) {
        continue;
      }
      bool matches = true;
      for (std::size_t j = 0; j < cells.size() && matches; ++j) {
        const PathPoint& point = way[k + 1 + j];
        matches = static_cast<int64_t>(point.x) ==
                      static_cast<int64_t>(x) + cells[j].dx &&
                  static_cast<int64_t>(point.y) ==
                      static_cast<int64_t>(y) + cells[j].dy;
      }
      if (matches &&
          (way[k + cells.size()].heading & 7U) == (tprims[li].exit & 7U)) {
        if (taken == tprims.size() || tprims[li].id == way[k + 1].primitive) {
          taken = li;
        }
      }
    }
    if (taken == tprims.size()) {
      return NO_BOUND;
    }
    const TriePrimitive& p = tprims[taken];
    if (onlyStraight && (p.exit & 1U) != 0U) {
      return NO_BOUND;
    }
    uint32_t sum = 0;
    const CellRecord* end = nullptr;
    for (const CellOffset& c : tpaths[taken]) {
      const auto cx = static_cast<uint32_t>(static_cast<int64_t>(x) + c.dx);
      const auto cy = static_cast<uint32_t>(static_cast<int64_t>(y) + c.dy);
      if (cx >= width_ || cy >= height_ || !inWindow(cx, cy) ||
          !fieldReaches(cx, cy)) {
        return NO_BOUND;
      }
      const CellRecord& r = records[localCell(cx, cy)];
      if (!open(r, heading)) {
        return NO_BOUND;
      }
      sum += r.penalty;
      end = &r;
    }
    if (end == nullptr) {
      return NO_BOUND;
    }
    if constexpr (ORTHOGONAL) {
      if (exitCheck_ && ((end->allowed >> (p.exit & 7U)) & 1U) == 0U) {
        return NO_BOUND;
      }
    }
    uint32_t penaltyTerm = 0;
    if constexpr (USE_PENALTY) {
      if (p.sweepsOrigin != 0U) {
        sum += static_[(static_cast<std::size_t>(y) * width_) + x];
      }
      if (p.endExtra != 0U) {
        sum += end->penalty;
      }
      penaltyTerm =
          PENALTY_SCALE * (sum + (uint32_t{end->wire} * (1U + p.sweptCount)));
    }
    price += p.costBend + penaltyTerm;
    if (price >= NO_BOUND) {
      return NO_BOUND;
    }
    k += tpaths[taken].size();
    x = static_cast<uint32_t>(static_cast<int64_t>(x) + p.endDx);
    y = static_cast<uint32_t>(static_cast<int64_t>(y) + p.endDy);
    heading = p.exit & 7U;
  }
  return static_cast<uint32_t>(price);
}

// --- The free search
// -------------------------------------------------------------

Path DubinsRouter::route(const RoutingObjective& objective,
                         const bool usePenalty, const bool onlyStraight) {
  if (corridor_ == nullptr) {
    throw std::logic_error("route needs an attached corridor");
  }
  if (usePenalty && wire_ == nullptr) {
    throw std::logic_error(
        "routing with penalties needs an attached wire proximity");
  }
  lastCost_ = 0;
  expansions_ = 0;
  RoutingObjective moved;
  moved.source = sanitize(objective.source, false);
  moved.target = sanitize(objective.target, true);
  if (!inGrid(moved.source) || !inGrid(moved.target)) {
    return {};
  }
  const bool turnBounded = maxTurns_ >= 0 || turnLowerBound_;
  return guarded([&] {
    if (turnBounded) {
      return usePenalty
                 ? searchFree<true, true>(moved, objective.source,
                                          objective.target, onlyStraight)
                 : searchFree<false, true>(moved, objective.source,
                                           objective.target, onlyStraight);
    }
    return usePenalty
               ? searchFree<true, false>(moved, objective.source,
                                         objective.target, onlyStraight)
               : searchFree<false, false>(moved, objective.source,
                                          objective.target, onlyStraight);
  });
}

template <bool USE_PENALTY, bool TURNS>
Path DubinsRouter::searchFree(const RoutingObjective& objective,
                              const PathPoint& source, const PathPoint& target,
                              const bool onlyStraight) {
  buildTables();
  for (uint32_t a = 0; a < NUM_HEADINGS; ++a) {
    bendLb_[a] = bendLowerBound_ ? headingDistance(static_cast<Heading>(a),
                                                   objective.target.heading) *
                                       params_.bendPenalty
                                 : 0U;
  }
  turnGoals_.clear();
  if (turnLowerBound_) {
    turnGoals_.push_back(objective.target);
  }
  windowSearch(objective.source, objective.target);
  // The field gives every cell the search can use its record, and the
  // heuristic when the field is the heuristic. It grows as the search
  // expands states: see `settleMovesFrom`.
  beginDistanceField(objective.target.x, objective.target.y, false);
  if (!fieldValid_) {
    return {};
  }
  // Under a turn bound the search reports what the bound cut off, which
  // only the search can tell.
  if (maxTurns_ < 0 && turnGoals_.empty() &&
      targetBoxedIn(objective, onlyStraight)) {
    return {};
  }
  const bool useField = heuristic_ == Heuristic::DistanceField;
  // With the field as heuristic, the states whose moves stay in the grid
  // take the expansion without the trie walk; under a turn bound only the
  // lanes keep the bound.
  const bool interior =
      distinctEnds_ && useField && (MQT_SCPD_ROUTING_LANES != 0 || !TURNS);
  const uint32_t startIndex = stateIndex(objective.source.x, objective.source.y,
                                         objective.source.heading);
  bound_ = priceOfIncumbent<USE_PENALTY, false>(objective, onlyStraight);
  for (;;) {
    open_.clear();
    scratch_.beginSearch();
    scratch_.setStart(startIndex);
    open_.push(QueueEntry::of(
                   startIndex,
                   SearchScratch::packMove(0, objective.source.heading), 0, 0),
               0);
    cutOff_ = false;
    boundWindow_ = {};
    while (!open_.empty()) {
      const QueueEntry entry = open_.pop();
      // The next pop's cost, and with the interior expansion the records
      // and the states its moves reach, are loaded while this one is
      // expanded.
      if (const QueueEntry* next = open_.peek()) {
        prefetchForWrite(scratch_.costs() + next->state());
        if (interior) {
          prefetchMoves(next->state());
        }
      }
      const uint32_t currentIndex = entry.state();
      // The entry is stale when its state is closed; otherwise the record
      // of the state holds its cost. See `QueueEntry`.
      const uint32_t cost = scratch_.cost(currentIndex);
      if ((cost & SearchScratch::CLOSED) != 0U) {
        continue;
      }
      scratch_.close(currentIndex, entry.move());
      const OpenState current{.x = scratch_.cellX(currentIndex),
                              .y = scratch_.cellY(currentIndex),
                              .heading = currentIndex & 7U,
                              .turns = entry.turns(),
                              .g = cost};
      ++expansions_;

      if (current.x == objective.target.x && current.y == objective.target.y &&
          current.heading == objective.target.heading) {
        lastCost_ = current.g;
        return assemble(reconstruct(currentIndex, startIndex), source, target);
      }
      // The field grows as the search needs it: see `settleMovesFrom`.
      if (fieldQueued_ != 0) {
        const uint32_t own = records_[localCell(current.x, current.y)].field;
        if ((own >> FIELD_DISTANCE_BITS) != fieldStamp_ ||
            uint64_t{own & FIELD_DISTANCE_MASK} + moveReach_ >= fieldLevel_) {
          settleMovesFrom(current.x, current.y);
        }
      }
      bool expanded = false;
      if (interior) {
#if MQT_SCPD_ROUTING_LANES
        if (lanes_[current.heading & 7U].fits) {
          expanded = expandLanes<USE_PENALTY, false, TURNS>(
              current, currentIndex / NUM_HEADINGS, objective, bendLb_,
              onlyStraight);
        } else if constexpr (!TURNS) {
          expanded = expandInterior<USE_PENALTY, false>(
              current, currentIndex / NUM_HEADINGS, objective, bendLb_,
              onlyStraight);
        }
#else
        expanded = expandInterior<USE_PENALTY, false>(
            current, currentIndex / NUM_HEADINGS, objective, bendLb_,
            onlyStraight);
#endif
      }
      if (!expanded) {
        expandFree<USE_PENALTY>(current, objective, onlyStraight, useField);
      }
    }
    if (bound_ == NO_BOUND) {
      return {};
    }
    // The bound dropped the way the search would have found: the search
    // runs again without it and reports that run. See `setIncumbent`.
    bound_ = NO_BOUND;
    ++boundRetries_;
    expansions_ = 0;
  }
}

template <bool USE_PENALTY>
void DubinsRouter::expandFree(const OpenState& current,
                              const RoutingObjective& objective,
                              const bool onlyStraight, const bool useField) {
  const uint32_t heading = current.heading & 7U;
  // Whether a move that exits on `exit` keeps the way within `maxTurns_`;
  // a move that would not is dropped and said so. See `setMaxTurns`. Every
  // comparison with the bound is noted in `boundWindow_`; see
  // `lastBoundWindow`.
  const auto turnsAfter = [&](const uint8_t exit) {
    return static_cast<uint32_t>(current.turns) +
           headingDistance(static_cast<Heading>(heading),
                           static_cast<Heading>(exit & 7U));
  };
  const auto withinTurns = [&](const uint8_t exit) {
    const uint32_t after = turnsAfter(exit);
    if (maxTurns_ < 0 || after <= static_cast<uint32_t>(maxTurns_)) {
      boundWindow_.passed = std::max(boundWindow_.passed, after);
      return true;
    }
    cutOff_ = true;
    boundWindow_.below = std::min(boundWindow_.below, after);
    return false;
  };
  const auto& tprims = triePrimitives_[heading];
  const auto& tflat = trie_[heading];
  const uint32_t cx = current.x;
  const uint32_t cy = current.y;
  const CellRecord* records = records_.data();
  const uint32_t stamp = fieldStamp_;
  const uint32_t currentLocal = localCell(cx, cy);

  const bool fastBounds =
      (cx >= marginLeft_[heading]) && (cx + marginRight_[heading] < width_) &&
      (cy >= marginUp_[heading]) && (cy + marginDown_[heading] < height_);

  // The candidates: every primitive whose end is in the grid, allowed, able
  // to reach the target, not dominated and, under a bound, not over it.
  uint16_t alive = 0;
  std::array<uint32_t, MAX_PRIMITIVES_PER_HEADING> endDistance{};
  std::array<uint32_t, MAX_PRIMITIVES_PER_HEADING> endIndex{};
  std::array<uint16_t, MAX_PRIMITIVES_PER_HEADING> endX{};
  std::array<uint16_t, MAX_PRIMITIVES_PER_HEADING> endY{};
  std::array<const CellRecord*, MAX_PRIMITIVES_PER_HEADING> endRecord{};
  for (std::size_t i = 0; i < tprims.size(); ++i) {
    const TriePrimitive& p = tprims[i];
    const auto nx = static_cast<uint32_t>(static_cast<int32_t>(cx) + p.endDx);
    const auto ny = static_cast<uint32_t>(static_cast<int32_t>(cy) + p.endDy);
    if (nx >= width_ || ny >= height_) {
      continue;
    }
    if (onlyStraight && (p.exit & 1U) != 0U) {
      continue;
    }
    const CellRecord& r = records[localCell(nx, ny)];
    if ((r.field >> FIELD_DISTANCE_BITS) != stamp) {
      continue; // Closed, or unable to reach the target.
    }
    // The distance term of the state: the field, or the octile distance.
    endDistance[i] =
        useField ? (r.field & FIELD_DISTANCE_MASK)
                 : octile(nx, ny, objective.target.x, objective.target.y);
    if (bound_ != NO_BOUND) {
      // The least the state can cost by this move: no penalty, and the
      // heading term of the heuristic. A state over the bound is dropped
      // before its cells are swept.
      if (current.g + p.costBend + endDistance[i] + bendLb_[p.exit & 7U] >
          bound_) {
        continue;
      }
    }
    // A state the search has reached is dominated when it is closed or
    // holds a cost no higher than this move can offer it.
    const uint32_t index = stateIndex(nx, ny, static_cast<Heading>(p.exit));
    if (scratch_.reached(index)) {
      const uint32_t cost = scratch_.cost(index);
      if ((cost & SearchScratch::CLOSED) != 0U ||
          current.g + p.costBend >= cost) {
        continue;
      }
    }
    endIndex[i] = index;
    endX[i] = static_cast<uint16_t>(nx);
    endY[i] = static_cast<uint16_t>(ny);
    endRecord[i] = &r;
    alive |= static_cast<uint16_t>(1U << i);
  }
  if (alive == 0) {
    return;
  }

  uint32_t penaltyCurrent = 0;
  if constexpr (USE_PENALTY) {
    // From the record when the cell has one: the expansion reads it anyway.
    // From the grid otherwise: the source of a search may lie on a closed
    // cell, which has no record.
    const CellRecord& own = records[currentLocal];
    penaltyCurrent =
        (own.field >> FIELD_DISTANCE_BITS) == stamp
            ? uint32_t{own.penalty}
            : uint32_t{static_[(static_cast<std::size_t>(cy) * width_) + cx]};
  }
  std::array<uint32_t, MAX_TRIE_DEPTH + 2> penaltyAcc{};

  const TrieNode* flat = tflat.data();
  const auto nodeCount = static_cast<uint32_t>(tflat.size());
  uint32_t i = 0;
  while (i < nodeCount) {
    const TrieNode tn = flat[i];
    if ((alive & tn.primitives) == 0) {
      i += tn.skip;
      continue;
    }
    uint32_t cell = 0;
    if (fastBounds) {
      cell =
          static_cast<uint32_t>(static_cast<int32_t>(currentLocal) + tn.linear);
    } else {
      const auto nx = static_cast<uint32_t>(static_cast<int32_t>(cx) + tn.dx);
      const auto ny = static_cast<uint32_t>(static_cast<int32_t>(cy) + tn.dy);
      if (nx >= width_ || ny >= height_) {
        i += tn.skip;
        continue;
      }
      cell = localCell(nx, ny);
    }
    const CellRecord& swept = records[cell];
    if ((swept.field >> FIELD_DISTANCE_BITS) != stamp) {
      i += tn.skip;
      continue;
    }
    if constexpr (USE_PENALTY) {
      penaltyAcc[tn.depth + 1U] = penaltyAcc[tn.depth] + swept.penalty;
    }
    if (tn.completes != NO_PRIMITIVE && (alive & (1U << tn.completes)) != 0 &&
        withinTurns(tprims[tn.completes].exit)) {
      const TriePrimitive& p = tprims[tn.completes];
      const uint32_t index = endIndex[tn.completes];
      uint32_t penaltyTerm = 0;
      if constexpr (USE_PENALTY) {
        uint32_t sum = penaltyAcc[tn.depth + 1U];
        if (p.sweepsOrigin != 0U) {
          sum += penaltyCurrent;
        }
        const CellRecord& end = *endRecord[tn.completes];
        if (p.endExtra != 0U) {
          sum += end.penalty;
        }
        penaltyTerm =
            PENALTY_SCALE * (sum + (uint32_t{end.wire} * (1U + p.sweptCount)));
      }
      const uint32_t tentative = current.g + p.costBend + penaltyTerm;
      bool improves = true;
      if (scratch_.reached(index)) {
        const uint32_t cost = scratch_.cost(index);
        improves = (cost & SearchScratch::CLOSED) == 0U && tentative < cost;
      }
      // The turns the reached state still owes at least, when the search
      // bounds them (`setTurnLowerBound`). A move whose way cannot end
      // within the turn bound is dropped as one that exceeds it.
      const uint32_t owed =
          (improves && !turnGoals_.empty())
              ? turnBoundOf(endX[tn.completes], endY[tn.completes],
                            static_cast<Heading>(p.exit & 7U))
              : 0U;
      const bool overBound =
          maxTurns_ >= 0 &&
          turnsAfter(p.exit) + owed > static_cast<uint32_t>(maxTurns_);
      if (improves && overBound) {
        cutOff_ = true;
        boundWindow_.below =
            std::min(boundWindow_.below, turnsAfter(p.exit) + owed);
      } else if (improves) {
        boundWindow_.kept =
            std::max(boundWindow_.kept, turnsAfter(p.exit) + owed);
        boundWindow_.passed =
            std::max(boundWindow_.passed, turnsAfter(p.exit) + owed);
      }
      if (improves && !overBound) {
        scratch_.reach(index, tentative);
        const uint32_t turning =
            std::max(bendLb_[p.exit & 7U], owed * params_.bendPenalty);
        const uint32_t f = tentative + endDistance[tn.completes] + turning;
        if (f <= bound_) {
          open_.push(QueueEntry::of(index,
                                    SearchScratch::packMove(p.id, heading),
                                    turnsAfter(p.exit), f),
                     f);
        }
      }
    }
    ++i;
  }
}

template <bool USE_PENALTY, bool ORTHOGONAL>
bool DubinsRouter::expandInterior(
    const OpenState& current, const uint32_t currentLocal,
    const RoutingObjective& objective,
    const std::array<uint32_t, NUM_HEADINGS>& turning,
    const bool onlyStraight) {
  const uint32_t heading = current.heading & 7U;
  const uint32_t cx = current.x;
  const uint32_t cy = current.y;
  if (cx < marginLeft_[heading] || cx + marginRight_[heading] >= width_ ||
      cy < marginUp_[heading] || cy + marginDown_[heading] >= height_) {
    return false;
  }
  const auto& tprims = triePrimitives_[heading];
  const auto count = static_cast<uint32_t>(tprims.size());
  // The records and the states as seen from the current cell: every move
  // of the state ends inside the window, which pads the open cells by the
  // reach of a move.
  const CellRecord* here = records_.data() + currentLocal;
  const uint32_t stamp = fieldStamp_;
  const uint32_t g = current.g;
  const uint32_t stateBase = currentLocal * NUM_HEADINGS;

  // The candidates, as the expansion with the walk picks them.
  uint32_t alive = 0;
  uint32_t reachedEnds = 0;
  std::array<uint32_t, MAX_PRIMITIVES_PER_HEADING> endCost{};
  std::array<uint32_t, MAX_PRIMITIVES_PER_HEADING> endDistance{};
  for (uint32_t i = 0; i < count; ++i) {
    const TriePrimitive& p = tprims[i];
    const CellRecord& r = here[p.endLinear];
    const uint32_t index = stateBase + static_cast<uint32_t>(p.endState);
    const bool reached = scratch_.reached(index);
    const uint32_t cost = reached ? scratch_.cost(index) : 0U;
    bool open = (r.field >> FIELD_DISTANCE_BITS) == stamp;
    uint32_t distance = 0;
    if constexpr (ORTHOGONAL) {
      distance =
          octile(static_cast<uint32_t>(static_cast<int32_t>(cx) + p.endDx),
                 static_cast<uint32_t>(static_cast<int32_t>(cy) + p.endDy),
                 objective.target.x, objective.target.y);
      // The end cell is recorded with the heading the move leaves on, so
      // under `exitCheck_` it has to pass the rule on that heading too.
      open = open && ((r.allowed >> heading) & 1U) != 0U &&
             (!exitCheck_ || ((r.allowed >> p.exit) & 1U) != 0U);
    } else {
      distance = r.field & FIELD_DISTANCE_MASK;
    }
    const bool under = g + p.costBend + distance + turning[p.exit] <= bound_;
    const bool dominated = reached && ((cost & SearchScratch::CLOSED) != 0U ||
                                       g + p.costBend >= cost);
    endCost[i] = cost;
    endDistance[i] = distance;
    reachedEnds |= static_cast<uint32_t>(reached) << i;
    alive |= static_cast<uint32_t>(open & under & !dominated) << i;
  }
  alive &= onlyStraight ? axisPrimitives_[heading] : allPrimitives_[heading];
  if (alive == 0U) {
    return true;
  }

  uint32_t penaltyCurrent = 0;
  if constexpr (USE_PENALTY) {
    // From the record when the cell has one: the expansion reads it anyway.
    // From the grid otherwise: the source of a search may lie on a closed
    // cell, which has no record.
    const CellRecord& own = here[0];
    penaltyCurrent =
        (own.field >> FIELD_DISTANCE_BITS) == stamp
            ? uint32_t{own.penalty}
            : uint32_t{static_[(static_cast<std::size_t>(cy) * width_) + cx]};
  }
  const int32_t* paths = pathLinear_[heading].data();
  const auto& order = completionOrder_[heading];
  uint32_t passed = boundWindow_.passed;
  uint32_t kept = boundWindow_.kept;
  for (uint32_t k = 0; k < count; ++k) {
    const uint32_t i = order[k];
    if (((alive >> i) & 1U) == 0U) {
      continue;
    }
    const TriePrimitive& p = tprims[i];
    // The cells before the end; the end passed as a candidate. A cell has
    // to be open and, in the orthogonal search, let the current heading
    // cross it.
    const int32_t* path = paths + p.pathBegin;
    const uint32_t before = p.pathLength - 1U;
    uint32_t closed = 0;
    uint32_t sum = 0;
    for (uint32_t j = 0; j < before; ++j) {
      const CellRecord& swept = here[path[j]];
      closed |= (swept.field >> FIELD_DISTANCE_BITS) ^ stamp;
      if constexpr (ORTHOGONAL) {
        closed |= ((swept.allowed >> heading) & 1U) ^ 1U;
      }
      if constexpr (USE_PENALTY) {
        sum += swept.penalty;
      }
    }
    if (closed != 0U) {
      continue;
    }
    const uint32_t turns = uint32_t{current.turns} + p.turn;
    passed = std::max(passed, turns);
    uint32_t penaltyTerm = 0;
    if constexpr (USE_PENALTY) {
      const CellRecord& end = here[p.endLinear];
      sum += uint32_t{end.penalty} * (1U + p.endExtra);
      if (p.sweepsOrigin != 0U) {
        sum += penaltyCurrent;
      }
      penaltyTerm =
          PENALTY_SCALE * (sum + (uint32_t{end.wire} * (1U + p.sweptCount)));
    }
    const uint32_t tentative = g + p.costBend + penaltyTerm;
    const uint32_t cost = endCost[i];
    if (((reachedEnds >> i) & 1U) != 0U &&
        ((cost & SearchScratch::CLOSED) != 0U || tentative >= cost)) {
      continue;
    }
    kept = std::max(kept, turns);
    scratch_.reach(stateBase + static_cast<uint32_t>(p.endState), tentative);
    const uint32_t f = tentative + endDistance[i] + turning[p.exit];
    if (f <= bound_) {
      open_.push(QueueEntry::of(stateBase + static_cast<uint32_t>(p.endState),
                                SearchScratch::packMove(p.id, heading), turns,
                                f),
                 f);
    }
  }
  if constexpr (!ORTHOGONAL) {
    boundWindow_.passed = passed;
    boundWindow_.kept = kept;
  }
  return true;
}

#if MQT_SCPD_ROUTING_LANES
template <bool USE_PENALTY, bool ORTHOGONAL, bool TURNS>
bool DubinsRouter::expandLanes(
    const OpenState& current, const uint32_t currentLocal,
    [[maybe_unused]] const RoutingObjective& objective,
    const std::array<uint32_t, NUM_HEADINGS>& turning,
    const bool onlyStraight) {
  const uint32_t heading = current.heading & 7U;
  const uint32_t cx = current.x;
  const uint32_t cy = current.y;
  if (cx < marginLeft_[heading] || cx + marginRight_[heading] >= width_ ||
      cy < marginUp_[heading] || cy + marginDown_[heading] >= height_) {
    return false;
  }
  const LaneTable& table = lanes_[heading];
  const CellRecord* here = records_.data() + currentLocal;
  const uint32_t stamp = fieldStamp_;
  const uint32_t stateBase = currentLocal * NUM_HEADINGS;
  const auto lanes = static_cast<__mmask8>(table.all);
  const __m512i none = _mm512_setzero_si512();
  // A cell that a move may use, as its record reads in 64 bits: the stamp
  // of this search and, in the orthogonal search, the bit of the current
  // heading in `CellRecord::allowed`.
  uint64_t usable = uint64_t{stamp} << FIELD_DISTANCE_BITS;
  uint64_t usableBits = uint64_t{~FIELD_DISTANCE_MASK};
  if constexpr (ORTHOGONAL) {
    usable |= uint64_t{1} << (ALLOWED_SHIFT + heading);
    usableBits |= uint64_t{1} << (ALLOWED_SHIFT + heading);
  }
  const __m512i usableV = _mm512_set1_epi64(static_cast<int64_t>(usable));
  const __m512i usableBitsV =
      _mm512_set1_epi64(static_cast<int64_t>(usableBits));

  // The candidates, as `expandInterior` picks them: the end of the move
  // usable, the bound not passed, and the end state not dominated.
  const __m512i endRecords = _mm512_mask_i32gather_epi64(
      none, lanes, lanesOf(table.endLinear), here, sizeof(CellRecord));
  auto open = _mm512_mask_testn_epi64_mask(
      lanes, _mm512_xor_si512(endRecords, usableV), usableBitsV);
  __m256i distance;
  if constexpr (ORTHOGONAL) {
    // Under `exitCheck_` the end cell lets the exit heading out too.
    if (exitCheck_) {
      open = _mm512_mask_test_epi64_mask(
          open, endRecords,
          _mm512_loadu_si512(static_cast<const void*>(table.exitBit.data())));
    }
    // The octile distance from the end of the move to the target.
    const __m256i dx = _mm256_abs_epi32(_mm256_add_epi32(
        _mm256_set1_epi32(static_cast<int32_t>(cx) -
                          static_cast<int32_t>(objective.target.x)),
        lanesOf(table.endDx)));
    const __m256i dy = _mm256_abs_epi32(_mm256_add_epi32(
        _mm256_set1_epi32(static_cast<int32_t>(cy) -
                          static_cast<int32_t>(objective.target.y)),
        lanesOf(table.endDy)));
    distance = _mm256_add_epi32(
        _mm256_mullo_epi32(_mm256_max_epu32(dx, dy),
                           _mm256_set1_epi32(STRAIGHT_COST)),
        _mm256_mullo_epi32(_mm256_min_epu32(dx, dy),
                           _mm256_set1_epi32(DIAGONAL_COST - STRAIGHT_COST)));
  } else {
    distance = _mm256_and_si256(
        _mm512_cvtepi64_epi32(endRecords),
        _mm256_set1_epi32(static_cast<int32_t>(FIELD_DISTANCE_MASK)));
  }
  const __m256i owed =
      _mm256_permutexvar_epi32(lanesOf(table.exit), lanesOf(turning));
  const __m256i bend =
      _mm256_add_epi32(_mm256_set1_epi32(static_cast<int32_t>(current.g)),
                       lanesOf(table.costBend));
  const __m256i bound = _mm256_set1_epi32(static_cast<int32_t>(bound_));
  const auto under = _mm256_cmple_epu32_mask(
      _mm256_add_epi32(_mm256_add_epi32(bend, distance), owed), bound);
  const __m256i state =
      _mm256_add_epi32(_mm256_set1_epi32(static_cast<int32_t>(stateBase)),
                       lanesOf(table.endState));
  const __m512i words =
      _mm512_mask_i32gather_epi64(none, lanes, _mm256_srli_epi32(state, 6),
                                  scratch_.reachedWords(), sizeof(uint64_t));
  const auto reached = _mm512_mask_test_epi64_mask(
      lanes,
      _mm512_srlv_epi64(words, _mm512_cvtepu32_epi64(_mm256_and_si256(
                                   state, _mm256_set1_epi32(63)))),
      _mm512_set1_epi64(1));
  const __m256i cost =
      _mm256_mmask_i32gather_epi32(_mm256_setzero_si256(), reached, state,
                                   scratch_.costs(), sizeof(uint32_t));
  const auto closedEnd = _mm256_test_epi32_mask(
      cost, _mm256_set1_epi32(static_cast<int32_t>(SearchScratch::CLOSED)));
  const auto dominated = static_cast<__mmask8>(
      reached & (closedEnd | _mm256_cmpge_epu32_mask(bend, cost)));
  const auto alive =
      static_cast<__mmask8>(open & under & static_cast<__mmask8>(~dominated) &
                            (onlyStraight ? table.axis : table.all));
  if (alive == 0U) {
    return true;
  }

  // The swept cells, eight slots a gather: a bit for every slot that a move
  // may not use, and the static penalty of every slot.
  uint32_t closedSlots = 0;
  alignas(32) std::array<uint8_t, LaneTable::SLOTS> penalty{};
  for (uint32_t first = 0; first < table.slots; first += 8) {
    const auto active = static_cast<__mmask8>(
        table.slots - first >= 8 ? 0xFFU : (1U << (table.slots - first)) - 1U);
    const __m512i records = _mm512_mask_i32gather_epi64(
        none, active,
        _mm256_loadu_si256(
            reinterpret_cast<const __m256i*>(table.slotLinear.data() + first)),
        here, sizeof(CellRecord));
    closedSlots |= uint32_t{_mm512_mask_test_epi64_mask(
                       active, _mm512_xor_si512(records, usableV), usableBitsV)}
                   << first;
    if constexpr (USE_PENALTY) {
      _mm512_mask_cvtepi64_storeu_epi8(
          penalty.data() + first, 0xFFU,
          _mm512_srli_epi64(records, PENALTY_SHIFT));
    }
  }
  const __m256i turns =
      _mm256_add_epi32(_mm256_set1_epi32(static_cast<int32_t>(current.turns)),
                       lanesOf(table.turn));
  const auto passing = static_cast<__mmask8>(
      alive & _mm256_testn_epi32_mask(
                  lanesOf(table.swept),
                  _mm256_set1_epi32(static_cast<int32_t>(closedSlots))));
  if (passing == 0U) {
    return true;
  }
  // Under `setMaxTurns`, a move that turns the way past the bound is
  // dropped and noted, as in `expandFree`.
  auto within = passing;
  if constexpr (TURNS) {
    if (maxTurns_ >= 0) {
      within = static_cast<__mmask8>(
          passing &
          _mm256_cmple_epu32_mask(
              turns, _mm256_set1_epi32(static_cast<int32_t>(maxTurns_))));
      const auto cut = static_cast<__mmask8>(passing & ~within);
      if (cut != 0U) {
        cutOff_ = true;
        boundWindow_.below = std::min(
            boundWindow_.below,
            _mm512_mask_reduce_min_epu32(cut, _mm512_zextsi256_si512(turns)));
      }
    }
  }

  __m256i tentative = bend;
  if constexpr (USE_PENALTY) {
    // From the record when the cell has one, from the grid otherwise, as in
    // `expandInterior`.
    const CellRecord& own = here[0];
    const uint32_t penaltyCurrent =
        (own.field >> FIELD_DISTANCE_BITS) == stamp
            ? uint32_t{own.penalty}
            : uint32_t{static_[(static_cast<std::size_t>(cy) * width_) + cx]};
    __m256i sum = _mm256_and_si256(
        lanesOf(table.origin),
        _mm256_set1_epi32(static_cast<int32_t>(penaltyCurrent)));
    for (uint32_t group = 0; group * 4 < table.slots; ++group) {
      int32_t four = 0;
      std::memcpy(&four, penalty.data() + (std::size_t{group} * 4),
                  sizeof(four));
      sum = _mm256_dpbusd_epi32(
          sum, _mm256_set1_epi32(four),
          _mm256_loadu_si256(
              reinterpret_cast<const __m256i*>(table.weights[group].data())));
    }
    const __m256i endHigh =
        _mm512_cvtepi64_epi32(_mm512_srli_epi64(endRecords, WIRE_SHIFT));
    const __m256i endPenalty =
        _mm256_and_si256(_mm256_srli_epi32(endHigh, PENALTY_SHIFT - WIRE_SHIFT),
                         _mm256_set1_epi32(0xFF));
    const __m256i endWire =
        _mm256_and_si256(endHigh, _mm256_set1_epi32(0xFFFF));
    sum = _mm256_add_epi32(
        sum, _mm256_mullo_epi32(endPenalty, lanesOf(table.endWeight)));
    tentative = _mm256_add_epi32(
        bend,
        _mm256_mullo_epi32(
            _mm256_set1_epi32(static_cast<int32_t>(PENALTY_SCALE)),
            _mm256_add_epi32(
                sum, _mm256_mullo_epi32(endWire, lanesOf(table.wireWeight)))));
  }
  const auto stale = static_cast<__mmask8>(
      reached & (closedEnd | _mm256_cmpge_epu32_mask(tentative, cost)));
  auto keep = static_cast<__mmask8>(within & static_cast<__mmask8>(~stale));
  // The turns of the way after the move and, under `setTurnLowerBound`,
  // the turns its end still owes; the heading term of the heuristic grows
  // to the bends owed.
  __m256i after = turns;
  __m256i headingTerm = owed;
  if constexpr (TURNS) {
    if (!turnGoals_.empty() && keep != 0U) {
      alignas(32) std::array<uint32_t, LaneTable::LANES> owedTurns{};
      for (uint32_t left = keep; left != 0U; left &= left - 1U) {
        const auto lane = static_cast<uint32_t>(std::countr_zero(left));
        owedTurns[lane] = turnBoundOf(
            static_cast<uint32_t>(static_cast<int32_t>(cx) + table.endDx[lane]),
            static_cast<uint32_t>(static_cast<int32_t>(cy) + table.endDy[lane]),
            static_cast<Heading>(table.exit[lane]));
      }
      const __m256i owedV = lanesOf(owedTurns);
      after = _mm256_add_epi32(turns, owedV);
      headingTerm = _mm256_max_epu32(
          headingTerm,
          _mm256_mullo_epi32(owedV, _mm256_set1_epi32(static_cast<int32_t>(
                                        params_.bendPenalty))));
    }
    if (maxTurns_ >= 0) {
      const auto over = static_cast<__mmask8>(
          keep &
          _mm256_cmpgt_epu32_mask(
              after, _mm256_set1_epi32(static_cast<int32_t>(maxTurns_))));
      if (over != 0U) {
        cutOff_ = true;
        boundWindow_.below = std::min(
            boundWindow_.below,
            _mm512_mask_reduce_min_epu32(over, _mm512_zextsi256_si512(after)));
        keep = static_cast<__mmask8>(keep & ~over);
      }
    }
  }
  const __m256i priority =
      _mm256_add_epi32(_mm256_add_epi32(tentative, distance), headingTerm);
  const auto pushed =
      static_cast<__mmask8>(keep & _mm256_cmple_epu32_mask(priority, bound));
  if constexpr (!ORTHOGONAL) {
    boundWindow_.passed = std::max(
        boundWindow_.passed, _mm512_reduce_max_epu32(_mm512_zextsi256_si512(
                                 _mm256_maskz_mov_epi32(within, turns))));
  }
  if (keep == 0U) {
    return true;
  }
  if constexpr (!ORTHOGONAL) {
    const uint32_t kept = _mm512_reduce_max_epu32(
        _mm512_zextsi256_si512(_mm256_maskz_mov_epi32(keep, after)));
    boundWindow_.kept = std::max(boundWindow_.kept, kept);
    if constexpr (TURNS) {
      boundWindow_.passed = std::max(boundWindow_.passed, kept);
    }
  }
  std::array<uint32_t, LaneTable::LANES> tentatives{};
  std::array<uint32_t, LaneTable::LANES> priorities{};
  std::array<uint32_t, LaneTable::LANES> turnsOf{};
  _mm256_storeu_si256(reinterpret_cast<__m256i*>(tentatives.data()), tentative);
  _mm256_storeu_si256(reinterpret_cast<__m256i*>(priorities.data()), priority);
  _mm256_storeu_si256(reinterpret_cast<__m256i*>(turnsOf.data()), turns);
  // The lanes in the order the walk completes the primitives.
  for (uint32_t left = keep; left != 0U; left &= left - 1U) {
    const auto lane = static_cast<uint32_t>(std::countr_zero(left));
    const uint32_t index =
        stateBase + static_cast<uint32_t>(table.endState[lane]);
    scratch_.reach(index, tentatives[lane]);
    if (((pushed >> lane) & 1U) != 0U) {
      open_.push(QueueEntry::of(index, table.move[lane], turnsOf[lane],
                                priorities[lane]),
                 priorities[lane]);
    }
  }
  return true;
}
#endif

// --- The orthogonal search
// ------------------------------------------------------

Path DubinsRouter::routeOrthogonal(const RoutingObjective& objective,
                                   const bool usePenalty,
                                   const bool onlyStraight) {
  if (corridor_ == nullptr) {
    throw std::logic_error("routeOrthogonal needs an attached corridor");
  }
  if (usePenalty && wire_ == nullptr) {
    throw std::logic_error(
        "routing with penalties needs an attached wire proximity");
  }
  RoutingObjective moved;
  moved.source = sanitize(objective.source, false);
  moved.target = sanitize(objective.target, true);
  if (!inGrid(moved.source) || !inGrid(moved.target)) {
    return {};
  }
  const bool overlay =
      beginSingleCrossingOverlay(objective.source, objective.target);
  Path path = guarded([&] {
    return usePenalty ? searchOrthogonal<true>(moved, objective.source,
                                               objective.target, onlyStraight)
                      : searchOrthogonal<false>(moved, objective.source,
                                                objective.target, onlyStraight);
  });
  if (overlay) {
    endSingleCrossingOverlay();
  }
  return path;
}

void DubinsRouter::setReachCheck(const bool on) {
  reachCheck_ = false;
  if (!on) {
    return;
  }
  for (Heading heading = 0; heading < 8; ++heading) {
    for (const auto& primitive : primitives_->of(heading)) {
      std::vector<CellOffset> cells = primitive.swept;
      cells.push_back({.dx = primitive.dx, .dy = primitive.dy});
      std::vector<CellOffset> reached{{.dx = 0, .dy = 0}};
      std::vector<bool> taken(cells.size(), false);
      for (std::size_t head = 0; head < reached.size(); ++head) {
        for (std::size_t k = 0; k < cells.size(); ++k) {
          if (!taken[k] && std::abs(cells[k].dx - reached[head].dx) <= 1 &&
              std::abs(cells[k].dy - reached[head].dy) <= 1) {
            taken[k] = true;
            reached.push_back(cells[k]);
          }
        }
      }
      if (!taken.back()) {
        return;
      }
    }
  }
  reachCheck_ = true;
}

bool DubinsRouter::reaches(const PathPoint& from, const PathPoint& to) {
  const grid::BitGrid& closed = *corridor_;
  const std::size_t n = cells();
  if (from.x == to.x && from.y == to.y) {
    return true;
  }
  if (closed.testCell(to.x, to.y)) {
    return false;
  }
  // The field of this search reached every open cell the target reaches,
  // so a source with a record reaches the target. A source without one is
  // closed, or cut off: the flood below tells which.
  if (fieldValid_ && from.x >= boxX0_ && from.x < boxX0_ + boxW_ &&
      from.y >= boxY0_ && from.y < boxY0_ + boxH_ &&
      (records_[localCell(from.x, from.y)].field >> FIELD_DISTANCE_BITS) ==
          fieldStamp_) {
    return true;
  }
  reachBits_.resize((n + 63) / 64, 0);
  const auto start = (static_cast<std::size_t>(from.y) * width_) + from.x;
  const auto goal = (static_cast<std::size_t>(to.y) * width_) + to.x;
  const auto mark = [&](const std::size_t cell) {
    reachBits_[cell >> 6U] |= uint64_t{1} << (cell & 63U);
  };
  const auto marked = [&](const std::size_t cell) {
    return ((reachBits_[cell >> 6U] >> (cell & 63U)) & 1U) != 0U;
  };
  reachQueue_.clear();
  reachQueue_.push_back(static_cast<uint32_t>(start));
  mark(start);
  bool found = false;
  for (std::size_t head = 0; head < reachQueue_.size() && !found; ++head) {
    const uint32_t cell = reachQueue_[head];
    const uint32_t x = cell % width_;
    const uint32_t y = cell / width_;
    for (int dy = -1; dy <= 1 && !found; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        if (dx == 0 && dy == 0) {
          continue;
        }
        const auto nx = static_cast<uint32_t>(static_cast<int32_t>(x) + dx);
        const auto ny = static_cast<uint32_t>(static_cast<int32_t>(y) + dy);
        if (nx >= width_ || ny >= height_) {
          continue;
        }
        const auto next = (static_cast<std::size_t>(ny) * width_) + nx;
        if (marked(next) || closed.testCell(nx, ny)) {
          continue;
        }
        if (next == goal) {
          found = true;
          break;
        }
        mark(next);
        reachQueue_.push_back(static_cast<uint32_t>(next));
      }
    }
  }
  // Only the cells the flood reached were marked; they are cleared again.
  for (const uint32_t cell : reachQueue_) {
    reachBits_[cell >> 6U] = 0;
  }
  return found;
}

template <bool USE_PENALTY>
Path DubinsRouter::searchOrthogonal(const RoutingObjective& objective,
                                    const PathPoint& source,
                                    const PathPoint& target,
                                    const bool onlyStraight) {
  cutOff_ = false;
  buildTables();
  turnGoals_.clear();
  if (turnLowerBound_) {
    turnGoals_.push_back(objective.target);
  }
  windowSearch(objective.source, objective.target);
  // The field gives every cell the search can use its record. The search
  // measures to the target by the octile distance, so the records need no
  // distance.
  beginDistanceField(objective.target.x, objective.target.y, true);
  floodRecords();
  if (!fieldValid_) {
    return {};
  }
  if (reachCheck_ && !reaches(objective.source, objective.target)) {
    ++reachRefused_;
    return {};
  }
  // Without a turn bound, the states whose moves stay in the grid take the
  // expansion without the trie walk.
  const bool interior = distinctEnds_ && maxTurns_ < 0 && turnGoals_.empty();
  std::array<uint32_t, NUM_HEADINGS> turning{};
  for (uint32_t a = 0; a < NUM_HEADINGS; ++a) {
    turning[a] =
        headingDistance(static_cast<Heading>(a), objective.target.heading) *
        params_.bendPenalty;
  }
  const uint32_t startIndex = stateIndex(objective.source.x, objective.source.y,
                                         objective.source.heading);
  bound_ = priceOfIncumbent<USE_PENALTY, true>(objective, onlyStraight);
  for (;;) {
    open_.clear();
    scratch_.beginSearch();
    scratch_.setStart(startIndex);
    open_.push(QueueEntry::of(
                   startIndex,
                   SearchScratch::packMove(0, objective.source.heading), 0, 0),
               0);
    cutOff_ = false;
    while (!open_.empty()) {
      const QueueEntry entry = open_.pop();
      // The next pop's cost, and with the interior expansion the records
      // and the states its moves reach, are loaded while this one is
      // expanded.
      if (const QueueEntry* next = open_.peek()) {
        prefetchForWrite(scratch_.costs() + next->state());
        if (interior) {
          prefetchMoves(next->state());
        }
      }
      const uint32_t currentIndex = entry.state();
      // The entry is stale when its state is closed; otherwise the record
      // of the state holds its cost. See `QueueEntry`.
      const uint32_t cost = scratch_.cost(currentIndex);
      if ((cost & SearchScratch::CLOSED) != 0U) {
        continue;
      }
      scratch_.close(currentIndex, entry.move());
      const OpenState current{.x = scratch_.cellX(currentIndex),
                              .y = scratch_.cellY(currentIndex),
                              .heading = currentIndex & 7U,
                              .turns = entry.turns(),
                              .g = cost};
      if (current.x == objective.target.x && current.y == objective.target.y &&
          current.heading == objective.target.heading) {
        return assemble(reconstruct(currentIndex, startIndex), source, target);
      }
      bool expanded = false;
      if (interior) {
#if MQT_SCPD_ROUTING_LANES
        expanded = lanes_[current.heading & 7U].fits
                       ? expandLanes<USE_PENALTY, true>(
                             current, currentIndex / NUM_HEADINGS, objective,
                             turning, onlyStraight)
                       : expandInterior<USE_PENALTY, true>(
                             current, currentIndex / NUM_HEADINGS, objective,
                             turning, onlyStraight);
#else
        expanded = expandInterior<USE_PENALTY, true>(
            current, currentIndex / NUM_HEADINGS, objective, turning,
            onlyStraight);
#endif
      }
      if (!expanded) {
        expandOrthogonal<USE_PENALTY>(current, objective, onlyStraight);
      }
    }
    if (bound_ == NO_BOUND) {
      return {};
    }
    // The bound dropped the way the search would have found: the search
    // runs again without it. See `setIncumbent`.
    bound_ = NO_BOUND;
    ++boundRetries_;
  }
}

template <bool USE_PENALTY>
void DubinsRouter::expandOrthogonal(const OpenState& current,
                                    const RoutingObjective& objective,
                                    const bool onlyStraight) {
  const uint32_t heading = current.heading & 7U;
  // Whether a move that exits on `exit` keeps the way within `maxTurns_`;
  // a move that would not is dropped and said so. See `setMaxTurns`.
  const auto turnsAfter = [&](const uint8_t exit) {
    return static_cast<uint32_t>(current.turns) +
           headingDistance(static_cast<Heading>(heading),
                           static_cast<Heading>(exit & 7U));
  };
  const auto withinTurns = [&](const uint8_t exit) {
    if (maxTurns_ < 0 || turnsAfter(exit) <= static_cast<uint32_t>(maxTurns_)) {
      return true;
    }
    cutOff_ = true;
    return false;
  };
  const auto& tprims = triePrimitives_[heading];
  const auto& tflat = trie_[heading];
  const uint32_t cx = current.x;
  const uint32_t cy = current.y;
  const CellRecord* records = records_.data();
  const uint32_t stamp = fieldStamp_;
  const uint32_t currentLocal = localCell(cx, cy);
  // Whether a move on the current heading may use a cell: one the search
  // can use, and one the orthogonal rules let that heading cross.
  const auto cellOk = [&](const CellRecord& r) {
    return (r.field >> FIELD_DISTANCE_BITS) == stamp &&
           ((r.allowed >> heading) & 1U) != 0U;
  };
  const bool fastBounds =
      (cx >= marginLeft_[heading]) && (cx + marginRight_[heading] < width_) &&
      (cy >= marginUp_[heading]) && (cy + marginDown_[heading] < height_);

  // The candidates: every primitive whose end is in the grid, allowed, able
  // to reach the target, not dominated and, under a bound, not over it.
  uint16_t alive = 0;
  std::array<uint32_t, MAX_PRIMITIVES_PER_HEADING> endIndex{};
  std::array<uint32_t, MAX_PRIMITIVES_PER_HEADING> endDistance{};
  std::array<uint16_t, MAX_PRIMITIVES_PER_HEADING> endX{};
  std::array<uint16_t, MAX_PRIMITIVES_PER_HEADING> endY{};
  std::array<const CellRecord*, MAX_PRIMITIVES_PER_HEADING> endRecord{};
  for (std::size_t i = 0; i < tprims.size(); ++i) {
    const TriePrimitive& p = tprims[i];
    const auto nx = static_cast<uint32_t>(static_cast<int32_t>(cx) + p.endDx);
    const auto ny = static_cast<uint32_t>(static_cast<int32_t>(cy) + p.endDy);
    if (nx >= width_ || ny >= height_) {
      continue;
    }
    if (onlyStraight && (p.exit & 1U) != 0U) {
      continue;
    }
    // The end cell is recorded with the heading the move leaves on, so under
    // `exitCheck_` it has to pass the rule on that heading too — see
    // `setOrthogonalExitCheck`.
    const CellRecord& r = records[localCell(nx, ny)];
    if (!cellOk(r) ||
        (exitCheck_ && ((r.allowed >> (p.exit & 7U)) & 1U) == 0U)) {
      continue;
    }
    endDistance[i] = octile(nx, ny, objective.target.x, objective.target.y);
    if (bound_ != NO_BOUND) {
      // The least the state can cost by this move: no penalty, and the
      // heading term of the heuristic. A state over the bound is dropped
      // before its cells are swept.
      const uint32_t least =
          endDistance[i] + (headingDistance(static_cast<Heading>(p.exit),
                                            objective.target.heading) *
                            params_.bendPenalty);
      if (current.g + p.costBend + least > bound_) {
        continue;
      }
    }
    // A state the search has reached is dominated when it is closed or
    // holds a cost no higher than this move can offer it.
    const uint32_t index = stateIndex(nx, ny, static_cast<Heading>(p.exit));
    if (scratch_.reached(index)) {
      const uint32_t cost = scratch_.cost(index);
      if ((cost & SearchScratch::CLOSED) != 0U ||
          current.g + p.costBend >= cost) {
        continue;
      }
    }
    endIndex[i] = index;
    endX[i] = static_cast<uint16_t>(nx);
    endY[i] = static_cast<uint16_t>(ny);
    endRecord[i] = &r;
    alive |= static_cast<uint16_t>(1U << i);
  }
  if (alive == 0) {
    return;
  }

  uint32_t penaltyCurrent = 0;
  if constexpr (USE_PENALTY) {
    // From the record when the cell has one: the expansion reads it anyway.
    // From the grid otherwise: the source of a search may lie on a closed
    // cell, which has no record.
    const CellRecord& own = records[currentLocal];
    penaltyCurrent =
        (own.field >> FIELD_DISTANCE_BITS) == stamp
            ? uint32_t{own.penalty}
            : uint32_t{static_[(static_cast<std::size_t>(cy) * width_) + cx]};
  }
  std::array<uint32_t, MAX_TRIE_DEPTH + 2> penaltyAcc{};
  const TrieNode* flat = tflat.data();
  const auto nodeCount = static_cast<uint32_t>(tflat.size());
  uint32_t i = 0;
  while (i < nodeCount) {
    const TrieNode tn = flat[i];
    if ((alive & tn.primitives) == 0) {
      i += tn.skip;
      continue;
    }
    uint32_t cell = 0;
    if (fastBounds) {
      cell =
          static_cast<uint32_t>(static_cast<int32_t>(currentLocal) + tn.linear);
    } else {
      const auto nx = static_cast<uint32_t>(static_cast<int32_t>(cx) + tn.dx);
      const auto ny = static_cast<uint32_t>(static_cast<int32_t>(cy) + tn.dy);
      if (nx >= width_ || ny >= height_) {
        i += tn.skip;
        continue;
      }
      cell = localCell(nx, ny);
    }
    const CellRecord& swept = records[cell];
    if (!cellOk(swept)) {
      i += tn.skip;
      continue;
    }
    if constexpr (USE_PENALTY) {
      penaltyAcc[tn.depth + 1U] = penaltyAcc[tn.depth] + swept.penalty;
    }
    if (tn.completes != NO_PRIMITIVE && (alive & (1U << tn.completes)) != 0 &&
        withinTurns(tprims[tn.completes].exit)) {
      const TriePrimitive& p = tprims[tn.completes];
      uint32_t penaltyTerm = 0;
      if constexpr (USE_PENALTY) {
        uint32_t sum = penaltyAcc[tn.depth + 1U];
        if (p.sweepsOrigin != 0U) {
          sum += penaltyCurrent;
        }
        const CellRecord& end = *endRecord[tn.completes];
        if (p.endExtra != 0U) {
          sum += end.penalty;
        }
        penaltyTerm =
            (PENALTY_SCALE * sum) +
            (PENALTY_SCALE * uint32_t{end.wire} * (1U + p.sweptCount));
      }
      const uint32_t tentative = current.g + p.costBend + penaltyTerm;
      const uint32_t index = endIndex[tn.completes];
      bool improves = true;
      if (scratch_.reached(index)) {
        const uint32_t cost = scratch_.cost(index);
        improves = (cost & SearchScratch::CLOSED) == 0U && tentative < cost;
      }
      if (improves) {
        scratch_.reach(index, tentative);
        // The unavoidable turning toward the target heading is a lower bound
        // on the bend penalties still to pay.
        const uint32_t owed =
            turnLowerBound_ && !turnGoals_.empty()
                ? turnBoundOf(endX[tn.completes], endY[tn.completes],
                              static_cast<Heading>(p.exit & 7U))
                : 0U;
        const uint32_t turning =
            std::max(headingDistance(static_cast<Heading>(p.exit),
                                     objective.target.heading),
                     owed) *
            params_.bendPenalty;
        const uint32_t f = tentative + endDistance[tn.completes] + turning;
        if (f <= bound_) {
          open_.push(QueueEntry::of(index,
                                    SearchScratch::packMove(p.id, heading),
                                    turnsAfter(p.exit), f),
                     f);
        }
      }
    }
    ++i;
  }
}

// --- Free strip
// -----------------------------------------------------------------

CellBox DubinsRouter::freeStripAlong(const PathPoint from,
                                     const PathPoint to) const {
  return freeStrip(from, to, nullptr);
}

CellBox DubinsRouter::freeStripAlong(const PathPoint from, const PathPoint to,
                                     FreeStripMemo& memo) const {
  return freeStrip(from, to, &memo);
}

CellBox DubinsRouter::freeStrip(const PathPoint from, const PathPoint to,
                                FreeStripMemo* const memo) const {
  if (obstacles_ == nullptr) {
    return {.minX = 0, .maxX = width_ - 1, .minY = 0, .maxY = height_ - 1};
  }
  const grid::BitGrid& obstacles = *obstacles_;
  const auto w = static_cast<int64_t>(width_);
  const auto h = static_cast<int64_t>(height_);
  const auto edgeFree = [&](const int64_t x0, const int64_t y0,
                            const int64_t x1, const int64_t y1) {
    if (std::min(x0, x1) < 0 || std::max(x0, x1) >= w || std::min(y0, y1) < 0 ||
        std::max(y0, y1) >= h) {
      return false;
    }
    int64_t dx = std::abs(x1 - x0);
    int64_t dy = -std::abs(y1 - y0);
    const int64_t sx = (x0 < x1) ? 1 : -1;
    const int64_t sy = (y0 < y1) ? 1 : -1;
    int64_t err = dx + dy;
    int64_t x = x0;
    int64_t y = y0;
    while (true) {
      if (obstacles.testCell(static_cast<uint32_t>(x),
                             static_cast<uint32_t>(y))) {
        return false;
      }
      if (x == x1 && y == y1) {
        break;
      }
      const int64_t e2 = 2 * err;
      if (e2 >= dy) {
        err += dy;
        x += sx;
      }
      if (e2 <= dx) {
        err += dx;
        y += sy;
      }
    }
    return true;
  };

  const double dx = static_cast<double>(to.x) - static_cast<double>(from.x);
  const double dy = static_cast<double>(to.y) - static_cast<double>(from.y);
  const double length2 = (dx * dx) + (dy * dy);
  if (length2 == 0.0) {
    return {.minX = from.x, .maxX = from.x, .minY = from.y, .maxY = from.y};
  }
  const double inverseLength = 1.0 / std::sqrt(length2);
  // The unit normal in fixed point, so that the edges of every offset are
  // computed with integers.
  constexpr int32_t shift = 16;
  constexpr int64_t one = int64_t{1} << shift;
  const auto nx = static_cast<int64_t>(std::llround(-dy * inverseLength * one));
  const auto ny = static_cast<int64_t>(std::llround(dx * inverseLength * one));
  const int64_t fromX = static_cast<int64_t>(from.x) << shift;
  const int64_t fromY = static_cast<int64_t>(from.y) << shift;
  const int64_t toX = static_cast<int64_t>(to.x) << shift;
  const int64_t toY = static_cast<int64_t>(to.y) << shift;
  const auto roundFixed = [](const int64_t v) {
    return (v + (one >> 1)) >> shift;
  };
  const auto edgeAt = [&](const int64_t offset, int64_t& x0, int64_t& y0,
                          int64_t& x1, int64_t& y1) {
    x0 = roundFixed(fromX + (nx * offset));
    y0 = roundFixed(fromY + (ny * offset));
    x1 = roundFixed(toX + (nx * offset));
    y1 = roundFixed(toY + (ny * offset));
  };
  int64_t positive = 0;
  int64_t negative = 0;
  bool growPositive = true;
  bool growNegative = true;
  if (memo != nullptr && (from.x == to.x || from.y == to.y)) {
    // On an axis-parallel segment the normal is a whole cell, so the edge at
    // an offset is the segment moved by that many cells, and it is free
    // until a cell of it is blocked or leaves the grid.
    const int64_t stepX = nx / one;
    const int64_t stepY = ny / one;
    const int64_t alongX = (to.x > from.x) - (to.x < from.x);
    const int64_t alongY = (to.y > from.y) - (to.y < from.y);
    const auto depthAt = [&](const int64_t x, const int64_t y, const int64_t sx,
                             const int64_t sy) {
      const auto side = static_cast<uint64_t>((sx + 1) * 3 + (sy + 1));
      const auto key =
          (((static_cast<uint64_t>(y) * width_) + static_cast<uint64_t>(x))
           << 4U) |
          side;
      const auto known = memo->depths.find(key);
      if (known != memo->depths.end()) {
        return static_cast<int64_t>(known->second);
      }
      int64_t depth = 0;
      for (int64_t px = x + sx, py = y + sy;
           px >= 0 && px < w && py >= 0 && py < h &&
           !obstacles.testCell(static_cast<uint32_t>(px),
                               static_cast<uint32_t>(py));
           px += sx, py += sy) {
        ++depth;
      }
      memo->depths.emplace(key, static_cast<uint32_t>(depth));
      return depth;
    };
    positive = std::numeric_limits<int64_t>::max();
    negative = std::numeric_limits<int64_t>::max();
    for (int64_t x = from.x, y = from.y;; x += alongX, y += alongY) {
      positive = std::min(positive, depthAt(x, y, stepX, stepY));
      negative = std::min(negative, depthAt(x, y, -stepX, -stepY));
      if (x == to.x && y == to.y) {
        break;
      }
    }
    growPositive = false;
    growNegative = false;
  }
  int64_t x0 = 0;
  int64_t y0 = 0;
  int64_t x1 = 0;
  int64_t y1 = 0;
  while (growPositive || growNegative) {
    if (growPositive) {
      edgeAt(positive + 1, x0, y0, x1, y1);
      if (edgeFree(x0, y0, x1, y1)) {
        ++positive;
      } else {
        growPositive = false;
      }
    }
    if (growNegative) {
      edgeAt(-(negative + 1), x0, y0, x1, y1);
      if (edgeFree(x0, y0, x1, y1)) {
        ++negative;
      } else {
        growNegative = false;
      }
    }
  }
  int64_t c1x = 0;
  int64_t c1y = 0;
  int64_t c2x = 0;
  int64_t c2y = 0;
  int64_t c3x = 0;
  int64_t c3y = 0;
  int64_t c4x = 0;
  int64_t c4y = 0;
  edgeAt(positive, c1x, c1y, c2x, c2y);
  edgeAt(-negative, c4x, c4y, c3x, c3y);
  const auto clampX = [&](const int64_t v) {
    return static_cast<uint32_t>(std::clamp<int64_t>(v, 0, w - 1));
  };
  const auto clampY = [&](const int64_t v) {
    return static_cast<uint32_t>(std::clamp<int64_t>(v, 0, h - 1));
  };
  return {.minX = clampX(std::min({c1x, c2x, c3x, c4x})),
          .maxX = clampX(std::max({c1x, c2x, c3x, c4x})),
          .minY = clampY(std::min({c1y, c2y, c3y, c4y})),
          .maxY = clampY(std::max({c1y, c2y, c3y, c4y}))};
}

} // namespace mqt::scpd::routing
