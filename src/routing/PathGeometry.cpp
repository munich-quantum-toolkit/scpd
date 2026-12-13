/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/routing/PathGeometry.hpp"

#include "mqt-scpd/flatbuffers/geometry.hpp"
#include "mqt-scpd/routing/Path.hpp"
#include "mqt-scpd/routing/Primitives.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace mqt::scpd::routing {

SegmentedPath reconstructSegments(const MovePrimitives& primitives,
                                  const Path& path) {
  SegmentedPath result;
  auto& segments = result.segments;
  bool started = false;
  Heading heading = 0;
  uint16_t primitive = 0;
  uint32_t x = 0;
  uint32_t y = 0;
  double length = 0.0;
  for (const PathPoint& point : path) {
    if (!started || heading != point.heading || primitive != point.primitive) {
      started = true;
      heading = point.heading;
      primitive = point.primitive;
      x = point.x;
      y = point.y;
      length += primitives.cost(point.heading, point.primitive);
      PathSegment segment;
      segment.heading = heading;
      segment.primitive = primitive;
      segment.straight = false;
      segment.cells = {point};
      segment.lengthAt = {length};
      segments.push_back(std::move(segment));
    } else if (!segments.empty() && primitives.isStraight(heading, primitive) &&
               !(x == point.x && y == point.y)) {
      length += primitives.cost(point.heading, point.primitive);
      PathSegment& segment = segments.back();
      segment.lengthAt.push_back(length);
      segment.straight = true;
      segment.cells.push_back(point);
      x = point.x;
      y = point.y;
    } else if (!segments.empty() &&
               !primitives.isStraight(heading, primitive) &&
               !(x == point.x && y == point.y)) {
      // A turn primitive lists every cell it sweeps under one tag. The
      // segment stays one step; its recorded cell follows to the last one,
      // which is the true end of the arc.
      segments.back().cells[0] = point;
      x = point.x;
      y = point.y;
    }
  }
  result.nominalLength = length;
  return result;
}

namespace {

/// The length of a step as `std::hypot` gives it: a step along an axis is as
/// long as its other leg, which `std::hypot` returns exactly.
[[nodiscard]] double stepLength(const double dx, const double dy) {
  if (dy == 0.0) {
    return std::abs(dx);
  }
  if (dx == 0.0) {
    return std::abs(dy);
  }
  return std::hypot(dx, dy);
}

/// `stepLength` that keeps the length of every step it computes, by the bits
/// of its two legs: the steps of a rendered path repeat the same few legs
/// (a straight cell renders as ten equal steps), and a lookup costs less
/// than `std::hypot`. A slot holds the step seen last of those that share
/// it; a step along an axis takes no slot.
class StepLengths {
public:
  [[nodiscard]] double operator()(const double dx, const double dy) {
    if (dy == 0.0) {
      return std::abs(dx);
    }
    if (dx == 0.0) {
      return std::abs(dy);
    }
    const auto keyX = std::bit_cast<std::uint64_t>(dx);
    const auto keyY = std::bit_cast<std::uint64_t>(dy);
    auto& slot = slots_[static_cast<std::size_t>(
        ((keyX * 0x9e3779b97f4a7c15ULL) ^ (keyY * 0xc2b2ae3d27d4eb4fULL)) >>
        (64U - SLOT_BITS))];
    if (slot.keyX != keyX || slot.keyY != keyY) {
      // No step that reaches here has a leg of zero, so the zero keys of an
      // empty slot never match.
      slot = {.keyX = keyX, .keyY = keyY, .length = std::hypot(dx, dy)};
    }
    return slot.length;
  }

private:
  static constexpr unsigned SLOT_BITS = 10;
  struct Slot {
    std::uint64_t keyX = 0;
    std::uint64_t keyY = 0;
    double length = 0.0;
  };
  std::array<Slot, std::size_t{1} << SLOT_BITS> slots_{};
};

/// The points `samplePath` renders a path to, cell by cell, and the length
/// `polylineLength` gives them, summed in the same order.
class LengthWalk {
public:
  LengthWalk(const PathPoint& start, StepLengths& lengths)
      : xCurrent_(static_cast<double>(start.x)),
        yCurrent_(static_cast<double>(start.y)), xBefore_(xCurrent_),
        yBefore_(yCurrent_), lengths_(lengths) {}

  /// Renders a cell with the samples of `move` after the origin, moved to
  /// the cell before and bent onto the cell by the error at the last sample,
  /// spread over the samples in equal parts. A cell the error takes further
  /// than the taper, or a move without samples, renders as the cell alone.
  void render(const PathPoint& cell, const Primitive* move) {
    constexpr double maxTaper = 20.0;
    constexpr double zeroDisplacement = 1e-6;
    const auto trueX = static_cast<double>(cell.x);
    const auto trueY = static_cast<double>(cell.y);
    if (std::abs(trueX - xCurrent_) < zeroDisplacement &&
        std::abs(trueY - yCurrent_) < zeroDisplacement) {
      return;
    }
    // The sum, the last point and the cell before as locals, which the
    // compiler keeps in registers: the members would go through memory at
    // every point.
    double total = total_;
    double xBefore = xBefore_;
    double yBefore = yBefore_;
    const double xFrom = xCurrent_;
    const double yFrom = yCurrent_;
    const auto step = [&](const double x, const double y) {
      total += lengths_(x - xBefore, y - yBefore);
      xBefore = x;
      yBefore = y;
    };
    const std::size_t added = move != nullptr && !move->samples.empty()
                                  ? move->samples.size() - 1
                                  : 0;
    if (added == 0) {
      step(trueX, trueY);
    } else {
      const auto& samples = move->samples;
      const double errX = trueX - (xFrom + samples[added].x());
      const double errY = trueY - (yFrom + samples[added].y());
      if (std::sqrt((errX * errX) + (errY * errY)) > maxTaper) {
        step(trueX, trueY);
      } else {
        for (std::size_t k = 0; k < added; ++k) {
          const double t =
              static_cast<double>(k + 1) / static_cast<double>(added);
          step((xFrom + samples[k + 1].x()) + (t * errX),
               (yFrom + samples[k + 1].y()) + (t * errY));
        }
      }
    }
    total_ = total;
    xBefore_ = xBefore;
    yBefore_ = yBefore;
    xCurrent_ = trueX;
    yCurrent_ = trueY;
  }

  /// The length of the points rendered so far.
  [[nodiscard]] double total() const { return total_; }

private:
  /// The sum so far.
  double total_ = 0.0;
  /// The last cell rendered.
  double xCurrent_;
  double yCurrent_;
  /// The last point rendered.
  double xBefore_;
  double yBefore_;
  StepLengths& lengths_;
};

/// The rendering shared by both samplers.
std::vector<Point> render(const MovePrimitives& primitives, const Path& path,
                          const PathPoint start,
                          std::vector<PathSegment>& segments,
                          std::vector<std::pair<std::size_t, bool>>* bounds) {
  segments = reconstructSegments(primitives, path).segments;
  std::vector<Point> points;
  if (bounds != nullptr) {
    bounds->clear();
  }
  if (segments.empty()) {
    return points;
  }
  double xCurrent = start.x;
  double yCurrent = start.y;
  points.emplace_back(xCurrent, yCurrent);
  double accumulated = 0.0;
  // A residual larger than this is a broken path, not rounding; then the
  // rendering jumps to the true cell instead of stretching a huge curve.
  constexpr double maxTaper = 20.0;
  constexpr double zeroDisplacement = 1e-6;

  for (std::size_t j = 0; j < segments.size(); ++j) {
    PathSegment& segment = segments[j];
    if (bounds != nullptr) {
      bounds->emplace_back(points.empty() ? 0 : points.size() - 1,
                           segment.straight);
    }
    for (uint32_t i = 0; i < segment.steps(); ++i) {
      const PathPoint& cell = segment.cells[i];
      const auto trueX = static_cast<double>(cell.x);
      const auto trueY = static_cast<double>(cell.y);
      if (std::abs(trueX - xCurrent) < zeroDisplacement &&
          std::abs(trueY - yCurrent) < zeroDisplacement) {
        segment.lengthAt[i] = accumulated;
        continue;
      }
      const Primitive* primitive =
          primitives.find(segment.heading, segment.primitive);
      const std::size_t unitStart = points.size();
      if (primitive != nullptr) {
        // The first sample is the origin and is skipped.
        for (std::size_t k = 1; k < primitive->samples.size(); ++k) {
          const Point& s = primitive->samples[k];
          points.emplace_back(xCurrent + s.x(), yCurrent + s.y());
        }
      }
      if (points.size() > unitStart) {
        const double errX = trueX - points.back().x();
        const double errY = trueY - points.back().y();
        if (std::sqrt((errX * errX) + (errY * errY)) > maxTaper) {
          points.resize(unitStart);
          points.emplace_back(trueX, trueY);
        } else {
          const std::size_t added = points.size() - unitStart;
          for (std::size_t k = 0; k < added; ++k) {
            const double t =
                static_cast<double>(k + 1) / static_cast<double>(added);
            Point& p = points[unitStart + k];
            p = Point(p.x() + (t * errX), p.y() + (t * errY));
          }
        }
      } else {
        points.emplace_back(trueX, trueY);
      }
      xCurrent = trueX;
      yCurrent = trueY;
      double increment = 0.0;
      for (std::size_t p = unitStart; p < points.size(); ++p) {
        increment += stepLength(points[p].x() - points[p - 1].x(),
                                points[p].y() - points[p - 1].y());
      }
      accumulated += increment;
      segment.lengthAt[i] = accumulated;
    }
  }
  return points;
}

} // namespace

std::vector<Point> samplePath(const MovePrimitives& primitives, Path& path,
                              const PathPoint start,
                              std::vector<PathSegment>& segments) {
  path.erase(std::unique(path.begin(), path.end(),
                         [](const PathPoint& a, const PathPoint& b) {
                           return a.samePlace(b);
                         }),
             path.end());
  return render(primitives, path, start, segments, nullptr);
}

std::vector<Point>
samplePathFromSecond(const MovePrimitives& primitives, Path path,
                     const PathPoint start, std::vector<PathSegment>& segments,
                     std::vector<std::pair<std::size_t, bool>>* segmentBounds) {
  if (!path.empty()) {
    path.erase(path.begin());
  }
  return render(primitives, path, start, segments, segmentBounds);
}

double polylineLength(const std::span<const Point> points) {
  double total = 0.0;
  for (std::size_t i = 1; i < points.size(); ++i) {
    total += stepLength(points[i].x() - points[i - 1].x(),
                        points[i].y() - points[i - 1].y());
  }
  return total;
}

double renderedLength(const MovePrimitives& primitives, const Path& path) {
  if (path.empty()) {
    return 0.0;
  }
  // The walk of `samplePath` and `polylineLength` in one pass, without the
  // copy of the path, its segments or the polyline: the steps are rendered
  // in the order the segments hold them, and every point adds its distance
  // from the one before, so the sum is the polyline's to the last bit. A
  // straight segment renders each cell as it comes; a turn renders once, on
  // the last cell it sweeps, so a turn waits until the next segment begins.
  thread_local StepLengths stepLengths;
  LengthWalk walk(path.front(), stepLengths);
  // The segment state of `reconstructSegments`, over the path with its
  // consecutive repeats of a cell dropped, and the move of the segment.
  bool started = false;
  Heading heading = 0;
  uint16_t primitive = 0;
  uint32_t x = 0;
  uint32_t y = 0;
  const Primitive* move = nullptr;
  bool straight = false;
  const PathPoint* turnEnd = nullptr;
  const PathPoint* kept = nullptr;
  for (const PathPoint& point : path) {
    if (kept != nullptr && kept->samePlace(point)) {
      continue;
    }
    kept = &point;
    if (!started || heading != point.heading || primitive != point.primitive) {
      if (turnEnd != nullptr) {
        walk.render(*turnEnd, move);
        turnEnd = nullptr;
      }
      started = true;
      heading = point.heading;
      primitive = point.primitive;
      x = point.x;
      y = point.y;
      move = primitives.find(heading, primitive);
      straight = primitives.isStraight(heading, primitive);
      if (straight) {
        walk.render(point, move);
      } else {
        turnEnd = &point;
      }
    } else if (!(x == point.x && y == point.y)) {
      x = point.x;
      y = point.y;
      if (straight) {
        walk.render(point, move);
      } else {
        turnEnd = &point;
      }
    }
  }
  if (turnEnd != nullptr) {
    walk.render(*turnEnd, move);
  }
  return walk.total();
}

uint32_t countBends(const Path& path) {
  if (path.size() < 3) {
    return 0;
  }
  uint32_t bends = 0;
  int64_t dxPrev = static_cast<int64_t>(path[1].x) - path[0].x;
  int64_t dyPrev = static_cast<int64_t>(path[1].y) - path[0].y;
  for (std::size_t i = 2; i < path.size(); ++i) {
    const int64_t dx = static_cast<int64_t>(path[i].x) - path[i - 1].x;
    const int64_t dy = static_cast<int64_t>(path[i].y) - path[i - 1].y;
    if (dx != dxPrev || dy != dyPrev) {
      ++bends;
    }
    dxPrev = dx;
    dyPrev = dy;
  }
  return bends;
}

} // namespace mqt::scpd::routing
