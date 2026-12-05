/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/grid/GridMetrics.hpp"

#include "mqt-scpd/flatbuffers/design.hpp"
#include "mqt-scpd/flatbuffers/geometry.hpp"
#include "mqt-scpd/geometry/Geometry.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>

namespace mqt::scpd::grid {

namespace {

/// A ratio that exceeds a whole number by less than this fraction of itself
/// rounds to that whole number. So a cell step that lies a rounding error
/// below an exact fraction of a length does not add a cell. Up to 2^32 cells
/// the tolerance stays below a hundredth of a cell.
constexpr double CEIL_TOLERANCE = 1e-12;

/// How far a ratio may lie from a whole number, relative to itself, and still
/// count as that whole number. It absorbs the rounding of a decimal pitch
/// such as 50 / 10.
constexpr double MULTIPLE_TOLERANCE = 1e-9;

/// Rounds a positive ratio up to a whole number, less CEIL_TOLERANCE.
double ceilWithTolerance(const double ratio) {
  return std::ceil(ratio - (ratio * CEIL_TOLERANCE));
}

/// Converts a number of cells to uint32_t.
/// @throws std::length_error If the number does not fit into uint32_t.
uint32_t cellCount(const double count) {
  if (!(count <= static_cast<double>(std::numeric_limits<uint32_t>::max()))) {
    throw std::length_error("a number of cells is at most 2^32 - 1");
  }
  return static_cast<uint32_t>(count);
}

/// Checks that every bound of a box is finite.
/// @throws std::invalid_argument If a bound is infinite or not a number.
void requireFiniteBounds(const BoundingBox& box) {
  if (!std::isfinite(box.minX) || !std::isfinite(box.minY) ||
      !std::isfinite(box.maxX) || !std::isfinite(box.maxY)) {
    throw std::invalid_argument("a grid needs a box with finite bounds");
  }
}

/// Checks whether a length is positive and finite.
bool isPositiveAndFinite(const double length) {
  return length > 0.0 && std::isfinite(length);
}

} // namespace

GridMetrics GridMetrics::fit(const BoundingBox& box, const uint32_t width,
                             const uint32_t height) {
  if (width < 2 || height < 2) {
    throw std::invalid_argument("a grid needs at least two cells per axis");
  }
  requireFiniteBounds(box);
  const double cellWidth = box.width() / (width - 1);
  const double cellHeight = box.height() / (height - 1);
  if (!isPositiveAndFinite(cellWidth) || !isPositiveAndFinite(cellHeight)) {
    throw std::invalid_argument("a grid needs a positive, finite cell step");
  }
  return {.width = width,
          .height = height,
          .origin = Point(box.minX, box.minY),
          .cellWidth = cellWidth,
          .cellHeight = cellHeight};
}

GridMetrics GridMetrics::fitWidth(const BoundingBox& box,
                                  const uint32_t width) {
  if (width < 2) {
    throw std::invalid_argument("a grid needs at least two cells per axis");
  }
  requireFiniteBounds(box);
  if (!isPositiveAndFinite(box.width()) || !isPositiveAndFinite(box.height())) {
    throw std::invalid_argument(
        "a grid needs a box with a positive, finite extent");
  }
  const uint32_t height =
      cellCount(std::round(width * (box.height() / box.width())));
  return fit(box, width, std::max<uint32_t>(height, 2));
}

GridMetrics GridMetrics::refined(const uint32_t factor) const {
  if (factor == 0) {
    throw std::invalid_argument("a refinement factor must be at least one");
  }
  const double scale = factor;
  return fit(box(), cellCount(width * scale), cellCount(height * scale));
}

BoundingBox GridMetrics::box() const {
  return {.minX = origin.x(),
          .minY = origin.y(),
          .maxX = origin.x() + (cellWidth * (width - 1)),
          .maxY = origin.y() + (cellHeight * (height - 1))};
}

Point GridMetrics::toCell(const Point point) const {
  return {(point.x() - origin.x()) / cellWidth,
          (point.y() - origin.y()) / cellHeight};
}

Point GridMetrics::toLayout(const double x, const double y) const {
  return {origin.x() + (x * cellWidth), origin.y() + (y * cellHeight)};
}

std::optional<DCoord> GridMetrics::roundToCell(const Point point) const {
  const Point cell = toCell(point);
  // std::llround leaves the result unspecified for a value that is not a
  // number or does not fit into its result. Every value in (-1, count) fits,
  // and every value outside rounds off the grid, so the range test comes
  // first.
  const auto nearGrid = [](const double value, const uint32_t count) {
    return value > -1.0 && value < static_cast<double>(count);
  };
  if (!nearGrid(cell.x(), width) || !nearGrid(cell.y(), height)) {
    return std::nullopt;
  }
  const auto x = std::llround(cell.x());
  const auto y = std::llround(cell.y());
  if (!contains(x, y)) {
    return std::nullopt;
  }
  return DCoord(static_cast<uint32_t>(x), static_cast<uint32_t>(y));
}

DCoord GridMetrics::clampToCell(const Point point) const {
  if (width == 0 || height == 0) {
    throw std::invalid_argument("a grid without cells has no cell to clamp to");
  }
  const Point cell = toCell(point);
  if (std::isnan(cell.x()) || std::isnan(cell.y())) {
    throw std::invalid_argument(
        "a point to clamp onto the grid is not a number");
  }
  // The clamp comes before the rounding, so std::llround only sees values on
  // the grid.
  const auto x =
      std::llround(std::clamp(cell.x(), 0.0, static_cast<double>(width) - 1.0));
  const auto y = std::llround(
      std::clamp(cell.y(), 0.0, static_cast<double>(height) - 1.0));
  return {static_cast<uint32_t>(x), static_cast<uint32_t>(y)};
}

GridMetrics routerGrid(const GridMetrics& capacity, const double unitDivision) {
  if (!(unitDivision > 0.0)) {
    throw std::invalid_argument("the router cell size must be positive");
  }
  const BoundingBox box = capacity.box();
  const double capacityCellWidth = box.width() / capacity.width;
  const double capacityCellHeight = box.height() / capacity.height;
  const double perCellX =
      std::max(ceilWithTolerance(capacityCellWidth / unitDivision), 1.0);
  const double perCellY =
      std::max(ceilWithTolerance(capacityCellHeight / unitDivision), 1.0);
  return GridMetrics::fit(box, cellCount(capacity.width * perCellX),
                          cellCount(capacity.height * perCellY));
}

GridMetrics routerGridSnapped(const GridMetrics& capacity, const double cell,
                              const double snap) {
  if (!isPositiveAndFinite(cell) || !isPositiveAndFinite(snap)) {
    throw std::invalid_argument(
        "the router cell size and the lattice pitch must be positive");
  }
  const double steps = snap / cell;
  if (std::abs(steps - std::round(steps)) > MULTIPLE_TOLERANCE * steps) {
    throw std::invalid_argument(
        "the lattice pitch must be a whole multiple of the router cell size");
  }
  const BoundingBox box = capacity.box();
  requireFiniteBounds(box);
  const double x0 = std::floor(box.minX / snap) * snap;
  const double y0 = std::floor(box.minY / snap) * snap;
  GridMetrics grid;
  grid.origin = Point{x0, y0};
  grid.cellWidth = cell;
  grid.cellHeight = cell;
  grid.width = cellCount(ceilWithTolerance((box.maxX - x0) / cell) + 1.0);
  grid.height = cellCount(ceilWithTolerance((box.maxY - y0) / cell) + 1.0);
  return grid;
}

uint32_t cellsFor(const double distance, const GridMetrics& grid) {
  if (!(distance > 0.0)) {
    return 0;
  }
  const double step = std::min(grid.cellWidth, grid.cellHeight);
  return cellCount(ceilWithTolerance(distance / step));
}

BoundingBox chipBounds(const flatbuffers::design::ChipT& chip) {
  std::optional<BoundingBox> box;
  const auto extend = [&](const Point point) {
    if (box) {
      box->extend(point);
    } else {
      box = BoundingBox{.minX = point.x(),
                        .minY = point.y(),
                        .maxX = point.x(),
                        .maxY = point.y()};
    }
  };
  for (const auto& obstacle : chip.obstacles) {
    if (obstacle == nullptr) {
      continue;
    }
    for (const auto& vertex : obstacle->vertices) {
      extend(vertex);
    }
  }
  for (const auto& port : chip.ports) {
    if (port != nullptr) {
      extend(port->center);
    }
  }
  if (!box) {
    throw std::invalid_argument(
        "a chip without vertices and ports has no bounds");
  }
  return *box;
}

} // namespace mqt::scpd::grid
