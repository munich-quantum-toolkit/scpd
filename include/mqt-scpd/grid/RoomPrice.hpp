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

#include "mqt-scpd/grid/BitGrid.hpp"
#include "mqt-scpd/grid/PriceGrid.hpp"
#include "mqt-scpd/grid/mqt_scpd_grid_export.hpp"

#include <cstdint>
#include <vector>

namespace mqt::scpd::grid {

/// The memory of `priceRoom`. A call sizes it to its box, so a later call
/// on a box no larger allocates nothing.
struct RoomFields {
  /// The distances of a box, in one type.
  template <typename Distance> struct Fields {
    /// Per cell of the box, row by row, the distance to the nearest wall
    /// and the distance to the middle of the room.
    std::vector<Distance> wall;
    std::vector<Distance> middle;
    /// Per column of the box, what a chamfer pass gives a cell before the
    /// cell beside it: the least of its own value and one more than each of
    /// the three cells of the row before, or its own value at a wall of the
    /// middle distance.
    std::vector<Distance> least;
  };
  /// The distances in 16 bits, which hold every distance of a box that is
  /// not very long, and in 32 bits for the rest.
  Fields<std::uint16_t> narrow;
  Fields<std::int32_t> wide;
  /// Per row of the box, its first and its last open cell inside the
  /// border.
  std::vector<std::int64_t> first;
  std::vector<std::int64_t> last;
};

/// Price the open cells of a box by where they stand between the middle of
/// their room and its wall.
///
/// The cells set in `closed` and the border of the box, the cells with x
/// equal to `minX` or `maxX` or y equal to `minY` or `maxY`, are walls. Two
/// chamfer passes, down the box and then up it, give every cell its distance
/// to the nearest wall, where a step to each of the eight neighbours counts
/// one. The open cells that no neighbour exceeds in that distance are the
/// middle of the room. Two more passes give every open cell its distance to
/// the middle; these passes carry no distance through a wall. An open cell
/// inside the border then costs `price` times its distance to the middle
/// over the sum of its two distances, rounded to the nearest whole number
/// with a half up: the middle costs nothing, and a cell beside the wall costs
/// most. A wall, an open cell that the passes from the middle do not reach,
/// and every cell outside the box keep their prices in `prices`. The call
/// marks the cells it writes in `prices` (`PriceGrid::mark`).
///
/// @throws std::invalid_argument when the box does not lie inside the grid
/// of `closed`, or when `prices` does not hold a price per cell of that
/// grid.
MQT_SCPD_GRID_EXPORT void priceRoom(const BitGrid& closed, std::int64_t minX,
                                    std::int64_t minY, std::int64_t maxX,
                                    std::int64_t maxY, std::uint8_t price,
                                    RoomFields& fields, PriceGrid& prices);

} // namespace mqt::scpd::grid
