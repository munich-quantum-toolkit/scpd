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
#include "mqt-scpd/routing/Primitives.hpp"
#include "mqt-scpd/routing/mqt_scpd_routing_export.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <utility>
#include <vector>

namespace mqt::scpd::routing {

/// Whether a meander may run over a cell.
using CellPredicate = std::function<bool(uint32_t x, uint32_t y)>;

/// What a meander pays for running over a cell.
using CellPrice = std::function<uint32_t(uint32_t x, uint32_t y)>;

/**
 * @brief The shape of a meander and where it may go.
 *
 * Every figure is in cells of the grid that the path runs on. None of them is
 * a design rule: they shape the meander and do not judge it.
 */
struct MeanderOptions {
  /// The width of the grid. A meander stays on the grid, and the spliced path
  /// is tested for meeting itself on it.
  uint32_t width = 0;
  /// The height of the grid.
  uint32_t height = 0;
  /// How many cells a meander keeps clear of the edge of the grid.
  uint32_t safety = 2;
  /// The shortest run between the two legs of a meander, which keeps the legs
  /// apart.
  uint32_t legSpacing = 25;
  /// The cells of the straight runs at the start of the path that a meander
  /// leaves alone.
  uint32_t startMargin = 4;
  /// The cells of the path before this index that a meander leaves alone as
  /// well.
  std::size_t keepBefore = 0;
  /// A missing length below this is lengthened by this much more, so that
  /// the meander has a shape at all.
  double smallDeficitMargin = 50.0;
  /// What one change of direction costs, against the price of the cells.
  double bendPrice = 10.0;
  /// Whether the path has to land within `tolerance` of the required length
  /// rather than reach it. A meander then is built shallower as well as
  /// deeper until its rendering lands there.
  bool exact = false;
  /// How far the length of the path may miss the required length when
  /// `exact` is set, in cells.
  double tolerance = 0.0;
  /// Cell dimensions relative to the smaller grid step, used for length
  /// measurements.
  flatbuffers::geometry::Point cellSize{1.0, 1.0};
};

/// What an insertion came to.
struct MeanderResult {
  /// Whether the path is at least the required length now, with or without
  /// a meander, or within the tolerance of it when `exact` is set.
  bool reached = false;
  /// Whether the path is longer than the required length and the tolerance
  /// when `exact` is set. Nothing makes a path shorter, so it stays as it is.
  bool tooLong = false;
  /// Whether a meander was spliced in.
  bool inserted = false;
  /// The rendered length of the path before the insertion, in cells.
  double lengthBefore = 0.0;
  /// The rendered length of the path after the insertion, in cells.
  double lengthAfter = 0.0;
  /// How many placements were tried.
  uint32_t candidates = 0;
  /// How many cells of the path lie on a straight run.
  uint32_t straightCells = 0;
  /// How many of those cells the start margin and `keepBefore` leave alone.
  uint32_t reserved = 0;
  /// The widest span, in cells along an axis, of any pair of the rest. A loop
  /// needs a span of `legSpacing` and two bend radii.
  uint32_t widestSpan = 0;
  /// The box of the cells spliced in, the turns onto the loop and back
  /// included. A path without a new meander has an empty box, whose
  /// minimum lies above its maximum on both axes.
  CellBox meander{.minX = 1, .maxX = 0, .minY = 1, .maxY = 0};

  /**
   * @brief Why the placements that were tried did not fit.
   *
   * A path that stays short says what stood in its way. A loop refused for
   * want of room is a different problem from a loop refused because no pair
   * of the path lies far enough apart to carry it.
   */
  struct Refusals {
    /// The two turned ends do not face each other.
    uint32_t headingsApart = 0;
    /// The pair lies closer than `legSpacing` and the two radii.
    uint32_t tooClose = 0;
    /// The stretch that the loop replaces is already longer than wanted.
    uint32_t noDepth = 0;
    /// The far edge of the loop leaves the grid.
    uint32_t outsideBox = 0;
    /// The loop does not come back to the far end of the pair.
    uint32_t noJoin = 0;
    /// A cell of the loop or of its turns may not be entered.
    uint32_t blocked = 0;
    /// The spliced path meets itself.
    uint32_t selfCrossing = 0;
    /// No rendering of the loop met the required length, or, when `exact`
    /// is set, landed within the tolerance of it.
    uint32_t offLength = 0;

    /**
     * @brief Lists every refusal that happened.
     * @return The refusals by name and count, the most frequent first.
     */
    [[nodiscard]] MQT_SCPD_ROUTING_EXPORT
        std::vector<std::pair<const char*, uint32_t>>
        said() const;
  };
  /// Why the placements were refused.
  Refusals refusals;
};

/**
 * @brief Lengthens a path to a required length by splicing one meander into
 * it.
 *
 * A path that is long enough stays as it is. Otherwise the function pairs the
 * cells of the straight runs of the path. For every pair it turns each end
 * onto a heading across the pair, with one or two moves of the primitives,
 * and builds a rectangular loop between the turned ends: as deep as the
 * missing length makes it and as wide as the pair lies apart. A loop that
 * leaves the grid or meets a closed cell is built again with more and
 * shallower fingers. Across a pair along a diagonal the loop runs along the
 * other diagonal first. A placement fits when every cell of it may be entered
 * and the spliced path does not meet itself.
 *
 * With `exact` set, a path within the tolerance of the required length stays
 * as it is, a longer one is too long, and a meander has to land within the
 * tolerance. A loop may then also be flatter than the length asks, by up to
 * the tolerance.
 *
 * Every placement that fits is scored by the price of its cells and
 * `bendPrice` per change of direction, and the cheapest one is taken. The
 * pairs are tried by span, the smallest first: first about a hundred cells
 * apart, then, when nothing fits, every cell with spans of up to 150 cells,
 * and only then with loops along the diagonals. The length is measured as
 * samplePath() renders the path.
 *
 * @param primitives The primitive tables that @p original refers to.
 * @param original The path. It carries the meander when one was inserted, and
 * is unchanged otherwise.
 * @param required The length the path has to reach, in cells.
 * @param enterable Whether a cell may carry the meander.
 * @param options The shape of the meander.
 * @param price What a cell costs.
 * @return What came of the insertion.
 */
[[nodiscard]] MQT_SCPD_ROUTING_EXPORT MeanderResult
insertMeander(const MovePrimitives& primitives, Path& original, double required,
              const CellPredicate& enterable, const MeanderOptions& options,
              const CellPrice& price);

} // namespace mqt::scpd::routing
