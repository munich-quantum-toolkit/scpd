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
#include "mqt-scpd/pipeline/BandWalk.hpp"
#include "mqt-scpd/pipeline/mqt_scpd_pipeline_export.hpp"

#include <cstdint>
#include <functional>
#include <optional>
#include <span>

namespace mqt::scpd::pipeline {

/// What closes a cell inside the box of a feedline edge's corridor
/// (`writeEdgeBox`).
struct EdgeBoxClosed {
  /// Grids of the corridor's size: a cell that any of them sets is closed. A
  /// null grid closes nothing.
  std::span<const grid::BitGrid* const> grids;
  /// The box the edge has to stay in, if it has one: every cell outside it is
  /// closed.
  std::optional<BandWalk::Box> held;
  /// A grid of the corridor's size whose set cells are closed, except where
  /// `exempt` holds. Null closes nothing.
  const grid::BitGrid* keepOut = nullptr;
  /// Whether the cell (x, y), set in `keepOut`, stays open. Without a
  /// function every cell `keepOut` sets is closed.
  std::function<bool(std::int64_t, std::int64_t)> exempt;
};

/**
 * @brief Writes the corridor of a feedline edge before its fences are drawn:
 * every cell outside the edge's box closed, and the cells inside it closed
 * where @p closed closes them and open elsewhere.
 *
 * The cells inside the box are read and written 64 at a time.
 *
 * @param corridor The corridor, where a set bit closes a cell. Every cell of
 * it is written.
 * @param box The box of the edge. It lies in the grid and holds a cell.
 * @param closed What closes a cell inside the box.
 */
MQT_SCPD_PIPELINE_EXPORT void writeEdgeBox(grid::BitGrid& corridor,
                                           const BandWalk::Box& box,
                                           const EdgeBoxClosed& closed);

} // namespace mqt::scpd::pipeline
