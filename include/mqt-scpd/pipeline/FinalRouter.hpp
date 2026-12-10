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

#include "mqt-scpd/pipeline/Stages.hpp"
#include "mqt-scpd/pipeline/mqt_scpd_pipeline_export.hpp"

#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace mqt::scpd::pipeline {

/// The name of the first phase of the Final stage, as FinalPhase.name carries
/// it.
inline constexpr std::string_view PRE_FEEDLINE_ROUTING = "pre-feedline-routing";

/// The name of the second phase of the Final stage, as FinalPhase.name
/// carries it.
inline constexpr std::string_view PRE_FEEDLINE_REFINEMENT =
    "pre-feedline-refinement";

/// The name of the third phase of the Final stage, as FinalPhase.name
/// carries it.
inline constexpr std::string_view FEEDLINE_INSERTION = "feedline-insertion";

/// The bend radius of every wire the Final stage draws, in router cells.
inline constexpr std::uint32_t FINAL_BEND_RADIUS = 5;

/**
 * @brief The most cells a router grid may have.
 *
 * The Final stage holds about 85 bytes per router cell, 64 of them for the
 * search states of the eight headings. At the limit, the persistent grids alone
 * take about 5.4 GB. Working memory and artifacts add to the peak.
 * The largest benchmark chip, 69q, routes on about 29 million cells at the
 * default `router_cell_size`. Halving the cell size roughly quadruples the
 * cell count and exceeds the limit on that chip.
 */
inline constexpr std::uint64_t MAX_ROUTER_CELLS = 64'000'000;

/**
 * @brief Lists what would stop the Final stage, before any stage runs.
 *
 * The check reads only the chip and the configuration:
 *
 * - the router grid has at most MAX_ROUTER_CELLS cells and 65535 per axis;
 * - `[design_rules] min_bend_radius` fits the tightest physical turn on the
 *   resolved grid, including rectangular cells when snapping is disabled;
 * - `wire_proximity_penalty_norm` and `static_proximity_penalty_norm` come to
 *   at most 127 on the router grid, and `bend_penalty_norm` to at most 65535;
 * - the discs that `max_relaxation` and `length_point_clearance` price hold
 *   at most 16 million cells together.
 *
 * The stage refuses the same configurations. A configuration that
 * detailGridProblem() refuses yields no problem here.
 *
 * @param chip The classified chip, whose box the router grid covers.
 * @param config The run configuration.
 * @return The problems, empty when there are none.
 */
[[nodiscard]] MQT_SCPD_PIPELINE_EXPORT std::vector<std::string>
finalProblems(const ChipT& chip, const ConfigT& config);

/**
 * @brief Creates the Dubins final router.
 *
 * The router runs a curvature-constrained A* search over move primitives of
 * one bend radius, on a router grid of `[stages.final] router_cell_size` layout
 * units. The grid keeps the obstacle spacing as a closed band around the
 * artwork, and an approach band in front of every routable port, so that a wire
 * reaches its port straight.
 *
 * Every wire starts on the path that the Detail stage drew. The router sweeps
 * the wires, alternating forward and backward, and offers each wire a way of
 * its own inside a band of `corridor_spacings` wire spacings around the way
 * it has. The two neighbors of the wire in the ring fence the search, with
 * the clearance of `[design_rules] min_wire_spacing` around their ways. A
 * wire that finds no way releases its neighbors in the ring one more at a
 * time, up to `max_relaxation`, and searches again; then the search pays for
 * leaving the lane between its two neighbors and for coming near the wires
 * it released. A wire that finds no way at any level restores the released
 * wires. A released wire is drawn again later in the sweep.
 *
 * The first phase, the pre-feedline routing, sweeps the wires of the inner
 * circuit for `inner_rounds` rounds and then the wires of the ring for
 * `rounds` rounds. A pass ends early when four rounds in a row bring no wire
 * fewer fails. A resonator gets a meander where its way is shorter than the
 * target resonator length, and a way without room for the meander counts as
 * no way. The meander stays where the coupler leaves it, inside the box that
 * the stubs of the launchers leave open. In the ring, the length point of
 * each resonator neighbor, where the coupler goes in later, is closed to the
 * search by `length_point_clearance`. The wires that the sweep leaves without
 * a way are searched again with the length points priced rather than closed.
 *
 * The second phase, the pre-feedline refinement, sweeps the wires of the ring
 * again for `refinement_rounds` rounds, inside a band of
 * `refinement_corridor_spacings` wire spacings around the way each wire has.
 * The `refinement_fence_pairs` nearest ring neighbors of the wire to each side
 * fence the search, and the length points of its two ring neighbors stay
 * closed. Each cell costs more the closer it lies to the edge of the room
 * that the band, the fences, the artwork and the closed length points leave,
 * so that a wire moves to the middle of its room. A wire that finds no way is
 * searched once more with the length points priced, when they have a
 * clearance and a price. A resonator that has no way long enough yet is
 * searched once more without the price of the room when the way found has no
 * room for its meander. A wire takes the way found only when it comes within
 * the wire spacing of other wires in no more cells than the way it had, and
 * only of wires the old way came within the wire spacing of. At spacing
 * below one router cell, a new way can neither add crossings nor cross a
 * wire the old way did not cross.
 *
 * The third phase, the feedline insertion, puts a coupler on every
 * resonator and draws the feedline chains of the assignment through them.
 * Every resonator gets its options: a pad at the place of its way where what
 * is left to the qubit, the lead off the pad included, comes closest to the
 * target length times `coupler_bias`, turned by each offset of the insertion,
 * left from either corner of the pad, plain or with a jog of `coupler_jog`.
 * An option that leaves the resonator longer than the target and its
 * tolerance, or shorter by more than `coupler_max_shortfall`, is refused, and
 * so is one whose pad, lead or feedline run meets the artwork or the approach
 * of a port. Two neighbors of a chain that no plain wire runs between get
 * options built as one unit, moved up to `coupler_shift`. Every chain is then
 * searched greedy and on its own: every coupler is weighed on every option,
 * its feedline edges routed against the other edges of the chain, and takes
 * the one whose edges turn least. A chain that runs through what a chain
 * before it left standing is searched again. Last, every resonator is cut
 * back to its coupler and every edge is drawn.
 *
 * A wire fails when it has no way of its own, when its way comes within
 * `[design_rules] min_wire_spacing` of another wire, or when its way meets
 * itself. A resonator whose way stays shorter than the target is short; it
 * is no fail but a verdict of its own. Once the couplers are in, a resonator
 * is short when it misses the target by more than
 * `[design_rules] resonator_length_tolerance`. The lead or the pad of a
 * coupler can come within the wire spacing of another wire, which keeps its
 * verdict; the stage then counts as fails the wires that the pre-feedline
 * phases leave failing and the feedline edges without a way.
 *
 * @return The router.
 */
[[nodiscard]] MQT_SCPD_PIPELINE_EXPORT std::unique_ptr<IFinalRouter>
makeDubinsFinalRouter();

} // namespace mqt::scpd::pipeline
