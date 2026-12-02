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

#include <memory>
#include <string_view>

namespace mqt::scpd::pipeline {

/// The name of the first phase of the Final stage, as `[run] stop_after` and
/// FinalPhase.name carry it.
inline constexpr std::string_view PRE_FEEDLINE_ROUTING = "pre-feedline-routing";

/**
 * @brief Creates the Dubins final router.
 *
 * The router runs a curvature-constrained A* search over move primitives of
 * one bend radius, on a router grid of `[grid] router_cell_size` layout units.
 * The grid keeps the obstacle spacing as a closed band around the artwork,
 * and an approach band in front of every routable port, so that a wire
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
 * A wire fails when it has no way of its own, when its way comes within
 * `[design_rules] min_wire_spacing` of another wire, or when its way meets
 * itself. A resonator whose way stays shorter than the target is short; it
 * is no fail but a verdict of its own.
 *
 * @return The router.
 */
[[nodiscard]] MQT_SCPD_PIPELINE_EXPORT std::unique_ptr<IFinalRouter>
makeDubinsFinalRouter();

} // namespace mqt::scpd::pipeline
