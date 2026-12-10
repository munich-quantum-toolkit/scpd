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

#include "mqt-scpd/flatbuffers/artifacts.hpp"
#include "mqt-scpd/flatbuffers/config.hpp"
#include "mqt-scpd/flatbuffers/design.hpp"
#include "mqt-scpd/pipeline/Report.hpp"
#include "mqt-scpd/pipeline/mqt_scpd_pipeline_export.hpp"

namespace mqt::scpd::pipeline {

using flatbuffers::artifacts::AssignmentT;
using flatbuffers::artifacts::CapacityPlanT;
using flatbuffers::artifacts::CorridorRoutingT;
using flatbuffers::artifacts::DetailRoutingT;
using flatbuffers::artifacts::FinalRoutingT;
using flatbuffers::artifacts::GlobalRoutingT;
using flatbuffers::config::ConfigT;
using flatbuffers::design::ChipT;

// Every stage has the same shape, and the shape is part of the contract.
// `run` is const and takes its inputs by const reference, so a stage can
// neither change its own state between runs nor reach into the state of
// another. It returns a new value rather than writing into a shared design
// database. Given the same inputs it produces the same output, which is what
// makes a resumed run equal to an uninterrupted one. There are two
// exceptions. A solve that stops at `[stages.solver] time_limit` gives what it
// has found by then, which depends on the speed of the machine. And with
// `[stages.solver] threads` at 0, the thread count depends on the machine, so
// between optimal solutions of equal objective the answer can differ from one
// machine to the next. A stage reports what it does through the Report it is
// given and never prints.

/**
 * @brief Partitions the free space of the chip and budgets how many wires may
 * cross between the partitions.
 */
class MQT_SCPD_PIPELINE_EXPORT ICapacityPlanner {
public:
  /**
   * @brief Creates a planner.
   */
  ICapacityPlanner() = default;
  ICapacityPlanner(const ICapacityPlanner&) = delete;
  ICapacityPlanner& operator=(const ICapacityPlanner&) = delete;
  ICapacityPlanner(ICapacityPlanner&&) = delete;
  ICapacityPlanner& operator=(ICapacityPlanner&&) = delete;
  virtual ~ICapacityPlanner() = default;

  /**
   * @brief Plans the capacity of a chip.
   * @param chip The classified chip.
   * @param config The run configuration.
   * @param report Where the stage reports what it does.
   * @return The capacity plan.
   * @throws std::invalid_argument When the configuration carries no design
   * rules, asks for a grid of fewer than two cells along an axis, a
   * `detail_factor` of zero or a detail grid above MAX_DETAIL_CELLS, or when
   * the chip carries no launcher or puts the targets of two ports on one cell
   * of the detail grid.
   * @throws std::length_error When the partitions need more labels than a
   * plan holds.
   */
  [[nodiscard]] virtual CapacityPlanT
  run(const ChipT& chip, const ConfigT& config, const Report& report) const = 0;
};

/**
 * @brief Solves the inner circuit on the lattice each capacity chain induces,
 * and reports the outer port ring the assignment consumes.
 *
 * The stage runs before the assignment. The inner circuit decides which
 * outer ports the inner wires surface at, and the ring the assignment works
 * on is the configured one extended by exactly those.
 */
class MQT_SCPD_PIPELINE_EXPORT IGlobalRouter {
public:
  /**
   * @brief Creates a router.
   */
  IGlobalRouter() = default;
  IGlobalRouter(const IGlobalRouter&) = delete;
  IGlobalRouter& operator=(const IGlobalRouter&) = delete;
  IGlobalRouter(IGlobalRouter&&) = delete;
  IGlobalRouter& operator=(IGlobalRouter&&) = delete;
  virtual ~IGlobalRouter() = default;

  /**
   * @brief Solves the inner circuit of a chip.
   * @param chip The classified chip.
   * @param capacity The capacity plan of the run.
   * @param config The run configuration.
   * @param report Where the stage reports what it does.
   * @return The global routing.
   * @throws std::invalid_argument When the ring of the configuration does not
   * fit the chip, or when the capacity plan does not fit the chip: an index
   * names no node or no port, a chain leads back into itself or reaches a
   * node twice, or a target lies on two chains or twice on one; when two
   * ports of one lattice that can carry an inner wire meet it at one node; or
   * when the backend name is neither "highs" nor "gurobi".
   * @throws std::runtime_error When the solver gives no solution, or when
   * "gurobi" is asked for and no external backend is registered.
   * @note Exceptions from solveWith() propagate to the caller.
   */
  [[nodiscard]] virtual GlobalRoutingT run(const ChipT& chip,
                                           const CapacityPlanT& capacity,
                                           const ConfigT& config,
                                           const Report& report) const = 0;
};

/**
 * @brief Assigns resonators and conventional ports to launchers, on the ring
 * of outer ports.
 */
class MQT_SCPD_PIPELINE_EXPORT IAssigner {
public:
  /**
   * @brief Creates an assigner.
   */
  IAssigner() = default;
  IAssigner(const IAssigner&) = delete;
  IAssigner& operator=(const IAssigner&) = delete;
  IAssigner(IAssigner&&) = delete;
  IAssigner& operator=(IAssigner&&) = delete;
  virtual ~IAssigner() = default;

  /**
   * @brief Assigns the ports of the ring to launchers.
   * @param chip The classified chip.
   * @param capacity The capacity plan of the run.
   * @param global The global routing of the run, which carries the ring.
   * @param config The run configuration.
   * @param report Where the stage reports what it does.
   * @return The assignment.
   * @throws std::invalid_argument When the configuration or the chip cannot
   * give an assignment: no design rules or no `launcher_target`, launchers
   * listed in the direction of the ring, too few launchers off one line,
   * counts of the ring that no assignment meets, a feed closer than
   * `[design_rules] min_wire_spacing` to a neighboring feed or to a launcher
   * at an end of its segment, or two feeds on one cell of the detail grid; when
   * the capacity plan or the global routing does not fit the chip; or when the
   * backend name is neither "highs" nor "gurobi".
   * @throws std::runtime_error When the solver gives no solution, or when
   * "gurobi" is asked for and no external backend is registered.
   * @note Exceptions from solveWith() propagate to the caller.
   */
  [[nodiscard]] virtual AssignmentT run(const ChipT& chip,
                                        const CapacityPlanT& capacity,
                                        const GlobalRoutingT& global,
                                        const ConfigT& config,
                                        const Report& report) const = 0;
};

/**
 * @brief Routes every assigned connection through the partitions, coarsely.
 *
 * A wire is told which partitions it runs through and where it crosses from
 * one into the next. A border is crossed at one of a fixed set of slots, no
 * two wires take the same one, and the crossings of two wires lie at least
 * one crossing pitch apart. Inside a partition two wires may not cross
 * or meet either, judged by the straight chords between where they enter and
 * leave it. Only the connections of the assignment are routed here;
 * the inner circuit paid for the free space it crosses when it was solved.
 */
class MQT_SCPD_PIPELINE_EXPORT ICorridorRouter {
public:
  /**
   * @brief Creates a router.
   */
  ICorridorRouter() = default;
  ICorridorRouter(const ICorridorRouter&) = delete;
  ICorridorRouter& operator=(const ICorridorRouter&) = delete;
  ICorridorRouter(ICorridorRouter&&) = delete;
  ICorridorRouter& operator=(ICorridorRouter&&) = delete;
  virtual ~ICorridorRouter() = default;

  /**
   * @brief Routes the connections of an assignment through the partitions.
   * @param chip The classified chip.
   * @param capacity The capacity plan of the run.
   * @param assignment The assignment of the run.
   * @param config The run configuration.
   * @param report Where the stage reports what it does.
   * @return One corridor per connection.
   * @throws std::invalid_argument When the capacity plan does not fit the
   * configuration in a way the router can see: it was made on another detail
   * grid, a border offers another number of slots than its budget, or a
   * partition falls apart into pieces that do not touch; or when a connection
   * of the assignment names a port the chip does not carry.
   *
   * The router takes the targets from the configuration and the partitions
   * from the plan, and the plan does not record the design rules or the port
   * rules it was made with. The caller passes the configuration the plan was
   * made from; `mqt-scpd plan` refuses a step when a section that an earlier
   * step read has changed since.
   */
  [[nodiscard]] virtual CorridorRoutingT run(const ChipT& chip,
                                             const CapacityPlanT& capacity,
                                             const AssignmentT& assignment,
                                             const ConfigT& config,
                                             const Report& report) const = 0;
};

/**
 * @brief Draws every wire as a path of cells on the detail grid.
 *
 * The corridors give each wire of the ring a coarse way: the partitions it
 * runs through and where it crosses each border. The wires of the inner
 * circuit have no corridor. The router draws both kinds on one grid and keeps
 * the clearance of `[design_rules] min_wire_spacing` between every two wires.
 */
class MQT_SCPD_PIPELINE_EXPORT IDetailRouter {
public:
  /**
   * @brief Creates a router.
   */
  IDetailRouter() = default;
  IDetailRouter(const IDetailRouter&) = delete;
  IDetailRouter& operator=(const IDetailRouter&) = delete;
  IDetailRouter(IDetailRouter&&) = delete;
  IDetailRouter& operator=(IDetailRouter&&) = delete;
  virtual ~IDetailRouter() = default;

  /**
   * @brief Draws the wires of a run as paths of cells.
   * @param chip The classified chip.
   * @param capacity The capacity plan of the run.
   * @param global The global routing of the run.
   * @param assignment The assignment of the run.
   * @param corridor The corridor routing of the run.
   * @param config The run configuration. The stage expects a configuration
   * that design::validate() accepts.
   * @param report Where the stage reports what it does.
   * @return One path per connection of the assignment, and one per
   * connection of the global routing.
   * @throws std::invalid_argument When the capacity plan has no detail grid,
   * was made on another detail grid or with other blocked cells than the
   * configuration gives, when the corridor routing has another number of
   * corridors than the assignment has connections, when a corridor or an
   * inner connection is missing, or when the crossings of a corridor do not
   * match its partitions.
   * @throws std::length_error When `min_wire_spacing` spans more than
   * 2^32 - 1 cells.
   */
  [[nodiscard]] virtual DetailRoutingT
  run(const ChipT& chip, const CapacityPlanT& capacity,
      const GlobalRoutingT& global, const AssignmentT& assignment,
      const CorridorRoutingT& corridor, const ConfigT& config,
      const Report& report) const = 0;
};

/**
 * @brief Draws every wire as curvature-constrained copper on the router grid.
 *
 * The router grid is finer than the detail grid, and a wire on it is a
 * sequence of moves with a minimum bend radius. The stage starts every wire
 * on the path that the Detail stage drew and runs in phases. Each phase
 * leaves a snapshot of the wires in the artifact. The first phase routes the
 * wires before any feedline stands: the inner circuit, then the ring, with a
 * meander in every resonator that is shorter than the target length. The
 * second phase refines the ring: it draws every wire of the ring again, priced
 * by the room around it, and keeps a new way only when that way comes within
 * the wire spacing of other wires in no more cells than the old one and of no
 * wire that the old one kept clear of. At spacing below one router cell,
 * the new way can neither add crossings nor cross a wire the old way did
 * not cross. The third phase inserts the feedlines: a coupler on every
 * resonator, chosen greedy chain by chain so that the feedline edges through
 * the couplers turn least, every resonator cut back to its coupler, and
 * every edge drawn.
 */
class MQT_SCPD_PIPELINE_EXPORT IFinalRouter {
public:
  /**
   * @brief Creates a router.
   */
  IFinalRouter() = default;
  IFinalRouter(const IFinalRouter&) = delete;
  IFinalRouter& operator=(const IFinalRouter&) = delete;
  IFinalRouter(IFinalRouter&&) = delete;
  IFinalRouter& operator=(IFinalRouter&&) = delete;
  virtual ~IFinalRouter() = default;

  /**
   * @brief Draws the wires of a run on the router grid.
   * @param chip The classified chip.
   * @param capacity The capacity plan of the run.
   * @param global The global routing of the run.
   * @param assignment The assignment of the run.
   * @param detail The detail routing of the run.
   * @param config The run configuration. The stage expects a configuration
   * that design::validate() accepts.
   * @param report Where the stage reports what it does.
   * @return One wire per connection of the assignment, one per connection of
   * the global routing, one per edge of the feedline chains, the couplers,
   * and a snapshot of the wires per phase.
   * @throws std::invalid_argument When the capacity plan has no detail grid
   * or was made on another detail grid than the configuration gives, when the
   * detail routing was drawn on another grid, or when the detail routing or
   * the assignment does not hold one entry per connection.
   * @throws std::length_error When the router grid has more than 2^32 - 1
   * cells along an axis.
   */
  [[nodiscard]] virtual FinalRoutingT
  run(const ChipT& chip, const CapacityPlanT& capacity,
      const GlobalRoutingT& global, const AssignmentT& assignment,
      const DetailRoutingT& detail, const ConfigT& config,
      const Report& report) const = 0;
};

} // namespace mqt::scpd::pipeline
