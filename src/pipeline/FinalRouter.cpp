/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/pipeline/FinalRouter.hpp"

#include "mqt-scpd/design/Bridges.hpp"
#include "mqt-scpd/design/Roles.hpp"
#include "mqt-scpd/flatbuffers/artifacts.hpp"
#include "mqt-scpd/flatbuffers/config.hpp"
#include "mqt-scpd/flatbuffers/design.hpp"
#include "mqt-scpd/flatbuffers/geometry.hpp"
#include "mqt-scpd/grid/BitGrid.hpp"
#include "mqt-scpd/grid/GridMetrics.hpp"
#include "mqt-scpd/grid/PortBands.hpp"
#include "mqt-scpd/grid/Rasterize.hpp"
#include "mqt-scpd/grid/Stencil.hpp"
#include "mqt-scpd/pipeline/CapacityPlanner.hpp"
#include "mqt-scpd/pipeline/Forked.hpp"
#include "mqt-scpd/pipeline/Report.hpp"
#include "mqt-scpd/pipeline/Stages.hpp"
#include "mqt-scpd/routing/CouplerInsertion.hpp"
#include "mqt-scpd/routing/DubinsRouter.hpp"
#include "mqt-scpd/routing/Heading.hpp"
#include "mqt-scpd/routing/MeanderInsertion.hpp"
#include "mqt-scpd/routing/Path.hpp"
#include "mqt-scpd/routing/PathGeometry.hpp"
#include "mqt-scpd/routing/Primitives.hpp"
#include "mqt-scpd/routing/SearchScratch.hpp"
#include "mqt-scpd/routing/SelfIntersection.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <functional>
#include <initializer_list>
#include <limits>
#include <map>
#include <memory>
#include <numbers>
#include <numeric>
#include <optional>
#include <ranges>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace mqt::scpd::pipeline {
namespace {

namespace fba = flatbuffers::artifacts;
namespace fbc = flatbuffers::config;
namespace fbd = flatbuffers::design;
namespace fbg = flatbuffers::geometry;

using grid::Stencil;
using routing::Heading;
using routing::MovePrimitives;
using routing::Path;
using routing::PathPoint;
using routing::RoutingObjective;

/// No wire holds this cell.
constexpr std::uint32_t NO_OWNER = std::numeric_limits<std::uint32_t>::max();

/// The bend radius of the move primitives, in cells.
///
/// It is a property of the move set, not a parameter: the primitive tables,
/// the swept cells and the search state are built for one radius. On a router
/// cell of ten layout units it is 50 layout units, the `min_bend_radius` of
/// the benchmark chips.
constexpr auto BEND_RADIUS = static_cast<std::uint8_t>(FINAL_BEND_RADIUS);

/// The most a price per cell may come to, and the most a bend may cost. The
/// static proximity holds a price in seven bits, and the bend penalty is 16
/// bits wide.
constexpr std::uint32_t MAX_CELL_PRICE = 127;
constexpr std::uint32_t MAX_BEND_PRICE =
    std::numeric_limits<std::uint16_t>::max();

/// The most a cell of the wire proximity holds.
///
/// Cap the sum of the lane, length-point and relaxation prices per cell.
constexpr std::uint32_t CEILING = 4000;

/// The most offsets that the discs of the stage may hold together.
///
/// The stage keeps every disc it stamps: one more clearance around a released
/// wire at each level of the relaxation, and four discs up to the clearance
/// of a length point. An offset takes eight bytes, so the limit stands for
/// about 130 MB. The defaults hold about 0.2 million offsets on the router
/// grid of every benchmark chip.
constexpr double MAX_DISC_OFFSETS = 16'000'000.0;

/// What one change of direction of a meander costs against the price of its
/// cells.
constexpr double MEANDER_BEND_PRICE = 100.0;

/// In how many steps the price of a length point falls, from its full price
/// at the band to nothing at the clearance.
constexpr std::uint32_t LENGTH_POINT_PRICE_STEPS = 4;

/// How many rounds in a row without fewer fails end a pass.
constexpr std::uint32_t STALE_ROUNDS = 4;

/// The run that the coupler of a resonator keeps clear of the sides of the
/// coupler box, in layout units.
constexpr double COUPLER_BOX_MARGIN = 50.0;

/// The straight run of the lead from the coupler to the resonator, in layout
/// units, past the quarter turn out of the coupler port. A lead is never
/// shorter than `[design_rules] min_straight_length`.
constexpr double COUPLER_LEAD_STRAIGHT = 140.0;

/// What the coupler lays of its lead beyond COUPLER_LEAD_STRAIGHT, in layout
/// units.
constexpr double COUPLER_LEAD_MARGIN = 50.0;

/// How much longer than its straight run a launcher keeps clear of the
/// coupler box, in layout units, so that the feedline into a coupler at the
/// edge of the box has room to run.
constexpr double LAUNCHER_LEAD = 10.0;

/// The shortest run between the two legs of a meander, in layout units.
constexpr double MEANDER_LEG_SPACING = 250.0;

/// How far behind a conventional port the closed gap may reach, in layout
/// units.
constexpr double GAP_REACH = 1200.0;

/// How far the closed gap extends into the component, in layout units.
constexpr double GAP_INTO_BODY = 60.0;

/// The turns of a coupler pad off the heading of the nearest launcher that
/// the feedline insertion offers, in eighths. Three and four eighths turn
/// the pad against the resonator, and five sends the feedline round the
/// back of the coupler.
constexpr std::array<bool, routing::NUM_HEADINGS> COUPLER_OFFSETS{
    true, true, true, false, false, false, true, true};

/// The straight run off each end of a feedline edge that the corridor of
/// the edge opens again, at least, in layout units.
constexpr double TERMINAL_SLOT = 200.0;

/// How far beyond its straight run a launcher stays closed to the feedline
/// edges that do not end at it, in layout units.
constexpr double EDGE_LAUNCHER_MARGIN = 60.0;

/// How far beyond the run at its coupler the terminal edge of a chain stays
/// closed to the other edges, in layout units.
constexpr double TERMINAL_STUB_EXTRA = 50.0;

/// How far past the box of its two ends the search of a feedline edge may
/// roam, in layout units.
constexpr double EDGE_BOX_MARGIN = 2500.0;

/// The width of the copper of a resonator that a feedline edge may not run
/// across, in cells. Beyond the lead of its coupler, a resonator carries no
/// clearance against the edges: the feedline-constrained routing draws it
/// again.
constexpr std::uint32_t RESONATOR_COPPER = 2;

/// What one eighth turn of a feedline edge costs the greedy search.
constexpr std::uint64_t BEND_UNIT = 10'000;

/// What the greedy search adds for an option with a second dogleg.
constexpr std::uint64_t DOGLEG_PENALTY = 20'000;

/// What the greedy search adds for an edge through the box of a meander: more
/// than any turns save, as the edge takes room that the meander needs.
constexpr std::uint64_t MEANDER_PENALTY = 1'000'000;

/// What the greedy search adds for a pad on the pad of another chain: more
/// than any detour of the edges costs, as neither coupler can be made.
constexpr std::uint64_t PAD_PENALTY = 100'000'000;

/// How many passes the greedy search makes over a chain at most, and how
/// many rounds the chains that meet another chain are solved again.
constexpr std::uint32_t GREEDY_PASSES = 5;
constexpr std::uint32_t CHAIN_ROUNDS = 3;

/// The fewest options that the greedy search weighs in one parallel run. A
/// run costs a fork, tens of milliseconds, and an option a few edge searches.
constexpr std::size_t GREEDY_RUN = 8;

/// No cost: an option or a way that cannot be built.
constexpr std::uint64_t UNREACHABLE = std::numeric_limits<std::uint64_t>::max();

// --------------------------------------------------------------- The tuning

/// Every parameter of the stage, converted once onto the router grid.
struct Tuning {
  /// The wire spacing in whole cells, rounded up: the reach of the clearance
  /// disc, and the unit of the band widths.
  std::uint32_t clearance = 0;
  /// The wire spacing in cells, not rounded: what a drawn wire is judged by.
  double spacing = 0.0;
  /// The straight run that a wire leaves its source on, in cells.
  std::uint32_t straightStart = 0;
  /// The straight run that the coupler box keeps clear in front of a
  /// launcher, in cells.
  std::uint32_t launcherStraight = 0;
  /// How far to either side of its way a wire of the ring and a wire of the
  /// inner circuit may move, in cells.
  std::uint32_t reach = 0;
  std::uint32_t innerReach = 0;
  std::uint32_t rounds = 0;
  std::uint32_t innerRounds = 0;
  std::uint32_t maxRelaxation = 0;
  /// The refinement: its rounds, how far a wire may move to either side of
  /// its way, in cells, and how many ring neighbors to each side fence it.
  std::uint32_t refinementRounds = 0;
  std::uint32_t refinementReach = 0;
  std::uint32_t refinementFencePairs = 0;
  /// The target resonator length, in cells and in layout units. Zero
  /// switches the meander off.
  double targetLength = 0.0;
  double targetLengthUnits = 0.0;
  fbg::Point cellSize{1.0, 1.0};
  /// The coupler body, in cells: its run along the feedline and its depth
  /// across it.
  std::uint32_t couplerLength = 0;
  std::uint32_t couplerHeight = 0;
  /// The share of the target length that the coupler leaves to the qubit.
  double couplerBias = 0.0;
  /// In cells: what a coupler keeps off the sides of the coupler box, and the
  /// lead of a coupler beyond its straight run.
  std::uint32_t couplerBoxMargin = 0;
  std::uint32_t couplerLeadStraight = 0;
  std::uint32_t couplerLeadMargin = 0;
  /// The shortest run between the legs of a meander, in cells.
  std::uint32_t meanderLegSpacing = 0;
  /// The clearance of a length point, in cells; zero switches it off.
  std::uint32_t lengthPointRadius = 0;
  /// How far a length point reaches along its resonator, as a share of the
  /// target length to either side.
  double lengthPointBand = 0.0;
  /// The price of a cell at a length point, and how many ring neighbors to
  /// either side see it.
  std::uint32_t lengthPointPrice = 0;
  std::uint32_t lengthPointPairs = 1;
  /// The price of one eighth turn.
  std::uint16_t bendPenalty = 0;
  /// The price of a cell outside the lane, and next to the artwork.
  std::uint16_t wireProximityPenalty = 0;
  std::uint8_t staticProximityPenalty = 0;
  /// How far the price of running next to the artwork reaches, in cells.
  std::uint32_t obstacleReach = 0;
  /// The approach of a port, in the geometry of its band: the straight length
  /// in steps and the half width in cells, along an axis and along a
  /// diagonal.
  std::uint32_t approachAxial = 0;
  std::uint32_t approachDiagonal = 0;
  std::uint32_t approachHalfAxial = 0;
  std::uint32_t approachHalfDiagonal = 0;
  /// How far a resonator may miss the target length once its coupler is in,
  /// in cells.
  double lengthTolerance = 0.0;
  /// The feedline insertion: the share of the target length that a coupler
  /// may leave a resonator short by, how far an option moves into the grid
  /// margin and the length of the second dogleg of a jog, in cells.
  double couplerMaxShortfall = 0.0;
  std::int64_t couplerShift = 0;
  std::uint32_t couplerJog = 0;
  /// The feedline edges, in cells: what a launcher keeps closed beyond its
  /// straight run, the run that the corridor of an edge opens at its ends,
  /// how far the run of a terminal edge at its coupler stays closed beyond
  /// it, and how far past the box of its ends an edge search may roam.
  std::int64_t edgeLauncherMargin = 0;
  std::uint32_t terminalSlot = 0;
  std::uint32_t terminalStubExtra = 0;
  std::int64_t edgeBoxMargin = 0;
  /// How many processes the greedy search of the feedline insertion runs at
  /// once; zero takes the available cores (forked::Budget).
  std::uint32_t threads = 0;
};

/// A price given against the extent of the grid, resolved to cells.
///
/// A bend costs a fixed amount while the cost of a way grows with the grid,
/// so the same bend price would weigh less on a larger chip. A price given as
/// a share of the width plus the height of the grid weighs the same on every
/// chip.
[[nodiscard]] std::uint32_t resolved(const double norm,
                                     const grid::GridMetrics& router) {
  const auto extent = static_cast<double>(router.width) + router.height;
  return static_cast<std::uint32_t>(std::lround(norm * extent));
}

/// How many steps along a heading span a length given in axial steps: a
/// diagonal step spans the square root of two.
[[nodiscard]] std::uint32_t cellsOn(const std::uint32_t axial,
                                    const Heading heading) {
  if (!routing::isDiagonal(heading)) {
    return axial;
  }
  return std::max(1U, static_cast<std::uint32_t>(std::lround(
                          static_cast<double>(axial) / std::numbers::sqrt2)));
}

/// The parameters of the Final stage, or their defaults when the
/// configuration carries none.
[[nodiscard]] const fbc::FinalParamsT& finalParamsOf(const ConfigT& config) {
  static const fbc::FinalParamsT DEFAULTS;
  return (config.stages != nullptr && config.stages->final != nullptr)
             ? *config.stages->final
             : DEFAULTS;
}

[[nodiscard]] Tuning tuningOf(const ConfigT& config,
                              const grid::GridMetrics& router) {
  const auto& params = finalParamsOf(config);
  const auto& rules = *config.rules;
  const auto unit = std::min(router.cellWidth, router.cellHeight);

  Tuning tuning;
  // The one conversion of the wire spacing. cellsFor() spans at least the
  // rule, so 19 cells of ten layout units are 190 against a rule of 185.
  tuning.clearance =
      std::max(1U, grid::cellsFor(rules.min_wire_spacing, router));
  tuning.spacing = rules.min_wire_spacing / unit;
  tuning.straightStart = grid::cellsFor(rules.min_straight_length, router);
  tuning.launcherStraight =
      grid::cellsFor(rules.min_straight_length + LAUNCHER_LEAD, router);
  // A band as wide as the router grid is long and high covers every cell, so
  // a wider one changes nothing, and the limit keeps the product in 32 bits.
  const auto bandOf = [&](const std::uint32_t spacings) {
    return static_cast<std::uint32_t>(std::clamp<std::uint64_t>(
        static_cast<std::uint64_t>(spacings) * tuning.clearance, 1,
        static_cast<std::uint64_t>(router.width) + router.height));
  };
  tuning.reach = bandOf(params.corridor_spacings);
  tuning.innerReach = bandOf(params.inner_corridor_spacings);
  tuning.rounds = params.rounds;
  tuning.innerRounds = params.inner_rounds;
  tuning.maxRelaxation = params.max_relaxation;
  tuning.refinementRounds = params.refinement_rounds;
  tuning.refinementReach = bandOf(params.refinement_corridor_spacings);
  tuning.refinementFencePairs = params.refinement_fence_pairs;
  tuning.targetLengthUnits = std::max(0.0, rules.target_resonator_length);
  tuning.targetLength = tuning.targetLengthUnits / unit;
  tuning.cellSize = {router.cellWidth / unit, router.cellHeight / unit};
  tuning.couplerLength =
      std::max(1U, grid::cellsFor(params.coupler_length, router));
  tuning.couplerHeight =
      std::max(1U, grid::cellsFor(params.coupler_height, router));
  tuning.couplerBias = params.coupler_bias;
  tuning.couplerBoxMargin = grid::cellsFor(COUPLER_BOX_MARGIN, router);
  tuning.couplerLeadStraight = grid::cellsFor(COUPLER_LEAD_STRAIGHT, router);
  tuning.couplerLeadMargin = grid::cellsFor(COUPLER_LEAD_MARGIN, router);
  tuning.meanderLegSpacing = grid::cellsFor(
      std::max(MEANDER_LEG_SPACING, rules.min_wire_spacing), router);
  tuning.lengthPointRadius =
      grid::cellsFor(params.length_point_clearance, router);
  tuning.lengthPointBand = params.length_point_band;
  tuning.lengthPointPrice = params.length_point_price;
  tuning.lengthPointPairs = params.length_point_pairs;
  // finalProblems() refuses a price above its limit, so the limits here only
  // keep the narrowing exact.
  tuning.bendPenalty = static_cast<std::uint16_t>(
      std::min(MAX_BEND_PRICE, resolved(params.bend_penalty_norm, router)));
  // A search adds a price per swept cell, so a price stays far below a bend.
  tuning.wireProximityPenalty = static_cast<std::uint16_t>(std::min(
      MAX_CELL_PRICE, resolved(params.wire_proximity_penalty_norm, router)));
  tuning.staticProximityPenalty = static_cast<std::uint8_t>(std::min(
      MAX_CELL_PRICE, resolved(params.static_proximity_penalty_norm, router)));
  tuning.obstacleReach = grid::cellsFor(params.obstacle_penalty_reach, router);
  tuning.approachAxial = grid::bandLength(rules.min_straight_length, router,
                                          grid::Step{.x = 1, .y = 0});
  tuning.approachDiagonal = grid::bandLength(rules.min_straight_length, router,
                                             grid::Step{.x = 1, .y = 1});
  tuning.approachHalfAxial = grid::bandHalfWidth(rules.min_wire_spacing, router,
                                                 grid::Step{.x = 1, .y = 0});
  tuning.approachHalfDiagonal = grid::bandHalfWidth(
      rules.min_wire_spacing, router, grid::Step{.x = 1, .y = 1});
  tuning.lengthTolerance =
      std::max(0.0, rules.resonator_length_tolerance) / unit;
  tuning.couplerMaxShortfall = params.coupler_max_shortfall;
  tuning.couplerShift = grid::cellsFor(params.coupler_shift, router);
  tuning.couplerJog = grid::cellsFor(params.coupler_jog, router);
  tuning.edgeLauncherMargin = grid::cellsFor(EDGE_LAUNCHER_MARGIN, router);
  tuning.terminalSlot = grid::cellsFor(TERMINAL_SLOT, router);
  tuning.terminalStubExtra = grid::cellsFor(TERMINAL_STUB_EXTRA, router);
  tuning.edgeBoxMargin = grid::cellsFor(EDGE_BOX_MARGIN, router);
  tuning.threads = params.threads;
  return tuning;
}

// ---------------------------------------------------------------- The scene

/// The router grid, and what a search may not enter.
///
/// None of it is an artifact. The stage builds it again from the chip and
/// the configuration, as every grid of a run, so a resumed run equals an
/// uninterrupted one.
struct Scene {
  grid::GridMetrics router;
  /// The chip artwork with its obstacle keepout, everything outside the
  /// launchers, and the approach band of every routable port. Every cell a
  /// search may enter keeps the obstacle spacing.
  grid::BitGrid blocked;
  /// Artwork, keepouts, the launcher boundary and conventional island gaps.
  grid::BitGrid obstacles;
  /// The artwork with its keepout alone, sealed behind every routable port
  /// and with the launcher cells free: what a feedline edge may not enter.
  /// It holds nothing outside the launchers and no approach of a port.
  grid::BitGrid components;
  /// Assigned feeds outside the launcher rectangle whose cells are free of
  /// artwork and keepout. A wire may start at its own feed there.
  std::unordered_set<std::size_t> boundaryFeeds;
  /// The cell each routable port is reached at, by port index.
  std::unordered_map<std::uint32_t, std::size_t> targetCell;
  /// The heading a wire arrives at each routable port with, by port index.
  std::unordered_map<std::uint32_t, Heading> arrival;
  /// The cell each launcher stands on, by port index.
  std::unordered_map<std::uint32_t, std::size_t> launcherCell;
  /// The heading a wire leaves each launcher on, by port index.
  std::unordered_map<std::uint32_t, Heading> launcherHeading;
  /// The label of every port, for the lines of the report.
  std::vector<std::string> labels;
};

/// The router grid of a configuration, over the box of the capacity grid.
[[nodiscard]] grid::GridMetrics routerGridOf(const grid::GridMetrics& capacity,
                                             const ConfigT& config) {
  const auto& params = finalParamsOf(config);
  return params.router_grid_snap > 0.0
             ? grid::routerGridSnapped(capacity, params.router_cell_size,
                                       params.router_grid_snap)
             : grid::routerGrid(capacity, params.router_cell_size);
}

/// Blocks everything between the edge of the chip and the rectangle of the
/// launchers.
///
/// Every wire of the ring starts on the rectangle that the launchers span.
/// A wire that leaves it comes back in elsewhere: it goes around the sources
/// of the wires beside it, which crosses them. Launchers on one row or one
/// column span no rectangle, and then nothing is blocked.
void blockOutsideTheLaunchers(const ChipT& chip, Scene& scene) {
  std::uint32_t lowX = scene.router.width - 1;
  std::uint32_t lowY = scene.router.height - 1;
  std::uint32_t highX = 0;
  std::uint32_t highY = 0;
  bool found = false;
  for (const auto& port : chip.ports) {
    if (port->role != fbd::UnassignedRole::Launcher) {
      continue;
    }
    const auto cell = scene.router.clampToCell(port->center);
    lowX = std::min(lowX, cell.x());
    highX = std::max(highX, cell.x());
    lowY = std::min(lowY, cell.y());
    highY = std::max(highY, cell.y());
    found = true;
  }
  if (!found || lowX == highX || lowY == highY) {
    return;
  }
  for (std::uint32_t y = 0; y < scene.router.height; ++y) {
    const bool outsideRow = y < lowY || y > highY;
    for (std::uint32_t x = 0; x < scene.router.width; ++x) {
      if (outsideRow || x < lowX || x > highX) {
        scene.blocked.setCell(x, y, true);
      }
    }
  }
}

/// The router grid of a run and its mask.
[[nodiscard]] Scene sceneOf(const ChipT& chip, const ConfigT& config,
                            const grid::GridMetrics& capacity,
                            const AssignmentT& assignment) {
  const auto& rules = *config.rules;
  Scene scene;
  scene.router = routerGridOf(capacity, config);
  scene.labels.reserve(chip.ports.size());
  for (const auto& port : chip.ports) {
    scene.labels.push_back(port->label);
  }

  const design::BridgeRules noRules;
  const auto& bridgeRules =
      config.ports != nullptr ? config.ports->bridge_pairs : noRules;
  const auto bridging = design::bridgingPorts(chip, bridgeRules);

  // A search knows a wire by its center line only, so the obstacle spacing
  // is a keepout in the mask: every cell whose center lies within the spacing
  // of an edge of the artwork is closed. Every port sits at the foot of a
  // small polygon of its own, so the keepout leaves a corridor open along the
  // orientation of each port, as long as the approach its band reserves.
  grid::RasterOptions options;
  options.keepout = rules.min_obstacle_spacing;
  for (std::uint32_t index = 0; index < chip.ports.size(); ++index) {
    const auto& port = *chip.ports[index];
    if (!design::isRoutable(port.role) &&
        port.role != fbd::UnassignedRole::Launcher) {
      continue;
    }
    const auto step = grid::orientationStep(port.orientation);
    if (step.x == 0 && step.y == 0) {
      continue;
    }
    const double reach =
        (bridging[index] ? 2.0 : 1.0) * rules.min_straight_length;
    const double length = step.diagonal() ? reach / std::numbers::sqrt2 : reach;
    options.keepoutExemptions.push_back(
        {.from = port.center,
         .to = {port.center.x() + (step.x * length),
                port.center.y() + (step.y * length)},
         .halfWidth = 0.5 * rules.min_wire_spacing});
  }
  const auto raster = grid::rasterizeObstacles(chip, scene.router, options);
  scene.blocked = raster.blocked;
  scene.components = raster.blocked;
  blockOutsideTheLaunchers(chip, scene);
  scene.obstacles = scene.blocked;
  for (const auto& feed : assignment.feeds) {
    const auto cell = scene.router.clampToCell(feed);
    const auto slot = scene.router.index(cell.x(), cell.y());
    if (scene.blocked.test(slot) && !raster.blocked.test(slot)) {
      scene.boundaryFeeds.insert(slot);
    }
  }

  // A launcher stands on the cell its center rounds to, which is freed so
  // that a wire can end there.
  for (std::uint32_t index = 0; index < chip.ports.size(); ++index) {
    const auto& port = *chip.ports[index];
    if (port.role != fbd::UnassignedRole::Launcher) {
      continue;
    }
    const auto heading = routing::headingOfOrientation(port.orientation);
    if (heading >= routing::NUM_HEADINGS) {
      continue;
    }
    const auto cell = scene.router.clampToCell(port.center);
    const auto slot = scene.router.index(cell.x(), cell.y());
    scene.blocked.set(slot, false);
    scene.components.set(slot, false);
    scene.launcherCell.emplace(index, slot);
    scene.launcherHeading.emplace(index, routing::reverse(heading));
  }

  // The approach of every routable port: a band one wire spacing wide that
  // runs the minimum straight length out of the port and further back behind
  // it, so that a wire reaches the port along its orientation and no other
  // wire runs over the approach. The target is the cell just beyond the band.
  for (std::uint32_t index = 0; index < chip.ports.size(); ++index) {
    const auto& port = *chip.ports[index];
    if (!design::isRoutable(port.role)) {
      continue;
    }
    const auto step = grid::orientationStep(port.orientation);
    const auto heading = routing::headingOfOrientation(port.orientation);
    if ((step.x == 0 && step.y == 0) || heading >= routing::NUM_HEADINGS) {
      continue;
    }
    // The band ends on the cell before the first cell whose center lies the
    // straight length or more from the port itself, not from the center of
    // the cell the port falls on. So the straight run into the port exceeds
    // the rule by less than one step.
    const auto reach =
        (bridging[index] ? 2.0 : 1.0) * rules.min_straight_length;
    const auto centre = scene.router.clampToCell(port.center);
    std::uint32_t steps = 0;
    for (std::int64_t k = 1; steps == 0; ++k) {
      const auto x = static_cast<std::int64_t>(centre.x()) + (step.x * k);
      const auto y = static_cast<std::int64_t>(centre.y()) + (step.y * k);
      if (x < 0 || y < 0 || std::cmp_greater_equal(x, scene.router.width) ||
          std::cmp_greater_equal(y, scene.router.height)) {
        break;
      }
      const auto at =
          scene.router.toLayout(static_cast<double>(x), static_cast<double>(y));
      if (std::hypot(at.x() - port.center.x(), at.y() - port.center.y()) >=
          reach) {
        steps = static_cast<std::uint32_t>(k);
      }
    }
    // The band reaches back into the component as well, so that a port on
    // an island of its own leaves no gap behind it that a wire could run
    // into. A conventional port reaches back twice as far.
    const auto back =
        port.role == fbd::UnassignedRole::Conventional ? 6.0 : 3.0;
    const grid::PortBand band{
        .center = centre,
        .step = step,
        .forward = steps == 0 ? grid::bandLength(reach, scene.router, step)
                              : steps - 1,
        .backward = grid::bandLength(back * rules.min_straight_length,
                                     scene.router, step),
        .halfWidth =
            grid::bandHalfWidth(rules.min_wire_spacing, scene.router, step)};
    const auto stamped = grid::stampBand(scene.blocked, band);
    // Behind the port the band seals the artwork for the feedline edges as
    // well: no edge runs between the island of a port and the body behind
    // it.
    auto seal = band;
    seal.forward = 0;
    std::ignore = grid::stampBand(scene.components, seal);
    // The conventional port of a qubit stands on an island in front of the
    // qubit, and a wire that runs into the gap behind the island takes the
    // room the wires beside it need.
    if (port.role == fbd::UnassignedRole::Conventional) {
      // The band reaches back behind the port, but it is only one wire
      // spacing wide, and a wire could run around the back corner of the
      // island into the gap.
      const grid::IslandGap gap{
          .center = centre,
          .step = step,
          .halfWidth = grid::bandHalfWidth(0.5 * rules.min_wire_spacing,
                                           scene.router, step),
          .reach = grid::cellsFor(GAP_REACH, scene.router),
          .intoBody = grid::cellsFor(GAP_INTO_BODY, scene.router)};
      for (const auto cell : grid::gapBehindIsland(raster.blocked, gap)) {
        scene.blocked.set(cell, true);
        scene.obstacles.set(cell, true);
        scene.boundaryFeeds.erase(cell);
      }
    }
    // Open the target approach while preserving static obstacles.
    if (const auto target = grid::digTargetBeyondBand(scene.blocked, stamped,
                                                      step, &scene.obstacles)) {
      scene.targetCell.emplace(index, *target);
      scene.arrival.emplace(index, heading);
    }
  }
  return scene;
}

// ------------------------------------------------------------ The clearance

/// Visits the cells covered by a disc moving along a path. Adjacent steps
/// need only its leading edge. A jump starts a new full disc. A path that
/// turns back can visit a cell more than once.
template <typename Apply>
void alongDisc(const grid::GridMetrics& grid,
               const std::span<const PathPoint> way, const Stencil& stencil,
               const Apply& apply) {
  if (way.empty()) {
    return;
  }
  const auto stamp = [&](const PathPoint& center,
                         const Stencil::Offsets& offsets) {
    for (const auto& [dx, dy] : offsets) {
      const auto x = static_cast<std::int64_t>(center.x) + dx;
      const auto y = static_cast<std::int64_t>(center.y) + dy;
      if (grid.contains(x, y)) {
        apply(x, y);
      }
    }
  };
  stamp(way.front(), stencil.full);
  for (std::size_t i = 1; i < way.size(); ++i) {
    const auto& point = way[i];
    const auto dx = static_cast<std::int64_t>(point.x) - way[i - 1].x;
    const auto dy = static_cast<std::int64_t>(point.y) - way[i - 1].y;
    if (std::abs(dx) <= 1 && std::abs(dy) <= 1) {
      stamp(point, stencil.edge.at(static_cast<std::size_t>(dy + 1))
                       .at(static_cast<std::size_t>(dx + 1)));
    } else {
      stamp(point, stencil.full);
    }
  }
}

/// The copper of the chip, and the room every wire keeps around it.
///
/// `owner` says which wire holds a cell. `guard` counts how many wires keep
/// their clearance over a cell. A wire charges its guard when it is put down
/// and gives it up when it is taken off. The field judges a wire; the search
/// is fenced by the ring neighbors of the wire alone.
class Field {
public:
  Field(const grid::GridMetrics& router, const Tuning& tuning)
      : grid(router),
        stencil(grid::stencilOf(tuning.clearance,
                                static_cast<double>(tuning.clearance))),
        guard(router.cells(), 0), owners(router.cells(), NO_OWNER),
        stamps(router.cells(), 0) {}

  [[nodiscard]] const Stencil& clearanceStencil() const { return stencil; }

  [[nodiscard]] bool guarded(const std::size_t cell) const {
    return guard[cell] != 0;
  }
  template <typename Predicate>
  [[nodiscard]] bool anyOwner(std::size_t cell,
                              const Predicate& matches) const {
    if (owners[cell] == NO_OWNER) {
      return false;
    }
    if (matches(owners[cell])) {
      return true;
    }
    const auto found = extraOwners.find(cell);
    return found != extraOwners.end() &&
           std::ranges::any_of(found->second, matches);
  }

  /// Calls a function once for every wire that holds a cell.
  template <typename Visit>
  void forEachOwner(const std::size_t cell, const Visit& visit) const {
    if (owners[cell] == NO_OWNER) {
      return;
    }
    visit(owners[cell]);
    const auto found = extraOwners.find(cell);
    if (found != extraOwners.end()) {
      std::ranges::for_each(found->second, visit);
    }
  }

  [[nodiscard]] bool holds(std::size_t cell, std::uint32_t wire) const {
    return anyOwner(cell, [wire](const auto owner) { return owner == wire; });
  }

  /// Records each wire once, including where paths share a cell.
  void occupy(const Path& path, const std::uint32_t wire) {
    for (const auto& point : path) {
      if (grid.contains(point.x, point.y)) {
        const auto cell = grid.index(point.x, point.y);
        if (owners[cell] == NO_OWNER) {
          owners[cell] = wire;
        } else if (!holds(cell, wire)) {
          extraOwners[cell].push_back(wire);
        }
      }
    }
  }

  /// Removes the wire while preserving all other owners.
  void vacate(const Path& path, const std::uint32_t wire) {
    for (const auto& point : path) {
      if (grid.contains(point.x, point.y)) {
        const auto cell = grid.index(point.x, point.y);
        const auto found = extraOwners.find(cell);
        if (owners[cell] == wire) {
          if (found == extraOwners.end()) {
            owners[cell] = NO_OWNER;
          } else {
            owners[cell] = found->second.back();
            found->second.pop_back();
          }
        } else if (found != extraOwners.end()) {
          std::erase(found->second, wire);
        }
        if (found != extraOwners.end() && found->second.empty()) {
          extraOwners.erase(found);
        }
      }
    }
  }

  /// Charges the room a path keeps, or gives it up again.
  void charge(const Path& path) { walk(path, 1); }
  void discharge(const Path& path) { walk(path, -1); }

private:
  /// Applies a change to every cell within the clearance of the path, once
  /// each. The disc of each step overlaps the disc of the step before
  /// wherever a path turns, and a cell charged twice for one wire would stay
  /// guarded after the wire is gone.
  void walk(const Path& path, const int by) {
    if (path.empty()) {
      return;
    }
    if (++pass == 0) {
      std::ranges::fill(stamps, 0);
      pass = 1;
    }
    alongDisc(grid, path, stencil,
              [&](const std::int64_t x, const std::int64_t y) {
                const auto cell = grid.index(static_cast<std::uint32_t>(x),
                                             static_cast<std::uint32_t>(y));
                if (stamps[cell] != pass) {
                  stamps[cell] = pass;
                  guard[cell] = static_cast<std::uint16_t>(guard[cell] + by);
                }
              });
  }

  grid::GridMetrics grid;
  Stencil stencil;
  std::vector<std::uint16_t> guard;
  std::vector<std::uint32_t> owners;
  std::unordered_map<std::size_t, std::vector<std::uint32_t>> extraOwners;
  std::vector<std::uint32_t> stamps;
  std::uint32_t pass = 0;
};

// ----------------------------------------------------------------- The wires

struct Wire {
  RoutingObjective objective;
  /// The way it has: the path of the Detail stage at first, joined on this
  /// grid, and its own after it has been routed. A search runs in a band
  /// around this, and a wire whose search finds nothing keeps it.
  Path way;
  /// Whether this stage drew the way. A way it did not draw is a seed: it
  /// holds copper and room, but it keeps no bend radius and knows nothing of
  /// the keepout of this grid.
  bool drawn = false;
  /// Whether it has been routed in the pass running now.
  bool routed = false;
  /// Whether its way is charged into the field.
  bool placed = false;
  /// Whether only its fixed places are charged, which is what a wire without
  /// a way holds.
  bool endsOnly = false;
  /// The places it cannot be moved off: the straight run it leaves its source
  /// on, which the orientation of its port fixes, and its target cell.
  Path fixed;
  bool resonator = false;
  /// A resonator that ends on a bridge: the wire beyond the bridge carries
  /// the length of the resonator.
  bool feedsABridge = false;
  /// A wire of the inner circuit from a bridge to a resonator port: the part
  /// of a resonator beyond its bridge, which carries its length.
  bool resonatorBeyondBridge = false;
  /// The run from the cell its way ends on to the port itself, in cells and
  /// in layout units. A resonator counts it into its length.
  double anchorGap = 0.0;
  double anchorGapUnits = 0.0;
  /// Whether its way is shorter than a resonator's has to be.
  bool tooShort = false;
  bool inner = false;
  /// Its index in the artifact: the connection of the assignment, or of the
  /// Global stage for a wire of the inner circuit.
  std::uint32_t slot = 0;
  /// Its index in the wire list, which the field records per cell.
  std::uint32_t key = 0;
  /// Whether both of its ends lie on the grid.
  bool feasible = false;
  /// The port it ends at.
  std::uint32_t targetPort = NO_OWNER;
  /// The sweep and the round, one-based, in which the wire found no way at
  /// any level of the relaxation; zero for none.
  std::uint64_t relaxedOut = 0;
  /// Whether it is an edge of a feedline chain.
  bool feedline = false;
};

/// What one pass of the driver does.
struct Pass {
  /// What the lines of the report call it.
  std::string name;
  std::uint32_t rounds = 1;
  std::uint32_t maxRelaxation = 0;
  /// The band around the way of a wire, in cells.
  std::uint32_t reach = 0;
  /// The straight run out of the source, in cells.
  std::uint32_t straightStart = 0;
};

/// The heading of one step between two neighboring cells, or the heading of
/// the first cell when the two are one place.
[[nodiscard]] Heading headingOfStep(const PathPoint& from,
                                    const PathPoint& to) {
  const auto sign = [](const std::uint32_t a, const std::uint32_t b) {
    if (a > b) {
      return 1;
    }
    return a < b ? -1 : 0;
  };
  const int dx = sign(to.x, from.x);
  const int dy = sign(to.y, from.y);
  for (Heading heading = 0; heading < routing::NUM_HEADINGS; ++heading) {
    const auto step = routing::headingVector(heading);
    if (step.dx == dx && step.dy == dy) {
      return heading;
    }
  }
  return from.heading;
}

/// Extends a way to a cell by the eight-connected steps of the line between
/// its last cell and that one.
void connect(Path& way, const PathPoint& to) {
  auto x = static_cast<std::int64_t>(way.back().x);
  auto y = static_cast<std::int64_t>(way.back().y);
  const auto targetX = static_cast<std::int64_t>(to.x);
  const auto targetY = static_cast<std::int64_t>(to.y);
  const auto dx = std::abs(targetX - x);
  const auto dy = -std::abs(targetY - y);
  const std::int64_t sx = x < targetX ? 1 : -1;
  const std::int64_t sy = y < targetY ? 1 : -1;
  auto error = dx + dy;
  while (x != targetX || y != targetY) {
    const auto doubled = 2 * error;
    if (doubled > dy) {
      error += dy;
      x += sx;
    }
    if (doubled < dx) {
      error += dx;
      y += sy;
    }
    way.push_back({.x = static_cast<std::uint32_t>(x),
                   .y = static_cast<std::uint32_t>(y),
                   .heading = 0,
                   .primitive = 0});
  }
}

/// A wire as the lines of the report name it: its index in the ring, or "i"
/// and its index in the inner circuit.
[[nodiscard]] std::string wireId(const Wire& wire) {
  if (wire.feedline) {
    return std::format("f{}", wire.slot);
  }
  return wire.inner ? std::format("i{}", wire.slot)
                    : std::format("{}", wire.slot);
}

/// The text of a list of wire names, comma-separated.
[[nodiscard]] std::string joined(const std::vector<std::string>& names) {
  std::string text;
  for (const auto& name : names) {
    text += (text.empty() ? "" : ", ") + name;
  }
  return text;
}

// -------------------------------------------------------------- The driver

/// What a set of wires comes to, counted with every wire down.
struct Fails {
  /// Wires with a way of their own.
  std::uint32_t drawn = 0;
  /// Wires without one.
  std::uint32_t unrouted = 0;
  /// Wires whose way comes within the wire spacing of another wire.
  std::uint32_t open = 0;
  /// Resonators whose way is shorter than the target length asks.
  std::uint32_t tooShort = 0;
  /// Wires whose way meets itself.
  std::uint32_t loops = 0;
  /// Wires with any of the above, each counted once.
  std::uint32_t failing = 0;
  /// Wires without a usable way: unrouted, open or meeting themselves, each
  /// counted once.
  std::uint32_t broken = 0;
  /// Which ones, for the lines at the level of the items.
  std::vector<std::string> unroutedIds;
  std::vector<std::string> openIds;
  std::vector<std::string> shortIds;
  std::vector<std::string> loopIds;
  /// The verdict against every wire, by key, as the bits of FinalVerdict.
  std::vector<std::uint8_t> verdicts;
};

/// The router grid of a run, and every search the stage makes on it.
///
/// One driver runs every pass. A pass sweeps its wires, alternating
/// direction, and differs from another pass only in its parameters.
class Driver {
public:
  Driver(const Scene& routingScene, const Tuning& settings, Report reporter)
      : scene(routingScene), tuning(settings), report(std::move(reporter)),
        primitives(std::make_shared<const MovePrimitives>(BEND_RADIUS)),
        scratch(scene.router.width, scene.router.height),
        router(primitives, scratch,
               {.startStraightLength = 0,
                .endStraightLength = 0,
                .minRadius = BEND_RADIUS,
                .bendPenalty = tuning.bendPenalty}),
        field(scene.router, tuning),
        corridor(scene.router.width, scene.router.height),
        proximity(scene.router.cells(), 0),
        haloSeen((scene.router.cells() + 63) / 64, 0) {
    router.attachObstacles(&scene.blocked);
    couplerBox = couplerBoxOf();
    // The price of running next to an obstacle. It forbids nothing, because
    // the keepout in the mask already does that, and keeps copper off the
    // artwork wherever there is room.
    router.computeStaticProximity(tuning.obstacleReach,
                                  tuning.staticProximityPenalty);
    router.attachWireProximity(&proximity);
    router.setHeuristic(routing::Heuristic::DistanceField);
  }

  /// Reports one line at the level of the steps.
  void say(const std::string& line) const { report.line(Detail::Steps, line); }

  /// Reports one line at the level of the items: what one search came to.
  void tell(const std::string& line) const { report.line(Detail::Items, line); }

  /// Reports the grid and the prices, once, before anything is drawn.
  void sayTheSetting() const {
    say(std::format(
        "grid {}{}{} cells of {:.2f} layout units{}clearance {} for a rule of "
        "{:.2f} cells{}stub {}{}band {}{}bend {}{}wire price {}{}obstacle "
        "price {} over {}{}{}",
        scene.router.width, TIMES, scene.router.height,
        std::min(scene.router.cellWidth, scene.router.cellHeight),
        FIGURE_SEPARATOR, counted(tuning.clearance, "cell"), tuning.spacing,
        FIGURE_SEPARATOR, counted(tuning.straightStart, "cell"),
        FIGURE_SEPARATOR, counted(tuning.reach, "cell"), FIGURE_SEPARATOR,
        tuning.bendPenalty, FIGURE_SEPARATOR, tuning.wireProximityPenalty,
        FIGURE_SEPARATOR, tuning.staticProximityPenalty,
        counted(tuning.obstacleReach, "cell"), FIGURE_SEPARATOR,
        tuning.targetLength > 0.0
            ? std::format("resonators {:.0f} cells long", tuning.targetLength)
            : std::string("no meander")));
  }

  /// Reports the length-point clearance of the ring, once, before the pass.
  void sayLengthPoints() const {
    if (tuning.lengthPointRadius == 0) {
      say("length points open");
      return;
    }
    say(std::format("length points closed over {}{}band {:.0f}% of the "
                    "target length{}price {} over {} ring neighbor{} to "
                    "each side",
                    counted(tuning.lengthPointRadius, "cell"), FIGURE_SEPARATOR,
                    tuning.lengthPointBand * 100.0, FIGURE_SEPARATOR,
                    tuning.lengthPointPrice, tuning.lengthPointPairs,
                    tuning.lengthPointPairs == 1 ? "" : "s"));
  }

  /// Samples the centerline in layout coordinates, including its bends.
  [[nodiscard]] std::vector<fbg::Point> centerline(Path way) const {
    if (way.empty()) {
      return {};
    }
    std::vector<routing::PathSegment> segments;
    auto points = routing::samplePath(*primitives, way, way.front(), segments);
    // Interior samples on a straight run add no geometry to the artifact.
    std::size_t kept = 0;
    for (const auto point : points) {
      if (kept >= 2) {
        const auto& a = points[kept - 2];
        const auto& b = points[kept - 1];
        const auto dx = b.x() - a.x();
        const auto dy = b.y() - a.y();
        const auto ex = point.x() - b.x();
        const auto ey = point.y() - b.y();
        if (dx * ey == dy * ex && (dx * ex) + (dy * ey) >= 0.0) {
          --kept;
        }
      }
      points[kept++] = point;
    }
    points.resize(kept);
    for (auto& point : points) {
      point = scene.router.toLayout(point.x(), point.y());
    }
    return points;
  }

  /// Sweeps the wires of a pass, drawing each one again from the way it has.
  ///
  /// The sweep rips up and reroutes. Every wire of the pass starts on the
  /// path that the Detail stage drew, charged before the first search, and
  /// a wire is taken off, offered a way of its own, and put back on the way
  /// it had when it finds none. So no wire is ever without a way, and a round
  /// sees the wires it has not reached yet where they run.
  ///
  /// Rounds alternate direction. A wire that has been routed is left alone. A
  /// wire routed early in a round can be released by a wire further along,
  /// and is then drawn again. A round ends the pass when it leaves no wire
  /// unrouted, open or short.
  ///
  /// @return How many wires are unrouted, open, short or meet themselves
  /// when the pass ends.
  std::uint32_t sweep(std::vector<Wire>& wires,
                      const std::vector<std::uint32_t>& members,
                      const Pass& pass) {
    const auto total = static_cast<std::uint32_t>(members.size());
    if (total == 0) {
      sayFails(pass.name, {}, 0);
      return 0;
    }
    fixPlaces(wires, members, pass);
    seed(wires, members, pass);
    auto fewest = std::numeric_limits<std::uint32_t>::max();
    std::uint32_t stale = 0;
    say(std::format("{}: {}{}up to {}{}{} each way", pass.name,
                    counted(total, "wire"), FIGURE_SEPARATOR,
                    counted(pass.rounds, "round"), FIGURE_SEPARATOR,
                    counted(pass.maxRelaxation, "relaxation")));
    ++sweepSerial;
    for (std::uint32_t round = 0; round < pass.rounds; ++round) {
      const bool forward = (round % 2) == 0;
      const auto roundName = std::format("round {} {}", round + 1,
                                         forward ? "forward" : "backward");
      currentRound = round;
      std::uint32_t tried = 0;
      std::uint32_t won = 0;
      for (std::uint32_t at = 0; at < total; ++at) {
        report.progress(pass.name, roundName, at, total);
        auto& wire = wires[members[forward ? at : (total - 1 - at)]];
        if (!wire.feasible || wire.routed) {
          continue;
        }
        ++tried;
        won += attempt(wires, members, forward ? at : (total - 1 - at), forward,
                       pass)
                   ? 1U
                   : 0U;
      }
      // Unrouted is a wire without a way of its own; open is a wire whose
      // way is not settled, because a wire released it and it has not been
      // drawn again; short is a resonator that kept a way without room for
      // its meander. A round without any of them ends the pass.
      std::uint32_t unrouted = 0;
      std::uint32_t open = 0;
      std::uint32_t tooShort = 0;
      for (const auto member : members) {
        const auto& wire = wires[member];
        if (!wire.feasible) {
          continue;
        }
        unrouted += wire.drawn ? 0 : 1;
        tooShort += (wire.drawn && wire.tooShort) ? 1 : 0;
        open += (wire.drawn && !wire.tooShort && !wire.routed) ? 1 : 0;
      }
      const auto fails = unrouted + open + tooShort;
      report.progress(pass.name, roundName, total, total);
      report.entry(Detail::Steps, roundName,
                   {{.text = std::format("tried {}", tried)},
                    {.text = std::format("routed {}", won)},
                    verdict("unrouted", unrouted),
                    verdict("open", open),
                    verdict("short", tooShort)});
      if (fails == 0) {
        break;
      }
      // A round that leaves as many fails as the best round before it has
      // moved nothing the next round can use. The rounds let a wire take
      // room that a later one has not claimed yet, and once that stops they
      // only cost searches.
      stale = fails < fewest ? 0 : stale + 1;
      fewest = std::min(fewest, fails);
      if (stale >= STALE_ROUNDS) {
        say(std::format("{}: {} without fewer fails, stopping", pass.name,
                        counted(stale, "round")));
        break;
      }
    }
    // Every wire goes back down, so that the field holds what the canvas
    // holds. A wire without ends on the router grid keeps its Detail path
    // off the field, as during the rounds.
    for (const auto member : members) {
      if (wires[member].feasible) {
        place(wires[member]);
      }
    }
    const auto fails = failsOf(wires, members);
    sayFails(pass.name, fails, total);
    return fails.failing;
  }

  /// Searches the wires of the ring again that a pass left unrouted or open,
  /// with the length points priced rather than closed.
  ///
  /// The closed length points hold only where a wire can be routed with
  /// them. A priced one fails no wire, and still pushes a wire away from the
  /// length point as far as its room lets it. Every other wire stays as the
  /// fence of the ones drawn again.
  void recover(std::vector<Wire>& wires,
               const std::vector<std::uint32_t>& members, const Pass& pass) {
    if (tuning.lengthPointRadius == 0 || tuning.lengthPointPrice == 0) {
      return;
    }
    std::uint32_t failing = 0;
    for (const auto member : members) {
      const auto& wire = wires[member];
      failing += (wire.feasible && (!wire.drawn || !wire.routed)) ? 1 : 0;
    }
    if (failing == 0) {
      say(std::format("{}: nothing to recover", pass.name));
      return;
    }
    Pass recovery = pass;
    recovery.name = "outer recovery";
    pricedLengthPoints = true;
    const auto left = sweep(wires, members, recovery);
    pricedLengthPoints = false;
    say(std::format("{}: {} failing before the recovery with priced length "
                    "points, {} after",
                    pass.name, counted(failing, "wire"), left));
  }

  /// Center the routed ring wires without releasing any neighbors.
  void refine(std::vector<Wire>& wires,
              const std::vector<std::uint32_t>& members, const Pass& pass) {
    const auto total = static_cast<std::uint32_t>(members.size());
    if (total == 0) {
      sayFails(pass.name, {}, 0);
      return;
    }
    const auto fenced = std::min(tuning.refinementFencePairs, total / 2);
    say(std::format("{}: {}{}{}{}band {}{}{} to each side fenced", pass.name,
                    counted(total, "wire"), FIGURE_SEPARATOR,
                    counted(pass.rounds, "round"), FIGURE_SEPARATOR,
                    counted(pass.reach, "cell"), FIGURE_SEPARATOR,
                    counted(fenced, "ring neighbor")));
    Refinement refinement{.nearBefore = std::vector<std::uint8_t>(wires.size()),
                          .nearAfter = std::vector<std::uint8_t>(wires.size()),
                          .diagonals = {}};
    if (tuning.spacing < 1.0) {
      for (const auto& wire : wires) {
        if (wire.drawn) {
          indexDiagonals(wire.way, wire.key, refinement.diagonals);
        }
      }
    }
    Fails fails;
    for (std::uint32_t round = 0; round < pass.rounds; ++round) {
      const bool forward = (round % 2) == 0;
      const auto roundName = std::format("round {} {}", round + 1,
                                         forward ? "forward" : "backward");
      currentRound = round;
      Refined counts;
      for (std::uint32_t at = 0; at < total; ++at) {
        report.progress(pass.name, roundName, at, total);
        refineWire(wires, members, forward ? at : (total - 1 - at), forward,
                   pass, refinement, counts);
      }
      report.progress(pass.name, roundName, total, total);
      if (report.wants(Detail::Steps)) {
        fails = failsOf(wires, members);
        report.entry(Detail::Steps, roundName,
                     {{.text = std::format("moved {}/{}", counts.moved, total)},
                      verdict("open", fails.open),
                      verdict("short", fails.tooShort)});
      }
      if (counts.pricedTried != 0) {
        say(std::format("{} {}: {} of {} found a way with the length points "
                        "priced",
                        pass.name, roundName, counts.pricedFound,
                        counted(counts.pricedTried, "wire")));
      }
      if (counts.roomlessTried != 0) {
        say(std::format("{} {}: {} of {} long enough without the price of "
                        "the room",
                        pass.name, roundName, counts.roomlessTaken,
                        counted(counts.roomlessTried, "resonator")));
      }
    }
    if (report.wants(Detail::Steps)) {
      sayFails(pass.name, fails, total);
    }
  }

  /// Finds opposite diagonals through the same unit square. At subcell
  /// spacing the four corner cells can be far enough apart even though the
  /// two segments cross.
  [[nodiscard]] std::vector<bool>
  crossingWires(const std::vector<Wire>& wires) const {
    std::vector<bool> crossed(wires.size(), false);
    if (tuning.spacing >= 1.0) {
      return crossed;
    }
    DiagonalOwners diagonals;
    for (const auto& wire : wires) {
      if (!wire.drawn || wire.feedline) {
        continue;
      }
      forEachDiagonal(
          wire.way, [&](const std::uint64_t key, const auto x, const auto y) {
            forEachCrossing(key, x, y, wire, wires, diagonals,
                            [&](const std::uint32_t other) {
                              crossed[wire.key] = crossed[other] = true;
                            });
            diagonals.emplace(key, wire.key);
          });
    }
    return crossed;
  }

  /// Counts the fails of a set of wires with every wire down, by the test of
  /// the design-rule check. Each wire is counted with itself taken off,
  /// because a wire always lies within the rule of itself. The length of a
  /// resonator is measured here as the artifact measures it.
  [[nodiscard]] Fails failsOf(std::vector<Wire>& wires,
                              const std::vector<std::uint32_t>& members) {
    const auto crossed = crossingWires(wires);
    Fails fails;
    fails.verdicts.assign(wires.size(), 0);
    const auto hold = [&fails](const Wire& wire, const fba::FinalVerdict bit) {
      fails.verdicts[wire.key] |= static_cast<std::uint8_t>(bit);
    };
    for (const auto member : members) {
      auto& wire = wires[member];
      if (!wire.drawn) {
        ++fails.unrouted;
        ++fails.failing;
        ++fails.broken;
        fails.unroutedIds.push_back(wireId(wire));
        hold(wire, fba::FinalVerdict::Unrouted);
        continue;
      }
      ++fails.drawn;
      lift(wire);
      const bool open =
          crossed[wire.key] || conflictsIn(wire.way, wire, wires) != 0;
      place(wire);
      wire.tooShort = isShort(wire);
      // A search never returns a way that meets itself, but a way the Detail
      // stage drew may, and the check counts it.
      const bool loop = routing::pathSelfIntersects(
          wire.way, scene.router.width, scene.router.height, loopScratch);
      if (open) {
        ++fails.open;
        fails.openIds.push_back(wireId(wire));
        hold(wire, fba::FinalVerdict::Open);
      }
      if (wire.tooShort) {
        ++fails.tooShort;
        fails.shortIds.push_back(wireId(wire));
        hold(wire, fba::FinalVerdict::Short);
      }
      if (loop) {
        ++fails.loops;
        fails.loopIds.push_back(wireId(wire));
        hold(wire, fba::FinalVerdict::Loop);
      }
      if (open || wire.tooShort || loop) {
        ++fails.failing;
      }
      if (open || loop) {
        ++fails.broken;
      }
    }
    return fails;
  }

  /// Reports how long every resonator is, in layout units, one line per
  /// resonator at the level of the items and a summary at the level of the
  /// steps. A resonator is short by the measure of its verdict: shorter than
  /// what requiredLength() asks of it.
  void sayResonatorLengths(const std::vector<Wire>& wires) const {
    if (!report.wants(Detail::Steps) || tuning.targetLength <= 0.0) {
      return;
    }
    const auto unitsPerCell = tuning.targetLengthUnits / tuning.targetLength;
    std::uint32_t resonators = 0;
    std::uint32_t shortOf = 0;
    double shortest = std::numeric_limits<double>::max();
    double longest = 0.0;
    for (const auto& wire : wires) {
      if (!carriesLength(wire) || !wire.feasible || !wire.drawn) {
        continue;
      }
      ++resonators;
      const auto way = routing::polylineLength(centerline(wire.way));
      const auto total = way + wire.anchorGapUnits;
      const auto required = requiredLength(wire, wire.way);
      const bool enough = !isShort(wire);
      const auto needed = (required + wire.anchorGap) * unitsPerCell;
      shortOf += enough ? 0 : 1;
      shortest = std::min(shortest, total);
      longest = std::max(longest, total);
      tell(std::format(
          "resonator {} to {}{}{:.0f} layout units of way and {:.0f} to the "
          "port{}{:.0f}, {} {:.0f}",
          wireId(wire),
          wire.targetPort < scene.labels.size() ? scene.labels[wire.targetPort]
                                                : std::string("?"),
          FIGURE_SEPARATOR, way, wire.anchorGapUnits, FIGURE_SEPARATOR, total,
          enough ? "needs" : "short of", needed));
    }
    if (resonators == 0) {
      return;
    }
    say(std::format("{} from {:.0f} to {:.0f} layout units{}{} short",
                    counted(resonators, "resonator"), shortest, longest,
                    FIGURE_SEPARATOR, shortOf));
  }

  /// The figures of a phase: how many wires have a way, how many resonators
  /// are short, and how many wires have no usable way.
  [[nodiscard]] static std::vector<Figure>
  phaseFigures(const Fails& fails, const std::uint32_t total) {
    return {drawnFigure(fails, total), verdict("short", fails.tooShort),
            verdict("bad", fails.broken)};
  }

  /// The figures of the feedline insertion: how many wires have a way, how
  /// many resonators have a coupler, how many feedline edges have a way and
  /// how many eighth turns they make in all, how many resonators are short,
  /// how many wires come within the wire spacing of another wire, how many
  /// couplers have a pad on another pad, if any, and how many are bad.
  [[nodiscard]] std::vector<Figure>
  insertionFigures(const Fails& fails, const std::uint32_t total,
                   const std::uint32_t bad) const {
    std::vector<Figure> figures{
        drawnFigure(fails, total),
        {.text =
             std::format("couplers {}/{}", couplers.size(), ringResonators)},
        {.text = std::format("edges {}/{}", edgesDrawn, edges.size())},
        {.text = std::format("turns {}", edgeTurns)},
        verdict("short", fails.tooShort),
        {.text = std::format("open {}", fails.open)},
    };
    if (const auto overlapping = overlappingPads(); overlapping != 0) {
      figures.push_back(verdict("pads overlapping", overlapping));
    }
    figures.push_back(verdict("bad", bad));
    return figures;
  }

  /// How many couplers have a pad on the pad of a coupler before them.
  [[nodiscard]] std::uint32_t overlappingPads() const {
    std::uint32_t overlapping = 0;
    std::unordered_set<std::size_t> taken;
    for (const auto& coupler : couplers) {
      const auto& body = coupler.options[coupler.chosen].body;
      if (std::ranges::any_of(body, [&taken](const std::size_t cell) {
            return taken.contains(cell);
          })) {
        ++overlapping;
      }
      taken.insert(body.begin(), body.end());
    }
    return overlapping;
  }

  /// How many feedline edges have no way.
  [[nodiscard]] std::uint32_t edgesWithoutWay() const {
    return static_cast<std::uint32_t>(edges.size()) - edgesDrawn;
  }

  /// Counts every feedline edge without a way as unrouted, and as bad.
  void addEdgeFails(const std::vector<Wire>& wires, Fails& fails) const {
    for (const auto& edge : edges) {
      const auto& wire = wires[edge.wire];
      if (wire.drawn) {
        continue;
      }
      ++fails.unrouted;
      ++fails.failing;
      ++fails.broken;
      fails.unroutedIds.push_back(wireId(wire));
      fails.verdicts[wire.key] |=
          static_cast<std::uint8_t>(fba::FinalVerdict::Unrouted);
    }
  }

  /// Reports the wires behind each verdict, at the level of the items.
  void tellFails(const std::string& name, const Fails& fails) const {
    if (!report.wants(Detail::Items)) {
      return;
    }
    for (const auto& [verdictName, ids] :
         {std::pair{"unrouted", &fails.unroutedIds},
          std::pair{"open", &fails.openIds},
          std::pair{"short", &fails.shortIds},
          std::pair{"meeting itself", &fails.loopIds}}) {
      if (!ids->empty()) {
        tell(std::format("{}: {} {}", name, verdictName, joined(*ids)));
      }
    }
  }

  // ------------------------------------------------- The feedline insertion

  /// One way a coupler can sit on its resonator.
  ///
  /// The pad lies along `orientation`, `run` cells long and `depth` cells
  /// deep. The feedline runs along its far edge, arrives at `in` and leaves
  /// at `out`, both on `orientation`. The resonator leaves the pad at
  /// `anchor`, a corner of its near edge, turns a quarter onto the coupler's
  /// orientation in its lead, `arc`, and joins what is left of its old way
  /// at the end of the lead. With a jog, the lead makes a second
  /// quarter turn and a straight as long as `secondStraight` axial cells
  /// first.
  struct CouplerOption {
    Heading orientation = 0;
    /// The heading the lead takes after its first quarter turn, a quarter
    /// turn from `orientation`: the direction the coupler points its
    /// resonator in.
    Heading couplerOrientation = 0;
    std::uint32_t run = 0;
    std::uint32_t depth = 0;
    /// The resonator from the anchor: the lead, then what is left of its way
    /// to the qubit.
    Path way;
    PathPoint anchor;
    PathPoint centre;
    std::uint32_t secondStraight = 0;
    Path arc;
    std::vector<std::size_t> body;
    PathPoint in;
    PathPoint out;
    /// The straight feedline segment from in to out along the pad.
    Path feedline;
    /// For an option of a merged pair: the other coupler of the pair and its
    /// option, the turn of the link between the two pads in eighths, and how
    /// many cells the link runs straight beyond the straight start. The
    /// partner is NO_OWNER for any other option.
    std::uint32_t mergedWith = NO_OWNER;
    std::size_t mergedOption = 0;
    std::int8_t mergeTurn = 0;
    std::uint32_t mergeExtra = 0;
  };

  /// The coupler of one resonator and every way it can sit.
  struct Coupler {
    std::uint32_t wire = NO_OWNER;
    std::vector<CouplerOption> options;
    std::size_t chosen = 0;
  };

  /// A point of a feedline chain: a launcher, or a coupler.
  struct Waypoint {
    bool fixed = false;
    std::uint32_t coupler = NO_OWNER;
    std::uint32_t port = NO_OWNER;
    /// The launcher as the source and as the target of an edge.
    PathPoint asSource;
    PathPoint asTarget;
  };

  /// One edge of a chain, from waypoint `from` to waypoint `to`, and the
  /// wire that draws it.
  struct Edge {
    std::uint32_t chain = 0;
    std::size_t from = 0;
    std::size_t to = 0;
    std::uint32_t wire = NO_OWNER;
    bool terminal = false;
  };

  /// The coupler of every resonator that the feedline insertion put one on.
  [[nodiscard]] const std::vector<Coupler>& couplerList() const {
    return couplers;
  }
  /// The feedline edges of every chain, in chain order.
  [[nodiscard]] const std::vector<Edge>& edgeList() const { return edges; }
  /// The waypoints of every feedline chain: launcher, couplers, launcher.
  [[nodiscard]] const std::vector<std::vector<Waypoint>>& chainList() const {
    return chains;
  }
  /// The chain of the assignment that each chain of chainList() drives.
  [[nodiscard]] const std::vector<std::uint32_t>& chainSources() const {
    return chainSource;
  }

  /// Puts a coupler on every resonator and draws the feedline chains through
  /// them with a greedy search.
  ///
  /// Every resonator gets its options: a pad at the place of its way where
  /// what is left to the qubit, the lead included, comes closest to the
  /// target length times `coupler_bias`, in each offset of COUPLER_OFFSETS
  /// from the heading of the nearest launcher, from either corner of the
  /// near edge, plain or with a jog of `coupler_jog` to either side. Two
  /// neighbors of a chain whose edge no plain wire crosses get options built
  /// as one unit. Every chain is then searched on its own: the greedy search
  /// weighs every option of one coupler after the other, its edges routed
  /// against the edges of the chain that stand, and takes the cheapest, until a
  /// pass moves no coupler. The chosen options are committed, each resonator
  /// cut back to its coupler, and the edges drawn.
  void insertCouplers(std::vector<Wire>& wires, const AssignmentT& assignment) {
    couplers.clear();
    chains.clear();
    chainSource.clear();
    edges.clear();
    merges.clear();
    couplerOfWire.clear();
    edgeSearches.clear();
    greedyRouted = 0;
    couplersIn = true;
    foreignRoomStale = true;
    closeMeanders(wires);
    buildApproaches(wires);

    // One coupler per resonator that has a way.
    ringResonators = static_cast<std::size_t>(std::ranges::count_if(
        wires, [](const Wire& wire) { return wire.resonator && !wire.inner; }));
    std::uint32_t withoutOptions = 0;
    for (const auto& wire : wires) {
      if (!wire.resonator || !wire.feasible || !wire.drawn || wire.inner) {
        continue;
      }
      Coupler coupler;
      coupler.wire = wire.key;
      coupler.options = optionsOf(wire);
      if (coupler.options.empty()) {
        ++withoutOptions;
        tell(std::format("coupler of resonator {}{}no option fits",
                         wireId(wire), FIGURE_SEPARATOR));
        continue;
      }
      // The coupler starts on its first option without a jog.
      const auto plain = std::ranges::find_if(
          coupler.options, [](const CouplerOption& option) {
            return option.secondStraight == 0;
          });
      if (plain != coupler.options.end()) {
        coupler.chosen =
            static_cast<std::size_t>(plain - coupler.options.begin());
      }
      tell(std::format("coupler of resonator {}{}{}", wireId(wire),
                       FIGURE_SEPARATOR,
                       counted(coupler.options.size(), "option")));
      couplerOfWire.emplace(wire.key,
                            static_cast<std::uint32_t>(couplers.size()));
      couplers.push_back(std::move(coupler));
    }

    // The chains of the assignment: launcher, the couplers in ring order,
    // launcher. An end at a termination has no launcher.
    std::unordered_map<std::uint32_t, std::uint32_t> ringWire;
    for (const auto& wire : wires) {
      if (!wire.inner && !wire.feedline) {
        ringWire.emplace(wire.slot, wire.key);
      }
    }
    const auto launcher =
        [&](const fbd::PortRef* port) -> std::optional<Waypoint> {
      if (port == nullptr) {
        return std::nullopt;
      }
      const auto cell = scene.launcherCell.find(port->index());
      const auto heading = scene.launcherHeading.find(port->index());
      if (cell == scene.launcherCell.end() ||
          heading == scene.launcherHeading.end()) {
        throw std::invalid_argument(std::format(
            "feedline endpoint {} is not a launcher", port->index()));
      }
      const auto place = scene.router.cell(cell->second);
      return Waypoint{.fixed = true,
                      .coupler = NO_OWNER,
                      .port = port->index(),
                      .asSource = {.x = place.x(),
                                   .y = place.y(),
                                   .heading = heading->second,
                                   .primitive = 0},
                      .asTarget = {.x = place.x(),
                                   .y = place.y(),
                                   .heading = routing::reverse(heading->second),
                                   .primitive = 0}};
    };
    for (std::uint32_t index = 0; index < assignment.chains.size(); ++index) {
      const auto& chain = assignment.chains[index];
      if (chain == nullptr) {
        throw std::invalid_argument("the assignment misses a feedline chain");
      }
      std::vector<Waypoint> points;
      if (const auto start = launcher(chain->start.get())) {
        points.push_back(*start);
      }
      for (const auto node : chain->nodes) {
        const auto key = ringWire.find(node);
        if (key == ringWire.end() || !wires[key->second].resonator) {
          throw std::invalid_argument(std::format(
              "chain {}: ring node {} is not a resonator", index, node));
        }
        const auto coupler = couplerOfWire.find(key->second);
        if (coupler != couplerOfWire.end()) {
          Waypoint point;
          point.coupler = coupler->second;
          points.push_back(point);
        }
      }
      if (const auto end = launcher(chain->end.get())) {
        points.push_back(*end);
      }
      if (points.size() >= 2) {
        chains.push_back(std::move(points));
        chainSource.push_back(index);
      }
    }
    chainEdgePaths.assign(chains.size(), {});
    edgeWireOf.assign(chains.size(), {});
    for (std::size_t chain = 0; chain < chains.size(); ++chain) {
      chainEdgePaths[chain].assign(chains[chain].size() - 1, Path{});
      edgeWireOf[chain].assign(chains[chain].size() - 1, NO_OWNER);
    }

    // The ring as the assignment orders it, and the plain wires that cross
    // each edge between two couplers.
    ring.clear();
    ringPlace.clear();
    for (const auto& wire : wires) {
      if (!wire.inner && !wire.feedline) {
        ringPlace.emplace(wire.slot, static_cast<std::uint32_t>(ring.size()));
        ring.push_back(wire.key);
      }
    }
    bridgers.assign(chains.size(), {});
    for (std::uint32_t chain = 0; chain < chains.size(); ++chain) {
      for (std::size_t at = 0; at + 1 < chains[chain].size(); ++at) {
        bridgers[chain].push_back(bridgersOf(wires, chain, at));
      }
    }
    findLauncherGuards(wires);
    buildMergedOptions(wires);
    say(std::format(
        "feedline insertion: {} on {}{}{}{}{} without an option{}jog {}{}"
        "shift of a merged pair up to {}",
        counted(couplers.size(), "coupler"),
        counted(couplers.size() + withoutOptions, "resonator"),
        FIGURE_SEPARATOR, counted(chains.size(), "chain"), FIGURE_SEPARATOR,
        withoutOptions, FIGURE_SEPARATOR, counted(tuning.couplerJog, "cell"),
        FIGURE_SEPARATOR,
        counted(static_cast<std::uint64_t>(tuning.couplerShift), "cell")));

    optimizeChainsGreedy(wires);
    commitInsertion(wires);
    std::tie(edgesDrawn, edgeTurns) = insertionFigures(wires);
    say(std::format("feedline insertion: {} of {} drawn{}{} eighth turns",
                    edgesDrawn, counted(edges.size(), "edge"), FIGURE_SEPARATOR,
                    edgeTurns));
  }

  /// What the feedline insertion drew: the edges with a way, and how many
  /// eighth turns they make in all, their arrival at their targets counted.
  [[nodiscard]] std::pair<std::uint32_t, std::uint64_t>
  insertionFigures(const std::vector<Wire>& wires) const {
    std::uint32_t drawn = 0;
    std::uint64_t angle = 0;
    for (const auto& edge : edges) {
      const auto& wire = wires[edge.wire];
      if (wire.drawn) {
        ++drawn;
        angle += angleCostOf(wire.way, wire.objective.target.heading);
      }
    }
    return {drawn, angle};
  }

private:
  [[nodiscard]] static Figure drawnFigure(const Fails& fails,
                                          const std::uint32_t total) {
    return {.text = std::format("drawn {}/{}", fails.drawn, total)};
  }

  /// The entry a pass ends on, and the wires behind its verdicts.
  void sayFails(const std::string& name, const Fails& fails,
                const std::uint32_t total) const {
    std::vector<Figure> figures{
        drawnFigure(fails, total), verdict("unrouted", fails.unrouted),
        verdict("open", fails.open), verdict("short", fails.tooShort)};
    if (fails.loops != 0) {
      figures.push_back(verdict("meeting itself", fails.loops));
    }
    figures.push_back(verdict("bad", fails.broken));
    report.entry(Detail::Steps, name, figures);
    tellFails(name, fails);
  }

  // ----------------------------------------------------------- Lengths

  /// Whether a wire carries the length of a resonator: a resonator that ends
  /// on its qubit, or the wire beyond the bridge of one that does not.
  [[nodiscard]] static bool carriesLength(const Wire& wire) {
    return (wire.resonator && !wire.feedsABridge) || wire.resonatorBeyondBridge;
  }

  /// Whether a wire has to reach a length.
  [[nodiscard]] bool needsLength(const Wire& wire) const {
    return carriesLength(wire) && tuning.targetLength > 0.0;
  }

  /// Whether the way of a wire is shorter than its length asks. Once the
  /// couplers are in, a resonator may miss the target length by the
  /// tolerance of the design rule.
  [[nodiscard]] bool isShort(const Wire& wire) const {
    if (!needsLength(wire)) {
      return false;
    }
    const auto tolerance = couplersIn ? tuning.lengthTolerance : 0.0;
    return lengthOf(wire.way) < requiredLength(wire, wire.way) - tolerance;
  }

  /// How long the way of a resonator has to be, in cells: the target length
  /// less the run from its last cell to the port.
  ///
  /// The coupler goes in later, inside the coupler box, where the way left
  /// to the qubit is what the coupler leaves (leftAtCoupler()). A way that
  /// carries its length outside the box is cut there short of it. So the way
  /// has to carry that much from where it enters the box (couplerEntry()),
  /// and whatever runs before comes on top.
  [[nodiscard]] double requiredLength(const Wire& wire, const Path& way) const {
    const auto whole = std::max(0.0, tuning.targetLength - wire.anchorGap);
    if (!wire.resonator || wire.feedsABridge || couplersIn) {
      return whole;
    }
    const auto entry = couplerEntry(way);
    if (!entry.has_value()) {
      return whole;
    }
    return std::max(whole, entry->lengthAt + leftAtCoupler(wire));
  }

  /// What the way of a resonator measures from its coupler to the qubit once
  /// the coupler is in, in cells: the target length times the bias, less the
  /// run to the port and the lead the coupler leaves the pad on.
  [[nodiscard]] double leftAtCoupler(const Wire& resonator) const {
    const double target =
        std::max(0.0, tuning.targetLength - resonator.anchorGap);
    return std::max(0.0, (target * tuning.couplerBias) - leadLength());
  }

  /// The length of a quarter turn, in cells.
  [[nodiscard]] double quarterTurnLength() const {
    if (quarterTurn < 0.0) {
      quarterTurn = 0.0;
      for (const auto& move : primitives->of(0)) {
        if (move.exitHeading == 2) {
          quarterTurn = routing::polylineLength(move.samples, tuning.cellSize);
          break;
        }
      }
    }
    return quarterTurn;
  }

  /// The length of the lead of a coupler: a quarter turn and its straight
  /// run, in cells.
  [[nodiscard]] double leadLength() const {
    return static_cast<double>(
               std::max(tuning.couplerLeadStraight, tuning.straightStart)) +
           tuning.couplerLeadMargin + quarterTurnLength();
  }

  /// The length that a jog adds to the lead of a coupler, in cells.
  [[nodiscard]] double jogLength(const std::uint32_t secondStraight) const {
    return secondStraight == 0 ? 0.0 : secondStraight + quarterTurnLength();
  }

  /// Where a way first comes to a cell a coupler may be centered on, and the
  /// rendered length of the way up to there, in cells.
  struct CouplerEntry {
    std::size_t index = 0;
    double lengthAt = 0.0;
  };

  /// The first cell of a way that lies far enough inside the coupler box for
  /// a coupler centered on it to keep its body and the runs off its ports
  /// inside the box, in any orientation. A box narrower than one resonator
  /// has no room for a meander behind the entry, and there the meander goes
  /// where it fits.
  [[nodiscard]] std::optional<CouplerEntry>
  couplerEntry(const Path& way) const {
    const auto width = static_cast<double>(couplerBox.maxX - couplerBox.minX) *
                       tuning.cellSize.x();
    const auto height = static_cast<double>(couplerBox.maxY - couplerBox.minY) *
                        tuning.cellSize.y();
    if (way.size() < 2 || couplerBox.empty() ||
        std::min(width, height) < tuning.targetLength) {
      return std::nullopt;
    }
    const auto inset = static_cast<std::int64_t>(tuning.couplerBoxMargin) +
                       (tuning.couplerLength / 2) + tuning.straightStart +
                       (tuning.couplerHeight / 2) + 1;
    Path copy = way;
    std::vector<routing::PathSegment> segments;
    std::ignore = routing::samplePath(*primitives, copy, copy.front(), segments,
                                      tuning.cellSize);
    const auto indices = routing::segmentCellIndices(way, segments);
    for (std::size_t k = 0; k < segments.size(); ++k) {
      const auto& segment = segments[k];
      for (std::size_t i = 0; i < segment.cells.size(); ++i) {
        if (indices[k][i] >= way.size()) {
          return std::nullopt;
        }
        const auto& cell = segment.cells[i];
        if (couplerBox.holds(cell.x, cell.y, inset)) {
          return CouplerEntry{.index = indices[k][i],
                              .lengthAt = segment.lengthAt[i]};
        }
      }
    }
    return std::nullopt;
  }

  /// The length of a way as the sampler renders it, in cells.
  [[nodiscard]] double lengthOf(const Path& way) const {
    return routing::renderedLength(*primitives, way, tuning.cellSize);
  }

  /// What lengthening a way came to, and the words for it.
  struct Lengthened {
    bool reached = false;
    std::string note;
  };

  /// Lengthens the way of a resonator to what it needs: the cheapest meander
  /// by the price of the search and MEANDER_BEND_PRICE per change of
  /// direction. The meander may enter what the search could enter, so it
  /// crosses no neighbor that the way could not cross. When the way reaches
  /// the coupler box, the meander stays inside the box and behind the cell
  /// where the way enters it, because the coupler goes in there and cuts
  /// off what lies before it.
  [[nodiscard]] Lengthened lengthen(const Wire& wire, Path& way) const {
    const auto required = requiredLength(wire, way);
    routing::MeanderOptions options{.width = scene.router.width,
                                    .height = scene.router.height,
                                    .legSpacing = tuning.meanderLegSpacing,
                                    .bendPrice = MEANDER_BEND_PRICE,
                                    .cellSize = tuning.cellSize};
    const auto entry = !wire.resonator || wire.feedsABridge
                           ? std::optional<CouplerEntry>{}
                           : couplerEntry(way);
    if (entry.has_value()) {
      options.keepBefore = entry->index + 1;
    }
    const bool inBox = entry.has_value();
    const auto enterable = [this, inBox](const std::uint32_t x,
                                         const std::uint32_t y) {
      if (inBox && !couplerBox.holds(x, y, tuning.couplerBoxMargin)) {
        return false;
      }
      return x < scene.router.width && y < scene.router.height &&
             !corridor.testCell(x, y);
    };
    const routing::CellPrice price = [this](const std::uint32_t x,
                                            const std::uint32_t y) {
      const auto cell = (static_cast<std::size_t>(y) * scene.router.width) + x;
      return static_cast<std::uint32_t>(router.staticPenalty(cell)) +
             proximity[cell];
    };
    const auto made = routing::insertMeander(*primitives, way, required,
                                             enterable, options, price);
    if (made.inserted) {
      // The feedline insertion keeps the edges off the meander of the way a
      // resonator ends on, and a way found is not always the way taken, so
      // every one is kept with its meander.
      meanders[wire.key].emplace_back(way, made.meander);
    }
    Lengthened result{.reached = made.reached, .note = {}};
    if (!made.reached) {
      std::string said;
      for (const auto& [reason, times] : made.refusals.said()) {
        said += std::format("{}{} {}", said.empty() ? "" : ", ", times, reason);
      }
      result.note = std::format(
          "no room for a meander: {:.0f} of {:.0f} cells, {} placements over "
          "{} straight cells less {} reserved, widest span {} of the {} a "
          "loop needs{}{}",
          made.lengthBefore, required, made.candidates, made.straightCells,
          made.reserved, made.widestSpan,
          options.legSpacing + (2U * primitives->minRadius()), FIGURE_SEPARATOR,
          said);
    } else if (made.inserted) {
      // The meander can be the first part of the path to enter the coupler
      // box. An existing entry is fixed by keepBefore.
      const auto needed = inBox ? required : requiredLength(wire, way);
      result.reached = made.lengthAfter >= needed;
      result.note =
          std::format("meander from {:.0f} to {:.0f} cells for {:.0f}",
                      made.lengthBefore, made.lengthAfter, needed);
    } else {
      result.note = std::format("long enough: {:.0f} of {:.0f} cells",
                                made.lengthBefore, required);
    }
    return result;
  }

  // ----------------------------------------------------- The coupler box

  /// The rectangle that the stubs of the launchers leave open.
  ///
  /// The stub of a launcher is the straight run of the wire off it, with its
  /// clearance. A coupler beyond the stub of a launcher puts its feedline on
  /// the far side of that stub. The stubs of all launchers together leave one
  /// open rectangle, and inside it no stub stands between a coupler and the
  /// ring. The rectangle is bounded by the innermost stub ends.
  struct CouplerBox {
    std::int64_t minX = 0;
    std::int64_t maxX = 0;
    std::int64_t minY = 0;
    std::int64_t maxY = 0;
    [[nodiscard]] bool holds(const std::int64_t x, const std::int64_t y,
                             const std::int64_t margin = 0) const {
      return x >= minX + margin && x <= maxX - margin && y >= minY + margin &&
             y <= maxY - margin;
    }
    [[nodiscard]] bool empty() const { return maxX < minX || maxY < minY; }
  };

  [[nodiscard]] CouplerBox couplerBoxOf() const {
    CouplerBox box{.minX = 0,
                   .maxX = static_cast<std::int64_t>(scene.router.width) - 1,
                   .minY = 0,
                   .maxY = static_cast<std::int64_t>(scene.router.height) - 1};
    // How far a stub reaches from its launcher: its straight run, its
    // clearance, and one cell more, so that the box starts on the first open
    // cell rather than on the last closed one.
    const auto reach =
        static_cast<std::int64_t>(tuning.launcherStraight + tuning.clearance) +
        1;
    for (const auto& [port, slot] : scene.launcherCell) {
      const auto found = scene.launcherHeading.find(port);
      if (found == scene.launcherHeading.end()) {
        continue;
      }
      const auto place = scene.router.cell(slot);
      const auto v = routing::headingVector(found->second);
      const auto endX = static_cast<std::int64_t>(place.x()) + (reach * v.dx);
      const auto endY = static_cast<std::int64_t>(place.y()) + (reach * v.dy);
      // A stub along an axis bounds that axis on the side it faces from. A
      // diagonal stub bounds both.
      if (v.dx > 0) {
        box.minX = std::max(box.minX, endX);
      } else if (v.dx < 0) {
        box.maxX = std::min(box.maxX, endX);
      }
      if (v.dy > 0) {
        box.minY = std::max(box.minY, endY);
      } else if (v.dy < 0) {
        box.maxY = std::min(box.maxY, endY);
      }
    }
    return box;
  }

  // ------------------------------------------------------- The canvas

  /// Puts the way of a wire down: its copper, and the room it keeps. The way
  /// may be one this stage drew or the seed the wire started on.
  void place(Wire& wire) {
    if (wire.way.empty()) {
      return;
    }
    if (wire.endsOnly) {
      field.discharge(wire.fixed);
      wire.endsOnly = false;
    }
    if (!wire.placed) {
      field.occupy(wire.way, wire.key);
      field.charge(wire.way);
      wire.placed = true;
    }
  }

  /// Takes a wire off the canvas, for the length of its own search.
  void lift(Wire& wire) {
    if (wire.placed) {
      field.discharge(wire.way);
      wire.placed = false;
    } else if (wire.endsOnly) {
      field.discharge(wire.fixed);
    }
    wire.endsOnly = false;
    if (!wire.way.empty()) {
      field.vacate(wire.way, wire.key);
    }
  }

  /// Charges the places no wire may be moved off, before anything is drawn:
  /// the straight run a wire leaves its source on, which the orientation of
  /// its port fixes, and its target cell. The search never sees the run,
  /// because the router lays it after the search, so a wire drawn across the
  /// run of another wire is a violation no later round can undo.
  void fixPlaces(std::vector<Wire>& wires,
                 const std::vector<std::uint32_t>& members, const Pass& pass) {
    for (const auto member : members) {
      auto& wire = wires[member];
      if (!wire.feasible || !wire.fixed.empty()) {
        continue;
      }
      const auto length = startStubOf(wire, pass.straightStart);
      const auto& source = wire.objective.source;
      const auto direction = routing::headingVector(source.heading);
      const auto steps = static_cast<std::int64_t>(length);
      if (!scene.router.contains(source.x + (steps * direction.dx),
                                 source.y + (steps * direction.dy))) {
        wire.feasible = false;
        continue;
      }
      wire.fixed = router.straightStub(source, false, length);
      // A feed can start on its own pad. Once the stub leaves that pad it
      // must stay clear of obstacles for the rest of the reserved run.
      const auto blocked = [this](const PathPoint& point) {
        return scene.obstacles.testCell(point.x, point.y);
      };
      const auto outside = std::ranges::find_if_not(wire.fixed, blocked);
      const auto slot = scene.router.index(source.x, source.y);
      if (std::any_of(outside, wire.fixed.end(), blocked) ||
          (outside == wire.fixed.end() &&
           (length > 0 ||
            (wire.resonator && !scene.boundaryFeeds.contains(slot))))) {
        wire.feasible = false;
        wire.fixed.clear();
        continue;
      }
      wire.fixed.push_back(wire.objective.target);
      if (!wire.placed) {
        field.charge(wire.fixed);
        wire.endsOnly = true;
      }
    }
  }

  /// Puts every wire of a pass down on the path of the Detail stage, before
  /// anything is searched. A wire that has a way of its own from an earlier
  /// pass, or that is down already, stays as it is.
  void seed(std::vector<Wire>& wires, const std::vector<std::uint32_t>& members,
            const Pass& pass) {
    std::uint32_t seeded = 0;
    std::uint32_t feasible = 0;
    for (const auto member : members) {
      auto& wire = wires[member];
      if (!wire.feasible) {
        continue;
      }
      ++feasible;
      if (wire.drawn || wire.placed || wire.way.empty()) {
        continue;
      }
      wire.way = seededWay(wire);
      place(wire);
      ++seeded;
    }
    say(std::format("{}: {} of {} start on the path of the Detail stage",
                    pass.name, seeded, counted(feasible, "wire")));
  }

  /// The path of the Detail stage as a way on this grid.
  ///
  /// The cells come from a grid three to four times coarser, so consecutive
  /// ones lie apart, and each pair is joined by the eight-connected steps of
  /// the line between them. In front runs the straight stub out of the
  /// source, which `fixed` holds; the seed cells the stub covers are skipped,
  /// and the way ends on the target cell. The headings are those of the
  /// steps.
  [[nodiscard]] static Path seededWay(const Wire& wire) {
    Path way;
    if (wire.fixed.size() >= 2) {
      way.assign(wire.fixed.begin(), wire.fixed.end() - 1);
    } else {
      way.push_back(wire.objective.source);
    }
    const auto& source = wire.objective.source;
    const auto covered = static_cast<double>(way.size() - 1);
    auto first = wire.way.begin();
    while (first != wire.way.end() &&
           std::hypot(static_cast<double>(first->x) - source.x,
                      static_cast<double>(first->y) - source.y) <= covered) {
      ++first;
    }
    for (auto point = first; point != wire.way.end(); ++point) {
      connect(way, *point);
    }
    connect(way, wire.objective.target);
    for (std::size_t at = 0; at + 1 < way.size(); ++at) {
      way[at].heading = headingOfStep(way[at], way[at + 1]);
      way[at].primitive = 0;
    }
    way.back().heading = wire.objective.target.heading;
    way.back().primitive = 0;
    return way;
  }

  // ------------------------------------------------------- One wire

  /// The ground of the first search of a wire: the band around its way,
  /// fenced by its two ring neighbors and their length points, and nothing
  /// priced but the length points while they are priced.
  void closeFirstSearch(std::vector<Wire>& wires,
                        const std::vector<std::uint32_t>& members,
                        const std::uint32_t slot, const Pass& pass) {
    const auto& wire = wires[members[slot]];
    const auto& before = wires[ringNeighbour(members, slot, -1)];
    const auto& after = wires[ringNeighbour(members, slot, 1)];
    buildCorridor(wire, pass.reach);
    fence(wire, {&before, &after});
    closeLengthBands(wire, {&before, &after});
    resetPrices(0);
    priceRingLengthBands(wires, members, slot);
  }

  /// One level of the relaxation: the wire `step` places round the ring
  /// released, or both ring neighbors at once.
  struct Level {
    std::uint32_t level = 0;
    /// How many wires along the ring the level has released.
    std::uint32_t reach = 0;
    std::uint32_t step = 0;
    bool both = false;
    /// Whether the level goes round the ring against the sweep.
    bool flip = false;
  };

  /// One turn of a wire.
  ///
  /// The first search offers the wire a way inside the band around the way
  /// it has, with its two ring neighbors closed by the clearance around
  /// them. When it finds none, the relaxation releases one more wire ahead
  /// at each level, along the sweep. A released wire is no obstacle, because
  /// it is drawn again later. The search at a level is fenced by the last
  /// wire released and the neighbor on the other side; the lane between the
  /// two ring neighbors is free and everything outside it priced, and the
  /// released wires are priced at growing distances, so that the way moves
  /// away from where they run. A wire that found no way at any level in the
  /// round before also tries both ring neighbors released at once, and then
  /// the levels round the ring against the sweep, with the wires of this
  /// round still released. A way found is taken; when none is found, every
  /// released wire goes back to what it was.
  ///
  /// The way of a resonator counts only when it is long enough. The meander
  /// goes in after each search, and a way without room for it counts as no
  /// way, so the relaxation goes on. When nothing comes of it, the wire keeps
  /// that way, short as it is.
  ///
  /// The band of every search lies around the way the wire has. A wire that
  /// the Detail stage left without a path has no band, so it is not searched
  /// and releases nothing, and its fixed places stay down.
  bool attempt(std::vector<Wire>& wires,
               const std::vector<std::uint32_t>& members,
               const std::uint32_t slot, const bool forward, const Pass& pass) {
    const auto total = static_cast<std::uint32_t>(members.size());
    auto& wire = wires[members[slot]];
    if (wire.way.empty()) {
      tell(std::format("wire {}{}no path of the Detail stage to search around",
                       wireId(wire), FIGURE_SEPARATOR));
      return false;
    }
    const auto& before = wires[ringNeighbour(members, slot, -1)];
    const auto& after = wires[ringNeighbour(members, slot, 1)];
    lift(wire);

    closeFirstSearch(wires, members, slot, pass);
    const bool lengthened = needsLength(wire);
    auto found = search(wire, pass.straightStart);
    const auto id = wireId(wire);
    const auto where = std::format("round {} {}", currentRound + 1,
                                   forward ? "forward" : "backward");
    // The last way found that could not be made long enough. A way found is
    // kept only when it is long enough.
    Path plain;
    std::string note;
    const auto lengthenFound = [&]() {
      note.clear();
      if (!lengthened || found.empty()) {
        return;
      }
      const auto made = lengthen(wire, found);
      note = std::string(FIGURE_SEPARATOR) + made.note;
      if (!made.reached) {
        plain = std::move(found);
        found.clear();
      }
    };
    const auto outcome = [&]() {
      if (!found.empty()) {
        return std::format("found {} cells{}", found.size(), note);
      }
      if (!note.empty()) {
        return std::format("found {} cells{}", plain.size(), note);
      }
      return std::string("no way");
    };
    lengthenFound();
    if (!found.empty()) {
      tell(std::format("wire {}{}{}{}first search{}{}", id, FIGURE_SEPARATOR,
                       where, FIGURE_SEPARATOR, FIGURE_SEPARATOR, outcome()));
    } else {
      tell(std::format("wire {}{}{}{}first search{}{}, relaxing", id,
                       FIGURE_SEPARATOR, where, FIGURE_SEPARATOR,
                       FIGURE_SEPARATOR, outcome()));
    }
    // The way of the first search that had no room for its meander, which
    // the wire keeps when the relaxation finds no way long enough.
    const Path shortWay = found.empty() ? plain : Path{};

    // The levels of the relaxation, in the order they are tried until one
    // finds a way.
    std::vector<std::pair<std::uint32_t, bool>> released;
    const auto thisRound =
        (static_cast<std::uint64_t>(sweepSerial) << 32U) | (currentRound + 1U);
    std::vector<Level> levels;
    // A level beyond the last other wire of the ring would release a wire
    // released before, so the levels stop there.
    const auto deepest = std::min(pass.maxRelaxation, total - 1);
    if (found.empty()) {
      for (std::uint32_t level = 1; total > 1 && level <= deepest; ++level) {
        const auto step = forward ? (slot + level) % total
                                  : (slot + total - (level % total)) % total;
        if (step == slot) {
          continue;
        }
        levels.push_back({.level = level, .reach = level, .step = step});
      }
      if (pass.maxRelaxation > 0 && total > 4 && wire.relaxedOut != 0 &&
          wire.relaxedOut + 1 == thisRound) {
        levels.push_back({.level = pass.maxRelaxation + 1, .both = true});
        for (std::uint32_t level = 1; level <= deepest; ++level) {
          const auto step = !forward ? (slot + level) % total
                                     : (slot + total - (level % total)) % total;
          if (step == slot) {
            continue;
          }
          levels.push_back({.level = pass.maxRelaxation + 1 + level,
                            .reach = level,
                            .step = step,
                            .flip = true});
        }
      }
    }
    // A released wire stays released for the levels after its own.
    const auto release = [&](Wire& other) {
      if (std::ranges::none_of(released, [&](const auto& entry) {
            return entry.first == other.key;
          })) {
        released.emplace_back(other.key, other.routed);
      }
      other.routed = false;
    };
    const auto letGo = [&](const Level& at) {
      if (at.both) {
        release(wires[ringNeighbour(members, slot, 1)]);
        release(wires[ringNeighbour(members, slot, -1)]);
        return;
      }
      release(wires[members[at.step]]);
    };
    // The ground of a level: its corridor, its fences and its prices. The
    // level of both neighbors keeps the prices of the level before it.
    const auto prepare = [&](const Level& at) -> std::vector<std::uint32_t> {
      if (at.both) {
        const auto& farAhead = wires[ringNeighbour(members, slot, 2)];
        const auto& farBehind = wires[ringNeighbour(members, slot, -2)];
        buildCorridor(wire, pass.reach);
        fence(wire, {&farAhead, &farBehind});
        fenceFixedPlaces(wire, wires, released);
        return {farAhead.key, farBehind.key};
      }
      const bool fwd = forward != at.flip;
      const auto& ripped = wires[members[at.step]];
      const auto& beside = fwd ? before : after;
      buildCorridor(wire, pass.reach);
      fence(wire, {&ripped, &beside});
      // Only the neighbor on the far side keeps its length point at a level.
      // The released wire is drawn again, and its length point moves with it.
      closeLengthBands(wire, {&beside});
      fenceFixedPlaces(wire, wires, released);
      priceLane(wires, members, slot, fwd, at.reach);
      priceLengthBands(wire, {&beside});
      return {ripped.key, beside.key};
    };
    for (const auto& at : levels) {
      if (!found.empty()) {
        break;
      }
      letGo(at);
      const auto closed = prepare(at);
      found = search(wire, pass.straightStart);
      lengthenFound();
      std::vector<std::string> fenced;
      fenced.reserve(closed.size());
      for (const auto key : closed) {
        fenced.push_back(wireId(wires[key]));
      }
      tell(std::format(
          "wire {}{}relax {}{}released {}{}{}fenced {}{}{}", id,
          FIGURE_SEPARATOR, at.level, FIGURE_SEPARATOR,
          at.both ? std::format("{} and {}",
                                wireId(wires[ringNeighbour(members, slot, -1)]),
                                wireId(wires[ringNeighbour(members, slot, 1)]))
                  : wireId(wires[members[at.step]]),
          at.flip ? " against the sweep" : "", FIGURE_SEPARATOR, joined(fenced),
          FIGURE_SEPARATOR, outcome()));
    }
    wire.relaxedOut = found.empty() ? thisRound : 0;

    if (found.empty()) {
      // Every released wire is exactly what it was.
      std::vector<std::string> names;
      for (const auto& [key, routed] : released) {
        wires[key].routed = routed;
        names.push_back(wireId(wires[key]));
      }
      // A resonator whose way was found but could not be made long enough
      // keeps that way, the one of the first search before one of a level:
      // it is what the wires around it see, and the wire is tried again in
      // the next round.
      if (!shortWay.empty() || !plain.empty()) {
        wire.way = shortWay.empty() ? plain : shortWay;
        wire.drawn = true;
        wire.tooShort = true;
      }
      place(wire);
      wire.routed = false;
      tell(std::format("wire {}{}{}{}no way after {}{}{} back as they "
                       "were{}",
                       id, FIGURE_SEPARATOR, where, FIGURE_SEPARATOR,
                       counted(released.size(), "relaxation"), FIGURE_SEPARATOR,
                       names.empty() ? std::string("nothing") : joined(names),
                       wire.tooShort ? std::format("{}keeps a way too short "
                                                   "for its meander",
                                                   FIGURE_SEPARATOR)
                                     : std::string{}));
      return false;
    }
    wire.way = std::move(found);
    wire.drawn = true;
    wire.routed = true;
    wire.tooShort = false;
    place(wire);
    return true;
  }

  using DiagonalOwners = std::unordered_multimap<std::uint64_t, std::uint32_t>;

  /// State shared by the refinement searches.
  struct Refinement {
    std::vector<std::uint8_t> nearBefore;
    std::vector<std::uint8_t> nearAfter;
    DiagonalOwners diagonals;
  };

  /// Visits each diagonal by its unit square and orientation.
  template <class Apply>
  void forEachDiagonal(const Path& way, const Apply& apply) const {
    for (std::size_t i = 1; i < way.size(); ++i) {
      const auto& a = way[i - 1];
      const auto& b = way[i];
      if (a.x == b.x || a.y == b.y) {
        continue;
      }
      const auto x = std::min(a.x, b.x);
      const auto y = std::min(a.y, b.y);
      const auto square =
          (static_cast<std::uint64_t>(y) * scene.router.width) + x;
      const auto key =
          (2 * square) + static_cast<unsigned>((a.x < b.x) == (a.y < b.y));
      apply(key, x, y);
    }
  }

  /// Records a wire's diagonal segments in the crossing index.
  void indexDiagonals(const Path& way, const std::uint32_t owner,
                      DiagonalOwners& diagonals) const {
    forEachDiagonal(way, [&](const std::uint64_t key, const auto, const auto) {
      diagonals.emplace(key, owner);
    });
  }

  /// Removes the old diagonal segments when a wire moves.
  void eraseDiagonals(const Wire& wire, DiagonalOwners& diagonals) const {
    forEachDiagonal(
        wire.way, [&](const std::uint64_t key, const auto, const auto) {
          const auto [first, last] = diagonals.equal_range(key);
          const auto own = std::find_if(first, last, [&](const auto& entry) {
            return entry.second == wire.key;
          });
          if (own != last) {
            diagonals.erase(own);
          }
        });
  }

  /// Visits the other wires that cross this segment outside a meeting.
  template <class Apply>
  void forEachCrossing(const std::uint64_t key, const std::uint32_t x,
                       const std::uint32_t y, const Wire& wire,
                       const std::vector<Wire>& wires,
                       const DiagonalOwners& diagonals,
                       const Apply& apply) const {
    const auto [first, last] = diagonals.equal_range(key ^ 1U);
    for (auto it = first; it != last; ++it) {
      const auto other = it->second;
      if (other != wire.key && !meetAt(wire, wires[other], x + 0.5, y + 0.5)) {
        apply(other);
      }
    }
  }

  /// Counts opposite-diagonal crossings and marks the owners of those segments.
  [[nodiscard]] std::size_t
  crossingsIn(const Path& way, const Wire& wire, const std::vector<Wire>& wires,
              const DiagonalOwners& diagonals,
              const std::span<std::uint8_t> near) const {
    std::size_t count = 0;
    forEachDiagonal(way,
                    [&](const std::uint64_t key, const auto x, const auto y) {
                      forEachCrossing(key, x, y, wire, wires, diagonals,
                                      [&](const std::uint32_t other) {
                                        ++count;
                                        near[other] = 1;
                                      });
                    });
    return count;
  }

  /// Reject extra conflicts and conflicts with a previously clear wire.
  /// A clear candidate needs no comparison with the old path.
  template <class Count>
  [[nodiscard]] static bool worsens(const Path& oldPath, const Path& candidate,
                                    Refinement& refinement,
                                    const Count& count) {
    auto& before = refinement.nearBefore;
    auto& after = refinement.nearAfter;
    std::ranges::fill(after, 0);
    const auto conflicts = count(candidate, after);
    if (conflicts == 0) {
      return false;
    }
    std::ranges::fill(before, 0);
    if (conflicts > count(oldPath, before)) {
      return true;
    }
    for (std::size_t i = 0; i < after.size(); ++i) {
      if (after[i] && !before[i]) {
        return true;
      }
    }
    return false;
  }

  /// Search and retry counts for one refinement round.
  struct Refined {
    std::uint32_t moved = 0;
    std::uint32_t pricedTried = 0;
    std::uint32_t pricedFound = 0;
    std::uint32_t roomlessTried = 0;
    std::uint32_t roomlessTaken = 0;
  };

  /// Fence the corridor before measuring the space available to the wire.
  void closeRefinement(const std::vector<Wire>& wires,
                       const std::vector<std::uint32_t>& members,
                       const std::uint32_t slot, const Pass& pass) {
    const auto total = static_cast<std::uint32_t>(members.size());
    const auto& wire = wires[members[slot]];
    const auto& before = wires[ringNeighbour(members, slot, -1)];
    const auto& after = wires[ringNeighbour(members, slot, 1)];
    buildCorridor(wire, pass.reach);
    for (std::uint32_t pair = 1;
         pair <= tuning.refinementFencePairs && pair <= total / 2; ++pair) {
      fence(wire, {&wires[ringNeighbour(members, slot,
                                        -static_cast<std::int64_t>(pair))],
                   &wires[ringNeighbour(members, slot, pair)]});
    }
    closeLengthBands(wire, {&before, &after});
    priceRoom();
    priceRingLengthBands(wires, members, slot);
  }

  /// Retry a blocked search with priced length points. Only a short resonator
  /// can benefit from a second attempt to fit its meander without room prices.
  void refineWire(std::vector<Wire>& wires,
                  const std::vector<std::uint32_t>& members,
                  const std::uint32_t slot, const bool forward,
                  const Pass& pass, Refinement& refinement, Refined& counts) {
    auto& wire = wires[members[slot]];
    if (!wire.drawn || !wire.feasible) {
      return;
    }
    const auto& had = wire.way;
    lift(wire);
    closeRefinement(wires, members, slot, pass);
    auto found = search(wire, pass.straightStart);
    std::string note;
    if (found.empty() && tuning.lengthPointRadius != 0 &&
        tuning.lengthPointPrice != 0) {
      ++counts.pricedTried;
      pricedLengthPoints = true;
      closeRefinement(wires, members, slot, pass);
      found = search(wire, pass.straightStart);
      counts.pricedFound += found.empty() ? 0U : 1U;
      note += std::format("{}length points priced", FIGURE_SEPARATOR);
    }
    if (!found.empty() && needsLength(wire)) {
      const auto fit = [&] {
        const auto made = lengthen(wire, found);
        note += made.note;
        if (!made.reached) {
          found.clear();
        }
      };
      note += FIGURE_SEPARATOR;
      fit();
      if (found.empty() && wire.tooShort && tuning.wireProximityPenalty != 0) {
        ++counts.roomlessTried;
        // Keep the corridor and length-point policy of the previous search.
        resetPrices(0);
        priceRingLengthBands(wires, members, slot);
        found = search(wire, pass.straightStart);
        note +=
            std::format("{}without the price of the room: ", FIGURE_SEPARATOR);
        if (found.empty()) {
          note += "no way";
        } else {
          fit();
          counts.roomlessTaken += found.empty() ? 0U : 1U;
        }
      }
    }
    pricedLengthPoints = false;
    bool moved = false;
    if (!found.empty() && found != had) {
      const auto spacing = [&](const Path& path, auto& near) {
        return conflictsIn(path, wire, wires, near);
      };
      const auto crossings = [&](const Path& path, auto& near) {
        return crossingsIn(path, wire, wires, refinement.diagonals, near);
      };
      if (worsens(had, found, refinement, spacing)) {
        note += std::format("{}adds a spacing conflict", FIGURE_SEPARATOR);
      } else if (!refinement.diagonals.empty() &&
                 worsens(had, found, refinement, crossings)) {
        note += std::format("{}adds a wire crossing", FIGURE_SEPARATOR);
      } else {
        moved = true;
        ++counts.moved;
        if (tuning.spacing < 1.0) {
          eraseDiagonals(wire, refinement.diagonals);
          indexDiagonals(found, wire.key, refinement.diagonals);
        }
        wire.way = std::move(found);
        wire.tooShort = false;
      }
    }
    if (report.wants(Detail::Items)) {
      tell(std::format("wire {}{}round {} {}{}refine{}{}{}", wireId(wire),
                       FIGURE_SEPARATOR, currentRound + 1,
                       forward ? "forward" : "backward", FIGURE_SEPARATOR,
                       FIGURE_SEPARATOR,
                       moved ? std::format("found {} cells", wire.way.size())
                             : std::string("kept its way"),
                       note));
    }
    place(wire);
  }

  /// The search itself, with the stubs of this pass.
  [[nodiscard]] Path search(const Wire& wire,
                            const std::uint32_t straightStart) {
    router.setParams({.startStraightLength = startStubOf(wire, straightStart),
                      .endStraightLength = 0,
                      .minRadius = BEND_RADIUS,
                      .bendPenalty = tuning.bendPenalty});
    router.attachCorridor(&corridor);
    // routeEdge() attaches a proximity of its own.
    router.attachWireProximity(&proximity);
    return router.route(wire.objective, true);
  }

  /// The straight run a wire leaves its source on, in cells: none for a
  /// resonator, which is fed on the segment between two launchers.
  [[nodiscard]] static std::uint32_t
  startStubOf(const Wire& wire, const std::uint32_t straightStart) {
    return wire.resonator ? 0U : straightStart;
  }

  // ------------------------------------------------------- The corridor

  /// A box of cells, both bounds included.
  struct Box {
    std::int64_t minX = 0;
    std::int64_t minY = 0;
    std::int64_t maxX = -1;
    std::int64_t maxY = -1;
    [[nodiscard]] bool empty() const { return maxX < minX || maxY < minY; }
  };

  /// Sets prices only where the current corridor can open cells. The box
  /// includes both terminals and every cell of the fixed stub.
  void resetPrices(const std::uint16_t price) {
    for (auto y = searchBox.minY; y <= searchBox.maxY; ++y) {
      const auto first = (y * scene.router.width) + searchBox.minX;
      std::fill_n(proximity.begin() + first,
                  searchBox.maxX - searchBox.minX + 1, price);
    }
  }

  /// The box of the way, the source, the target and the fixed places of a
  /// wire, grown by a reach and cut to the grid.
  [[nodiscard]] Box boxOf(const Wire& wire, const std::uint32_t reach) const {
    Box box{.minX = std::numeric_limits<std::int64_t>::max(),
            .minY = std::numeric_limits<std::int64_t>::max(),
            .maxX = std::numeric_limits<std::int64_t>::min(),
            .maxY = std::numeric_limits<std::int64_t>::min()};
    const auto stretch = [&box](const PathPoint& point) {
      box.minX = std::min(box.minX, static_cast<std::int64_t>(point.x));
      box.maxX = std::max(box.maxX, static_cast<std::int64_t>(point.x));
      box.minY = std::min(box.minY, static_cast<std::int64_t>(point.y));
      box.maxY = std::max(box.maxY, static_cast<std::int64_t>(point.y));
    };
    for (const auto& point : wire.way) {
      stretch(point);
    }
    stretch(wire.objective.source);
    stretch(wire.objective.target);
    for (const auto& point : wire.fixed) {
      stretch(point);
    }
    const auto grown = static_cast<std::int64_t>(reach);
    box.minX = std::max<std::int64_t>(0, box.minX - grown);
    box.minY = std::max<std::int64_t>(0, box.minY - grown);
    box.maxX = std::min<std::int64_t>(scene.router.width - 1, box.maxX + grown);
    box.maxY =
        std::min<std::int64_t>(scene.router.height - 1, box.maxY + grown);
    return box;
  }

  /// The cells a search may enter: the free cells within `reach` steps of
  /// the way of the wire, eight neighbors to a step, through free cells. The
  /// band follows the way and does not reach around an obstacle. It knows
  /// nothing of other wires; fence() closes them.
  ///
  /// The band cannot leave the box of the way grown by the reach, so the
  /// growth works on that box alone, a layer at a time, on 64 cells to a
  /// word: each layer is the last one widened by a cell each way, on the free
  /// cells not taken yet.
  void buildCorridor(const Wire& wire, const std::uint32_t reach) {
    corridor.fill(true);
    if (wire.way.empty()) {
      return;
    }
    searchBox = boxOf(wire, reach);
    const auto& box = searchBox;
    const auto width = static_cast<std::int64_t>(scene.router.width);
    const auto bx0 = box.minX;
    const auto by0 = box.minY;
    const auto bw = box.maxX - box.minX + 1;
    const auto bh = box.maxY - box.minY + 1;
    const auto words = static_cast<std::size_t>((bw + 63) / 64);
    const auto rows = static_cast<std::size_t>(bh);
    auto& freeBits = bandWords.free;
    auto& taken = bandWords.taken;
    auto& front = bandWords.front;
    auto& next = bandWords.next;
    auto& frontLo = bandWords.frontLo;
    auto& frontHi = bandWords.frontHi;
    auto& nextLo = bandWords.nextLo;
    auto& nextHi = bandWords.nextHi;
    freeBits.assign(rows * words, 0);
    taken.assign(rows * words, 0);
    front.assign(rows * words, 0);
    next.assign(rows * words, 0);
    frontLo.assign(rows, std::numeric_limits<std::int64_t>::max());
    frontHi.assign(rows, -1);
    nextLo.assign(rows, std::numeric_limits<std::int64_t>::max());
    nextHi.assign(rows, -1);
    const auto lastMask = (bw % 64) == 0
                              ? ~std::uint64_t{0}
                              : ((std::uint64_t{1} << (bw % 64)) - 1);
    // The free cells of the box, a row of words at a time.
    const auto& source = scene.blocked.words();
    for (std::size_t y = 0; y < rows; ++y) {
      const auto first = static_cast<std::size_t>(
          ((by0 + static_cast<std::int64_t>(y)) * width) + bx0);
      const auto q = first >> 6U;
      const auto r = static_cast<unsigned>(first & 63U);
      for (std::size_t w = 0; w < words; ++w) {
        const auto lo = q + w < source.size() ? source[q + w] : 0;
        const auto hi = q + w + 1 < source.size() ? source[q + w + 1] : 0;
        const auto closed = r == 0 ? lo : ((lo >> r) | (hi << (64U - r)));
        freeBits[(y * words) + w] =
            ~closed & (w + 1 == words ? lastMask : ~std::uint64_t{0});
      }
    }
    // Layer zero: the free cells of the way.
    std::int64_t r0 = std::numeric_limits<std::int64_t>::max();
    std::int64_t r1 = -1;
    for (const auto& point : wire.way) {
      const auto x = static_cast<std::int64_t>(point.x) - bx0;
      const auto y = static_cast<std::int64_t>(point.y) - by0;
      if (x < 0 || y < 0 || x >= bw || y >= bh) {
        continue;
      }
      const auto w = static_cast<std::size_t>(x >> 6);
      const auto bit = std::uint64_t{1} << static_cast<unsigned>(x & 63);
      const auto at = (static_cast<std::size_t>(y) * words) + w;
      if ((freeBits[at] & bit) == 0 || (taken[at] & bit) != 0) {
        continue;
      }
      taken[at] |= bit;
      front[at] |= bit;
      auto& lo = frontLo[static_cast<std::size_t>(y)];
      auto& hi = frontHi[static_cast<std::size_t>(y)];
      lo = std::min(lo, static_cast<std::int64_t>(w));
      hi = std::max(hi, static_cast<std::int64_t>(w));
      r0 = std::min(r0, y);
      r1 = std::max(r1, y);
    }
    const auto lastWord = static_cast<std::int64_t>(words);
    for (std::uint32_t layer = 0; layer < reach && r1 >= r0; ++layer) {
      std::int64_t n0 = std::numeric_limits<std::int64_t>::max();
      std::int64_t n1 = -1;
      for (auto y = std::max<std::int64_t>(0, r0 - 1);
           y <= std::min<std::int64_t>(bh - 1, r1 + 1); ++y) {
        std::int64_t lo = std::numeric_limits<std::int64_t>::max();
        std::int64_t hi = -1;
        for (auto yy = y - 1; yy <= y + 1; ++yy) {
          if (yy < r0 || yy > r1 || yy < 0 || yy >= bh ||
              frontHi[static_cast<std::size_t>(yy)] < 0) {
            continue;
          }
          lo = std::min(lo, frontLo[static_cast<std::size_t>(yy)] - 1);
          hi = std::max(hi, frontHi[static_cast<std::size_t>(yy)] + 1);
        }
        lo = std::max<std::int64_t>(lo, 0);
        hi = std::min<std::int64_t>(hi, lastWord - 1);
        for (auto w = lo; w <= hi; ++w) {
          std::uint64_t grown = 0;
          for (auto yy = y - 1; yy <= y + 1; ++yy) {
            if (yy < r0 || yy > r1 || yy < 0 || yy >= bh) {
              continue;
            }
            const auto row = std::span<const std::uint64_t>(front).subspan(
                static_cast<std::size_t>(yy) * words, words);
            const auto at = static_cast<std::size_t>(w);
            const auto f = row[at];
            const auto fl = w > 0 ? row[at - 1] : 0;
            const auto fr = w + 1 < lastWord ? row[at + 1] : 0;
            grown |= f | (f << 1U) | (f >> 1U) | (fl >> 63U) | (fr << 63U);
          }
          const auto at = (static_cast<std::size_t>(y) * words) +
                          static_cast<std::size_t>(w);
          const auto fresh = grown & freeBits[at] & ~taken[at];
          if (fresh != 0) {
            next[at] = fresh;
            taken[at] |= fresh;
            nextLo[static_cast<std::size_t>(y)] =
                std::min(nextLo[static_cast<std::size_t>(y)], w);
            nextHi[static_cast<std::size_t>(y)] =
                std::max(nextHi[static_cast<std::size_t>(y)], w);
            n0 = std::min(n0, y);
            n1 = std::max(n1, y);
          }
        }
      }
      // The new layer is the front; the old one is cleared where it lay.
      for (auto y = r0; y <= r1; ++y) {
        const auto yy = static_cast<std::size_t>(y);
        for (auto w = frontLo[yy]; w <= frontHi[yy]; ++w) {
          front[(yy * words) + static_cast<std::size_t>(w)] = 0;
        }
        frontLo[yy] = std::numeric_limits<std::int64_t>::max();
        frontHi[yy] = -1;
      }
      std::swap(front, next);
      std::swap(frontLo, nextLo);
      std::swap(frontHi, nextHi);
      r0 = n0;
      r1 = n1;
    }
    // The band opens its cells of the corridor a word at a time.
    for (std::size_t y = 0; y < rows; ++y) {
      const auto rowFirst = static_cast<std::size_t>(
          ((by0 + static_cast<std::int64_t>(y)) * width) + bx0);
      for (std::size_t w = 0; w < words; ++w) {
        const auto bits = taken[(y * words) + w];
        if (bits != 0) {
          corridor.clearMasked(rowFirst + (w * 64U), bits);
        }
      }
    }
    openFixedPlaces(wire);
  }

  /// The fixed places of a wire are always open to its own search.
  void openFixedPlaces(const Wire& wire) {
    for (const auto& point : wire.fixed) {
      if (point.x < scene.router.width && point.y < scene.router.height) {
        corridor.setCell(point.x, point.y, false);
      }
    }
  }

  /// Fences a search in: the ways and fixed places of these wires, with the
  /// clearance around them, are closed to it.
  void fence(const Wire& wire, std::initializer_list<const Wire*> others) {
    for (const Wire* const other : others) {
      if (other == &wire) {
        continue;
      }
      closeRoomOf(wire, *other, other->way);
      closeRoomOf(wire, *other, other->fixed);
    }
    openFixedPlaces(wire);
  }

  /// Keeps the fixed places and the arrival of the released wires closed
  /// while everything else of them may be crossed.
  void fenceFixedPlaces(
      const Wire& wire, const std::vector<Wire>& wires,
      const std::vector<std::pair<std::uint32_t, bool>>& released) {
    for (const auto& [key, routed] : released) {
      closeRoomOf(wire, wires[key], wires[key].fixed);
      closeArrivalBox(wire, wires[key]);
    }
    openFixedPlaces(wire);
  }

  /// Closes the run another wire arrives at its target on, as a rectangle:
  /// from the target back against its arrival heading as far as the straight
  /// run of a port band, one clearance to either side. The disc of the
  /// clearance around the target cell alone leaves the corners at the outer
  /// end of the run open, and a way that cuts them keeps the other wire from
  /// turning into its run. Nothing is closed where the two wires may meet.
  void closeArrivalBox(const Wire& wire, const Wire& other) {
    if (!other.feasible || couldMeet(wire, other)) {
      return;
    }
    const auto& end = other.objective.target;
    const auto v = routing::headingVector(end.heading);
    if (v.dx == 0 && v.dy == 0) {
      return;
    }
    const std::int64_t dirX = -v.dx;
    const std::int64_t dirY = -v.dy;
    const bool diagonal = v.dx != 0 && v.dy != 0;
    const auto length =
        diagonal ? tuning.approachDiagonal : tuning.approachAxial;
    // One clearance across, in steps of the perpendicular: a diagonal step
    // across is the square root of two cells long.
    const auto half = static_cast<std::int64_t>(
        diagonal ? std::ceil(static_cast<double>(tuning.clearance) /
                             std::numbers::sqrt2)
                 : static_cast<double>(tuning.clearance));
    const std::int64_t perpX = -dirY;
    const std::int64_t perpY = dirX;
    const auto width = static_cast<std::int64_t>(scene.router.width);
    const auto height = static_cast<std::int64_t>(scene.router.height);
    const auto strip = [&](const std::int64_t cx, const std::int64_t cy) {
      for (std::int64_t t = -half; t <= half; ++t) {
        const auto x = cx + (t * perpX);
        const auto y = cy + (t * perpY);
        if (x < 0 || y < 0 || x >= width || y >= height) {
          continue;
        }
        corridor.set(static_cast<std::size_t>((y * width) + x), true);
      }
    };
    std::int64_t prevY = end.y;
    for (std::uint32_t k = 0; k <= length; ++k) {
      const auto cx = static_cast<std::int64_t>(end.x) + (dirX * k);
      const auto cy = static_cast<std::int64_t>(end.y) + (dirY * k);
      // A diagonal strip touches the one before only at corners; the cell
      // that joins them closes the gap.
      if (diagonal && k > 0) {
        strip(cx, prevY);
      }
      strip(cx, cy);
      prevY = cy;
    }
  }

  /// Closes the clearance around some cells of another wire, its way or its
  /// fixed places, except where the two wires meet.
  void closeRoomOf(const Wire& wire, const Wire& other, const Path& cells) {
    if (cells.empty()) {
      return;
    }
    const auto width = static_cast<std::int64_t>(scene.router.width);
    const auto height = static_cast<std::int64_t>(scene.router.height);
    if (!couldMeet(wire, other)) {
      alongDisc(scene.router, cells, field.clearanceStencil(),
                [&](const std::int64_t x, const std::int64_t y) {
                  corridor.set(static_cast<std::size_t>((y * width) + x), true);
                });
      return;
    }
    // Where the two may meet, a cell stays open only when every pair it forms
    // with a cell of the other wire within the rule meets, judged at the
    // middle of the pair as conflictsIn() judges a laid way.
    for (const auto& point : cells) {
      for (const auto& [dx, dy] : field.clearanceStencil().full) {
        const auto x = static_cast<std::int64_t>(point.x) + dx;
        const auto y = static_cast<std::int64_t>(point.y) + dy;
        if (x < 0 || y < 0 || x >= width || y >= height) {
          continue;
        }
        const auto cell = static_cast<std::size_t>((y * width) + x);
        if (!field.holds(cell, other.key) &&
            meetAt(wire, other, static_cast<double>(point.x) + (0.5 * dx),
                   static_cast<double>(point.y) + (0.5 * dy))) {
          continue;
        }
        corridor.set(cell, true);
      }
    }
  }

  /// Whether two wires meet anywhere: a terminal of one within the clearance
  /// of a terminal of the other.
  [[nodiscard]] bool couldMeet(const Wire& one, const Wire& two) const {
    const auto link = static_cast<double>(tuning.clearance);
    for (const auto* const a : {&one.objective.source, &one.objective.target}) {
      for (const auto* const b :
           {&two.objective.source, &two.objective.target}) {
        if (std::hypot(static_cast<double>(a->x) - b->x,
                       static_cast<double>(a->y) - b->y) <= link) {
          return true;
        }
      }
    }
    return false;
  }

  /// Whether two wires meet at a place, so that the rule does not bind
  /// there: a terminal of one lies within the clearance of a terminal of the
  /// other, and the place lies within one and a half clearances of either.
  /// Two ports that close together are reached by two wires whose approaches
  /// converge, and no arrangement holds them apart. This is the exemption of
  /// the design-rule check.
  [[nodiscard]] bool meetAt(const Wire& one, const Wire& two, const double x,
                            const double y) const {
    const auto link = static_cast<double>(tuning.clearance);
    const auto reach = 1.5 * link;
    for (const auto* const a : {&one.objective.source, &one.objective.target}) {
      for (const auto* const b :
           {&two.objective.source, &two.objective.target}) {
        if (std::hypot(static_cast<double>(a->x) - b->x,
                       static_cast<double>(a->y) - b->y) > link) {
          continue;
        }
        if (std::hypot(x - a->x, y - a->y) <= reach ||
            std::hypot(x - b->x, y - b->y) <= reach) {
          return true;
        }
      }
    }
    return false;
  }

  /// How many cells of a way lie within the wire spacing of another wire.
  ///
  /// The wire itself is off the canvas when this runs. The field says which
  /// cells another wire guards, by the whole cells of the clearance; a cell
  /// it guards is a fail only when the copper of the other wire lies within
  /// the rule itself, in cells of the smaller cell side, and the two wires
  /// do not meet there. That is the test of the design-rule check. With
  /// `near`, mark all conflicting wires. Otherwise stop at the first conflict.
  [[nodiscard]] std::uint32_t
  conflictsIn(const Path& way, const Wire& wire, const std::vector<Wire>& wires,
              const std::span<std::uint8_t> near = {}) {
    const auto width = static_cast<std::int64_t>(scene.router.width);
    const auto height = static_cast<std::int64_t>(scene.router.height);
    const auto limit = tuning.spacing * tuning.spacing;
    std::uint32_t found = 0;
    for (const auto& point : way) {
      if (point.x >= scene.router.width || point.y >= scene.router.height) {
        continue;
      }
      const auto cell =
          (static_cast<std::size_t>(point.y) * scene.router.width) + point.x;
      if (!field.guarded(cell)) {
        continue;
      }
      bool close = false;
      for (const auto& [dx, dy] : field.clearanceStencil().full) {
        if (static_cast<double>((dx * dx) + (dy * dy)) > limit) {
          continue;
        }
        const auto x = static_cast<std::int64_t>(point.x) + dx;
        const auto y = static_cast<std::int64_t>(point.y) + dy;
        if (x < 0 || y < 0 || x >= width || y >= height) {
          continue;
        }
        const auto neighbor = static_cast<std::size_t>((y * width) + x);
        const auto conflicts = [&](const std::uint32_t owner) {
          return owner != wire.key && wires[owner].drawn &&
                 !meetAt(wire, wires[owner],
                         0.5 * static_cast<double>(point.x + x),
                         0.5 * static_cast<double>(point.y + y));
        };
        if (near.empty()) {
          if (field.anyOwner(neighbor, conflicts)) {
            return 1;
          }
        } else {
          field.forEachOwner(neighbor, [&](const std::uint32_t owner) {
            if (conflicts(owner)) {
              close = true;
              near[owner] = 1;
            }
          });
        }
      }
      found += close ? 1U : 0U;
    }
    return found;
  }

  /// The disc of a whole number of cells, built once per radius.
  [[nodiscard]] const Stencil& stencilFor(const std::uint32_t radius) {
    const auto found = stencils.find(radius);
    if (found != stencils.end()) {
      return found->second;
    }
    return stencils
        .emplace(radius, grid::stencilOf(radius, static_cast<double>(radius)))
        .first->second;
  }

  // ------------------------------------------------------- Length points

  /// The length band of a resonator: the stretch of its way where the way
  /// left to the qubit lies within `lengthPointBand` of the target length,
  /// as cell indices, and the cell nearest the target length.
  ///
  /// The coupler goes in near the length point, so a neighbor that runs
  /// there takes the room the coupler needs. The length is measured as the
  /// sampler renders a drawn way, and along the polyline of the cells of a
  /// seeded one, backwards from the target end. A way shorter than the near
  /// end of the band collapses the band onto the point.
  struct LengthMarks {
    bool valid = false;
    std::size_t lo = 0;
    std::size_t pt = 0;
    std::size_t hi = 0;
  };

  [[nodiscard]] LengthMarks lengthMarksOf(const Wire& wire) const {
    LengthMarks marks;
    if (!wire.resonator || wire.way.size() < 2) {
      return marks;
    }
    const auto& way = wire.way;
    std::vector<double> at(way.size(), 0.0);
    if (wire.drawn) {
      Path copy = way;
      std::vector<routing::PathSegment> segments;
      std::ignore = routing::samplePath(*primitives, copy, copy.front(),
                                        segments, tuning.cellSize);
      const auto indices = routing::segmentCellIndices(way, segments);
      std::vector<double> known(way.size(), -1.0);
      for (std::size_t k = 0; k < segments.size(); ++k) {
        for (std::size_t i = 0; i < indices[k].size(); ++i) {
          if (indices[k][i] < way.size()) {
            known[indices[k][i]] = segments[k].lengthAt[i];
          }
        }
      }
      // The cells an arc sweeps carry no length of their own; they take the
      // last length known before them.
      double last = 0.0;
      for (std::size_t r = 0; r < way.size(); ++r) {
        if (known[r] >= 0.0) {
          last = known[r];
        }
        at[r] = last;
      }
    } else {
      for (std::size_t r = 1; r < way.size(); ++r) {
        at[r] = at[r - 1] +
                std::hypot((static_cast<double>(way[r].x) - way[r - 1].x) *
                               tuning.cellSize.x(),
                           (static_cast<double>(way[r].y) - way[r - 1].y) *
                               tuning.cellSize.y());
      }
    }
    const double overall = at.back();
    const double wanted = std::max(0.0, tuning.targetLength - wire.anchorGap);
    const double low = wanted * (1.0 - tuning.lengthPointBand);
    const double high = wanted * (1.0 + tuning.lengthPointBand);
    std::size_t lo = way.size();
    std::size_t hi = 0;
    double nearest = std::numeric_limits<double>::max();
    for (std::size_t r = 0; r < way.size(); ++r) {
      const double left = overall - at[r];
      if (left >= low && left <= high) {
        lo = std::min(lo, r);
        hi = std::max(hi, r);
      }
      const double off = std::abs(left - wanted);
      if (off < nearest) {
        nearest = off;
        marks.pt = r;
      }
    }
    if (lo == way.size()) {
      lo = marks.pt;
      hi = marks.pt;
    }
    marks.lo = lo;
    marks.hi = hi;
    marks.valid = true;
    return marks;
  }

  /// The least distance from a cell to any cell of a way.
  [[nodiscard]] static double distanceToWay(const PathPoint& cell,
                                            const Path& way) {
    double least = std::numeric_limits<double>::max();
    for (const auto& at : way) {
      least = std::min(least, std::hypot(static_cast<double>(cell.x) - at.x,
                                         static_cast<double>(cell.y) - at.y));
    }
    return least;
  }

  /// Hands `apply` the length band of every neighbor in `others`, with the
  /// neighbor: the band of a resonator neighbor, and for a plain neighbor of
  /// a routed resonator the stretch of its way beside the band of the
  /// resonator. A neighbor gets one band at most.
  template <typename Apply>
  void forEachLengthBand(const Wire& wire,
                         std::initializer_list<const Wire*> others,
                         const Apply& apply) {
    for (const Wire* const other : others) {
      if (other == nullptr || other == &wire || other->way.empty()) {
        continue;
      }
      if (other->resonator) {
        const auto marks = lengthMarksOf(*other);
        if (marks.valid) {
          apply(*other,
                Path(other->way.begin() + static_cast<std::ptrdiff_t>(marks.lo),
                     other->way.begin() +
                         static_cast<std::ptrdiff_t>(marks.hi + 1)));
        }
        continue;
      }
      if (!wire.resonator) {
        continue;
      }
      const auto marks = lengthMarksOf(wire);
      if (!marks.valid) {
        continue;
      }
      const auto& lo = wire.way[marks.lo];
      const auto& hi = wire.way[marks.hi];
      std::size_t atLo = 0;
      std::size_t atHi = 0;
      double bestLo = std::numeric_limits<double>::max();
      double bestHi = std::numeric_limits<double>::max();
      for (std::size_t n = 0; n < other->way.size(); ++n) {
        const auto& cell = other->way[n];
        const auto dLo = std::hypot(static_cast<double>(cell.x) - lo.x,
                                    static_cast<double>(cell.y) - lo.y);
        const auto dHi = std::hypot(static_cast<double>(cell.x) - hi.x,
                                    static_cast<double>(cell.y) - hi.y);
        if (dLo < bestLo) {
          bestLo = dLo;
          atLo = n;
        }
        if (dHi < bestHi) {
          bestHi = dHi;
          atHi = n;
        }
      }
      const auto from = std::min(atLo, atHi);
      const auto to = std::max(atLo, atHi);
      apply(*other,
            Path(other->way.begin() + static_cast<std::ptrdiff_t>(from),
                 other->way.begin() + static_cast<std::ptrdiff_t>(to + 1)));
    }
  }

  /// The cells of a length band that hold the search of `wire` off: the band
  /// without the cells near the two ends and the fixed places of the wire,
  /// which the wire has to reach whatever the band says.
  [[nodiscard]] Path bandCellsFor(const Wire& wire, const Path& cells,
                                  const std::uint32_t k) const {
    const double guard = std::max(static_cast<double>(k) + 2.0,
                                  1.5 * static_cast<double>(tuning.clearance));
    const auto nearAnEnd = [&](const PathPoint& cell) {
      for (const auto* const end :
           {&wire.objective.source, &wire.objective.target}) {
        if (std::hypot(static_cast<double>(cell.x) - end->x,
                       static_cast<double>(cell.y) - end->y) <= guard) {
          return true;
        }
      }
      return !wire.fixed.empty() && distanceToWay(cell, wire.fixed) <= guard;
    };
    Path kept;
    kept.reserve(cells.size());
    for (const auto& cell : cells) {
      if (!nearAnEnd(cell)) {
        kept.push_back(cell);
      }
    }
    return kept;
  }

  /// Closes a length band of another wire by the length-point clearance,
  /// except where the two wires meet.
  void closeBandCells(const Wire& wire, const Wire& other, const Path& cells,
                      const std::uint32_t k) {
    const Path kept = bandCellsFor(wire, cells, k);
    if (kept.empty()) {
      return;
    }
    const auto& stencil = stencilFor(k);
    const auto width = static_cast<std::int64_t>(scene.router.width);
    const bool meeting = couldMeet(wire, other);
    alongDisc(scene.router, kept, stencil,
              [&](const std::int64_t x, const std::int64_t y) {
                const auto cell = static_cast<std::size_t>((y * width) + x);
                if (meeting && !field.holds(cell, other.key) &&
                    meetAt(wire, other, static_cast<double>(x),
                           static_cast<double>(y))) {
                  return;
                }
                corridor.set(cell, true);
              });
  }

  /// The length-point clearance of one search: the band of every neighbor in
  /// `others` closed by the clearance, unless the bands are priced. The fixed
  /// places of the wire are opened again afterwards.
  void closeLengthBands(const Wire& wire,
                        std::initializer_list<const Wire*> others) {
    const auto k = tuning.lengthPointRadius;
    if (k == 0) {
      return;
    }
    if (!pricedLengthPoints) {
      forEachLengthBand(wire, others,
                        [&](const Wire& other, const Path& cells) {
                          closeBandCells(wire, other, cells, k);
                        });
    }
    openFixedPlaces(wire);
  }

  /// The priced length-point clearance of one search: the cells that
  /// closeLengthBands() would close, priced on top of what the price field
  /// holds. It runs after the field is laid. A cell within a quarter of the
  /// clearance of the band costs the full price, within a half three
  /// quarters of it, within three quarters half of it, within the clearance a
  /// quarter, clamped at CEILING.
  void priceLengthBands(const Wire& wire,
                        std::initializer_list<const Wire*> others) {
    const auto k = tuning.lengthPointRadius;
    if (k == 0 || !pricedLengthPoints || tuning.lengthPointPrice == 0) {
      return;
    }
    forEachLengthBand(wire, others, [&](const Wire& other, const Path& cells) {
      priceBandCells(wire, other, cells, k);
    });
  }

  /// Price each neighbor once. Both directions reach the same opposite wire
  /// on an even ring.
  void priceRingLengthBands(const std::vector<Wire>& wires,
                            const std::vector<std::uint32_t>& members,
                            const std::uint32_t slot) {
    if (!pricedLengthPoints) {
      return;
    }
    const auto& wire = wires[members[slot]];
    const std::int64_t pairs =
        std::min(tuning.lengthPointPairs,
                 static_cast<std::uint32_t>(members.size() / 2));
    for (std::int64_t pair = 1; pair <= pairs; ++pair) {
      const auto left = ringNeighbour(members, slot, -pair);
      const auto right = ringNeighbour(members, slot, pair);
      priceLengthBands(wire,
                       {&wires[left], left == right ? nullptr : &wires[right]});
    }
  }

  void priceBandCells(const Wire& wire, const Wire& other, const Path& cells,
                      const std::uint32_t k) {
    const auto price = tuning.lengthPointPrice;
    const Path kept = bandCellsFor(wire, cells, k);
    if (kept.empty()) {
      return;
    }
    const auto width = static_cast<std::int64_t>(scene.router.width);
    const auto height = static_cast<std::int64_t>(scene.router.height);
    const auto reach = static_cast<std::int64_t>(k);
    std::int64_t minX = width;
    std::int64_t minY = height;
    std::int64_t maxX = -1;
    std::int64_t maxY = -1;
    for (const auto& point : kept) {
      minX = std::min<std::int64_t>(minX, point.x);
      minY = std::min<std::int64_t>(minY, point.y);
      maxX = std::max<std::int64_t>(maxX, point.x);
      maxY = std::max<std::int64_t>(maxY, point.y);
    }
    minX = std::max<std::int64_t>(0, minX - reach);
    minY = std::max<std::int64_t>(0, minY - reach);
    maxX = std::min<std::int64_t>(width - 1, maxX + reach);
    maxY = std::min<std::int64_t>(height - 1, maxY + reach);
    const auto boxWidth = maxX - minX + 1;
    const auto boxHeight = maxY - minY + 1;
    // How many of the nested discs each cell of the box lies in: the discs go
    // from the widest to the narrowest, and every disc a cell lies in writes
    // its own count, so the last write is the count of them all.
    std::vector<std::uint8_t> depth(
        static_cast<std::size_t>(boxWidth * boxHeight), 0);
    for (std::uint32_t step = 1; step <= LENGTH_POINT_PRICE_STEPS; ++step) {
      const auto radius = std::max<std::uint32_t>(
          1U, (k * (LENGTH_POINT_PRICE_STEPS - step + 1U)) /
                  LENGTH_POINT_PRICE_STEPS);
      alongDisc(scene.router, kept, stencilFor(radius),
                [&](const std::int64_t x, const std::int64_t y) {
                  if (x < minX || y < minY || x > maxX || y > maxY) {
                    return;
                  }
                  depth[static_cast<std::size_t>(((y - minY) * boxWidth) +
                                                 (x - minX))] =
                      static_cast<std::uint8_t>(step);
                });
    }
    const bool meeting = couldMeet(wire, other);
    for (std::int64_t y = minY; y <= maxY; ++y) {
      for (std::int64_t x = minX; x <= maxX; ++x) {
        const auto steps = depth[static_cast<std::size_t>(
            ((y - minY) * boxWidth) + (x - minX))];
        if (steps == 0) {
          continue;
        }
        const auto cell = static_cast<std::size_t>((y * width) + x);
        if (meeting && !field.holds(cell, other.key) &&
            meetAt(wire, other, static_cast<double>(x),
                   static_cast<double>(y))) {
          continue;
        }
        const auto add = (price * static_cast<std::uint32_t>(steps)) /
                         LENGTH_POINT_PRICE_STEPS;
        auto& priced = proximity[cell];
        priced = static_cast<std::uint16_t>(std::min<std::uint32_t>(
            CEILING, static_cast<std::uint32_t>(priced) + add));
      }
    }
  }

  // ------------------------------------------------------- The lane

  /// The wire `k` places along the ring from `members[slot]`, `k` negative
  /// for the places before it. The ring is closed, so the places wrap.
  [[nodiscard]] static std::uint32_t
  ringNeighbour(const std::vector<std::uint32_t>& members,
                const std::uint32_t slot, const std::int64_t k) {
    const auto total = static_cast<std::int64_t>(members.size());
    const auto at =
        (((static_cast<std::int64_t>(slot) + k) % total) + total) % total;
    return members[static_cast<std::size_t>(at)];
  }

  /// The prices of a relaxation level.
  ///
  /// The lane is the closed polygon from the source of the wire along the
  /// way of the neighbor before it, to the target of the wire, and back along
  /// the way of the neighbor after it. Every cell outside the lane is priced;
  /// nothing is forbidden, so a wire that has to leave its lane may.
  ///
  /// The released wires are priced at growing distances, one clearance more
  /// per level, so that a way moves away from where they run rather than over
  /// it. And the approaches of the wires around this one cost ten times the
  /// price: a released wire may be crossed, but the straight run it leaves
  /// its source on and the run it arrives on are the two places it cannot be
  /// drawn elsewhere, and a way through either takes them for good.
  void priceLane(const std::vector<Wire>& wires,
                 const std::vector<std::uint32_t>& members,
                 const std::uint32_t slot, const bool forward,
                 const std::uint32_t level) {
    const auto total = static_cast<std::uint32_t>(members.size());
    const auto& wire = wires[members[slot]];
    const auto& before = wires[ringNeighbour(members, slot, -1)];
    const auto& after = wires[ringNeighbour(members, slot, 1)];
    const auto price = tuning.wireProximityPenalty;
    resetPrices(price);
    fillLane(wire.way, before.way, after.way, price);

    const auto neighbour =
        forward ? (slot + 1) % total : (slot + total - 1) % total;
    for (std::uint32_t step = 0; step <= level; ++step) {
      const auto at = forward ? (neighbour + step) % total
                              : (neighbour + total - step) % total;
      stampDisc(wires[members[at]].way, (step + 1) * tuning.clearance, price);
    }

    const auto strong =
        static_cast<std::uint16_t>(std::min<std::uint32_t>(127U, 10U * price));
    std::vector<std::uint32_t> around{before.key, after.key};
    for (std::uint32_t step = 0; step <= level; ++step) {
      const auto at = forward ? (neighbour + step) % total
                              : (neighbour + total - step) % total;
      around.push_back(wires[members[at]].key);
    }
    std::ranges::sort(around);
    const auto twice = std::ranges::unique(around);
    around.erase(twice.begin(), twice.end());
    for (const auto key : around) {
      if (key != wire.key) {
        priceApproaches(wires[key], strong);
      }
    }
  }

  /// Frees the lane of its price, by a scanline fill of its polygon. A way
  /// without cells or a polygon of fewer than three corners leaves the whole
  /// grid priced.
  void fillLane(const Path& current, const Path& before, const Path& after,
                const std::uint16_t outside) {
    if (current.empty() || outside == 0) {
      return;
    }
    std::vector<std::pair<double, double>> polygon;
    polygon.reserve(before.size() + after.size() + 2);
    const auto add = [&polygon](const PathPoint& point) {
      polygon.emplace_back(static_cast<double>(point.x) + 0.5,
                           static_cast<double>(point.y) + 0.5);
    };
    add(current.front());
    for (const auto& point : before) {
      add(point);
    }
    add(current.back());
    for (const auto& point : std::ranges::reverse_view(after)) {
      add(point);
    }
    if (polygon.size() < 3) {
      return;
    }
    double minY = polygon.front().second;
    double maxY = minY;
    for (const auto& [x, y] : polygon) {
      minY = std::min(minY, y);
      maxY = std::max(maxY, y);
    }
    const auto height = static_cast<std::int64_t>(scene.router.height);
    const auto width = static_cast<std::int64_t>(scene.router.width);
    const auto firstRow =
        std::max<std::int64_t>(0, static_cast<std::int64_t>(std::floor(minY)));
    const auto lastRow = std::min<std::int64_t>(
        height - 1, static_cast<std::int64_t>(std::ceil(maxY)));
    std::vector<std::vector<double>> byRow(
        static_cast<std::size_t>(lastRow - firstRow + 1));
    for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size();
         j = i++) {
      const auto [xi, yi] = polygon[i];
      const auto [xj, yj] = polygon[j];
      const auto first =
          std::max(firstRow, static_cast<std::int64_t>(std::min(yi, yj) - 0.5));
      const auto end = std::min(
          lastRow + 1, static_cast<std::int64_t>(std::max(yi, yj) - 0.5));
      for (auto y = first; y < end; ++y) {
        const auto scan = static_cast<double>(y) + 0.5;
        byRow[static_cast<std::size_t>(y - firstRow)].push_back(
            xi + ((scan - yi) * (xj - xi) / (yj - yi)));
      }
    }
    for (auto y = firstRow; y <= lastRow; ++y) {
      auto& crossings = byRow[static_cast<std::size_t>(y - firstRow)];
      std::ranges::sort(crossings);
      for (std::size_t at = 0; at + 1 < crossings.size(); at += 2) {
        const auto from = std::max<std::int64_t>(
            0, static_cast<std::int64_t>(std::ceil(crossings[at] - 0.5)));
        const auto to = std::min<std::int64_t>(
            width - 1,
            static_cast<std::int64_t>(std::floor(crossings[at + 1] - 0.5)));
        for (std::int64_t x = from; x <= to; ++x) {
          proximity[static_cast<std::size_t>((y * width) + x)] = 0;
        }
      }
    }
  }

  /// Two chamfer passes measure the Chebyshev distance to the nearest wall.
  /// A breadth-first search from its local maxima measures the distance back
  /// to the middle through open cells. Prices rise toward the walls.
  void priceRoom() {
    const auto price = tuning.wireProximityPenalty;
    resetPrices(price);
    if (price == 0 || searchBox.empty()) {
      return;
    }
    // Include a closed border so all eight neighbors of an interior cell
    // lie in the box. At the grid edge the outermost cells form the border.
    const auto lowX = std::max<std::int64_t>(0, searchBox.minX - 1);
    const auto lowY = std::max<std::int64_t>(0, searchBox.minY - 1);
    const auto highX =
        std::min<std::int64_t>(scene.router.width - 1, searchBox.maxX + 1);
    const auto highY =
        std::min<std::int64_t>(scene.router.height - 1, searchBox.maxY + 1);
    const auto boxWidth = highX - lowX + 1;
    const auto cells = static_cast<std::size_t>(boxWidth * (highY - lowY + 1));
    wall.assign(cells, 0);
    const auto width = static_cast<std::int64_t>(scene.router.width);
    const auto local = [&](const std::int64_t x, const std::int64_t y) {
      return static_cast<std::size_t>(((y - lowY) * boxWidth) + (x - lowX));
    };
    const auto step = static_cast<std::size_t>(boxWidth);
    for (auto y = lowY + 1; y < highY; ++y) {
      for (auto x = lowX + 1; x < highX; ++x) {
        if (corridor.test(static_cast<std::size_t>((y * width) + x))) {
          continue;
        }
        const auto cell = local(x, y);
        const auto nearest = std::min({wall[cell - step - 1], wall[cell - step],
                                       wall[cell - step + 1], wall[cell - 1]});
        wall[cell] = static_cast<std::uint16_t>(nearest + 1);
      }
    }
    for (auto y = highY - 1; y > lowY; --y) {
      for (auto x = highX - 1; x > lowX; --x) {
        const auto cell = local(x, y);
        if (wall[cell] == 0) {
          continue;
        }
        const auto nearest =
            std::min({wall[cell + 1], wall[cell + step - 1], wall[cell + step],
                      wall[cell + step + 1]});
        wall[cell] =
            std::min(wall[cell], static_cast<std::uint16_t>(nearest + 1));
      }
    }
    frontier.clear();
    for (auto y = lowY + 1; y < highY; ++y) {
      for (auto x = lowX + 1; x < highX; ++x) {
        const auto cell = local(x, y);
        if (wall[cell] == 0) {
          continue;
        }
        bool peak = true;
        for (std::int64_t dy = -1; dy <= 1 && peak; ++dy) {
          for (std::int64_t dx = -1; dx <= 1; ++dx) {
            if (wall[local(x + dx, y + dy)] > wall[cell]) {
              peak = false;
              break;
            }
          }
        }
        if (peak) {
          frontier.push_back(static_cast<std::uint32_t>(cell));
        }
      }
    }
    const auto stride = static_cast<std::ptrdiff_t>(step);
    const std::array<std::ptrdiff_t, 8> moves{
        -stride - 1, -stride,    -stride + 1, -1,
        1,           stride - 1, stride,      stride + 1};
    // Price each cell as the breadth-first search reaches it. Once priced,
    // a cell needs no wall distance and can share the closed-cell marker.
    const auto priceAt = [&](const std::size_t cell, const int toMiddle) {
      const auto span = toMiddle + wall[cell];
      const auto x = lowX + static_cast<std::int64_t>(cell % step);
      const auto y = lowY + static_cast<std::int64_t>(cell / step);
      proximity[static_cast<std::size_t>((y * width) + x)] =
          static_cast<std::uint16_t>(((toMiddle * price) + (span / 2)) / span);
      wall[cell] = 0;
    };
    for (const auto cell : frontier) {
      priceAt(cell, 0);
    }
    int toMiddle = 1;
    for (std::size_t next = 0; next < frontier.size(); ++toMiddle) {
      const auto end = frontier.size();
      for (; next < end; ++next) {
        const auto cell = frontier[next];
        for (const auto move : moves) {
          const auto neighbor = static_cast<std::size_t>(
              static_cast<std::ptrdiff_t>(cell) + move);
          if (wall[neighbor] != 0) {
            priceAt(neighbor, toMiddle);
            frontier.push_back(static_cast<std::uint32_t>(neighbor));
          }
        }
      }
    }
  }

  /// Adds a price to every cell within a radius of a way, once per cell,
  /// clamped at CEILING. Adding keeps the ground of the lane and raises it
  /// where a released wire is near.
  void stampDisc(const Path& way, const std::uint32_t radius,
                 const std::uint16_t price) {
    if (way.empty() || radius == 0 || price == 0) {
      return;
    }
    const auto width = static_cast<std::int64_t>(scene.router.width);
    haloCells.clear();
    alongDisc(scene.router, way, stencilFor(radius),
              [&](const std::int64_t x, const std::int64_t y) {
                const auto at = static_cast<std::size_t>((y * width) + x);
                auto& word = haloSeen[at >> 6U];
                const auto bit = std::uint64_t{1} << (at & 63U);
                if ((word & bit) == 0) {
                  word |= bit;
                  haloCells.push_back(at);
                }
              });
    for (const auto at : haloCells) {
      auto& cell = proximity[at];
      cell = static_cast<std::uint16_t>(std::min<std::uint32_t>(
          CEILING, static_cast<std::uint32_t>(cell) + price));
      haloSeen[at >> 6U] &= ~(std::uint64_t{1} << (at & 63U));
    }
  }

  /// Prices the two approaches of a wire: the straight run out of its source
  /// and the run into its target, each as long as a port band and twice as
  /// wide as the wire clearance.
  void priceApproaches(const Wire& other, const std::uint16_t price) {
    if (!other.feasible) {
      return;
    }
    priceApproach(other.objective.source, other.objective.source.heading, true,
                  price);
    priceApproach(other.objective.target, other.objective.target.heading, false,
                  price);
  }

  /// One approach: from `end` along `heading` where the wire leaves there,
  /// against it where the wire arrives there. A price only ever rises.
  void priceApproach(const PathPoint& end, const Heading heading,
                     const bool leaving, const std::uint16_t price) {
    const auto v = routing::headingVector(heading);
    if (v.dx == 0 && v.dy == 0) {
      return;
    }
    const std::int64_t dirX = leaving ? v.dx : -v.dx;
    const std::int64_t dirY = leaving ? v.dy : -v.dy;
    const bool diagonal = v.dx != 0 && v.dy != 0;
    const auto length =
        diagonal ? tuning.approachDiagonal : tuning.approachAxial;
    const auto half =
        2 * static_cast<std::int64_t>(diagonal ? tuning.approachHalfDiagonal
                                               : tuning.approachHalfAxial);
    const std::int64_t perpX = -dirY;
    const std::int64_t perpY = dirX;
    const auto width = static_cast<std::int64_t>(scene.router.width);
    const auto height = static_cast<std::int64_t>(scene.router.height);
    const auto strip = [&](const std::int64_t cx, const std::int64_t cy) {
      for (std::int64_t t = -half; t <= half; ++t) {
        const auto x = cx + (t * perpX);
        const auto y = cy + (t * perpY);
        if (x < 0 || y < 0 || x >= width || y >= height) {
          continue;
        }
        auto& cell = proximity[static_cast<std::size_t>((y * width) + x)];
        cell = std::max(cell, price);
      }
    };
    std::int64_t prevY = end.y;
    for (std::uint32_t k = 0; k <= length; ++k) {
      const auto cx = static_cast<std::int64_t>(end.x) + (dirX * k);
      const auto cy = static_cast<std::int64_t>(end.y) + (dirY * k);
      // A diagonal run touches its last cell only at a corner; the joining
      // cell closes the gap, as the band of a port closes its own.
      if (diagonal && k > 0) {
        strip(cx, prevY);
      }
      strip(cx, cy);
      prevY = cy;
    }
  }

  // ------------------------------------------- The options of a coupler

  /// Closes the box of the meander of every resonator, grown by the
  /// clearance, to the feedline edges: an edge through the box of a meander
  /// takes the room that the meander needs.
  void closeMeanders(const std::vector<Wire>& wires) {
    meanderKeepout = grid::BitGrid(scene.router.width, scene.router.height);
    const auto grow = static_cast<std::int64_t>(tuning.clearance);
    const auto width = static_cast<std::int64_t>(scene.router.width);
    const auto height = static_cast<std::int64_t>(scene.router.height);
    std::uint32_t boxes = 0;
    for (const auto& wire : wires) {
      if (!carriesLength(wire) || !wire.drawn) {
        continue;
      }
      const auto found = meanders.find(wire.key);
      if (found == meanders.end()) {
        continue;
      }
      for (const auto& [way, box] : found->second) {
        if (way != wire.way || box.maxX < box.minX) {
          continue;
        }
        ++boxes;
        const auto lowX = std::max<std::int64_t>(0, box.minX - grow);
        const auto highX = std::min<std::int64_t>(width - 1, box.maxX + grow);
        const auto lowY = std::max<std::int64_t>(0, box.minY - grow);
        const auto highY = std::min<std::int64_t>(height - 1, box.maxY + grow);
        for (auto y = lowY; y <= highY; ++y) {
          for (auto x = lowX; x <= highX; ++x) {
            meanderKeepout.set(static_cast<std::size_t>((y * width) + x), true);
          }
        }
        break;
      }
    }
    say(std::format("feedline insertion: the edges keep clear of {}",
                    counted(boxes, "meander")));
  }

  /// Closes the approach of every port that a wire of the ring or of the
  /// inner circuit reaches, with the clearance around it, to the couplers:
  /// the wire into a port has nowhere else to go. The approach runs from the
  /// target cell back along the arrival heading and on through the port band
  /// by the straight start. A resonator is fed at a point of the ring, which
  /// is no port, so only its target counts.
  void buildApproaches(const std::vector<Wire>& wires) {
    approaches = grid::BitGrid(scene.router.width, scene.router.height);
    const auto width = static_cast<std::int64_t>(scene.router.width);
    for (const auto& wire : wires) {
      if (!wire.feasible || wire.feedline || wire.fixed.empty()) {
        continue;
      }
      Path places = wire.resonator ? Path{} : wire.fixed;
      const auto& target = wire.objective.target;
      const auto v = routing::headingVector(target.heading);
      for (std::int64_t k = 0; std::cmp_less_equal(k, tuning.straightStart);
           ++k) {
        const auto x = static_cast<std::int64_t>(target.x) - (k * v.dx);
        const auto y = static_cast<std::int64_t>(target.y) - (k * v.dy);
        if (!scene.router.contains(x, y)) {
          break;
        }
        places.push_back({.x = static_cast<std::uint32_t>(x),
                          .y = static_cast<std::uint32_t>(y),
                          .heading = target.heading,
                          .primitive = 0});
      }
      const auto in = router.straightStub(target, true, tuning.straightStart);
      places.insert(places.end(), in.begin(), in.end());
      alongDisc(scene.router, places, field.clearanceStencil(),
                [&](const std::int64_t x, const std::int64_t y) {
                  approaches.set(static_cast<std::size_t>((y * width) + x),
                                 true);
                });
    }
  }

  /// How near to the anchor of a coupler the edges at it run: its pad, its
  /// two turns and one and a half clearances, in cells.
  [[nodiscard]] double couplerReach() const {
    return static_cast<double>(tuning.couplerLength + tuning.couplerHeight +
                               (2U * BEND_RADIUS)) +
           (1.5 * static_cast<double>(tuning.clearance));
  }

  /// The straight run a feedline makes along the pad of a coupler, in cells:
  /// the run of its chosen option, which is fewer cells along a diagonal.
  /// The straight start where there is no coupler.
  [[nodiscard]] std::uint32_t couplerRunOf(const std::uint32_t coupler) const {
    if (coupler == NO_OWNER) {
      return tuning.straightStart;
    }
    const auto& found = couplers[coupler];
    return found.options[found.chosen].run;
  }

  /// The straight runs an edge leaves its source on and arrives at its
  /// target on. The link of a merged pair runs the straight start off each
  /// pad, as it was built.
  [[nodiscard]] std::pair<std::uint32_t, std::uint32_t>
  runsOfEdge(const Edge& edge) const {
    if (mergedLinkOf(edge) != nullptr) {
      return {tuning.straightStart, tuning.straightStart};
    }
    const auto& points = chains[edge.chain];
    return {points[edge.from].fixed ? tuning.straightStart
                                    : couplerRunOf(points[edge.from].coupler),
            points[edge.to].fixed ? tuning.straightStart
                                  : couplerRunOf(points[edge.to].coupler)};
  }

  /// Where an edge leaves a waypoint, and where an edge arrives at one: the
  /// two ends of the far edge of a pad, or the cell of a launcher.
  [[nodiscard]] PathPoint sourceOf(const Waypoint& point) const {
    if (point.fixed) {
      return point.asSource;
    }
    const auto& coupler = couplers[point.coupler];
    return coupler.options[coupler.chosen].out;
  }
  [[nodiscard]] PathPoint targetOf(const Waypoint& point) const {
    if (point.fixed) {
      return point.asTarget;
    }
    const auto& coupler = couplers[point.coupler];
    return coupler.options[coupler.chosen].in;
  }

  /// The way an edge of a chain has now: the way of its wire once it is
  /// drawn, and what the greedy search last chose for it before.
  [[nodiscard]] const Path& edgeWayOf(const std::vector<Wire>& wires,
                                      const std::uint32_t chain,
                                      const std::size_t at) const {
    const auto key = edgeWireOf[chain][at];
    if (key != NO_OWNER && wires[key].drawn) {
      return wires[key].way;
    }
    return chainEdgePaths[chain][at];
  }

  /// The heading that the wires leave the launcher nearest a cell on. A tie
  /// goes to the lower port number.
  [[nodiscard]] Heading nearestLauncherHeading(const std::int64_t x,
                                               const std::int64_t y) const {
    Heading heading = 0;
    double nearest = std::numeric_limits<double>::max();
    std::uint32_t nearestPort = NO_OWNER;
    for (const auto& [port, slot] : scene.launcherCell) {
      const auto found = scene.launcherHeading.find(port);
      if (found == scene.launcherHeading.end()) {
        continue;
      }
      const auto place = scene.router.cell(slot);
      const auto distance =
          std::hypot(static_cast<double>(place.x()) - static_cast<double>(x),
                     static_cast<double>(place.y()) - static_cast<double>(y));
      if (distance < nearest || (distance == nearest && port < nearestPort)) {
        nearest = distance;
        nearestPort = port;
        heading = found->second;
      }
    }
    return heading;
  }

  /// The straight of the lead on a heading, in steps along it: a length, so
  /// fewer steps along a diagonal, and the lead margin in steps.
  [[nodiscard]] std::uint32_t leadStraightOn(const Heading heading) const {
    return cellsOn(std::max(tuning.couplerLeadStraight, tuning.straightStart),
                   heading) +
           tuning.couplerLeadMargin;
  }

  /// A cell of the way of a resonator that a coupler may be centered at, and
  /// what the way measures from there to the port, against what it should.
  struct CouplerPlace {
    std::size_t at = 0;
    std::int64_t x = 0;
    std::int64_t y = 0;
    double left = 0.0;
    double wanted = 0.0;
  };

  /// The cells of the way of a resonator where a coupler may go, the one
  /// where what is left to the qubit comes closest to leftAtCoupler() first,
  /// less the jog of the lead.
  [[nodiscard]] std::vector<CouplerPlace>
  couplerPlaces(const Wire& resonator,
                const std::uint32_t secondStraight = 0) const {
    const auto& way = resonator.way;
    if (way.size() < 2) {
      return {};
    }
    Path copy = way;
    std::vector<routing::PathSegment> segments;
    std::ignore = routing::samplePath(*primitives, copy, copy.front(), segments,
                                      tuning.cellSize);
    if (segments.empty() || segments.back().lengthAt.empty()) {
      return {};
    }
    const auto indices = routing::segmentCellIndices(way, segments);
    const auto overall = segments.back().lengthAt.back();
    const auto wanted =
        std::max(0.0, leftAtCoupler(resonator) - jogLength(secondStraight));
    std::vector<CouplerPlace> places;
    for (std::size_t k = 0; k < segments.size(); ++k) {
      for (std::size_t i = 0; i < segments[k].cells.size(); ++i) {
        const auto at = indices[k][i];
        if (at + 1 >= way.size()) {
          continue;
        }
        places.push_back({.at = at,
                          .x = static_cast<std::int64_t>(way[at].x),
                          .y = static_cast<std::int64_t>(way[at].y),
                          .left = overall - segments[k].lengthAt[i],
                          .wanted = wanted});
      }
    }
    std::ranges::sort(places, [](const CouplerPlace& a, const CouplerPlace& b) {
      const auto one = std::abs(a.left - a.wanted);
      const auto two = std::abs(b.left - b.wanted);
      return one != two ? one < two : a.at < b.at;
    });
    return places;
  }

  /// How one option is asked for: the corner the resonator leaves from, the
  /// jog, the offset, and how far the whole option moves off the place.
  struct OptionAsk {
    bool secondPort = false;
    std::uint32_t secondStraight = 0;
    bool secondReverse = false;
    Heading offset = 0;
    std::int64_t moveX = 0;
    std::int64_t moveY = 0;
  };

  /// One option of a coupler at a place, or nothing where it does not fit.
  ///
  /// The orientation of the pad is the heading of the nearest launcher
  /// turned back by a quarter and on by the offset. The lead is a quarter
  /// turn off the corner of the near edge onto the coupler's orientation and
  /// a straight, and its tip lands on the place, moved by the move asked
  /// for. A moved tip joins the way by a straight connector. The resonator
  /// that is left, the lead included, may be at most the tolerance longer
  /// than the target and at most `coupler_max_shortfall` of it shorter. The
  /// pad, the feedline's run along it and off it, the lead and a connector
  /// have to stay on the grid, off the artwork and off the approaches of the
  /// ports. The resonator has to stay off its own pad and off the feedline's
  /// run at it.
  [[nodiscard]] std::optional<CouplerOption>
  makeOption(const Wire& resonator, const CouplerPlace& place,
             const OptionAsk& ask, std::string& why) {
    const auto refuse = [&why](std::string reason) {
      why = std::move(reason);
      return std::optional<CouplerOption>{};
    };
    const auto width = static_cast<std::int64_t>(scene.router.width);
    const auto height = static_cast<std::int64_t>(scene.router.height);
    CouplerOption option;
    const auto shiftX = ask.moveX;
    const auto shiftY = ask.moveY;
    option.way.assign(resonator.way.begin() +
                          static_cast<std::ptrdiff_t>(place.at),
                      resonator.way.end());
    if (option.way.size() < 2) {
      return refuse("what is left of the way is too short to draw");
    }
    const auto facing =
        routing::turned(nearestLauncherHeading(place.x, place.y), -2);
    option.orientation =
        static_cast<Heading>((facing + ask.offset) % routing::NUM_HEADINGS);
    option.run = cellsOn(tuning.couplerLength, option.orientation);
    option.depth = cellsOn(tuning.couplerHeight, option.orientation);
    const auto along = routing::headingVector(option.orientation);
    // The feedline runs along the far edge, a quarter turn back from the
    // orientation; the resonator leaves the near edge the other way.
    const auto acrossHeading = routing::turned(option.orientation, -2);
    const auto across = routing::headingVector(acrossHeading);
    option.couplerOrientation = routing::reverse(acrossHeading);
    const std::int64_t halfRun = option.run / 2;
    const std::int64_t halfDepth = option.depth / 2;

    // The lead, in a frame whose origin is the corner the resonator leaves
    // from. The two corners face opposite ways along the pad, so the lead
    // turns with the clock off one and against it off the other.
    option.secondStraight = ask.secondStraight;
    const auto portHeading = ask.secondPort
                                 ? routing::reverse(option.orientation)
                                 : option.orientation;
    routing::DoglegGeometry leadTurn;
    routing::DoglegGeometry jog;
    try {
      const auto turnSign =
          routing::turned(portHeading, 2) == option.couplerOrientation ? 1 : -1;
      leadTurn =
          routing::buildDogleg(*primitives, portHeading, turnSign,
                               leadStraightOn(option.couplerOrientation));
      if (ask.secondStraight > 0) {
        jog = routing::buildDogleg(
            *primitives, leadTurn.tip.heading,
            ask.secondReverse ? -turnSign : turnSign,
            cellsOn(ask.secondStraight, option.couplerOrientation));
      }
    } catch (const std::logic_error&) {
      return refuse("the primitives hold no quarter turn for the lead");
    }
    const auto offsetOf = [](const std::uint32_t wrapped) {
      return static_cast<std::int64_t>(static_cast<std::int32_t>(wrapped));
    };

    // A moved tip of the lead joins the way by a straight connector, at the
    // cell of the way nearest the tip that a clear connector reaches without
    // the way onward meeting the lead.
    std::size_t connector = 0;
    if (shiftX != 0 || shiftY != 0) {
      const auto tipX = place.x + shiftX;
      const auto tipY = place.y + shiftY;
      if (!scene.router.contains(tipX, tipY)) {
        return refuse("the moved tip of the lead leaves the grid");
      }
      const auto joined = [&](const std::size_t join, std::size_t& cells) {
        Path way{{.x = static_cast<std::uint32_t>(tipX),
                  .y = static_cast<std::uint32_t>(tipY),
                  .heading = 0,
                  .primitive = 0}};
        connect(way, resonator.way[join]);
        cells = way.size() - 1;
        for (std::size_t at = 0; at < cells; ++at) {
          way[at].heading = headingOfStep(way[at], way[at + 1]);
          way[at].primitive = primitives->straight(way[at].heading);
        }
        way.back() = resonator.way[join];
        way.insert(way.end(),
                   resonator.way.begin() +
                       static_cast<std::ptrdiff_t>(join + 1),
                   resonator.way.end());
        return way;
      };
      const auto alongNorm = (along.dx * along.dx) + (along.dy * along.dy);
      const auto acrossNorm = (across.dx * across.dx) + (across.dy * across.dy);
      const std::int64_t side = ask.secondPort ? 1 : -1;
      const auto padX = place.x - offsetOf(leadTurn.tip.x) + shiftX +
                        ((halfDepth + 1) * across.dx) +
                        (side * halfRun * along.dx);
      const auto padY = place.y - offsetOf(leadTurn.tip.y) + shiftY +
                        ((halfDepth + 1) * across.dy) +
                        (side * halfRun * along.dy);
      const auto onPad = [&](const std::int64_t x, const std::int64_t y) {
        const auto dx = x - padX;
        const auto dy = y - padY;
        return std::abs((dx * along.dx) + (dy * along.dy)) <=
                   halfRun * alongNorm &&
               std::abs((dx * across.dx) + (dy * across.dy)) <=
                   halfDepth * acrossNorm;
      };
      // The feedline's run along the far edge.
      std::unordered_set<std::size_t> run;
      const auto edgeX = padX + ((halfDepth + 1) * across.dx);
      const auto edgeY = padY + ((halfDepth + 1) * across.dy);
      for (std::int64_t k = -halfRun - tuning.straightStart;
           k <= halfRun + tuning.straightStart; ++k) {
        const auto x = edgeX + (k * along.dx);
        const auto y = edgeY + (k * along.dy);
        if (scene.router.contains(x, y)) {
          run.insert(static_cast<std::size_t>((y * width) + x));
        }
      }
      // The lead, from the corner to the tip.
      Path leadWay;
      const auto portX = place.x - offsetOf(leadTurn.tip.x) + shiftX;
      const auto portY = place.y - offsetOf(leadTurn.tip.y) + shiftY;
      for (const auto& move : leadTurn.path) {
        const auto x = portX + offsetOf(move.x);
        const auto y = portY + offsetOf(move.y);
        if (!scene.router.contains(x, y)) {
          return refuse("the resonator's lead leaves the grid");
        }
        leadWay.push_back({.x = static_cast<std::uint32_t>(x),
                           .y = static_cast<std::uint32_t>(y),
                           .heading = move.heading,
                           .primitive = move.primitive});
      }
      // The way onward from a join stays off the pad, so a join lies past
      // the last cell of the way on it.
      std::size_t first = 0;
      for (std::size_t at = 0; at < resonator.way.size(); ++at) {
        if (onPad(static_cast<std::int64_t>(resonator.way[at].x),
                  static_cast<std::int64_t>(resonator.way[at].y))) {
          first = at + 1;
        }
      }
      const auto clear = [&](const std::size_t at) {
        Path line{{.x = static_cast<std::uint32_t>(tipX),
                   .y = static_cast<std::uint32_t>(tipY),
                   .heading = 0,
                   .primitive = 0}};
        connect(line, resonator.way[at]);
        for (std::size_t step = 1; step < line.size(); ++step) {
          const auto x = static_cast<std::int64_t>(line[step].x);
          const auto y = static_cast<std::int64_t>(line[step].y);
          const auto cell = static_cast<std::size_t>((y * width) + x);
          if (onPad(x, y) || scene.blocked.test(cell) ||
              approaches.test(cell) || run.contains(cell)) {
            return false;
          }
        }
        return true;
      };
      const auto meetsTheLead = [&](const Path& way) {
        Path spliced = leadWay;
        if (!spliced.empty()) {
          spliced.pop_back();
        }
        spliced.insert(spliced.end(), way.begin(), way.end());
        return routing::pathSelfIntersects(spliced, scene.router.width,
                                           scene.router.height, loopScratch);
      };
      // The cells by their distance from the tip, as a way of the eight
      // headings measures it, the nearest first.
      const auto octile = [&](const std::size_t at) {
        const auto dx =
            std::abs(static_cast<std::int64_t>(resonator.way[at].x) - tipX);
        const auto dy =
            std::abs(static_cast<std::int64_t>(resonator.way[at].y) - tipY);
        return static_cast<double>(std::max(dx, dy)) +
               ((std::numbers::sqrt2 - 1.0) *
                static_cast<double>(std::min(dx, dy)));
      };
      std::vector<std::size_t> cells;
      for (std::size_t at = first; at + 1 < resonator.way.size(); ++at) {
        // The sampler draws a full turn from its first tagged cell.
        // Joining inside that turn would shift the arc.
        const auto& cell = resonator.way[at];
        if (at > 0 && cell.heading == resonator.way[at - 1].heading &&
            cell.primitive == resonator.way[at - 1].primitive &&
            primitives->find(cell.heading, cell.primitive) != nullptr &&
            !primitives->isStraight(cell.heading, cell.primitive)) {
          continue;
        }
        cells.push_back(at);
      }
      std::ranges::stable_sort(cells, {}, octile);
      bool found = false;
      for (const auto at : cells) {
        if (!clear(at)) {
          continue;
        }
        std::size_t length = 0;
        auto way = joined(at, length);
        if (!meetsTheLead(way)) {
          option.way = std::move(way);
          connector = length;
          found = true;
          break;
        }
      }
      if (!found) {
        return refuse("no cell of the way can be joined from the tip of "
                      "the lead");
      }
    }
    // The corner the resonator leaves from is the place less the whole
    // lead; the center of the pad lies half a depth across from it and half
    // a run along the pad.
    const auto tipX = offsetOf(leadTurn.tip.x) +
                      (ask.secondStraight > 0 ? offsetOf(jog.tip.x) : 0);
    const auto tipY = offsetOf(leadTurn.tip.y) +
                      (ask.secondStraight > 0 ? offsetOf(jog.tip.y) : 0);
    const auto portX = place.x - tipX + shiftX;
    const auto portY = place.y - tipY + shiftY;
    const std::int64_t towards = ask.secondPort ? 1 : -1;
    const auto originX =
        portX + ((halfDepth + 1) * across.dx) + (towards * halfRun * along.dx);
    const auto originY =
        portY + ((halfDepth + 1) * across.dy) + (towards * halfRun * along.dy);
    if (!scene.router.contains(originX, originY)) {
      return refuse("the pad leaves the grid");
    }
    option.centre = {.x = static_cast<std::uint32_t>(originX),
                     .y = static_cast<std::uint32_t>(originY),
                     .heading = option.orientation,
                     .primitive = 0};
    const auto alongNorm = (along.dx * along.dx) + (along.dy * along.dy);
    const auto acrossNorm = (across.dx * across.dx) + (across.dy * across.dy);
    const auto reach = halfRun + halfDepth + 1;
    if (originX - reach < 0 || originY - reach < 0 ||
        originX + reach >= width || originY + reach >= height) {
      return refuse("the body leaves the grid");
    }
    std::string_view blocker;
    const auto free = [&](const std::size_t cell) {
      if (scene.blocked.test(cell)) {
        blocker = "artwork";
        return false;
      }
      if (approaches.test(cell)) {
        blocker = "a port's approach";
        return false;
      }
      return true;
    };
    for (std::int64_t y = originY - reach; y <= originY + reach; ++y) {
      for (std::int64_t x = originX - reach; x <= originX + reach; ++x) {
        const auto dx = x - originX;
        const auto dy = y - originY;
        if (std::abs((dx * along.dx) + (dy * along.dy)) > halfRun * alongNorm ||
            std::abs((dx * across.dx) + (dy * across.dy)) >
                halfDepth * acrossNorm) {
          continue;
        }
        const auto cell = static_cast<std::size_t>((y * width) + x);
        if (!free(cell)) {
          return refuse(std::format("the body meets {}", blocker));
        }
        option.body.push_back(cell);
      }
    }
    if (option.body.empty()) {
      return refuse("the body has no cells");
    }
    const std::unordered_set<std::size_t> pad(option.body.begin(),
                                              option.body.end());
    // What is left of the resonator may not run back through its pad.
    if (std::ranges::any_of(option.way, [&](const PathPoint& cell) {
          return pad.contains(static_cast<std::size_t>(
              (static_cast<std::int64_t>(cell.y) * width) + cell.x));
        })) {
      return refuse("what is left of the resonator runs through the pad");
    }

    // The feedline ports: the two ends of the far edge. The run along the
    // pad and the straight start off each end have to be free.
    const auto edgeX = originX + ((halfDepth + 1) * across.dx);
    const auto edgeY = originY + ((halfDepth + 1) * across.dy);
    const auto endOf = [&](const std::int64_t sign) {
      return PathPoint{
          .x = static_cast<std::uint32_t>(edgeX + (sign * halfRun * along.dx)),
          .y = static_cast<std::uint32_t>(edgeY + (sign * halfRun * along.dy)),
          .heading = option.orientation,
          .primitive = 0};
    };
    option.in = endOf(-1);
    option.out = endOf(1);
    option.feedline =
        routing::straightRun(*primitives, option.in, 2U * (option.run / 2U));
    const auto beyond = halfRun + tuning.straightStart;
    std::unordered_set<std::size_t> stubs;
    for (std::int64_t k = -beyond; k <= beyond; ++k) {
      const auto x = edgeX + (k * along.dx);
      const auto y = edgeY + (k * along.dy);
      if (!scene.router.contains(x, y)) {
        return refuse("the feedline's run along the pad leaves the grid");
      }
      const auto cell = static_cast<std::size_t>((y * width) + x);
      if (!free(cell)) {
        return refuse(
            std::format("the feedline's run along the pad meets {}", blocker));
      }
      stubs.insert(cell);
    }
    // An edge leaves and enters a pad on the run of the pad itself, which is
    // longer than the stub tested above.
    for (std::int64_t k = static_cast<std::int64_t>(tuning.straightStart) + 1;
         std::cmp_less_equal(k, option.run); ++k) {
      for (const std::int64_t sign : {-1, 1}) {
        const auto x = edgeX + (sign * (halfRun + k) * along.dx);
        const auto y = edgeY + (sign * (halfRun + k) * along.dy);
        if (!scene.router.contains(x, y)) {
          return refuse("the feedline's forced run leaves the grid");
        }
        const auto cell = static_cast<std::size_t>((y * width) + x);
        if (scene.components.test(cell) || approaches.test(cell)) {
          return refuse("the feedline's forced run meets the artwork or a "
                        "port's approach");
        }
      }
    }
    // The connector of a moved tip is a straight line, not a routed way.
    for (std::size_t at = 1; at <= connector; ++at) {
      const auto cell = static_cast<std::size_t>(
          (static_cast<std::int64_t>(option.way[at].y) * width) +
          option.way[at].x);
      if (scene.blocked.test(cell) || approaches.test(cell) ||
          stubs.contains(cell)) {
        return refuse("the connector of the moved tip meets the artwork, a "
                      "port's approach or the feedline's run");
      }
    }

    // The two corners of the near edge, and the one the resonator leaves.
    const auto nearX = originX - ((halfDepth + 1) * across.dx);
    const auto nearY = originY - ((halfDepth + 1) * across.dy);
    const auto sign = ask.secondPort ? -1 : 1;
    option.anchor = {
        .x = static_cast<std::uint32_t>(nearX + (sign * halfRun * along.dx)),
        .y = static_cast<std::uint32_t>(nearY + (sign * halfRun * along.dy)),
        .heading = ask.secondPort ? routing::reverse(option.orientation)
                                  : option.orientation,
        .primitive = 0};
    if (leadTurn.tip.heading != option.couplerOrientation) {
      return refuse("the first arc does not reach the coupler's orientation");
    }
    // The lead: the first dogleg from the corner, and the second laid on its
    // tip. The tip is the first cell of the way left, not of the lead.
    std::vector<std::pair<PathPoint, bool>> leadCells;
    leadCells.reserve(leadTurn.path.size() + jog.path.size());
    for (const auto& move : leadTurn.path) {
      leadCells.emplace_back(move, false);
    }
    for (const auto& move : jog.path) {
      leadCells.emplace_back(move, true);
    }
    for (std::size_t step = 0; step < leadCells.size(); ++step) {
      const auto& [move, onJog] = leadCells[step];
      const auto x =
          portX + (onJog ? offsetOf(leadTurn.tip.x) : 0) + offsetOf(move.x);
      const auto y =
          portY + (onJog ? offsetOf(leadTurn.tip.y) : 0) + offsetOf(move.y);
      if (!scene.router.contains(x, y)) {
        return refuse("the resonator's lead leaves the grid");
      }
      const auto cell = static_cast<std::size_t>((y * width) + x);
      if (!pad.contains(cell) && !free(cell)) {
        return refuse(std::format("the resonator's lead meets {}", blocker));
      }
      const PathPoint here{.x = static_cast<std::uint32_t>(x),
                           .y = static_cast<std::uint32_t>(y),
                           .heading = move.heading,
                           .primitive = move.primitive};
      if (step + 1 < leadCells.size()) {
        option.arc.push_back(here);
      }
    }
    if (option.arc.empty()) {
      return refuse("the lead has no cells");
    }
    // Keep the outgoing move at the tip, including a turn that starts there.
    Path spliced = option.arc;
    spliced.insert(spliced.end(), option.way.begin(), option.way.end());
    if (routing::pathSelfIntersects(spliced, scene.router.width,
                                    scene.router.height, loopScratch)) {
      return refuse("the spliced way meets itself");
    }
    // The feedline makes the run along the pad and the forced run off each end
    // whatever the corridor says, so the resonator may not touch them.
    const auto runEnd = static_cast<double>(
        halfRun + std::max<std::int64_t>(tuning.straightStart, option.run));
    const auto touchesRun = [&](const PathPoint& cell) {
      const auto dx = static_cast<double>(cell.x) - static_cast<double>(edgeX);
      const auto dy = static_cast<double>(cell.y) - static_cast<double>(edgeY);
      const auto at = std::clamp(((dx * along.dx) + (dy * along.dy)) /
                                     static_cast<double>(alongNorm),
                                 -runEnd, runEnd);
      return std::hypot(dx - (at * along.dx), dy - (at * along.dy)) <
             static_cast<double>(RESONATOR_COPPER);
    };
    if (std::ranges::any_of(spliced, touchesRun)) {
      return refuse("the resonator meets the feedline's run at its own pad");
    }
    // Measure both limits on the drawn lead, jog and remaining way. For a
    // bridge, the inner wire beyond it carries the resonator length.
    if (!resonator.feedsABridge) {
      const auto whole = lengthOf(spliced) + resonator.anchorGap;
      if (whole > tuning.targetLength + tuning.lengthTolerance) {
        return refuse("what is left of the way is longer than the target");
      }
      if (whole < tuning.targetLength * (1.0 - tuning.couplerMaxShortfall)) {
        return refuse(std::format(
            "what is left of the resonator is {:.0f} against a target of "
            "{:.0f}, past the {:.0f}% a coupler may take off",
            whole, tuning.targetLength, tuning.couplerMaxShortfall * 100.0));
      }
    }
    option.way = std::move(spliced);
    return option;
  }

  /// Every option of the coupler of a resonator: for every offset of
  /// COUPLER_OFFSETS, both corners, and no jog or a jog to either side, the
  /// first place of couplerPlaces() where the option fits.
  [[nodiscard]] std::vector<CouplerOption> optionsOf(const Wire& resonator) {
    std::vector<CouplerOption> options;
    const auto plainPlaces = couplerPlaces(resonator);
    std::vector<CouplerPlace> jogPlaces;
    std::vector<std::pair<std::uint32_t, bool>> doglegs{{0U, false}};
    if (tuning.couplerJog > 0) {
      jogPlaces = couplerPlaces(resonator, tuning.couplerJog);
      doglegs.emplace_back(tuning.couplerJog, true);
      doglegs.emplace_back(tuning.couplerJog, false);
    }
    for (Heading offset = 0; offset < routing::NUM_HEADINGS; ++offset) {
      if (!COUPLER_OFFSETS.at(offset)) {
        continue;
      }
      for (const bool secondPort : {false, true}) {
        for (const auto& [secondStraight, secondReverse] : doglegs) {
          std::string why;
          const OptionAsk ask{.secondPort = secondPort,
                              .secondStraight = secondStraight,
                              .secondReverse = secondReverse,
                              .offset = offset};
          std::optional<CouplerOption> found;
          for (const auto& place :
               secondStraight == 0 ? plainPlaces : jogPlaces) {
            std::string refusal;
            found = makeOption(resonator, place, ask, refusal);
            if (found.has_value()) {
              break;
            }
            // The place nearest the wanted length says why nothing fits.
            if (why.empty()) {
              why = std::move(refusal);
            }
          }
          if (found.has_value()) {
            options.push_back(std::move(*found));
          } else {
            tell(std::format(
                "coupler of resonator {}{}offset {} corner {}{}"
                "{}no place fits{}{}",
                wireId(resonator), FIGURE_SEPARATOR, offset, secondPort ? 2 : 1,
                secondStraight == 0
                    ? std::string{}
                    : std::format(" jog {}{}", secondStraight,
                                  secondReverse ? " reversed" : ""),
                FIGURE_SEPARATOR, FIGURE_SEPARATOR,
                why.empty() ? std::string("no place") : why));
          }
        }
      }
    }
    return options;
  }

  /// The plain wires of the ring that cross the edge from waypoint `at` of a
  /// chain to the next: the wires that are no resonators between the
  /// resonators of the two couplers, in assignment order. A
  /// terminal edge has none.
  [[nodiscard]] std::vector<std::uint32_t>
  bridgersOf(const std::vector<Wire>& wires, const std::uint32_t chain,
             const std::size_t at) const {
    const auto& points = chains[chain];
    if (at + 1 >= points.size() || points[at].fixed || points[at + 1].fixed ||
        ring.empty()) {
      return {};
    }
    const auto total = static_cast<std::uint32_t>(ring.size());
    const auto from =
        ringPlace.find(wires[couplers[points[at].coupler].wire].slot);
    const auto to =
        ringPlace.find(wires[couplers[points[at + 1].coupler].wire].slot);
    if (from == ringPlace.end() || to == ringPlace.end()) {
      return {};
    }
    std::vector<std::uint32_t> keys;
    for (auto p = (from->second + 1) % total; p != to->second;
         p = (p + 1) % total) {
      const auto& wire = wires[ring[p]];
      if (!wire.resonator && wire.feasible) {
        keys.push_back(wire.key);
      }
    }
    return keys;
  }

  // ---------------------------------------------------- The launcher guard

  /// One end of a chain at a launcher, and how much longer the straight run
  /// of that launcher is against the other edges of the chain.
  struct LauncherGuard {
    std::uint32_t chain = 0;
    std::uint32_t port = 0;
    std::int64_t longer = 0;
  };

  /// The cell of the border of the grid nearest a cell, straight along x or
  /// along y, and its place along the border, clockwise from the origin.
  [[nodiscard]] std::pair<std::array<std::int64_t, 2>, std::int64_t>
  onBorder(const std::int64_t x, const std::int64_t y) const {
    const auto width = static_cast<std::int64_t>(scene.router.width);
    const auto height = static_cast<std::int64_t>(scene.router.height);
    const auto least = std::min({y, height - 1 - y, x, width - 1 - x});
    if (least == y) {
      return {{x, 0}, x};
    }
    if (least == width - 1 - x) {
      return {{width - 1, y}, width + y};
    }
    if (least == height - 1 - y) {
      return {{x, height - 1}, width + height + (width - 1 - x)};
    }
    return {{0, y}, (2 * width) + height + (height - 1 - y)};
  }

  /// How many launchers lie along the border between a place on it and a
  /// launcher, on the shorter way, neither end counted.
  [[nodiscard]] std::size_t launchersBetween(const std::int64_t from,
                                             const std::uint32_t own) const {
    const auto width = static_cast<std::int64_t>(scene.router.width);
    const auto height = static_cast<std::int64_t>(scene.router.height);
    const auto perimeter = 2 * (width + height);
    const auto around = [perimeter](const std::int64_t d) {
      return ((d % perimeter) + perimeter) % perimeter;
    };
    const auto alongOf = [&](const std::size_t slot) {
      const auto place = scene.router.cell(slot);
      return onBorder(static_cast<std::int64_t>(place.x()),
                      static_cast<std::int64_t>(place.y()))
          .second;
    };
    const auto found = scene.launcherCell.find(own);
    if (found == scene.launcherCell.end()) {
      return 0;
    }
    const auto forward = around(alongOf(found->second) - from);
    const bool clockwise = forward <= perimeter - forward;
    const auto span = clockwise ? forward : perimeter - forward;
    std::size_t between = 0;
    for (const auto& [port, slot] : scene.launcherCell) {
      const auto along = alongOf(slot);
      const auto d = clockwise ? around(along - from) : around(from - along);
      if (port != own && d > 0 && d < span) {
        ++between;
      }
    }
    return between;
  }

  /// The launcher guard of every end of a chain at a launcher. Where the
  /// coupler next to the launcher sits far out, the other edges of the chain
  /// can run round in front of the launcher and leave its terminal edge no
  /// way out. So the launcher keeps a straight run one clearance longer
  /// against the other edges of its chain for each launcher that lies along
  /// the border between it and the cell of the border nearest the place of
  /// that coupler.
  void findLauncherGuards(const std::vector<Wire>& wires) {
    launcherGuards.clear();
    for (std::uint32_t chain = 0; chain < chains.size(); ++chain) {
      const auto& points = chains[chain];
      if (points.size() < 3) {
        continue;
      }
      for (const bool front : {true, false}) {
        const auto& end = front ? points.front() : points.back();
        const auto& next = front ? points[1] : points[points.size() - 2];
        if (!end.fixed || next.fixed) {
          continue;
        }
        const auto& coupler = couplers[next.coupler];
        const auto places = couplerPlaces(wires[coupler.wire]);
        if (places.empty()) {
          continue;
        }
        const auto between = launchersBetween(
            onBorder(places.front().x, places.front().y).second, end.port);
        if (between > 0) {
          launcherGuards.push_back(
              {.chain = chain,
               .port = end.port,
               .longer = static_cast<std::int64_t>(between) *
                         static_cast<std::int64_t>(tuning.clearance)});
        }
      }
    }
  }

  // ------------------------------------------------------ The merged pairs

  /// Two neighbors of a chain whose couplers get options built as one unit.
  struct MergePair {
    std::uint32_t chain = 0;
    std::size_t at = 0;
    std::uint32_t first = 0;
    std::uint32_t second = 0;
    std::uint32_t built = 0;
  };

  /// The cells of the link of a merged pair, from the leaving feedline port
  /// of the first pad: the straight start and `extra` straight steps, the
  /// turn of the primitives, and the straight start again.
  [[nodiscard]] Path mergeLinkCells(const PathPoint& from,
                                    const std::int8_t turn,
                                    const std::uint32_t extra) const {
    Path cells;
    auto x = static_cast<std::int64_t>(from.x);
    auto y = static_cast<std::int64_t>(from.y);
    const auto put = [&](const std::int64_t px, const std::int64_t py) {
      if (scene.router.contains(px, py)) {
        cells.push_back({.x = static_cast<std::uint32_t>(px),
                         .y = static_cast<std::uint32_t>(py),
                         .heading = from.heading,
                         .primitive = 0});
      }
    };
    const auto straight = [&](const Heading heading, const std::uint32_t more) {
      const auto* step =
          primitives->find(heading, primitives->straight(heading));
      for (std::uint32_t k = 0; k < tuning.straightStart + more; ++k) {
        x += step->dx;
        y += step->dy;
        put(x, y);
      }
    };
    put(x, y);
    const auto heading = from.heading;
    straight(heading, extra);
    const auto turned = routing::turned(heading, turn);
    if (turn != 0) {
      for (const auto& primitive : primitives->of(heading)) {
        if (primitive.exitHeading == turned &&
            !primitives->isStraight(heading, primitive.id)) {
          for (const auto& offset : primitive.swept) {
            put(x + offset.dx, y + offset.dy);
          }
          x += primitive.dx;
          y += primitive.dy;
          break;
        }
      }
    }
    straight(turned, 0);
    return cells;
  }

  /// The merged options. Two neighboring couplers of a chain whose edge no
  /// plain wire crosses have their resonators side by side in the ring, and
  /// two options picked apart waste the room between them. So the pair gets
  /// options built as one unit: the first pad on an allowed offset and
  /// corner, a link off its leaving feedline port, straight or with an
  /// eighth or a quarter turn to either side, and the second pad on an
  /// allowed offset and corner whose arriving feedline port lies on the end
  /// of the link. The unit is centered between the places of the two
  /// resonators, and then moved outward two cells at a time up to
  /// `coupler_shift` until both options pass the tests of makeOption(), each
  /// lead joined to its way nearest its tip. A unit is built only of pads that
  /// each fit at a place of their own resonator. Two pads that overlap refuse
  /// a unit. So does a lead within the clearance of the other coupler; then
  /// the link runs longer, a quarter of a clearance at a time up to two.
  void buildMergedOptions(const std::vector<Wire>& wires) {
    merges.clear();
    if (std::ranges::none_of(chains, [](const auto& points) {
          return std::ranges::count(points, false, &Waypoint::fixed) >= 2;
        })) {
      return;
    }
    using Cell = std::array<std::int64_t, 2>;
    const auto step = [&](const Heading heading) {
      const auto* straight =
          primitives->find(heading, primitives->straight(heading));
      return Cell{straight->dx, straight->dy};
    };
    const auto clearance2 = static_cast<std::int64_t>(tuning.clearance) *
                            static_cast<std::int64_t>(tuning.clearance);
    const auto width = static_cast<std::int64_t>(scene.router.width);
    // The moves of a unit off the middle, nearest first: every second cell
    // within the shift, the middle itself included.
    std::vector<Cell> moves;
    const auto reach = tuning.couplerShift;
    const auto even = reach - (reach % 2);
    for (std::int64_t dx = -even; dx <= even; dx += 2) {
      for (std::int64_t dy = -even; dy <= even; dy += 2) {
        if ((dx * dx) + (dy * dy) <= reach * reach) {
          moves.push_back({dx, dy});
        }
      }
    }
    std::ranges::stable_sort(moves, [](const Cell& p, const Cell& q) {
      return (p[0] * p[0]) + (p[1] * p[1]) < (q[0] * q[0]) + (q[1] * q[1]);
    });
    const auto near = [](const std::vector<Cell>& one,
                         const std::vector<Cell>& other,
                         const std::int64_t apart2) {
      return std::ranges::any_of(one, [&](const Cell& p) {
        return std::ranges::any_of(other, [&](const Cell& q) {
          const auto dx = p[0] - q[0];
          const auto dy = p[1] - q[1];
          return (dx * dx) + (dy * dy) < apart2;
        });
      });
    };
    const auto bodyCells = [&](const CouplerOption& option) {
      std::vector<Cell> cells;
      cells.reserve(option.body.size());
      for (const auto cell : option.body) {
        cells.push_back({static_cast<std::int64_t>(cell) % width,
                         static_cast<std::int64_t>(cell) / width});
      }
      return cells;
    };
    const auto leadCells = [](const CouplerOption& option) {
      std::vector<Cell> cells;
      cells.reserve(option.arc.size());
      for (const auto& point : option.arc) {
        cells.push_back({static_cast<std::int64_t>(point.x),
                         static_cast<std::int64_t>(point.y)});
      }
      return cells;
    };
    static constexpr std::string_view CLASH =
        "a lead comes within the clearance of the other coupler";
    std::vector<std::int64_t> extras{0};
    const auto extraStep = std::max<std::int64_t>(
        1, (static_cast<std::int64_t>(tuning.clearance) + 3) / 4);
    for (std::int64_t more = extraStep;
         more <= 2 * static_cast<std::int64_t>(tuning.clearance);
         more += extraStep) {
      extras.push_back(more);
    }
    const auto clash = [&](const CouplerOption& a,
                           const CouplerOption& b) -> std::string_view {
      const auto bodyA = bodyCells(a);
      const auto bodyB = bodyCells(b);
      if (near(bodyA, bodyB, 1)) {
        return "the two pads overlap";
      }
      const auto leadA = leadCells(a);
      const auto leadB = leadCells(b);
      if (near(leadA, bodyB, clearance2) || near(leadB, bodyA, clearance2) ||
          near(leadA, leadB, clearance2)) {
        return CLASH;
      }
      return {};
    };
    for (std::uint32_t chain = 0; chain < chains.size(); ++chain) {
      const auto& points = chains[chain];
      for (std::size_t at = 0; at + 1 < points.size(); ++at) {
        if (points[at].fixed || points[at + 1].fixed ||
            !bridgers[chain][at].empty()) {
          continue;
        }
        MergePair pair{.chain = chain,
                       .at = at,
                       .first = points[at].coupler,
                       .second = points[at + 1].coupler};
        auto& first = couplers[pair.first];
        auto& second = couplers[pair.second];
        const auto& resonatorA = wires[first.wire];
        const auto& resonatorB = wires[second.wire];
        const auto placesA = couplerPlaces(resonatorA);
        const auto placesB = couplerPlaces(resonatorB);
        if (placesA.empty() || placesB.empty()) {
          continue;
        }
        const auto& spotA = placesA.front();
        const auto& spotB = placesB.front();
        const Cell middle{(spotA.x + spotB.x) / 2, (spotA.y + spotB.y) / 2};
        std::uint32_t shapes = 0;
        for (Heading offsetA = 0; offsetA < routing::NUM_HEADINGS; ++offsetA) {
          if (!COUPLER_OFFSETS.at(offsetA)) {
            continue;
          }
          for (const bool portA : {false, true}) {
            std::string why;
            const OptionAsk askA{.secondPort = portA, .offset = offsetA};
            const auto probeA = makeOption(resonatorA, spotA, askA, why);
            if (!probeA.has_value()) {
              continue;
            }
            for (const std::int8_t turn :
                 std::array<std::int8_t, 5>{0, 1, -1, 2, -2}) {
              const auto heading = probeA->out.heading;
              const auto turned = routing::turned(heading, turn);
              // The corners of the link from the first pad as its probe lies.
              std::vector<Cell> link{
                  {static_cast<std::int64_t>(probeA->out.x),
                   static_cast<std::int64_t>(probeA->out.y)}};
              const auto ahead = step(heading);
              link.push_back(
                  {link.back()[0] + (ahead[0] * tuning.straightStart),
                   link.back()[1] + (ahead[1] * tuning.straightStart)});
              if (turn != 0) {
                const routing::Primitive* arc = nullptr;
                for (const auto& primitive : primitives->of(heading)) {
                  if (primitive.exitHeading == turned &&
                      !primitives->isStraight(heading, primitive.id)) {
                    arc = &primitive;
                    break;
                  }
                }
                if (arc == nullptr) {
                  continue;
                }
                link.push_back(
                    {link.back()[0] + arc->dx, link.back()[1] + arc->dy});
              }
              const auto onward = step(turned);
              link.push_back(
                  {link.back()[0] + (onward[0] * tuning.straightStart),
                   link.back()[1] + (onward[1] * tuning.straightStart)});
              for (Heading offsetB = 0; offsetB < routing::NUM_HEADINGS;
                   ++offsetB) {
                if (!COUPLER_OFFSETS.at(offsetB)) {
                  continue;
                }
                for (const bool portB : {false, true}) {
                  const OptionAsk askB{.secondPort = portB, .offset = offsetB};
                  const auto probeB = makeOption(resonatorB, spotB, askB, why);
                  if (!probeB.has_value() || probeB->in.heading != turned) {
                    continue;
                  }
                  ++shapes;
                  std::string_view whyUnit = "no move fits both";
                  bool placed = false;
                  for (const auto extra : extras) {
                    if (extra > 0 && whyUnit != CLASH) {
                      break;
                    }
                    const Cell end{link.back()[0] + (ahead[0] * extra),
                                   link.back()[1] + (ahead[1] * extra)};
                    // The move of the second pad onto the end of the link,
                    // and the middle of the unit as the probes lie.
                    const Cell onEnd{
                        end[0] - static_cast<std::int64_t>(probeB->in.x),
                        end[1] - static_cast<std::int64_t>(probeB->in.y)};
                    const Cell unitMiddle{
                        (static_cast<std::int64_t>(probeA->centre.x) +
                         static_cast<std::int64_t>(probeB->centre.x) +
                         onEnd[0]) /
                            2,
                        (static_cast<std::int64_t>(probeA->centre.y) +
                         static_cast<std::int64_t>(probeB->centre.y) +
                         onEnd[1]) /
                            2};
                    const Cell toMiddle{middle[0] - unitMiddle[0],
                                        middle[1] - unitMiddle[1]};
                    for (const auto& move : moves) {
                      const Cell shift{toMiddle[0] + move[0],
                                       toMiddle[1] + move[1]};
                      auto movedA = askA;
                      movedA.moveX = shift[0];
                      movedA.moveY = shift[1];
                      std::string whyA;
                      auto a = makeOption(resonatorA, spotA, movedA, whyA);
                      if (!a.has_value()) {
                        continue;
                      }
                      auto movedB = askB;
                      movedB.moveX = onEnd[0] + shift[0];
                      movedB.moveY = onEnd[1] + shift[1];
                      std::string whyB;
                      auto b = makeOption(resonatorB, spotB, movedB, whyB);
                      if (!b.has_value()) {
                        continue;
                      }
                      if (const auto clashed = clash(*a, *b);
                          !clashed.empty()) {
                        whyUnit = clashed;
                        continue;
                      }
                      const auto extraCells = static_cast<std::uint32_t>(extra);
                      for (auto* option : {&*a, &*b}) {
                        option->mergeTurn = turn;
                        option->mergeExtra = extraCells;
                      }
                      a->mergedWith = pair.second;
                      a->mergedOption = second.options.size();
                      b->mergedWith = pair.first;
                      b->mergedOption = first.options.size();
                      first.options.push_back(std::move(*a));
                      second.options.push_back(std::move(*b));
                      ++pair.built;
                      placed = true;
                      break;
                    }
                    if (placed) {
                      break;
                    }
                  }
                }
              }
            }
          }
        }
        say(std::format("feedline insertion: chain {} merges the couplers of "
                        "{} and {}{}{} of {} units placed",
                        chainSource[chain], wireId(wires[first.wire]),
                        wireId(wires[second.wire]), FIGURE_SEPARATOR,
                        pair.built, shapes));
        merges.push_back(pair);
      }
    }
  }

  /// Whether the waypoints `at` and `at + 1` of a chain are a merged pair.
  [[nodiscard]] bool mergedPairAt(const std::uint32_t chain,
                                  const std::size_t at) const {
    const auto& points = chains[chain];
    if (at + 1 >= points.size() || points[at].fixed || points[at + 1].fixed) {
      return false;
    }
    return std::ranges::any_of(merges, [&](const MergePair& pair) {
      return pair.built > 0 && pair.first == points[at].coupler &&
             pair.second == points[at + 1].coupler;
    });
  }

  /// The option of the first waypoint of an edge when the edge is the link
  /// of a merged pair that stands on a unit; nothing otherwise.
  [[nodiscard]] const CouplerOption* mergedLinkOf(const Edge& edge) const {
    if (!mergedPairAt(edge.chain, edge.from)) {
      return nullptr;
    }
    const auto& points = chains[edge.chain];
    const auto& first = couplers[points[edge.from].coupler];
    const auto& second = couplers[points[edge.to].coupler];
    const auto& option = first.options[first.chosen];
    return option.mergedWith == points[edge.to].coupler &&
                   option.mergedOption == second.chosen
               ? &option
               : nullptr;
  }

  /// Whether the coupler at `at` is the second of a merged pair that stands
  /// on a unit, so that it moves with the first.
  [[nodiscard]] bool tiedToFirst(const std::uint32_t chain,
                                 const std::size_t at) const {
    return at > 0 &&
           mergedLinkOf(Edge{.chain = chain, .from = at - 1, .to = at}) !=
               nullptr;
  }

  /// The options a waypoint offers: a launcher the one it is. A coupler
  /// offers its plain options, and the first coupler of a merged pair also
  /// the units it can stand on with the second. Once the pair stands on a
  /// unit, the first coupler offers the units alone.
  [[nodiscard]] std::vector<std::size_t>
  openOptionsOf(const std::uint32_t chain, const std::size_t at) const {
    const auto& points = chains[chain];
    const auto& point = points[at];
    if (point.fixed) {
      return {0};
    }
    const auto& coupler = couplers[point.coupler];
    // A pair cannot take the first coupler of the next active pair.
    const bool first = mergedPairAt(chain, at) && !tiedToFirst(chain, at + 2);
    const bool onUnit =
        first &&
        mergedLinkOf(Edge{.chain = chain, .from = at, .to = at + 1}) != nullptr;
    std::vector<std::size_t> open;
    for (std::size_t option = 0; option < coupler.options.size(); ++option) {
      const auto partner = coupler.options[option].mergedWith;
      if (partner == NO_OWNER ? !onUnit
                              : first && partner == points[at + 1].coupler) {
        open.push_back(option);
      }
    }
    return open;
  }

  /// The waypoints that one option of the coupler at `at` stands: the
  /// coupler, and its partner on the option the merge ties to it.
  [[nodiscard]] std::vector<std::pair<std::size_t, std::size_t>>
  standOf(const std::uint32_t chain, const std::size_t at,
          const std::size_t option) const {
    const auto& points = chains[chain];
    std::vector<std::pair<std::size_t, std::size_t>> stood{{at, option}};
    if (mergedPairAt(chain, at)) {
      const auto& mine = couplers[points[at].coupler].options[option];
      if (mine.mergedWith == points[at + 1].coupler) {
        stood.emplace_back(at + 1, mine.mergedOption);
      }
    }
    return stood;
  }

  // ------------------------------------------------- The edge search

  /// The room that every chain but one takes from the edges, as one grid:
  /// the lead of each coupler with the clearance, and the copper of its
  /// resonator beyond the lead, its pad and its feedline segment, as the
  /// coupler stands. The run into the target port of every wire of the ring
  /// and of the inner circuit holds the clearance too. While one chain is
  /// searched only its own couplers and edges move, so the grid is built once
  /// per chain.
  void ensureForeignRoom(const std::vector<Wire>& wires,
                         const std::uint32_t chain) {
    if (!foreignRoomStale && foreignRoomChain == chain &&
        foreignRoom.size() == scene.router.cells()) {
      return;
    }
    foreignRoom = grid::BitGrid(scene.router.width, scene.router.height);
    foreignPads = grid::BitGrid(scene.router.width, scene.router.height);
    std::unordered_set<std::uint32_t> mine;
    if (chain < chains.size()) {
      for (const auto& point : chains[chain]) {
        if (!point.fixed) {
          mine.insert(point.coupler);
        }
      }
    }
    const auto width = static_cast<std::int64_t>(scene.router.width);
    const auto close = [&](const std::int64_t x, const std::int64_t y) {
      foreignRoom.set(static_cast<std::size_t>((y * width) + x), true);
    };
    for (std::uint32_t index = 0; index < couplers.size(); ++index) {
      if (mine.contains(index)) {
        continue;
      }
      const auto& coupler = couplers[index];
      const auto& option = coupler.options[coupler.chosen];
      const auto& way = option.way;
      alongDisc(scene.router, option.arc, field.clearanceStencil(), close);
      alongDisc(scene.router, option.arc, stencilFor(RESONATOR_COPPER), close);
      const auto skip = option.arc.empty() ? 0 : option.arc.size() - 1;
      if (skip < way.size()) {
        alongDisc(scene.router, std::span(way).subspan(skip),
                  stencilFor(RESONATOR_COPPER), close);
      }
      for (const auto cell : option.body) {
        foreignRoom.set(cell, true);
        foreignPads.set(cell, true);
      }
      for (const auto& point : option.feedline) {
        close(point.x, point.y);
      }
    }
    for (const auto& wire : wires) {
      if (wire.feedline || !wire.feasible) {
        continue;
      }
      alongDisc(scene.router,
                router.straightStub(wire.objective.target, true,
                                    tuning.straightStart),
                field.clearanceStencil(), close);
    }
    foreignRoomChain = chain;
    foreignRoomStale = false;
  }

  /// Closes the other edges of the chain of an edge, with the clearance, to
  /// its search: every edge that stands, the edge right after it included,
  /// but no later one unless the whole chain is fenced, and none of the
  /// edges that are being laid again. The edges of the other chains stay
  /// open: two chains may cross.
  void fenceCommittedEdges(const std::vector<Wire>& wires, const Edge& edge) {
    const auto width = static_cast<std::int64_t>(scene.router.width);
    sameChainWays.clear();
    const auto chain = edge.chain;
    for (std::size_t at = 0; at < chainEdgePaths[chain].size(); ++at) {
      if (at == edge.from ||
          (chain == openChain && at >= openLo && at < openHi) ||
          (!fenceEverything && at > edge.from && at != edge.from + 1)) {
        continue;
      }
      const auto& way = edgeWayOf(wires, chain, at);
      if (way.empty()) {
        continue;
      }
      sameChainWays.push_back(&way);
      alongDisc(scene.router, way, field.clearanceStencil(),
                [&](const std::int64_t x, const std::int64_t y) {
                  corridor.set(static_cast<std::size_t>((y * width) + x), true);
                });
    }
  }

  /// Hands `set` the cells of the runs at their couplers that the terminal
  /// edges of every chain but `chain` make, where those edges have a way:
  /// the run into the first coupler and the run out of the last, each
  /// `terminalStubExtra` cells longer, with the clearance around it.
  template <typename Set>
  void closeTerminalRunsBut(const std::uint32_t chain, const Set& set) {
    const auto close = [&](const Path& cells) {
      alongDisc(scene.router, cells, field.clearanceStencil(), set);
    };
    for (std::uint32_t other = 0; other < chains.size(); ++other) {
      if (other == chain) {
        continue;
      }
      const auto& points = chains[other];
      const auto& ways = chainEdgePaths[other];
      if (points.size() < 2 || ways.size() + 1 != points.size()) {
        continue;
      }
      if (points.front().fixed && !points[1].fixed && !ways.front().empty()) {
        close(router.straightStub(targetOf(points[1]), true,
                                  couplerRunOf(points[1].coupler) +
                                      tuning.terminalStubExtra));
      }
      const auto last = points.size() - 2;
      if (points.back().fixed && !points[last].fixed && !ways.back().empty()) {
        close(router.straightStub(sourceOf(points[last]), false,
                                  couplerRunOf(points[last].coupler) +
                                      tuning.terminalStubExtra));
      }
    }
  }

  /// Closes, to the search of an edge between two couplers, the run at its
  /// coupler of the terminal edge of its own chain that meets it there, as
  /// the couplers stand: an edge drawn across that run leaves the terminal
  /// edge no way into its coupler.
  void guardOwnTerminalRuns(const Edge& edge) {
    const auto& points = chains[edge.chain];
    if (edge.terminal || points.size() < 3) {
      return;
    }
    const auto width = static_cast<std::int64_t>(scene.router.width);
    const auto close = [&](const Path& cells) {
      alongDisc(scene.router, cells, field.clearanceStencil(),
                [&](const std::int64_t x, const std::int64_t y) {
                  corridor.set(static_cast<std::size_t>((y * width) + x), true);
                });
    };
    if (edge.to + 1 < points.size() && points[edge.to + 1].fixed &&
        !points[edge.to].fixed) {
      close(router.straightStub(sourceOf(points[edge.to]), false,
                                couplerRunOf(points[edge.to].coupler) +
                                    tuning.terminalStubExtra));
    }
    if (edge.from >= 1 && points[edge.from - 1].fixed &&
        !points[edge.from].fixed) {
      close(router.straightStub(targetOf(points[edge.from]), true,
                                couplerRunOf(points[edge.from].coupler) +
                                    tuning.terminalStubExtra));
    }
  }

  /// Whether a cell lies in the box of a meander that is closed to an edge.
  /// Near the two ends of the edge the boxes stay open: an edge reaches its
  /// coupler however near the coupler sits to a meander.
  [[nodiscard]] bool inAMeander(const RoutingObjective& objective,
                                const std::int64_t x,
                                const std::int64_t y) const {
    const auto cell = static_cast<std::size_t>(
        (y * static_cast<std::int64_t>(scene.router.width)) + x);
    if (!meanderKeepout.test(cell)) {
      return false;
    }
    const auto around = couplerReach() + static_cast<double>(tuning.clearance);
    return std::ranges::none_of(
        std::array{objective.source, objective.target},
        [&](const PathPoint& end) {
          return std::hypot(static_cast<double>(x) - end.x,
                            static_cast<double>(y) - end.y) <= around;
        });
  }

  /// The corridor of a feedline edge.
  ///
  /// An edge may enter a box around its two ends, grown by the edge box
  /// margin, less the artwork, the pads that stand, the room of the couplers
  /// of the other chains (ensureForeignRoom()) and, unless `meandersOpen`, the
  /// boxes of the meanders away from its two ends. The other edges of its chain
  /// close their clearance (fenceCommittedEdges()), and so do the ways in
  /// `prefixFence` that the caller laid before it. The leads of the couplers of
  /// its chain close their clearance, their resonators and pads their copper.
  /// Every launcher but the one the edge ends at closes its straight run, the
  /// launcher margin and the guard of its chain, with the clearance. So do
  /// the runs of the terminal edges of the other chains and of its own
  /// chain at their couplers. Then the straight run off each end of the
  /// edge opens again, at least `terminalSlot` cells and a bend radius past
  /// the run the edge has to make, and the link of a merged pair, but not
  /// on the artwork. Last, the copper of the other edges of the chain closes
  /// again, so that no slot lets the edge cross them, and their clearance
  /// where the two edges do not meet at a coupler. So does the feedline along
  /// the pads of the chain: only the two ports of the edge stay open.
  void corridorOfEdge(const std::vector<Wire>& wires,
                      const RoutingObjective& objective, const Edge& edge) {
    ensureForeignRoom(wires, edge.chain);
    const auto width = static_cast<std::int64_t>(scene.router.width);
    const auto height = static_cast<std::int64_t>(scene.router.height);
    const auto margin = tuning.edgeBoxMargin;
    edgeBox = {
        .minX = std::max<std::int64_t>(
            0, std::min<std::int64_t>(objective.source.x, objective.target.x) -
                   margin),
        .minY = std::max<std::int64_t>(
            0, std::min<std::int64_t>(objective.source.y, objective.target.y) -
                   margin),
        .maxX = std::min<std::int64_t>(
            width - 1,
            std::max<std::int64_t>(objective.source.x, objective.target.x) +
                margin),
        .maxY = std::min<std::int64_t>(
            height - 1,
            std::max<std::int64_t>(objective.source.y, objective.target.y) +
                margin)};
    slotLeftBox = false;
    corridor.fill(true);
    for (auto y = edgeBox.minY; y <= edgeBox.maxY; ++y) {
      for (auto x = edgeBox.minX; x <= edgeBox.maxX; ++x) {
        const auto cell = static_cast<std::size_t>((y * width) + x);
        const bool closed = scene.components.test(cell) ||
                            foreignRoom.test(cell) ||
                            (!meandersOpen && inAMeander(objective, x, y));
        if (!closed) {
          corridor.set(cell, false);
        }
      }
    }
    const auto closeCell = [&](const std::int64_t x, const std::int64_t y) {
      corridor.set(static_cast<std::size_t>((y * width) + x), true);
    };
    fenceCommittedEdges(wires, edge);
    if (prefixFence != nullptr) {
      for (const Path* laid : *prefixFence) {
        alongDisc(scene.router, *laid, field.clearanceStencil(), closeCell);
      }
    }
    const auto& points = chains[edge.chain];
    for (const auto& point : points) {
      if (point.fixed) {
        continue;
      }
      const auto& coupler = couplers[point.coupler];
      const auto& option = coupler.options[coupler.chosen];
      const auto& way = option.way;
      alongDisc(scene.router, option.arc, field.clearanceStencil(), closeCell);
      alongDisc(scene.router, option.arc, stencilFor(RESONATOR_COPPER),
                closeCell);
      const auto skip = option.arc.empty() ? 0 : option.arc.size() - 1;
      if (skip < way.size()) {
        alongDisc(scene.router, std::span(way).subspan(skip),
                  stencilFor(RESONATOR_COPPER), closeCell);
      }
      for (const auto cell : option.body) {
        corridor.set(cell, true);
      }
    }
    // Every launcher but those at the ends of the edge. A chain without a
    // coupler runs from one launcher straight to the other.
    const auto isEndOfEdge = [&](const std::uint32_t port) {
      return (points[edge.from].fixed && points[edge.from].port == port) ||
             (points[edge.to].fixed && points[edge.to].port == port);
    };
    const auto launcherRun = static_cast<std::int64_t>(tuning.straightStart) +
                             tuning.edgeLauncherMargin;
    for (const auto& [port, slot] : scene.launcherCell) {
      const auto heading = scene.launcherHeading.find(port);
      if (isEndOfEdge(port) || heading == scene.launcherHeading.end()) {
        continue;
      }
      std::int64_t run = launcherRun;
      for (const auto& guard : launcherGuards) {
        if (guard.chain == edge.chain && guard.port == port) {
          run += guard.longer;
        }
      }
      const auto place = scene.router.cell(slot);
      const auto v = routing::headingVector(heading->second);
      Path cells;
      for (std::int64_t k = 0; k <= run; ++k) {
        const auto x = static_cast<std::int64_t>(place.x()) + (k * v.dx);
        const auto y = static_cast<std::int64_t>(place.y()) + (k * v.dy);
        if (!scene.router.contains(x, y)) {
          break;
        }
        cells.push_back({.x = static_cast<std::uint32_t>(x),
                         .y = static_cast<std::uint32_t>(y),
                         .heading = heading->second,
                         .primitive = 0});
      }
      alongDisc(scene.router, cells, field.clearanceStencil(), closeCell);
    }
    closeTerminalRunsBut(edge.chain, closeCell);
    guardOwnTerminalRuns(edge);

    // The slots: the straight run off each end opens again, off the artwork.
    const auto [startRun, endRun] = runsOfEdge(edge);
    const auto slotFrom = std::max(tuning.terminalSlot, startRun + BEND_RADIUS);
    const auto slotTo = std::max(tuning.terminalSlot, endRun + BEND_RADIUS);
    const auto reopen = [&](const Path& run) {
      for (const auto& point : run) {
        if (point.x >= scene.router.width || point.y >= scene.router.height) {
          continue;
        }
        const auto cell = scene.router.index(point.x, point.y);
        if (scene.components.test(cell) || !corridor.test(cell)) {
          continue;
        }
        corridor.set(cell, false);
        slotLeftBox = slotLeftBox || std::cmp_less(point.x, edgeBox.minX) ||
                      std::cmp_greater(point.x, edgeBox.maxX) ||
                      std::cmp_less(point.y, edgeBox.minY) ||
                      std::cmp_greater(point.y, edgeBox.maxY);
      }
    };
    reopen(router.straightStub(objective.source, false, slotFrom));
    reopen(router.straightStub(objective.target, true, slotTo));
    if (const auto* link = mergedLinkOf(edge); link != nullptr) {
      reopen(mergeLinkCells(link->out, link->mergeTurn, link->mergeExtra));
    }

    // No slot opens another edge of the chain. A terminal edge keeps the
    // whole clearance from the edge that meets it at its coupler; another
    // edge keeps it outside the meeting at the coupler: within half the
    // coupling length and a clearance of the anchor, or within one and a
    // half clearances of either port where the two ports stand within the
    // clearance of each other.
    struct Meeting {
      PathPoint port;
      PathPoint own;
      PathPoint anchor;
    };
    std::vector<Meeting> meetings;
    const auto anchorOf = [&](const Waypoint& point) {
      const auto& coupler = couplers[point.coupler];
      return coupler.options[coupler.chosen].anchor;
    };
    if (!points[edge.from].fixed) {
      meetings.push_back({.port = targetOf(points[edge.from]),
                          .own = objective.source,
                          .anchor = anchorOf(points[edge.from])});
    }
    if (!points[edge.to].fixed) {
      meetings.push_back({.port = sourceOf(points[edge.to]),
                          .own = objective.target,
                          .anchor = anchorOf(points[edge.to])});
    }
    const auto meetingOf = [&](const Path& way) -> const Meeting* {
      for (const auto& meeting : meetings) {
        const auto close = [&](const PathPoint& end) {
          return std::abs(static_cast<std::int64_t>(end.x) -
                          static_cast<std::int64_t>(meeting.port.x)) <= 2 &&
                 std::abs(static_cast<std::int64_t>(end.y) -
                          static_cast<std::int64_t>(meeting.port.y)) <= 2;
        };
        if (close(way.front()) || close(way.back())) {
          return &meeting;
        }
      }
      return nullptr;
    };
    const auto link = static_cast<double>(tuning.clearance);
    const auto meetingReach =
        (0.5 * static_cast<double>(tuning.couplerLength)) + link;
    const auto meets = [&](const Meeting& meeting, const double x,
                           const double y) {
      const auto from = [&](const PathPoint& at) {
        return std::hypot(x - static_cast<double>(at.x),
                          y - static_cast<double>(at.y));
      };
      if (from(meeting.anchor) <= meetingReach) {
        return true;
      }
      const auto apart = std::hypot(static_cast<double>(meeting.port.x) -
                                        static_cast<double>(meeting.own.x),
                                    static_cast<double>(meeting.port.y) -
                                        static_cast<double>(meeting.own.y));
      return apart <= link && (from(meeting.port) <= 1.5 * link ||
                               from(meeting.own) <= 1.5 * link);
    };
    const auto closeCopper = [&](const Path& way) {
      const auto* meeting = meetingOf(way);
      const bool whole = edge.terminal;
      const auto& stencil = meeting != nullptr && whole
                                ? field.clearanceStencil()
                                : stencilFor(1);
      alongDisc(scene.router, way, stencil, closeCell);
      if (meeting == nullptr || whole) {
        return;
      }
      for (const auto& point : way) {
        for (const auto& [dx, dy] : field.clearanceStencil().full) {
          const auto x = static_cast<std::int64_t>(point.x) + dx;
          const auto y = static_cast<std::int64_t>(point.y) + dy;
          // A cell closed already stays closed, whatever the meeting says.
          if (!scene.router.contains(x, y) ||
              corridor.test(static_cast<std::size_t>((y * width) + x)) ||
              meets(*meeting, static_cast<double>(point.x) + (0.5 * dx),
                    static_cast<double>(point.y) + (0.5 * dy))) {
            continue;
          }
          closeCell(x, y);
        }
      }
    };
    for (const Path* way : sameChainWays) {
      closeCopper(*way);
    }
    if (prefixFence != nullptr) {
      for (const Path* laid : *prefixFence) {
        if (!laid->empty()) {
          closeCopper(*laid);
        }
      }
    }
    forEachPadRunCell(edge, objective, [&](const PathPoint& cell) {
      closeCell(cell.x, cell.y);
    });
  }

  /// Hands `each` the cells of the feedline along the pads of the chain of an
  /// edge, less the two ports that the edge joins.
  template <typename Each>
  void forEachPadRunCell(const Edge& edge, const RoutingObjective& objective,
                         const Each& each) const {
    for (const auto& point : chains[edge.chain]) {
      if (point.fixed) {
        continue;
      }
      const auto& coupler = couplers[point.coupler];
      for (const auto& cell : coupler.options[coupler.chosen].feedline) {
        if (!cell.samePlace(objective.source) &&
            !cell.samePlace(objective.target)) {
          each(cell);
        }
      }
    }
  }

  /// Whether a straight run at an end of an edge touches the feedline of its
  /// own chain: another edge or the feedline along a pad.
  /// corridorOfEdge() has to have run for the edge.
  [[nodiscard]] bool runMeetsItsChain(const Path& run, const Edge& edge,
                                      const RoutingObjective& objective) const {
    // The port itself lies next to the feedline along its own pad.
    const auto touches = [&](const PathPoint& cell) {
      return std::ranges::any_of(run, [&](const PathPoint& point) {
        return !point.samePlace(objective.source) &&
               !point.samePlace(objective.target) &&
               std::max(point.x, cell.x) - std::min(point.x, cell.x) <= 1 &&
               std::max(point.y, cell.y) - std::min(point.y, cell.y) <= 1;
      });
    };
    const auto touchesWay = [&touches](const Path* way) {
      return std::ranges::any_of(*way, touches);
    };
    if (std::ranges::any_of(sameChainWays, touchesWay) ||
        (prefixFence != nullptr &&
         std::ranges::any_of(*prefixFence, touchesWay))) {
      return true;
    }
    bool meets = false;
    forEachPadRunCell(edge, objective, [&](const PathPoint& cell) {
      meets = meets || touches(cell);
    });
    return meets;
  }

  /// The key of a search of an edge in the corridor just built: two hashes
  /// over the two ends with their headings, the runs at them, the box and
  /// the words of the corridor that hold the cells of the box. The search
  /// reads nothing else that changes between the searches of the insertion,
  /// so two searches with one key find one way.
  [[nodiscard]] std::pair<std::uint64_t, std::uint64_t>
  edgeSearchKey(const RoutingObjective& objective, const Edge& edge) const {
    const auto [startRun, endRun] = runsOfEdge(edge);
    std::uint64_t a = 0x9E3779B97F4A7C15ULL;
    std::uint64_t b = 0xD1B54A32D192ED03ULL;
    const auto mix = [&a, &b](const std::uint64_t word) {
      a ^= word;
      a ^= a >> 33U;
      a *= 0xFF51AFD7ED558CCDULL;
      a ^= a >> 33U;
      a *= 0xC4CEB9FE1A85EC53ULL;
      a ^= a >> 33U;
      b += word + 0x9E3779B97F4A7C15ULL;
      b ^= b >> 30U;
      b *= 0xBF58476D1CE4E5B9ULL;
      b ^= b >> 27U;
      b *= 0x94D049BB133111EBULL;
      b ^= b >> 31U;
    };
    for (const auto& point : {objective.source, objective.target}) {
      mix((static_cast<std::uint64_t>(point.x) << 32U) | point.y);
      mix(point.heading);
    }
    mix((static_cast<std::uint64_t>(startRun) << 32U) | endRun);
    for (const auto side :
         {edgeBox.minX, edgeBox.minY, edgeBox.maxX, edgeBox.maxY}) {
      mix(static_cast<std::uint64_t>(side));
    }
    const auto& words = corridor.words();
    const auto width = static_cast<std::int64_t>(scene.router.width);
    for (auto y = edgeBox.minY; y <= edgeBox.maxY; ++y) {
      const auto first = static_cast<std::size_t>((y * width) + edgeBox.minX);
      const auto last = static_cast<std::size_t>((y * width) + edgeBox.maxX);
      for (auto word = first >> 6U; word <= (last >> 6U); ++word) {
        mix(words[word]);
      }
    }
    return {a, b};
  }

  /// Draws one feedline edge in its corridor. The search pays for its turns
  /// and its length and for running next to the artwork, but for no other
  /// wire: every wire it passes is drawn again under the feedline
  /// constraints. The router lays the straight runs at the two ends without
  /// a look at the corridor, so an edge whose runs meet the artwork or the
  /// feedline of its own chain has no way. An edge that finds no way around the
  /// boxes of the meanders is searched again with the boxes open. The
  /// resonators stay closed to it.
  [[nodiscard]] Path routeEdge(const std::vector<Wire>& wires,
                               const RoutingObjective& objective,
                               const Edge& edge) {
    auto way = searchEdge(wires, objective, edge);
    if (way.empty()) {
      meandersOpen = true;
      way = searchEdge(wires, objective, edge);
      meandersOpen = false;
    }
    return way;
  }

  /// One search of routeEdge(). A search whose corridor and ends were searched
  /// before takes the way found then.
  [[nodiscard]] Path searchEdge(const std::vector<Wire>& wires,
                                const RoutingObjective& objective,
                                const Edge& edge) {
    corridorOfEdge(wires, objective, edge);
    if (zeroProximity.size() != scene.router.cells()) {
      zeroProximity.assign(scene.router.cells(), 0);
    }
    const auto [startRun, endRun] = runsOfEdge(edge);
    const auto onArtwork = [&](const Path& run) {
      return std::ranges::any_of(run, [&](const PathPoint& point) {
        return point.x >= scene.router.width ||
               point.y >= scene.router.height ||
               scene.components.test(scene.router.index(point.x, point.y));
      });
    };
    const auto closed = [&](const Path& run) {
      return onArtwork(run) || runMeetsItsChain(run, edge, objective);
    };
    if (closed(router.straightStub(objective.source, false, startRun)) ||
        closed(router.straightStub(objective.target, true, endRun))) {
      return {};
    }
    std::optional<std::pair<std::uint64_t, std::uint64_t>> key;
    if (!slotLeftBox) {
      key = edgeSearchKey(objective, edge);
      if (const auto found = edgeSearches.find(*key);
          found != edgeSearches.end()) {
        return found->second;
      }
    }
    router.setParams({.startStraightLength = startRun,
                      .endStraightLength = endRun,
                      .minRadius = BEND_RADIUS,
                      .bendPenalty = tuning.bendPenalty});
    router.attachCorridor(&corridor);
    router.attachWireProximity(&zeroProximity);
    auto found = router.route(objective, true);
    if (key.has_value()) {
      edgeSearches.emplace(*key, found);
    }
    return found;
  }

  /// Whether every cell of a way chosen earlier is still open in the
  /// corridor that the edge would be searched in now.
  [[nodiscard]] bool edgeWayStillOpen(const std::vector<Wire>& wires,
                                      const RoutingObjective& objective,
                                      const Edge& edge, const Path& way) {
    corridorOfEdge(wires, objective, edge);
    return std::ranges::none_of(way, [this](const PathPoint& point) {
      return point.x >= scene.router.width || point.y >= scene.router.height ||
             corridor.test(scene.router.index(point.x, point.y));
    });
  }

  /// How much a way turns, in eighths, its arrival at the target counted.
  [[nodiscard]] std::uint32_t angleCostOf(const Path& way,
                                          const Heading target) const {
    if (way.empty()) {
      return 0;
    }
    const auto segmented = routing::reconstructSegments(*primitives, way);
    std::uint32_t cost = 0;
    Heading last = way.front().heading;
    bool first = true;
    for (const auto& segment : segmented.segments) {
      if (!first) {
        cost += routing::headingDistance(last, segment.heading);
      }
      first = false;
      last = segment.heading;
    }
    return cost + routing::headingDistance(last, target);
  }

  // ------------------------------------------------ The greedy search

  /// What the greedy search priced a run of options at: the price, the ways of
  /// the edges it laid from `firstEdge` on, empty where an edge found none, and
  /// how many found none.
  struct GreedyCost {
    std::uint64_t cost = UNREACHABLE;
    std::size_t firstEdge = 0;
    std::vector<Path> ways;
    std::uint32_t lost = 0;
    [[nodiscard]] bool valid() const { return cost != UNREACHABLE; }
    /// Whether the greedy search takes this run of options over another: the
    /// one that leaves fewer edges without a way, then the cheaper one. A tie
    /// takes this one.
    [[nodiscard]] bool beats(const GreedyCost& other) const {
      return valid() && (!other.valid() || lost < other.lost ||
                         (lost == other.lost && cost <= other.cost));
    }
  };

  /// The price of waypoints of a chain standing on named options, in chain
  /// order: the edges from the one into the first to the one out of the
  /// last are laid one after the other, each later one fenced by the ways
  /// laid before it. When that order leaves an edge without a way, the other
  /// order is tried. Every other edge of the chain stands as it stands; no
  /// edge of another chain does. The price is BEND_UNIT an eighth turn of
  /// every edge, the cells of the edges, the difference in cells of the
  /// first two, MEANDER_PENALTY for every edge through the box of a meander,
  /// DOGLEG_PENALTY for every option with a jog and PAD_PENALTY for every pad
  /// on the pad of another chain. An edge without a way adds nothing to the
  /// price, but counts as lost. An option whose pad overlaps the pad of a
  /// neighbor that it is not merged with costs UNREACHABLE.
  [[nodiscard]] GreedyCost
  greedyCostOf(const std::vector<Wire>& wires, const std::uint32_t chain,
               const std::vector<std::pair<std::size_t, std::size_t>>& stood) {
    GreedyCost out;
    const auto& points = chains[chain];
    const auto at = stood.front().first;
    const auto hi = stood.back().first;
    std::vector<std::size_t> kept;
    for (const auto& [where, which] : stood) {
      auto& coupler = couplers[points[where].coupler];
      kept.push_back(coupler.chosen);
      coupler.chosen = which;
    }
    const auto restore = [&]() {
      for (std::size_t k = 0; k < stood.size(); ++k) {
        couplers[points[stood[k].first].coupler].chosen = kept[k];
      }
    };
    const auto bodyOf =
        [&](const std::size_t where) -> const std::vector<std::size_t>& {
      const auto& coupler = couplers[points[where].coupler];
      return coupler.options[coupler.chosen].body;
    };
    for (const auto& standing : stood) {
      const auto where = standing.first;
      for (const auto other : {where == 0 ? NO_OWNER : where - 1, where + 1}) {
        const bool inStood = std::ranges::any_of(
            stood, [other](const auto& one) { return one.first == other; });
        if (other == NO_OWNER || other >= points.size() ||
            points[other].fixed ||
            (inStood && mergedPairAt(chain, std::min(where, other)))) {
          continue;
        }
        const auto& theirs = bodyOf(other);
        const std::unordered_set<std::size_t> cells(theirs.begin(),
                                                    theirs.end());
        if (std::ranges::any_of(bodyOf(where), [&](const std::size_t cell) {
              return cells.contains(cell);
            })) {
          restore();
          out.lost = 2;
          return out;
        }
      }
    }
    const auto first = at > 0 ? at - 1 : at;
    const auto last = std::min(hi, points.size() - 2);
    out.firstEdge = first;
    std::vector<std::size_t> order;
    for (auto from = first; from <= last; ++from) {
      order.push_back(from);
    }
    const auto lay = [&](const std::vector<std::size_t>& sequence,
                         std::vector<Path>& ways) {
      ways.assign(order.size(), Path{});
      std::vector<const Path*> laid;
      std::uint32_t lost = 0;
      for (const auto from : sequence) {
        auto& way = ways[from - first];
        const RoutingObjective objective{.source = sourceOf(points[from]),
                                         .target = targetOf(points[from + 1])};
        const Edge edge{.chain = chain,
                        .from = from,
                        .to = from + 1,
                        .terminal =
                            points[from].fixed || points[from + 1].fixed};
        prefixFence = laid.empty() ? nullptr : &laid;
        way = routeEdge(wires, objective, edge);
        prefixFence = nullptr;
        ++greedyRouted;
        if (way.empty()) {
          ++lost;
          continue;
        }
        laid.push_back(&way);
      }
      return lost;
    };
    // The edges this run lays again stand open; every other edge of the
    // chain stands where it is.
    fenceEverything = true;
    openChain = chain;
    openLo = first;
    openHi = last + 1;
    std::vector<Path> ways;
    out.lost = lay(order, ways);
    if (out.lost > 0 && order.size() > 1) {
      std::vector<Path> other;
      const std::vector<std::size_t> reversed(order.rbegin(), order.rend());
      const auto lostOther = lay(reversed, other);
      if (lostOther < out.lost) {
        out.lost = lostOther;
        ways = std::move(other);
      }
    }
    fenceEverything = false;
    openChain = NO_OWNER;
    openLo = 0;
    openHi = 0;
    out.ways = std::move(ways);
    std::uint64_t cost = 0;
    for (std::size_t k = 0; k < order.size(); ++k) {
      const auto& way = out.ways[k];
      cost +=
          BEND_UNIT * angleCostOf(way, targetOf(points[order[k] + 1]).heading);
      cost += way.size();
      const RoutingObjective ends{
          .source = sourceOf(points[order[k]]),
          .target = targetOf(points[order[k] + 1]),
      };
      if (std::ranges::any_of(way, [&](const PathPoint& cell) {
            return inAMeander(ends, cell.x, cell.y);
          })) {
        cost += MEANDER_PENALTY;
      }
    }
    if (out.ways.size() >= 2 && !out.ways[0].empty() && !out.ways[1].empty()) {
      const auto one = out.ways[0].size();
      const auto two = out.ways[1].size();
      cost += std::max(one, two) - std::min(one, two);
    }
    for (const auto& [where, which] : stood) {
      if (couplers[points[where].coupler].options[which].secondStraight > 0) {
        cost += DOGLEG_PENALTY;
      }
      if (const auto& coupler = couplers[points[where].coupler];
          padMeetsOtherChains(wires, chain, coupler.options[which])) {
        cost += PAD_PENALTY;
      }
    }
    out.cost = cost;
    restore();
    return out;
  }

  /// Writes what one run of the greedy search found, for the process that
  /// waits on the run.
  static void putGreedyCost(forked::Writer& out, const GreedyCost& cost) {
    out.put(cost.cost);
    out.put(static_cast<std::uint64_t>(cost.firstEdge));
    out.put(static_cast<std::uint64_t>(cost.ways.size()));
    for (const auto& way : cost.ways) {
      out.put(way);
    }
    out.put(cost.lost);
  }

  /// Reads what putGreedyCost() wrote.
  [[nodiscard]] static GreedyCost getGreedyCost(forked::Reader& in) {
    GreedyCost cost;
    cost.cost = in.get<std::uint64_t>();
    cost.firstEdge = static_cast<std::size_t>(in.get<std::uint64_t>());
    cost.ways.resize(static_cast<std::size_t>(in.get<std::uint64_t>()));
    for (auto& way : cost.ways) {
      way = in.vector<routing::PathPoint>();
    }
    cost.lost = in.get<std::uint32_t>();
    return cost;
  }

  /// How many runs the greedy search weighs `count` options in at once: one
  /// for fewer than two runs of GREEDY_RUN options or when the budget allows
  /// one process only.
  [[nodiscard]] static std::size_t greedyParts(const std::size_t count) {
    const auto threads = static_cast<std::size_t>(forked::Budget::threads());
    if (threads < 2 || count < 2 * GREEDY_RUN) {
      return 1;
    }
    return std::min(threads, count / GREEDY_RUN);
  }

  /// The run `part` of `parts` over `count` options: consecutive, in order.
  [[nodiscard]] static std::pair<std::size_t, std::size_t>
  partOf(const std::size_t count, const std::size_t parts,
         const std::size_t part) {
    return {count * part / parts, count * (part + 1) / parts};
  }

  /// The passes of the greedy search over one chain, until one moves no coupler
  /// or GREEDY_PASSES are done. In each pass every coupler of the chain is
  /// weighed on every option it offers, its own first, with its neighbors
  /// as they stand, and takes the cheapest of those that leave the fewest
  /// edges without a way. So a coupler that cannot reach one neighbor yet
  /// still keeps the edge to the other. A tie moves it too,
  /// so that the search can walk sideways off a plateau. The ways that the
  /// winner laid are the ways of their edges from then on.
  ///
  /// The other options of a coupler are weighed in runs of consecutive
  /// options. Where there is more than one run, each runs in a task of its
  /// own (runTasks()). A run hands back its best option by the same
  /// rule, and the runs are taken in order. So the winner is the option that
  /// weighing the options one after the other finds.
  ///
  /// @return How many passes moved a coupler.
  std::uint32_t greedyPasses(const std::vector<Wire>& wires,
                             const std::uint32_t chain) {
    const auto& points = chains[chain];
    std::uint32_t improved = 0;
    for (std::uint32_t pass = 0; pass < GREEDY_PASSES; ++pass) {
      bool moved = false;
      for (std::size_t at = 0; at < points.size(); ++at) {
        // The second coupler of a merged pair on a unit moves with the first.
        if (points[at].fixed || tiedToFirst(chain, at)) {
          continue;
        }
        auto& coupler = couplers[points[at].coupler];
        const auto current = coupler.chosen;
        auto best = greedyCostOf(wires, chain, standOf(chain, at, current));
        auto bestOption = current;
        std::vector<std::size_t> others;
        for (const auto option : openOptionsOf(chain, at)) {
          if (option != current) {
            others.push_back(option);
          }
        }
        const auto parts = greedyParts(others.size());
        const auto weigh = [&](const std::size_t part) {
          const auto routed = greedyRouted;
          GreedyCost runBest;
          std::size_t runOption = 0;
          const auto [begin, end] = partOf(others.size(), parts, part);
          for (auto k = begin; k < end; ++k) {
            auto cost =
                greedyCostOf(wires, chain, standOf(chain, at, others[k]));
            if (cost.beats(runBest)) {
              runBest = std::move(cost);
              runOption = others[k];
            }
          }
          forked::Writer out;
          out.put(static_cast<std::uint64_t>(runOption));
          putGreedyCost(out, runBest);
          out.put(greedyRouted - routed);
          greedyRouted = routed;
          return out.take();
        };
        const auto take = [&](const std::size_t /*part*/,
                              const std::string& answer) {
          forked::Reader in(answer);
          const auto option = static_cast<std::size_t>(in.get<std::uint64_t>());
          auto cost = getGreedyCost(in);
          greedyRouted += in.get<std::uint64_t>();
          if (cost.beats(best)) {
            best = std::move(cost);
            bestOption = option;
          }
        };
        // A single run is not worth a fork.
        if (parts == 1) {
          take(0, weigh(0));
        } else {
          runTasks(parts, weigh, take);
        }
        for (std::size_t k = 0; k < best.ways.size(); ++k) {
          chainEdgePaths[chain][best.firstEdge + k] = best.ways[k];
        }
        if (bestOption == current) {
          continue;
        }
        coupler.chosen = bestOption;
        if (mergedPairAt(chain, at)) {
          const auto& mine = coupler.options[bestOption];
          if (mine.mergedWith == points[at + 1].coupler) {
            couplers[points[at + 1].coupler].chosen = mine.mergedOption;
          }
        }
        moved = true;
        tell(std::format(
            "feedline insertion: chain {} pass {}{}coupler of "
            "{} from option {} to {}{}cost {}{}",
            chainSource[chain], pass + 1, FIGURE_SEPARATOR,
            wireId(wires[coupler.wire]), current, bestOption, FIGURE_SEPARATOR,
            best.cost,
            best.lost == 0 ? std::string{}
                           : std::format("{}{} without a way", FIGURE_SEPARATOR,
                                         counted(best.lost, "edge"))));
      }
      if (!moved) {
        break;
      }
      ++improved;
    }
    return improved;
  }

  /// What the greedy search made of one chain: the option of each of its
  /// couplers and the way of each of its edges.
  struct ChainAnswer {
    std::vector<std::size_t> chosen;
    std::vector<Path> ways;
  };

  /// What the greedy search made of a chain, as the chain stands now.
  [[nodiscard]] ChainAnswer answerOf(const std::uint32_t chain) const {
    ChainAnswer answer;
    for (const auto& point : chains[chain]) {
      answer.chosen.push_back(point.fixed ? 0 : couplers[point.coupler].chosen);
    }
    answer.ways = chainEdgePaths[chain];
    return answer;
  }

  /// Writes the answer for one chain, for the process that waits on it.
  static void putAnswer(forked::Writer& out, const ChainAnswer& answer) {
    out.put(answer.chosen);
    out.put(static_cast<std::uint64_t>(answer.ways.size()));
    for (const auto& way : answer.ways) {
      out.put(way);
    }
  }

  /// Reads what putAnswer() wrote.
  [[nodiscard]] static ChainAnswer getAnswer(forked::Reader& in) {
    ChainAnswer answer;
    answer.chosen = in.vector<std::size_t>();
    answer.ways.resize(static_cast<std::size_t>(in.get<std::uint64_t>()));
    for (auto& way : answer.ways) {
      way = in.vector<routing::PathPoint>();
    }
    return answer;
  }

  void takeAnswer(const std::uint32_t chain, const ChainAnswer& answer) {
    const auto& points = chains[chain];
    for (std::size_t at = 0; at < points.size(); ++at) {
      if (!points[at].fixed) {
        couplers[points[at].coupler].chosen = answer.chosen[at];
      }
    }
    chainEdgePaths[chain] = answer.ways;
    foreignRoomStale = true;
  }

  /// The chains after `chain` as they stood before the greedy search: their
  /// couplers back on the options they started on and no edges, so that
  /// `chain` sees what it would see solved after the chains before it. The
  /// return value is what restoreLater() puts back.
  [[nodiscard]] std::vector<std::pair<std::uint32_t, ChainAnswer>>
  asAfter(const std::uint32_t chain, const std::vector<std::size_t>& started) {
    std::vector<std::pair<std::uint32_t, ChainAnswer>> hidden;
    for (auto later = chain + 1; later < chains.size(); ++later) {
      hidden.emplace_back(later, answerOf(later));
      for (const auto& point : chains[later]) {
        if (!point.fixed) {
          couplers[point.coupler].chosen = started[point.coupler];
        }
      }
      for (auto& way : chainEdgePaths[later]) {
        way.clear();
      }
    }
    foreignRoomStale = true;
    return hidden;
  }

  void restoreLater(
      const std::vector<std::pair<std::uint32_t, ChainAnswer>>& hidden) {
    for (const auto& [chain, answer] : hidden) {
      takeAnswer(chain, answer);
    }
  }

  /// Whether a pad of a chain shares a cell with the pad of a coupler of
  /// another chain, as that coupler stands.
  [[nodiscard]] bool padMeetsOtherChains(const std::vector<Wire>& wires,
                                         const std::uint32_t chain,
                                         const CouplerOption& option) {
    ensureForeignRoom(wires, chain);
    return std::ranges::any_of(option.body, [this](const std::size_t cell) {
      return foreignPads.test(cell);
    });
  }

  /// Whether the edges or the pads of a chain meet what another chain leaves
  /// standing: its couplers and their leads and resonators, or the runs of
  /// its terminal edges at their couplers.
  [[nodiscard]] bool meetsOtherChains(const std::vector<Wire>& wires,
                                      const std::uint32_t chain) {
    foreignRoomStale = true;
    ensureForeignRoom(wires, chain);
    grid::BitGrid runs(scene.router.width, scene.router.height);
    const auto width = static_cast<std::int64_t>(scene.router.width);
    closeTerminalRunsBut(
        chain, [&](const std::int64_t x, const std::int64_t y) {
          runs.set(static_cast<std::size_t>((y * width) + x), true);
        });
    const auto meets = [&](const Path& way) {
      return std::ranges::any_of(way, [&](const PathPoint& point) {
        if (point.x >= scene.router.width || point.y >= scene.router.height) {
          return false;
        }
        const auto cell = scene.router.index(point.x, point.y);
        return foreignRoom.test(cell) || runs.test(cell);
      });
    };
    for (const auto& point : chains[chain]) {
      if (!point.fixed) {
        const auto& coupler = couplers[point.coupler];
        const auto& option = coupler.options[coupler.chosen];
        if (meets(option.feedline) ||
            padMeetsOtherChains(wires, chain, option)) {
          return true;
        }
      }
    }
    return std::ranges::any_of(chainEdgePaths[chain], meets);
  }

  // ------------------------------------------------ The parallel tasks

  /// A line or an entry that a forked task reported, for the stage to report
  /// again.
  struct Spoken {
    bool entry = false;
    Detail detail = Detail::Summary;
    std::string text;
    std::vector<Figure> figures;
  };

  /// In a forked task: what the stage reports from now on goes into `said`,
  /// at the level of the report of the stage, and nothing reaches the caller
  /// of the stage.
  void speakInto(const std::shared_ptr<std::vector<Spoken>>& said) {
    std::optional<Detail> level;
    for (const auto detail :
         {Detail::Solver, Detail::Items, Detail::Steps, Detail::Summary}) {
      if (report.wants(detail)) {
        level = detail;
        break;
      }
    }
    if (!level) {
      report = Report();
      return;
    }
    report = Report(
        *level,
        Report::Sinks{
            .line =
                [said](const Detail detail, const std::string_view text) {
                  said->push_back({.entry = false,
                                   .detail = detail,
                                   .text = std::string(text),
                                   .figures = {}});
                },
            .entry =
                [said](const Detail detail, const std::string_view label,
                       const std::vector<Figure>& figures) {
                  said->push_back({.entry = true,
                                   .detail = detail,
                                   .text = std::string(label),
                                   .figures = figures});
                },
            .result = {},
            .progress = {}});
  }

  /// Runs `work(i)` for every `i` below `count` and hands what each returns
  /// to `done(i, bytes)`, in the order of `i`. With a budget for at least two
  /// processes, every task runs in a copy of the stage forked off its state
  /// now (forked::map()). Such a task reports into its answer, and the stage
  /// reports it again before `done` takes the answer. Otherwise the tasks run
  /// one after the other in the stage itself. So `work` must leave the state
  /// of the stage as it found it, and the stage reports the same lines in the
  /// same order either way.
  void
  runTasks(const std::size_t count,
           const std::function<std::string(std::size_t)>& work,
           const std::function<void(std::size_t, const std::string&)>& done) {
    if (forked::Budget::threads() < 2) {
      for (std::size_t index = 0; index < count; ++index) {
        done(index, work(index));
      }
      return;
    }
    const auto inTask = [&](const std::size_t index) {
      const auto said = std::make_shared<std::vector<Spoken>>();
      speakInto(said);
      const auto bytes = work(index);
      forked::Writer out;
      out.put(std::string_view(bytes));
      out.put(static_cast<std::uint64_t>(said->size()));
      for (const auto& spoken : *said) {
        out.put(static_cast<std::uint8_t>(spoken.entry));
        out.put(static_cast<std::uint8_t>(spoken.detail));
        out.put(std::string_view(spoken.text));
        out.put(static_cast<std::uint64_t>(spoken.figures.size()));
        for (const auto& figure : spoken.figures) {
          out.put(std::string_view(figure.text));
          out.put(static_cast<std::uint8_t>(figure.tone));
        }
      }
      return out.take();
    };
    forked::map(
        count, inTask, [&](const std::size_t index, const std::string& answer) {
          forked::Reader in(answer);
          const auto bytes = in.text();
          const auto said = in.get<std::uint64_t>();
          for (std::uint64_t line = 0; line < said; ++line) {
            const bool entry = in.get<std::uint8_t>() != 0;
            const auto detail = static_cast<Detail>(in.get<std::uint8_t>());
            const auto text = in.text();
            std::vector<Figure> figures(
                static_cast<std::size_t>(in.get<std::uint64_t>()));
            for (auto& figure : figures) {
              figure.text = in.text();
              figure.tone = static_cast<Tone>(in.get<std::uint8_t>());
            }
            if (entry) {
              report.entry(detail, text, figures);
            } else {
              report.line(detail, text);
            }
          }
          done(index, bytes);
        });
  }

  /// The greedy search over every chain.
  ///
  /// Every chain is solved on its own, against the other chains as they
  /// stood before any of them moved, and the answers are taken in the order
  /// of the chains. A chain whose edges then run through what a chain before
  /// it left standing is solved again against the chains before it as they
  /// answered and the chains after it as they stood. The chains of one round
  /// are solved again against the same state, for up to CHAIN_ROUNDS rounds.
  /// So the answer of a chain does not depend on the order in which the
  /// chains of one round are solved, and the chains of one round run at once,
  /// each in a task of its own (runTasks()).
  void optimizeChainsGreedy(const std::vector<Wire>& wires) {
    const forked::Budget budget(tuning.threads);
    const auto count = static_cast<std::uint32_t>(chains.size());
    std::vector<std::size_t> started(couplers.size());
    for (std::size_t index = 0; index < couplers.size(); ++index) {
      started[index] = couplers[index].chosen;
    }
    // Solves one chain from where it started and puts it back there. The
    // answer and the count of its edge searches are taken later.
    const auto solve = [&](const std::uint32_t chain) {
      const auto before = answerOf(chain);
      for (const auto& point : chains[chain]) {
        if (!point.fixed) {
          couplers[point.coupler].chosen = started[point.coupler];
        }
      }
      for (auto& way : chainEdgePaths[chain]) {
        way.clear();
      }
      foreignRoomStale = true;
      edgeSearches.clear();
      const auto routed = greedyRouted;
      const auto moved = greedyPasses(wires, chain);
      auto answer = answerOf(chain);
      // The commit draws the edge of a chain without a coupler.
      const auto missing =
          std::ranges::all_of(chains[chain], &Waypoint::fixed)
              ? 0
              : std::ranges::count_if(answer.ways, &Path::empty);
      say(std::format(
          "feedline insertion: chain {}{}{} of the passes moved "
          "a coupler{}{}{}{} of {} without a way",
          chainSource[chain], FIGURE_SEPARATOR, moved, FIGURE_SEPARATOR,
          std::format("{} edge searches", greedyRouted - routed),
          FIGURE_SEPARATOR, missing, counted(answer.ways.size(), "edge")));
      takeAnswer(chain, before);
      forked::Writer out;
      putAnswer(out, answer);
      out.put(greedyRouted - routed);
      greedyRouted = routed;
      return out.take();
    };
    const auto read = [&](const std::string& bytes) {
      forked::Reader in(bytes);
      auto answer = getAnswer(in);
      greedyRouted += in.get<std::uint64_t>();
      return answer;
    };
    std::vector<ChainAnswer> answers(count);
    report.progress("feedline insertion", "greedy", 0, count);
    runTasks(
        count,
        [&](const std::size_t chain) {
          return solve(static_cast<std::uint32_t>(chain));
        },
        [&](const std::size_t chain, const std::string& bytes) {
          answers[chain] = read(bytes);
          report.progress("feedline insertion", "greedy", chain + 1, count);
        });
    for (std::uint32_t chain = 0; chain < count; ++chain) {
      takeAnswer(chain, answers[chain]);
    }
    for (std::uint32_t round = 0; round <= CHAIN_ROUNDS && count > 1; ++round) {
      std::vector<std::uint32_t> meeting;
      for (std::uint32_t chain = 1; chain < count; ++chain) {
        const auto hidden = asAfter(chain, started);
        const bool meets = meetsOtherChains(wires, chain);
        restoreLater(hidden);
        if (meets) {
          meeting.push_back(chain);
        }
      }
      if (meeting.empty()) {
        break;
      }
      std::string names;
      for (const auto chain : meeting) {
        names +=
            (names.empty() ? "" : " ") + std::to_string(chainSource[chain]);
      }
      if (round == CHAIN_ROUNDS) {
        say(std::format("feedline insertion: chains {} still meet a chain "
                        "before them",
                        names));
        break;
      }
      say(std::format("feedline insertion: round {}{}chains {} meet a chain "
                      "before them and are solved again",
                      round + 1, FIGURE_SEPARATOR, names));
      std::vector<ChainAnswer> again(meeting.size());
      runTasks(
          meeting.size(),
          [&](const std::size_t at) {
            const auto hidden = asAfter(meeting[at], started);
            auto bytes = solve(meeting[at]);
            restoreLater(hidden);
            return bytes;
          },
          [&](const std::size_t at, const std::string& bytes) {
            again[at] = read(bytes);
            report.progress("feedline insertion", "greedy again", at + 1,
                            meeting.size());
          });
      for (std::size_t at = 0; at < meeting.size(); ++at) {
        takeAnswer(meeting[at], again[at]);
      }
    }
    say(std::format("feedline insertion: greedy search over {}{}{}",
                    counted(count, "chain"), FIGURE_SEPARATOR,
                    std::format("{} edge searches", greedyRouted)));
  }

  // -------------------------------------------------------- The commit

  /// Commits what the greedy search chose: every coupler on its option, and
  /// every edge as a wire of its own. A way that the greedy search laid is kept
  /// where it still runs between the ports of its edge and lies in the corridor
  /// that holds now; every other edge is searched again in that corridor.
  void commitInsertion(std::vector<Wire>& wires) {
    for (const auto& coupler : couplers) {
      auto& wire = wires[coupler.wire];
      const auto& chosen = coupler.options[coupler.chosen];
      lift(wire);
      wire.objective.source = chosen.anchor;
      wire.fixed.clear();
      wire.routed = false;
      wire.tooShort = false;
      wire.way = chosen.way;
      wire.drawn = true;
      place(wire);
    }
    foreignRoomStale = true;
    for (std::uint32_t chain = 0; chain < chains.size(); ++chain) {
      const auto& points = chains[chain];
      for (std::size_t at = 0; at + 1 < points.size(); ++at) {
        const Edge edge{.chain = chain,
                        .from = at,
                        .to = at + 1,
                        .wire = static_cast<std::uint32_t>(wires.size()),
                        .terminal = points[at].fixed || points[at + 1].fixed};
        Wire wire;
        wire.key = edge.wire;
        wire.slot = static_cast<std::uint32_t>(edges.size());
        wire.feedline = true;
        wire.feasible = true;
        wire.objective.source = sourceOf(points[at]);
        wire.objective.target = targetOf(points[at + 1]);
        edgeWireOf[chain][at] = edge.wire;
        wires.push_back(std::move(wire));
        edges.push_back(edge);
      }
    }
    for (std::size_t index = 0; index < edges.size(); ++index) {
      report.progress("feedline insertion", "edges", index, edges.size());
      const auto edge = edges[index];
      auto& wire = wires[edge.wire];
      const auto& chosen = chainEdgePaths[edge.chain][edge.from];
      const bool fits = !chosen.empty() &&
                        chosen.front().samePlace(wire.objective.source) &&
                        chosen.back().samePlace(wire.objective.target) &&
                        edgeWayStillOpen(wires, wire.objective, edge, chosen);
      wire.way = fits ? chosen : routeEdge(wires, wire.objective, edge);
      const std::string_view how =
          fits ? "as the greedy search laid it" : "searched again";
      wire.drawn = !wire.way.empty();
      // The edges after this one keep off the way it has now.
      chainEdgePaths[edge.chain][edge.from] = wire.way;
      tell(std::format(
          "feedline edge {}{}chain {} from {} to {}{}{}", wire.slot,
          FIGURE_SEPARATOR, chainSource[edge.chain], edge.from, edge.to,
          edge.terminal ? std::format("{}terminal", FIGURE_SEPARATOR)
                        : std::string{},
          wire.drawn ? std::format(
                           "{}{}{}{} eighth turns{}{}", FIGURE_SEPARATOR,
                           counted(wire.way.size(), "cell"), FIGURE_SEPARATOR,
                           angleCostOf(wire.way, wire.objective.target.heading),
                           FIGURE_SEPARATOR, how)
                     : std::format("{}no way", FIGURE_SEPARATOR)));
    }
    report.progress("feedline insertion", "edges", edges.size(), edges.size());
    for (const auto& edge : edges) {
      auto& wire = wires[edge.wire];
      if (!wire.drawn) {
        continue;
      }
      // Join adjacent edges along the far side of the pad. The incoming
      // edge owns that segment unless the chain starts at a termination.
      const auto& points = chains[edge.chain];
      if (edge.from == 0 && !points.front().fixed) {
        const auto& coupler = couplers[points.front().coupler];
        const auto& run = coupler.options[coupler.chosen].feedline;
        wire.way.insert(wire.way.begin(), run.begin(), run.end() - 1);
      }
      if (!points[edge.to].fixed) {
        const auto& coupler = couplers[points[edge.to].coupler];
        const auto& run = coupler.options[coupler.chosen].feedline;
        wire.way.insert(wire.way.end(), run.begin() + 1, run.end());
      }
    }
  }

  /// The words of the band growth in buildCorridor(), kept between calls.
  struct BandWords {
    std::vector<std::uint64_t> free;
    std::vector<std::uint64_t> taken;
    std::vector<std::uint64_t> front;
    std::vector<std::uint64_t> next;
    std::vector<std::int64_t> frontLo;
    std::vector<std::int64_t> frontHi;
    std::vector<std::int64_t> nextLo;
    std::vector<std::int64_t> nextHi;
  };

  const Scene& scene;
  Tuning tuning;
  Report report;
  std::shared_ptr<const MovePrimitives> primitives;
  routing::SearchScratch scratch;
  routing::DubinsRouter router;
  Field field;
  std::map<std::uint32_t, Stencil> stencils;
  /// The cells closed to the search being laid.
  grid::BitGrid corridor;
  /// The price of every cell for the search being laid.
  std::vector<std::uint16_t> proximity;
  std::vector<std::uint64_t> haloSeen;
  std::vector<std::size_t> haloCells;
  BandWords bandWords;
  Box searchBox;
  /// A wall is at most one grid side away (at most 65535 cells).
  std::vector<std::uint16_t> wall;
  /// The cells of the breadth-first search of priceRoom(), in the order found.
  std::vector<std::uint32_t> frontier;
  routing::PathLoopScratch loopScratch;
  CouplerBox couplerBox;
  mutable double quarterTurn = -1.0;
  /// The round of the pass running now, zero-based, and the count of passes.
  std::uint32_t currentRound = 0;
  std::uint32_t sweepSerial = 0;
  /// Whether the length points are priced rather than closed.
  bool pricedLengthPoints = false;
  /// The feedline insertion: the couplers, the chains and their edges, the
  /// pairs merged, and which coupler each resonator has, by key.
  std::vector<Coupler> couplers;
  /// How many resonators ask for a coupler.
  std::size_t ringResonators = 0;
  std::vector<std::vector<Waypoint>> chains;
  std::vector<std::uint32_t> chainSource;
  std::vector<Edge> edges;
  std::vector<MergePair> merges;
  std::unordered_map<std::uint32_t, std::uint32_t> couplerOfWire;
  /// The way of every edge of every chain as the greedy search holds it, and
  /// the wire that draws it once it is committed.
  std::vector<std::vector<Path>> chainEdgePaths;
  std::vector<std::vector<std::uint32_t>> edgeWireOf;
  /// The ring by key, the place of each wire in it by slot, and for every
  /// edge between two couplers the plain wires that cross it.
  std::vector<std::uint32_t> ring;
  std::unordered_map<std::uint32_t, std::uint32_t> ringPlace;
  std::vector<std::vector<std::vector<std::uint32_t>>> bridgers;
  std::vector<LauncherGuard> launcherGuards;
  /// The port approaches, meander boxes and room for the other chains.
  grid::BitGrid approaches;
  grid::BitGrid meanderKeepout;
  grid::BitGrid foreignRoom;
  /// The pads of the couplers of the other chains, part of foreignRoom.
  grid::BitGrid foreignPads;
  std::uint32_t foreignRoomChain = NO_OWNER;
  bool foreignRoomStale = true;
  /// The price of every cell for an edge search: nothing.
  std::vector<std::uint16_t> zeroProximity;
  /// The ways the edge searches found, by the key of their search.
  std::map<std::pair<std::uint64_t, std::uint64_t>, Path> edgeSearches;
  /// The box of the edge search being laid, and whether a slot of it opened
  /// a cell outside the box. Such a search is not kept.
  Box edgeBox;
  bool slotLeftBox = false;
  /// Whether the edge search being laid may enter the boxes of the meanders.
  bool meandersOpen = false;
  /// The other edges of the chain of the edge search being laid, the ways
  /// the caller laid before it, and what fenceCommittedEdges() leaves open.
  std::vector<const Path*> sameChainWays;
  const std::vector<const Path*>* prefixFence = nullptr;
  bool fenceEverything = false;
  std::uint32_t openChain = NO_OWNER;
  std::size_t openLo = 0;
  std::size_t openHi = 0;
  /// What the greedy search did, for its lines, and the edges it drew with the
  /// eighth turns they make in all.
  std::uint64_t greedyRouted = 0;
  std::uint32_t edgesDrawn = 0;
  std::uint64_t edgeTurns = 0;
  /// Whether the couplers are in: the length of a resonator then runs from
  /// its coupler, and the tolerance of the design rule applies to it.
  bool couplersIn = false;
  /// The ways of every resonator that got a meander, by key, each with the box
  /// of its meander.
  mutable std::unordered_map<std::uint32_t,
                             std::vector<std::pair<Path, routing::CellBox>>>
      meanders;
};

// -------------------------------------------------------- Building the wires

/// The cell of the router grid that a cell of the detail grid falls on.
[[nodiscard]] PathPoint onRouter(const grid::GridMetrics& detail,
                                 const grid::GridMetrics& router,
                                 const fbg::DCoord& cell) {
  const auto place = detail.toLayout(cell.x(), cell.y());
  const auto found = router.clampToCell(place);
  return {.x = found.x(), .y = found.y(), .heading = 0, .primitive = 0};
}

/// The path of the Detail stage on the router grid, without repeated cells.
/// It is a seed: the cells of the coarser grid lie apart, and seededWay()
/// joins them.
[[nodiscard]] Path seedOf(const grid::GridMetrics& detail,
                          const grid::GridMetrics& router,
                          const std::vector<fbg::DCoord>& path) {
  Path way;
  way.reserve(path.size());
  for (const auto& cell : path) {
    const auto point = onRouter(detail, router, cell);
    if (way.empty() || !point.samePlace(way.back())) {
      way.push_back(point);
    }
  }
  return way;
}

[[nodiscard]] grid::GridMetrics metricsOf(const fba::GridExtentT& extent) {
  return {.width = extent.width,
          .height = extent.height,
          .origin = extent.origin,
          .cellWidth = extent.cell_width,
          .cellHeight = extent.cell_height};
}

/// The run from the target cell of a wire to its port, in cells and in
/// layout units.
void measureAnchorGap(Wire& wire, const ChipT& chip, const Scene& scene,
                      const std::uint32_t port) {
  const auto exact = scene.router.toCell(chip.ports[port]->center);
  const auto dx = static_cast<double>(wire.objective.target.x) - exact.x();
  const auto dy = static_cast<double>(wire.objective.target.y) - exact.y();
  wire.anchorGapUnits =
      std::hypot(dx * scene.router.cellWidth, dy * scene.router.cellHeight);
  wire.anchorGap = wire.anchorGapUnits /
                   std::min(scene.router.cellWidth, scene.router.cellHeight);
}

/// Every wire the stage draws: the ring first, in the order of the
/// assignment, and the inner circuit after it.
[[nodiscard]] std::vector<Wire> wiresOf(const ChipT& chip,
                                        const GlobalRoutingT& global,
                                        const AssignmentT& assignment,
                                        const DetailRoutingT& detail,
                                        const Scene& scene) {
  const auto detailGrid = metricsOf(*detail.grid);
  std::vector<Wire> wires;
  wires.reserve(assignment.connections.size() + global.connections.size());
  // The target cell of a port and the heading a wire has there.
  const auto place = [&](const std::uint32_t port, const bool leaving,
                         PathPoint& into) {
    const auto cell = scene.targetCell.find(port);
    const auto heading = scene.arrival.find(port);
    if (cell == scene.targetCell.end() || heading == scene.arrival.end() ||
        scene.obstacles.test(cell->second)) {
      return false;
    }
    const auto found = scene.router.cell(cell->second);
    into = {.x = found.x(),
            .y = found.y(),
            .heading =
                leaving ? routing::reverse(heading->second) : heading->second,
            .primitive = 0};
    return true;
  };
  const auto roleOf = [&chip](const std::uint32_t port) {
    return port < chip.ports.size() ? chip.ports[port]->role
                                    : fbd::UnassignedRole::Unset;
  };

  for (std::uint32_t index = 0; index < assignment.connections.size();
       ++index) {
    const auto& connection = *assignment.connections[index];
    Wire wire;
    wire.slot = index;
    wire.key = static_cast<std::uint32_t>(wires.size());
    wire.resonator =
        connection.target_role == fbd::AssignedRole::ResonatorTarget;
    wire.way = seedOf(detailGrid, scene.router, detail.wires[index]->path);
    // A wire starts where the assignment feeds it, which is a point on the
    // ring of launchers and not a port: a resonator is fed on the segment
    // between two launchers. It leaves against the heading a wire arrives
    // at its launcher with.
    const auto launcher = assignment.launchers[index].index();
    if (launcher < chip.ports.size()) {
      const auto heading =
          routing::headingOfOrientation(chip.ports[launcher]->orientation);
      const auto cell = scene.router.clampToCell(assignment.feeds[index]);
      wire.objective.source = {.x = cell.x(),
                               .y = cell.y(),
                               .heading = routing::reverse(heading),
                               .primitive = 0};
      wire.feasible = heading < routing::NUM_HEADINGS;
    }
    wire.targetPort = connection.target.index();
    if (!place(connection.target.index(), false, wire.objective.target)) {
      wire.feasible = false;
    }
    wire.feedsABridge = wire.resonator && roleOf(connection.target.index()) ==
                                              fbd::UnassignedRole::BridgePair;
    // The length of a resonator runs to the port itself, and the way ends on
    // the cell beyond the band of the port, so the gap between the two is
    // part of the length.
    if (wire.resonator && wire.feasible &&
        connection.target.index() < chip.ports.size()) {
      measureAnchorGap(wire, chip, scene, connection.target.index());
    }
    wires.push_back(std::move(wire));
  }

  for (std::uint32_t index = 0; index < global.connections.size(); ++index) {
    const auto& connection = *global.connections[index];
    Wire wire;
    wire.inner = true;
    wire.slot = index;
    wire.key = static_cast<std::uint32_t>(wires.size());
    wire.way = seedOf(detailGrid, scene.router, detail.inner[index]->path);
    wire.targetPort = connection.target.index();
    wire.feasible =
        connection.source != nullptr &&
        place(connection.source->index(), true, wire.objective.source) &&
        place(connection.target.index(), false, wire.objective.target);
    wire.resonatorBeyondBridge =
        connection.source != nullptr &&
        roleOf(connection.source->index()) == fbd::UnassignedRole::BridgePair &&
        roleOf(connection.target.index()) == fbd::UnassignedRole::Resonator;
    if (wire.resonatorBeyondBridge && wire.feasible) {
      measureAnchorGap(wire, chip, scene, connection.target.index());
    }
    wires.push_back(std::move(wire));
  }
  return wires;
}

// ------------------------------------------------------------- The artifact

/// One wire as the artifact carries it.
[[nodiscard]] std::unique_ptr<fba::FinalWireT> wireOf(const Wire& wire,
                                                      const Driver& driver) {
  auto drawn = std::make_unique<fba::FinalWireT>();
  if (wire.drawn) {
    drawn->path.reserve(wire.way.size());
    for (const auto& point : wire.way) {
      drawn->path.emplace_back(point.x, point.y, point.heading);
    }
    drawn->samples = driver.centerline(wire.way);
    drawn->length = routing::polylineLength(drawn->samples);
  }
  return drawn;
}

/// The orientation in degrees that a heading points in, as a port carries it.
[[nodiscard]] double orientationOf(const Heading heading) {
  for (int degrees = 0; degrees < 360; degrees += 45) {
    if (routing::headingOfOrientation(degrees) == heading) {
      return degrees;
    }
  }
  return 0.0;
}

/// The couplers as they stand, for the artifact: the connection each
/// completes, the port it creates and its pad in layout units.
[[nodiscard]] std::vector<std::unique_ptr<fbd::CpwCouplerT>>
couplersOf(const Driver& driver, const std::vector<Wire>& wires,
           const ChipT& chip, const Scene& scene) {
  std::vector<std::unique_ptr<fbd::CpwCouplerT>> list;
  for (const auto& coupler : driver.couplerList()) {
    const auto& option = coupler.options[coupler.chosen];
    const auto& wire = wires[coupler.wire];
    auto made = std::make_unique<fbd::CpwCouplerT>();
    made->connection = fbd::ConnectionRef(wire.slot);
    made->port = std::make_unique<fbd::PortT>();
    made->port->label =
        std::format("{}.coupler", wire.targetPort < chip.ports.size()
                                      ? chip.ports[wire.targetPort]->label
                                      : std::to_string(list.size()));
    made->port->center =
        scene.router.toLayout(option.anchor.x, option.anchor.y);
    // A wire arrives at the port against the heading the resonator leaves it
    // on.
    made->port->orientation =
        orientationOf(routing::reverse(option.way.front().heading));
    made->port->role = fbd::UnassignedRole::Coupler;
    made->center = scene.router.toLayout(option.centre.x, option.centre.y);
    // The pad lies along the feedline, which runs along `orientation`.
    made->rotation = static_cast<fbd::Rotation>(
        1 + static_cast<int>(orientationOf(option.orientation) / 45.0));
    const auto step = [&scene](const routing::HeadingVector v) {
      return std::hypot(v.dx * scene.router.cellWidth,
                        v.dy * scene.router.cellHeight);
    };
    made->length =
        option.run * step(routing::headingVector(option.orientation));
    made->height =
        option.depth *
        step(routing::headingVector(routing::turned(option.orientation, 2)));
    list.push_back(std::move(made));
  }
  return list;
}

/// What every feedline edge runs between, for the artifact. The port of
/// coupler `i` follows the ports of the chip.
[[nodiscard]] std::vector<std::unique_ptr<fba::FeedlineEdgeT>>
feedlineEdgesOf(const Driver& driver, const ChipT& chip) {
  const auto portOf = [&](const Driver::Waypoint& point) {
    return fbd::PortRef(point.fixed ? point.port
                                    : static_cast<std::uint32_t>(
                                          chip.ports.size() + point.coupler));
  };
  std::vector<std::unique_ptr<fba::FeedlineEdgeT>> list;
  for (const auto& edge : driver.edgeList()) {
    const auto& points = driver.chainList()[edge.chain];
    auto made = std::make_unique<fba::FeedlineEdgeT>();
    made->chain = driver.chainSources()[edge.chain];
    made->from = portOf(points[edge.from]);
    made->to = portOf(points[edge.to]);
    made->terminal = edge.terminal;
    list.push_back(std::move(made));
  }
  return list;
}

/// The capacity grid and the detail grid that the earlier steps planned on,
/// without the masks of their scene. The stage refuses what buildScene()
/// refuses about the chip and the grids.
[[nodiscard]] std::pair<grid::GridMetrics, grid::GridMetrics>
plannedGridsOf(const ChipT& chip, const ConfigT& config) {
  if (config.rules == nullptr) {
    throw std::invalid_argument("the configuration carries no design rules");
  }
  if (auto problem = orientationProblem(chip)) {
    throw std::invalid_argument(*std::move(problem));
  }
  const auto capacity = capacityGridOf(chip, config);
  if (auto problem = launcherProblem(chip)) {
    throw std::invalid_argument(*std::move(problem));
  }
  static const fbc::GridParamsT DEFAULTS;
  const auto factor = config.grid != nullptr ? config.grid->detail_factor
                                             : DEFAULTS.detail_factor;
  return {capacity, capacity.refined(factor)};
}

/// Checks the Detail grid and wire counts against the earlier stages.
void requireFittingDetail(const CapacityPlanT& capacity,
                          const grid::GridMetrics& planned,
                          const GlobalRoutingT& global,
                          const AssignmentT& assignment,
                          const DetailRoutingT& detail) {
  const auto* extent = capacity.detail_grid.get();
  if (extent == nullptr) {
    throw std::invalid_argument("the capacity plan has no detail grid");
  }
  if (metricsOf(*extent) != planned) {
    throw std::invalid_argument(
        "the capacity plan was made on another detail grid than the "
        "configuration gives; run the capacity step again");
  }
  if (detail.grid == nullptr || metricsOf(*detail.grid) != planned) {
    throw std::invalid_argument(
        "the detail routing was drawn on another grid than the capacity "
        "plan; run the detail step again");
  }
  if (detail.wires.size() != assignment.connections.size() ||
      detail.inner.size() != global.connections.size()) {
    throw std::invalid_argument(std::format(
        "the detail routing holds {} and {}, the assignment {} and the "
        "global routing {}",
        counted(detail.wires.size(), "wire"),
        counted(detail.inner.size(), "inner wire"),
        counted(assignment.connections.size(), "connection"),
        counted(global.connections.size(), "inner connection")));
  }
  if (assignment.feeds.size() != assignment.connections.size() ||
      assignment.launchers.size() != assignment.connections.size()) {
    throw std::invalid_argument(
        "the assignment does not hold one feed and one launcher per "
        "connection");
  }
  if (std::ranges::any_of(assignment.connections, [](const auto& connection) {
        return connection == nullptr;
      })) {
    throw std::invalid_argument("the assignment misses a ring connection");
  }
  for (const auto& wire : detail.wires) {
    if (wire == nullptr) {
      throw std::invalid_argument("the detail routing misses a wire");
    }
  }
  for (const auto& wire : detail.inner) {
    if (wire == nullptr) {
      throw std::invalid_argument("the detail routing misses an inner wire");
    }
  }
  for (const auto& connection : global.connections) {
    if (connection == nullptr) {
      throw std::invalid_argument(
          "the global routing misses an inner connection");
    }
  }
}

class DubinsFinalRouter final : public IFinalRouter {
public:
  [[nodiscard]] FinalRoutingT
  run(const ChipT& chip, const CapacityPlanT& capacity,
      const GlobalRoutingT& global, const AssignmentT& assignment,
      const DetailRoutingT& detail, const ConfigT& config,
      const Report& report) const override {
    report.progress("rasterizing the chip", "", 0, 0);
    const auto planned = plannedGridsOf(chip, config);
    requireFittingDetail(capacity, planned.second, global, assignment, detail);
    if (const auto problems = finalProblems(chip, config); !problems.empty()) {
      throw std::invalid_argument(problems.front());
    }
    const auto scene = sceneOf(chip, config, planned.first, assignment);
    const auto tuning = tuningOf(config, scene.router);

    auto wires = wiresOf(chip, global, assignment, detail, scene);
    std::vector<std::uint32_t> ring;
    std::vector<std::uint32_t> inner;
    for (const auto& wire : wires) {
      (wire.inner ? inner : ring).push_back(wire.key);
    }
    std::vector<std::uint32_t> every(wires.size());
    std::iota(every.begin(), every.end(), 0U);

    Driver driver(scene, tuning, report);
    driver.sayTheSetting();

    // The pre-feedline routing. The inner circuit runs inside the unit cells,
    // where the room is narrow and there is nothing to steer around, so its
    // wires leave their sources without a straight stub. Then the ring,
    // against the inner circuit and against itself, and the recovery of what
    // the ring left failing.
    driver.sweep(wires, inner,
                 {.name = "inner routing",
                  .rounds = tuning.innerRounds,
                  .maxRelaxation = tuning.maxRelaxation,
                  .reach = tuning.innerReach,
                  .straightStart = 0});
    driver.sayLengthPoints();
    const Pass outer{.name = "outer routing",
                     .rounds = tuning.rounds,
                     .maxRelaxation = tuning.maxRelaxation,
                     .reach = tuning.reach,
                     .straightStart = tuning.straightStart};
    driver.sweep(wires, ring, outer);
    driver.recover(wires, ring, outer);

    FinalRoutingT routing;
    auto extent = std::make_unique<fba::GridExtentT>();
    extent->width = scene.router.width;
    extent->height = scene.router.height;
    extent->origin = scene.router.origin;
    extent->cell_width = scene.router.cellWidth;
    extent->cell_height = scene.router.cellHeight;
    routing.grid = std::move(extent);

    // A phase ends on its entry of the summary, counted with every wire down,
    // so that it says what the design-rule check finds. Each phase keeps a
    // snapshot of its own; the snapshot of the last one also gives the
    // artifact its wires.
    const auto total = static_cast<std::uint32_t>(every.size());
    const auto endPhase = [&](const std::string_view name) {
      auto fails = driver.failsOf(wires, every);
      report.entry(Detail::Summary, name, Driver::phaseFigures(fails, total));
      return fails;
    };
    // With `judged`, the snapshot also gives the artifact its wires, each
    // with its verdict, and its couplers and feedline edges.
    // The list of a phase or of the artifact that a wire goes in.
    using FinalWires = std::vector<std::unique_ptr<fba::FinalWireT>>;
    const auto listOf = [](const Wire& wire, FinalWires& wiresList,
                           FinalWires& innerList,
                           FinalWires& feedlineList) -> FinalWires& {
      if (wire.feedline) {
        return feedlineList;
      }
      return wire.inner ? innerList : wiresList;
    };
    const auto snapshot = [&](const std::string_view name,
                              const Fails* const judged = nullptr) {
      auto phase = std::make_unique<fba::FinalPhaseT>();
      phase->name = name;
      for (const auto& wire : wires) {
        auto drawn = wireOf(wire, driver);
        if (judged != nullptr) {
          auto held = std::make_unique<fba::FinalWireT>(*drawn);
          held->verdict =
              static_cast<fba::FinalVerdict>(judged->verdicts[wire.key]);
          listOf(wire, routing.wires, routing.inner, routing.feedlines)
              .push_back(std::move(held));
          if (!wire.drawn && !wire.inner && !wire.feedline) {
            routing.unresolved.emplace_back(wire.slot);
          }
        }
        listOf(wire, phase->wires, phase->inner, phase->feedlines)
            .push_back(std::move(drawn));
      }
      phase->couplers = couplersOf(driver, wires, chip, scene);
      if (judged != nullptr) {
        routing.couplers = couplersOf(driver, wires, chip, scene);
        routing.feedline_edges = feedlineEdgesOf(driver, chip);
      }
      routing.phases.push_back(std::move(phase));
    };

    auto fails = endPhase(PRE_FEEDLINE_ROUTING);
    snapshot(PRE_FEEDLINE_ROUTING);
    // The pre-feedline refinement: the ring once more, each wire moved to the
    // middle of the room that the wires around it leave.
    if (tuning.refinementRounds > 0) {
      driver.refine(wires, ring,
                    {.name = "outer refinement",
                     .rounds = tuning.refinementRounds,
                     .maxRelaxation = 0,
                     .reach = tuning.refinementReach,
                     .straightStart = tuning.straightStart});
      fails = endPhase(PRE_FEEDLINE_REFINEMENT);
      snapshot(PRE_FEEDLINE_REFINEMENT);
    }
    // The feedline insertion: a coupler on every resonator, and the feedline
    // chains through them. A resonator now runs from its coupler, and the
    // lead or the pad of a coupler can come within the wire spacing of
    // another wire: the feedline-constrained routing draws the wires again.
    // So the wires keep their verdicts, but the insertion counts as bad only
    // the wires that the pre-feedline phases left bad, the feedline edges
    // without a way and the couplers on the pad of another coupler.
    const auto badBefore = fails.broken;
    driver.insertCouplers(wires, assignment);
    driver.sayResonatorLengths(wires);
    fails = driver.failsOf(wires, every);
    driver.addEdgeFails(wires, fails);
    const auto bad =
        badBefore + driver.edgesWithoutWay() + driver.overlappingPads();
    const auto figures = driver.insertionFigures(fails, total, bad);
    report.entry(Detail::Summary, FEEDLINE_INSERTION, figures);
    report.result(figures, bad);
    driver.tellFails("final routing", fails);

    snapshot(FEEDLINE_INSERTION, &fails);
    return routing;
  }
};

} // namespace

std::vector<std::string> finalProblems(const ChipT& chip,
                                       const ConfigT& config) {
  std::vector<std::string> problems;
  if (config.rules == nullptr || detailGridProblem(chip, config).has_value()) {
    return problems;
  }
  grid::GridMetrics router;
  try {
    router = routerGridOf(capacityGridOf(chip, config), config);
  } catch (const std::invalid_argument&) {
    // The configuration check reports a cell size or a snap it refuses.
    return problems;
  } catch (const std::length_error& error) {
    problems.emplace_back(
        std::format("[stages.final] router grid: {}", error.what()));
    return problems;
  }
  const auto& params = finalParamsOf(config);
  const auto cellSize = params.router_cell_size;
  const auto cells = static_cast<std::uint64_t>(router.width) * router.height;
  if (cells > MAX_ROUTER_CELLS) {
    problems.push_back(std::format("[stages.final] router_cell_size {:g} lays "
                                   "a router grid of {} {} {} = {} "
                                   "cells; the limit is {} cells",
                                   cellSize, router.width, TIMES, router.height,
                                   cells, MAX_ROUTER_CELLS));
  }
  if (std::max(router.width, router.height) >
      std::numeric_limits<std::uint16_t>::max()) {
    problems.emplace_back(
        "[stages.final] the router grid exceeds 65535 cells per axis");
  }
  // Scaling a circular turn to rectangular cells gives an ellipse. Its
  // smallest radius of curvature is the minor semiaxis squared over the major.
  const auto [minor, major] = std::minmax(router.cellWidth, router.cellHeight);
  const auto bendRadius = FINAL_BEND_RADIUS * (minor / major) * minor;
  if (config.rules->min_bend_radius > bendRadius) {
    problems.push_back(std::format(
        "[design_rules] min_bend_radius {:g} is larger than the bend radius of "
        "the final step ({:g} layout units on {:g} {} {:g} cells)",
        config.rules->min_bend_radius, bendRadius, router.cellWidth, TIMES,
        router.cellHeight));
  }
  for (const auto& [key, norm, limit] :
       {std::tuple{"bend_penalty_norm", params.bend_penalty_norm,
                   MAX_BEND_PRICE},
        std::tuple{"wire_proximity_penalty_norm",
                   params.wire_proximity_penalty_norm, MAX_CELL_PRICE},
        std::tuple{"static_proximity_penalty_norm",
                   params.static_proximity_penalty_norm, MAX_CELL_PRICE}}) {
    if (!std::isfinite(norm) || norm < 0.0) {
      continue;
    }
    const auto price = norm * (static_cast<double>(router.width) +
                               static_cast<double>(router.height));
    if (std::round(price) > limit) {
      problems.push_back(std::format(
          "[stages.final] {} {:g} comes to {:.0f} on the router grid of {} {} "
          "{} cells; the limit is {}",
          key, norm, price, router.width, TIMES, router.height, limit));
    }
  }
  const auto unit = std::min(router.cellWidth, router.cellHeight);
  // A length that spans more cells than the router grid is long and high
  // reaches past every cell, and the stage sizes its stencils by it.
  const auto extent = static_cast<double>(router.width) + router.height;
  for (const auto& [key, length] :
       {std::pair{"obstacle_penalty_reach", params.obstacle_penalty_reach},
        std::pair{"length_point_clearance", params.length_point_clearance},
        std::pair{"coupler_length", params.coupler_length},
        std::pair{"coupler_height", params.coupler_height},
        std::pair{"coupler_shift", params.coupler_shift},
        std::pair{"coupler_jog", params.coupler_jog}}) {
    if (std::isfinite(length) && length / unit > extent) {
      problems.push_back(std::format(
          "[stages.final] {} {:g} spans more than the {} {} {} cells of the "
          "router grid",
          key, length, router.width, TIMES, router.height));
    }
  }
  // The discs that the relaxation and the length points stamp, as the stage
  // sizes them in tuningOf().
  const auto disc = [](const double radius) {
    return std::numbers::pi * radius * radius;
  };
  const auto clearance =
      std::max(1.0, std::ceil(config.rules->min_wire_spacing / unit));
  // A disc of one more clearance at each level and one beyond the deepest:
  // the sum of k squared from 1 to n is n (n + 1) (2n + 1) / 6.
  const auto discs = static_cast<double>(params.max_relaxation) + 1.0;
  double offsets =
      disc(clearance) * discs * (discs + 1.0) * ((2.0 * discs) + 1.0) / 6.0;
  if (std::isfinite(params.length_point_clearance) &&
      params.length_point_clearance > 0.0) {
    const auto reach = std::ceil(params.length_point_clearance / unit);
    for (std::uint32_t step = 1; step <= LENGTH_POINT_PRICE_STEPS; ++step) {
      offsets += disc(reach * step / LENGTH_POINT_PRICE_STEPS);
    }
  }
  // Merged pairs try every second grid cell inside the shift disc.
  if (std::isfinite(params.coupler_shift) && params.coupler_shift > 0.0 &&
      disc(std::ceil(params.coupler_shift / unit) / 2.0) > MAX_DISC_OFFSETS) {
    problems.push_back(
        std::format("[stages.final] coupler_shift {:g} exceeds the limit of "
                    "{:.0f} million offsets on the router grid",
                    params.coupler_shift, MAX_DISC_OFFSETS / 1e6));
  }
  if (offsets > MAX_DISC_OFFSETS) {
    problems.push_back(std::format(
        "[stages.final] max_relaxation {} and length_point_clearance {:g} "
        "price discs of {:.0f} million cells on the router grid; the limit "
        "is {:.0f} million",
        params.max_relaxation, params.length_point_clearance, offsets / 1e6,
        MAX_DISC_OFFSETS / 1e6));
  }
  return problems;
}

std::unique_ptr<IFinalRouter> makeDubinsFinalRouter() {
  return std::make_unique<DubinsFinalRouter>();
}

} // namespace mqt::scpd::pipeline
