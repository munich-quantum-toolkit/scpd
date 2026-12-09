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
#include "mqt-scpd/pipeline/Report.hpp"
#include "mqt-scpd/pipeline/Stages.hpp"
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
#include <bit>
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
void alongDisc(const grid::GridMetrics& grid, const Path& way,
               const Stencil& stencil, const Apply& apply) {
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

  /// Draws every wire of the ring again, priced by the room it has, so that
  /// a wire with room to spare moves to the middle of it.
  ///
  /// The refinement sweeps the ring for the rounds of the pass, forward and
  /// backward in turn, and gives every wire with a way of its own one search.
  /// It releases no wire. A wire keeps the way it had when the search finds
  /// none, or when the way found comes within the wire spacing of other
  /// wires in more cells than the way it had, or adds wire crossings.
  void refine(std::vector<Wire>& wires,
              const std::vector<std::uint32_t>& members, const Pass& pass) {
    const auto total = static_cast<std::uint32_t>(members.size());
    if (total == 0) {
      sayFails(pass.name, {}, 0);
      return;
    }
    // A ring of fewer than 2 * refinement_fence_pairs wires has fewer pairs to
    // fence.
    const auto fenced = std::min(tuning.refinementFencePairs, total / 2);
    say(std::format("{}: {}{}{}{}band {}{}{} to each side fenced", pass.name,
                    counted(total, "wire"), FIGURE_SEPARATOR,
                    counted(pass.rounds, "round"), FIGURE_SEPARATOR,
                    counted(pass.reach, "cell"), FIGURE_SEPARATOR,
                    counted(fenced, "ring neighbor")));
    // Whether a resonator has a way long enough, from the pass before or
    // from this one. A way it keeps is then long enough too, so a search
    // without the price of the room buys nothing.
    Refinement refinement{.fitted = std::vector<std::uint8_t>(wires.size()),
                          .nearBefore = std::vector<std::uint8_t>(wires.size()),
                          .nearAfter = std::vector<std::uint8_t>(wires.size()),
                          .diagonals = {}};
    if (tuning.spacing < 1.0) {
      for (const auto& wire : wires) {
        if (wire.drawn) {
          indexDiagonals(wire.way, wire.key, refinement.diagonals);
        }
      }
    }
    for (const auto member : members) {
      const auto& wire = wires[member];
      refinement.fitted[wire.key] =
          (wire.drawn && needsLength(wire) &&
           lengthOf(wire.way) >= requiredLength(wire, wire.way))
              ? 1
              : 0;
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
      if (!wire.drawn) {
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
      const auto length = needsLength(wire) ? lengthOf(wire.way) : 0.0;
      wire.tooShort =
          needsLength(wire) && length < requiredLength(wire, wire.way);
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
    if (tuning.targetLength <= 0.0) {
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
      const bool enough = lengthOf(wire.way) >= required;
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
    if (!wire.resonator || wire.feedsABridge) {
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

  /// The length of the lead of a coupler: a quarter turn and its straight
  /// run, in cells.
  [[nodiscard]] double leadLength() const {
    if (lead < 0.0) {
      const auto straight =
          static_cast<double>(
              std::max(tuning.couplerLeadStraight, tuning.straightStart)) +
          tuning.couplerLeadMargin;
      lead = straight;
      for (const auto& move : primitives->of(0)) {
        if (move.exitHeading == 2) {
          lead += routing::polylineLength(move.samples, tuning.cellSize);
          break;
        }
      }
    }
    return lead;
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
      result.note =
          std::format("meander from {:.0f} to {:.0f} cells for {:.0f}",
                      made.lengthBefore, made.lengthAfter, required);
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
    priceLengthBands(wire, {&before, &after});
    priceFartherLengthBands(wires, members, slot);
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
    std::vector<std::uint8_t> fitted;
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

  /// Whether the new route makes a wire fail that the old route kept clear of.
  [[nodiscard]] static bool hasNewOwners(const Refinement& refinement) {
    return std::ranges::mismatch(refinement.nearBefore, refinement.nearAfter,
                                 std::greater_equal{})
               .in1 != refinement.nearBefore.end();
  }

  /// What the wires of one round of the refinement came to.
  struct Refined {
    /// Wires that took another way.
    std::uint32_t moved = 0;
    /// Wires searched again with the length points priced, and how many of
    /// them found a way.
    std::uint32_t pricedTried = 0;
    std::uint32_t pricedFound = 0;
    /// Resonators searched again without the price of the room, and how
    /// many of them found a way long enough. The check against the wires
    /// close by can still keep the old way.
    std::uint32_t roomlessTried = 0;
    std::uint32_t roomlessTaken = 0;
  };

  /// The ground of a search of the refinement: the band around the way of
  /// the wire, fenced by `refinementFencePairs` ring neighbors to each side,
  /// the length points of its two ring neighbors closed, and every cell priced
  /// by the room it leaves. While the length points are priced, they are
  /// priced on top of the room.
  void closeRefinement(const std::vector<Wire>& wires,
                       const std::vector<std::uint32_t>& members,
                       const std::uint32_t slot, const Pass& pass) {
    const auto total = static_cast<std::uint32_t>(members.size());
    const auto& wire = wires[members[slot]];
    const auto& before = wires[ringNeighbour(members, slot, -1)];
    const auto& after = wires[ringNeighbour(members, slot, 1)];
    buildCorridor(wire, pass.reach);
    // Beyond the wire opposite in the ring, a pair fences the wires that
    // fenced it already. The loop runs up to the opposite wire itself, which
    // both sides of an even ring reach: a cell closed twice stays closed. The
    // farther length points of priceFartherLengthBands() stop short of the
    // opposite wire, because a band priced twice would cost twice.
    for (std::uint32_t pair = 1;
         pair <= tuning.refinementFencePairs && 2 * pair <= total; ++pair) {
      fence(wire, {&wires[ringNeighbour(members, slot,
                                        -static_cast<std::int64_t>(pair))],
                   &wires[ringNeighbour(members, slot, pair)]});
    }
    closeLengthBands(wire, {&before, &after});
    priceRoom();
    priceLengthBands(wire, {&before, &after});
    priceFartherLengthBands(wires, members, slot);
  }

  /// One wire of a round of the refinement.
  ///
  /// The search runs on the ground of closeRefinement(). When it finds no
  /// way, the wire is searched once more with the length points priced
  /// rather than closed. A resonator is lengthened as in the sweep. When its
  /// way has no room for the meander and it has no way long enough yet, it
  /// is searched once more without the price of the room. The length points
  /// stay as the search before left them, closed or priced.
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
    bool priced = false;
    if (found.empty() && tuning.lengthPointRadius != 0 &&
        tuning.lengthPointPrice != 0) {
      ++counts.pricedTried;
      priced = true;
      pricedLengthPoints = true;
      closeRefinement(wires, members, slot, pass);
      pricedLengthPoints = false;
      found = search(wire, pass.straightStart);
      counts.pricedFound += found.empty() ? 0U : 1U;
      note += std::format("{}length points priced", FIGURE_SEPARATOR);
    }
    bool atLength = false;
    if (needsLength(wire)) {
      // A search without the price of the room enters no cell that the
      // search before could not enter, so it helps only a way too short.
      bool tooShort = false;
      if (!found.empty()) {
        const auto made = lengthen(wire, found);
        note += std::string(FIGURE_SEPARATOR) + made.note;
        if (!made.reached) {
          found.clear();
          tooShort = true;
        }
      }
      if (tooShort && refinement.fitted[wire.key] == 0 &&
          tuning.wireProximityPenalty != 0) {
        ++counts.roomlessTried;
        // The retry keeps the corridor and changes only the prices.
        const auto& before = wires[ringNeighbour(members, slot, -1)];
        const auto& after = wires[ringNeighbour(members, slot, 1)];
        resetPrices(0);
        pricedLengthPoints = priced;
        priceLengthBands(wire, {&before, &after});
        priceFartherLengthBands(wires, members, slot);
        pricedLengthPoints = false;
        auto again = search(wire, pass.straightStart);
        std::string said("no way");
        bool reached = false;
        if (!again.empty()) {
          const auto made = lengthen(wire, again);
          said = made.note;
          reached = made.reached;
        }
        if (reached) {
          found = std::move(again);
          ++counts.roomlessTaken;
        }
        note += std::format("{}without the price of the room: {}",
                            FIGURE_SEPARATOR, said);
      }
      atLength = !found.empty();
    }
    const auto id = wireId(wire);
    const auto where = std::format("round {} {}", currentRound + 1,
                                   forward ? "forward" : "backward");
    if (!found.empty()) {
      // A way too close to a wire that the old way kept clear of would make
      // that wire fail, however few its cells.
      std::ranges::fill(refinement.nearBefore, 0);
      std::ranges::fill(refinement.nearAfter, 0);
      const auto closeBefore =
          conflictsIn(had, wire, wires, refinement.nearBefore);
      const auto closeAfter =
          conflictsIn(found, wire, wires, refinement.nearAfter);
      if (closeAfter > closeBefore) {
        note +=
            std::format("{}{} too close against {} before", FIGURE_SEPARATOR,
                        counted(closeAfter, "cell"), closeBefore);
        found.clear();
      } else if (hasNewOwners(refinement)) {
        note += std::format("{}too close to a wire that the old way kept "
                            "clear of",
                            FIGURE_SEPARATOR);
        found.clear();
      } else if (!refinement.diagonals.empty()) {
        // At subcell spacing, a crossing can miss every occupied cell.
        std::ranges::fill(refinement.nearBefore, 0);
        std::ranges::fill(refinement.nearAfter, 0);
        const auto crossedBefore = crossingsIn(
            had, wire, wires, refinement.diagonals, refinement.nearBefore);
        const auto crossedAfter = crossingsIn(
            found, wire, wires, refinement.diagonals, refinement.nearAfter);
        if (crossedAfter > crossedBefore || hasNewOwners(refinement)) {
          note += std::format("{}adds a wire crossing", FIGURE_SEPARATOR);
          found.clear();
        }
      }
    }
    tell(std::format("wire {}{}{}{}refine{}{}{}", id, FIGURE_SEPARATOR, where,
                     FIGURE_SEPARATOR, FIGURE_SEPARATOR,
                     found.empty()
                         ? std::string("kept its way")
                         : std::format("found {} cells", found.size()),
                     note));
    if (!found.empty()) {
      if (found != had) {
        ++counts.moved;
        if (tuning.spacing < 1.0) {
          eraseDiagonals(wire, refinement.diagonals);
          indexDiagonals(found, wire.key, refinement.diagonals);
        }
        wire.way = std::move(found);
      }
      if (atLength) {
        refinement.fitted[wire.key] = 1;
      }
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
    router.attachWireProximity(&proximity);
    router.attachCorridor(&corridor);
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
    /// Grows the box to hold a cell.
    void stretch(const std::int64_t x, const std::int64_t y) {
      if (empty()) {
        *this = {.minX = x, .minY = y, .maxX = x, .maxY = y};
        return;
      }
      minX = std::min(minX, x);
      minY = std::min(minY, y);
      maxX = std::max(maxX, x);
      maxY = std::max(maxY, y);
    }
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
    openBox = {};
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
          const auto row = by0 + static_cast<std::int64_t>(y);
          const auto first =
              bx0 +
              static_cast<std::int64_t>(
                  (w * 64U) + static_cast<std::size_t>(std::countr_zero(bits)));
          const auto last =
              bx0 + static_cast<std::int64_t>(
                        (w * 64U) + 63U -
                        static_cast<std::size_t>(std::countl_zero(bits)));
          openBox.stretch(first, row);
          openBox.stretch(last, row);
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
        openBox.stretch(point.x, point.y);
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
  /// `near`, it also marks the keys of those other wires.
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
            close = true;
            break;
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

  /// The priced length bands of the ring neighbors beyond the pair beside
  /// the wire in `slot`, up to `lengthPointPairs` to each side.
  void priceFartherLengthBands(const std::vector<Wire>& wires,
                               const std::vector<std::uint32_t>& members,
                               const std::uint32_t slot) {
    const auto total = static_cast<std::uint32_t>(members.size());
    const auto& wire = wires[members[slot]];
    for (std::uint32_t pair = 2;
         pair <= tuning.lengthPointPairs && 2 * pair < total; ++pair) {
      priceLengthBands(wire,
                       {&wires[ringNeighbour(members, slot,
                                             -static_cast<std::int64_t>(pair))],
                        &wires[ringNeighbour(members, slot, pair)]});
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

  /// Prices every cell by the room it leaves, so that a way moves to the
  /// middle of the room it has.
  ///
  /// Two chamfer passes give every open cell of the corridor its Chebyshev
  /// distance to the nearest closed cell, its wall. The cells where that
  /// distance peaks are the middle of the room. A breadth-first search from
  /// the middle over the eight neighbors of each open cell gives every open
  /// cell its distance to the middle through the room. A cell costs the wire
  /// proximity price times its share of the way from the middle to the wall:
  /// the middle costs nothing, a cell at the wall the full price, and so does
  /// every closed cell.
  void priceRoom() {
    const auto price = tuning.wireProximityPenalty;
    resetPrices(price);
    if (price == 0 || searchBox.empty() || openBox.empty()) {
      return;
    }
    constexpr std::int32_t unreached = 1'000'000;
    // The open cells grown by one and cut to the grid. The ring around them
    // is closed, and no distance passes a closed cell, so the box gives the
    // distances that the whole grid would give. The band can reach the edge
    // of the search box, so the ring may lie outside it; the ring is only
    // read. At the edge of the grid, the outermost cells are the ring.
    const auto lowX = std::max<std::int64_t>(0, openBox.minX - 1);
    const auto lowY = std::max<std::int64_t>(0, openBox.minY - 1);
    const auto highX =
        std::min<std::int64_t>(scene.router.width - 1, openBox.maxX + 1);
    const auto highY =
        std::min<std::int64_t>(scene.router.height - 1, openBox.maxY + 1);
    const auto boxWidth = highX - lowX + 1;
    const auto cells = static_cast<std::size_t>(boxWidth * (highY - lowY + 1));
    wall.assign(cells, unreached);
    const auto width = static_cast<std::int64_t>(scene.router.width);
    const auto local = [&](const std::int64_t x, const std::int64_t y) {
      return static_cast<std::size_t>(((y - lowY) * boxWidth) + (x - lowX));
    };
    for (auto y = lowY; y <= highY; ++y) {
      for (auto x = lowX; x <= highX; ++x) {
        const bool border = y == lowY || x == lowX || y == highY || x == highX;
        if (border ||
            corridor.test(static_cast<std::size_t>((y * width) + x))) {
          wall[local(x, y)] = 0;
        }
      }
    }
    const auto step = static_cast<std::size_t>(boxWidth);
    // One chamfer pass from the low corner and one from the high corner,
    // over the cells inside the border. The nearest closed cell of a cell is
    // reached through open cells only, so the two passes are exact.
    for (auto y = lowY + 1; y < highY; ++y) {
      for (auto x = lowX + 1; x < highX; ++x) {
        const auto cell = local(x, y);
        if (wall[cell] == 0) {
          continue;
        }
        wall[cell] = std::min({wall[cell], wall[cell - step - 1] + 1,
                               wall[cell - step] + 1, wall[cell - step + 1] + 1,
                               wall[cell - 1] + 1});
      }
    }
    for (auto y = highY - 1; y > lowY; --y) {
      for (auto x = highX - 1; x > lowX; --x) {
        const auto cell = local(x, y);
        if (wall[cell] == 0) {
          continue;
        }
        wall[cell] =
            std::min({wall[cell], wall[cell + 1] + 1, wall[cell + step - 1] + 1,
                      wall[cell + step] + 1, wall[cell + step + 1] + 1});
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
    // The distance to the middle runs through the room: a wall between a
    // cell and the nearest middle makes the way around it count.
    const std::array<std::ptrdiff_t, 8> moves{
        -static_cast<std::ptrdiff_t>(step) - 1,
        -static_cast<std::ptrdiff_t>(step),
        -static_cast<std::ptrdiff_t>(step) + 1,
        -1,
        1,
        static_cast<std::ptrdiff_t>(step) - 1,
        static_cast<std::ptrdiff_t>(step),
        static_cast<std::ptrdiff_t>(step) + 1};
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
  /// The box of the cells the corridor being laid opens.
  Box openBox;
  /// The distances of priceRoom(), over the box it prices.
  std::vector<std::int32_t> wall;
  /// The cells of the breadth-first search of priceRoom(), in the order found.
  std::vector<std::uint32_t> frontier;
  routing::PathLoopScratch loopScratch;
  CouplerBox couplerBox;
  mutable double lead = -1.0;
  /// The round of the pass running now, zero-based, and the count of passes.
  std::uint32_t currentRound = 0;
  std::uint32_t sweepSerial = 0;
  /// Whether the length points are priced rather than closed.
  bool pricedLengthPoints = false;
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
    // so that it says what the design-rule check finds. A phase that another
    // follows keeps a snapshot of its own; the last one shares the wires of
    // the artifact.
    const auto total = static_cast<std::uint32_t>(wires.size());
    const auto endPhase = [&](const std::string_view name) {
      auto fails = driver.failsOf(wires, every);
      report.entry(Detail::Summary, name, Driver::phaseFigures(fails, total));
      return fails;
    };
    // With `judged`, the snapshot also gives the artifact its wires, each
    // with its verdict.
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
          (wire.inner ? routing.inner : routing.wires)
              .push_back(std::move(held));
          if (!wire.drawn && !wire.inner) {
            routing.unresolved.emplace_back(wire.slot);
          }
        }
        (wire.inner ? phase->inner : phase->wires).push_back(std::move(drawn));
      }
      routing.phases.push_back(std::move(phase));
    };

    std::string_view last = PRE_FEEDLINE_ROUTING;
    if (tuning.refinementRounds == 0) {
      driver.sayResonatorLengths(wires);
    }
    auto fails = endPhase(PRE_FEEDLINE_ROUTING);
    // The pre-feedline refinement: the ring once more, each wire moved to the
    // middle of the room that the wires around it leave.
    if (tuning.refinementRounds > 0) {
      snapshot(PRE_FEEDLINE_ROUTING);
      driver.refine(wires, ring,
                    {.name = "outer refinement",
                     .rounds = tuning.refinementRounds,
                     .maxRelaxation = 0,
                     .reach = tuning.refinementReach,
                     .straightStart = tuning.straightStart});
      driver.sayResonatorLengths(wires);
      fails = endPhase(PRE_FEEDLINE_REFINEMENT);
      last = PRE_FEEDLINE_REFINEMENT;
    }
    const auto figures = Driver::phaseFigures(fails, total);
    report.result(figures, fails.broken);
    driver.tellFails("final routing", fails);

    snapshot(last, &fails);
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
        std::pair{"coupler_height", params.coupler_height}}) {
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
