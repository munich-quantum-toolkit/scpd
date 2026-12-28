/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

// The Final stage on the two-qubit fixture: the wires it promises the later
// stages, which is that every wire runs over neighboring cells of the router
// grid from its feed to its target and keeps the wire spacing from every other
// wire; the verdicts it holds against a wire; the snapshots of its phases; and
// what it reports.

#include "MiniFixture.hpp"
#include "mqt-scpd/flatbuffers/artifacts.hpp"
#include "mqt-scpd/flatbuffers/config.hpp"
#include "mqt-scpd/flatbuffers/design.hpp"
#include "mqt-scpd/flatbuffers/geometry.hpp"
#include "mqt-scpd/grid/GridMetrics.hpp"
#include "mqt-scpd/io/Artifacts.hpp"
#include "mqt-scpd/pipeline/Assigner.hpp"
#include "mqt-scpd/pipeline/CapacityPlanner.hpp"
#include "mqt-scpd/pipeline/CorridorRouter.hpp"
#include "mqt-scpd/pipeline/DetailRouter.hpp"
#include "mqt-scpd/pipeline/FinalRouter.hpp"
#include "mqt-scpd/pipeline/GlobalRouter.hpp"
#include "mqt-scpd/pipeline/Report.hpp"
#include "mqt-scpd/pipeline/Stages.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <initializer_list>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

namespace mqt::scpd::pipeline {
namespace {

using flatbuffers::artifacts::ArtifactT;
using flatbuffers::artifacts::DetailWireT;
using flatbuffers::artifacts::FinalVerdict;
using flatbuffers::artifacts::FinalWireT;
using flatbuffers::artifacts::GridExtentT;
using flatbuffers::config::FinalParamsT;
using flatbuffers::design::AssignedRole;
using flatbuffers::design::ConnectionT;
using flatbuffers::design::PortT;
using flatbuffers::design::UnassignedRole;
using flatbuffers::geometry::Point;

/// What the stages before the final router make of the fixture.
struct Planned {
  ChipT chip;
  CapacityPlanT capacity;
  GlobalRoutingT global;
  AssignmentT assignment;
  DetailRoutingT detail;
};

/// Runs the stages before the final router on the fixture.
Planned planMini(const ConfigT& config = test::miniConfig()) {
  Planned planned{.chip = test::miniChip(config),
                  .capacity = {},
                  .global = {},
                  .assignment = {},
                  .detail = {}};
  planned.capacity = makeWatershedPlanner()->run(planned.chip, config, {});
  planned.global =
      makeHananMilpRouter()->run(planned.chip, planned.capacity, config, {});
  planned.assignment = makeOrderedMilpAssigner()->run(
      planned.chip, planned.capacity, planned.global, config, {});
  const auto corridor = makePartitionAStarRouter()->run(
      planned.chip, planned.capacity, planned.assignment, config, {});
  planned.detail = makePixelAStarRouter()->run(
      planned.chip, planned.capacity, planned.global, planned.assignment,
      corridor, config, {});
  return planned;
}

FinalRoutingT routeMini(const Planned& planned, const Report& report = {},
                        const ConfigT& config = test::miniConfig()) {
  return makeDubinsFinalRouter()->run(planned.chip, planned.capacity,
                                      planned.global, planned.assignment,
                                      planned.detail, config, report);
}

/// The message the stage refuses its inputs with, or an empty one when it
/// routes them.
std::string refusalOf(const Planned& planned,
                      const ConfigT& config = test::miniConfig()) {
  try {
    static_cast<void>(routeMini(planned, {}, config));
  } catch (const std::invalid_argument& error) {
    return error.what();
  }
  return {};
}

/// Every wire of a set of wires, the ring first and then the inner circuit,
/// with its name for a failure message.
std::vector<std::pair<std::string, const FinalWireT*>>
wiresOf(const FinalRoutingT& routing) {
  std::vector<std::pair<std::string, const FinalWireT*>> wires;
  wires.reserve(routing.wires.size() + routing.inner.size());
  for (std::size_t index = 0; index < routing.wires.size(); ++index) {
    wires.emplace_back(std::format("wire {}", index),
                       routing.wires[index].get());
  }
  for (std::size_t index = 0; index < routing.inner.size(); ++index) {
    wires.emplace_back(std::format("inner wire {}", index),
                       routing.inner[index].get());
  }
  return wires;
}

/// The router grid that the artifact describes.
grid::GridMetrics gridOf(const FinalRoutingT& routing) {
  return {.width = routing.grid->width,
          .height = routing.grid->height,
          .origin = routing.grid->origin,
          .cellWidth = routing.grid->cell_width,
          .cellHeight = routing.grid->cell_height};
}

/// What a report receives, by kind.
struct Spoken {
  std::vector<std::pair<Detail, std::string>> entries;
  std::vector<std::vector<Figure>> results;
  std::vector<std::optional<std::uint64_t>> fails;
  std::vector<std::string> lines;
  std::uint64_t progressed = 0;

  [[nodiscard]] Report report() {
    return {
        Detail::Items,
        {.line =
             [this](const Detail /*level*/, const std::string_view text) {
               lines.emplace_back(text);
             },
         .entry =
             [this](const Detail level, const std::string_view label,
                    const std::vector<Figure>& /*figures*/) {
               entries.emplace_back(level, std::string(label));
             },
         .result =
             [this](const std::vector<Figure>& figures,
                    const std::optional<std::uint64_t> failed) {
               results.push_back(figures);
               fails.push_back(failed);
             },
         .progress = [this](const std::string_view /*task*/,
                            const std::string_view /*detail*/,
                            const std::uint64_t /*done*/,
                            const std::uint64_t /*total*/) { ++progressed; }}};
  }
};

[[nodiscard]] bool holds(const FinalWireT& wire, const FinalVerdict bit) {
  return (static_cast<std::uint8_t>(wire.verdict) &
          static_cast<std::uint8_t>(bit)) != 0;
}

TEST(FinalRouter, DrawsEveryWireOfTheFixture) {
  const auto planned = planMini();
  const auto routing = routeMini(planned);

  ASSERT_EQ(routing.wires.size(), planned.assignment.connections.size());
  ASSERT_EQ(routing.inner.size(), planned.global.connections.size());
  ASSERT_FALSE(routing.wires.empty());
  for (const auto& [name, wire] : wiresOf(routing)) {
    EXPECT_FALSE(wire->path.empty()) << name;
    ASSERT_GE(wire->samples.size(), 2U) << name;
    double length = 0.0;
    for (std::size_t i = 1; i < wire->samples.size(); ++i) {
      const auto& a = wire->samples[i - 1];
      const auto& b = wire->samples[i];
      length += std::hypot(b.x() - a.x(), b.y() - a.y());
    }
    EXPECT_DOUBLE_EQ(wire->length, length) << name;
    EXPECT_FALSE(holds(*wire, FinalVerdict::Unrouted)) << name;
    EXPECT_FALSE(holds(*wire, FinalVerdict::Open)) << name;
    EXPECT_FALSE(holds(*wire, FinalVerdict::Loop)) << name;
  }
  EXPECT_TRUE(routing.unresolved.empty());
}

TEST(FinalRouter, RejectsArtworkAcrossTheSourceOfAWire) {
  const auto original = planMini();
  const auto baseline = routeMini(original);
  const auto grid = gridOf(baseline);
  for (const bool resonator : {false, true}) {
    auto planned = original;
    const auto connection = std::ranges::find_if(
        planned.assignment.connections, [resonator](const auto& entry) {
          return (entry->target_role == AssignedRole::ResonatorTarget) ==
                 resonator;
        });
    ASSERT_NE(connection, planned.assignment.connections.end());
    const auto slot = static_cast<std::size_t>(
        connection - planned.assignment.connections.begin());
    // The first phase draws every wire from its feed; the feedline insertion
    // later cuts a resonator back to its coupler.
    const auto& path = baseline.phases.front()->wires[slot]->path;
    const auto index = resonator ? 0U : 5U;
    ASSERT_GT(path.size(), index);
    const auto center = grid.toLayout(path[index].x(), path[index].y());
    auto obstacle = std::make_unique<flatbuffers::geometry::PolygonT>();
    const double dx = grid.cellWidth;
    const double dy = grid.cellHeight;
    obstacle->vertices = {{center.x() - dx, center.y() - dy},
                          {center.x() + dx, center.y() - dy},
                          {center.x() + dx, center.y() + dy},
                          {center.x() - dx, center.y() + dy}};
    planned.chip.obstacles.push_back(std::move(obstacle));

    const auto blocked = routeMini(planned);
    EXPECT_TRUE(holds(*blocked.wires[slot], FinalVerdict::Unrouted));
  }
}

TEST(FinalRouter, LaysTheRouterGridOnTheLatticeOfItsSnap) {
  const auto planned = planMini();
  const auto routing = routeMini(planned);
  // The fixture leaves the router grid at its defaults.
  const flatbuffers::config::FinalParamsT params;

  ASSERT_NE(routing.grid, nullptr);
  EXPECT_EQ(routing.grid->cell_width, params.router_cell_size);
  EXPECT_EQ(routing.grid->cell_height, params.router_cell_size);
  const auto snap = params.router_grid_snap;
  EXPECT_EQ(std::fmod(routing.grid->origin.x(), snap), 0.0);
  EXPECT_EQ(std::fmod(routing.grid->origin.y(), snap), 0.0);
}

TEST(FinalRouter, RunsEveryWireOverNeighboringCellsFromItsFeedToItsTarget) {
  const auto planned = planMini();
  const auto routing = routeMini(planned);
  const auto router = gridOf(routing);

  for (const auto& [name, wire] : wiresOf(routing)) {
    const auto& path = wire->path;
    for (std::size_t step = 0; step < path.size(); ++step) {
      ASSERT_TRUE(router.contains(path[step].x(), path[step].y()))
          << name << " leaves the grid";
      EXPECT_LT(path[step].heading(), 8U) << name;
      if (step == 0) {
        continue;
      }
      const auto dx = std::max(path[step].x(), path[step - 1].x()) -
                      std::min(path[step].x(), path[step - 1].x());
      const auto dy = std::max(path[step].y(), path[step - 1].y()) -
                      std::min(path[step].y(), path[step - 1].y());
      EXPECT_TRUE(dx <= 1 && dy <= 1) << name << " jumps at step " << step;
    }
  }
  // A wire of the ring starts on the cell of the router grid that its feed
  // falls on, and a resonator with a coupler on the port of its coupler.
  for (std::size_t index = 0; index < routing.wires.size(); ++index) {
    const auto& path = routing.wires[index]->path;
    ASSERT_FALSE(path.empty());
    const auto coupler =
        std::ranges::find_if(routing.couplers, [index](const auto& entry) {
          return entry->connection.index() == index;
        });
    const auto start = router.clampToCell(coupler == routing.couplers.end()
                                              ? planned.assignment.feeds[index]
                                              : (*coupler)->port->center);
    EXPECT_EQ(path.front().x(), start.x()) << "wire " << index;
    EXPECT_EQ(path.front().y(), start.y()) << "wire " << index;
  }
  EXPECT_FALSE(routing.couplers.empty());
}

/// Check every pair, including the spacing exemption at shared ends.
void expectTheWireSpacing(const ConfigT& config,
                          const bool expectMeeting = false) {
  bool metAtEnds = false;
  const auto planned = planMini(config);
  const auto routing = routeMini(planned, {}, config);
  const auto router = gridOf(routing);
  const auto spacing = config.rules->min_wire_spacing /
                       std::min(router.cellWidth, router.cellHeight);
  const auto wires = wiresOf(routing);
  // Two wires meet where an end of one lies within the clearance of an end
  // of the other; the rule does not bind within one and a half clearances of
  // such ends, as the design-rule check exempts them.
  const auto clearance = std::ceil(spacing);
  for (std::size_t a = 0; a < wires.size(); ++a) {
    for (std::size_t b = a + 1; b < wires.size(); ++b) {
      const auto& one = wires[a].second->path;
      const auto& two = wires[b].second->path;
      ASSERT_FALSE(one.empty());
      ASSERT_FALSE(two.empty());
      std::vector<std::pair<double, double>> meetings;
      for (const auto* x : {&one.front(), &one.back()}) {
        for (const auto* y : {&two.front(), &two.back()}) {
          if (std::hypot(static_cast<double>(x->x()) - y->x(),
                         static_cast<double>(x->y()) - y->y()) <= clearance) {
            meetings.emplace_back(x->x(), x->y());
            meetings.emplace_back(y->x(), y->y());
          }
        }
      }
      metAtEnds |= !meetings.empty();
      for (const auto& p : one) {
        for (const auto& q : two) {
          const auto dx = static_cast<double>(p.x()) - q.x();
          const auto dy = static_cast<double>(p.y()) - q.y();
          if ((dx * dx) + (dy * dy) > spacing * spacing) {
            continue;
          }
          const auto mx = 0.5 * (static_cast<double>(p.x()) + q.x());
          const auto my = 0.5 * (static_cast<double>(p.y()) + q.y());
          const bool met = std::ranges::any_of(meetings, [&](const auto& m) {
            return std::hypot(mx - m.first, my - m.second) <= 1.5 * clearance;
          });
          EXPECT_TRUE(met) << wires[a].first << " at (" << p.x() << ", "
                           << p.y() << ") lies within the wire spacing of "
                           << wires[b].first << " at (" << q.x() << ", "
                           << q.y() << ")";
        }
      }
    }
  }
  if (expectMeeting) {
    EXPECT_TRUE(metAtEnds);
  }
}

TEST(FinalRouter, KeepsTheWireSpacingBetweenWiresThatDoNotMeet) {
  expectTheWireSpacing(test::miniConfig());
}

TEST(FinalRouter, KeepsTheWireSpacingWhereTheEndsOfWiresMeet) {
  // At this spacing, the ends of ring neighbors lie within the clearance of
  // each other, so the wires meet there.
  auto config = test::miniConfig();
  config.rules->min_wire_spacing = 600.0;
  expectTheWireSpacing(config, true);
}

TEST(FinalRouter, KeepsTheWireSpacingWithoutTheProximityPrice) {
  // The fences of the ring neighbors keep the spacing. The proximity price
  // only steers a way within the room the fences leave.
  auto config = test::miniConfig();
  config.stages->final = std::make_unique<flatbuffers::config::FinalParamsT>();
  config.stages->final->wire_proximity_penalty_norm = 0.0;
  expectTheWireSpacing(config);
}

/// A single ring wire with a prescribed Detail path.
struct RingPlan : Planned {
  void port(const std::string_view label, const Point center,
            const double orientation, const UnassignedRole role) {
    auto entry = std::make_unique<PortT>();
    entry->label = label;
    entry->center = center;
    entry->orientation = orientation;
    entry->role = role;
    chip.ports.push_back(std::move(entry));
  }

  grid::GridMetrics grid{};

  void prepare(const ConfigT& config, const double size,
               const AssignedRole targetRole) {
    // Set the grid bounds beyond the wire paths.
    for (const double at : {0.0, size}) {
      auto obstacle = std::make_unique<flatbuffers::geometry::PolygonT>();
      obstacle->vertices = {{at, at}, {at + 1.0, at}, {at, at + 1.0}};
      chip.obstacles.push_back(std::move(obstacle));
    }

    capacity = makeWatershedPlanner()->run(chip, config, {});
    const auto& extent = *capacity.detail_grid;
    grid = {.width = extent.width,
            .height = extent.height,
            .origin = extent.origin,
            .cellWidth = extent.cell_width,
            .cellHeight = extent.cell_height};
    detail.grid = std::make_unique<GridExtentT>(extent);
    auto ring = std::make_unique<ConnectionT>();
    ring->target = flatbuffers::design::PortRef(1);
    ring->target_role = targetRole;
    assignment.connections.push_back(std::move(ring));
    assignment.launchers.emplace_back(0);
    assignment.feeds.push_back(chip.ports.front()->center);
  }

  [[nodiscard]] std::unique_ptr<DetailWireT>
  detailWire(const std::initializer_list<Point> points) const {
    auto wire = std::make_unique<DetailWireT>();
    for (const auto& point : points) {
      wire->path.push_back(grid.clampToCell(point));
    }
    return wire;
  }
};

TEST(FinalRouter,
     RefinementKeepsTheRingClearOfTheInnerCircuitAtSubcellSpacing) {
  auto config = test::miniConfig();
  config.rules->min_wire_spacing = 8.0;
  config.rules->min_obstacle_spacing = 1.0;
  config.rules->min_straight_length = 10.0;
  config.grid->capacity_cells_x = 20;
  config.stages->final = std::make_unique<flatbuffers::config::FinalParamsT>();
  auto& params = *config.stages->final;
  params.router_grid_snap = 10.0;
  params.corridor_spacings = 4;
  params.refinement_corridor_spacings = 50;
  params.wire_proximity_penalty_norm = 0.0;

  RingPlan planned;
  planned.port("launcher", {155.0, 155.0}, 45.0, UnassignedRole::Launcher);
  planned.port("ring target", {655.0, 655.0}, 225.0,
               UnassignedRole::Conventional);
  planned.port("inner source", {505.0, 315.0}, 135.0,
               UnassignedRole::Conventional);
  planned.port("inner target", {315.0, 505.0}, 315.0,
               UnassignedRole::Conventional);
  planned.prepare(config, 800.0, AssignedRole::ConventionalTarget);
  auto inner = std::make_unique<ConnectionT>();
  inner->source = std::make_unique<flatbuffers::design::PortRef>(2);
  inner->target = flatbuffers::design::PortRef(3);
  planned.global.connections.push_back(std::move(inner));

  // The initial corridor takes the ring wire around the inner wire. The
  // wider refinement corridor includes the direct route across that wire.
  planned.detail.wires.push_back(planned.detailWire({{155.0, 155.0},
                                                     {225.0, 225.0},
                                                     {555.0, 225.0},
                                                     {615.0, 285.0},
                                                     {615.0, 595.0},
                                                     {655.0, 655.0}}));
  planned.detail.inner.push_back(
      planned.detailWire({{505.0, 315.0}, {315.0, 505.0}}));
  params.refinement_rounds = 0;
  const auto initial = routeMini(planned, {}, config);
  ASSERT_FALSE(initial.wires.front()->path.empty());
  ASSERT_FALSE(initial.inner.front()->path.empty());
  ASSERT_FALSE(holds(*initial.wires.front(), FinalVerdict::Open));
  ASSERT_FALSE(holds(*initial.inner.front(), FinalVerdict::Open));
  params.refinement_rounds = 1;
  const auto routing = routeMini(planned, {}, config);
  ASSERT_EQ(routing.phases.size(), 4U);
  ASSERT_FALSE(routing.wires.front()->path.empty());
  ASSERT_FALSE(routing.inner.front()->path.empty());
  EXPECT_EQ(routing.wires.front()->path, initial.wires.front()->path);
  EXPECT_FALSE(holds(*routing.wires.front(), FinalVerdict::Open));
  EXPECT_FALSE(holds(*routing.inner.front(), FinalVerdict::Open));

  // Without the inner wire, refinement should take the shortcut.
  planned.global.connections.clear();
  planned.detail.inner.clear();
  const auto clear = routeMini(planned, {}, config);
  ASSERT_FALSE(clear.wires.front()->path.empty());
  EXPECT_LT(clear.wires.front()->length,
            clear.phases.front()->wires.front()->length);
}

TEST(FinalRouter, RefinementKeepsEnoughLengthAfterTheCoupler) {
  auto config = test::miniConfig();
  config.rules->min_wire_spacing = 40.0;
  config.rules->min_obstacle_spacing = 1.0;
  config.rules->min_straight_length = 10.0;
  config.rules->target_resonator_length = 1600.0;
  config.grid->capacity_cells_x = 25;
  config.stages->final = std::make_unique<flatbuffers::config::FinalParamsT>();
  auto& params = *config.stages->final;
  params.router_grid_snap = 10.0;
  params.corridor_spacings = 7;
  params.refinement_corridor_spacings = 45;
  params.wire_proximity_penalty_norm = 0.0;

  RingPlan planned;
  planned.port("launcher", {305.0, 105.0}, 0.0, UnassignedRole::Launcher);
  planned.port("ring target", {1315.0, 105.0}, 180.0,
               UnassignedRole::Resonator);
  planned.prepare(config, 2500.0, AssignedRole::ResonatorTarget);
  // The wide corridor permits a shortcut. Its meander enters the coupler
  // box too late to leave enough wire between the coupler and the qubit.
  planned.detail.wires.push_back(planned.detailWire({{305.0, 105.0},
                                                     {455.0, 105.0},
                                                     {455.0, 505.0},
                                                     {1155.0, 505.0},
                                                     {1155.0, 105.0},
                                                     {1315.0, 105.0}}));
  // The refinement keeps the way of the routing phase. The feedline
  // insertion then cuts the resonator back to its coupler, and its edges keep
  // off the meander of that way, however many ways the refinement refused.
  for (const auto rounds : {1U, 5U}) {
    params.refinement_rounds = rounds;
    Spoken spoken;
    const auto routing = routeMini(planned, spoken.report(), config);
    ASSERT_EQ(routing.phases.size(), 4U);
    const auto& refined = *routing.phases[1]->wires.front();
    ASSERT_FALSE(refined.path.empty());
    EXPECT_EQ(refined.path, routing.phases.front()->wires.front()->path);
    EXPECT_TRUE(std::ranges::any_of(spoken.lines, [](const auto& line) {
      return line.find("keep clear of 1 meander") != std::string::npos;
    })) << rounds;
  }
}

TEST(FinalRouter, MakesAResonatorTheTargetLengthOrMarksItShort) {
  // At 1300 the coupler of the first resonator jogs, and at 1900 its lead
  // runs longer than its plain reckoning. Either may not leave the resonator
  // longer than the target length and the tolerance. At 2200 the resonator
  // turns back to the pad of its coupler, where the feedline runs.
  for (const auto target : {0.0, 1300.0, 1900.0, 2200.0}) {
    auto config = test::miniConfig();
    if (target > 0.0) {
      config.rules->target_resonator_length = target;
    }
    const auto planned = planMini(config);
    Spoken spoken;
    const auto routing = routeMini(planned, spoken.report(), config);
    const auto router = gridOf(routing);
    const auto longest = config.rules->target_resonator_length +
                         config.rules->resonator_length_tolerance;
    const auto shortest = config.rules->target_resonator_length -
                          config.rules->resonator_length_tolerance;
    std::size_t resonators = 0;
    std::size_t shortOnes = 0;
    for (std::size_t index = 0; index < routing.wires.size(); ++index) {
      const auto& connection = *planned.assignment.connections[index];
      if (connection.target_role != AssignedRole::ResonatorTarget) {
        continue;
      }
      ++resonators;
      const auto& wire = *routing.wires[index];
      ASSERT_FALSE(wire.path.empty());
      // The length of a resonator runs on from the last cell of its way to
      // the port itself.
      const auto& port = *planned.chip.ports[connection.target.index()];
      const auto end =
          router.toLayout(wire.path.back().x(), wire.path.back().y());
      const auto total = wire.length + std::hypot(end.x() - port.center.x(),
                                                  end.y() - port.center.y());
      // The insertion leaves a resonator with a coupler at least the target
      // length less the shortfall. The feedline-constrained routing draws the
      // resonator again and judges it by the tolerance below.
      if (std::ranges::any_of(routing.couplers, [index](const auto& coupler) {
            return coupler->connection.index() == index;
          })) {
        const auto inserted =
            std::ranges::find_if(routing.phases, [](const auto& phase) {
              return phase->name == FEEDLINE_INSERTION;
            });
        ASSERT_NE(inserted, routing.phases.end());
        const auto& cut = *(*inserted)->wires[index];
        const auto cutEnd =
            router.toLayout(cut.path.back().x(), cut.path.back().y());
        const auto cutTotal =
            cut.length + std::hypot(cutEnd.x() - port.center.x(),
                                    cutEnd.y() - port.center.y());
        const auto least = config.rules->target_resonator_length *
                           (1.0 - FinalParamsT{}.coupler_max_shortfall);
        EXPECT_GE(cutTotal, least - 1e-6) << "wire " << index;
      }
      // Once the couplers are in, a resonator is short when it misses the
      // target length by more than the tolerance of the design rule.
      if (holds(wire, FinalVerdict::Short)) {
        ++shortOnes;
        EXPECT_LT(total, shortest + 1e-6) << "wire " << index;
      } else {
        EXPECT_GE(total, shortest - 1e-6) << "wire " << index;
      }
      EXPECT_LE(total, longest + 1e-6)
          << "wire " << index << " at target " << target;
    }
    EXPECT_EQ(resonators, 2U);
    // No feedline edge touches the resonator of a coupler, the coupler of
    // the edge included. A resonator meets the edges of its coupler at the
    // pad, where its way starts; as the design-rule check does, the rule
    // does not bind within one and a half clearances of that place.
    const auto spacing = config.rules->min_wire_spacing /
                         std::min(router.cellWidth, router.cellHeight);
    for (const auto& coupler : routing.couplers) {
      const auto& wire = *routing.wires[coupler->connection.index()];
      const auto& pad = wire.path.front();
      for (const auto& edge : routing.feedlines) {
        for (const auto& cell : edge->path) {
          if (std::hypot(static_cast<double>(cell.x()) -
                             static_cast<double>(pad.x()),
                         static_cast<double>(cell.y()) -
                             static_cast<double>(pad.y())) <= 1.5 * spacing) {
            continue;
          }
          EXPECT_TRUE(std::ranges::none_of(
              wire.path,
              [&cell](const auto& other) {
                return std::abs(int(cell.x()) - int(other.x())) <= 1 &&
                       std::abs(int(cell.y()) - int(other.y())) <= 1;
              }))
              << "wire " << coupler->connection.index() << " at target "
              << target;
        }
      }
    }
    // The report line of a resonator measures it as its verdict does.
    EXPECT_EQ(std::ranges::count_if(spoken.lines,
                                    [](const std::string& line) {
                                      return line.starts_with("resonator ") &&
                                             line.find(", short of ") !=
                                                 std::string::npos;
                                    }),
              static_cast<std::ptrdiff_t>(shortOnes));
  }
}

TEST(FinalRouter, KeepsAnEdgeWhereAnotherEdgeHasNoWay) {
  // At this length the edge between the two couplers has no way, but the
  // terminal edge of the chain does.
  auto config = test::miniConfig();
  config.rules->target_resonator_length = 1600.0;
  config.stages->final = std::make_unique<flatbuffers::config::FinalParamsT>();
  config.stages->final->refinement_rounds = 0;
  config.stages->final->coupler_max_shortfall = 0.6;
  const auto routing = routeMini(planMini(config), {}, config);
  EXPECT_EQ(routing.couplers.size(), 2U);
  ASSERT_EQ(routing.feedlines.size(), 2U);
  EXPECT_TRUE(holds(*routing.feedlines.front(), FinalVerdict::Unrouted));
  EXPECT_FALSE(routing.feedlines.back()->path.empty());
}

TEST(FinalRouter, SnapshotsEachPhase) {
  const auto planned = planMini();
  const auto routing = routeMini(planned);
  auto config = test::miniConfig();
  config.stages->final = std::make_unique<flatbuffers::config::FinalParamsT>();
  config.stages->final->refinement_rounds = 0;
  const auto unrefined = routeMini(planned, {}, config);

  const auto checkWires = [](const auto& snapshot, const auto& final) {
    ASSERT_EQ(snapshot.size(), final.size());
    for (std::size_t i = 0; i < final.size(); ++i) {
      auto expected = *final[i];
      expected.verdict = FinalVerdict::NONE;
      EXPECT_EQ(*snapshot[i], expected) << i;
    }
  };
  ASSERT_EQ(unrefined.phases.size(), 3U);
  EXPECT_EQ(unrefined.phases.front()->name, PRE_FEEDLINE_ROUTING);
  EXPECT_EQ(unrefined.phases[1]->name, FEEDLINE_INSERTION);
  EXPECT_EQ(unrefined.phases.back()->name, FEEDLINE_CONSTRAINED_ROUTING);
  ASSERT_EQ(routing.phases.size(), 4U);
  const auto& routed = *routing.phases.front();
  EXPECT_EQ(routed.name, PRE_FEEDLINE_ROUTING);
  EXPECT_EQ(routed.wires.size(), unrefined.phases.front()->wires.size());
  for (std::size_t i = 0; i < routed.wires.size(); ++i) {
    EXPECT_EQ(*routed.wires[i], *unrefined.phases.front()->wires[i]) << i;
  }
  const auto& refined = *routing.phases[1];
  EXPECT_EQ(refined.name, PRE_FEEDLINE_REFINEMENT);
  const auto& inserted = *routing.phases[2];
  EXPECT_EQ(inserted.name, FEEDLINE_INSERTION);
  // The last phase is the result.
  const auto& constrained = *routing.phases.back();
  EXPECT_EQ(constrained.name, FEEDLINE_CONSTRAINED_ROUTING);
  checkWires(constrained.wires, routing.wires);
  checkWires(constrained.inner, routing.inner);
  checkWires(constrained.feedlines, routing.feedlines);
  ASSERT_EQ(constrained.couplers.size(), routing.couplers.size());
  for (std::size_t i = 0; i < routing.couplers.size(); ++i) {
    EXPECT_EQ(*constrained.couplers[i], *routing.couplers[i]) << i;
  }
  // Only the feedline insertion draws feedline edges and puts couplers in.
  ASSERT_FALSE(routing.feedlines.empty());
  EXPECT_EQ(routing.feedline_edges.size(), routing.feedlines.size());
  EXPECT_FALSE(routing.couplers.empty());
  EXPECT_EQ(inserted.feedlines.size(), routing.feedlines.size());
  EXPECT_EQ(inserted.couplers.size(), routing.couplers.size());
  for (const auto* const before : {&routed, &refined}) {
    EXPECT_TRUE(before->feedlines.empty());
    EXPECT_TRUE(before->couplers.empty());
  }
  checkWires(refined.inner, routed.inner);
  ASSERT_EQ(refined.wires.size(), routed.wires.size());
  std::size_t moved = 0;
  for (std::size_t i = 0; i < routed.wires.size(); ++i) {
    if (!routed.wires[i]->path.empty()) {
      EXPECT_FALSE(refined.wires[i]->path.empty()) << i;
    }
    moved += refined.wires[i]->path == routed.wires[i]->path ? 0 : 1;
  }
  EXPECT_GT(moved, 0U);
}

TEST(FinalRouter, WritesAnArtifactThatPassesValidation) {
  const auto planned = planMini();
  ArtifactT artifact;
  artifact.producer = "test";
  artifact.output.Set(routeMini(planned));

  EXPECT_TRUE(io::validate(artifact).empty());
  EXPECT_TRUE(io::validate(artifact, planned.chip).empty());
}

TEST(FinalRouter, GivesTheSameAnswerTwice) {
  const auto planned = planMini();
  const auto first = routeMini(planned);
  Spoken spoken;
  const auto second = routeMini(planned, spoken.report());

  EXPECT_TRUE(first == second);
}

TEST(FinalRouter, GivesTheSameAnswerForEveryNumberOfThreads) {
  // At this target length both resonators of the fixture get a coupler, and
  // the feedline insertion weighs their options in more than one run.
  const auto configWith = [](const std::uint32_t threads) {
    auto config = test::miniConfig();
    config.rules->target_resonator_length = 650.0;
    config.stages->final = std::make_unique<FinalParamsT>();
    config.stages->final->threads = threads;
    return config;
  };
  const auto planned = planMini(configWith(1));
  const auto routeWith = [&](const std::uint32_t threads, Spoken& spoken) {
    return routeMini(planned, spoken.report(), configWith(threads));
  };
  Spoken alone;
  const auto first = routeWith(1, alone);
  ASSERT_FALSE(first.couplers.empty());
  for (const std::uint32_t threads : {2U, 4U}) {
    Spoken spoken;
    const auto routing = routeWith(threads, spoken);
    EXPECT_TRUE(routing == first) << threads;
    EXPECT_EQ(spoken.lines, alone.lines) << threads;
    EXPECT_EQ(spoken.entries, alone.entries) << threads;
  }
}

TEST(FinalRouter, ReportsItsPhasesAndItsResultOnce) {
  const auto planned = planMini();
  Spoken spoken;
  const auto routing = routeMini(planned, spoken.report());

  // The result counts the feedline edges among the wires.
  const auto total =
      routing.wires.size() + routing.inner.size() + routing.feedlines.size();
  const auto drawn = std::format("drawn {}/{}", total, total);
  // The refinement sweeps forward and backward by turns.
  std::vector<std::pair<Detail, std::string>> phases{
      {Detail::Summary, std::string(PRE_FEEDLINE_ROUTING)}};
  const auto rounds = FinalParamsT{}.refinement_rounds;
  for (std::uint32_t round = 1; round <= rounds; ++round) {
    phases.emplace_back(Detail::Steps,
                        std::format("round {} {}", round,
                                    round % 2 == 1 ? "forward" : "backward"));
  }
  phases.emplace_back(Detail::Steps, "outer refinement");
  phases.emplace_back(Detail::Summary, std::string(PRE_FEEDLINE_REFINEMENT));
  EXPECT_FALSE(std::ranges::search(spoken.entries, phases).empty());
  const auto inserted = std::ranges::find(
      spoken.entries,
      std::pair{Detail::Summary, std::string(FEEDLINE_INSERTION)});
  ASSERT_NE(inserted, spoken.entries.end());
  EXPECT_NE(std::find(inserted, spoken.entries.end(),
                      std::pair{Detail::Summary,
                                std::string(FEEDLINE_CONSTRAINED_ROUTING)}),
            spoken.entries.end());
  EXPECT_GT(spoken.progressed, 0U);
  ASSERT_EQ(spoken.results.size(), 1U);
  const auto shortWires =
      std::ranges::count_if(routing.wires, [](const auto& wire) {
        return holds(*wire, FinalVerdict::Short);
      });
  ASSERT_GT(shortWires, 0);
  ASSERT_EQ(spoken.fails.size(), 1U);
  EXPECT_EQ(spoken.fails.front(), 0U);
  const auto shortText = std::format("short {}", shortWires);
  EXPECT_TRUE(std::ranges::any_of(
      spoken.results.front(),
      [&shortText](const Figure& figure) { return figure.text == shortText; }));
  EXPECT_TRUE(std::ranges::any_of(
      spoken.results.front(),
      [&drawn](const Figure& figure) { return figure.text == drawn; }));
  EXPECT_TRUE(
      std::ranges::any_of(spoken.results.front(), [](const Figure& figure) {
        return figure.text == "crossing 0";
      }));
}

TEST(FinalRouter, MergesNeighboringCouplersWithNoWireBetweenThem) {
  // At this target length both resonators of the fixture get a coupler. The
  // two couplers are neighbors of the chain with no wire between them, so the
  // insertion tries to place them as one unit.
  auto config = test::miniConfig();
  config.rules->target_resonator_length = 650.0;
  const auto planned = planMini(config);
  Spoken spoken;
  const auto routing = routeMini(planned, spoken.report(), config);

  ASSERT_EQ(routing.couplers.size(), 2U);
  ASSERT_EQ(routing.feedlines.size(), routing.feedline_edges.size());
  ASSERT_EQ(routing.feedlines.size(), 2U);
  std::size_t without = 0;
  for (std::size_t index = 0; index < routing.feedlines.size(); ++index) {
    const auto& edge = *routing.feedlines[index];
    EXPECT_EQ(edge.path.empty(), holds(edge, FinalVerdict::Unrouted)) << index;
    without += edge.path.empty() ? 1 : 0;
  }
  ASSERT_EQ(spoken.fails.size(), 1U);
  EXPECT_EQ(spoken.fails.front(), without);
  EXPECT_TRUE(std::ranges::any_of(spoken.lines, [](const std::string& line) {
    return line.find("merges the couplers") != std::string::npos;
  }));
}

TEST(FinalRouter, InsertsNoCouplerOnAResonatorThatNoOptionFits) {
  // At this target length, what is left of either resonator behind any place
  // of a coupler is longer than the target, so neither gets a coupler and no
  // chain has a feedline edge.
  auto config = test::miniConfig();
  config.rules->target_resonator_length = 500.0;
  const auto planned = planMini(config);
  Spoken spoken;
  const auto routing = routeMini(planned, spoken.report(), config);

  EXPECT_TRUE(routing.couplers.empty());
  EXPECT_TRUE(routing.feedlines.empty());
  EXPECT_TRUE(routing.feedline_edges.empty());
  EXPECT_EQ(std::ranges::count_if(spoken.lines,
                                  [](const std::string& line) {
                                    return line.ends_with("no option fits");
                                  }),
            2);
  ASSERT_EQ(spoken.fails.size(), 1U);
  EXPECT_EQ(spoken.fails.front(), 0U);
}

/// The wire spacing of the benchmark chips on a small router grid, with a
/// target length that no coupler place fits.
ConfigT launcherToLauncherConfig() {
  auto config = test::miniConfig();
  config.rules->min_wire_spacing = 185.0;
  config.rules->min_obstacle_spacing = 1.0;
  config.rules->min_straight_length = 10.0;
  config.rules->target_resonator_length = 50.0;
  config.grid->capacity_cells_x = 25;
  config.stages->final = std::make_unique<flatbuffers::config::FinalParamsT>();
  auto& params = *config.stages->final;
  params.router_grid_snap = 10.0;
  params.corridor_spacings = 7;
  params.wire_proximity_penalty_norm = 0.0;
  return config;
}

/// A chip with two launchers and one resonator. The one chain runs from the
/// first launcher past the resonator to the second; under
/// launcherToLauncherConfig() the resonator gets no coupler, so its feedline
/// runs straight from launcher to launcher. With `walled`, artwork stands in
/// front of the second launcher, so no feedline reaches it.
RingPlan launcherToLauncherPlan(const ConfigT& config, const bool walled) {
  RingPlan planned;
  planned.port("launcher", {105.0, 1105.0}, 0.0, UnassignedRole::Launcher);
  planned.port("ring target", {2105.0, 105.0}, 180.0,
               UnassignedRole::Resonator);
  planned.port("other launcher", {105.0, 2105.0}, 0.0,
               UnassignedRole::Launcher);
  if (walled) {
    auto wall = std::make_unique<flatbuffers::geometry::PolygonT>();
    wall->vertices = {
        {155.0, 1855.0}, {455.0, 1855.0}, {455.0, 2355.0}, {155.0, 2355.0}};
    planned.chip.obstacles.push_back(std::move(wall));
  }
  planned.prepare(config, 3000.0, AssignedRole::ResonatorTarget);
  planned.assignment.feeds.front() = {1105.0, 105.0};
  planned.detail.wires.push_back(
      planned.detailWire({{1105.0, 105.0}, {2105.0, 105.0}}));
  auto chain = std::make_unique<flatbuffers::artifacts::FeedlineChainT>();
  chain->nodes = {0};
  chain->start = std::make_unique<flatbuffers::design::PortRef>(0);
  chain->end = std::make_unique<flatbuffers::design::PortRef>(2);
  planned.assignment.chains.push_back(std::move(chain));
  return planned;
}

TEST(FinalRouter,
     DrawsTheFeedlineOfAChainWithoutACouplerFromLauncherToLauncher) {
  const auto config = launcherToLauncherConfig();
  const auto planned = launcherToLauncherPlan(config, false);
  Spoken spoken;
  const auto routing = routeMini(planned, spoken.report(), config);

  EXPECT_TRUE(routing.couplers.empty());
  ASSERT_EQ(routing.feedlines.size(), 1U);
  EXPECT_FALSE(routing.feedlines.front()->path.empty());
  ASSERT_EQ(spoken.fails.size(), 1U);
  EXPECT_EQ(spoken.fails.front(), 0U);
}

TEST(FinalRouter, RejectsInvalidFeedlineEndpointsAndRingNodes) {
  const auto config = launcherToLauncherConfig();
  auto planned = launcherToLauncherPlan(config, false);
  planned.assignment.chains.front()->end =
      std::make_unique<flatbuffers::design::PortRef>(1);
  EXPECT_THROW(static_cast<void>(routeMini(planned, {}, config)),
               std::invalid_argument);
  planned.assignment.chains.front()->end.reset();
  planned.assignment.chains.front()->nodes = {1};
  EXPECT_THROW(static_cast<void>(routeMini(planned, {}, config)),
               std::invalid_argument);
}

TEST(FinalRouter, RefusesAnExcessiveCouplerShift) {
  auto config = launcherToLauncherConfig();
  auto planned = launcherToLauncherPlan(config, false);
  planned.port("distant launcher", {100005.0, 1105.0}, 180.0,
               UnassignedRole::Launcher);
  config.grid->capacity_cells_x = 500;
  config.stages->final->coupler_shift = 90000.0;
  EXPECT_TRUE(std::ranges::any_of(
      finalProblems(planned.chip, config), [](const auto& issue) {
        return issue.find("coupler_shift") != std::string::npos;
      }));
}

TEST(FinalRouter, CountsAFeedlineEdgeWithoutAWayAsAFail) {
  // The wall blocks the end of a short stub and the middle of a long one.
  for (const double length : {10.0, 500.0}) {
    SCOPED_TRACE(length);
    auto config = launcherToLauncherConfig();
    config.rules->min_straight_length = length;
    const auto planned = launcherToLauncherPlan(config, true);
    Spoken spoken;
    const auto routing = routeMini(planned, spoken.report(), config);

    ASSERT_EQ(routing.feedlines.size(), 1U);
    const auto& edge = *routing.feedlines.front();
    EXPECT_TRUE(edge.path.empty());
    EXPECT_TRUE(holds(edge, FinalVerdict::Unrouted));
    // An edge without a way is a fail of the stage, and the result counts
    // the edge among the wires.
    ASSERT_EQ(spoken.fails.size(), 1U);
    EXPECT_EQ(spoken.fails.front(), 1U);
    const auto drawn = std::format("drawn {}/{}", routing.wires.size(),
                                   routing.wires.size() + 1);
    EXPECT_TRUE(std::ranges::any_of(
        spoken.results.front(),
        [&drawn](const Figure& figure) { return figure.text == drawn; }));
  }
}

TEST(FinalRouter, SolvesAChainAgainThatMeetsAChainBeforeIt) {
  // Two chains of one resonator each cross the chip, one from left to right
  // and one from bottom to top, so the second meets the first. The second is
  // solved again, and its edges may cross the first. The bottom launcher lies
  // below the first chain, so the two chains cannot stay apart, and the
  // feedline-constrained routing finds the edges that meet open.
  auto config = launcherToLauncherConfig();
  config.rules->target_resonator_length = 700.0;
  RingPlan planned;
  planned.port("left launcher", {105.0, 1505.0}, 0.0, UnassignedRole::Launcher);
  planned.port("lower target", {905.0, 305.0}, 180.0,
               UnassignedRole::Resonator);
  planned.port("right launcher", {2895.0, 1505.0}, 180.0,
               UnassignedRole::Launcher);
  planned.port("bottom launcher", {1905.0, 105.0}, 90.0,
               UnassignedRole::Launcher);
  planned.port("top launcher", {1905.0, 2895.0}, 270.0,
               UnassignedRole::Launcher);
  planned.port("upper target", {905.0, 2705.0}, 180.0,
               UnassignedRole::Resonator);
  planned.prepare(config, 3000.0, AssignedRole::ResonatorTarget);
  planned.assignment.feeds.front() = {305.0, 305.0};
  planned.detail.wires.push_back(
      planned.detailWire({{305.0, 305.0}, {905.0, 305.0}}));
  auto upper = std::make_unique<ConnectionT>();
  upper->target = flatbuffers::design::PortRef(5);
  upper->target_role = AssignedRole::ResonatorTarget;
  planned.assignment.connections.push_back(std::move(upper));
  planned.assignment.launchers.emplace_back(3);
  planned.assignment.feeds.emplace_back(305.0, 2705.0);
  planned.detail.wires.push_back(
      planned.detailWire({{305.0, 2705.0}, {905.0, 2705.0}}));
  for (const auto& [node, start, end] :
       {std::tuple{0U, 0U, 2U}, std::tuple{1U, 3U, 4U}}) {
    auto chain = std::make_unique<flatbuffers::artifacts::FeedlineChainT>();
    chain->nodes = {node};
    chain->start = std::make_unique<flatbuffers::design::PortRef>(start);
    chain->end = std::make_unique<flatbuffers::design::PortRef>(end);
    planned.assignment.chains.push_back(std::move(chain));
  }

  Spoken spoken;
  const auto routing = routeMini(planned, spoken.report(), config);

  EXPECT_EQ(routing.couplers.size(), 2U);
  ASSERT_EQ(routing.feedlines.size(), 4U);
  for (const auto& edge : routing.feedlines) {
    EXPECT_FALSE(edge->path.empty());
  }
  EXPECT_TRUE(std::ranges::any_of(spoken.lines, [](const std::string& line) {
    return line.find("chains 1 meet a chain before them") != std::string::npos;
  }));
  EXPECT_TRUE(std::ranges::any_of(routing.feedlines, [](const auto& edge) {
    return holds(*edge, FinalVerdict::Open);
  }));
  // The repair tries other options of the couplers, and its trials give the
  // same answer when they run in parallel.
  EXPECT_TRUE(std::ranges::any_of(spoken.lines, [](const std::string& line) {
    return line.starts_with("feedline repair: trial ");
  }));
  config.stages->final->threads = 2;
  Spoken parallel;
  const auto forked = routeMini(planned, parallel.report(), config);
  EXPECT_TRUE(forked == routing);
  EXPECT_EQ(parallel.lines, spoken.lines);
}

TEST(FinalRouter, PlacesTwoNeighboringCouplersAsOneUnit) {
  // Two resonators stand side by side, and one chain runs from the left
  // launcher through both couplers to the right launcher. No wire runs
  // between the two, so their couplers get options built as one unit, and
  // every edge of the chain gets a way.
  auto config = launcherToLauncherConfig();
  config.rules->min_wire_spacing = 100.0;
  config.rules->target_resonator_length = 700.0;
  RingPlan planned;
  planned.port("left launcher", {105.0, 1505.0}, 0.0, UnassignedRole::Launcher);
  planned.port("first target", {1105.0, 1805.0}, 270.0,
               UnassignedRole::Resonator);
  planned.port("right launcher", {2895.0, 1505.0}, 180.0,
               UnassignedRole::Launcher);
  planned.port("second target", {1405.0, 1805.0}, 270.0,
               UnassignedRole::Resonator);
  planned.prepare(config, 3000.0, AssignedRole::ResonatorTarget);
  planned.assignment.feeds.front() = {1105.0, 1105.0};
  planned.detail.wires.push_back(
      planned.detailWire({{1105.0, 1105.0}, {1105.0, 1805.0}}));
  auto second = std::make_unique<ConnectionT>();
  second->target = flatbuffers::design::PortRef(3);
  second->target_role = AssignedRole::ResonatorTarget;
  planned.assignment.connections.push_back(std::move(second));
  planned.assignment.launchers.emplace_back(2);
  planned.assignment.feeds.emplace_back(1405.0, 1105.0);
  planned.detail.wires.push_back(
      planned.detailWire({{1405.0, 1105.0}, {1405.0, 1805.0}}));
  auto chain = std::make_unique<flatbuffers::artifacts::FeedlineChainT>();
  chain->nodes = {0, 1};
  chain->start = std::make_unique<flatbuffers::design::PortRef>(0);
  chain->end = std::make_unique<flatbuffers::design::PortRef>(2);
  planned.assignment.chains.push_back(std::move(chain));

  Spoken spoken;
  const auto routing = routeMini(planned, spoken.report(), config);

  EXPECT_EQ(routing.couplers.size(), 2U);
  ASSERT_EQ(routing.feedlines.size(), 3U);
  for (const auto& edge : routing.feedlines) {
    EXPECT_FALSE(edge->path.empty());
  }
  // Each pair of edges meets on the far side of the coupler pad.
  for (std::size_t i = 1; i < routing.feedlines.size(); ++i) {
    const auto& before = *routing.feedlines[i - 1];
    const auto& after = *routing.feedlines[i];
    ASSERT_FALSE(before.path.empty());
    ASSERT_FALSE(after.path.empty());
    EXPECT_EQ(before.path.back(), after.path.front());
    ASSERT_FALSE(before.samples.empty());
    ASSERT_FALSE(after.samples.empty());
    EXPECT_EQ(before.samples.back(), after.samples.front());
  }
  const auto merge =
      std::ranges::find_if(spoken.lines, [](const std::string& line) {
        return line.find("merges the couplers") != std::string::npos;
      });
  ASSERT_NE(merge, spoken.lines.end());
  EXPECT_EQ(merge->find(" 0 of "), std::string::npos) << *merge;
  // The repair reaches no bad wire only because the straight runs of its
  // edges may touch the terminal edges, which the feedline-constrained
  // routing draws again (runMeetsItsChain()).
  ASSERT_EQ(spoken.fails.size(), 1U);
  EXPECT_EQ(spoken.fails.front(), 0U);

  // The same pair in the opposite ring order has a conventional wire
  // between its resonators. Only the assigned direction counts.
  planned.port("plain target", {2105.0, 305.0}, 180.0,
               UnassignedRole::Conventional);
  auto plain = std::make_unique<ConnectionT>();
  plain->target = flatbuffers::design::PortRef(4);
  plain->target_role = AssignedRole::ConventionalTarget;
  planned.assignment.connections.push_back(std::move(plain));
  planned.assignment.launchers.emplace_back(0);
  planned.assignment.feeds.emplace_back(305.0, 305.0);
  planned.detail.wires.push_back(
      planned.detailWire({{305.0, 305.0}, {2105.0, 305.0}}));
  planned.assignment.chains.front()->nodes = {1, 0};
  Spoken reverse;
  const auto separate = routeMini(planned, reverse.report(), config);
  ASSERT_EQ(separate.couplers.size(), 2U);
  EXPECT_TRUE(std::ranges::none_of(reverse.lines, [](const auto& line) {
    return line.find("merges the couplers") != std::string::npos;
  }));
}

TEST(FinalRouter, RecoversTheWiresThatTheClosedLengthPointsLeaveWithoutAWay) {
  // Length points closed over the whole target length leave the short
  // resonator of the fixture no way in the refinement. The recovery and the
  // refinement then price the length points instead of closing them.
  auto config = test::miniConfig();
  config.rules->target_resonator_length = 2450.0;
  config.stages->final = std::make_unique<flatbuffers::config::FinalParamsT>();
  config.stages->final->length_point_clearance = 1000.0;
  config.stages->final->length_point_band = 1.0;
  config.stages->final->wire_proximity_penalty_norm = 0.01;
  const auto planned = planMini(config);
  Spoken spoken;
  const auto routing = routeMini(planned, spoken.report(), config);

  EXPECT_TRUE(std::ranges::any_of(spoken.entries, [](const auto& entry) {
    return entry.second == "outer recovery";
  }));
  for (const auto* const round : {"round 1 forward", "round 2 backward"}) {
    const auto priced = std::format(
        "outer refinement {}: 1 of 1 wire found a way with the length points "
        "priced",
        round);
    EXPECT_NE(std::ranges::find(spoken.lines, priced), spoken.lines.end())
        << priced;
  }
  EXPECT_TRUE(routing.unresolved.empty());
  for (const auto& [name, wire] : wiresOf(routing)) {
    EXPECT_FALSE(wire->path.empty()) << name;
  }
}

TEST(FinalRouter, PricesTheOppositeWireOnlyOnce) {
  auto config = test::miniConfig();
  config.stages->final = std::make_unique<flatbuffers::config::FinalParamsT>();
  auto& params = *config.stages->final;
  params.rounds = params.refinement_rounds = 1;
  params.max_relaxation = 0;
  params.bend_penalty_norm = 0.0;
  params.wire_proximity_penalty_norm = 0.01;
  params.length_point_band = 1.0;
  params.length_point_clearance = 600.0;
  params.length_point_price = 4;

  auto planned = planMini(config);
  auto& ring = planned.assignment;
  // Route the second wire past the first resonator's length point.
  ring.feeds[1] = ring.feeds.back();
  ring.launchers[1] = ring.launchers.back();
  // A blocked third feed contributes no path or length point. Removing it
  // leaves the same resonator on both sides of the second wire.
  ring.feeds[2] = {200.0, 200.0};
  planned.detail.wires[2]->path.clear();
  // Both shortened rings keep only the first resonator of the chain.
  ASSERT_EQ(ring.chains.size(), 1U);
  ring.chains.front()->nodes = {0};
  const auto route = [&](const std::size_t size) {
    ring.ring.resize(size);
    ring.connections.resize(size);
    ring.launchers.resize(size);
    ring.feeds.resize(size);
    planned.detail.wires.resize(size);
    return routeMini(planned, {}, config);
  };
  const auto three = route(3);
  const auto two = route(2);
  ASSERT_FALSE(three.wires[1]->path.empty());
  EXPECT_EQ(two.wires[1]->path, three.wires[1]->path);
}

TEST(FinalRouter, SearchesOnlyAShortResonatorWithoutThePriceOfTheRoom) {
  // Only the second resonator is short after routing. Keep the first
  // resonator's fitted path when the new path cannot fit its meander.
  auto config = test::miniConfig();
  config.rules->target_resonator_length = 3200.0;
  config.stages->final = std::make_unique<flatbuffers::config::FinalParamsT>();
  config.stages->final->length_point_clearance = 1000.0;
  config.stages->final->length_point_band = 1.0;
  const auto planned = planMini(config);
  Spoken spoken;
  const auto routing = routeMini(planned, spoken.report(), config);

  ASSERT_EQ(planned.assignment.connections.front()->target_role,
            AssignedRole::ResonatorTarget);
  ASSERT_EQ(routing.phases.size(), 4U);
  EXPECT_EQ(routing.phases[1]->wires.front()->path,
            routing.phases.front()->wires.front()->path);
  const auto& connections = planned.assignment.connections;
  const auto shortOne = std::ranges::find_if(
      connections.begin() + 1, connections.end(), [](const auto& connection) {
        return connection->target_role == AssignedRole::ResonatorTarget;
      });
  ASSERT_NE(shortOne, connections.end());
  const auto searchedWithoutRoom = [&spoken](const std::size_t index) {
    const auto refined =
        std::format("wire {}{}round ", index, FIGURE_SEPARATOR);
    return std::ranges::any_of(spoken.lines, [&](const std::string& line) {
      return line.starts_with(refined) &&
             line.find("without the price of the room") != std::string::npos;
    });
  };
  EXPECT_FALSE(searchedWithoutRoom(0));
  EXPECT_TRUE(searchedWithoutRoom(
      static_cast<std::size_t>(shortOne - connections.begin())));
}

TEST(FinalRouter, LeavesAWireWithoutADetailPathUnroutedAndDrawsTheOthers) {
  // The band of every search lies around the way a wire has. A wire that the
  // Detail stage left without a path has no band, so it stays unrouted and
  // releases no neighbor.
  auto planned = planMini();
  ASSERT_GT(planned.detail.wires.size(), 1U);
  planned.detail.wires.front()->path.clear();
  Spoken spoken;
  auto routing = routeMini(planned, spoken.report());

  const auto& lost = *routing.wires.front();
  EXPECT_TRUE(lost.path.empty());
  EXPECT_EQ(lost.length, 0.0);
  EXPECT_TRUE(holds(lost, FinalVerdict::Unrouted));
  ASSERT_EQ(routing.unresolved.size(), 1U);
  EXPECT_EQ(routing.unresolved.front().index(), 0U);
  ASSERT_EQ(spoken.fails.size(), 1U);
  EXPECT_EQ(spoken.fails.front(), 1U);
  const auto released = std::format("wire 0{}relax", FIGURE_SEPARATOR);
  EXPECT_FALSE(std::ranges::any_of(spoken.lines, [&](const std::string& line) {
    return line.starts_with(released);
  }));
  for (std::size_t index = 1; index < routing.wires.size(); ++index) {
    EXPECT_FALSE(routing.wires[index]->path.empty()) << "wire " << index;
    EXPECT_FALSE(holds(*routing.wires[index], FinalVerdict::Unrouted))
        << "wire " << index;
  }
  ArtifactT artifact;
  artifact.producer = "test";
  artifact.output.Set(std::move(routing));
  EXPECT_TRUE(io::validate(artifact).empty());
  EXPECT_TRUE(io::validate(artifact, planned.chip).empty());
}

TEST(FinalRouter, ReleasesNoNeighborWithTheRelaxationTurnedOff) {
  // The short resonator of the fixture relaxes, because a way without room
  // for its meander counts as no way. At max_relaxation 0 it releases nothing.
  const auto relaxes = [](const std::vector<std::string>& lines) {
    const auto level = std::format("{}relax ", FIGURE_SEPARATOR);
    return std::ranges::any_of(lines, [&](const std::string& line) {
      return line.find(level) != std::string::npos;
    });
  };
  const auto planned = planMini();
  Spoken relaxed;
  static_cast<void>(routeMini(planned, relaxed.report()));
  EXPECT_TRUE(relaxes(relaxed.lines));

  auto config = test::miniConfig();
  config.stages->final = std::make_unique<flatbuffers::config::FinalParamsT>();
  config.stages->final->max_relaxation = 0;
  Spoken spoken;
  static_cast<void>(routeMini(planned, spoken.report(), config));
  EXPECT_FALSE(relaxes(spoken.lines));
}

TEST(FinalRouter, LeavesTheGridOpenWhenTheLaunchersStandOnOneRow) {
  // Chip.port0 and Chip.port2 stand on the row y = 200. With the other two
  // launchers taken out of the chip, the launchers span no rectangle, and the
  // grid stays open beyond them.
  auto planned = planMini();
  for (auto& port : planned.chip.ports) {
    if (port->role == flatbuffers::design::UnassignedRole::Launcher &&
        port->center.y() != 200.0) {
      port->role = flatbuffers::design::UnassignedRole::Unset;
    }
  }
  // This fixture no longer has the launchers of the original chain.
  planned.assignment.chains.clear();
  const auto routing = routeMini(planned);

  for (const auto& [name, wire] : wiresOf(routing)) {
    EXPECT_FALSE(wire->path.empty()) << name;
    EXPECT_FALSE(holds(*wire, FinalVerdict::Unrouted)) << name;
  }
}

TEST(FinalRouter, RefusesABendRadiusLargerThanItsMoveSet) {
  const auto planned = planMini();
  auto config = test::miniConfig();
  config.rules->min_bend_radius = 60.0;

  EXPECT_NE(refusalOf(planned, config).find("min_bend_radius 60 is larger"),
            std::string::npos);
}

TEST(FinalRouter, RefusesADetailRoutingOfAnotherAssignment) {
  auto planned = planMini();
  ASSERT_FALSE(planned.detail.wires.empty());
  planned.assignment.connections.front().reset();
  EXPECT_NE(refusalOf(planned).find("ring connection"), std::string::npos);
  planned.detail.wires.pop_back();

  EXPECT_NE(refusalOf(planned).find("detail routing holds"), std::string::npos);
}

TEST(FinalRouter, RefusesAPlanMadeOnAnotherDetailGrid) {
  const auto planned = planMini();
  auto config = test::miniConfig();
  config.grid->capacity_cells_x += 1;

  EXPECT_NE(refusalOf(planned, config).find("another detail grid"),
            std::string::npos);
}

TEST(FinalRouter, RefusesADetailRoutingDrawnOnAnotherGrid) {
  auto planned = planMini();
  planned.detail.grid->width += 1;

  EXPECT_NE(refusalOf(planned).find("detail routing was drawn"),
            std::string::npos);
}

} // namespace
} // namespace mqt::scpd::pipeline
