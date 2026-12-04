/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

// The registry: a name, a factory and a list. It exists so that a second
// implementation of a stage is a new file rather than a refactor.

#include "MiniFixture.hpp"
#include "mqt-scpd/flatbuffers/config.hpp"
#include "mqt-scpd/flatbuffers/design.hpp"
#include "mqt-scpd/grid/GridMetrics.hpp"
#include "mqt-scpd/pipeline/CapacityPlanner.hpp"
#include "mqt-scpd/pipeline/Registry.hpp"
#include "mqt-scpd/pipeline/Report.hpp"
#include "mqt-scpd/pipeline/Stages.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace mqt::scpd::pipeline {
namespace {

/// A planner that answers without doing anything, for the registry's own tests.
class StubPlanner final : public ICapacityPlanner {
public:
  [[nodiscard]] CapacityPlanT run(const ChipT& /*chip*/,
                                  const ConfigT& /*config*/,
                                  const Report& /*report*/) const override {
    return {};
  }
};

TEST(Registry, BuildsWhatANameStandsFor) {
  Registry<ICapacityPlanner> registry;
  registry.add("stub", [] { return std::make_unique<StubPlanner>(); });

  EXPECT_TRUE(registry.contains("stub"));
  EXPECT_NE(registry.make("stub"), nullptr);
}

TEST(Registry, ListsItsNamesInOrder) {
  Registry<ICapacityPlanner> registry;
  registry.add("zeta", [] { return std::make_unique<StubPlanner>(); });
  registry.add("alpha", [] { return std::make_unique<StubPlanner>(); });

  // The order is the map's, not the insertion order, so a listing is the same
  // on every run and every platform.
  EXPECT_EQ(registry.names(), (std::vector<std::string>{"alpha", "zeta"}));
}

TEST(Registry, RefusesAnEmptyOrRepeatedName) {
  Registry<ICapacityPlanner> registry;
  const auto factory = [] { return std::make_unique<StubPlanner>(); };
  registry.add("taken", factory);

  EXPECT_THROW(registry.add("", factory), std::invalid_argument);
  EXPECT_THROW(registry.add("taken", factory), std::invalid_argument);
}

TEST(Registry, NamesWhatIsRegisteredWhenAskedForSomethingElse) {
  Registry<ICapacityPlanner> registry;
  registry.add("watershed", [] { return std::make_unique<StubPlanner>(); });

  try {
    static_cast<void>(registry.make("greedy"));
    FAIL() << "an unknown name has to be refused";
  } catch (const std::invalid_argument& error) {
    EXPECT_NE(std::string(error.what()).find("watershed"), std::string::npos);
  }
}

TEST(ShippedRegistries, ShipOneImplementationPerStage) {
  // One entry each is expected rather than a smell: the second one becomes a
  // new file rather than a refactor.
  EXPECT_EQ(capacityPlanners().names(),
            (std::vector<std::string>{"watershed"}));
  EXPECT_EQ(globalRouters().names(), (std::vector<std::string>{"hanan-milp"}));
  EXPECT_EQ(assigners().names(), (std::vector<std::string>{"ordered-milp"}));
  EXPECT_EQ(corridorRouters().names(),
            (std::vector<std::string>{"partition-astar"}));
  EXPECT_EQ(detailRouters().names(), (std::vector<std::string>{"pixel-astar"}));
  EXPECT_EQ(finalRouters().names(), (std::vector<std::string>{"dubins"}));
}

TEST(ShippedRegistries, FallBackToTheDefaultWhenAConfigurationSelectsNothing) {
  const ConfigT bare;
  EXPECT_EQ(selectedCapacityPlanner(bare), "watershed");
  EXPECT_EQ(selectedGlobalRouter(bare), "hanan-milp");
  EXPECT_EQ(selectedAssigner(bare), "ordered-milp");
  EXPECT_EQ(selectedCorridorRouter(bare), "partition-astar");
  EXPECT_EQ(selectedDetailRouter(bare), "pixel-astar");
  EXPECT_EQ(selectedFinalRouter(bare), "dubins");

  ConfigT empty;
  empty.stages = std::make_unique<flatbuffers::config::StageParamsT>();
  empty.stages->capacity =
      std::make_unique<flatbuffers::config::CapacityParamsT>();
  empty.stages->global = std::make_unique<flatbuffers::config::GlobalParamsT>();
  empty.stages->assignment =
      std::make_unique<flatbuffers::config::AssignmentParamsT>();
  empty.stages->corridor =
      std::make_unique<flatbuffers::config::CorridorParamsT>();
  empty.stages->detail = std::make_unique<flatbuffers::config::DetailParamsT>();
  empty.stages->final = std::make_unique<flatbuffers::config::FinalParamsT>();
  EXPECT_EQ(selectedCapacityPlanner(empty), "watershed");
  EXPECT_EQ(selectedGlobalRouter(empty), "hanan-milp");
  EXPECT_EQ(selectedAssigner(empty), "ordered-milp");
  EXPECT_EQ(selectedCorridorRouter(empty), "partition-astar");
  EXPECT_EQ(selectedDetailRouter(empty), "pixel-astar");
  EXPECT_EQ(selectedFinalRouter(empty), "dubins");
}

TEST(ShippedRegistries, HonorAConfiguredName) {
  // The selection returns the configured name as it is; whether the name is
  // registered is what building the stage checks.
  ConfigT config;
  config.stages = std::make_unique<flatbuffers::config::StageParamsT>();
  config.stages->capacity =
      std::make_unique<flatbuffers::config::CapacityParamsT>();
  config.stages->capacity->planner = "other-planner";
  config.stages->global =
      std::make_unique<flatbuffers::config::GlobalParamsT>();
  config.stages->global->router = "other-router";
  config.stages->assignment =
      std::make_unique<flatbuffers::config::AssignmentParamsT>();
  config.stages->assignment->assigner = "other-assigner";
  config.stages->corridor =
      std::make_unique<flatbuffers::config::CorridorParamsT>();
  config.stages->corridor->router = "other-corridors";
  config.stages->detail =
      std::make_unique<flatbuffers::config::DetailParamsT>();
  config.stages->detail->router = "other-details";
  config.stages->final = std::make_unique<flatbuffers::config::FinalParamsT>();
  config.stages->final->router = "other-finals";
  EXPECT_EQ(selectedCapacityPlanner(config), "other-planner");
  EXPECT_EQ(selectedGlobalRouter(config), "other-router");
  EXPECT_EQ(selectedAssigner(config), "other-assigner");
  EXPECT_EQ(selectedCorridorRouter(config), "other-corridors");
  EXPECT_EQ(selectedDetailRouter(config), "other-details");
  EXPECT_EQ(selectedFinalRouter(config), "other-finals");
}

/// The planning steps of a run that takes them all. A function rather than a
/// constant, so that building the list cannot throw before main().
std::vector<std::string> allSteps() {
  return {"capacity", "global", "assign", "corridor", "detail", "final"};
}

/// Whether one of the problems starts with a given text.
bool mentions(const std::vector<std::string>& problems,
              const std::string_view start) {
  return std::ranges::any_of(problems, [&](const std::string& problem) {
    return problem.starts_with(start);
  });
}

TEST(PlanProblems, FindNothingWrongWithTheFixture) {
  EXPECT_TRUE(
      planProblems(test::miniChip(), test::miniConfig(), allSteps()).empty());
}

TEST(PlanProblems, NameAnImplementationThatIsNotRegistered) {
  auto config = test::miniConfig();
  config.stages->global->router = "other-router";
  config.stages->assignment->assigner = "other-assigner";
  config.stages->corridor->router = "other-corridors";
  config.stages->detail =
      std::make_unique<flatbuffers::config::DetailParamsT>();
  config.stages->detail->router = "other-details";
  config.stages->final = std::make_unique<flatbuffers::config::FinalParamsT>();
  config.stages->final->router = "other-finals";

  const auto problems = planProblems(test::miniChip(), config, allSteps());
  EXPECT_EQ(problems.size(), 5U);
  EXPECT_TRUE(mentions(problems,
                       "[stages.global] router 'other-router' is not a "
                       "known implementation; the registered ones "
                       "are hanan-milp"));
  EXPECT_TRUE(
      mentions(problems, "[stages.assignment] assigner 'other-assigner'"));
  EXPECT_TRUE(mentions(problems, "[stages.corridor] router 'other-corridors'"));
  EXPECT_TRUE(mentions(problems, "[stages.detail] router 'other-details'"));
  EXPECT_TRUE(mentions(problems, "[stages.final] router 'other-finals'"));
  EXPECT_EQ(
      planProblems(test::miniChip(), config, {"capacity", "global"}).size(),
      1U);
}

TEST(PlanProblems, AskForTheLauncherTargetOnlyWhenTheRunAssigns) {
  auto config = test::miniConfig();
  config.stages->assignment->launcher_target = 0;

  EXPECT_TRUE(mentions(planProblems(test::miniChip(), config, allSteps()),
                       "[stages.assignment] launcher_target is missing"));
  EXPECT_TRUE(
      planProblems(test::miniChip(), config, {"capacity", "global"}).empty());
}

TEST(PlanProblems, RefuseAnOddNumberOfChainEnds) {
  // One launcher end and no termination leave one chain with one end.
  auto config = test::miniConfig();
  config.rules->feedline_terminations = 0;

  const auto problems = planProblems(test::miniChip(), config, allSteps());
  ASSERT_EQ(problems.size(), 1U);
  EXPECT_EQ(problems[0],
            "[stages.assignment] launcher_target 1 plus [design_rules] "
            "feedline_terminations 0 is odd; every feedline chain has two "
            "ends, so the sum has to be even");
}

TEST(PlanProblems, RefuseLaunchersListedWithTheRing) {
  // The fixture lists its launchers clockwise against a counterclockwise
  // ring. The reversed ring runs with them.
  auto config = test::miniConfig();
  auto& ring = config.ports->sequences->all_outer;
  std::ranges::reverse(ring);

  EXPECT_TRUE(mentions(planProblems(test::miniChip(config), config, allSteps()),
                       "the chip input lists the launcher ports in the "
                       "direction of the port ring"));
}

TEST(PlanProblems, RefuseTooFewLaunchersForTheResonatorsWhenTheRunAssigns) {
  // Two of the four launchers of the fixture become ports of no role.
  auto chip = test::miniChip();
  for (auto& port : chip.ports) {
    if (port->label == "Chip.port2" || port->label == "Chip.port3") {
      port->role = flatbuffers::design::UnassignedRole::Unset;
    }
  }

  EXPECT_TRUE(mentions(planProblems(chip, test::miniConfig(), allSteps()),
                       "the chip has 2 launcher ports; feeding resonators"));
  EXPECT_TRUE(
      planProblems(chip, test::miniConfig(), {"capacity", "global"}).empty());
}

TEST(PlanProblems, RefuseARingThatTheGlobalStepRefusesWhenTheRunReachesIt) {
  // The global step derives the inner circuit from the ring, and the ring
  // names a port that the chip does not carry.
  auto config = test::miniConfig();
  config.ports->sequences->all_outer.emplace_back("Q9.port0");
  const auto chip = test::miniChip();

  EXPECT_EQ(planProblems(chip, config, {"capacity", "global"}),
            std::vector<std::string>{
                "the ring names 'Q9.port0', which the chip does not carry"});
  EXPECT_TRUE(planProblems(chip, config, {"capacity"}).empty());
}

TEST(PlanProblems, RefuseARingThatCarriesBothEndsOfABridge) {
  auto config = test::bridgedConfig();
  config.ports->sequences->all_outer.emplace_back("C12.port1");
  const auto chip = test::bridgedChip(config);

  EXPECT_EQ(planProblems(chip, config, {"capacity", "global"}),
            std::vector<std::string>{
                "the ring carries both ends of the bridge 'C12.port1' - "
                "'C12.port2'"});
  EXPECT_TRUE(planProblems(chip, config, {"capacity"}).empty());
}

TEST(PlanProblems,
     RefuseMoreLauncherEndsThanTheLaunchersTakeWhenTheRunAssigns) {
  // The three conventional ports and five launcher ends need eight of the
  // four launchers.
  auto config = test::miniConfig();
  config.stages->assignment->launcher_target = 5;

  EXPECT_EQ(planProblems(test::miniChip(), config, allSteps()),
            std::vector<std::string>{
                "the ring carries at least 3 conventional ports and the "
                "assignment places 5 launcher ends, which need at least 8 "
                "launchers, but the chip has 4"});
  EXPECT_TRUE(
      planProblems(test::miniChip(), config, {"capacity", "global"}).empty());
}

TEST(PlanProblems, RefuseMoreTerminationsThanTheRingHasResonators) {
  auto config = test::miniConfig();
  config.rules->feedline_terminations = 3;

  EXPECT_EQ(planProblems(test::miniChip(), config, allSteps()),
            std::vector<std::string>{
                "the ring carries at most 2 resonators, too few for "
                "[stages.assignment] launcher_target 1 and [design_rules] "
                "feedline_terminations 3; each resonator ends at most one "
                "chain at a launcher and one at a termination"});
}

TEST(PlanProblems, RefuseMoreResonatorsThanTheChainsCarry) {
  // One launcher end and one termination make one chain, which carries one
  // of the two resonators.
  auto config = test::miniConfig();
  config.rules->max_feedline_utilization = 1;

  EXPECT_EQ(planProblems(test::miniChip(), config, allSteps()),
            std::vector<std::string>{
                "the ring carries at least 2 resonators, but [design_rules] "
                "max_feedline_utilization 1 lets 1 feedline chain carry at "
                "most 1"});
}

TEST(PlanProblems, LeaveTheRingEndOfABridgeToTheGlobalStep) {
  // The ring end C12.port2 is a resonator when the wire of Q2.port0 surfaces
  // there, and it leaves the ring when no wire does. The ring then carries
  // one or two resonators, and one chain of one resonator can be enough.
  auto config = test::bridgedConfig();
  config.rules->max_feedline_utilization = 1;
  const auto chip = test::bridgedChip(config);

  EXPECT_TRUE(planProblems(chip, config, allSteps()).empty());
  // Two more launcher ends need more launchers than the four that the three
  // conventional ports leave, whatever the bridge end becomes.
  config.stages->assignment->launcher_target = 3;
  config.rules->max_feedline_utilization = 4;
  EXPECT_TRUE(mentions(planProblems(chip, config, allSteps()),
                       "the ring carries at least 3 conventional ports and "
                       "the assignment places 3 launcher ends"));
}

TEST(PlanProblems, RefuseADetailGridAboveTheLimit) {
  // 100 capacity cells times 60 detail cells per axis make 6000 × 6000
  // detail cells.
  auto config = test::miniConfig();
  config.grid->capacity_cells_x = 100;
  config.grid->capacity_cells_y = 100;
  config.grid->detail_factor = 60;

  EXPECT_EQ(planProblems(test::miniChip(), config, allSteps()),
            std::vector<std::string>{
                "[grid] asks for a detail grid of 6000 × 6000 = 36000000 "
                "cells, a capacity grid of 100 × 100 cells times "
                "detail_factor 60; the limit is 25000000 cells"});
  // The global step reads no grid.
  EXPECT_TRUE(planProblems(test::miniChip(), config, {"global"}).empty());
  EXPECT_EQ(planProblems(test::miniChip(), config, {"assign"}).size(), 1U);
  EXPECT_EQ(planProblems(test::miniChip(), config, {"corridor"}).size(), 1U);
  EXPECT_EQ(planProblems(test::miniChip(), config, {"detail"}).size(), 1U);
}

TEST(PlanProblems, RefuseWhatTheFinalStepCannotDraw) {
  // The fixture asks for a bend radius of 50 layout units, five router cells
  // of ten.
  auto config = test::miniConfig();
  config.rules->min_bend_radius = 60.0;
  EXPECT_EQ(planProblems(test::miniChip(), config, allSteps()),
            std::vector<std::string>{
                "[design_rules] min_bend_radius 60 is larger than the bend "
                "radius of the final step, 5 router cells of 10 layout units "
                "= 50; set [stages.final] router_cell_size to at least 12"});
  // Only the final step draws bends.
  EXPECT_TRUE(planProblems(test::miniChip(), config, {"detail"}).empty());

  // A router cell of a tenth of a layout unit lays far more cells than the
  // limit, and the prices grow with the extent of the grid.
  config = test::miniConfig();
  config.stages->final = std::make_unique<flatbuffers::config::FinalParamsT>();
  config.stages->final->router_cell_size = 0.1;
  config.stages->final->router_grid_snap = 0.0;
  config.rules->min_bend_radius = 0.5;
  config.stages->final->wire_proximity_penalty_norm = 0.01;
  config.stages->final->static_proximity_penalty_norm = 0.01;
  const auto problems = planProblems(test::miniChip(), config, {"final"});
  EXPECT_EQ(problems.size(), 5U);
  EXPECT_TRUE(mentions(problems, "[stages.final] router_cell_size 0.1 lays a "
                                 "router grid of "));
  EXPECT_TRUE(mentions(problems, "[stages.final] max_relaxation 6 and "
                                 "length_point_clearance 400 price discs of "));
  EXPECT_TRUE(
      mentions(problems, "[stages.final] bend_penalty_norm 2.5 comes to "));
  EXPECT_TRUE(mentions(
      problems, "[stages.final] wire_proximity_penalty_norm 0.01 comes to "));
  EXPECT_TRUE(mentions(
      problems, "[stages.final] static_proximity_penalty_norm 0.01 comes to "));

  // The wire spacing of the fixture spans 19 router cells. The relaxation
  // prices one more spacing around a released wire at each level: 34 discs
  // of up to 646 cells hold 15.5 million cells, 35 discs of up to 665 cells
  // hold 16.9 million.
  config = test::miniConfig();
  config.stages->final = std::make_unique<flatbuffers::config::FinalParamsT>();
  config.stages->final->max_relaxation = 33;
  EXPECT_TRUE(planProblems(test::miniChip(), config, {"final"}).empty());
  config.stages->final->max_relaxation = 34;
  EXPECT_EQ(planProblems(test::miniChip(), config, {"final"}),
            std::vector<std::string>{
                "[stages.final] max_relaxation 34 and length_point_clearance "
                "400 price discs of 17 million cells on the router grid; the "
                "limit is 16 million"});

  // The router grid of the fixture spans 261 + 221 cells of ten layout units.
  config = test::miniConfig();
  config.stages->final = std::make_unique<flatbuffers::config::FinalParamsT>();
  config.stages->final->obstacle_penalty_reach = 4820.0;
  EXPECT_TRUE(planProblems(test::miniChip(), config, {"final"}).empty());
  config.stages->final->obstacle_penalty_reach = 4830.0;
  config.stages->final->coupler_length = 1e12;
  EXPECT_EQ(planProblems(test::miniChip(), config, {"final"}),
            (std::vector<std::string>{
                "[stages.final] obstacle_penalty_reach 4830 spans more than "
                "the 261 × 221 cells of the router grid",
                "[stages.final] coupler_length 1e+12 spans more than the 261 "
                "× 221 cells of the router grid"}));
}

TEST(PlanProblems, RecommendsFinerCapacityCellsWhenHeightIsDerived) {
  auto config = test::miniConfig();
  config.grid->capacity_cells_x = 2;
  config.grid->capacity_cells_y = 0;
  const auto problems = planProblems(test::miniChip(), config, allSteps());

  ASSERT_EQ(problems.size(), 1U);
  EXPECT_NE(problems.front().find("increase capacity_cells_x"),
            std::string::npos);
  EXPECT_EQ(problems.front().find("set capacity_cells_y"), std::string::npos);
}

TEST(PlanProblems, RefuseAChipWithNoGridExtent) {
  auto chip = test::miniChip();
  chip.obstacles.clear();
  for (auto& port : chip.ports) {
    port->center = {port->center.x(), 0.0};
  }

  for (const auto* step : {"capacity", "assign"}) {
    EXPECT_TRUE(mentions(planProblems(chip, test::miniConfig(), {step}),
                         "a grid needs a box with a positive, finite extent"));
  }
}

TEST(PlanProblems, AcceptADetailGridAtTheLimit) {
  auto config = test::miniConfig();
  config.grid->capacity_cells_x = 100;
  config.grid->capacity_cells_y = 100;
  config.grid->detail_factor = 50;
  ASSERT_EQ(100U * 50U * 100U * 50U, MAX_DETAIL_CELLS);

  auto chip = test::miniChip();
  const auto box = grid::chipBounds(chip);
  chip.ports.push_back(std::make_unique<flatbuffers::design::PortT>());
  chip.ports.back()->center = {box.minX, box.minY + box.width()};
  EXPECT_TRUE(planProblems(chip, config, allSteps()).empty());
}

TEST(PlanProblems, CountTheDetailCellsAlongYFromTheAspectRatio) {
  // The check counts the capacity cells along y as the scene does.
  auto config = test::miniConfig();
  config.grid->capacity_cells_x = 600;
  config.grid->detail_factor = 1;
  const auto chip = test::miniChip();
  ASSERT_EQ(buildScene(chip, config).capacity.height, 508U);

  config.grid->detail_factor = 10;
  EXPECT_EQ(planProblems(chip, config, {"capacity"}),
            std::vector<std::string>{
                "[grid] asks for a detail grid of 6000 × 5080 = 30480000 "
                "cells, a capacity grid of 600 × 508 cells times "
                "detail_factor 10; the limit is 25000000 cells"});
}

TEST(PlanProblems, NameEveryRoutablePortThatFacesNoStepOfTheGrid) {
  auto chip = test::miniChip();
  for (auto& port : chip.ports) {
    if (port->label == "Q1.port0") {
      port->orientation = 10.0;
    } else if (port->label == "Q2.port1") {
      port->orientation = -100.0;
    } else if (port->label == "Chip.port0") {
      // A launcher has no band, so its orientation does not count.
      port->orientation = 30.0;
    }
  }

  EXPECT_EQ(planProblems(chip, test::miniConfig(), allSteps()),
            std::vector<std::string>{
                "the orientation of a routable port has to be a multiple of "
                "45°, so that its approach runs along an axis or a diagonal "
                "of the grid; Q1.port0 faces 10°, Q2.port1 faces -100°"});
  // A run that does not take the capacity step stamps no band.
  EXPECT_TRUE(planProblems(chip, test::miniConfig(), {}).empty());
}

TEST(PlanProblems, RefuseAChipWithoutALauncher) {
  auto chip = test::miniChip();
  std::erase_if(chip.ports,
                [](const auto& port) { return hasLauncherSlot(*port); });

  EXPECT_EQ(planProblems(chip, test::miniConfig(), {"capacity"}),
            std::vector<std::string>{
                "the chip carries no launcher a wire could be routed to"});
}

TEST(PlanProblems, RejectDetailCellsThatDistortTheLayoutMetric) {
  auto config = test::miniConfig();
  config.grid->capacity_cells_x = 9;
  config.grid->capacity_cells_y = 5;
  config.grid->detail_factor = 1;
  const auto chip = test::miniChip();

  const auto problems = planProblems(chip, config, allSteps());
  ASSERT_EQ(problems.size(), 1U);
  EXPECT_NE(problems.front().find("near-square detail cells"),
            std::string::npos);
  EXPECT_THROW(static_cast<void>(buildScene(chip, config)),
               std::invalid_argument);
}

TEST(PlanProblems, RefuseADetailGridBeyondTheRangeOfAnAxis) {
  // 2^32 detail cells along x do not fit the 32-bit cell coordinate.
  auto config = test::miniConfig();
  config.grid->capacity_cells_x = 65536;
  config.grid->capacity_cells_y = 2;
  config.grid->detail_factor = 65536;

  const auto problems = planProblems(test::miniChip(), config, {"capacity"});
  ASSERT_EQ(problems.size(), 1U);
  EXPECT_TRUE(problems[0].starts_with(
      "[grid] asks for a detail grid of 4294967296 × 131072 = "))
      << problems[0];
}

TEST(SolvingSteps, NameTheAssignmentAndNotAGlobalStepWithoutAnInnerCircuit) {
  // The ring of the fixture carries every routable port.
  const auto config = test::miniConfig();

  EXPECT_EQ(solvingSteps(test::miniChip(config), config, allSteps()),
            std::vector<std::string>{"assign"});
  EXPECT_TRUE(
      solvingSteps(test::miniChip(config), config, {"capacity", "global"})
          .empty());
}

TEST(SolvingSteps, NameAGlobalStepWithAnInnerCircuit) {
  // Q2.port1 leaves the ring, and the global step has to reach it.
  auto config = test::miniConfig();
  std::erase(config.ports->sequences->all_outer, "Q2.port1");

  EXPECT_EQ(solvingSteps(test::miniChip(config), config, allSteps()),
            (std::vector<std::string>{"global", "assign"}));
}

TEST(SolvingSteps, NameAGlobalStepThatRefusesItsRing) {
  // A ring label that names no port stops the global step, which keeps it in
  // the list.
  auto config = test::miniConfig();
  config.ports->sequences->all_outer.emplace_back("Nowhere.port0");

  EXPECT_EQ(solvingSteps(test::miniChip(), config, {"capacity", "global"}),
            std::vector<std::string>{"global"});
}

} // namespace
} // namespace mqt::scpd::pipeline
