/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/design/Validation.hpp"
#include "mqt-scpd/flatbuffers/config.hpp"
#include "mqt-scpd/flatbuffers/design.hpp"
#include "mqt-scpd/flatbuffers/geometry.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace {

using namespace mqt::scpd::flatbuffers::config;
using mqt::scpd::design::Problems;
using mqt::scpd::design::validate;
using mqt::scpd::flatbuffers::design::ChipT;
using mqt::scpd::flatbuffers::design::DesignRulesT;
using mqt::scpd::flatbuffers::design::PortT;
using mqt::scpd::flatbuffers::design::UnassignedRole;
using mqt::scpd::flatbuffers::geometry::Point;

std::unique_ptr<PortPatternsT> benchmarkPatterns() {
  auto patterns = std::make_unique<PortPatternsT>();
  patterns->launcher = R"(^Chip\.port\d+$)";
  patterns->resonator = R"(^Qb\d+\.port0$)";
  patterns->conventional = R"(^(Qb\d+\.port1|Coupler\d+_\d+\.port[0-4])$)";
  return patterns;
}

std::unique_ptr<DesignRulesT> benchmarkRules() {
  auto rules = std::make_unique<DesignRulesT>();
  rules->min_wire_spacing = 185.0;
  rules->min_obstacle_spacing = 25.0;
  rules->min_bend_radius = 50.0;
  rules->min_straight_length = 100.0;
  rules->target_resonator_length = 2500.0;
  rules->resonator_length_tolerance = 100.0;
  rules->max_feedline_utilization = 6;
  rules->feedline_terminations = 0;
  return rules;
}

ConfigT manualConfig() {
  ConfigT config;
  config.chip_input = "routing_config.json";
  config.ports = std::make_unique<PortConfigT>();
  config.ports->patterns = benchmarkPatterns();
  config.ports->sequences = std::make_unique<PortSequencesT>();
  config.ports->sequences->all_outer = {"Qb1.port0", "Qb1.port1",
                                        "Coupler1_2.port3"};
  config.ports->sequences->fixed_outer = {"Qb1.port0"};
  config.rules = benchmarkRules();
  return config;
}

ChipT smallChip() {
  ChipT chip;
  const auto add = [&](const std::string& label, const UnassignedRole role) {
    auto port = std::make_unique<PortT>();
    port->label = label;
    port->center = Point(0.0, 0.0);
    port->role = role;
    chip.ports.push_back(std::move(port));
  };
  add("Chip.port0", UnassignedRole::Launcher);
  add("Qb1.port0", UnassignedRole::Resonator);
  add("Qb1.port1", UnassignedRole::Conventional);
  add("Coupler1_2.port3", UnassignedRole::Conventional);
  return chip;
}

TEST(ConfigValidation, PatternsMustCompile) {
  EXPECT_TRUE(validate(*benchmarkPatterns()).empty());

  PortPatternsT broken;
  broken.launcher = "(";
  broken.resonator = R"(^Qb\d+\.port0$)";
  const auto problems = validate(broken);
  ASSERT_EQ(problems.size(), 2U);
  EXPECT_EQ(problems[0].substr(0, 33), "launcher pattern does not compile");
  EXPECT_EQ(problems[1], "conventional pattern is empty");
}

TEST(ConfigValidation, ThePortSectionNeedsPatternsAndSequences) {
  ConfigT config = manualConfig();
  EXPECT_TRUE(validate(*config.ports).empty());

  config.ports->sequences.reset();
  EXPECT_EQ(validate(*config.ports),
            (Problems{"[ports.sequences] is missing"}));

  config.ports->patterns.reset();
  EXPECT_EQ(validate(*config.ports),
            (Problems{"patterns are missing", "[ports.sequences] is missing"}));
}

TEST(ConfigValidation, AConfigurationNeedsEverySection) {
  EXPECT_TRUE(validate(manualConfig()).empty());

  ConfigT config;
  config.grid = std::make_unique<GridParamsT>();
  config.grid->capacity_cells_x = 0;
  EXPECT_EQ(validate(config),
            (Problems{"chip_input is empty", "ports section is missing",
                      "design rules are missing",
                      "grid: capacity_cells_x must be at least two"}));

  // A grid of one cell along an axis cannot span the chip.
  ConfigT narrow = manualConfig();
  narrow.grid = std::make_unique<GridParamsT>();
  narrow.grid->capacity_cells_x = 1;
  narrow.grid->capacity_cells_y = 1;
  EXPECT_EQ(validate(narrow),
            (Problems{"grid: capacity_cells_x must be at least two",
                      "grid: capacity_cells_y must be 0, which takes the "
                      "aspect ratio, or at least two"}));
  narrow.grid->capacity_cells_x = 2;
  narrow.grid->capacity_cells_y = 0;
  EXPECT_TRUE(validate(narrow).empty());
  narrow.grid->capacity_cells_y = 2;
  EXPECT_TRUE(validate(narrow).empty());

  ConfigT nested = manualConfig();
  nested.rules->min_bend_radius = 0.0;
  nested.ports->patterns->launcher.clear();
  EXPECT_EQ(validate(nested),
            (Problems{"ports: patterns: launcher pattern is empty",
                      "rules: min_bend_radius must be positive"}));
}

TEST(ConfigValidation, SequencesMustNameRoutablePortsOfTheChip) {
  const ChipT chip = smallChip();
  EXPECT_TRUE(validate(manualConfig(), chip).empty());
  EXPECT_TRUE(validate(ConfigT(), chip).empty());

  ConfigT config = manualConfig();
  config.ports->sequences->all_outer = {"Qb1.port0", "Qb9.port0", "Chip.port0",
                                        "Qb1.port0"};
  config.ports->sequences->fixed_outer = {"Qb1.port1"};
  EXPECT_EQ(validate(config, chip),
            (Problems{"all_outer[1]: 'Qb9.port0' is not a port of the chip",
                      "all_outer[2]: 'Chip.port0' is a launcher port, not a "
                      "routable one",
                      "all_outer[3]: 'Qb1.port0' appears twice; first at 0",
                      "fixed_outer[0]: 'Qb1.port1' is not in all_outer"}));
}

/// A rule that pairs the port1 of a coupler with its port2.
std::unique_ptr<BridgeRuleT> couplerRule() {
  auto rule = std::make_unique<BridgeRuleT>();
  rule->first = R"(^(Coupler\d+_\d+)\.port1$)";
  rule->second = R"(^(Coupler\d+_\d+)\.port2$)";
  return rule;
}

TEST(ConfigValidation, TheOptionalPatternsMustCompileWhenTheyAreGiven) {
  PortPatternsT patterns = *benchmarkPatterns();
  patterns.bridge_pair = R"(^Coupler\d+_\d+\.port[1-4]$)";
  patterns.component = R"(^([^.]+)\.port\d+$)";
  EXPECT_TRUE(validate(patterns).empty());

  patterns.bridge_pair = "(";
  patterns.component = "(";
  const auto problems = validate(patterns);
  ASSERT_EQ(problems.size(), 2U);
  EXPECT_EQ(problems[0].substr(0, 36), "bridge_pair pattern does not compile");
  EXPECT_EQ(problems[1].substr(0, 34), "component pattern does not compile");
}

TEST(ConfigValidation, TheComponentPatternMustCaptureTheName) {
  // A pattern without a group says which labels have a component without
  // saying what it is called.
  PortPatternsT patterns = *benchmarkPatterns();
  patterns.component = R"(^[^.]+\.port\d+$)";
  EXPECT_EQ(validate(patterns),
            (Problems{"component pattern must have exactly one capture group, "
                      "not 0"}));

  patterns.component = R"(^(([^.]+)\.port)\d+$)";
  EXPECT_EQ(validate(patterns),
            (Problems{"component pattern must have exactly one capture group, "
                      "not 2"}));
}

TEST(ConfigValidation, ABridgeRuleMustCaptureTheComponentItPairsOn) {
  BridgeRuleT rule;
  rule.first = R"(^(Coupler\d+_\d+)\.port1$)";
  rule.second = R"(^(Coupler\d+_\d+)\.port2$)";
  EXPECT_TRUE(validate(rule).empty());

  BridgeRuleT loose;
  loose.first = R"(^Coupler\d+_\d+\.port1$)";
  loose.second = "(";
  const auto problems = validate(loose);
  ASSERT_EQ(problems.size(), 2U);
  EXPECT_EQ(problems[0],
            "first pattern must have exactly one capture group, not 0");
  EXPECT_EQ(problems[1].substr(0, 31), "second pattern does not compile");
}

TEST(ConfigValidation, ABridgeRuleNeedsTheBridgePatternThatSelectsItsPorts) {
  ConfigT config = manualConfig();
  config.ports->bridge_pairs.push_back(couplerRule());

  EXPECT_EQ(
      validate(*config.ports),
      (Problems{"bridge_pairs are declared without a bridge_pair pattern"}));

  config.ports->patterns->bridge_pair = R"(^Coupler\d+_\d+\.port[1-4]$)";
  EXPECT_TRUE(validate(*config.ports).empty());

  config.ports->bridge_pairs.push_back(nullptr);
  EXPECT_EQ(validate(*config.ports), (Problems{"bridge_pairs[1]: is missing"}));
}

TEST(ConfigValidation, TheBridgePatternAndTheBridgeRulesMustAgree) {
  // The pattern says which ports are ends of a crossing and the rules say
  // which two of them pair. A port that one of them knows and the other does
  // not is a configuration whose two halves have drifted apart.
  ChipT chip = smallChip();
  const auto add = [&](const std::string& label, const UnassignedRole role) {
    auto port = std::make_unique<PortT>();
    port->label = label;
    port->center = Point(0.0, 0.0);
    port->role = role;
    port->component = "Coupler1_2";
    chip.ports.push_back(std::move(port));
  };
  add("Coupler1_2.port1", UnassignedRole::BridgePair);
  add("Coupler1_2.port2", UnassignedRole::BridgePair);

  ConfigT config = manualConfig();
  config.ports->patterns->bridge_pair = R"(^Coupler\d+_\d+\.port[1-2]$)";
  config.ports->bridge_pairs.push_back(couplerRule());
  EXPECT_TRUE(validate(config, chip).empty());

  // A rule that reaches a port of another role.
  config.ports->bridge_pairs.back()->second = R"(^(Coupler\d+_\d+)\.port3$)";
  EXPECT_EQ(validate(config, chip),
            (Problems{"port 'Coupler1_2.port3' is paired by a bridge rule but "
                      "its role is conventional",
                      "port 'Coupler1_2.port2' is a bridge_pair port that no "
                      "bridge rule pairs",
                      "port 'Coupler1_2.port1' is a bridge_pair port without "
                      "a unique partner in component 'Coupler1_2'"}));

  // No rule at all, while the pattern still names two ports.
  config.ports->bridge_pairs.clear();
  EXPECT_EQ(validate(config, chip),
            (Problems{"port 'Coupler1_2.port1' is a bridge_pair port that no "
                      "bridge rule pairs",
                      "port 'Coupler1_2.port2' is a bridge_pair port that no "
                      "bridge rule pairs"}));

  // Two rule sides that claim one port.
  config.ports->bridge_pairs.push_back(couplerRule());
  config.ports->bridge_pairs.push_back(couplerRule());
  const auto twice = validate(config, chip);
  ASSERT_EQ(twice.size(), 2U);
  EXPECT_EQ(twice[0],
            "port 'Coupler1_2.port1' is paired by 2 bridge rule sides");
}

TEST(ConfigValidation, ABridgeRuleNeedsOnePortPerSideAndCapture) {
  ChipT chip = smallChip();
  for (const auto* label : {"Coupler3_4.port1", "Coupler3_4.port2",
                            "Coupler3_4.port3", "Coupler3_4.port4"}) {
    auto port = std::make_unique<PortT>();
    port->label = label;
    port->center = Point(0.0, 0.0);
    port->role = UnassignedRole::BridgePair;
    port->component = "Coupler3_4";
    chip.ports.push_back(std::move(port));
  }

  ConfigT config = manualConfig();
  config.ports->patterns->bridge_pair = R"(^Coupler3_4\.port[1-4]$)";
  auto rule = couplerRule();
  rule->first = R"(^(Coupler3_4)\.port[13]$)";
  rule->second = R"(^(Coupler3_4)\.port[24]$)";
  config.ports->bridge_pairs.push_back(std::move(rule));

  const auto problems = validate(config, chip);
  ASSERT_EQ(problems.size(), 4U);
  EXPECT_NE(problems.front().find("without a unique partner"),
            std::string::npos);
}

TEST(ConfigValidation, ABridgePortNeedsItsPartnerInItsComponent) {
  // The rule pairs port1 with port2, but the coupler carries only port1, so
  // the wire would end inside the coupler.
  ChipT chip = smallChip();
  auto port = std::make_unique<PortT>();
  port->label = "Coupler1_2.port1";
  port->center = Point(0.0, 0.0);
  port->role = UnassignedRole::BridgePair;
  port->component = "Coupler1_2";
  chip.ports.push_back(std::move(port));

  ConfigT config = manualConfig();
  config.ports->patterns->bridge_pair = R"(^Coupler\d+_\d+\.port[1-2]$)";
  config.ports->bridge_pairs.push_back(couplerRule());
  EXPECT_EQ(validate(config, chip),
            (Problems{"port 'Coupler1_2.port1' is a bridge_pair port without "
                      "a unique partner in component 'Coupler1_2'"}));
}

TEST(ConfigValidation, ABridgePortNeedsAComponent) {
  // The component pattern does not match the port, so the pairing never sees
  // it and the wire would end inside the coupler.
  ChipT chip = smallChip();
  auto port = std::make_unique<PortT>();
  port->label = "Coupler1_2.port1";
  port->center = Point(0.0, 0.0);
  port->role = UnassignedRole::BridgePair;
  chip.ports.push_back(std::move(port));

  ConfigT config = manualConfig();
  config.ports->patterns->bridge_pair = R"(^Coupler\d+_\d+\.port[1-2]$)";
  config.ports->bridge_pairs.push_back(couplerRule());
  EXPECT_EQ(validate(config, chip),
            (Problems{"port 'Coupler1_2.port1' is a bridge_pair port that the "
                      "component pattern does not match"}));
}

TEST(ConfigValidation, StageParametersMustBeUsable) {
  ConfigT config = manualConfig();
  config.grid = std::make_unique<GridParamsT>();
  config.stages = std::make_unique<StageParamsT>();
  config.stages->capacity = std::make_unique<CapacityParamsT>();
  config.stages->solver = std::make_unique<SolverParamsT>();
  EXPECT_TRUE(validate(config).empty());

  config.grid->detail_factor = 0;
  config.stages->capacity->bottleneck_clearance = 0.0;
  config.stages->capacity->crossing_pitch = -165.0;
  config.stages->solver->backend = "cplex";
  config.stages->solver->time_limit = -1.0;
  config.stages->solver->relative_gap = -0.5;
  const std::string backendProblem =
      "stages.solver: backend must be one of highs, gurobi, not 'cplex'";
  EXPECT_EQ(validate(config),
            (Problems{"grid: detail_factor must be at least one",
                      "stages.capacity: bottleneck_clearance must be positive",
                      "stages.capacity: crossing_pitch must be positive",
                      backendProblem,
                      "stages.solver: time_limit must not be negative",
                      "stages.solver: relative_gap must not be negative"}));

  config.stages->solver->backend = "highs";
  EXPECT_EQ(validate(config).size(), 5U);
}

TEST(ConfigValidation, StageParametersMustBeFinite) {
  // TOML reads nan and inf as numbers. A NaN time limit is not above zero,
  // so the solve would run without a limit.
  ConfigT config = manualConfig();
  config.stages = std::make_unique<StageParamsT>();
  config.stages->capacity = std::make_unique<CapacityParamsT>();
  config.stages->solver = std::make_unique<SolverParamsT>();
  config.stages->capacity->bottleneck_clearance =
      std::numeric_limits<double>::infinity();
  config.stages->capacity->crossing_pitch =
      std::numeric_limits<double>::quiet_NaN();
  config.stages->solver->time_limit = std::numeric_limits<double>::quiet_NaN();
  config.stages->solver->relative_gap = std::numeric_limits<double>::infinity();
  EXPECT_EQ(validate(config),
            (Problems{"stages.capacity: bottleneck_clearance must be finite",
                      "stages.capacity: crossing_pitch must be finite",
                      "stages.solver: time_limit must be finite",
                      "stages.solver: relative_gap must be finite"}));
}

TEST(ConfigValidation, SolverThreadsStayWithinTheLimitOfGurobi) {
  ConfigT config = manualConfig();
  config.stages = std::make_unique<StageParamsT>();
  config.stages->solver = std::make_unique<SolverParamsT>();
  config.stages->solver->threads = 1024;
  EXPECT_TRUE(validate(config).empty());

  config.stages->solver->threads = 1025;
  EXPECT_EQ(
      validate(config),
      (Problems{"stages.solver: threads must be at most 1024, not 1025"}));
}

TEST(ConfigValidation, CorridorSweepsAtLeastOneRound) {
  ConfigT config = manualConfig();
  config.stages = std::make_unique<StageParamsT>();
  config.stages->corridor = std::make_unique<CorridorParamsT>();
  config.stages->corridor->rounds = 1;
  EXPECT_TRUE(validate(config).empty());

  config.stages->corridor->rounds = 0;
  EXPECT_EQ(validate(config),
            (Problems{"stages.corridor: rounds must be at least one"}));
}

TEST(ConfigValidation, DetailSweepsAtLeastOneRound) {
  ConfigT config = manualConfig();
  config.stages = std::make_unique<StageParamsT>();
  config.stages->detail = std::make_unique<DetailParamsT>();
  config.stages->detail->rounds = 1;
  EXPECT_TRUE(validate(config).empty());

  config.stages->detail->rounds = 0;
  EXPECT_EQ(validate(config),
            (Problems{"stages.detail: rounds must be at least one"}));
}

TEST(ConfigValidation, DetailObstaclePenaltyFitsItsRange) {
  ConfigT config = manualConfig();
  config.stages = std::make_unique<StageParamsT>();
  config.stages->detail = std::make_unique<DetailParamsT>();
  config.stages->detail->obstacle_penalty = 255;
  config.stages->detail->obstacle_penalty_reach = 0.0;
  EXPECT_TRUE(validate(config).empty());

  config.stages->detail->obstacle_penalty = 256;
  config.stages->detail->obstacle_penalty_reach = -1.0;
  EXPECT_EQ(validate(config),
            (Problems{"stages.detail: obstacle_penalty_reach must not be "
                      "negative",
                      "stages.detail: obstacle_penalty must be at most 255, "
                      "not 256"}));

  config.stages->detail->obstacle_penalty = 10;
  config.stages->detail->obstacle_penalty_reach =
      std::numeric_limits<double>::infinity();
  EXPECT_EQ(validate(config),
            (Problems{"stages.detail: obstacle_penalty_reach must be finite"}));
}

TEST(ConfigValidation, TheRouterGridSnapIsAWholeMultipleOfItsCell) {
  ConfigT config = manualConfig();
  config.stages = std::make_unique<StageParamsT>();
  config.stages->final = std::make_unique<FinalParamsT>();
  auto& routing = *config.stages->final;
  EXPECT_TRUE(validate(config).empty());
  routing.router_grid_snap = 0.0;
  EXPECT_TRUE(validate(config).empty());

  routing.router_grid_snap = 25.0;
  EXPECT_EQ(validate(config),
            (Problems{"stages.final: router_grid_snap 25 must be 0 or a whole "
                      "multiple of router_cell_size 10"}));
  routing.router_grid_snap = 5.0;
  EXPECT_EQ(validate(config),
            (Problems{"stages.final: router_grid_snap 5 must be 0 or a whole "
                      "multiple of router_cell_size 10"}));
  routing.router_grid_snap = -50.0;
  routing.router_cell_size = 0.0;
  EXPECT_EQ(validate(config),
            (Problems{"stages.final: router_cell_size must be positive",
                      "stages.final: router_grid_snap must not be negative"}));
}

TEST(ConfigValidation, FinalParametersFitTheirRanges) {
  ConfigT config = manualConfig();
  config.stages = std::make_unique<StageParamsT>();
  config.stages->final = std::make_unique<FinalParamsT>();
  EXPECT_TRUE(validate(config).empty());

  auto& params = *config.stages->final;
  params.rounds = 0;
  params.inner_rounds = 0;
  params.max_relaxation = 1001;
  params.bend_penalty_norm = -1.0;
  params.wire_proximity_penalty_norm = std::numeric_limits<double>::infinity();
  params.static_proximity_penalty_norm = -0.1;
  params.obstacle_penalty_reach = -1.0;
  params.length_point_clearance = -1.0;
  params.length_point_band = 1.5;
  params.length_point_price = 4001;
  params.length_point_pairs = 0;
  params.refinement_corridor_spacings = 0;
  params.refinement_fence_pairs = 0;
  params.coupler_length = 0.0;
  params.coupler_height = -1.0;
  params.coupler_bias = 0.4;
  params.coupler_max_shortfall = 1.5;
  params.coupler_shift = -1.0;
  params.coupler_jog = std::numeric_limits<double>::quiet_NaN();
  params.threads = 65;
  const auto problems = validate(config);
  const auto names = [&problems](const std::string& problem) {
    return std::ranges::find(problems, problem) != problems.end();
  };
  EXPECT_EQ(problems.size(), 20U);
  EXPECT_TRUE(names("stages.final: rounds must be at least one"));
  EXPECT_TRUE(names("stages.final: inner_rounds must be at least one"));
  EXPECT_TRUE(
      names("stages.final: max_relaxation must be at most 1000, not 1001"));
  EXPECT_TRUE(names("stages.final: bend_penalty_norm must not be negative"));
  EXPECT_TRUE(
      names("stages.final: wire_proximity_penalty_norm must be finite"));
  EXPECT_TRUE(names(
      "stages.final: static_proximity_penalty_norm must not be negative"));
  EXPECT_TRUE(
      names("stages.final: obstacle_penalty_reach must not be negative"));
  EXPECT_TRUE(
      names("stages.final: length_point_clearance must not be negative"));
  EXPECT_TRUE(
      names("stages.final: length_point_band must lie between 0 and 1"));
  EXPECT_TRUE(
      names("stages.final: length_point_price must be at most 4000, not 4001"));
  EXPECT_TRUE(names("stages.final: length_point_pairs must be at least one"));
  EXPECT_TRUE(
      names("stages.final: refinement_corridor_spacings must be at least one"));
  EXPECT_TRUE(
      names("stages.final: refinement_fence_pairs must be at least one"));
  EXPECT_TRUE(names("stages.final: coupler_length must be positive"));
  EXPECT_TRUE(names("stages.final: coupler_height must be positive"));
  EXPECT_TRUE(names("stages.final: coupler_bias must lie between 0.5 and 1"));
  EXPECT_TRUE(
      names("stages.final: coupler_max_shortfall must lie between 0 and 1"));
  EXPECT_TRUE(names("stages.final: coupler_shift must not be negative"));
  EXPECT_TRUE(names("stages.final: coupler_jog must be finite"));
  EXPECT_TRUE(names("stages.final: threads must be at most 64, not 65"));
}

} // namespace
