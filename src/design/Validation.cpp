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

#include "mqt-scpd/design/Bridges.hpp"
#include "mqt-scpd/design/Roles.hpp"
#include "mqt-scpd/flatbuffers/config.hpp"
#include "mqt-scpd/flatbuffers/design.hpp"
#include "mqt-scpd/flatbuffers/geometry.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <regex>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace mqt::scpd::design {

namespace {

using flatbuffers::config::ConfigT;
using flatbuffers::config::PortConfigT;
using flatbuffers::config::PortPatternsT;
using flatbuffers::design::AssignedRole;
using flatbuffers::design::ChipT;
using flatbuffers::design::Rotation;
using flatbuffers::design::UnassignedRole;

/// The most threads a solve may ask for. It is the upper limit of the Gurobi
/// parameter Threads, and far below the largest thread count of HiGHS.
constexpr std::uint32_t MAX_SOLVER_THREADS = 1024;

/// The most processes that the feedline insertion of the Final stage runs at
/// once.
constexpr std::uint32_t MAX_FINAL_THREADS = 64;

/// The highest obstacle penalty of the Detail stage. The stage stores the
/// penalty of every cell in one byte.
constexpr std::uint32_t MAX_OBSTACLE_PENALTY = 255;

/// The highest price of a length point of the Final stage, in the units of
/// the wire proximity. A search adds the price of a cell, times a hundred and
/// times the cells a move sweeps, to the path cost.
constexpr std::uint32_t MAX_LENGTH_POINT_PRICE = 4000;

/// The most levels the relaxation of the Final stage may have. A wire tries
/// up to twice as many levels and one more in a round, so the bound keeps the
/// list of levels small. A thousand ring neighbors to a side is more than any
/// ring of the benchmark chips holds.
constexpr std::uint32_t MAX_FINAL_RELAXATION = 1000;

/// How far a ratio may lie from a whole number and still count as one.
constexpr double MULTIPLE_TOLERANCE = 1e-9;

void requireShare(const double value, const double low, const double high,
                  const std::string& what, Problems& problems) {
  if (!std::isfinite(value) || value < low || value > high) {
    problems.push_back(
        std::format("{} must lie between {:g} and {:g}", what, low, high));
  }
}

void requirePositive(const double value, const std::string& what,
                     Problems& problems) {
  if (!std::isfinite(value)) {
    problems.push_back(what + " must be finite");
  } else if (!(value > 0.0)) {
    problems.push_back(what + " must be positive");
  }
}

void requireNonNegative(const double value, const std::string& what,
                        Problems& problems) {
  if (!std::isfinite(value)) {
    problems.push_back(what + " must be finite");
  } else if (value < 0.0) {
    problems.push_back(what + " must not be negative");
  }
}

void requireRotation(const Rotation rotation, Problems& problems) {
  if (rotation == Rotation::Unset) {
    problems.emplace_back("rotation is unset");
  } else if (rotation > Rotation::MAX) {
    // A byte read from a file can hold a value of no rotation.
    problems.emplace_back("rotation is unknown");
  }
}

void requireFinitePoint(const flatbuffers::geometry::Point& point,
                        const std::string& what, Problems& problems) {
  if (!std::isfinite(point.x()) || !std::isfinite(point.y())) {
    problems.push_back(what + " must be finite");
  }
}

void append(Problems& into, const Problems& from, const std::string& prefix) {
  for (const auto& problem : from) {
    into.push_back(prefix + problem);
  }
}

void requirePattern(const std::string& expression, const std::string& key,
                    Problems& problems) {
  if (expression.empty()) {
    problems.push_back(key + " pattern is empty");
    return;
  }
  try {
    static_cast<void>(std::regex(expression, std::regex::ECMAScript));
  } catch (const std::regex_error& error) {
    problems.push_back(key + " pattern does not compile: " + error.what());
  }
}

/// A pattern that names one thing has to capture it in exactly one group, or
/// it says which labels have the thing without saying which one. A pattern
/// that does not compile is left to requirePattern.
void requireOneCapture(const std::string& expression, const std::string& key,
                       Problems& problems) {
  try {
    const std::regex compiled(expression, std::regex::ECMAScript);
    if (compiled.mark_count() != 1) {
      problems.push_back(key +
                         " pattern must have exactly one capture group, not " +
                         std::to_string(compiled.mark_count()));
    }
  } catch (const std::regex_error&) {
    return;
  }
}

/// Problems of one configured sequence against the chip: every label must
/// be a routable port, and none may appear twice.
void checkSequence(
    const std::vector<std::string>& sequence, const std::string& name,
    const std::unordered_map<std::string_view, UnassignedRole>& roleOf,
    Problems& problems) {
  std::unordered_map<std::string_view, std::size_t> firstAt;
  for (std::size_t i = 0; i < sequence.size(); ++i) {
    const std::string prefix =
        name + "[" + std::to_string(i) + "]: '" + sequence[i] + "' ";
    const auto role = roleOf.find(sequence[i]);
    if (role == roleOf.end()) {
      problems.push_back(prefix + "is not a port of the chip");
    } else if (!isRoutable(role->second)) {
      problems.push_back(prefix + "is a " +
                         std::string(roleName(role->second)) +
                         " port, not a routable one");
    }
    const auto [first, inserted] = firstAt.try_emplace(sequence[i], i);
    if (!inserted) {
      problems.push_back(prefix + "appears twice; first at " +
                         std::to_string(first->second));
    }
  }
}

} // namespace

Problems validate(const flatbuffers::design::PortT& port) {
  Problems problems;
  if (port.label.empty()) {
    problems.emplace_back("label is empty");
  }
  if (port.role == UnassignedRole::Unset) {
    problems.emplace_back("role is unset");
  }
  return problems;
}

Problems validate(const flatbuffers::design::ChipT& chip) {
  Problems problems;
  for (std::size_t i = 0; i < chip.obstacles.size(); ++i) {
    const auto* const obstacle = chip.obstacles[i].get();
    if (obstacle == nullptr || obstacle->vertices.size() < 3) {
      problems.push_back("obstacle " + std::to_string(i) +
                         " has fewer than three vertices");
    }
  }
  // Configuration sequences name ports by label, so a label must be unique.
  std::unordered_set<std::string_view> labels;
  for (std::size_t i = 0; i < chip.ports.size(); ++i) {
    const std::string prefix = "port " + std::to_string(i) + ": ";
    const auto* const port = chip.ports[i].get();
    if (port == nullptr) {
      problems.push_back(prefix + "missing");
      continue;
    }
    append(problems, validate(*port), prefix);
    if (!port->label.empty() && !labels.insert(port->label).second) {
      problems.push_back(prefix + "label '" + port->label + "' is not unique");
    }
  }
  return problems;
}

Problems validate(const flatbuffers::design::ConnectionT& connection) {
  Problems problems;
  if (connection.source_role == AssignedRole::Unset) {
    problems.emplace_back("source role is unset");
  }
  if (connection.target_role == AssignedRole::Unset) {
    problems.emplace_back("target role is unset");
  }
  return problems;
}

Problems validate(const flatbuffers::design::DesignRulesT& rules) {
  Problems problems;
  requirePositive(rules.min_wire_spacing, "min_wire_spacing", problems);
  requirePositive(rules.min_obstacle_spacing, "min_obstacle_spacing", problems);
  requirePositive(rules.min_bend_radius, "min_bend_radius", problems);
  requirePositive(rules.min_straight_length, "min_straight_length", problems);
  requirePositive(rules.target_resonator_length, "target_resonator_length",
                  problems);
  requirePositive(rules.resonator_length_tolerance,
                  "resonator_length_tolerance", problems);
  if (rules.max_feedline_utilization == 0) {
    problems.emplace_back("max_feedline_utilization must be at least one");
  }
  return problems;
}

Problems validate(const flatbuffers::design::CpwCouplerT& coupler) {
  Problems problems;
  requireFinitePoint(coupler.center, "center", problems);
  requireRotation(coupler.rotation, problems);
  requirePositive(coupler.length, "length", problems);
  requirePositive(coupler.height, "height", problems);
  if (coupler.port == nullptr) {
    problems.emplace_back("port is missing");
    return problems;
  }
  if (coupler.port->role != UnassignedRole::Coupler) {
    problems.emplace_back("port role must be Coupler");
  }
  requireFinitePoint(coupler.port->center, "port: center", problems);
  if (!std::isfinite(coupler.port->orientation)) {
    problems.emplace_back("port: orientation must be finite");
  }
  append(problems, validate(*coupler.port), "port: ");
  return problems;
}

Problems validate(const flatbuffers::design::BridgeT& bridge) {
  Problems problems;
  requireFinitePoint(bridge.center, "center", problems);
  requireRotation(bridge.rotation, problems);
  requirePositive(bridge.width, "width", problems);
  requirePositive(bridge.height, "height", problems);
  return problems;
}

Problems validate(const PortPatternsT& patterns) {
  Problems problems;
  requirePattern(patterns.launcher, "launcher", problems);
  requirePattern(patterns.resonator, "resonator", problems);
  requirePattern(patterns.conventional, "conventional", problems);
  // Both remaining patterns are optional: a chip whose components carry no
  // crossing declares no bridge pattern, and a chip whose stages need no
  // component grouping declares no component pattern.
  if (!patterns.bridge_pair.empty()) {
    requirePattern(patterns.bridge_pair, "bridge_pair", problems);
  }
  if (!patterns.component.empty()) {
    requirePattern(patterns.component, "component", problems);
    requireOneCapture(patterns.component, "component", problems);
  }
  return problems;
}

Problems validate(const flatbuffers::config::BridgeRuleT& rule) {
  Problems problems;
  requirePattern(rule.first, "first", problems);
  requireOneCapture(rule.first, "first", problems);
  requirePattern(rule.second, "second", problems);
  requireOneCapture(rule.second, "second", problems);
  return problems;
}

Problems validate(const PortConfigT& ports) {
  Problems problems;
  if (ports.patterns == nullptr) {
    problems.emplace_back("patterns are missing");
  } else {
    append(problems, validate(*ports.patterns), "patterns: ");
  }
  if (ports.sequences == nullptr) {
    problems.emplace_back("[ports.sequences] is missing");
  }
  for (std::size_t i = 0; i < ports.bridge_pairs.size(); ++i) {
    const auto where = "bridge_pairs[" + std::to_string(i) + "]: ";
    if (ports.bridge_pairs[i] == nullptr) {
      problems.push_back(where + "is missing");
      continue;
    }
    append(problems, validate(*ports.bridge_pairs[i]), where);
  }
  // A rule pairs only ports the bridge_pair pattern selected, so a rule
  // without that pattern can pair nothing.
  if (!ports.bridge_pairs.empty() && ports.patterns != nullptr &&
      ports.patterns->bridge_pair.empty()) {
    problems.emplace_back(
        "bridge_pairs are declared without a bridge_pair pattern");
  }
  return problems;
}

Problems validate(const ConfigT& config) {
  Problems problems;
  if (config.chip_input.empty()) {
    problems.emplace_back("chip_input is empty");
  }
  if (config.ports == nullptr) {
    problems.emplace_back("ports section is missing");
  } else {
    append(problems, validate(*config.ports), "ports: ");
  }
  if (config.rules == nullptr) {
    problems.emplace_back("design rules are missing");
  } else {
    append(problems, validate(*config.rules), "rules: ");
  }
  // A grid needs two cells per axis to span the chip from edge to edge.
  if (config.grid != nullptr && config.grid->capacity_cells_x < 2) {
    problems.emplace_back("grid: capacity_cells_x must be at least two");
  }
  if (config.grid != nullptr && config.grid->capacity_cells_y == 1) {
    problems.emplace_back(
        "grid: capacity_cells_y must be 0, which takes the aspect ratio, or at "
        "least two");
  }
  if (config.grid != nullptr && config.grid->detail_factor == 0) {
    problems.emplace_back("grid: detail_factor must be at least one");
  }
  if (config.stages != nullptr) {
    const auto& stages = *config.stages;
    if (stages.capacity != nullptr) {
      requirePositive(stages.capacity->bottleneck_clearance,
                      "stages.capacity: bottleneck_clearance", problems);
      requirePositive(stages.capacity->crossing_pitch,
                      "stages.capacity: crossing_pitch", problems);
    }
    if (stages.solver != nullptr) {
      const auto& backend = stages.solver->backend;
      if (!backend.empty() && backend != "highs" && backend != "gurobi") {
        problems.push_back(
            "stages.solver: backend must be one of highs, gurobi, not '" +
            backend + "'");
      }
      requireNonNegative(stages.solver->time_limit, "stages.solver: time_limit",
                         problems);
      requireNonNegative(stages.solver->relative_gap,
                         "stages.solver: relative_gap", problems);
      if (stages.solver->threads > MAX_SOLVER_THREADS) {
        problems.push_back(
            std::format("stages.solver: threads must be at most {}, not {}",
                        MAX_SOLVER_THREADS, stages.solver->threads));
      }
    }
    if (stages.corridor != nullptr && stages.corridor->rounds == 0) {
      problems.emplace_back("stages.corridor: rounds must be at least one");
    }
    if (stages.detail != nullptr) {
      if (stages.detail->rounds == 0) {
        problems.emplace_back("stages.detail: rounds must be at least one");
      }
      requireNonNegative(stages.detail->obstacle_penalty_reach,
                         "stages.detail: obstacle_penalty_reach", problems);
      if (stages.detail->obstacle_penalty > MAX_OBSTACLE_PENALTY) {
        problems.push_back(std::format(
            "stages.detail: obstacle_penalty must be at most {}, not {}",
            MAX_OBSTACLE_PENALTY, stages.detail->obstacle_penalty));
      }
    }
    if (stages.final != nullptr) {
      const auto& routing = *stages.final;
      if (routing.rounds == 0) {
        problems.emplace_back("stages.final: rounds must be at least one");
      }
      if (routing.inner_rounds == 0) {
        problems.emplace_back(
            "stages.final: inner_rounds must be at least one");
      }
      if (routing.max_relaxation > MAX_FINAL_RELAXATION) {
        problems.push_back(std::format(
            "stages.final: max_relaxation must be at most {}, not {}",
            MAX_FINAL_RELAXATION, routing.max_relaxation));
      }
      requireNonNegative(routing.bend_penalty_norm,
                         "stages.final: bend_penalty_norm", problems);
      requireNonNegative(routing.wire_proximity_penalty_norm,
                         "stages.final: wire_proximity_penalty_norm", problems);
      requireNonNegative(routing.static_proximity_penalty_norm,
                         "stages.final: static_proximity_penalty_norm",
                         problems);
      requireNonNegative(routing.obstacle_penalty_reach,
                         "stages.final: obstacle_penalty_reach", problems);
      requireNonNegative(routing.length_point_clearance,
                         "stages.final: length_point_clearance", problems);
      requireShare(routing.length_point_band, 0.0, 1.0,
                   "stages.final: length_point_band", problems);
      if (routing.length_point_price > MAX_LENGTH_POINT_PRICE) {
        problems.push_back(std::format(
            "stages.final: length_point_price must be at most {}, not {}",
            MAX_LENGTH_POINT_PRICE, routing.length_point_price));
      }
      if (routing.length_point_pairs == 0) {
        problems.emplace_back(
            "stages.final: length_point_pairs must be at least one");
      }
      if (routing.refinement_corridor_spacings == 0) {
        problems.emplace_back(
            "stages.final: refinement_corridor_spacings must be at least one");
      }
      if (routing.refinement_fence_pairs == 0) {
        problems.emplace_back(
            "stages.final: refinement_fence_pairs must be at least one");
      }
      requireShare(routing.coupler_max_shortfall, 0.0, 1.0,
                   "stages.final: coupler_max_shortfall", problems);
      requireNonNegative(routing.coupler_shift, "stages.final: coupler_shift",
                         problems);
      requireNonNegative(routing.coupler_jog, "stages.final: coupler_jog",
                         problems);
      if (routing.threads > MAX_FINAL_THREADS) {
        problems.push_back(
            std::format("stages.final: threads must be at most {}, not {}",
                        MAX_FINAL_THREADS, routing.threads));
      }
      requirePositive(routing.coupler_length, "stages.final: coupler_length",
                      problems);
      requirePositive(routing.coupler_height, "stages.final: coupler_height",
                      problems);
      requirePositive(routing.router_cell_size,
                      "stages.final: router_cell_size", problems);
      requireNonNegative(routing.router_grid_snap,
                         "stages.final: router_grid_snap", problems);
      if (std::isfinite(routing.router_cell_size) &&
          routing.router_cell_size > 0.0 &&
          std::isfinite(routing.router_grid_snap) &&
          routing.router_grid_snap > 0.0) {
        const auto steps = routing.router_grid_snap / routing.router_cell_size;
        if (std::abs(steps - std::round(steps)) > MULTIPLE_TOLERANCE * steps ||
            std::round(steps) < 1.0) {
          problems.push_back(std::format(
              "stages.final: router_grid_snap {:g} must be 0 or a whole "
              "multiple of router_cell_size {:g}",
              routing.router_grid_snap, routing.router_cell_size));
        }
      }
      requireShare(routing.coupler_bias, 0.5, 1.0, "stages.final: coupler_bias",
                   problems);
    }
  }
  return problems;
}

Problems validate(const ConfigT& config, const ChipT& chip) {
  Problems problems;
  if (config.ports == nullptr) {
    return problems;
  }
  const auto& ports = *config.ports;

  std::unordered_map<std::string_view, UnassignedRole> roleOf;
  for (const auto& port : chip.ports) {
    if (port != nullptr) {
      roleOf.emplace(port->label, port->role);
    }
  }

  if (ports.sequences != nullptr) {
    const auto& sequences = *ports.sequences;
    checkSequence(sequences.all_outer, "all_outer", roleOf, problems);
    checkSequence(sequences.fixed_outer, "fixed_outer", roleOf, problems);
    const std::unordered_set<std::string_view> allOuter(
        sequences.all_outer.begin(), sequences.all_outer.end());
    for (std::size_t i = 0; i < sequences.fixed_outer.size(); ++i) {
      if (!allOuter.contains(sequences.fixed_outer[i])) {
        problems.push_back("fixed_outer[" + std::to_string(i) + "]: '" +
                           sequences.fixed_outer[i] + "' is not in all_outer");
      }
    }
  }

  // The two declarations of a bridge have to agree. The pattern says which
  // ports are ends of a crossing and the rules say which two of them pair, so
  // a port that one declaration knows and the other does not makes a pairing
  // that is not the one the configuration reads as.
  const auto matches = bridgeMatchesOf(chip, ports.bridge_pairs);
  for (std::size_t index = 0; index < chip.ports.size(); ++index) {
    const auto& port = chip.ports[index];
    if (port == nullptr) {
      continue;
    }
    const auto bridging = port->role == UnassignedRole::BridgePair;
    const auto claimed = matches[index].size();
    if (bridging && claimed == 0) {
      problems.push_back("port '" + port->label +
                         "' is a bridge_pair port that no bridge rule pairs");
    } else if (!bridging && claimed > 0) {
      problems.push_back("port '" + port->label +
                         "' is paired by a bridge rule but its role is " +
                         std::string(roleName(port->role)));
    } else if (claimed > 1) {
      problems.push_back("port '" + port->label + "' is paired by " +
                         std::to_string(claimed) + " bridge rule sides");
    }
  }

  // A rule pairs two ports of one component. A bridge port whose rule finds
  // no partner there would end a wire inside the coupler, so it is a problem
  // too. A bridge port that the component pattern does not match takes no
  // part in the pairing at all, which is the same problem.
  std::vector<bool> bridging(chip.ports.size(), false);
  for (const auto& pair : bridgePairsOf(chip, matches)) {
    bridging[pair.first] = true;
    bridging[pair.second] = true;
  }
  for (std::size_t index = 0; index < chip.ports.size(); ++index) {
    const auto& port = chip.ports[index];
    if (port == nullptr || port->role != UnassignedRole::BridgePair ||
        matches[index].size() != 1 || bridging[index]) {
      continue;
    }
    if (port->component.empty()) {
      problems.push_back("port '" + port->label +
                         "' is a bridge_pair port that the component pattern "
                         "does not match");
      continue;
    }
    problems.push_back("port '" + port->label +
                       "' is a bridge_pair port without a unique partner in "
                       "component '" +
                       port->component + "'");
  }
  return problems;
}

} // namespace mqt::scpd::design
