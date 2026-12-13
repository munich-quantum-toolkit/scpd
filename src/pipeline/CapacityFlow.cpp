/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/pipeline/CapacityFlow.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <functional>
#include <limits>
#include <optional>
#include <queue>
#include <stdexcept>
#include <utility>
#include <vector>

namespace mqt::scpd::pipeline {
namespace {

/// Whether a demand may use an edge.
bool opens(const FlowEdge& edge, const std::uint32_t demand) {
  return !edge.users.has_value() ||
         std::ranges::find(*edge.users, demand) != edge.users->end();
}

/// Throws when an edge or a demand names a chamber out of range, or an edge
/// a demand that does not exist.
void checkNames(const std::uint32_t chambers,
                const std::vector<FlowEdge>& edges,
                const std::vector<FlowDemand>& demands) {
  for (std::size_t index = 0; index < edges.size(); ++index) {
    for (const auto chamber : edges[index].chambers) {
      if (chamber >= chambers) {
        throw std::invalid_argument(std::format(
            "edge {} names chamber {} of {}", index, chamber, chambers));
      }
    }
    if (edges[index].users.has_value()) {
      for (const auto user : *edges[index].users) {
        if (user >= demands.size()) {
          throw std::invalid_argument(
              std::format("edge {} is open to demand {} of {}", index, user,
                          demands.size()));
        }
      }
    }
  }
  for (std::size_t index = 0; index < demands.size(); ++index) {
    if (demands[index].crossings.size() > MAX_CROSSINGS) {
      throw std::invalid_argument(
          std::format("demand {} has {} groups to cross, more than {}", index,
                      demands[index].crossings.size(), MAX_CROSSINGS));
    }
    for (const auto& group : demands[index].crossings) {
      for (const auto edge : group) {
        if (edge >= edges.size()) {
          throw std::invalid_argument(
              std::format("demand {} has to cross edge {} of {}", index, edge,
                          edges.size()));
        }
      }
    }
    for (const auto& side : {demands[index].from, demands[index].to}) {
      for (const auto chamber : side) {
        if (chamber >= chambers) {
          throw std::invalid_argument(std::format(
              "demand {} names chamber {} of {}", index, chamber, chambers));
        }
      }
    }
  }
}

/// The edges at every chamber.
std::vector<std::vector<std::uint32_t>>
edgesAround(const std::uint32_t chambers, const std::vector<FlowEdge>& edges) {
  std::vector<std::vector<std::uint32_t>> around(chambers);
  for (std::uint32_t index = 0; index < edges.size(); ++index) {
    for (const auto chamber : edges[index].chambers) {
      around[chamber].push_back(index);
    }
  }
  return around;
}

/// The group of edges to cross each edge is in for one demand, or
/// `NO_GROUP`; `groupsOf` writes it over `group`.
constexpr std::uint32_t NO_GROUP = std::numeric_limits<std::uint32_t>::max();

void groupsOf(const std::size_t edges, const FlowDemand& wanted,
              std::vector<std::uint32_t>& group) {
  group.assign(edges, NO_GROUP);
  for (std::uint32_t at = 0; at < wanted.crossings.size(); ++at) {
    for (const auto edge : wanted.crossings[at]) {
      group[edge] = at;
    }
  }
}

/// Whether an edge entered from chamber `from` leads into chamber `to`: by
/// a bottleneck with sides only to a chamber across its line (21q_dense:
/// g924, among four chambers at the apex of a fan of gates, led 45 and f14
/// straight into the chamber beyond g397 and g357, 2026-11-02); otherwise
/// to every chamber of it.
[[nodiscard]] bool leadsTo(const FlowEdge& edge, const std::uint32_t from,
                           const std::uint32_t to) {
  if (!edge.sides.has_value()) {
    return true;
  }
  const auto& [one, other] = *edge.sides;
  if (std::ranges::find(one, from) != one.end()) {
    return std::ranges::find(other, to) != other.end();
  }
  if (std::ranges::find(other, from) != other.end()) {
    return std::ranges::find(one, to) != one.end();
  }
  return true;
}

/// The way of one demand with the fewest edges over the edges open to it
/// that `usable` lets it take; nothing when there is none.
///
/// A state of the search is a chamber and the groups of edges to cross the
/// way has crossed so far. An edge of a group is taken only while that
/// group is not crossed, and the way ends in an end chamber with every
/// group crossed.
template <typename Usable>
std::optional<std::vector<std::uint32_t>>
fewestEdges(const std::uint32_t chambers, const std::vector<FlowEdge>& edges,
            const std::vector<std::vector<std::uint32_t>>& around,
            const FlowDemand& wanted, const std::uint32_t demand,
            const Usable& usable) {
  std::vector<std::uint32_t> group;
  groupsOf(edges.size(), wanted, group);
  const auto masks = std::size_t{1} << wanted.crossings.size();
  const auto all = masks - 1;
  const auto stateOf = [masks](const std::uint32_t chamber,
                               const std::size_t mask) {
    return (static_cast<std::size_t>(chamber) * masks) + mask;
  };
  // The edge each state was first reached over, and the state before.
  constexpr auto START = std::numeric_limits<std::uint32_t>::max();
  constexpr auto UNSEEN = START - 1;
  std::vector<std::uint32_t> over(static_cast<std::size_t>(chambers) * masks,
                                  UNSEEN);
  std::vector<std::size_t> before(over.size(), 0);
  std::queue<std::size_t> pending;
  for (const auto chamber : wanted.from) {
    const auto state = stateOf(chamber, 0);
    if (over[state] == UNSEEN) {
      over[state] = START;
      pending.push(state);
    }
  }
  while (!pending.empty()) {
    const auto state = pending.front();
    pending.pop();
    const auto chamber = static_cast<std::uint32_t>(state / masks);
    const auto mask = state % masks;
    if (mask == all &&
        std::ranges::find(wanted.to, chamber) != wanted.to.end()) {
      std::vector<std::uint32_t> way;
      for (auto at = state; over[at] != START; at = before[at]) {
        way.push_back(over[at]);
      }
      std::ranges::reverse(way);
      return way;
    }
    for (const auto index : around[chamber]) {
      if (!opens(edges[index], demand) || !usable(index)) {
        continue;
      }
      auto onward = mask;
      if (group[index] != NO_GROUP) {
        const auto bit = std::size_t{1} << group[index];
        if ((mask & bit) != 0) {
          continue;
        }
        onward |= bit;
      }
      // An edge leads into its other chambers: back into the one it was
      // entered from is no step, and crosses nothing — unless that one is
      // all it has, as a stretch of a feedline open at one end has.
      const auto& sides = edges[index].chambers;
      const bool loop = std::ranges::all_of(
          sides, [chamber](const std::uint32_t c) { return c == chamber; });
      for (const auto next : sides) {
        if ((next == chamber && !loop) ||
            !leadsTo(edges[index], chamber, next)) {
          continue;
        }
        const auto reached = stateOf(next, onward);
        if (over[reached] == UNSEEN) {
          over[reached] = index;
          before[reached] = state;
          pending.push(reached);
        }
        if (loop) {
          break;
        }
      }
    }
  }
  return std::nullopt;
}

/// The centre of an edge's line: the middle of a bottleneck, or of the
/// stretch of a feedline a wire crosses.
FlowPoint centreOf(const FlowEdge& edge) {
  return {.x = 0.5 * (edge.from.x + edge.to.x),
          .y = 0.5 * (edge.from.y + edge.to.y)};
}

/// The distance between two points.
double apart(const FlowPoint a, const FlowPoint b) {
  return std::hypot(a.x - b.x, a.y - b.y);
}

/// An entry of the queue of `shortestWay`: a state and the length of the
/// way to it.
struct WayEntry {
  double cost;
  std::size_t state;
  bool operator>(const WayEntry& other) const { return cost > other.cost; }
};

/// The edges of one check as `shortestWay` walks them, and the memory of a
/// search, kept from search to search of the check. A place is an edge and
/// one of its chambers, the one a way leaves it into: the places of an edge
/// follow each other in the order of its chambers, and the edges in theirs.
struct Places {
  Places(const std::vector<FlowEdge>& edgesIn,
         const std::vector<std::vector<std::uint32_t>>& aroundIn)
      : edges(edgesIn), around(aroundIn), first(edgesIn.size() + 1, 0) {
    centres.reserve(edges.size());
    for (std::size_t index = 0; index < edges.size(); ++index) {
      centres.push_back(centreOf(edges[index]));
      first[index + 1] = first[index] + edges[index].chambers.size();
      for (const auto chamber : edges[index].chambers) {
        edgeOf.push_back(static_cast<std::uint32_t>(index));
        chamberOf.push_back(chamber);
        stepsFrom.push_back(steps.size());
        steps.resize(steps.size() + around[chamber].size());
      }
    }
    measured.assign(edgeOf.size(), 0);
  }

  /// From the centre of the edge of a place to the centre of each edge at
  /// its chamber, in the order of `around`; measured when first asked for.
  [[nodiscard]] const double* stepsOf(const std::size_t place) {
    auto* lengths = steps.data() + stepsFrom[place];
    if (measured[place] == 0) {
      const auto& centre = centres[edgeOf[place]];
      const auto& next = around[chamberOf[place]];
      for (std::size_t k = 0; k < next.size(); ++k) {
        lengths[k] = apart(centre, centres[next[k]]);
      }
      measured[place] = 1;
    }
    return lengths;
  }

  const std::vector<FlowEdge>& edges;
  /// The edges at every chamber.
  const std::vector<std::vector<std::uint32_t>>& around;
  /// Per edge, the centre of its line (`centreOf`).
  std::vector<FlowPoint> centres;
  /// Per edge, its first place, and one entry more: the number of places.
  std::vector<std::size_t> first;
  /// Per place, its edge, its chamber, and where its lengths (`stepsOf`)
  /// start in `steps`.
  std::vector<std::uint32_t> edgeOf;
  std::vector<std::uint32_t> chamberOf;
  std::vector<std::size_t> stepsFrom;
  std::vector<double> steps;
  std::vector<std::uint8_t> measured;
  /// The memory of a search: the groups of the demand, per state the
  /// shortest length known and the state before, and the queue as a heap.
  std::vector<std::uint32_t> group;
  std::vector<double> best;
  std::vector<std::size_t> before;
  std::vector<WayEntry> pending;
};

/// The way of one demand whose length is shortest — from its start to the
/// centre of the first edge it passes, from centre to centre, and from the
/// last centre to its end (user, 2026-10-13) — over the edges open to it
/// that `usable` lets it take, and that length; nothing when there is none.
///
/// A state of the search is a place (`Places`) and the groups of edges to
/// cross so far, as in `fewestEdges`: where a way stands depends on the
/// edge it came through, so a chamber alone is not a state.
template <typename Usable>
std::optional<std::pair<std::vector<std::uint32_t>, double>>
shortestWay(Places& places, const FlowDemand& wanted,
            const std::uint32_t demand, const Usable& usable) {
  const auto& edges = places.edges;
  const auto& around = places.around;
  auto& group = places.group;
  groupsOf(edges.size(), wanted, group);
  const auto masks = std::size_t{1} << wanted.crossings.size();
  const auto all = masks - 1;
  const auto length = [](const FlowPoint a, const FlowPoint b) {
    return std::hypot(a.x - b.x, a.y - b.y);
  };
  const auto ends = [&](const std::uint32_t chamber) {
    return std::ranges::find(wanted.to, chamber) != wanted.to.end();
  };
  if (wanted.crossings.empty() && std::ranges::any_of(wanted.from, ends)) {
    return std::pair{std::vector<std::uint32_t>{},
                     length(wanted.start, wanted.end)};
  }
  // Every state an index: the place, the mask.
  const auto& first = places.first;
  const auto states = first.back() * masks;
  const auto FINISH = states;
  auto& best = places.best;
  auto& before = places.before;
  best.assign(states + 1, std::numeric_limits<double>::max());
  before.assign(states + 1, FINISH);
  // The queue as `std::priority_queue` keeps it, over the memory of the
  // searches before.
  auto& pending = places.pending;
  pending.clear();
  const auto push = [&pending](const WayEntry entry) {
    pending.push_back(entry);
    std::push_heap(pending.begin(), pending.end(), std::greater<>{});
  };
  // Into edge `index` from `chamber`, at `cost` so far and `mask` crossed:
  // a state for every other chamber of it.
  const auto enter = [&](const std::uint32_t index, const std::uint32_t chamber,
                         const std::size_t mask, const double cost,
                         const std::size_t from) {
    if (!opens(edges[index], demand) || !usable(index)) {
      return;
    }
    auto onward = mask;
    if (group[index] != NO_GROUP) {
      const auto bit = std::size_t{1} << group[index];
      if ((mask & bit) != 0) {
        return;
      }
      onward |= bit;
    }
    const auto& sides = edges[index].chambers;
    const bool loop = std::ranges::all_of(
        sides, [chamber](const std::uint32_t c) { return c == chamber; });
    for (std::size_t k = 0; k < sides.size(); ++k) {
      if ((sides[k] == chamber && !loop) ||
          !leadsTo(edges[index], chamber, sides[k])) {
        continue;
      }
      const auto state = ((first[index] + k) * masks) + onward;
      if (cost < best[state]) {
        best[state] = cost;
        before[state] = from;
        push({cost, state});
      }
      if (loop) {
        break;
      }
    }
  };
  for (const auto chamber : wanted.from) {
    for (const auto index : around[chamber]) {
      enter(index, chamber, 0, apart(wanted.start, places.centres[index]),
            FINISH);
    }
  }
  while (!pending.empty()) {
    const auto [cost, state] = pending.front();
    std::pop_heap(pending.begin(), pending.end(), std::greater<>{});
    pending.pop_back();
    if (cost > best[state]) {
      continue;
    }
    if (state == FINISH) {
      std::vector<std::uint32_t> way;
      for (auto at = before[FINISH]; at != FINISH; at = before[at]) {
        way.push_back(places.edgeOf[at / masks]);
      }
      std::ranges::reverse(way);
      return std::pair{std::move(way), cost};
    }
    const auto place = state / masks;
    const auto mask = state % masks;
    const auto index = places.edgeOf[place];
    const auto chamber = places.chamberOf[place];
    if (mask == all && ends(chamber)) {
      const auto done = cost + apart(wanted.end, places.centres[index]);
      if (done < best[FINISH]) {
        best[FINISH] = done;
        before[FINISH] = state;
        push({done, FINISH});
      }
    }
    const auto& next = around[chamber];
    const auto* steps = places.stepsOf(place);
    for (std::size_t k = 0; k < next.size(); ++k) {
      if (next[k] != index) {
        enter(next[k], chamber, mask, cost + steps[k], state);
      }
    }
  }
  return std::nullopt;
}

} // namespace

std::uint32_t wiresThroughGap(const double cells, const double clearance) {
  if (!(clearance > 0.0) || cells < clearance) {
    return 0;
  }
  return static_cast<std::uint32_t>(std::floor(cells / clearance));
}

FlowCheck checkInTurn(const std::uint32_t chambers,
                      const std::vector<FlowEdge>& edges,
                      const std::vector<FlowDemand>& demands,
                      const double detour, const InTurnRules rules) {
  checkNames(chambers, edges, demands);
  const auto around = edgesAround(chambers, edges);
  Places places(edges, around);
  FlowCheck check;
  check.ways.assign(demands.size(), std::nullopt);
  check.load.assign(edges.size(), 0);
  check.overflow.assign(edges.size(), 0);
  check.lengths.assign(demands.size(), 0.0);
  check.tooLong.assign(demands.size(), false);
  // An edge that still takes a wire; `barred` is one closed besides, while
  // a demand is routed off it.
  constexpr auto NONE = std::numeric_limits<std::uint32_t>::max();
  std::uint32_t barred = NONE;
  const auto free = [&](const std::uint32_t index) {
    return index != barred && check.load[index] < edges[index].capacity;
  };
  const auto any = [](const std::uint32_t /*index*/) { return true; };
  // An edge that takes a wire at all, whatever its load.
  const auto takes = [&](const std::uint32_t index) {
    return edges[index].capacity > 0;
  };
  using Way = std::optional<std::vector<std::uint32_t>>;
  // The way a demand takes by its rule over the edges as they are loaded;
  // `within` says whether it keeps to the edges that still take a wire.
  const auto routeOne = [&](const std::uint32_t demand, bool& within) -> Way {
    const auto& wanted = demands[demand];
    within = false;
    if (wanted.longest.has_value()) {
      // The shortest way within the capacities, else the shortest at all;
      // either only when it is short enough.
      for (const bool withinCapacity : {true, false}) {
        const auto found = withinCapacity
                               ? shortestWay(places, wanted, demand, free)
                               : shortestWay(places, wanted, demand, any);
        if (!found.has_value()) {
          continue;
        }
        check.lengths[demand] = found->second;
        if (found->second <= *wanted.longest) {
          within = withinCapacity;
          return found->first;
        }
        check.tooLong[demand] = !withinCapacity;
      }
      return std::nullopt;
    }
    if (detour > 0.0) {
      // The shortest way within the capacities when it is no longer than
      // `detour` times the shortest over the edges that take a wire at all
      // (user, 2026-10-14: a gate that takes none is no way to measure by),
      // else that shortest; and when every way passes such a gate, the
      // shortest at all.
      auto shortest = rules.detourOverTakers
                          ? shortestWay(places, wanted, demand, takes)
                          : shortestWay(places, wanted, demand, any);
      if (!shortest.has_value()) {
        shortest = shortestWay(places, wanted, demand, any);
      }
      if (!shortest.has_value()) {
        return std::nullopt;
      }
      const auto near = shortestWay(places, wanted, demand, free);
      if (near.has_value() &&
          near->second <= (detour * shortest->second) + 1e-9) {
        within = true;
        check.lengths[demand] = near->second;
        return near->first;
      }
      check.lengths[demand] = shortest->second;
      return shortest->first;
    }
    auto way = fewestEdges(chambers, edges, around, wanted, demand, free);
    if (way.has_value()) {
      within = true;
      return way;
    }
    return fewestEdges(chambers, edges, around, wanted, demand, any);
  };
  const auto put = [&](const std::uint32_t demand, Way way) {
    if (way.has_value()) {
      for (const auto index : *way) {
        ++check.load[index];
      }
    }
    check.ways[demand] = std::move(way);
  };
  const auto take = [&](const std::uint32_t demand) {
    Way way = std::move(check.ways[demand]);
    check.ways[demand].reset();
    if (way.has_value()) {
      for (const auto index : *way) {
        --check.load[index];
      }
    }
    return way;
  };
  const auto overfills = [&](const std::uint32_t demand) {
    const auto& way = check.ways[demand];
    return way.has_value() &&
           std::ranges::any_of(*way, [&](const std::uint32_t index) {
             return check.load[index] > edges[index].capacity;
           });
  };

  // The first sweep, in order.
  for (std::uint32_t demand = 0; demand < demands.size(); ++demand) {
    bool within = false;
    put(demand, routeOne(demand, within));
  }
  // Rip up and reroute (user, 2026-10-14): a sweep backward, then forward,
  // and so on, over the demands that overfill an edge. Each is taken off
  // its way and routed again. When it keeps to no way within the
  // capacities, every demand on an edge its way would overfill is taken
  // off in turn and routed again within the capacities off that edge;
  // then the demand once more.
  while (check.sweeps < rules.mostSweeps) {
    bool lost = false;
    for (std::uint32_t demand = 0; demand < demands.size() && !lost; ++demand) {
      lost = overfills(demand);
    }
    if (!lost) {
      break;
    }
    ++check.sweeps;
    const bool backward = (check.sweeps % 2) == 0;
    bool moved = false;
    for (std::uint32_t k = 0; k < demands.size(); ++k) {
      const auto demand =
          backward ? static_cast<std::uint32_t>(demands.size() - 1 - k) : k;
      if (!overfills(demand)) {
        continue;
      }
      take(demand);
      bool within = false;
      auto way = routeOne(demand, within);
      if (!within && way.has_value()) {
        for (const auto index : *way) {
          for (std::uint32_t other = 0;
               other < demands.size() &&
               check.load[index] >= edges[index].capacity;
               ++other) {
            if (other == demand || !check.ways[other].has_value() ||
                std::ranges::find(*check.ways[other], index) ==
                    check.ways[other]->end()) {
              continue;
            }
            auto kept = take(other);
            barred = index;
            bool otherWithin = false;
            auto elsewhere = routeOne(other, otherWithin);
            barred = NONE;
            if (otherWithin && elsewhere.has_value()) {
              put(other, std::move(elsewhere));
              moved = true;
            } else {
              put(other, std::move(kept));
            }
          }
        }
        way = routeOne(demand, within);
      }
      moved = moved || within;
      put(demand, std::move(way));
    }
    if (!moved) {
      break;
    }
  }
  for (std::uint32_t index = 0; index < edges.size(); ++index) {
    check.overflow[index] = check.load[index] > edges[index].capacity
                                ? check.load[index] - edges[index].capacity
                                : 0U;
    check.shortBy += check.overflow[index];
  }
  return check;
}

} // namespace mqt::scpd::pipeline
