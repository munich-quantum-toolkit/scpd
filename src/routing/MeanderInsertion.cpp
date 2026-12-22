/*
 * Copyright (c) 2026 Chair for Design Automation, TUM
 * Copyright (c) 2026 Munich Quantum Software Company GmbH
 * All rights reserved.
 *
 * SPDX-License-Identifier: MIT
 *
 * Licensed under the MIT License
 */

#include "mqt-scpd/routing/MeanderInsertion.hpp"

#include "mqt-scpd/routing/Heading.hpp"
#include "mqt-scpd/routing/Path.hpp"
#include "mqt-scpd/routing/PathGeometry.hpp"
#include "mqt-scpd/routing/Primitives.hpp"
#include "mqt-scpd/routing/SelfIntersection.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <ranges>
#include <unordered_map>
#include <utility>
#include <vector>

namespace mqt::scpd::routing {

namespace {

/// The most fingers a meander has.
constexpr uint32_t MAX_FINGERS = 15;

/// The widest pair, in cells of the straight runs, that the sweep over every
/// cell tries.
constexpr int64_t SMALL_SPAN = 150;

/// How many times a placement is built again deeper when its rendering falls
/// short of the required length.
constexpr int BUILD_ATTEMPTS = 4;

/// How many times a placement is built again, deeper or shallower, when its
/// rendering misses the required length in the exact mode.
constexpr int EXACT_BUILD_ATTEMPTS = 6;

/// A cell with a heading and the move that leaves it, in signed arithmetic,
/// so that a candidate off the grid is a number and not a wrapped one.
struct Spot {
  int64_t x = 0;
  int64_t y = 0;
  Heading heading = 0;
  uint16_t primitive = 0;
};

/// A run of spots that replaces part of a path.
using Piece = std::vector<Spot>;

/// A box in signed arithmetic, both bounds included.
struct Box {
  int64_t minX = 0;
  int64_t maxX = -1;
  int64_t minY = 0;
  int64_t maxY = -1;
  [[nodiscard]] bool holds(const int64_t x, const int64_t y) const {
    return x >= minX && x <= maxX && y >= minY && y <= maxY;
  }
};

/// Where a move from a spot ends, on the heading it exits with.
Spot after(const Spot& at, const Primitive& move) {
  return {.x = at.x + move.dx,
          .y = at.y + move.dy,
          .heading = move.exitHeading,
          .primitive = 0};
}

/// Appends the cells that a move sweeps from a spot, each tagged with the
/// move. The end of the move is left out: it is where the next move starts,
/// and the tag of a cell is the move that leaves it, as the router writes its
/// own paths.
void appendMove(Piece& into, const Spot& at, const Primitive& move) {
  const Spot end = after(at, move);
  into.push_back(
      {.x = at.x, .y = at.y, .heading = at.heading, .primitive = move.id});
  for (const CellOffset& offset : move.swept) {
    const Spot cell{.x = at.x + offset.dx,
                    .y = at.y + offset.dy,
                    .heading = at.heading,
                    .primitive = move.id};
    if ((offset.dx == 0 && offset.dy == 0) ||
        (cell.x == end.x && cell.y == end.y)) {
      continue;
    }
    if (into.back().x == cell.x && into.back().y == cell.y) {
      continue;
    }
    into.push_back(cell);
  }
}

/// Appends a straight run of so many steps from a spot along its heading, and
/// moves the spot to the end of the run.
void appendStraight(Piece& into, Spot& at, const MovePrimitives& primitives,
                    const int64_t steps) {
  const HeadingVector v = headingVector(at.heading);
  const uint16_t straight = primitives.straight(at.heading);
  for (int64_t k = 0; k < steps; ++k) {
    into.push_back(
        {.x = at.x, .y = at.y, .heading = at.heading, .primitive = straight});
    at.x += v.dx;
    at.y += v.dy;
  }
}

/// One or two moves that take a cell of the path from its heading onto a
/// heading across the path, or from a heading across the path onto the
/// heading of the path.
struct Chain {
  /// Its cells, from the first to the one before its end.
  Piece cells;
  /// Where it starts, on the heading it starts with.
  Spot from;
  /// Where it ends, on the heading it ends with.
  Spot to;
  double cost = 0.0;
};

/// The headings a chain may end on, one flag per heading.
using Targets = std::array<bool, NUM_HEADINGS>;

/// Lengths of the moves in the metric used for the resonator target.
class MoveLengths {
public:
  MoveLengths(const MovePrimitives& primitives, const Point cellSize) {
    if (cellSize.x() == 1.0 && cellSize.y() == 1.0) {
      return;
    }
    for (Heading heading = 0; heading < NUM_HEADINGS; ++heading) {
      for (const auto& move : primitives.of(heading)) {
        scaled.emplace(&move, polylineLength(move.samples, cellSize));
      }
    }
  }

  [[nodiscard]] double operator()(const Primitive& move) const {
    return scaled.empty() ? move.cost : scaled.at(&move);
  }

private:
  std::unordered_map<const Primitive*, double> scaled;
};

/// Every chain that leaves a cell of the path and ends on a target heading
/// inside the box: each single move that does, and the cheapest pair of moves
/// per target heading.
std::vector<Chain> chainsFrom(const MovePrimitives& primitives,
                              const Spot& from, const Targets& target,
                              const Box& box, const MoveLengths& lengths) {
  std::vector<Chain> chains;
  std::array<std::optional<Chain>, NUM_HEADINGS> bestPair;
  for (const Primitive& first : primitives.of(from.heading)) {
    Chain one;
    one.from = from;
    appendMove(one.cells, from, first);
    one.to = after(from, first);
    one.cost = lengths(first);
    if (!box.holds(one.to.x, one.to.y)) {
      continue;
    }
    for (const Primitive& second : primitives.of(one.to.heading)) {
      if (!target.at(second.exitHeading)) {
        continue;
      }
      const Spot end = after(one.to, second);
      if (!box.holds(end.x, end.y)) {
        continue;
      }
      const double cost = lengths(first) + lengths(second);
      auto& best = bestPair.at(end.heading);
      if (best.has_value() && best->cost <= cost) {
        continue;
      }
      Chain two = one;
      appendMove(two.cells, one.to, second);
      two.to = end;
      two.cost = cost;
      best = std::move(two);
    }
    if (target.at(one.to.heading)) {
      chains.push_back(std::move(one));
    }
  }
  for (auto& best : bestPair) {
    if (best.has_value()) {
      chains.push_back(std::move(*best));
    }
  }
  return chains;
}

/// Every chain that starts on a target heading inside the box and ends at a
/// cell of the path on the heading of the path there: each single move that
/// does, and the cheapest pair of moves per target heading.
std::vector<Chain> chainsInto(const MovePrimitives& primitives, const Spot& to,
                              const Targets& target, const Box& box,
                              const MoveLengths& lengths) {
  std::vector<Chain> chains;
  std::array<std::optional<Chain>, NUM_HEADINGS> bestPair;
  for (Heading heading = 0; heading < NUM_HEADINGS; ++heading) {
    if (!target.at(heading)) {
      continue;
    }
    for (const Primitive& first : primitives.of(heading)) {
      if (first.exitHeading == to.heading) {
        const Spot start{.x = to.x - first.dx,
                         .y = to.y - first.dy,
                         .heading = heading,
                         .primitive = 0};
        if (box.holds(start.x, start.y)) {
          Chain one;
          one.from = start;
          one.to = to;
          one.cost = lengths(first);
          appendMove(one.cells, start, first);
          chains.push_back(std::move(one));
        }
      }
      for (const Primitive& second : primitives.of(first.exitHeading)) {
        if (second.exitHeading != to.heading) {
          continue;
        }
        const Spot middle{.x = to.x - second.dx,
                          .y = to.y - second.dy,
                          .heading = first.exitHeading,
                          .primitive = 0};
        const Spot start{.x = middle.x - first.dx,
                         .y = middle.y - first.dy,
                         .heading = heading,
                         .primitive = 0};
        if (!box.holds(middle.x, middle.y) || !box.holds(start.x, start.y)) {
          continue;
        }
        const double cost = lengths(first) + lengths(second);
        auto& best = bestPair.at(heading);
        if (best.has_value() && best->cost <= cost) {
          continue;
        }
        Chain two;
        two.from = start;
        two.to = to;
        two.cost = cost;
        appendMove(two.cells, start, first);
        appendMove(two.cells, middle, second);
        best = std::move(two);
      }
    }
  }
  for (auto& best : bestPair) {
    if (best.has_value()) {
      chains.push_back(std::move(*best));
    }
  }
  return chains;
}

/// The quarter turn of the primitives from one heading onto another, or
/// nothing when the primitives hold none.
const Primitive* quarterTurn(const MovePrimitives& primitives,
                             const Heading from, const Heading to) {
  for (const Primitive& move : primitives.of(from)) {
    if (move.exitHeading == to) {
      return &move;
    }
  }
  return nullptr;
}

/// What a loop is built from, besides its two ends.
struct LoopShape {
  /// The length the loop has to have, in cells.
  double wanted = 0.0;
  /// How much longer than `wanted` the loop may come out at its flattest, in
  /// cells.
  double slack = 0.0;
  /// The box the loop stays in, `safety` cells short of its edge.
  Box box;
  uint32_t safety = 0;
  uint32_t legSpacing = 0;
  uint32_t fingers = 1;
};

/// A meander from a cell on a heading to a cell on the opposite heading
/// beside it: out along the heading, a quarter turn, across, a quarter turn,
/// and back, `fingers` times side by side. Each finger is as deep as the
/// first, and a run across at the foot of two fingers joins them. Its depth is
/// what the wanted length makes it.
///
/// With `u` the step out, `v` the step across and the quarter turns as moves,
/// the meander joins the two cells when `b - a` is the legs along `u`, the runs
/// along `v` and the turns together. That fixes the length of the runs across
/// and the difference between the first and the last leg.
std::optional<Piece> buildLoop(const MovePrimitives& primitives, const Spot& a,
                               const Spot& b, const LoopShape& shape,
                               const MoveLengths& lengths,
                               MeanderResult::Refusals& why) {
  if (b.heading != reverse(a.heading)) {
    ++why.headingsApart;
    return std::nullopt;
  }
  const HeadingVector along = headingVector(a.heading);
  const int64_t dx = b.x - a.x;
  const int64_t dy = b.y - a.y;
  // The side that b lies on, across the heading of a.
  Heading across = a.heading;
  for (const int eighths : {2, -2}) {
    const Heading candidate = turned(a.heading, eighths);
    const HeadingVector v = headingVector(candidate);
    if ((dx * v.dx) + (dy * v.dy) > 0) {
      across = candidate;
    }
  }
  if (across == a.heading) {
    ++why.tooClose;
    return std::nullopt;
  }
  // The turns at the head of a finger, from the heading out onto the one
  // across and from there back, and at its foot the other way round.
  const Primitive* first = quarterTurn(primitives, a.heading, across);
  const Primitive* second = quarterTurn(primitives, across, b.heading);
  const Primitive* third = quarterTurn(primitives, b.heading, across);
  const Primitive* fourth = quarterTurn(primitives, across, a.heading);
  if (first == nullptr || second == nullptr ||
      (shape.fingers > 1 && (third == nullptr || fourth == nullptr))) {
    ++why.headingsApart;
    return std::nullopt;
  }
  const HeadingVector v = headingVector(across);
  // One step along a heading: one cell along an axis, two along a diagonal,
  // in squared length. The step out and the step across have the same.
  const int64_t norm = (along.dx * along.dx) + (along.dy * along.dy);
  const double outStep =
      lengths(*primitives.find(a.heading, primitives.straight(a.heading)));
  const double acrossStep =
      lengths(*primitives.find(across, primitives.straight(across)));
  // The heads of the fingers and the feet between them.
  const auto heads = static_cast<int64_t>((shape.fingers + 1) / 2);
  const int64_t feet = heads - 1;
  const auto runs = static_cast<int64_t>(shape.fingers);
  // What the straight runs have to cover once every turn is made.
  int64_t restX = dx - (heads * (first->dx + second->dx));
  int64_t restY = dy - (heads * (first->dy + second->dy));
  double turns =
      static_cast<double>(heads) * (lengths(*first) + lengths(*second));
  if (feet > 0) {
    restX -= feet * (third->dx + fourth->dx);
    restY -= feet * (third->dy + fourth->dy);
    turns += static_cast<double>(feet) * (lengths(*third) + lengths(*fourth));
  }
  const int64_t alongRest = (restX * along.dx) + (restY * along.dy);
  const int64_t acrossRest = (restX * v.dx) + (restY * v.dy);
  if (alongRest % norm != 0 || acrossRest % norm != 0) {
    ++why.noJoin;
    return std::nullopt;
  }
  // How many steps the first leg is longer than the last, and the steps of
  // all runs across together, shared out as evenly as they go.
  const int64_t forward = alongRest / norm;
  const int64_t acrossSteps = acrossRest / norm;
  const int64_t narrowest = acrossSteps < 0 ? -1 : acrossSteps / runs;
  if (narrowest < 0 || static_cast<double>(narrowest) * acrossStep <
                           static_cast<double>(shape.legSpacing)) {
    ++why.tooClose;
    return std::nullopt;
  }
  // The meander is the first leg, the legs between, the last leg, the runs
  // and the turns long. The legs between are as long as the first, and the
  // last is the first less the forward difference, so each step deeper adds
  // one step per leg. Rounded up, so that the length is not undershot.
  const auto legs = static_cast<double>(shape.fingers + 1);
  const double legSteps =
      (shape.wanted - turns - (static_cast<double>(acrossSteps) * acrossStep)) /
      outStep;
  double out = std::ceil((legSteps + static_cast<double>(forward)) / legs);
  // No leg of a meander is shorter than nothing. A loop at its flattest that
  // comes out longer than wanted by at most the slack is built flat.
  const auto flattest = static_cast<double>(std::max<int64_t>(0, forward));
  if (out < flattest) {
    if (legs * outStep * (flattest - out) > shape.slack) {
      ++why.noDepth;
      return std::nullopt;
    }
    out = flattest;
  }
  if (!(out <=
        static_cast<double>(std::max(shape.box.maxX - shape.box.minX,
                                     shape.box.maxY - shape.box.minY)))) {
    ++why.outsideBox;
    return std::nullopt;
  }
  const auto outSteps = static_cast<int64_t>(out);
  const int64_t back = outSteps - forward;
  // The far edge of the meander, `safety` cells short of the box: the end of
  // the first turn, measured along the heading out. On a diagonal the end of
  // the last head is a corner of its own, and a meander of several fingers
  // reaches back past its start at their feet.
  const auto margin = static_cast<double>(shape.safety);
  const auto beyond = [&](const double x, const double y) {
    return x < static_cast<double>(shape.box.minX) + margin ||
           x > static_cast<double>(shape.box.maxX) - margin ||
           y < static_cast<double>(shape.box.minY) + margin ||
           y > static_cast<double>(shape.box.maxY) - margin;
  };
  const auto alongOf = [&](const Primitive& turn) {
    return static_cast<double>((turn.dx * along.dx) + (turn.dy * along.dy)) /
           static_cast<double>(norm);
  };
  const auto at = [&](const Spot& from, const double depth) {
    return std::pair{static_cast<double>(from.x) + (depth * along.dx),
                     static_cast<double>(from.y) + (depth * along.dy)};
  };
  const auto [farX, farY] =
      at(a, static_cast<double>(outSteps) + alongOf(*first));
  bool outside = beyond(farX, farY);
  if (!outside && isDiagonal(a.heading)) {
    const auto [backX, backY] =
        at(b, static_cast<double>(back) - alongOf(*second));
    outside = beyond(backX, backY);
  }
  if (!outside && feet > 0) {
    const auto [footX, footY] =
        at(a, alongOf(*first) + alongOf(*second) + alongOf(*third));
    outside = beyond(footX, footY);
  }
  if (outside) {
    ++why.outsideBox;
    return std::nullopt;
  }

  Piece loop;
  Spot spot = a;
  appendStraight(loop, spot, primitives, outSteps);
  for (int64_t run = 0; run < runs; ++run) {
    const bool head = run % 2 == 0;
    const Primitive& onto = head ? *first : *third;
    const Primitive& off = head ? *second : *fourth;
    appendMove(loop, spot, onto);
    spot = after(spot, onto);
    appendStraight(loop, spot, primitives,
                   (acrossSteps / runs) + (run < acrossSteps % runs ? 1 : 0));
    appendMove(loop, spot, off);
    spot = after(spot, off);
    appendStraight(loop, spot, primitives, run + 1 == runs ? back : outSteps);
  }
  if (spot.x != b.x || spot.y != b.y) {
    ++why.noJoin;
    return std::nullopt;
  }
  return loop;
}

/// A cell of a straight run of the path: where it is, the rendered length up
/// to it, and its index in the path.
struct Straight {
  Spot spot;
  double lengthAt = 0.0;
  std::size_t index = 0;
};

} // namespace

MeanderResult insertMeander(const MovePrimitives& primitives, Path& original,
                            const double required,
                            const CellPredicate& enterable,
                            const MeanderOptions& options,
                            const CellPrice& price) {
  MeanderResult result;
  if (original.size() < 2) {
    return result;
  }
  Path path = original;
  std::vector<PathSegment> segments;
  std::ignore =
      samplePath(primitives, path, path.front(), segments, options.cellSize);
  result.lengthBefore =
      segments.empty() ? 0.0 : segments.back().lengthAt.back();
  result.lengthAfter = result.lengthBefore;
  const double tolerance =
      options.exact ? std::max(0.0, options.tolerance) : 0.0;
  if (options.exact && result.lengthBefore > required + tolerance) {
    result.tooLong = true;
    return result;
  }
  if (result.lengthBefore >= required - tolerance) {
    result.reached = true;
    return result;
  }
  double wanted = required;
  if (!options.exact &&
      wanted - result.lengthBefore < options.smallDeficitMargin) {
    wanted += options.smallDeficitMargin;
  }
  const double deficit = wanted - result.lengthBefore;
  const MoveLengths lengths(primitives, options.cellSize);

  // The cells of the straight runs. The sampler has just cut the path into
  // its segments, so each cell is found again in the path in order. A run of
  // one straight step counts as well: it is the cell that an arc ends on when
  // another arc or the end of the path follows.
  std::vector<Straight> straights;
  std::size_t cursor = 0;
  for (const PathSegment& segment : segments) {
    if (!segment.straight() &&
        !primitives.isStraight(segment.heading, segment.primitive)) {
      continue;
    }
    for (std::size_t i = 0; i < segment.cells.size(); ++i) {
      const PathPoint& cell = segment.cells[i];
      while (cursor < path.size() && !(path[cursor] == cell)) {
        ++cursor;
      }
      if (cursor >= path.size()) {
        return result;
      }
      straights.push_back({.spot = {.x = cell.x,
                                    .y = cell.y,
                                    .heading = cell.heading,
                                    .primitive = cell.primitive},
                           .lengthAt = segment.lengthAt[i],
                           .index = cursor});
    }
  }
  const std::size_t count = straights.size();
  if (count < 2) {
    return result;
  }
  const std::size_t step = std::max<std::size_t>(1, count / 100);
  std::size_t start = std::min<std::size_t>(count, options.startMargin);
  while (start < count && straights[start].index < options.keepBefore) {
    ++start;
  }
  result.straightCells = static_cast<uint32_t>(count);
  result.reserved = static_cast<uint32_t>(start);
  // The widest span of any pair of the cells left over, the room a loop has
  // to be built in, so that an insertion that built none says why in one
  // figure.
  if (start < count) {
    auto minX = straights[start].spot.x;
    auto maxX = minX;
    auto minY = straights[start].spot.y;
    auto maxY = minY;
    for (auto i = start + 1; i < count; ++i) {
      const auto& spot = straights[i].spot;
      minX = std::min(minX, spot.x);
      maxX = std::max(maxX, spot.x);
      minY = std::min(minY, spot.y);
      maxY = std::max(maxY, spot.y);
    }
    result.widestSpan =
        static_cast<uint32_t>(std::max(maxX - minX, maxY - minY));
  }
  const Box box{.minX = 0,
                .maxX = static_cast<int64_t>(options.width) - 1,
                .minY = 0,
                .maxY = static_cast<int64_t>(options.height) - 1};

  // The chains of a cell depend on which headings a pair reaches out along.
  // Every cell is the near end of many pairs and the far end of many more,
  // so the chains are built once per cell and set of target headings.
  using Chains = std::vector<Chain>;
  constexpr std::size_t targetSets = 6;
  std::vector<std::array<std::optional<Chains>, targetSets>> heads(count);
  std::vector<std::array<std::optional<Chains>, targetSets>> tails(count);
  const auto headsOf = [&](const std::size_t at, const std::size_t key,
                           const Targets& target) -> const Chains& {
    auto& slot = heads[at].at(key);
    if (!slot.has_value()) {
      slot = chainsFrom(primitives, straights[at].spot, target, box, lengths);
    }
    return *slot;
  };
  const auto tailsOf = [&](const std::size_t at, const std::size_t key,
                           const Targets& target) -> const Chains& {
    auto& slot = tails[at].at(key);
    if (!slot.has_value()) {
      slot = chainsInto(primitives, straights[at].spot, target, box, lengths);
    }
    return *slot;
  };

  // The head, the meander and the tail as one run of cells, or nothing when
  // the meander does not fit or a cell of it may not be entered.
  const auto assemble = [&](const Chain& head, const Chain& tail,
                            const double loopLength,
                            const uint32_t fingers) -> std::optional<Piece> {
    const auto loop = buildLoop(primitives, head.to, tail.from,
                                {.wanted = loopLength,
                                 .slack = tolerance,
                                 .box = box,
                                 .safety = options.safety,
                                 .legSpacing = options.legSpacing,
                                 .fingers = fingers},
                                lengths, result.refusals);
    if (!loop.has_value()) {
      return std::nullopt;
    }
    Piece piece;
    piece.reserve(head.cells.size() + loop->size() + tail.cells.size());
    for (const Piece* const part : {&head.cells, &*loop, &tail.cells}) {
      for (const Spot& spot : *part) {
        if (!box.holds(spot.x, spot.y) ||
            !enterable(static_cast<uint32_t>(spot.x),
                       static_cast<uint32_t>(spot.y))) {
          ++result.refusals.blocked;
          return std::nullopt;
        }
        piece.push_back(spot);
      }
    }
    return piece;
  };

  // The fewest fingers that a meander between two turned ends fits with: one
  // loop first, as deep as the length makes it, and more of them, each
  // shallower, when the deep one leaves the grid or meets a closed cell. More
  // fingers only narrow the runs across and add turns, so the count stops
  // growing once a meander is too narrow or too long at its flattest.
  const auto fewestFingers = [&](const Chain& head, const Chain& tail,
                                 const double loopLength)
      -> std::optional<std::pair<Piece, uint32_t>> {
    for (uint32_t fingers = 1; fingers <= MAX_FINGERS; fingers += 2) {
      const auto refused = result.refusals;
      auto piece = assemble(head, tail, loopLength, fingers);
      if (piece.has_value()) {
        return std::pair{std::move(*piece), fingers};
      }
      if (result.refusals.tooClose != refused.tooClose ||
          result.refusals.noDepth != refused.noDepth ||
          result.refusals.headingsApart != refused.headingsApart) {
        break;
      }
    }
    return std::nullopt;
  };

  // The path with a piece in place of the cells between a pair, or nothing
  // when the spliced path meets itself.
  PathLoopScratch scratch;
  const auto splice = [&](const Straight& g0, const Straight& g1,
                          const Piece& piece) -> Path {
    Path spliced;
    spliced.reserve(path.size() + piece.size());
    spliced.insert(spliced.end(), path.begin(),
                   path.begin() + static_cast<std::ptrdiff_t>(g0.index));
    for (const Spot& spot : piece) {
      spliced.push_back({.x = static_cast<uint32_t>(spot.x),
                         .y = static_cast<uint32_t>(spot.y),
                         .heading = spot.heading,
                         .primitive = spot.primitive});
    }
    spliced.insert(spliced.end(),
                   path.begin() + static_cast<std::ptrdiff_t>(g1.index),
                   path.end());
    if (pathSelfIntersects(spliced, options.width, options.height, scratch)) {
      ++result.refusals.selfCrossing;
      return {};
    }
    return spliced;
  };

  // Whether a rendering meets the requirement: at least the required length,
  // or within the tolerance of it in the exact mode.
  const auto meets = [&](const double rendered) {
    return options.exact ? std::abs(rendered - required) <= tolerance
                         : rendered >= required;
  };
  // Takes a placement: the meander is built for the length it should have,
  // and where the rendering falls short of the requirement by a fraction of a
  // cell per bend, it is built again that much deeper. In the exact mode it is
  // also built again shallower, until it lands within a cell of the required
  // length, and the rendering nearest to it is taken. The path changes only
  // when a rendering meets the requirement.
  const auto take = [&](const Straight& g0, const Straight& g1,
                        const Chain& head, const Chain& tail, double loopLength,
                        const uint32_t fingers) {
    Path best;
    double bestLength = 0.0;
    CellBox bestBox{.minX = 1, .maxX = 0, .minY = 1, .maxY = 0};
    bool built = false;
    const int attempts = options.exact ? EXACT_BUILD_ATTEMPTS : BUILD_ATTEMPTS;
    for (int attempt = 0; attempt < attempts; ++attempt) {
      const auto piece = assemble(head, tail, loopLength, fingers);
      Path candidate = piece.has_value() ? splice(g0, g1, *piece) : Path{};
      if (candidate.empty()) {
        break;
      }
      built = true;
      const double rendered =
          renderedLength(primitives, candidate, options.cellSize);
      if (meets(rendered) &&
          (best.empty() ||
           std::abs(rendered - required) < std::abs(bestLength - required))) {
        best = std::move(candidate);
        bestLength = rendered;
        const auto [lowX, highX] = std::ranges::minmax(
            *piece |
            std::views::transform([](const Spot& spot) { return spot.x; }));
        const auto [lowY, highY] = std::ranges::minmax(
            *piece |
            std::views::transform([](const Spot& spot) { return spot.y; }));
        bestBox = {.minX = static_cast<uint32_t>(lowX),
                   .maxX = static_cast<uint32_t>(highX),
                   .minY = static_cast<uint32_t>(lowY),
                   .maxY = static_cast<uint32_t>(highY)};
      }
      if (options.exact) {
        if (std::abs(rendered - required) <= 1.0) {
          break;
        }
        loopLength += required - rendered;
        continue;
      }
      if (rendered >= required) {
        break;
      }
      loopLength += (required - rendered) + 1.0;
    }
    if (best.empty()) {
      if (built) {
        ++result.refusals.offLength;
      }
      return false;
    }
    original = std::move(best);
    result.reached = true;
    result.inserted = true;
    result.lengthAfter = bestLength;
    result.meander = bestBox;
    return true;
  };

  // What the cells of the path cost and where its steps change direction,
  // summed up front, so that a candidate is scored by what it adds and what
  // it takes out without a walk over the whole path.
  std::vector<double> priceUpTo(path.size() + 1, 0.0);
  std::vector<uint32_t> bendsUpTo(path.size() + 1, 0);
  for (std::size_t at = 0; at < path.size(); ++at) {
    priceUpTo[at + 1] = priceUpTo[at] + price(path[at].x, path[at].y);
    bendsUpTo[at + 1] = bendsUpTo[at];
    if (at > 0 && path[at].heading != path[at - 1].heading) {
      ++bendsUpTo[at + 1];
    }
  }
  // The score of the spliced path: the price of every cell, and the bend
  // price per change of direction. The changes at the seams are counted on
  // the piece and at both splice boundaries.
  const auto scoreOf = [&](const Straight& g0, const Straight& g1,
                           const Piece& piece) {
    double total =
        priceUpTo[g0.index] + (priceUpTo.back() - priceUpTo[g1.index]);
    auto bends =
        bendsUpTo[g0.index] + (bendsUpTo.back() - bendsUpTo[g1.index + 1]);
    std::optional<Heading> previous;
    if (g0.index > 0) {
      previous = path[g0.index - 1].heading;
    }
    for (const Spot& spot : piece) {
      total +=
          price(static_cast<uint32_t>(spot.x), static_cast<uint32_t>(spot.y));
      if (previous.has_value() && *previous != spot.heading) {
        ++bends;
      }
      previous = spot.heading;
    }
    if (previous.has_value() && *previous != path[g1.index].heading) {
      ++bends;
    }
    return total + (options.bendPrice * bends);
  };

  // A placement that fits, by what it takes to build it again: the pair, the
  // headings it reaches out along, the two turned ends by their index in the
  // chains of the pair, and the number of fingers.
  struct Fit {
    std::size_t from = 0;
    std::size_t to = 0;
    Targets target{};
    std::size_t key = 0;
    std::size_t head = 0;
    std::size_t tail = 0;
    double loopLength = 0.0;
    uint32_t fingers = 1;
    double score = 0.0;
  };
  std::vector<Fit> fits;

  // One sweep over the pairs, `stride` cells apart and spanning at most
  // `widest`, with a meander along the axes or along the diagonals. It tells
  // whether it took a placement.
  //
  // The pairs are tried by their span, the smallest first, and within one
  // span from the end of the path, so that among equal scores the meander
  // nearest the end of the path is taken.
  const auto first = static_cast<int64_t>(start);
  const auto last = static_cast<int64_t>(count) - 1;
  const auto sweep = [&](const int64_t stride, const int64_t widest,
                         const bool diagonal) {
    fits.clear();
    for (int64_t span = stride; span <= std::min(widest, last - first);
         span += stride) {
      for (int64_t i = last; i - span >= first; i -= stride) {
        const int64_t j = i - span;
        const Straight& g0 = straights[static_cast<std::size_t>(j)];
        const Straight& g1 = straights[static_cast<std::size_t>(i)];
        // A meander reaches out across the pair: across a pair along x it
        // runs along y, and the other way round. Across a pair along a
        // diagonal, the smaller of its two distances at least half the
        // larger, it may run along the other diagonal.
        const int64_t apartX = std::abs(g1.spot.x - g0.spot.x);
        const int64_t apartY = std::abs(g1.spot.y - g0.spot.y);
        Targets target{};
        std::size_t key = 0;
        if (diagonal) {
          if (apartX == 0 || apartY == 0 ||
              2 * std::min(apartX, apartY) < std::max(apartX, apartY)) {
            continue;
          }
          const bool sameSign =
              (g1.spot.x - g0.spot.x > 0) == (g1.spot.y - g0.spot.y > 0);
          target.at(sameSign ? 3 : 1) = true;
          target.at(sameSign ? 7 : 5) = true;
          key = sameSign ? 5U : 4U;
        } else {
          if (apartX >= apartY) {
            target[0] = true;
            target[4] = true;
            key |= 1U;
          }
          if (apartX <= apartY) {
            target[2] = true;
            target[6] = true;
            key |= 2U;
          }
        }
        // What replaces the cells between the pair has to be as long as they
        // were, plus the deficit.
        const double lengthToAdd = (g1.lengthAt - g0.lengthAt) + deficit;
        const Chains& headChains =
            headsOf(static_cast<std::size_t>(j), key, target);
        const Chains& tailChains =
            tailsOf(static_cast<std::size_t>(i), key, target);
        for (std::size_t h = 0; h < headChains.size(); ++h) {
          const Chain& head = headChains[h];
          for (std::size_t t = 0; t < tailChains.size(); ++t) {
            const Chain& tail = tailChains[t];
            ++result.candidates;
            if (tail.from.heading != reverse(head.to.heading)) {
              ++result.refusals.headingsApart;
              continue;
            }
            const double loopLength = lengthToAdd - head.cost - tail.cost;
            const auto fit = fewestFingers(head, tail, loopLength);
            if (!fit.has_value()) {
              continue;
            }
            fits.push_back({.from = static_cast<std::size_t>(j),
                            .to = static_cast<std::size_t>(i),
                            .target = target,
                            .key = key,
                            .head = h,
                            .tail = t,
                            .loopLength = loopLength,
                            .fingers = fit->second,
                            .score = scoreOf(g0, g1, fit->first)});
          }
        }
      }
    }
    std::ranges::stable_sort(fits, {}, &Fit::score);
    for (const auto& fit : fits) {
      const Chain& head = headsOf(fit.from, fit.key, fit.target)[fit.head];
      const Chain& tail = tailsOf(fit.to, fit.key, fit.target)[fit.tail];
      if (take(straights[fit.from], straights[fit.to], head, tail,
               fit.loopLength, fit.fingers)) {
        return true;
      }
    }
    return false;
  };

  // The coarse sweep first, about a hundred cells of the path to choose
  // from. Where it finds nothing, every cell, with pairs no wider than
  // SMALL_SPAN, so that a small meander between close cells is tried as well.
  // A meander along the diagonals is the last resort: the layout keeps its
  // meanders on the axes.
  const auto stride = static_cast<int64_t>(step);
  for (const bool diagonal : {false, true}) {
    if (sweep(stride, last - first, diagonal) ||
        (stride > 1 && sweep(1, SMALL_SPAN, diagonal))) {
      return result;
    }
  }
  return result;
}

std::vector<std::pair<const char*, uint32_t>>
MeanderResult::Refusals::said() const {
  const std::array<std::pair<const char*, uint32_t>, 8> all{{
      {"the two ends do not face each other", headingsApart},
      {"no pair far enough apart for the legs", tooClose},
      {"the stretch it replaces is already longer", noDepth},
      {"no room beside the way for the loop", outsideBox},
      {"the loop does not come back to the pair", noJoin},
      {"a cell of the loop is closed", blocked},
      {"the way would meet itself", selfCrossing},
      {"no rendering of the loop came out at the length", offLength},
  }};
  std::vector<std::pair<const char*, uint32_t>> found;
  for (const auto& one : all) {
    if (one.second != 0) {
      found.push_back(one);
    }
  }
  std::ranges::stable_sort(found, std::ranges::greater{},
                           &std::pair<const char*, uint32_t>::second);
  return found;
}

} // namespace mqt::scpd::routing
