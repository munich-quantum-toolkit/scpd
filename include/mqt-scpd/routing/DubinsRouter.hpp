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

#include "mqt-scpd/grid/BitGrid.hpp"
#include "mqt-scpd/routing/BucketQueue.hpp"
#include "mqt-scpd/routing/CrossingConstraints.hpp"
#include "mqt-scpd/routing/Heading.hpp"
#include "mqt-scpd/routing/Path.hpp"
#include "mqt-scpd/routing/Primitives.hpp"
#include "mqt-scpd/routing/SearchScratch.hpp"
#include "mqt-scpd/routing/SelfIntersection.hpp"
#include "mqt-scpd/routing/mqt_scpd_routing_export.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <unordered_map>
#include <vector>

namespace mqt::scpd::routing {

/**
 * @brief The estimate that route() steers by.
 *
 * routeOrthogonal() always steers by the octile distance, whatever the
 * setting.
 */
enum class Heuristic : uint8_t {
  /// The shortest eight-connected distance to the target over the cells of
  /// the corridor, from one backward Dijkstra search per route. It follows
  /// the corridor, so a search in a winding corridor does not flood the
  /// corridor. The search also drops every move that ends on a cell from
  /// which no walk through the corridor reaches the target. The cells of
  /// every move form a chain of neighbors (see Primitive::swept), so no path
  /// of moves from that cell reaches the target either. The default.
  ///
  /// The backward search runs only as far as route() needs it. The search
  /// looks up the end cell of each move it tries, and the backward search
  /// stops when that cell has its final distance. A route therefore pays for
  /// every cell of the corridor that is nearer the target than the farthest
  /// end cell its search looks up. When the source or a looked-up end cell
  /// cannot reach the target, the backward search runs over every cell that
  /// can reach the target. A move that ends in a separate part of the
  /// corridor causes this, even behind a wall that the move cannot cross.
  ///
  /// The distances are counted in hundredths of a cell and clamped to
  /// 2^22 - 1. Every cell more than about 41,943 cells from the target has
  /// that one distance, so the estimate does not steer the search there.
  DistanceField,
  /// The octile distance to the target. It ignores the corridor and needs no
  /// computation before the search.
  Octile,
};

/**
 * @brief A curvature-constrained A* search over cells and eight-way headings
 * whose moves are the primitives of one bend radius.
 *
 * A router reads shared grids and writes only its own scratch. The threading
 * model is therefore one router per thread over the same grids. The obstacle
 * mask and the corridor mask are bit grids attached by pointer. The router
 * owns the static proximity penalty. The wire proximity penalty is a view.
 * The router packs the corridor mask and the static proximity into one
 * working byte per cell, so the inner loop touches one cache line per swept
 * cell.
 *
 * The corridor is the region that the search may use. The router takes it as
 * a mask whose set bits mark the cells outside the corridor. A port corridor
 * (grid::PortCorridor) is something else: the strip that the obstacle keepout
 * leaves open in front of a port.
 *
 * A router and its scratch form one per-thread context. The scratch belongs
 * to the caller and outlives the router. Nothing else that a router reads is
 * copied per thread. The primitives are shared by pointer and never bound by
 * reference, so a router outlives whatever built them. A router can be neither
 * copied nor moved. A copy would share the scratch of the original, and a
 * moved-from router would keep the state of tables it no longer holds.
 *
 * A router supports bend radii from 2 to 23 cells (MIN_BEND_RADIUS and
 * MAX_BEND_RADIUS). MovePrimitives also supports larger radii for geometry
 * operations outside the router. The constructor validates that the moves
 * fit the search tables.
 *
 * The search tests whether the cells that a move sweeps and its end cell lie
 * in the corridor, and it tests the cells it starts from and ends at. It does
 * not test the cells of the straight stubs; the caller keeps them in the
 * corridor. Collision checks use rasterized cells, rather than the continuous
 * wire outline. A diagonal step sweeps only its end cell, so it can pass
 * between blocked cells that touch at a corner. Turn cells are sampled from
 * their exact curves (see Primitive::swept).
 *
 * The caller must leave at least one cell of clearance beyond the half-width
 * of the wire in the corridor and keepout.
 */
class MQT_SCPD_ROUTING_EXPORT DubinsRouter {
public:
  /**
   * @brief The largest bend radius a router accepts, in cells.
   *
   * The supported radius limit of the router. Larger radii remain available
   * through MovePrimitives for geometry operations.
   */
  static constexpr uint32_t MAX_BEND_RADIUS = 23;

  /**
   * @brief The smallest bend radius a router accepts, in cells.
   *
   * The lower end of the radius range validated for the router's search
   * tables. MovePrimitives accepts smaller radii for geometry operations.
   */
  static constexpr uint32_t MIN_BEND_RADIUS = 2;

  /**
   * @brief Creates a router over the grid of a scratch.
   * @param primitives The move primitives, shared with other routers.
   * @param scratch The search records of this thread. The router takes the
   * size of its grid from @p scratch and keeps a reference to it.
   * @param params The search parameters.
   * @pre @p scratch outlives the router, and nothing moves from it while the
   * router holds it.
   * @throws std::invalid_argument If @p primitives is null, if their bend
   * radius is smaller than MIN_BEND_RADIUS or larger than MAX_BEND_RADIUS,
   * if the grid of @p scratch has no cells or more than 65535 cells along an
   * axis, or if the bend radius of @p params is not the one the primitives
   * were built with. The primitives of every radius from MIN_BEND_RADIUS to
   * MAX_BEND_RADIUS fit the search tables.
   */
  DubinsRouter(std::shared_ptr<const MovePrimitives> primitives,
               SearchScratch& scratch, SearchParams params = {});

  DubinsRouter(const DubinsRouter&) = delete;
  DubinsRouter& operator=(const DubinsRouter&) = delete;
  DubinsRouter(DubinsRouter&&) = delete;
  DubinsRouter& operator=(DubinsRouter&&) = delete;
  ~DubinsRouter() = default;

  /**
   * @brief Returns the width of the router grid.
   * @return The number of cells along the x axis.
   */
  [[nodiscard]] uint32_t width() const { return gridWidth; }

  /**
   * @brief Returns the height of the router grid.
   * @return The number of cells along the y axis.
   */
  [[nodiscard]] uint32_t height() const { return gridHeight; }

  /**
   * @brief Returns the number of cells of the router grid.
   * @return The width times the height.
   */
  [[nodiscard]] std::size_t cells() const {
    return static_cast<std::size_t>(gridWidth) * gridHeight;
  }

  /**
   * @brief Counts the bytes the router holds.
   *
   * The count is the size of the router object, plus every container the
   * router owns by its capacity, plus the bytes the crossing constraints and
   * the working set of the self-intersection test hold. It leaves out the
   * scratch, which belongs to the caller. For the sparse cost table the count
   * includes bucket pointers and stored entries, excluding allocator overhead.
   *
   * @return The number of bytes.
   */
  [[nodiscard]] std::size_t heldBytes() const;

  /**
   * @brief Returns the move primitives of the router.
   * @return The primitives the router was created with.
   */
  [[nodiscard]] const MovePrimitives& primitives() const {
    return *movePrimitives;
  }

  /**
   * @brief Returns the search parameters.
   * @return The parameters set last.
   */
  [[nodiscard]] const SearchParams& params() const { return searchParams; }

  /**
   * @brief Changes the search parameters.
   *
   * Only a changed bend penalty rebuilds the search tables. The function
   * builds the new tables before it releases the previous ones, so it holds
   * both for the time of the call.
   *
   * @param params The new parameters.
   * @throws std::invalid_argument If the bend radius of @p params is not the
   * one the primitives were built with.
   * @throws std::bad_alloc If the memory runs out. The previous parameters
   * and search tables then stay as they were.
   */
  void setParams(const SearchParams& params);

  /**
   * @brief Selects the estimate that route() steers by.
   *
   * routeOrthogonal() always steers by the octile distance.
   *
   * @param heuristic The estimate.
   */
  void setHeuristic(const Heuristic heuristic) { activeHeuristic = heuristic; }

  /**
   * @brief Selects whether route() adds the unavoidable turning toward the
   * target heading to its heuristic.
   *
   * A path has to arrive on the target heading, and every eighth turn it still
   * owes costs one bend penalty. The term is therefore @c bendPenalty times
   * the cyclic distance from the heading of a state to the target heading. It
   * is a lower bound on the turning that the state still has to pay, and it
   * cuts the number of states the search expands. routeOrthogonal() always
   * adds the term, whatever this setting.
   *
   * The term is on by default. It is consistent on its own: each move pays
   * at least its heading-distance penalty, and cyclic heading distance obeys
   * the triangle inequality. The distance estimate can be inconsistent:
   * a continuous turn can be shorter than its rasterized eight-connected
   * walk. A bend penalty can compensate for this difference when the heading
   * term is disabled; the heading term consumes that margin. Closed states
   * are not reopened, so the search does not guarantee a cheapest path with
   * an inconsistent estimate.
   *
   * @param on Whether route() adds the term.
   */
  void setBendLowerBound(const bool on) { bendLowerBound = on; }

  /**
   * @brief Returns the estimate that route() steers by.
   * @return The heuristic set last, Heuristic::DistanceField by default.
   */
  [[nodiscard]] Heuristic heuristic() const { return activeHeuristic; }

  // --- Grids -------------------------------------------------------------

  /**
   * @brief Attaches the static obstacles, shared and read-only.
   *
   * The static proximity and the free strip read the obstacles. The search
   * itself does not read them; it reads the corridor.
   *
   * @param obstacles The obstacle mask, in which a set bit is an obstacle
   * cell, or @c nullptr to detach the obstacles.
   * @pre @p obstacles stays alive while it is attached.
   * @throws std::invalid_argument If @p obstacles does not have the width and
   * the height of the router grid.
   */
  void attachObstacles(const grid::BitGrid* obstacles);

  /**
   * @brief Returns the attached obstacles.
   * @return The obstacle mask, or @c nullptr when none is attached.
   */
  [[nodiscard]] const grid::BitGrid* obstacles() const { return obstacleMask; }

  /**
   * @brief Attaches the corridor of the wire about to be routed.
   *
   * The search enters only the cells of the corridor. The function packs the
   * corridor mask with the static proximity into the working grid, which
   * costs one pass over the grid.
   *
   * The packed grid is a copy of the corridor mask at the time of the call.
   * After a change to the mask, attach the corridor again.
   *
   * @param corridor The corridor mask, in which a set bit marks a cell
   * outside the corridor, or @c nullptr to detach the corridor.
   * @pre @p corridor stays alive while it is attached, and it does not change
   * after the call.
   * @throws std::invalid_argument If @p corridor does not have the width and
   * the height of the router grid.
   */
  void attachCorridor(const grid::BitGrid* corridor);

  /**
   * @brief Attaches the corridor without the packing pass.
   *
   * The search then reads the bits of the corridor mask and the proximity
   * bytes separately. Each search is slower, but the attachment costs
   * nothing. This suits a fresh corridor for each of many short searches. A
   * change of the static proximity does not pack the corridor mask either, so
   * every search reads the mask as it is at the time of the search.
   *
   * @param corridor The corridor mask, in which a set bit marks a cell
   * outside the corridor, or @c nullptr to detach the corridor.
   * @pre @p corridor stays alive while it is attached.
   * @throws std::invalid_argument If @p corridor does not have the width and
   * the height of the router grid.
   */
  void attachCorridorUnpacked(const grid::BitGrid* corridor);

  /**
   * @brief Returns the attached corridor.
   * @return The corridor mask, or @c nullptr when no corridor is attached.
   */
  [[nodiscard]] const grid::BitGrid* corridor() const { return corridorMask; }

  /**
   * @brief Tests whether a cell lies outside the attached corridor.
   * @param x The column of the cell.
   * @param y The row of the cell.
   * @pre The cell lies in the router grid.
   * @return @c true when a corridor is attached and the cell lies outside it,
   * and @c false otherwise.
   */
  [[nodiscard]] bool corridorBlocked(uint32_t x, uint32_t y) const;

  /**
   * @brief Sets the static proximity penalty of every cell.
   *
   * The limit of @c 127 leaves the high bit of the working byte for the
   * corridor mask.
   *
   * @param penalty One penalty per cell in row-major order, each from @c 0 to
   * @c 127.
   * @post The working grid is packed again when attachCorridor() attached the
   * corridor.
   * @throws std::invalid_argument If @p penalty does not have one entry per
   * cell, or if an entry is above @c 127.
   */
  void setStaticProximity(std::vector<uint8_t> penalty);

  /**
   * @brief Returns the static proximity penalty of every cell.
   * @return One penalty per cell in row-major order, each from @c 0 to
   * @c 127.
   */
  [[nodiscard]] const std::vector<uint8_t>& staticProximity() const {
    return staticPenalties;
  }

  /**
   * @brief Computes the static proximity from the attached obstacles.
   *
   * An obstacle cell carries the full penalty. Around the obstacles, the
   * penalty decays linearly to one over @p distance cells of four-connected
   * growth. Every other cell carries no penalty. Without attached obstacles,
   * or with a zero @p distance or @p penalty, no cell carries a penalty.
   *
   * The growth allocates memory while it runs and frees it afterwards: one
   * byte per cell marks the cells it has reached, and two lists of four bytes
   * per entry hold the cells of the last layer and of the next layer. The
   * first layer is every obstacle cell. The two lists together hold at most
   * one entry per cell, but a list that grows holds its old and its new
   * memory for a moment. The peak is at most about 13 bytes per cell, which
   * a grid full of obstacles can reach.
   *
   * @param distance The number of cells of growth around the obstacles.
   * @param penalty The penalty of an obstacle cell, at most @c 127.
   * @post The working grid is packed again when attachCorridor() attached the
   * corridor.
   * @throws std::invalid_argument If @p penalty is above @c 127 while
   * obstacles are attached and @p distance is not zero. The penalties then
   * stay as they were.
   */
  void computeStaticProximity(uint32_t distance, uint8_t penalty);

  /**
   * @brief Recomputes the static proximity inside a window of cells only.
   *
   * Obstacles up to @p distance cells outside the window seed the growth, so
   * the window gets the values that computeStaticProximity() with the same
   * @p distance and @p penalty gives it. The cells outside the window keep
   * their penalties. Without attached obstacles, the function changes no
   * penalty.
   *
   * @param distance The number of cells of growth around the obstacles.
   * @param penalty The penalty of an obstacle cell, at most @c 127.
   * @param window The cells to recompute, both bounds included. The function
   * clips the window to the router grid. A window that lies wholly outside
   * the grid holds no cell, so the function changes no penalty.
   * @pre computeStaticProximity() has run, so that the cells outside the
   * window hold current penalties.
   * @post The working grid is out of date. Until a call packs it again, such
   * as attachCorridor(), route() reads the corridor and the proximity
   * separately.
   * @throws std::invalid_argument If @p penalty is above @c 127 while
   * obstacles are attached, @p window holds a cell of the router grid, and
   * @p distance is not zero. The penalties then stay as they were.
   */
  void computeStaticProximityWindow(uint32_t distance, uint8_t penalty,
                                    CellBox window);

  /**
   * @brief Attaches the wire proximity penalty of every cell.
   *
   * The router reads the penalties through a view and does not copy them. A
   * move adds 100 times the penalty of its end cell times one plus the cells
   * it sweeps to the 64-bit path cost.
   *
   * @param penalty One penalty per cell in row-major order, or @c nullptr to
   * detach the wire proximity.
   * @pre @p penalty stays alive while it is attached.
   * @throws std::invalid_argument If @p penalty does not have one entry per
   * cell.
   */
  void attachWireProximity(const std::vector<uint16_t>* penalty);

  /**
   * @brief Returns the static proximity penalty of one cell.
   * @param index The row-major index of the cell.
   * @pre @p index is less than cells().
   * @return The penalty, from @c 0 to @c 127.
   */
  [[nodiscard]] uint8_t staticPenalty(const std::size_t index) const {
    return staticPenalties[index];
  }

  /**
   * @brief Returns the wire proximity penalty of one cell.
   * @param index The row-major index of the cell.
   * @pre @p index is less than cells().
   * @return The penalty, or @c 0 when no wire proximity is attached.
   */
  [[nodiscard]] uint16_t wirePenalty(std::size_t index) const;

  // --- Crossing constraints ---------------------------------------------

  /**
   * @brief Builds the crossing constraints of routeOrthogonal() from routed
   * feedlines.
   *
   * The cells within the distance @p expandRadius of a straight run remember
   * the heading of the run, so a straight step may cross them at a right
   * angle only. The cells within one cell of a turn, or of the first and
   * last ten cells of a feedline, may not be entered at all. In the curve
   * band of a straight run, a turn may also bring a wire toward the right
   * angle to the run.
   * CrossingConstraints describes the rules.
   *
   * The function builds the new constraints before it releases the previous
   * ones, so it holds both for the time of the call.
   *
   * @param feedlines The routed feedlines.
   * @param skip One flag per feedline. The function leaves out a feedline
   * whose flag is set. A feedline beyond the end of @p skip counts.
   * @param expandRadius The distance in cells up to which a straight run
   * constrains the cells around it.
   * @param curveBand The width in cells of the curve band at the outer edge
   * of the zone of a straight run. Zero, the default, sets no band.
   * @post The new constraints replace the previous ones.
   * @throws std::bad_alloc If the memory runs out. The previous constraints
   * then stay as they were.
   */
  void buildOrthogonalConstraints(const std::vector<Path>& feedlines,
                                  const std::vector<bool>& skip,
                                  int expandRadius = 10, int curveBand = 0);

  /**
   * @brief Removes every crossing constraint.
   * @post The crossing constraints permit every cell and heading.
   */
  void clearOrthogonalConstraints();

  /**
   * @brief Sets the one feedline that the orthogonal routes may cross, once.
   *
   * Each orthogonal route builds zones around points of the feedline. A zone
   * covers the cells up to a radius along each axis from its points, on the far
   * side of a line through each point. The far side of a line is the side that
   * holds the target of the route. A line gets no zone when the source lies on
   * the same side, or when the target lies on the line. The rule builds three
   * kinds of zone:
   * - A straight zone surrounds each straight segment of the feedline, with
   *   @p straightRadius and the line of the segment. A straight step may
   *   enter a cell of the zone only on the heading that leaves the feedline
   *   at a right angle, and a turn may not touch the cell at all. A wire that
   *   crosses a straight segment therefore leaves it at a right angle.
   * - A curve zone surrounds one point of each run of points under one tag
   *   that is not a straight run over two or more cells: a turn, or a single
   *   straight step. The point is the last of the run, which for a turn is
   *   the last cell its arc sweeps. The line runs through that point along
   *   its heading, which for a turn is the heading the turn starts on. The
   *   zone has @p curveRadius. It does not cover the cells beside the rest
   *   of the arc.
   * - A head zone surrounds each of the first ten points of the feedline,
   *   with @p curveRadius. The line of a point runs along the step to the
   *   next of these points, or from the previous one for the last of them.
   *
   * No route may enter a cell of a curve zone or a head zone. A cell in the
   * straight zones of two segments with different exit headings may not be
   * entered either. A cell in a straight zone and in a curve zone or a head
   * zone keeps the rule of the straight zone.
   *
   * The setting holds for every orthogonal route until the next call. The
   * rule applies only when @p straightRadius is positive and @p feedline has
   * at least two cells.
   *
   * @param feedline The feedline, or @c nullptr for no single-crossing rule.
   * @param straightRadius The distance in cells, along each axis, up to which
   * a straight segment of the feedline constrains the far side.
   * @param curveRadius The distance in cells, along each axis, up to which a
   * curve zone or a head zone blocks the far side.
   * @pre @p feedline stays alive while it is set and keeps its move tags.
   * @throws std::invalid_argument If a point has an unknown heading or move
   * tag. Use paths tagged by this router's move table.
   */
  void setSingleCrossingFeedline(const Path* feedline, int straightRadius,
                                 int curveRadius);

  /**
   * @brief Exempts cells from the crossing rules of the orthogonal routes.
   *
   * An exempt cell passes the crossing tests of straight steps and turns:
   * neither the crossing constraints nor the single-crossing rule bind it.
   * The exemption suits the room around a coupler, where wires connect to
   * the coupler and run beside it on purpose.
   *
   * @param cells The row-major indices of the cells to exempt. The function
   * ignores an index outside the grid. An empty list removes the exemption.
   * @post The new exemption replaces the previous one.
   * @throws std::bad_alloc If the memory runs out. The previous exemption
   * then stays as it was.
   */
  void setCrossingExemption(const std::vector<uint32_t>& cells);

  /**
   * @brief Switches the reach check of routeOrthogonal() on or off.
   *
   * With the check on, routeOrthogonal() first floods the corridor from the
   * source to the target over the eight neighbors of each cell. When the
   * flood does not get to the target, the search does not run and the route
   * is empty. The cells of a move form a chain of neighbors in the corridor
   * (Primitive::swept), so a search finds no way where the flood does not
   * get through. The check therefore changes no route. It costs a flood per
   * search and saves the search that would fail, so it suits a run of
   * searches of which many fail.
   *
   * @param on Whether routeOrthogonal() runs the reach check.
   */
  void setReachCheck(bool on) { reachCheck = on; }

  /**
   * @brief Tests whether a straight step may enter a cell under a heading.
   *
   * This is the first test that routeOrthogonal() runs on each constrained
   * cell that a move enters, with the heading the move starts on.
   * turnAllowedOrthogonal(uint32_t, uint32_t, Heading, Heading) is the second
   * test, for a turn in the curve band. A check of a routed path asks the
   * same questions of each cell that the path enters after its first.
   * decodePath() gives the origin, endpoint, and occupancy span of each turn.
   *
   * The single-crossing rule exists only while routeOrthogonal() runs, so
   * outside a search the test reads the exemption and the crossing
   * constraints only. The test does not read the corridor.
   *
   * @param x The column of the cell.
   * @param y The row of the cell.
   * @param heading The heading of the step.
   * @return @c true when the step may enter the cell, and @c false for a
   * cell outside the router grid.
   */
  [[nodiscard]] bool crossingAllowedOrthogonal(uint32_t x, uint32_t y,
                                               Heading heading) const;

  /**
   * @brief Tests whether every turn may touch a cell.
   *
   * The heading of an arc changes along it, so every turn passes only a cell
   * that no crossing rule constrains, or an exempt cell. Outside a search,
   * the test reads the exemption and the crossing constraints only, as
   * crossingAllowedOrthogonal() does. The test does not read the corridor.
   *
   * @param x The column of the cell.
   * @param y The row of the cell.
   * @return @c true when every turn may touch the cell, and @c false for a
   * cell outside the router grid.
   */
  [[nodiscard]] bool turnAllowedOrthogonal(uint32_t x, uint32_t y) const;

  /**
   * @brief Tests whether one turn may touch a cell of the curve band.
   *
   * This is the second test that routeOrthogonal() runs on each constrained
   * cell that a turn enters. A turn passes an exempt cell, and a cell of the
   * curve band whose headings CrossingConstraints::turnAllowed() admits for
   * the turn. A turn that fails this test may still enter the cell when
   * crossingAllowedOrthogonal() admits the heading the turn starts on.
   *
   * @param x The column of the cell.
   * @param y The row of the cell.
   * @param entry The heading the turn starts on.
   * @param exit The heading the turn ends on.
   * @return @c true when the turn may touch the cell, and @c false for a
   * cell outside the router grid or outside the curve band that is not
   * exempt.
   */
  [[nodiscard]] bool turnAllowedOrthogonal(uint32_t x, uint32_t y,
                                           Heading entry, Heading exit) const;

  /**
   * @brief Returns the constraint mask of a cell.
   * @param x The column of the cell.
   * @param y The row of the cell.
   * @return @c 0 for a free cell, CrossingConstraints::CURVE_ZONE for a cell
   * that no route may enter, or else the set of the headings of the straight
   * runs present there, bit @c h for heading @c h. The mask is also @c 0 for
   * a cell outside the router grid and when no constraints are built.
   */
  [[nodiscard]] uint8_t constraintMaskAt(uint32_t x, uint32_t y) const;

  /**
   * @brief Returns the crossing constraints themselves.
   *
   * A check that reads them reports what the search refused.
   *
   * @return The constraints that buildOrthogonalConstraints() built last, or
   * empty constraints after clearOrthogonalConstraints(). They include
   * neither the exemption nor the single-crossing rule.
   */
  [[nodiscard]] const CrossingConstraints& crossingConstraints() const {
    return constraints;
  }

  // --- Searches -----------------------------------------------------------

  /**
   * @brief Routes a wire from the source to the target inside the corridor.
   *
   * The search runs between the two points that sanitize() computes. The
   * result starts at the source, runs its straight stubs, and ends at the
   * target. When the two points are the same cell on the same heading, the
   * result is the two stubs joined, with their shared cell once.
   *
   * The heuristic steers the search toward the target. An inconsistent
   * estimate can produce a path that costs more than the cheapest one,
   * because closed states are not reopened; see setBendLowerBound().
   *
   * @param objective The source and the target of the wire.
   * @param usePenalty Whether the search adds the static and wire proximity
   * penalties.
   * @param onlyStraight Whether the search forbids moves that end on a
   * diagonal heading.
   * @pre A corridor is attached. With @p usePenalty, a wire proximity is
   * attached too.
   * @return The path, or an empty path when no path exists, when the source,
   * the target or a search end lies outside the router grid, when a search
   * end lies outside the corridor, or when the found path crossed itself. An
   * end outside the grid or a search end outside the corridor ends the call
   * before the search runs. A rejected path counts in loopGuardRejections().
   * @throws std::logic_error If no corridor is attached, or if @p usePenalty
   * is set and no wire proximity is attached.
   * @throws std::invalid_argument If the heading of the source or of the
   * target is @c NUM_HEADINGS or more.
   */
  [[nodiscard]] Path route(const RoutingObjective& objective,
                           bool usePenalty = false, bool onlyStraight = false);

  /**
   * @brief Routes a wire as route() does, but crosses feedlines at right
   * angles only.
   *
   * The search obeys the crossing constraints, the exemption and the single
   * crossing feedline. Every move of the search starts on one heading, and
   * it may enter a constrained cell under one of two tests: a straight step
   * on that heading may enter the cell (crossingAllowedOrthogonal()), or the
   * move is a turn and the cell lies in the curve band, where
   * turnAllowedOrthogonal() admits the headings of the turn. A wire
   * therefore enters the zone of a feedline at a right angle, and a turn may
   * bring it to the right angle in the curve band. The search does not test
   * the source or the cells of the straight stubs, because the stubs are
   * fixed. The search steers by the octile distance plus the bend lower
   * bound, whatever heuristic() and setBendLowerBound() select.

   * The heading term can make the estimate inconsistent, so this search
   * can return a path that costs more than the cheapest one; see
   * setBendLowerBound().
   *
   * @param objective The source and the target of the wire.
   * @param usePenalty Whether the search adds the static and wire proximity
   * penalties.
   * @param onlyStraight Whether the search forbids moves that end on a
   * diagonal heading.
   * @pre A corridor is attached. With @p usePenalty, a wire proximity is
   * attached too.
   * @return The path, or an empty path when no path exists, when the source,
   * the target or a search end lies outside the router grid, when a search
   * end lies outside the corridor, or when the found path crossed itself. An
   * end outside the grid or a search end outside the corridor ends the call
   * before the search runs. A rejected path counts in loopGuardRejections().
   * When the two search ends are the same cell on the same heading, the path
   * is the two stubs joined, with their shared cell once.
   * @throws std::logic_error If no corridor is attached, or if @p usePenalty
   * is set and no wire proximity is attached.
   * @throws std::invalid_argument If the heading of the source or of the
   * target is @c NUM_HEADINGS or more.
   */
  [[nodiscard]] Path routeOrthogonal(const RoutingObjective& objective,
                                     bool usePenalty = false,
                                     bool onlyStraight = false);

  /**
   * @brief Counts the searches that rejected their path because it crossed
   * itself.
   * @return The number of rejected searches since the router was created.
   */
  [[nodiscard]] uint64_t loopGuardRejections() const {
    return loopGuardRejectionCount;
  }

  // --- Helpers for the consumers of a route ------------------------------

  /**
   * @brief Computes the point a search starts or ends at.
   *
   * A source moves forward along its heading by the start straight length. A
   * target moves back along its heading by the end straight length. The
   * result is not clamped to the grid; a point off the grid has a coordinate
   * at or above the width or the height. A coordinate that would fall below
   * zero or above the largest value of a coordinate takes that largest value.
   * A stub that leaves the grid therefore moves its point off the grid,
   * however long the stub is.
   *
   * @param point The source or the target.
   * @param isTarget Whether @p point is the target.
   * @return The moved point, with the three low bits of the heading of
   * @p point and primitive @c 0.
   */
  [[nodiscard]] PathPoint sanitize(PathPoint point, bool isTarget) const;

  /**
   * @brief Lists the cells of a straight stub.
   *
   * The stub of a source runs forward along its heading. The stub of a target
   * runs back against its heading. Every cell carries the straight primitive
   * of the heading. The cells are not clamped to the grid.
   *
   * @param point The source or the target.
   * @param isTarget Whether @p point is the target.
   * @param length The length of the stub, in cells.
   * @return The @p length + 1 cells of the stub, from @p point outward.
   */
  [[nodiscard]] Path straightStub(PathPoint point, bool isTarget,
                                  uint32_t length) const;

  /**
   * @brief Computes the widest obstacle-free strip along the segment between
   * two cells.
   *
   * The function grows the segment to either side, one cell of offset at a
   * time. A step of growth covers every cell whose center lies between the
   * previous edge of the strip and the new one and whose projection onto the
   * line of the segment falls on the segment. A side stops growing when a
   * covered cell is an obstacle or when an end of the new edge leaves the
   * grid. Each side grows on its own. The cells on the line of the segment
   * itself are not tested.
   *
   * @param from The first end of the segment.
   * @param to The second end of the segment.
   * @pre @p from and @p to lie in the router grid. The function moves an end
   * outside the grid to the nearest cell of the grid, so the result stays
   * defined.
   * @return The bounding box of the strip, clamped to the grid. The box is
   * the whole grid when no obstacles are attached, and the cell of the two
   * ends when they coincide.
   */
  [[nodiscard]] CellBox freeStripAlong(PathPoint from, PathPoint to) const;

private:
  /** @brief An entry of the open list: a state and its costs. */
  struct QueueEntry {
    /// The column of the state.
    uint16_t x = 0;
    /// The row of the state.
    uint16_t y = 0;
    /// The heading of the state.
    uint8_t heading = 0;
    /// The cost so far plus the heuristic, the priority in the open list.
    uint64_t f = 0;
    /// The cost so far.
    uint64_t g = 0;
  };

  /**
   * @brief A node of the swept-cell trie of one heading.
   *
   * The trie holds the cells that the primitives of the heading sweep,
   * merged by common prefix, in preorder with a subtree skip. An expansion
   * walks the shared cells once and drops every primitive behind a cell
   * outside the corridor in one step.
   */
  struct TrieNode {
    /// The offset of the cell from the cell of the state, as a row-major
    /// index difference.
    int32_t linear = 0;
    /// The offset of the cell from the cell of the state along the x axis.
    int8_t dx = 0;
    /// The offset of the cell from the cell of the state along the y axis.
    int8_t dy = 0;
    /// The moves that sweep the cell, bit @c i for move @c i of the heading.
    uint16_t primitives = 0;
    /// The move whose cells end at this node, or NO_PRIMITIVE.
    uint8_t completes = NO_PRIMITIVE;
    /// The depth of the node, @c 0 for a root.
    uint8_t depth = 0;
    /// The size of the subtree of the node, which a cell outside the corridor
    /// skips.
    uint16_t skip = 0;
  };

  /** @brief A move of one heading as the search tables hold it. */
  struct TriePrimitive {
    /// The cost of the move plus the bend penalty of its turn, in hundredths
    /// of a cell.
    uint32_t costBend = 0;
    /// The end of the move along the x axis, relative to its start.
    int16_t endDx = 0;
    /// The end of the move along the y axis, relative to its start.
    int16_t endDy = 0;
    /// The identifier of the move.
    uint16_t id = 0;
    /// The number of cells the move sweeps.
    uint16_t sweptCount = 0;
    /// The heading at the end of the move.
    uint8_t exit = 0;
    /// @c 1 when the swept cells include the start cell. The trie holds no
    /// start cell, so the expansion adds its penalty separately.
    uint8_t sweepsOrigin = 0;
    /// @c 1 when the swept cells end with the end cell. The penalty of a move
    /// is the sum over its swept cells plus the end cell, so the end cell
    /// then counts twice.
    uint8_t endExtra = 0;
  };
  /// The value of TrieNode::completes for a node that ends no move.
  static constexpr uint8_t NO_PRIMITIVE = 0xFF;
  /// The most moves per heading that the tables hold, one bit each.
  static constexpr uint32_t MAX_PRIMITIVES_PER_HEADING = 16;
  /// The most cells of one move, with its start and end cell, that the
  /// tables hold.
  static constexpr uint32_t MAX_TRIE_DEPTH = 60;

  /// The low bits of a distance-field entry that hold the distance. The high
  /// bits hold the stamp of the search that wrote the entry.
  static constexpr uint32_t FIELD_DISTANCE_BITS = 22;
  /// The mask of the distance in a distance-field entry, which is also the
  /// largest distance.
  static constexpr uint32_t FIELD_DISTANCE_MASK =
      (1U << FIELD_DISTANCE_BITS) - 1U;
  /// The number of buckets of the distance-field search.
  static constexpr uint32_t FIELD_BUCKETS = 1024;
  /// The rule bit of a cell on the far side of the single crossing feedline.
  static constexpr uint8_t SIDE_FAR = 0x80;
  /// The rule bit of a far-side cell that a route may enter on one heading.
  /// The bits SIDE_HEADING hold that heading.
  static constexpr uint8_t SIDE_STRAIGHT = 0x40;
  /// The rule bits of the heading of a SIDE_STRAIGHT cell.
  static constexpr uint8_t SIDE_HEADING = 0x07;
  /// The rule bits of the single-crossing overlay.
  static constexpr uint8_t SIDE_BITS = SIDE_FAR | SIDE_STRAIGHT | SIDE_HEADING;
  /// The rule bit of a cell that the crossing constraints constrain.
  static constexpr uint8_t CONSTRAINED = 0x08;
  /// The rule bit of a cell exempt from the crossing rules.
  static constexpr uint8_t EXEMPT = 0x10;
  /// The rule bits of a cell where a crossing rule can refuse a step. A cell
  /// without them passes the crossing tests of a straight step and of a turn.
  static constexpr uint8_t RULED = CONSTRAINED | SIDE_FAR;

  /**
   * @brief Builds the swept-cell tries and the move costs of every heading.
   *
   * The function builds the new tables aside and replaces the previous ones
   * only after the last allocation, so a failed call keeps the previous
   * tables.
   *
   * @param bendPenalty The cost of one eighth turn, in hundredths of a cell.
   * @throws std::invalid_argument If the primitives do not fit the tables:
   * when a heading has more than MAX_PRIMITIVES_PER_HEADING moves, when a
   * move covers more than MAX_TRIE_DEPTH cells with its start and end cell,
   * when a move reaches more than 127 cells from its start along an axis, or
   * when two moves of one heading sweep the same cells in the same order. No
   * radius from MIN_BEND_RADIUS to MAX_BEND_RADIUS does this. The checks
   * guard the layout of the tables if the radius limits change.
   * @throws std::bad_alloc If the memory runs out.
   */
  void buildTables(uint32_t bendPenalty);

  /**
   * @brief Packs the corridor mask and the static proximity into the
   * working grid. Does nothing without a corridor.
   */
  void rebuildPacked();

  /**
   * @brief Starts the distance field toward a target cell over the cells of
   * the corridor.
   *
   * The field holds the target cell alone. growDistanceField() computes the
   * other cells when a lookup needs them.
   *
   * @param tx The column of the target cell.
   * @param ty The row of the target cell.
   * @pre A corridor is attached, and the target cell lies in the router
   * grid and in the corridor.
   */
  void beginDistanceField(uint32_t tx, uint32_t ty);

  /**
   * @brief Grows the distance field until the distance of a cell is final.
   *
   * The growth stops when the field holds the final distance of the cell,
   * or when it has reached every cell that can reach the target.
   *
   * @param cell The row-major index of the cell.
   * @pre beginDistanceField() started the field of the current search.
   * @return The entry of the cell. It carries the current stamp when the
   * target can be reached from the cell, and an older stamp when not.
   */
  uint32_t growDistanceField(std::size_t cell);

  /** @brief Allocates the crossing rules of every cell, unless they exist. */
  void holdCrossingRules();

  /**
   * @brief Releases the crossing rules of every cell when no crossing
   * constraints, exemption or single crossing feedline are set.
   */
  void releaseUnusedCrossingRules();

  /**
   * @brief Marks the far side of the single crossing feedline for one route.
   * @param source The source of the route.
   * @param target The target of the route.
   */
  void beginSingleCrossingOverlay(const PathPoint& source,
                                  const PathPoint& target);

  /** @brief Clears the cells that the single-crossing overlay marked. */
  void endSingleCrossingOverlay();

  /**
   * @brief Tests whether the open cells of the corridor connect two cells.
   * @param source The cell the flood starts from.
   * @param target The cell the flood looks for.
   * @return @c true when a chain of neighbors in the corridor joins
   * @p source to @p target.
   */
  [[nodiscard]] bool reaches(const PathPoint& source, const PathPoint& target);

  /**
   * @brief Computes the index of a state in the scratch.
   * @param x The column of the state.
   * @param y The row of the state.
   * @param heading The heading of the state.
   * @return The index.
   */
  [[nodiscard]] uint32_t stateIndex(const uint32_t x, const uint32_t y,
                                    const Heading heading) const {
    return searchScratch->index(x, y, heading);
  }

  /**
   * @brief Computes the cell and the heading of a state.
   * @param index The index of the state.
   * @return The point of the state, with primitive @c 0.
   */
  [[nodiscard]] PathPoint unpackState(uint32_t index) const;

  /**
   * @brief Computes the state that a state was reached from.
   * @param index The index of the state.
   * @return The index of the parent state.
   */
  [[nodiscard]] uint32_t parentState(uint32_t index) const;

  /**
   * @brief Lists the cells of the path from the start state to the goal
   * state.
   * @param goalIndex The index of the goal state.
   * @param startIndex The index of the start state.
   * @return The cells from the start state on. The goal state is left out,
   * because it belongs to the target stub.
   */
  [[nodiscard]] Path reconstruct(uint32_t goalIndex, uint32_t startIndex) const;

  /**
   * @brief Joins the source stub, the searched path and the target stub.
   * @param searched The path the search found, as reconstruct() lists it.
   * It is empty when the search start is the search goal.
   * @param source The source of the wire.
   * @param target The target of the wire.
   * @return The whole path. The first searched move supplies the tag of the
   * source stub's last cell. Without a searched path, the two stubs are
   * joined with their shared cell once.
   */
  [[nodiscard]] Path assemble(const Path& searched, const PathPoint& source,
                              const PathPoint& target) const;

  /**
   * @brief Tests whether a point lies in the router grid.
   * @param point The point to test.
   * @return @c true when both coordinates are inside the grid.
   */
  [[nodiscard]] bool inGrid(const PathPoint& point) const {
    return point.x < gridWidth && point.y < gridHeight;
  }

  /**
   * @brief Runs the crossing test of the orthogonal search for a straight
   * step.
   * @param x The column of the cell.
   * @param y The row of the cell.
   * @param heading The heading of the step.
   * @return @c true when the step may enter the cell.
   */
  [[nodiscard]] bool canCrossOrthogonal(uint32_t x, uint32_t y,
                                        Heading heading) const;

  /**
   * @brief Runs the curve-band test of the orthogonal search for a turn.
   *
   * @param x The column of the cell.
   * @param y The row of the cell.
   * @param entry The heading the turn starts on.
   * @param exit The heading the turn ends on.
   * @return @c true when the turn may touch the cell.
   */
  [[nodiscard]] bool canTurnOrthogonal(uint32_t x, uint32_t y, Heading entry,
                                       Heading exit) const;

  /**
   * @brief Runs a search and rejects a path that crosses itself.
   * @tparam Search A callable that returns a Path.
   * @param search The search to run.
   * @return The path, or an empty path when it crosses itself.
   */
  template <typename Search> Path guarded(const Search& search);

  /**
   * @brief Runs the search of route().
   * @tparam PACKED Whether the search reads the packed working grid.
   * @tparam USE_PENALTY Whether the search adds the proximity penalties.
   * @param objective The moved source and target the search runs between.
   * @param source The source of the wire, for its stub.
   * @param target The target of the wire, for its stub.
   * @param onlyStraight Whether the search forbids diagonal exit headings.
   * @return The path, or an empty path when no path exists.
   */
  template <bool PACKED, bool USE_PENALTY>
  Path searchFree(const RoutingObjective& objective, const PathPoint& source,
                  const PathPoint& target, bool onlyStraight);

  /**
   * @brief Pushes the successors of a state of the search of route().
   * @tparam PACKED Whether the search reads the packed working grid.
   * @tparam USE_PENALTY Whether the search adds the proximity penalties.
   * @param current The state to expand.
   * @param objective The moved source and target the search runs between.
   * @param onlyStraight Whether the search forbids diagonal exit headings.
   * @param blockMap The packed working grid, or empty when the search reads
   * the corridor mask instead.
   * @param penaltyMap The packed working grid or the static proximity.
   * @param blockMask The bit of @p blockMap that marks a cell outside the
   * corridor.
   * @param penaltyMask The mask of the penalty bits in @p penaltyMap.
   * @param wireMap The wire proximity, or empty.
   * @param useField Whether the heuristic reads the distance field.
   */
  template <bool PACKED, bool USE_PENALTY>
  void expandFree(const QueueEntry& current, const RoutingObjective& objective,
                  bool onlyStraight, std::span<const uint8_t> blockMap,
                  std::span<const uint8_t> penaltyMap, uint8_t blockMask,
                  uint8_t penaltyMask, std::span<const uint16_t> wireMap,
                  bool useField);

  /**
   * @brief Runs the search of routeOrthogonal().
   * @tparam USE_PENALTY Whether the search adds the proximity penalties.
   * @param objective The moved source and target the search runs between.
   * @param source The source of the wire, for its stub.
   * @param target The target of the wire, for its stub.
   * @param onlyStraight Whether the search forbids diagonal exit headings.
   * @return The path, or an empty path when no path exists.
   */
  template <bool USE_PENALTY>
  Path searchOrthogonal(const RoutingObjective& objective,
                        const PathPoint& source, const PathPoint& target,
                        bool onlyStraight);

  /**
   * @brief Pushes the successors of a state of the search of
   * routeOrthogonal().
   * @tparam USE_PENALTY Whether the search adds the proximity penalties.
   * @param current The state to expand.
   * @param objective The moved source and target the search runs between.
   * @param onlyStraight Whether the search forbids diagonal exit headings.
   */
  template <bool USE_PENALTY>
  void expandOrthogonal(const QueueEntry& current,
                        const RoutingObjective& objective, bool onlyStraight);

  /// The move primitives, shared with other routers.
  std::shared_ptr<const MovePrimitives> movePrimitives;
  /// The search records of this thread, owned by the caller.
  SearchScratch* searchScratch;
  /// The search parameters.
  SearchParams searchParams;
  /// The number of cells along the x axis.
  uint32_t gridWidth;
  /// The number of cells along the y axis.
  uint32_t gridHeight;
  /// The estimate that route() steers by.
  Heuristic activeHeuristic = Heuristic::DistanceField;
  /// Whether route() adds the bend lower bound.
  bool bendLowerBound = true;
  /// Per heading, what a state facing it still owes in turning, in the cost
  /// units of the search. Filled once per search of route(); all zeroes when
  /// the bend lower bound is off, so the expansion adds it unconditionally.
  std::array<uint32_t, 8> bendBoundByHeading{};

  /// The attached obstacles, or null.
  const grid::BitGrid* obstacleMask = nullptr;
  /// The attached corridor mask, or null.
  const grid::BitGrid* corridorMask = nullptr;
  /// The static proximity penalty of every cell, from 0 to 127.
  std::vector<uint8_t> staticPenalties;
  /// The attached wire proximity, or null.
  const std::vector<uint16_t>* wireProximity = nullptr;
  /// The working grid: per cell, the corridor mask in the high bit and the
  /// static proximity in the low seven bits.
  std::vector<uint8_t> packedGrid;
  /// Whether the working grid matches the corridor mask and the static
  /// proximity.
  bool packedValid = false;
  /// Whether attachCorridor() attached the corridor, so that a change of the
  /// static proximity packs the working grid again.
  bool keepPacked = false;

  /// The crossing constraints of the orthogonal search.
  CrossingConstraints constraints;
  /// Per cell, the crossing rules of the orthogonal search in one byte:
  /// CONSTRAINED when the crossing constraints constrain the cell, EXEMPT
  /// when the cell is exempt, and during a search the single-crossing
  /// overlay in SIDE_BITS. The overlay bits are 0 for no rule, SIDE_FAR alone
  /// for a blocked cell, or SIDE_FAR and SIDE_STRAIGHT with the one heading
  /// a route may enter on. The search reads one byte to learn whether any
  /// rule applies to a cell. Empty while no crossing constraints, exemption
  /// or single crossing feedline are set.
  std::vector<uint8_t> crossingRules;
  /// The exempt cells, so that the exemption clears without a pass over the
  /// grid.
  std::vector<uint32_t> exemptCells;
  /// The cells the overlay marked, so that it clears without a pass over the
  /// grid.
  std::vector<uint32_t> crossingSideCells;
  /// The feedline that an orthogonal route may cross once, or null.
  const Path* singleCrossing = nullptr;
  /// The reach of a straight zone of the single crossing feedline, in cells.
  int singleCrossingStraightRadius = 0;
  /// The reach of a curve zone and of the head zone of the single crossing
  /// feedline, in cells.
  int singleCrossingCurveRadius = 1;

  /// Whether routeOrthogonal() runs the reach check (setReachCheck()).
  bool reachCheck = false;
  /// The cells the flood of reaches() has visited, one bit each. Between
  /// floods every bit is clear.
  std::vector<uint64_t> reachMarks;
  /// The cells the flood of reaches() has visited, in the order of its visits.
  std::vector<uint32_t> reachQueue;

  /// Per heading, the swept-cell trie in preorder.
  std::array<std::vector<TrieNode>, NUM_HEADINGS> trie;
  /// Per heading, the moves of the trie, in the order of the primitives.
  std::array<std::vector<TriePrimitive>, NUM_HEADINGS> triePrimitives;
  /// Per heading, how far a move reaches toward negative x, in cells.
  std::array<uint32_t, NUM_HEADINGS> marginNegativeX{};
  /// Per heading, how far a move reaches toward positive x, in cells.
  std::array<uint32_t, NUM_HEADINGS> marginPositiveX{};
  /// Per heading, how far a move reaches toward negative y, in cells.
  std::array<uint32_t, NUM_HEADINGS> marginNegativeY{};
  /// Per heading, how far a move reaches toward positive y, in cells.
  std::array<uint32_t, NUM_HEADINGS> marginPositiveY{};

  /// The distance field: per cell, a stamp and a distance.
  std::vector<uint32_t> distanceField;
  /// The stamp of the current distance field.
  uint32_t fieldStamp = 0;
  /// The buckets of the distance-field search, by distance modulo
  /// FIELD_BUCKETS.
  std::array<std::vector<uint32_t>, FIELD_BUCKETS> fieldBuckets;
  /// The number of entries in the buckets, stale entries included. The
  /// growth of the field has ended when it is @c 0.
  std::size_t fieldPending = 0;
  /// The distance whose bucket the growth of the field drains next.
  uint32_t fieldScan = 0;
  /// The bound of the final distances. The growth of the field can no
  /// longer lower an entry with the current stamp and a distance at or below
  /// it.
  uint32_t fieldSettled = 0;

  /// Costs too large for the eight-byte state record, keyed by state index.
  std::unordered_map<uint32_t, uint64_t> wideCosts;

  [[nodiscard]] uint64_t pathCost(uint32_t index,
                                  const SearchNode& node) const {
    return node.g == SearchNode::UNSEEN ? wideCosts.at(index) : node.g;
  }

  void setPathCost(uint32_t index, SearchNode& node, uint64_t cost) {
    if (cost < SearchNode::UNSEEN) {
      node.g = static_cast<uint32_t>(cost);
    } else {
      wideCosts[index] = cost;
      node.g = SearchNode::UNSEEN;
    }
  }

  /// The open list of the search.
  BucketQueue<QueueEntry> open;
  /// The scratch of the self-intersection test.
  PathLoopScratch loopScratch;
  /// The number of searches that rejected their path because it crossed
  /// itself.
  uint64_t loopGuardRejectionCount = 0;
};

} // namespace mqt::scpd::routing
