# Copyright (c) 2026 Chair for Design Automation, TUM
# Copyright (c) 2026 Munich Quantum Software Company GmbH
# All rights reserved.
#
# SPDX-License-Identifier: MIT
#
# Licensed under the MIT License

"""The planning steps on the benchmark chips of planar-superconducting-pd.

Each chip is planned once, with its configuration in the data repository, and the plan is checked
against what the later stages rely on: every inner port is reached, every ring port has a launcher,
every connection has a corridor, a crossing slot carries one wire, two wires cross at least one
crossing pitch apart, and no two wires meet inside a partition. The detail routing is checked for
what its wires promise: every connection has a path of neighboring cells from its feed to its
target, and no wire comes within the clearance of another. The final routing is checked the same
way on its router grid, against the wire spacing itself. The tests run when
``MQT_SCPD_BENCHMARKS`` names a clone of the data repository.
"""

from __future__ import annotations

import math
import os
import platform
import sys
from itertools import pairwise
from pathlib import Path
from typing import TYPE_CHECKING, TypeVar

import numpy as np
import pytest

from mqt.scpd import pyscpd
from mqt.scpd.artifacts import read_artifact
from mqt.scpd.chip import decode_chip, role_name
from mqt.scpd.export import HAS_KLAYOUT
from mqt.scpd.flatbuffers.artifacts.Assignment import AssignmentT
from mqt.scpd.flatbuffers.artifacts.CapacityPlan import CapacityPlanT
from mqt.scpd.flatbuffers.artifacts.CorridorRouting import CorridorRoutingT
from mqt.scpd.flatbuffers.artifacts.DetailRouting import DetailRoutingT
from mqt.scpd.flatbuffers.artifacts.FinalRouting import FinalRoutingT
from mqt.scpd.flatbuffers.artifacts.GlobalRouting import GlobalRoutingT
from mqt.scpd.flatbuffers.design.AssignedRole import AssignedRole
from mqt.scpd.planning import PLANNING_STAGES, planning_geometry
from mqt.scpd.plot import layout_svg
from mqt.scpd.run import BlockReporter, RunDirectory
from mqt.scpd.solvers import register
from mqt.scpd.steps import STEPS

if TYPE_CHECKING:
    from collections.abc import Generator, Iterable, Sequence

    from mqt.scpd.console import Figure
    from mqt.scpd.flatbuffers.design.Chip import ChipT

DATA = Path(os.environ["MQT_SCPD_BENCHMARKS"]) if "MQT_SCPD_BENCHMARKS" in os.environ else None
# Both models of each chip fit within Gurobi's bundled limit of 2,000 variables and constraints.
GUROBI_CHIPS = ("4q", "9q", "17q", "21q", "33q", "45q")
CHIPS = sorted(path.parent.name for path in DATA.glob("inputs/*/config.toml")) if DATA else []

pytestmark = pytest.mark.skipif(DATA is None, reason="MQT_SCPD_BENCHMARKS names no clone of the benchmark data")

#: The objective of the assignment on the chips that are small enough to know it by heart.
OBJECTIVES = {"4q": 5.02, "9q": 15.27}

#: The largest SVG for stages up through Detail.
SVG_LIMIT = 10_000_000
#: The Final refinement adds bends, which the SVG draws on four wire layers.
FINAL_SVG_LIMIT = 16_000_000

Point = tuple[float, float]

T = TypeVar("T")


def entries(items: Sequence[T | None] | None) -> list[T]:
    """The entries of a schema list that are there.

    The generated object model types every list as optional, and every entry with it.

    Returns:
        The entries, without the absent ones.
    """
    return [item for item in items or [] if item is not None]


def indices(values: Iterable[int] | None) -> list[int]:
    """The entries of a schema vector of indices, as integers.

    The generated object model reads a vector of numbers into a NumPy array when NumPy is
    importable, and into a list otherwise. A NumPy array has no single truth value, so the vector is
    read into a list, never tested for truth.

    Returns:
        The indices, or none when the vector is absent.
    """
    return [] if values is None else [int(value) for value in values]


class Fails:
    """A stage block that keeps the fails each stage reports."""

    def __init__(self) -> None:
        """Start with no stage reported."""
        self.counts: list[int | None] = []

    @staticmethod
    def line(level: int, text: str) -> None:
        """Drop a line."""
        del level, text

    @staticmethod
    def entry(level: int, label: str, figures: Sequence[Figure]) -> None:
        """Drop an entry."""
        del level, label, figures

    def result(self, figures: Sequence[Figure], fails: int | None = None) -> None:
        """Keep the fails of the stage."""
        del figures
        self.counts.append(fails)

    @staticmethod
    def progress(task: str, detail: str, done: int, total: int) -> None:
        """Drop the progress."""
        del task, detail, done, total


def side(p: Point, q: Point, r: Point) -> int:
    """Which side of the line through ``p`` and ``q`` the point ``r`` lies on.

    The points are layout units in the tens of thousands, so three points on one line come out near
    zero rather than at it, and the sign is taken against the lengths of the two segments.

    Returns:
        1, -1, or 0 for a point on the line.
    """
    cross = (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    scale = math.dist(p, q) * math.dist(p, r)
    if abs(cross) <= 1e-9 * scale:
        return 0
    return 1 if cross > 0 else -1


def crosses(a: Point, b: Point, c: Point, d: Point) -> bool:
    """Whether two chords cross each other properly.

    Returns:
        True when each chord has the ends of the other on both of its sides.
    """
    return side(a, b, c) * side(a, b, d) < 0 and side(c, d, a) * side(c, d, b) < 0


def overlaps(a: Point, b: Point, c: Point, d: Point) -> bool:
    """Whether two chords run along each other over a length.

    Returns:
        True when they lie on one line and share more than a thousandth of a cell.
    """
    if side(a, b, c) != 0 or side(a, b, d) != 0:
        return False
    axis = 1 if abs(b[0] - a[0]) < abs(b[1] - a[1]) else 0
    first = sorted((a[axis], b[axis]))
    second = sorted((c[axis], d[axis]))
    return min(first[1], second[1]) - max(first[0], second[0]) > 1e-3


def between(a: Point, b: Point, c: Point) -> bool:
    """Whether the point ``c`` lies between the ends of the chord from ``a`` to ``b`` on its line.

    Returns:
        True when it does.
    """
    slack = 1e-9 * math.dist(a, b)
    return (
        min(a[0], b[0]) - slack <= c[0] <= max(a[0], b[0]) + slack
        and min(a[1], b[1]) - slack <= c[1] <= max(a[1], b[1]) + slack
    )


def same(a: Point, b: Point) -> bool:
    """Whether two points are one place, up to the error of the round trip through layout units.

    Returns:
        True when both coordinates agree to a millionth.
    """
    return abs(a[0] - b[0]) < 1e-6 and abs(a[1] - b[1]) < 1e-6


def chords(routing: CorridorRoutingT) -> list[tuple[int, int, Point, Point]]:
    """Every chord of every corridor: the wire, its partition and its ends.

    Returns:
        The chords.
    """
    drawn = []
    for wire, corridor in enumerate(entries(routing.corridors)):
        partitions = indices(corridor.partitions)
        if not partitions or corridor.source is None or corridor.target is None:
            continue
        places = [
            (corridor.source.x, corridor.source.y),
            *((crossing.x, crossing.y) for crossing in entries(corridor.crossings)),
            (corridor.target.x, corridor.target.y),
        ]
        drawn.extend((wire, partition, places[index], places[index + 1]) for index, partition in enumerate(partitions))
    return drawn


def check_the_assignment(chip: ChipT, assignment: AssignmentT, launcher_target: int, terminations: int) -> None:
    """Every ring port has a launcher, no two conventional ports share one, and the chains add up.

    A resonator of the assignment is a resonator port of the chip, or a ring port where the wire of
    an inner resonator surfaces; its connection says which.
    """
    ports = entries(chip.ports)
    ring = [entry.index for entry in entries(assignment.ring)]
    connections = entries(assignment.connections)
    assert len(connections) == len(ring)
    resonators = {
        node for node, connection in enumerate(connections) if connection.sourceRole == AssignedRole.ResonatorSource
    }
    assert all(role_name(ports[ring[node]].role) in {"resonator", "bridge_pair"} for node in resonators)
    used = [
        connection.source.index
        for node, connection in enumerate(connections)
        if node not in resonators and connection.source is not None
    ]
    assert len(used) == len(ring) - len(resonators)
    assert len(set(used)) == len(used), "two conventional ports share a launcher"
    feeds = [(feed.x, feed.y) for feed in entries(assignment.feeds)]
    assert len(set(feeds)) == len(feeds), "two ring nodes share a feed point"

    chained: list[int] = []
    ends = {"launcher": 0, "termination": 0}
    for chain in entries(assignment.chains):
        chained.extend(indices(chain.nodes))
        for end in (chain.start, chain.end):
            ends["launcher" if end is not None else "termination"] += 1
    assert sorted(chained) == sorted(resonators), "a resonator is in no chain or in two"
    assert ends == {"launcher": launcher_target, "termination": terminations}


def check_the_pitch(routing: CorridorRoutingT, pitch: float) -> None:
    """Two wires cross at least one crossing pitch apart, on one border or on two.

    One wire may cross closer to itself, as it does where it passes a corner from one partition into
    the next. The crossings are binned into squares one pitch wide, so that each one is compared only
    with the crossings of its own square and the eight around it.
    """
    squares: dict[tuple[int, int], list[tuple[int, Point]]] = {}
    for wire, corridor in enumerate(entries(routing.corridors)):
        for crossing in entries(corridor.crossings):
            square = (math.floor(crossing.x / pitch), math.floor(crossing.y / pitch))
            squares.setdefault(square, []).append((wire, (crossing.x, crossing.y)))
    for (column, row), crossings in squares.items():
        for wire, (x, y) in crossings:
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for other, (other_x, other_y) in squares.get((column + dx, row + dy), []):
                        assert other == wire or math.hypot(x - other_x, y - other_y) >= pitch, (
                            f"wires {wire} and {other} cross closer than the crossing pitch"
                        )


def check_the_corridors(routing: CorridorRoutingT, plan: CapacityPlanT, assignment: AssignmentT, pitch: float) -> None:
    """Every connection has a corridor, a slot carries one wire, and no two wires meet in a partition.

    Two wires also cross at least one crossing pitch apart.
    """
    corridors = entries(routing.corridors)
    assert len(corridors) == len(entries(assignment.connections))
    assert all(indices(corridor.partitions) for corridor in corridors), "a connection has no corridor"

    taken = [(crossing.x, crossing.y) for corridor in corridors for crossing in entries(corridor.crossings)]
    assert len(set(taken)) == len(taken), "two wires cross at one slot"

    borders = entries(plan.borders)
    offered = [0] * len(borders)
    positions: dict[tuple[int, int], set[Point]] = {}
    for slots in entries(routing.slots):
        assert 0 <= slots.border < len(borders)
        border = borders[slots.border]
        points = entries(slots.positions)
        offered[slots.border] += len(points)
        pair = (min(border.first, border.second), max(border.first, border.second))
        positions.setdefault(pair, set()).update((point.x, point.y) for point in points)
    assert offered == [border.budget for border in borders], "a budget differs from the slots of its border"

    for corridor in corridors:
        partitions = indices(corridor.partitions)
        crossings = entries(corridor.crossings)
        assert len(crossings) + 1 == len(partitions)
        for index, crossing in enumerate(crossings):
            first, second = partitions[index : index + 2]
            pair = (min(first, second), max(first, second))
            assert (crossing.x, crossing.y) in positions.get(pair, ()), "a wire crosses outside a slot of its border"

    launchers = [(slot.position.x, slot.position.y) for slot in entries(plan.launchers)]
    low_x, high_x = min(x for x, _ in launchers), max(x for x, _ in launchers)
    low_y, high_y = min(y for _, y in launchers), max(y for _, y in launchers)
    assert all(low_x < x < high_x and low_y < y < high_y for x, y in taken), "a wire crosses outside the ring"

    check_the_pitch(routing, pitch)

    # A chord that runs over the end of another one, or shares an end with it, meets it although the two
    # never cross: every end is a feed point, a port cell or a crossing slot, which one wire passes.
    by_partition: dict[int, list[tuple[int, Point, Point]]] = {}
    for wire, partition, start, end in chords(routing):
        for other, theirs_start, theirs_end in by_partition.get(partition, []):
            if other == wire:
                continue
            assert not crosses(start, end, theirs_start, theirs_end), f"wires {wire} and {other} cross"
            assert not overlaps(start, end, theirs_start, theirs_end), f"wires {wire} and {other} overlap"
            for chord, ends in (
                ((start, end), (theirs_start, theirs_end)),
                ((theirs_start, theirs_end), (start, end)),
            ):
                for point in ends:
                    on = side(chord[0], chord[1], point) == 0 and between(chord[0], chord[1], point)
                    at_end = same(point, chord[0]) or same(point, chord[1])
                    assert not (on and not at_end), f"wire {wire} or {other} runs over the end of the other"
                    assert not at_end, f"wires {wire} and {other} share an end"
        by_partition.setdefault(partition, []).append((wire, start, end))


def check_the_detail(
    routing: DetailRoutingT,
    corridor: CorridorRoutingT,
    assignment: AssignmentT,
    inner: GlobalRoutingT,
    wire_spacing: float,
) -> None:
    """Every wire runs over neighboring cells from its feed to its target, apart from every other.

    The clearance is checked here and not taken from the fails of the stage: no cell of one wire
    lies within the clearance of a cell of another wire, the inner circuit included.
    """
    grid = routing.grid
    assert grid is not None
    assert grid.origin is not None
    wires = entries(routing.wires)
    inner_wires = entries(routing.inner)
    assert len(wires) == len(entries(assignment.connections))
    assert len(inner_wires) == len(entries(inner.connections))
    paths = [[(int(cell.x), int(cell.y)) for cell in entries(wire.path)] for wire in [*wires, *inner_wires]]
    assert all(paths), "a connection has no path"
    for path in paths:
        assert all(max(abs(x - u), abs(y - v)) == 1 for (x, y), (u, v) in pairwise(path)), "a path skips a cell"

    def center(cell: tuple[int, int]) -> Point:
        return (grid.origin.x + cell[0] * grid.cellWidth, grid.origin.y + cell[1] * grid.cellHeight)

    for path, route in zip(paths, entries(corridor.corridors), strict=False):
        assert route.source is not None
        assert route.target is not None
        assert same(center(path[0]), (route.source.x, route.source.y)), "a wire does not start at its feed"
        assert same(center(path[-1]), (route.target.x, route.target.y)), "a wire does not end at its target"

    owner = np.full((int(grid.height), int(grid.width)), -1, dtype=np.int32)
    for index, path in enumerate(paths):
        for x, y in path:
            assert owner[y, x] == -1, "two wires share a cell"
            owner[y, x] = index
    ratio = wire_spacing / min(grid.cellWidth, grid.cellHeight)
    reach = math.ceil(ratio - ratio * 1e-12) - 1
    assert reach > 0
    height, width = owner.shape
    for dy in range(reach + 1):
        for dx in range(-reach, reach + 1):
            if (dy == 0 and dx <= 0) or dx * dx + dy * dy > reach * reach:
                continue
            here = owner[: height - dy, max(0, -dx) : width - max(0, dx)]
            there = owner[dy:, max(0, dx) : width + min(0, dx)]
            close = (here >= 0) & (there >= 0) & (here != there)
            assert not close.any(), f"two wires lie {dx}, {dy} cells apart; the clearance is {reach} cells"


def check_the_final(
    chip: ChipT,
    routing: FinalRoutingT,
    assignment: AssignmentT,
    inner: GlobalRoutingT,
    wire_spacing: float,
    longest: float,
) -> None:
    """The wires before the feedlines keep the spacing, and every feedline edge has a way.

    The spacing is checked here and not taken from the fails of the stage: no cell of one wire lies
    within ``wire_spacing`` of a cell of another wire, measured in cells of the smaller cell side.
    Two wires meet where an end of one lies within the clearance of an end of the other, and the
    rule does not bind within one and a half clearances of such ends. The feedline insertion cuts
    every resonator back to its coupler, and the lead of a coupler may come near another wire until
    the feedline-constrained routing draws the wires again, so the spacing is checked on the
    snapshot of the pre-feedline refinement. There every wire of the ring still starts at its feed.
    At the end, a resonator starts at the port of its coupler, and every feedline edge runs over
    neighboring cells. The way of a resonator that ends at its qubit is at most ``longest``, the
    target length and the tolerance. A resonator that ends at a bridge has no such bound: the wire
    beyond the bridge carries its length. No feedline edge runs over a cell of a resonator with a
    coupler or a cell next to one.
    """
    grid = routing.grid
    assert grid is not None
    assert grid.origin is not None
    wires = entries(routing.wires)
    inner_wires = entries(routing.inner)
    assert len(wires) == len(entries(assignment.connections))
    assert len(inner_wires) == len(entries(inner.connections))
    phases = entries(routing.phases)
    assert [phase.name for phase in phases] == [
        "pre-feedline-routing",
        "pre-feedline-refinement",
        "feedline-insertion",
        "feedline-constrained-routing",
    ]
    refined = phases[1]
    paths = [
        np.array([(int(cell.x), int(cell.y)) for cell in entries(wire.path)])
        for wire in [*entries(refined.wires), *entries(refined.inner)]
    ]
    assert all(len(path) for path in paths), "a wire has no way"
    for path in paths:
        assert (np.abs(np.diff(path, axis=0)) <= 1).all(), "a way skips a cell"

    cell = min(float(grid.cellWidth), float(grid.cellHeight))

    def layout(x: int, y: int) -> tuple[float, float]:
        return float(grid.origin.x) + x * float(grid.cellWidth), float(grid.origin.y) + y * float(grid.cellHeight)

    for path, feed in zip(paths, entries(assignment.feeds), strict=False):
        assert math.dist(layout(*path[0]), (feed.x, feed.y)) <= cell, "a wire does not start at its feed"

    feedlines = entries(routing.feedlines)
    assert feedlines, "no feedline edge"
    assert len(entries(routing.feedlineEdges)) == len(feedlines)
    for edge in feedlines:
        path = np.array([(int(point.x), int(point.y)) for point in entries(edge.path)])
        assert len(path), "a feedline edge has no way"
        assert (np.abs(np.diff(path, axis=0)) <= 1).all(), "a feedline edge skips a cell"
    resonators = {
        index
        for index, connection in enumerate(entries(assignment.connections))
        if connection.targetRole == AssignedRole.ResonatorTarget
    }
    couplers = {coupler.connection.index: coupler for coupler in entries(routing.couplers)}
    assert set(couplers) == resonators, "a resonator has no coupler"
    for slot, coupler in couplers.items():
        start = entries(wires[slot].path)[0]
        port = (coupler.port.center.x, coupler.port.center.y)
        assert math.dist(layout(start.x, start.y), port) <= cell, "a resonator does not start at its coupler"
        target = entries(assignment.connections)[slot].target
        assert target is not None
        if role_name(entries(chip.ports)[target.index].role) == "resonator":
            assert wires[slot].length <= longest, "a coupler leaves its resonator too long"
    copper = np.zeros((int(grid.height), int(grid.width)), dtype=bool)
    for slot in couplers:
        for point in entries(wires[slot].path):
            copper[max(int(point.y) - 1, 0) : int(point.y) + 2, max(int(point.x) - 1, 0) : int(point.x) + 2] = True
    for edge in feedlines:
        assert not any(copper[point.y, point.x] for point in entries(edge.path)), (
            "a feedline edge runs over or next to a resonator"
        )

    spacing = wire_spacing / cell
    clearance = math.ceil(spacing - spacing * 1e-12)
    owner = np.full((int(grid.height), int(grid.width)), -1, dtype=np.int32)
    shared: dict[tuple[int, int], set[int]] = {}
    for index, path in enumerate(paths):
        xs, ys = path.T
        previous = owner[ys, xs]
        for at in np.flatnonzero(previous != -1):
            key = (int(xs[at]), int(ys[at]))
            shared.setdefault(key, {int(previous[at])}).add(index)
        owner[ys, xs] = index
    for x, y in shared:
        owner[y, x] = -2
    cells = np.concatenate(paths)
    keys = np.concatenate([np.full(len(path), index, dtype=np.int32) for index, path in enumerate(paths)])
    height, width = owner.shape
    reach = math.floor(spacing)
    for dy in range(reach + 1):
        for dx in range(-reach, reach + 1):
            if (dy == 0 and dx < 0) or dx * dx + dy * dy > spacing * spacing:
                continue
            xs, ys = cells[:, 0] + dx, cells[:, 1] + dy
            inside = (xs >= 0) & (ys >= 0) & (xs < width) & (ys < height)
            near = np.full(len(cells), -1, dtype=np.int32)
            near[inside] = owner[ys[inside], xs[inside]]
            for at in np.flatnonzero((near != -1) & (near != keys)):
                others = shared[int(xs[at]), int(ys[at])] if near[at] == -2 else (int(near[at]),)
                for other in others:
                    if other == keys[at]:
                        continue
                    one, two = paths[keys[at]], paths[other]
                    middle = (cells[at][0] + dx / 2, cells[at][1] + dy / 2)
                    ends = [
                        (a, b)
                        for a in (one[0], one[-1])
                        for b in (two[0], two[-1])
                        if math.dist(tuple(a), tuple(b)) <= clearance
                    ]
                    met = any(
                        min(math.dist(middle, tuple(a)), math.dist(middle, tuple(b))) <= 1.5 * clearance
                        for a, b in ends
                    )
                    assert met, f"wires {keys[at]} and {other} lie {dx}, {dy} cells apart; the spacing is {spacing:.2f}"


@pytest.fixture
def benchmark_solver(request: pytest.FixtureRequest, monkeypatch: pytest.MonkeyPatch) -> Generator[None]:
    """Select the solver for this benchmark case."""
    backend = request.param
    if backend == "gurobi":
        if sys.platform == "win32" and platform.machine() == "ARM64":
            pytest.skip("Gurobi has no Windows ARM64 wheel")
        register()
    monkeypatch.setenv("SCPD_SOLVER", backend)
    yield
    if backend == "gurobi":
        pyscpd.set_solver(None)


@pytest.mark.usefixtures("benchmark_solver")
@pytest.mark.parametrize(
    ("chip", "benchmark_solver"),
    [(chip, "highs") for chip in CHIPS] + [(chip, "gurobi") for chip in CHIPS if chip in GUROBI_CHIPS],
    indirect=["benchmark_solver"],
)
def test_a_chip_plans_into_a_plan_the_later_stages_can_follow(chip: str, tmp_path: Path) -> None:
    """Every step runs without a fail, and the plan keeps the rules the later stages rely on."""
    assert DATA is not None
    directory = RunDirectory(tmp_path / chip)
    config = directory.prepare(DATA / "inputs" / chip / "config.toml")
    chip_bytes = directory.classified_chip(config)
    fails = Fails()
    for step in STEPS:
        directory.run_stage(step, config, chip_bytes, BlockReporter(fails))
    assert fails.counts == [None, 0, 0, 0, 0, 0]

    model = decode_chip(chip_bytes)
    plan = read_artifact(directory.artifact("capacity").read_bytes()).output
    assignment = read_artifact(directory.artifact("assign").read_bytes()).output
    routing = read_artifact(directory.artifact("corridor").read_bytes()).output
    detail = read_artifact(directory.artifact("detail").read_bytes()).output
    final = read_artifact(directory.artifact("final").read_bytes()).output
    inner = read_artifact(directory.artifact("global").read_bytes()).output
    assert isinstance(plan, CapacityPlanT)
    assert isinstance(assignment, AssignmentT)
    assert isinstance(routing, CorridorRoutingT)
    assert isinstance(detail, DetailRoutingT)
    assert isinstance(final, FinalRoutingT)
    assert isinstance(inner, GlobalRoutingT)
    assert config.stages is not None
    assert config.stages.assignment is not None
    assert config.rules is not None
    assert config.stages.capacity is not None
    check_the_assignment(model, assignment, config.stages.assignment.launcherTarget, config.rules.feedlineTerminations)
    check_the_corridors(routing, plan, assignment, config.stages.capacity.crossingPitch)
    check_the_detail(detail, routing, assignment, inner, config.rules.minWireSpacing)
    check_the_final(
        model,
        final,
        assignment,
        inner,
        config.rules.minWireSpacing,
        config.rules.targetResonatorLength + config.rules.resonatorLengthTolerance,
    )
    if chip in OBJECTIVES:
        assert assignment.objective == pytest.approx(OBJECTIVES[chip], abs=1e-9)

    capacity = directory.artifact("capacity").read_bytes()
    assigned = directory.artifact("assign").read_bytes()
    solved = directory.artifact("global").read_bytes()
    for stage in PLANNING_STAGES:
        geometry = planning_geometry(
            directory.artifact(stage).read_bytes(),
            model,
            stage,
            capacity,
            solved,
            assignment=assigned,
            clearance=config.rules.minWireSpacing,
        )
        assert not geometry.is_empty(), stage
        if stage == "corridor":
            assert geometry.feedlines, stage
        svg_limit = FINAL_SVG_LIMIT if stage == "final" else SVG_LIMIT
        assert len(layout_svg(model, stage=stage, planning=geometry).encode("utf-8")) < svg_limit, stage
        if HAS_KLAYOUT:
            from mqt.scpd.export import write_layout  # ruff: ignore[import-outside-top-level]  # needs the optional dependency

            summary = write_layout(model, tmp_path / f"{chip}-{stage}.gds", planning=geometry)
            assert summary.path.stat().st_size > 0
