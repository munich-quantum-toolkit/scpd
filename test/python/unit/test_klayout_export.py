# Copyright (c) 2026 Chair for Design Automation, TUM
# Copyright (c) 2026 Munich Quantum Software Company GmbH
# All rights reserved.
#
# SPDX-License-Identifier: MIT
#
# Licensed under the MIT License

"""Tests of the KLayout adapter. They skip where the optional KLayout dependency is absent."""

from __future__ import annotations

from pathlib import Path

import pytest

from mqt.scpd.chip import decode_chip, load_chip
from mqt.scpd.config import load_config
from mqt.scpd.export import HAS_KLAYOUT
from mqt.scpd.flatbuffers.design.Chip import ChipT
from mqt.scpd.flatbuffers.design.UnassignedRole import UnassignedRole
from mqt.scpd.planning import CorridorPath, Feedline, PlanningGeometry

pytestmark = pytest.mark.skipif(not HAS_KLAYOUT, reason="the export needs KLayout")

if HAS_KLAYOUT:
    import klayout.db as kdb

    from mqt.scpd.export import OBSTACLE_LAYER, PLANNING_LAYERS, PORT_LAYER, ExportError, write_layout

FIXTURE = Path(__file__).resolve().parents[2] / "fixtures" / "mini"


@pytest.mark.parametrize("suffix", [".gds", ".oas"])
def test_the_unrouted_chip_is_written_and_reads_back(tmp_path: Path, suffix: str) -> None:
    """Every obstacle becomes a polygon and every port a text on the layer of its role."""
    config_path = FIXTURE / "config.toml"
    chip = decode_chip(load_chip(load_config(config_path), config_path))

    summary = write_layout(chip, tmp_path / f"chip{suffix}")

    assert (summary.polygons, summary.ports) == (4, 9)
    layout = kdb.Layout()
    layout.read(str(summary.path))
    top = layout.top_cell()
    assert top.name == "chip"
    obstacles = layout.layer(*OBSTACLE_LAYER)
    assert top.shapes(obstacles).size() == 4
    launchers = layout.layer(PORT_LAYER, UnassignedRole.Launcher)
    labels = {shape.text_string for shape in top.shapes(launchers).each()}
    assert len(labels) == 4
    assert "Chip.port0" in labels
    assert layout.dbu == pytest.approx(0.001)


def test_the_suffix_selects_the_format(tmp_path: Path) -> None:
    """A suffix KLayout would not write is refused before anything is built."""
    with pytest.raises(ExportError, match="suffix must be one of"):
        write_layout(ChipT(), tmp_path / "chip.svg")


def test_a_planning_stage_is_written_on_layers_of_its_own(tmp_path: Path) -> None:
    """Every kind of planning shape goes on its own named layer, from layer 20 on, beside the artwork."""
    config_path = FIXTURE / "config.toml"
    chip = decode_chip(load_chip(load_config(config_path), config_path))
    geometry = PlanningGeometry(
        partitions=[[[(0.0, 0.0), (100.0, 0.0), (100.0, 100.0)]]],
        inner=[((0.0, 0.0), (50.0, 50.0))],
        launchers=[(50.0, 50.0)],
        corridors=[CorridorPath([(0.0, 0.0), (50.0, 50.0), (100.0, 0.0)])],
        slots=[(50.0, 50.0)],
    )

    summary = write_layout(chip, tmp_path / "plan.gds", planning=geometry)

    assert summary.planning == 5
    assert min(number for number, _, _ in PLANNING_LAYERS.values()) >= 20
    layout = kdb.Layout()
    layout.read(str(summary.path))
    top = layout.top_cell()
    for name in ("partitions", "inner", "launchers"):
        number, datatype, _ = PLANNING_LAYERS[name]
        assert top.shapes(layout.layer(number, datatype)).size() == 1, name
    assert top.shapes(layout.layer(30, 0)).size() == 1
    assert top.shapes(layout.layer(31, 0)).size() == 1
    assert top.shapes(layout.layer(*OBSTACLE_LAYER)).size() == 4


@pytest.mark.parametrize("suffix", [".gds", ".oas"])
@pytest.mark.parametrize(
    ("layer_name", "area", "hole_empty"),
    [("partitions", 80000.0, True), ("keepout", 80000.0, True), ("blocked", 90000.0, False)],
)
def test_nested_planning_rings_preserve_holes_and_filled_regions(
    tmp_path: Path, suffix: str, layer_name: str, area: float, *, hole_empty: bool
) -> None:
    """Partitions and keepout preserve holes; overlapping blocked rectangles stay filled."""
    config_path = FIXTURE / "config.toml"
    chip = decode_chip(load_chip(load_config(config_path), config_path))
    outer = [(0.0, 0.0), (300.0, 0.0), (300.0, 300.0), (0.0, 300.0)]
    hole = [(100.0, 100.0), (200.0, 100.0), (200.0, 200.0), (100.0, 200.0)]
    geometry = PlanningGeometry()
    if layer_name == "partitions":
        geometry.partitions = [[outer, hole]]
    elif layer_name == "keepout":
        geometry.keepout = [outer, hole]
    else:
        geometry.blocked = [outer, hole]

    summary = write_layout(chip, tmp_path / f"hole{suffix}", planning=geometry)

    layout = kdb.Layout()
    layout.read(str(summary.path))
    number, datatype, _ = PLANNING_LAYERS[layer_name]
    region = kdb.Region(layout.top_cell().begin_shapes_rec(layout.layer(number, datatype))).merged()
    assert region.count() == 1
    assert region.area() * layout.dbu**2 == pytest.approx(area)
    inside_hole = kdb.Region(kdb.DBox(140.0, 140.0, 160.0, 160.0).to_itype(layout.dbu))
    assert (region & inside_hole).is_empty() == hole_empty


def test_every_feedline_chain_is_one_path_on_the_feedline_layer(tmp_path: Path) -> None:
    """A feedline chain and a routed feedline edge are paths, and a coupler pad is a polygon."""
    config_path = FIXTURE / "config.toml"
    chip = decode_chip(load_chip(load_config(config_path), config_path))
    geometry = PlanningGeometry(
        feedlines=[
            Feedline(points=[(0.0, 0.0), (50.0, 0.0), (100.0, 0.0)], terminals=[(50.0, 0.0)]),
            Feedline(points=[(0.0, 50.0), (60.0, 50.0)], terminals=[(60.0, 50.0)], terminations=[(60.0, 50.0)]),
        ],
        feedline_edges=[[(0.0, 100.0), (80.0, 100.0)]],
        couplers=[[(0.0, 0.0), (20.0, 0.0), (20.0, 5.0), (0.0, 5.0)]],
    )

    summary = write_layout(chip, tmp_path / "feedlines.gds", planning=geometry)

    assert summary.planning == 4
    layout = kdb.Layout()
    layout.read(str(summary.path))
    number, datatype, _ = PLANNING_LAYERS["feedlines"]
    shapes = layout.top_cell().shapes(layout.layer(number, datatype))
    assert shapes.size() == 3
    assert all(shape.is_path() for shape in shapes.each())
    number, datatype, _ = PLANNING_LAYERS["couplers"]
    pads = layout.top_cell().shapes(layout.layer(number, datatype))
    assert pads.size() == 1
    assert all(shape.is_polygon() or shape.is_box() for shape in pads.each())


def test_the_stubs_the_blocked_cells_and_the_budgets_are_written(tmp_path: Path) -> None:
    """A stub goes on the corridor layer, a blocked cell and a wire budget each on a layer of their own."""
    config_path = FIXTURE / "config.toml"
    chip = decode_chip(load_chip(load_config(config_path), config_path))
    geometry = PlanningGeometry(
        blocked=[[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]],
        bottlenecks=[((0.0, 0.0), (100.0, 0.0), 3)],
        corridors=[CorridorPath([(0.0, 0.0), (50.0, 50.0)], [(50.0, 50.0), (50.0, 500.0), (600.0, 500.0)])],
    )

    summary = write_layout(chip, tmp_path / "plan.gds", planning=geometry)

    assert summary.planning == 5
    layout = kdb.Layout()
    layout.read(str(summary.path))
    top = layout.top_cell()

    def shapes(name: str) -> list[kdb.Shape]:
        number, datatype, _ = PLANNING_LAYERS[name]
        return list(top.shapes(layout.layer(number, datatype)).each())

    assert [shape.is_path() for shape in shapes("corridors")] == [True, True]
    assert [shape.is_polygon() or shape.is_box() for shape in shapes("blocked")] == [True]
    (budget,) = shapes("budgets")
    assert budget.text_string == "3"
    assert (budget.text_dpos.x, budget.text_dpos.y) == pytest.approx((50.0, 0.0))
    assert len({number for number, _, _ in PLANNING_LAYERS.values()}) == len(PLANNING_LAYERS)


def test_the_detail_wires_and_their_clearance_are_written(tmp_path: Path) -> None:
    """Each kind of detail wire is a path on its own layer, and its clearance a path as wide as it."""
    config_path = FIXTURE / "config.toml"
    chip = decode_chip(load_chip(load_config(config_path), config_path))
    geometry = PlanningGeometry(
        wires=[[(0.0, 0.0), (300.0, 0.0)]],
        resonators=[[(0.0, 500.0), (400.0, 500.0)]],
        inner_wires=[[(600.0, 0.0), (600.0, 200.0)]],
        clearance=160.0,
    )

    summary = write_layout(chip, tmp_path / "detail.gds", planning=geometry)

    assert summary.planning == 6
    layout = kdb.Layout()
    layout.read(str(summary.path))
    top = layout.top_cell()

    def shapes(name: str) -> list[kdb.Shape]:
        number, datatype, _ = PLANNING_LAYERS[name]
        return list(top.shapes(layout.layer(number, datatype)).each())

    for name in ("wires", "resonators", "inner_wires"):
        assert [shape.is_path() for shape in shapes(name)] == [True]
    bands = shapes("clearance")
    assert len(bands) == 3
    assert all(shape.path_dwidth == pytest.approx(160.0) for shape in bands)


@pytest.mark.parametrize("suffix", [".gds", ".oas"])
@pytest.mark.parametrize("layer", ["wires", "feedlines"])
def test_clearance_extends_around_wire_ends_and_one_cell_wires(tmp_path: Path, suffix: str, layer: str) -> None:
    """The clearance layer covers the area around each endpoint after export."""
    routes = [[(0.0, 0.0), (100.0, 0.0)], [(130.0, 0.0)]]
    geometry = PlanningGeometry(clearance=40.0)
    if layer == "feedlines":
        geometry.feedline_edges = routes
    else:
        geometry.wires = routes
    summary = write_layout(ChipT(), tmp_path / f"ends{suffix}", planning=geometry)
    layout = kdb.Layout()
    layout.read(str(summary.path))
    number, datatype, _ = PLANNING_LAYERS[layer]
    assert layout.top_cell().shapes(layout.layer(number, datatype)).size() == 2
    number, datatype, _ = PLANNING_LAYERS["clearance"]
    bands = kdb.Region(layout.top_cell().begin_shapes_rec(layout.layer(number, datatype))).merged()
    assert bands.count() == 1
    assert bands.bbox().left * layout.dbu == pytest.approx(-20.0, abs=0.1)
    assert bands.bbox().right * layout.dbu == pytest.approx(150.0, abs=0.1)


def test_a_wire_without_a_path_and_a_zero_clearance_write_nothing(tmp_path: Path) -> None:
    """A wire that Detail could not draw has no shape, and without a clearance no band is written."""
    geometry = PlanningGeometry(wires=[[], [(0.0, 0.0), (100.0, 0.0)]], clearance=0.0)

    summary = write_layout(ChipT(), tmp_path / "unrouted.gds", planning=geometry)

    assert summary.planning == 1
    layout = kdb.Layout()
    layout.read(str(summary.path))
    top = layout.top_cell()
    for name, count in (("wires", 1), ("clearance", 0)):
        number, datatype, _ = PLANNING_LAYERS[name]
        assert len(list(top.shapes(layout.layer(number, datatype)).each())) == count, name
