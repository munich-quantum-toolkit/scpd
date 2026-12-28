# Copyright (c) 2026 Chair for Design Automation, TUM
# Copyright (c) 2026 Munich Quantum Software Company GmbH
# All rights reserved.
#
# SPDX-License-Identifier: MIT
#
# Licensed under the MIT License

"""Tests of the checked artifact layer."""

from __future__ import annotations

import flatbuffers
import pytest

from mqt.scpd.artifacts import IDENTIFIER, ArtifactError, read_artifact, write_artifact
from mqt.scpd.flatbuffers.artifacts.Artifact import (
    ArtifactAddOutput,
    ArtifactAddOutputType,
    ArtifactEnd,
    ArtifactStart,
    ArtifactT,
)
from mqt.scpd.flatbuffers.artifacts.Assignment import AssignmentT
from mqt.scpd.flatbuffers.artifacts.BorderSlots import BorderSlotsT
from mqt.scpd.flatbuffers.artifacts.CapacityNode import CapacityNodeT
from mqt.scpd.flatbuffers.artifacts.CapacityPlan import CapacityPlanT
from mqt.scpd.flatbuffers.artifacts.Corridor import CorridorT
from mqt.scpd.flatbuffers.artifacts.CorridorRouting import CorridorRoutingT
from mqt.scpd.flatbuffers.artifacts.DetailRouting import DetailRoutingT
from mqt.scpd.flatbuffers.artifacts.DetailWire import DetailWireT
from mqt.scpd.flatbuffers.artifacts.FeedlineChain import FeedlineChainT
from mqt.scpd.flatbuffers.artifacts.FeedlineEdge import FeedlineEdgeT
from mqt.scpd.flatbuffers.artifacts.FinalPhase import FinalPhaseT
from mqt.scpd.flatbuffers.artifacts.FinalRouting import FinalRoutingT
from mqt.scpd.flatbuffers.artifacts.FinalVerdict import FinalVerdict
from mqt.scpd.flatbuffers.artifacts.FinalWire import FinalWireT
from mqt.scpd.flatbuffers.artifacts.Geometry import GeometryT
from mqt.scpd.flatbuffers.artifacts.GlobalRouting import GlobalRoutingEnd, GlobalRoutingStart, GlobalRoutingT
from mqt.scpd.flatbuffers.artifacts.GridExtent import GridExtentT
from mqt.scpd.flatbuffers.artifacts.Lattice import LatticeT
from mqt.scpd.flatbuffers.artifacts.StageOutput import StageOutput
from mqt.scpd.flatbuffers.artifacts.Wire import WireT
from mqt.scpd.flatbuffers.design.AssignedRole import AssignedRole
from mqt.scpd.flatbuffers.design.Bridge import BridgeT
from mqt.scpd.flatbuffers.design.Connection import ConnectionT
from mqt.scpd.flatbuffers.design.ConnectionRef import ConnectionRefT
from mqt.scpd.flatbuffers.design.CpwCoupler import CpwCouplerT
from mqt.scpd.flatbuffers.design.Port import PortT
from mqt.scpd.flatbuffers.design.PortRef import PortRefT
from mqt.scpd.flatbuffers.design.Rotation import Rotation
from mqt.scpd.flatbuffers.design.UnassignedRole import UnassignedRole
from mqt.scpd.flatbuffers.geometry.Arc import ArcT
from mqt.scpd.flatbuffers.geometry.DCoord import DCoordT
from mqt.scpd.flatbuffers.geometry.Line import LineT
from mqt.scpd.flatbuffers.geometry.Path import PathT
from mqt.scpd.flatbuffers.geometry.Point import PointT
from mqt.scpd.flatbuffers.geometry.RCoord import RCoordT
from mqt.scpd.flatbuffers.geometry.Segment import SegmentT
from mqt.scpd.flatbuffers.geometry.SegmentShape import SegmentShape


def wrap(output_type: int, output: object) -> ArtifactT:
    """Put a stage output behind an artifact root that has a producer.

    Returns:
        The artifact.
    """
    return ArtifactT(producer="mqt-scpd test", outputType=output_type, output=output)


def make_coupler(connection: int) -> CpwCouplerT:
    """Build a coupler that completes the given connection with the port it creates.

    Returns:
        The coupler.
    """
    return CpwCouplerT(
        connection=ConnectionRefT(index=connection),
        port=PortT(
            label=f"Coupler{connection}.port0",
            center=PointT(1200.0, 800.0),
            orientation=90.0,
            role=UnassignedRole.Coupler,
        ),
        center=PointT(1200.0, 800.0),
        rotation=Rotation.R90,
        length=200.0,
        height=26.0,
    )


def test_round_trip_keeps_the_producer_and_the_identifier() -> None:
    """A written artifact starts with the identifier and reads back complete."""
    data = write_artifact(wrap(StageOutput.GlobalRouting, _global_routing()))

    assert data[4:8] == b"SCP4"
    back = read_artifact(data)
    assert back.producer == "mqt-scpd test"
    assert back.outputType == StageOutput.GlobalRouting
    assert isinstance(back.output, GlobalRoutingT)


def test_final_routing_keeps_the_created_ports_and_the_failures() -> None:
    """A coupler carries the port it creates; the failure list survives with zero, one and several entries."""
    for unresolved in ([], [7], [2, 5, 11]):
        routing = FinalRoutingT(
            grid=GridExtentT(width=2, height=2, origin=PointT(0.0, 0.0), cellWidth=1.0, cellHeight=1.0),
            wires=[FinalWireT(path=[]) for _ in range(12)],
            inner=[],
            feedlines=[],
            feedlineEdges=[],
            phases=[],
            couplers=[make_coupler(3)],
            bridges=[BridgeT(center=PointT(50.0, 60.0), rotation=Rotation.R45, width=60.0, height=60.0)],
            unresolved=[ConnectionRefT(index=index) for index in unresolved],
        )

        back = read_artifact(write_artifact(wrap(StageOutput.FinalRouting, routing)))

        assert isinstance(back.output, FinalRoutingT)
        coupler = back.output.couplers[0]
        assert coupler.connection is not None
        assert coupler.connection.index == 3
        assert coupler.port is not None
        assert (coupler.port.label, coupler.port.role) == ("Coupler3.port0", UnassignedRole.Coupler)
        assert [ref.index for ref in back.output.unresolved] == unresolved


def test_geometry_keeps_analytic_segments() -> None:
    """A wire is stored as lines and arcs, never as sampled points."""
    wire = WireT(
        connection=ConnectionRefT(index=0),
        path=PathT(
            segments=[
                SegmentT(
                    shapeType=SegmentShape.Line,
                    shape=LineT(start=PointT(0.0, 0.0), end=PointT(100.0, 0.0)),
                ),
                SegmentT(
                    shapeType=SegmentShape.Arc,
                    shape=ArcT(center=PointT(100.0, 50.0), radius=50.0, startAngle=0.0, sweep=1.5),
                ),
            ]
        ),
    )
    geometry = GeometryT(wires=[wire], couplers=[make_coupler(0)], bridges=[])

    back = read_artifact(write_artifact(wrap(StageOutput.Geometry, geometry)))

    assert isinstance(back.output, GeometryT)
    path = back.output.wires[0].path
    assert path is not None
    assert [segment.shapeType for segment in path.segments] == [SegmentShape.Line, SegmentShape.Arc]
    assert isinstance(path.segments[1].shape, ArcT)
    assert path.segments[1].shape.radius == pytest.approx(50.0)


def test_write_rejects_a_missing_producer_or_output() -> None:
    """The checked layer refuses to write what the core would refuse to read."""
    with pytest.raises(ArtifactError, match="producer is missing"):
        write_artifact(ArtifactT(outputType=StageOutput.GlobalRouting, output=GlobalRoutingT()))
    with pytest.raises(ArtifactError, match="output is missing"):
        write_artifact(ArtifactT(producer="mqt-scpd test"))


def test_write_rejects_an_incomplete_component() -> None:
    """A required field deep inside the output is reported with its path."""
    coupler = make_coupler(0)
    coupler.port = None
    routing = FinalRoutingT(couplers=[coupler], bridges=[], unresolved=[])

    with pytest.raises(ArtifactError, match=r"couplers\[0\]: port is missing"):
        write_artifact(wrap(StageOutput.FinalRouting, routing))


def test_read_rejects_a_buffer_without_its_producer() -> None:
    """A buffer the generated builder writes without the producer is not an artifact."""
    builder = flatbuffers.Builder()
    GlobalRoutingStart(builder)
    output = GlobalRoutingEnd(builder)
    ArtifactStart(builder)
    ArtifactAddOutputType(builder, StageOutput.GlobalRouting)
    ArtifactAddOutput(builder, output)
    builder.Finish(ArtifactEnd(builder), file_identifier=IDENTIFIER)

    with pytest.raises(ArtifactError, match="verification failed"):
        read_artifact(bytes(builder.Output()))


def test_read_rejects_foreign_bytes() -> None:
    """Bytes without the identifier, or too short to decode, are not an artifact."""
    data = bytearray(write_artifact(wrap(StageOutput.GlobalRouting, _global_routing())))
    data[4:8] = b"SCP2"
    with pytest.raises(ArtifactError, match=r"expected artifact identifier SCP4\. Regenerate the run"):
        read_artifact(bytes(data))
    with pytest.raises(ArtifactError):
        read_artifact(IDENTIFIER)


def test_assignment_round_trips() -> None:
    """The connections of an assignment survive with their roles."""
    assignment = AssignmentT(
        connections=[
            ConnectionT(
                target=PortRefT(index=3),
                sourceRole=AssignedRole.ResonatorSource,
                targetRole=AssignedRole.ResonatorTarget,
            )
        ],
        objective=132.68,
        ring=[PortRefT(index=3)],
        launchers=[PortRefT(index=0)],
        feeds=[PointT(0.0, 0.0)],
        chains=[FeedlineChainT(nodes=[0])],
    )

    back = read_artifact(write_artifact(wrap(StageOutput.Assignment, assignment)))

    assert isinstance(back.output, AssignmentT)
    assert back.output.connections[0].sourceRole == AssignedRole.ResonatorSource
    assert back.output.objective == pytest.approx(132.68)


def _make_geometry(segment: SegmentT) -> GeometryT:
    """Build a geometry with one wire that carries the given segment.

    Returns:
        The geometry.
    """
    return GeometryT(
        wires=[WireT(connection=ConnectionRefT(index=0), path=PathT(segments=[segment]))],
        couplers=[],
        bridges=[],
    )


def _without_port_label() -> CpwCouplerT:
    coupler = make_coupler(0)
    assert coupler.port is not None
    coupler.port.label = None
    return coupler


def _without_port_center() -> CpwCouplerT:
    coupler = make_coupler(0)
    assert coupler.port is not None
    coupler.port.center = None
    return coupler


def _capacity_plan(**changes: object) -> CapacityPlanT:
    """A complete, empty capacity plan, with some fields changed.

    Returns:
        The plan.
    """
    plan = CapacityPlanT(
        capacityGrid=GridExtentT(origin=PointT(0.0, 0.0)),
        detailGrid=GridExtentT(origin=PointT(0.0, 0.0)),
        partitions=[],
        borders=[],
        bottlenecks=[],
        launchers=[],
        nodes=[],
        chains=[],
        blockedWords=[],
    )
    for name, value in changes.items():
        setattr(plan, name, value)
    return plan


def _global_routing(**changes: object) -> GlobalRoutingT:
    """A complete, empty global routing, with some fields changed.

    Returns:
        The routing.
    """
    routing = GlobalRoutingT(lattices=[], connections=[], outerRing=[], resonators=[])
    for name, value in changes.items():
        setattr(routing, name, value)
    return routing


def _assignment(**changes: object) -> AssignmentT:
    """A complete, empty assignment, with some fields changed.

    Returns:
        The assignment.
    """
    assignment = AssignmentT(connections=[], ring=[], launchers=[], feeds=[], chains=[])
    for name, value in changes.items():
        setattr(assignment, name, value)
    return assignment


INCOMPLETE_ARTIFACTS = [
    pytest.param(
        ArtifactT(producer="p", outputType=StageOutput.Assignment, output=GlobalRoutingT()),
        "output does not match its type tag",
        id="type-tag",
    ),
    pytest.param(
        wrap(StageOutput.Assignment, _assignment(connections=[ConnectionT()])),
        r"connections\[0\]: target is missing",
        id="connection-target",
    ),
    pytest.param(
        wrap(StageOutput.Assignment, _assignment(feeds=None)),
        "feeds is missing",
        id="assignment-feeds",
    ),
    pytest.param(
        wrap(
            StageOutput.Assignment,
            _assignment(ring=[PortRefT(index=1)], launchers=[PortRefT(index=0)], feeds=[]),
        ),
        r"0 feeds for 1 ring node(?!s)",
        id="assignment-parallel",
    ),
    pytest.param(
        wrap(StageOutput.Assignment, _assignment(chains=[FeedlineChainT()])),
        r"chains\[0\]: nodes is missing",
        id="chain-nodes",
    ),
    pytest.param(
        wrap(StageOutput.CapacityPlan, _capacity_plan(detailGrid=None)),
        "detail_grid is missing",
        id="capacity-grid",
    ),
    pytest.param(
        wrap(StageOutput.CapacityPlan, _capacity_plan(nodes=[CapacityNodeT()])),
        r"nodes\[0\]: next is missing",
        id="capacity-node",
    ),
    pytest.param(
        wrap(StageOutput.CapacityPlan, _capacity_plan(blockedWords=None)),
        "blocked_words is missing",
        id="blocked-words",
    ),
    pytest.param(
        wrap(StageOutput.GlobalRouting, _global_routing(outerRing=None)),
        "outer_ring is missing",
        id="global-ring",
    ),
    pytest.param(
        wrap(StageOutput.GlobalRouting, _global_routing(lattices=[LatticeT(edges=[], selected=[])])),
        r"lattices\[0\]: points is missing",
        id="lattice-points",
    ),
    pytest.param(
        wrap(StageOutput.CorridorRouting, CorridorRoutingT(corridors=[None], slots=[])),
        r"corridors\[0\]: entry is missing",
        id="missing-corridor",
    ),
    pytest.param(
        wrap(StageOutput.CorridorRouting, CorridorRoutingT(corridors=[], slots=[None])),
        r"slots\[0\]: entry is missing",
        id="missing-border-slots",
    ),
    pytest.param(
        wrap(StageOutput.CorridorRouting, CorridorRoutingT(corridors=[CorridorT(partitions=[])], slots=[])),
        r"corridors\[0\]: crossings is missing",
        id="corridor-crossings",
    ),
    pytest.param(
        wrap(
            StageOutput.CorridorRouting,
            CorridorRoutingT(
                corridors=[CorridorT(partitions=[2], crossings=[], target=PointT(x=1.0, y=2.0))], slots=[]
            ),
        ),
        r"corridors\[0\]: source is missing",
        id="corridor-source",
    ),
    pytest.param(
        wrap(
            StageOutput.CorridorRouting,
            CorridorRoutingT(
                corridors=[CorridorT(partitions=[2], crossings=[], source=PointT(x=1.0, y=2.0))], slots=[]
            ),
        ),
        r"corridors\[0\]: target is missing",
        id="corridor-target",
    ),
    pytest.param(
        wrap(
            StageOutput.CorridorRouting,
            CorridorRoutingT(corridors=[CorridorT(partitions=[2, 3], crossings=[])], slots=[]),
        ),
        r"corridors\[0\]: names 2 partitions and 0 crossings",
        id="corridor-count",
    ),
    pytest.param(
        wrap(
            StageOutput.CorridorRouting,
            CorridorRoutingT(corridors=[CorridorT(partitions=[], crossings=[PointT(x=1.0, y=2.0)])], slots=[]),
        ),
        r"corridors\[0\]: names 0 partitions and 1 crossing(?!s)",
        id="corridor-crossings-without-partitions",
    ),
    pytest.param(
        wrap(StageOutput.CorridorRouting, CorridorRoutingT(corridors=[], slots=[BorderSlotsT()])),
        r"slots\[0\]: positions is missing",
        id="slot-positions",
    ),
    pytest.param(
        wrap(StageOutput.FinalRouting, FinalRoutingT(couplers=None, bridges=[], unresolved=[])),
        "couplers is missing",
        id="list",
    ),
    pytest.param(
        wrap(StageOutput.FinalRouting, FinalRoutingT(couplers=[], bridges=[], unresolved=None)),
        "unresolved is missing",
        id="unresolved",
    ),
    pytest.param(
        wrap(
            StageOutput.FinalRouting,
            FinalRoutingT(
                couplers=[CpwCouplerT(port=make_coupler(0).port, center=PointT(0.0, 0.0))], bridges=[], unresolved=[]
            ),
        ),
        r"couplers\[0\]: connection is missing",
        id="coupler-connection",
    ),
    pytest.param(
        wrap(
            StageOutput.FinalRouting,
            FinalRoutingT(
                couplers=[CpwCouplerT(connection=ConnectionRefT(), port=make_coupler(0).port)],
                bridges=[],
                unresolved=[],
            ),
        ),
        r"couplers\[0\]: center is missing",
        id="coupler-center",
    ),
    pytest.param(
        wrap(StageOutput.FinalRouting, FinalRoutingT(couplers=[_without_port_label()], bridges=[], unresolved=[])),
        r"couplers\[0\]: port: label is missing",
        id="port-label",
    ),
    pytest.param(
        wrap(StageOutput.FinalRouting, FinalRoutingT(couplers=[_without_port_center()], bridges=[], unresolved=[])),
        r"couplers\[0\]: port: center is missing",
        id="port-center",
    ),
    pytest.param(
        wrap(StageOutput.FinalRouting, FinalRoutingT(couplers=[], bridges=[BridgeT()], unresolved=[])),
        r"bridges\[0\]: center is missing",
        id="bridge-center",
    ),
    pytest.param(
        wrap(
            StageOutput.FinalRouting,
            FinalRoutingT(feedlines=[FinalWireT(path=[])], feedlineEdges=[], couplers=[], bridges=[], unresolved=[]),
        ),
        r"0 feedline edges for 1 feedline(?!s)",
        id="feedline-edges-parallel",
    ),
    pytest.param(
        wrap(StageOutput.Geometry, GeometryT(wires=[WireT(path=PathT(segments=[]))], couplers=[], bridges=[])),
        r"wires\[0\]: connection is missing",
        id="wire-connection",
    ),
    pytest.param(
        wrap(StageOutput.Geometry, GeometryT(wires=[WireT(connection=ConnectionRefT())], couplers=[], bridges=[])),
        r"wires\[0\]: path is missing",
        id="wire-path",
    ),
    pytest.param(
        wrap(StageOutput.Geometry, _make_geometry(SegmentT(shapeType=SegmentShape.Line))),
        r"wires\[0\]: segment 0: shape is missing",
        id="segment-shape",
    ),
    pytest.param(
        wrap(
            StageOutput.Geometry,
            _make_geometry(SegmentT(shapeType=SegmentShape.Line, shape=LineT(start=PointT(0.0, 0.0)))),
        ),
        r"wires\[0\]: segment 0: end is missing",
        id="line-end",
    ),
    pytest.param(
        wrap(StageOutput.Geometry, _make_geometry(SegmentT(shapeType=SegmentShape.Arc, shape=ArcT(radius=1.0)))),
        r"wires\[0\]: segment 0: center is missing",
        id="arc-center",
    ),
    pytest.param(
        wrap(StageOutput.Geometry, _make_geometry(SegmentT(shapeType=SegmentShape.Line, shape=PointT(0.0, 0.0)))),
        r"wires\[0\]: segment 0: shape does not match its type tag",
        id="segment-tag",
    ),
]


@pytest.mark.parametrize(("artifact", "message"), INCOMPLETE_ARTIFACTS)
def test_write_names_every_missing_required_field(artifact: ArtifactT, message: str) -> None:
    """Each required field the schema declares is reported with its position when it is missing."""
    with pytest.raises(ArtifactError, match=message):
        write_artifact(artifact)


def test_read_rejects_bytes_that_do_not_decode() -> None:
    """A buffer with the identifier but a root offset outside the buffer is not an artifact."""
    with pytest.raises(ArtifactError, match="not an artifact"):
        read_artifact(b"\xff\xff\xff\xff" + IDENTIFIER)


def test_detail_writer_requires_the_grid_and_both_wire_lists() -> None:
    """A Detail artifact carries its grid and both wire lists, even for an empty routing."""
    with pytest.raises(ArtifactError, match="grid is missing; wires is missing; inner is missing"):
        write_artifact(wrap(StageOutput.DetailRouting, DetailRoutingT()))


@pytest.mark.parametrize(
    ("stage", "field"),
    [(StageOutput.DetailRouting, field) for field in ("grid", "wires", "inner")]
    + [
        (StageOutput.FinalRouting, field)
        for field in ("grid", "wires", "inner", "feedlines", "feedlineEdges", "phases")
    ],
)
def test_routing_reader_checks_each_required_field(stage: int, field: str) -> None:
    """Even with no routes, the serialized artifact must contain each field."""
    grid = GridExtentT(origin=PointT(0.0, 0.0))
    routing = (
        DetailRoutingT(grid=grid, wires=[], inner=[])
        if stage == StageOutput.DetailRouting
        else FinalRoutingT(
            grid=grid,
            wires=[],
            inner=[],
            feedlines=[],
            feedlineEdges=[],
            phases=[],
            couplers=[],
            bridges=[],
            unresolved=[],
        )
    )
    setattr(routing, field, None)
    builder = flatbuffers.Builder()
    builder.Finish(wrap(stage, routing).Pack(builder), file_identifier=IDENTIFIER)
    with pytest.raises(ArtifactError, match="verification failed"):
        read_artifact(bytes(builder.Output()))


def test_detail_writer_checks_wire_cells() -> None:
    """Every routed cell lies on its grid."""
    grid = GridExtentT(width=2, height=2, origin=PointT(0.0, 0.0), cellWidth=1.0, cellHeight=1.0)
    routing = DetailRoutingT(grid=grid, wires=[DetailWireT(path=[DCoordT(2, 1)])], inner=[])
    with pytest.raises(ArtifactError, match="leaves the detail grid"):
        write_artifact(wrap(StageOutput.DetailRouting, routing))


def test_final_writer_requires_the_grid_the_wire_lists_and_the_phases() -> None:
    """Even an empty Final routing carries its grid, wire and feedline lists, and phases."""
    routing = FinalRoutingT(couplers=[], bridges=[], unresolved=[])
    with pytest.raises(
        ArtifactError,
        match=(
            "grid is missing; wires is missing; inner is missing; feedlines is missing; "
            "feedline_edges is missing; phases is missing"
        ),
    ):
        write_artifact(wrap(StageOutput.FinalRouting, routing))


def test_final_writer_checks_wire_cells_and_phase_names() -> None:
    """Every routed cell lies on its grid, steps to a neighbor and carries one of eight headings; a phase is named."""
    grid = GridExtentT(width=3, height=3, origin=PointT(0.0, 0.0), cellWidth=1.0, cellHeight=1.0)

    def routing(path: list[RCoordT], name: str = "pre-feedline-routing") -> ArtifactT:
        wire = FinalWireT(path=path, length=1.0)
        phase = FinalPhaseT(name=name, wires=[FinalWireT(path=path)], inner=[], feedlines=[], couplers=[])
        return wrap(
            StageOutput.FinalRouting,
            FinalRoutingT(
                grid=grid,
                wires=[wire],
                inner=[],
                feedlines=[],
                feedlineEdges=[],
                phases=[phase],
                couplers=[],
                bridges=[],
                unresolved=[],
            ),
        )

    with pytest.raises(ArtifactError, match="leaves the router grid"):
        write_artifact(routing([RCoordT(3, 1, 0)]))
    with pytest.raises(ArtifactError, match="jumps from"):
        write_artifact(routing([RCoordT(0, 0, 0), RCoordT(2, 0, 0)]))
    with pytest.raises(ArtifactError, match="eight headings"):
        write_artifact(routing([RCoordT(0, 0, 8)]))
    with pytest.raises(ArtifactError, match="name is missing"):
        write_artifact(routing([RCoordT(0, 0, 0)], name=""))


def test_final_wire_round_trips() -> None:
    """A wire of the Final stage keeps its cells, headings, length and verdict, and its phase its name."""
    grid = GridExtentT(width=2, height=2, origin=PointT(0.0, 0.0), cellWidth=10.0, cellHeight=10.0)
    path = [RCoordT(0, 1, 6), RCoordT(1, 1, 6)]
    wire = FinalWireT(path=path, length=10.0, verdict=FinalVerdict.Short)
    phase = FinalPhaseT(
        name="pre-feedline-routing", wires=[FinalWireT(path=path, length=10.0)], inner=[], feedlines=[], couplers=[]
    )
    edge = FeedlineEdgeT(chain=1, from_=PortRefT(index=4), to=PortRefT(index=9), terminal=True)
    routing = FinalRoutingT(
        grid=grid,
        wires=[wire],
        inner=[],
        feedlines=[FinalWireT(path=path, length=10.0)],
        feedlineEdges=[edge],
        phases=[phase],
        couplers=[],
        bridges=[],
        unresolved=[],
    )
    output = read_artifact(write_artifact(wrap(StageOutput.FinalRouting, routing))).output
    assert isinstance(output, FinalRoutingT)
    assert [(cell.x, cell.y, cell.heading) for cell in output.wires[0].path] == [(0, 1, 6), (1, 1, 6)]
    assert output.wires[0].length == pytest.approx(10.0)
    assert output.wires[0].verdict == FinalVerdict.Short
    assert output.phases[0].name == "pre-feedline-routing"
    assert [(cell.x, cell.y) for cell in output.feedlines[0].path] == [(0, 1), (1, 1)]
    back = output.feedlineEdges[0]
    assert (back.chain, back.from_.index, back.to.index, back.terminal) == (1, 4, 9, True)


def test_detail_wire_round_trips() -> None:
    """A routed wire preserves the order of its cells."""
    grid = GridExtentT(width=2, height=2, origin=PointT(0.0, 0.0), cellWidth=1.0, cellHeight=1.0)
    wire = DetailWireT(path=[DCoordT(0, 1), DCoordT(1, 0)])
    routing = DetailRoutingT(grid=grid, wires=[wire], inner=[])
    output = read_artifact(write_artifact(wrap(StageOutput.DetailRouting, routing))).output
    assert isinstance(output, DetailRoutingT)
    assert [(cell.x, cell.y) for cell in output.wires[0].path] == [(0, 1), (1, 0)]
    assert not output.inner
