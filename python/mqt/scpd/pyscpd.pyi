# Copyright (c) 2026 Chair for Design Automation, TUM
# Copyright (c) 2026 Munich Quantum Software Company GmbH
# All rights reserved.
#
# SPDX-License-Identifier: MIT
#
# Licensed under the MIT License

"""Internal bindings of the MQT SCPD core. The command-line interface is the supported product."""

from collections.abc import Callable, Sequence

def load_chip(chip_json: str, config: bytes) -> bytes:
    """Read the chip input, classify its ports from the configuration's patterns and check the configured port sequences against the chip. Returns the classified chip as bytes of the design schema. Raises ValueError naming every problem."""

def validate_config(config: bytes) -> list[str]:
    """The problems of a configuration that can be seen without the chip, empty when there are none."""

def plan_problems(chip: bytes, config: bytes, steps: Sequence[str]) -> list[str]:
    """What would stop a run of the given steps on a classified chip, before any stage runs: an unknown implementation name, a detail grid above the cell limit, a ring that the global step refuses, a missing launcher_target or one whose sum with feedline_terminations is odd, launchers listed in the direction of the port ring, fewer than three launchers off one line on a chip with resonators, or ring counts that the assignment refuses. Empty when there is nothing."""

def solving_steps(chip: bytes, config: bytes, steps: Sequence[str]) -> list[str]:
    """The steps of a run that solve a mixed-integer program, and so need the solver backend: the assignment, and the global step where the chip has an inner circuit. The list keeps a global step whose port ring the core refuses, since that step stops the run anyway."""

def plan_capacity(
    chip: bytes, config: bytes, producer: str, reporter: object | None = None, verbosity: int = 0
) -> bytes:
    """Run the Capacity stage on a classified chip. The reporter receives what the stage reports, through its methods line, entry, result and progress. Returns 01-capacity.fb as bytes."""

def route_global(
    chip: bytes, capacity: bytes, config: bytes, producer: str, reporter: object | None = None, verbosity: int = 0
) -> bytes:
    """Run the Global stage on a classified chip and its 01-capacity.fb. The reporter receives what the stage reports, as for plan_capacity. Returns 02-global.fb as bytes."""

def assign(
    chip: bytes,
    capacity: bytes,
    global_routing: bytes,
    config: bytes,
    producer: str,
    reporter: object | None = None,
    verbosity: int = 0,
) -> bytes:
    """Run the Assignment stage on a classified chip, its 01-capacity.fb and its 02-global.fb. The reporter receives what the stage reports, as for plan_capacity. Returns 03-assign.fb as bytes."""

def route_corridor(
    chip: bytes,
    capacity: bytes,
    assignment: bytes,
    config: bytes,
    producer: str,
    reporter: object | None = None,
    verbosity: int = 0,
) -> bytes:
    """Run the Corridor stage on a classified chip, its 01-capacity.fb and its 03-assign.fb. The reporter receives what the stage reports, as for plan_capacity. Returns 04-corridor.fb as bytes."""

def route_detail(
    chip: bytes,
    capacity: bytes,
    global_routing: bytes,
    assignment: bytes,
    corridor: bytes,
    config: bytes,
    producer: str,
    reporter: object | None = None,
    verbosity: int = 0,
) -> bytes:
    """Run the Detail stage on a classified chip, its 01-capacity.fb, its 02-global.fb, its 03-assign.fb and its 04-corridor.fb. The reporter receives what the stage reports, as for plan_capacity. Returns 05-detail.fb as bytes."""

def route_final(
    chip: bytes,
    capacity: bytes,
    global_routing: bytes,
    assignment: bytes,
    detail: bytes,
    config: bytes,
    producer: str,
    reporter: object | None = None,
    verbosity: int = 0,
) -> bytes:
    """Run the Final stage on a classified chip, its 01-capacity.fb, its 02-global.fb, its 03-assign.fb and its 05-detail.fb. The reporter receives what the stage reports, as for plan_capacity. Returns 06-final.fb as bytes."""

def algorithms() -> list[tuple[str, list[str]]]:
    """The implementations this build ships, as (stage, names) pairs in pipeline order."""

def validate_artifact(artifact: bytes) -> None:
    """Raise ValueError if the stored artifact is invalid."""

def set_solver(solve: Callable | None) -> None:
    """Register the external solver of the process, or clear it with None. The callable receives the MPS text, the variable names in model order, a time limit, a relative gap and a thread count, and returns (status, objective, values, bound, gap, nodes): bound and gap are NaN and nodes is None where the solver reports none. Raises TypeError when solve is neither callable nor None. The module clears the solver at interpreter exit."""

def solver_info(config: bytes) -> str:
    """The backend a solve with this configuration uses: HiGHS and its version, or the name of the external backend."""

def artifact_to_json(artifact: bytes) -> str:
    """Render a stage artifact as JSON. The field names, the enum names and the union tags come from the schema, so the JSON follows it without a second description of the model. Raises ValueError when the bytes are not a complete artifact of this schema version."""
