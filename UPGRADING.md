# Upgrade Guide

See the [changelog](CHANGELOG.md) for the full list of changes.

## [Unreleased]

- To upgrade an `SCP1` run, use its `config.toml` and `00-chip.json` with
  `mqt-scpd plan -c <config> --chip <chip> -o <new-dir>`. This creates `SCP2`
  artifacts with the run marker and input records.
- The Capacity stage requires detail grid steps within 10% of each other. Set
  `[grid] capacity_cells_y` to zero to derive it from the chip aspect ratio, or
  set explicit dimensions that produce nearly square cells.
- Remove `[grid] launcher_offset_x` and `launcher_offset_y` from existing
  configurations. The loader accepts these keys with a warning.

To plan through Assignment, set `[stages.assignment] launcher_target` to the
number of chain ends that need a launcher on your chip. Use
`[run] stop_after = "capacity"` for Capacity alone. `doctor` checks through the
configured stop point, which defaults to Final. See the
[configuration reference](docs/configuration.md) for launcher order, ring
counts, and solver settings.

The Linux x86-64 wheels require a processor with the POPCNT instruction.

Keep existing `SCP2` Capacity artifacts. Regenerate earlier `SCP2` Global and
Assignment placeholders from the original configuration and chip. To add
Corridor to an existing run with current artifacts, run
`mqt-scpd plan -o <run-dir> --stage corridor`. Set `[run] stop_after = "assign"`
to keep Assignment as the last stage of a full run. `plan` exits with code 1 if
Corridor leaves any connection unrouted. Rerun Capacity if Corridor rejects a
saved Capacity artifact because its grid, partitions, borders, or crossing
budgets do not match the current run.

To add Detail to an existing run with current artifacts, run
`mqt-scpd plan -o <run-dir> --stage detail`. Set `[run] stop_after = "corridor"`
to keep Corridor as the last stage of a full run. `plan` exits with code 1 if
Detail leaves a wire without a path or two wires within the wire clearance.

`[grid]` has two new keys for the router grid of Final, `router_cell_size` and
`router_grid_snap`. They enter the record of every step that reads `[grid]`, so
`plan` refuses the later steps of an existing run until Capacity runs again: run
`mqt-scpd plan -o <run-dir> --stage capacity`, or plan the run again. Set
`[run] stop_after = "detail"` to keep Detail as the last stage of a full run.
Final draws every bend with a radius of five router cells, so `plan` and
`doctor` reject a `min_bend_radius` larger than five times `router_cell_size`;
raise `router_cell_size` for such a chip. `plan` exits with code 1 if Final
leaves a wire without a way of its own, a wire within `min_wire_spacing` of
another, or a wire that meets itself. A resonator that Final leaves shorter than
`target_resonator_length` is reported as short and does not fail the run.

Assignment uses a sliding window to enforce the feedline utilization limit. The
bundled HiGHS 1.16.0 enables parallel mixed-integer search by default. Rerunning
Assignment can select a different layout when objective values tie.

Install the optional Gurobi backend with `uv pip install "mqt-scpd[gurobi]"`.

GDS/OASIS planning exports preserve holes in the port approach layer. Run
`mqt-scpd render` again to update exported files.

KLayout 0.30.13 has Python 3.15 wheels on Linux and macOS. On Windows x86-64,
its wheels cover Python through 3.14. KLayout has no Windows ARM64 wheel.

<!-- Version links -->

[unreleased]: https://github.com/munich-quantum-toolkit/scpd
