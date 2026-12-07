# Upgrade Guide

## Final routing

To add Final to an existing run with current artifacts, run
`mqt-scpd plan -o <run-dir> --stage final`. `[stages.final]` sets the Final
stage, including its router grid in `router_cell_size` and `router_grid_snap`.
Set `[run] stop_after = "detail"` to keep Detail as the last stage of a full
run. Final draws every bend with a radius of five router cells, so `plan` and
`doctor` reject a `min_bend_radius` larger than the smallest physical radius on
the resolved grid. `plan` exits with code 1 if Final leaves a wire without a way
of its own, a routed cell within `min_wire_spacing` of another wire, or a wire
that meets itself. A resonator that Final leaves short is reported as short and
does not fail the run.

C++ callers of `DubinsRouter::attachWireProximity` must supply a
`std::vector<std::uint16_t>` of cell penalties.
