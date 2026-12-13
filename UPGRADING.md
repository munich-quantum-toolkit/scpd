# Upgrade Guide

This document describes breaking changes and how to upgrade. For a complete list
of changes including minor and patch releases, please refer to the
[changelog](CHANGELOG.md).

## [Unreleased]

### The routing library

`routing::DubinsRouter::attachCorridor` no longer copies the corridor: every
search reads the corridor as it is when the search starts, so a corridor may
change between two searches without being attached again, and
`attachCorridorUnpacked`, which read it that way before, is gone. A caller that
attached its corridor again after every change can stop doing so.

`routing::SearchScratch` holds four bytes per state in place of a
`routing::SearchNode`, which is gone with `SearchScratch::at`, `data` and
`iteration`: a search reads whether a state is `reached` and its `cost` while
the state is open; once `close` has closed it, the `primitive` and
`parentHeading` of the move that reached it take the place of its cost.
`setWindow` takes the rows of the window as its fourth argument. A caller that
builds a scratch for a `DubinsRouter` and nothing more needs no change.

### Parallel tasks in the Final stage

The Final stage now runs its costly parts at once, `[stages.final] threads`
processes at a time; `0`, the default, takes the performance cores of the
machine and `1` runs one task after the other. The result does not depend on it.
After the feedline insertion the feedline routing and its refinement now run in
blocks of the ring (`ripup_schedule` and `refinement_schedule`,
`"feedline-blocks"`), which draws other ways than before; set both to `"levels"`
and `"searches"` for the ways the stage drew wire by wire. The blind repair now
runs as many trials at once as `threads` allows (`greedy_repair_workers = 0`); a
configuration that set `greedy_repair_workers` keeps its number.

### The refinement band of the Final stage

The two refinements of the Final stage now search a wire within twice its last
move plus `[stages.final] refinement_band_margin` wire spacings after the wire's
first search of a pass, `1` by default, and in the whole band again only when
the way found reaches the edge of that narrower band or none is found. This
draws other ways than the whole band did; set `refinement_band_margin = 0` for
the ways the refinements drew before.

### Routing a chip

A run now goes on from the corridors to the two routing stages, `detail` and
`final`, unless `[run] stop_after` or `--stop-after` stops it before. Both
stages read `[design_rules]` and `[grid]` as the planning stages do; the keys of
`[stages.detail]` and `[stages.final]` are optional, and the Final stage takes
`[grid] router_cell_size` for the size of its cells. `stop_after` also takes one
of the five phases of the Final stage, so a run can stop after the routing
before the feedlines or after the feedline insertion. The Final stage counts a
resonator off its target length as a fail, as it counts a wire without a way, an
open wire and a wire that crosses a feedline other than at a right angle; a run
that ends with fails exits with code 1 as before.

A resonator whose way has no room for its meander now lets its neighbours go one
relaxation level at a time, as a wire with no way does.
`[stages.final] meander_relaxation = false` keeps the short way and lets no
neighbour go, as before.

The targeted repair of the Final stage is off by default:
`[stages.final] repair_trials` is `0`. A configuration that wants the repair
sets the number of legality tests it may run per chip, such as
`repair_trials = 100`, the former default.

### Planning a chip

`mqt-scpd plan` needs a few keys that a configuration for `plot` and `render`
does not. `doctor` checks the configuration for the steps up to
`[run] stop_after`, which are all four steps when the key is missing. A
configuration without `launcher_target` therefore passes `doctor` only with
`stop_after = "global"` or an earlier step. The keys are:

- `[stages.assignment] launcher_target`: how many feedline chain ends the
  assignment puts on a launcher; every other chain end is a termination. It is a
  figure of the chip and has no default.
- A `component` pattern, which groups the ports by component, and, for a chip
  whose couplers carry a wire across, a `bridge_pair` pattern with the
  `[[ports.bridge_pairs]]` rules that pair those ports. The `component` pattern
  has to match every `bridge_pair` port.

The configurations of the benchmark chips in
[planar-superconducting-pd](https://github.com/cda-tum/planar-superconducting-pd)
carry these keys:

```console
mqt-scpd plan -c planar-superconducting-pd/inputs/17q/config.toml -o runs/17q
```

The assignment expects the chip input to list the launcher ports once around the
chip, against the direction of the port ring, as on the benchmark chips. A chip
with resonators needs at least three launchers that do not all lie on one line.
With fewer, two resonators could share one feed point, and the assignment
refuses the chip. The assignment also refuses a solution that puts two feeds, or
a feed and its launcher, closer together than `[design_rules] min_wire_spacing`,
or two feeds on one cell of the detail grid. `launcher_target` plus
`[design_rules] feedline_terminations` has to be even, since every feedline
chain has two ends. The counts of the ring set more limits: the conventional
ports of the ring plus `launcher_target` need at most as many launchers as the
chip has, `launcher_target` and `feedline_terminations` are each at most the
resonators of the ring, `feedline_terminations` is at most `launcher_target`,
since every feedline chain has a launcher at one end at least, and the
resonators are at most the feedline chains times
`[design_rules] max_feedline_utilization` (`docs/configuration.md` lists them).
The global step refuses a ring that carries both ends of a bridge. `plan` checks
these figures, the ring and the implementation names of the stages before its
first stage, and refuses a run whose steps they would stop; the run directory
then stays as it was. `doctor` reports the same problems for the steps that
`[run] stop_after` configures. When it runs, the global step also refuses two
ports of one capacity chain that can carry an inner wire when the points
`[design_rules] min_straight_length` in front of them coincide, since both would
meet the lattice of their chain at one node. `doctor` does not check this.

Launcher-order validation also applies to chips translated far from the origin.
An input with launchers listed in the wrong order is refused at every position.

GDS/OASIS planning exports preserve holes in the port-keepout layer. Export
existing plans again with `mqt-scpd render` to update these files.

An inner routable port that the `component` pattern does not match ends a wire
of the inner circuit, as a port of an inner qubit does.

No stage reads `[grid] launcher_offset_x` and `launcher_offset_y` any more: the
capacity step blocks no border of its grid, since the launchers sit on the edge
of the grid. A configuration that sets them still loads, and `doctor` and `plan`
warn about each key. Remove them; a later version refuses them.

The detail grid, `[grid] capacity_cells_x` and `capacity_cells_y` times
`detail_factor`, may have at most 25,000,000 cells. `plan` and `doctor` refuse a
larger grid before the first stage; `docs/configuration.md` explains the limit.
`capacity_cells_x` has to be at least two, and `capacity_cells_y` either `0` or
at least two, since a grid needs two cells along each axis. The capacity step
refuses a chip on which the targets of two ports lie on one cell of the detail
grid; a larger `detail_factor` makes the cells smaller.

Every step writes a record of its inputs beside its artifact, for example
`01-capacity.inputs.json`: a digest of the chip and of each configuration
section the step reads. `SCPD_SOLVER` is not an input: it chooses the backend of
one invocation, and a step that resumes under another backend can give another
artifact. `plan --stage <step>` refuses a step when the chip or such a section
has changed since an earlier step wrote its artifact, and names the section and
the step to run again. The run directory then stays as it was. `plot` and
`render` with `--run-dir` refuse a stage in the same way, and also an artifact
without a record, which a step that failed leaves behind. `inspect` prints such
an artifact of a run directory after a warning on stderr.

The planning stages solve with HiGHS unless `[stages.solver] backend` or the
environment variable `SCPD_SOLVER` is `gurobi`. Gurobi needs an installed and
licensed `gurobipy`. `plan` also refuses before its first stage a backend name
that the core does not know, and a Gurobi backend without a usable `gurobipy`
when a step of the run solves. `doctor` reports the same problems for the steps
that `[run] stop_after` configures.

### Output of the commands

`plot`, `render` and `inspect -o` end with a line that starts with `✓`. Every
command except `doctor` reports an error of an input or a stage (exit code 1) on
a line that starts with `✗`. Both lines have the format of
`docs/terminal_output.md`. A script that looked for `wrote` or `error:` looks
for these lines instead. Wrong arguments still print the `argparse` usage
message with `error:` and exit with code 2. `doctor` reports each problem on a
line that starts with `PROBLEM:`, and each warning, such as a removed key, on a
line that starts with `WARNING:`. It ends with `doctor: OK` or
`doctor: <n> problem(s)`; a warning is not a problem. Every command exits with
code 130 on Ctrl-C, and with code 1 and no message when the reader of its output
goes away, as with `| head`.

<!-- Version links -->

[unreleased]: https://github.com/munich-quantum-toolkit/scpd
