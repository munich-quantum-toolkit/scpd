# Configuration Reference

Run `mqt-scpd doctor -c config.toml` to check a chip and its configuration.
Lengths are in µm. A dash in the default column marks a required key. MQT SCPD
rejects unknown sections and keys.

## `[chip]`

| Key     | Default | Meaning                                                    |
| ------- | ------- | ---------------------------------------------------------- |
| `input` | —       | The chip input, as a path relative to the `config.toml`    |

`--chip` replaces `input` for one command. A `config.toml` with a `00-chip.json`
beside it, as in a run directory, reads that file instead.

## `[ports.patterns]`

Each pattern is an ECMAScript regular expression that has to match the whole
port label. Every port must match exactly one of the role patterns `launcher`,
`resonator`, `conventional` and `bridge_pair`.

| Key            | Default | Meaning                                                                                     |
| -------------- | ------- | ------------------------------------------------------------------------------------------- |
| `launcher`     | —       | The ports at the edge of the chip where a feedline starts or ends                           |
| `resonator`    | —       | The ports that a resonator wire connects to a feedline                                      |
| `conventional` | —       | The ports that a regular wire connects                                                      |
| `bridge_pair`  | `""`    | The ports where a wire crosses a component instead of ending at it; empty for none          |
| `component`    | `""`    | The component a port belongs to, as one capture group over the label; empty for no grouping |

The `component` pattern must match every `bridge_pair` port. Resonator,
conventional, and bridge ports must face a multiple of 45° so their approaches
follow a grid axis or diagonal. `plan` and `doctor` check this before Capacity.

## `[ports.sequences]`

| Key           | Default | Meaning                                                                         |
| ------------- | ------- | ------------------------------------------------------------------------------- |
| `all_outer`   | —       | The outer port ring, in the order the assignment walks it                       |
| `fixed_outer` | —       | The ports of `all_outer` that a run pins; the order does not matter             |

## `[[ports.bridge_pairs]]`

Each rule pairs the two `bridge_pair` ports that a wire crosses a component
between. Both sides are regular expressions with exactly one capture group. Two
ports pair when they belong to one component and their captures are equal. Each
component and capture must match one port per side of its rule. The pairs follow
the rule order in the file.

| Key      | Default | Meaning                           |
| -------- | ------- | --------------------------------- |
| `first`  | —       | The pattern of one port of a pair |
| `second` | —       | The pattern of the other port     |

## `[design_rules]`

Every design rule is required. Every length must be positive.

| Key                          | Default | Meaning                                                                                              |
| ---------------------------- | ------- | ---------------------------------------------------------------------------------------------------- |
| `min_wire_spacing`           | —       | The smallest distance between two wires                                                              |
| `min_obstacle_spacing`       | —       | The smallest distance between a wire and the artwork                                                 |
| `min_bend_radius`            | —       | The smallest radius of a turn of a wire                                                              |
| `min_straight_length`        | —       | The straight length of a wire in front of a port                                                     |
| `target_resonator_length`    | —       | The length a resonator wire should have                                                              |
| `resonator_length_tolerance` | —       | How far a resonator wire may differ from `target_resonator_length`                                   |
| `max_feedline_utilization`   | —       | The most resonators that one feedline chain feeds; at least one                                      |
| `feedline_terminations`      | —       | How many feedline chain ends stop at a termination instead of a launcher                             |

Planning through Detail does not use `min_bend_radius`,
`target_resonator_length` and `resonator_length_tolerance`.

## `[grid]`

The capacity step cuts the chip into a coarse capacity grid, and each capacity
cell into a finer detail grid.

| Key                | Default | Meaning                                                                                                                   |
| ------------------ | ------- | ------------------------------------------------------------------------------------------------------------------------- |
| `capacity_cells_x` | `50`    | The cells of the capacity grid across the width of the chip; at least two                                                 |
| `capacity_cells_y` | `0`     | The cells of the capacity grid across the height of the chip; `0` takes the aspect ratio, any other value is at least two |
| `detail_factor`    | `30`    | The detail cells per capacity cell along each axis; at least one                                                          |

Remove the deprecated `launcher_offset_x` and `launcher_offset_y` keys. `doctor`
and `plan` warn when these keys are present.

Multiply each capacity grid dimension by `detail_factor` to get the detail grid.
The limit is 25,000,000 detail cells. Capacity uses about 120 bytes per cell, or
about 3 GB at the limit. The 69q benchmark uses 1500 × 1500 cells.

The longer detail cell step may exceed the shorter one by up to 10%. Use
`capacity_cells_y = 0` to derive the height from the chip aspect ratio. Increase
`capacity_cells_x` if rounding still puts the grid outside this limit.

## `[stages.capacity]`

| Key                    | Default | Meaning                                                                                                                                                 |
| ---------------------- | ------- | ------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `planner`              | `""`    | The implementation of the step; empty takes `watershed`                                                                                                 |
| `bottleneck_clearance` | `1.5`   | A place is a bottleneck only where its free radius is below this many wire pitches; a pitch is `min_wire_spacing` plus `min_obstacle_spacing`; positive |
| `crossing_pitch`       | `165.0` | Minimum spacing between border crossings of different wires; positive                                                                                   |

Capacity counts the crossing slots on each partition border. Corridor uses the
same slots and enforces the crossing pitch across different borders. A crossing
can therefore block a slot on a neighboring border.

## `[stages.global]`

| Key                | Default | Meaning                                                                                                    |
| ------------------ | ------- | ---------------------------------------------------------------------------------------------------------- |
| `router`           | `""`    | The implementation of the step; empty takes `hanan-milp`                                                   |
| `internal_bridges` | `false` | Whether an inner wire may cross a component that the outer ring does not reach, through its own bridges    |

Each inner wire starts at the inner end of a ring bridge and surfaces at its
ring end. It can cross other bridges when `internal_bridges` is enabled. Global
reports unreachable inner ports as fails. An unreachable inner resonator gets no
feed.

For each port in a lattice, Global uses a point `min_straight_length` in front
of the port. Two ports that can carry inner wires on the same capacity chain
must have distinct points. A port without an inner wire may share a point. The
`doctor` preflight leaves this check to Global.

A gate's budget is shared by all chains that cross it. Ring ports and inner
wires that surface on the ring both use that budget. When the budget falls
short, Global can solve a second model that leaves some ring ports out. Global
counts these ports as fails and lists them at `-vv`.

Global checks gates with room for some ring ports only when it solves an inner
circuit, and only on chains without inner ports. A ring port without a bridge
always needs a path to a launcher, even on a chip without inner ports. A ring
bridge needs a path when an inner wire surfaces there.

## `[stages.assignment]`

| Key               | Default | Meaning                                                                                                                    |
| ----------------- | ------- | -------------------------------------------------------------------------------------------------------------------------- |
| `assigner`        | `""`    | The implementation of the step; empty takes `ordered-milp`                                                                 |
| `launcher_target` | `0`     | How many feedline chain ends stop at a launcher; `0` leaves it unset, and `plan` refuses a run that reaches the assignment |

For a ring with resonators, `launcher_target` and `feedline_terminations` count
the ends of its feedline chains. Apply these rules.

- The total is even. The number of chains equals half the total.
- Conventional ring ports and launcher ends together fit on the chip's
  launchers.
- `launcher_target` and `feedline_terminations` are each at most the number of
  resonators on the ring.
- Terminations cannot outnumber launcher ends. Each chain needs a launcher.
- The number of resonators must fit within the number of chains times
  `max_feedline_utilization`.

Global decides which bridge ports stay on the ring and which count as
resonators. `plan` and `doctor` reject configurations that violate a limit for
every possible ring. Assignment also requires feed points to respect
`min_wire_spacing` and map to distinct detail cells. Refine the detail grid if
distinct feeds round to the same cell. Corridor uses those cells as its wire
starts.

## `[stages.solver]`

| Key            | Default | Meaning                                                                                       |
| -------------- | ------- | --------------------------------------------------------------------------------------------- |
| `backend`      | `""`    | `highs` or `gurobi`; empty takes `highs`. The environment variable `SCPD_SOLVER` overrides it |
| `time_limit`   | `0.0`   | The seconds one solve may take; `0.0` sets no limit; not negative                             |
| `relative_gap` | `0.0`   | The relative gap at which a solve may stop; `0.0` keeps the gap of the backend; not negative  |
| `threads`      | `0`     | The threads one solve may use; `0` keeps the default of the backend; at most `1024`           |

Install the Gurobi backend with `uv pip install "mqt-scpd[gurobi]"`. Gurobi has
no Windows ARM64 wheel. The bundled license allows up to 2,000 variables and
2,000 constraints per linear model. Larger models need a full license. Run
`mqt-scpd doctor` with the configuration to check the backend before planning.

`optimal` means the gap between the best solution and the best bound is within
the solver's tolerance. Both backends default to a relative gap of `1e-4`
(`mip_rel_gap` in HiGHS and `MIPGap` in Gurobi). Their absolute gaps are `1e-6`
(`mip_abs_gap`) and `1e-10` (`MIPGapAbs`), respectively. The absolute gap
matters near zero. Backends can pick different solutions within the tolerance or
break ties differently. That can change the next stage's inputs.

At `time_limit`, the solver returns its best feasible solution if it found one.
The limit applies to each model. Global can solve two models when port capacity
falls short, and reports when it used a solution from an early stop. Its gap
applies to a model objective that includes penalties for missing ports. Its
reported wire length counts only wires that reach a target.

With `threads = 0`, the bundled HiGHS uses the physical cores available to the
process, and Gurobi selects its own count. Thread counts and time limits can
change the solution. Use a fixed thread count and leave `time_limit` at `0.0`
for more comparable runs.

HiGHS supports concurrent solves from separate calling threads. A callback
cannot start a nested solve. To change the thread count on a calling thread, let
any other active solves in MQT SCPD finish first.

## `[stages.corridor]`

| Key              | Default | Meaning                                                       |
| ---------------- | ------- | ------------------------------------------------------------- |
| `router`         | `""`    | The implementation of the step; empty takes `partition-astar` |
| `rounds`         | `12`    | Maximum number of routing sweeps; at least one                |
| `max_relaxation` | `4`     | Maximum number of connections to remove per reroute attempt   |

Corridor alternates forward and backward sweeps. It can remove routes to make
room and raises the cost of occupied slots for later sweeps. The stage keeps the
round with the fewest unrouted connections. Sweeps stop when every connection
with a partition assigned to each endpoint has a route. Corridor then tries the
remaining connections using free slots only. It reports a `free slots` entry if
that pass routes a connection.

With fewer than two connections, Corridor uses zero relaxation. Otherwise, it
caps `max_relaxation` at half the number of other connections, rounded down,
with a minimum cap of one. Set `max_relaxation = 0` to disable route removal and
slot cost increases.

Corridor checks wire intersections with straight segments inside each partition.
This check is exact for convex partitions. Routing can leave a connection
unrouted even if a feasible route exists.

## `[stages.detail]`

| Key                      | Default | Meaning                                                                                    |
| ------------------------ | ------- | ------------------------------------------------------------------------------------------ |
| `router`                 | `""`    | The implementation of the step; empty takes `pixel-astar`                                  |
| `corridor_spacings`      | `4`     | How far a wire may move to either side of its path, in wire spacings; at least a cell      |
| `rounds`                 | `30`    | Maximum number of sweeps under the clearance rule and of seed swaps per wire; at least one |
| `max_relaxation`         | `30`    | Maximum displaced wires per whole-wire seed attempt and releases per sweep direction       |
| `obstacle_penalty_reach` | `185.0` | How far the cost of running beside an obstacle reaches, in layout units; `0` turns it off  |
| `obstacle_penalty`       | `10`    | Peak obstacle cost in axial steps, at most 255                                             |
| `orderings`              | `16`    | How many orders of the pieces of one partition the seed tries                              |

Detail draws every wire as a path of eight-connected cells on the detail grid.
Each routed ring wire starts and ends at the cell centers stored by Corridor.
Detail can move internal crossings to nearby free cells. No two wires share a
cell or cross. It first draws a seed: each corridor is cut at its crossings into
one piece per partition, and each piece is searched inside its partition. Detail
tries up to `orderings` orders of the pieces of a partition and keeps the order
that draws the most pieces. It moves the wires in the way of a piece without a
path, in at most `rounds` swaps per wire. It searches a wire without a path
again from end to end and moves at most `max_relaxation` wires in its way. The
wires of the inner circuit have no corridor. Detail searches them last, over the
space that the ring leaves.

Detail checks the distance between the cells of different wires, including wires
of the inner circuit. On the detail grid, the clearance is one cell less than
the cells that `min_wire_spacing` spans, rounded up. This discrete check can
accept a distance smaller than `min_wire_spacing` in layout units. Detail sweeps
the wires forward and backward and routes again each wire that comes too close
to another, inside a band of `corridor_spacings` wire spacings around its path.
The band is at least one cell wide. A wire without a path there releases up to
`max_relaxation` neighbors per direction in the wire list, first along the sweep
and then against it. Each release starts another search in the same band. The
router releases each neighbor at most once per attempt. Sweeps stop when every
wire keeps the clearance.

Detail does not hold `min_obstacle_spacing` as a rule. The obstacle cost of
`obstacle_penalty` and `obstacle_penalty_reach` keeps wires away from the
artwork, but a wire may still run within `min_obstacle_spacing` of it, and
Detail does not count this as a failure. On the detail grid,
`min_obstacle_spacing` is usually less than one cell: on the benchmark chips, a
spacing of 25 meets cells of 19 to 40 layout units, which is 0.6 to 1.3 cells. A
blocked band that thin depends on where an artwork edge falls between two cell
centers, and it closes narrow passages that a wire needs. The artwork itself is
rasterized on the same coarse grid: a cell is blocked when its center lies
inside a polygon. So an edge of the artwork lies somewhere between the center of
the last blocked cell and the center of the first free cell, and the grid places
it no more exactly than one cell.

Detail counts a failure for each routed corridor or inner connection with a
source that Detail cannot draw. It also counts each wire that comes within the
clearance of another wire. An unrouted corridor gets an empty path and counts as
a Corridor failure.

## `[run]`

| Key          | Default | Meaning                                                                                             |
| ------------ | ------- | --------------------------------------------------------------------------------------------------- |
| `stop_after` | `""`    | The last step of a run: `capacity`, `global`, `assign`, `corridor` or `detail`; empty runs them all |

`mqt-scpd list-algorithms` names the implementations that a build ships for each
step. `--stop-after` replaces `stop_after` for one run.
