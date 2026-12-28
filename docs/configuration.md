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
`target_resonator_length` and `resonator_length_tolerance`. Final uses
`target_resonator_length` for the meander of a resonator and for the place of
its coupler. Final draws every bend with a radius of five router cells, and
`plan` and `doctor` reject a `min_bend_radius` larger than the smallest bend
radius on the resolved grid. Once the couplers are in, Final uses
`resonator_length_tolerance`: it refuses a coupler that leaves a resonator
longer than the target by more, and it calls a resonator short that misses the
target by more.

## `[grid]`

The capacity step cuts the chip into a coarse capacity grid, and each capacity
cell into a finer detail grid. The Final step routes on a router grid of its own
over the same box, set in `[stages.final]`.

| Key                | Default | Meaning                                                                                                                   |
| ------------------ | ------- | ------------------------------------------------------------------------------------------------------------------------- |
| `capacity_cells_x` | `50`    | The cells of the capacity grid across the width of the chip; at least two                                                 |
| `capacity_cells_y` | `0`     | The cells of the capacity grid across the height of the chip; `0` takes the aspect ratio, any other value is at least two |
| `detail_factor`    | `30`    | The detail cells per capacity cell along each axis; at least one                                                          |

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

## `[stages.final]`

| Key                             | Default   | Meaning                                                                                                                             |
| ------------------------------- | --------- | ----------------------------------------------------------------------------------------------------------------------------------- |
| `router`                        | `""`      | The implementation of the step; empty takes `dubins`                                                                                |
| `corridor_spacings`             | `11`      | How far a wire of the ring may move to either side of its way, in wire spacings                                                     |
| `inner_corridor_spacings`       | `11`      | How far a wire of the inner circuit may move to either side of its way, in wire spacings                                            |
| `rounds`                        | `30`      | Maximum number of sweeps over the wires of the ring; at least one                                                                   |
| `inner_rounds`                  | `4`       | Maximum number of sweeps over the wires of the inner circuit; at least one                                                          |
| `max_relaxation`                | `6`       | Maximum number of levels of the relaxation in each direction; `0` turns it off; at most 1000, and the disc limit below may set less |
| `bend_penalty_norm`             | `2.5`     | The price of one eighth turn, as a share of the width plus the height of the router grid; at most 65535 after scaling; not negative |
| `wire_proximity_penalty_norm`   | `0.00125` | Maximum penalty for leaving the lane or approaching a wall, as the same share, at most 127 after scaling; not negative              |
| `static_proximity_penalty_norm` | `0.00033` | The price of a cell next to the artwork, as the same share, at most 127 after scaling; not negative                                 |
| `obstacle_penalty_reach`        | `100.0`   | How far the price of running next to the artwork reaches, in layout units; `0` turns it off                                         |
| `length_point_clearance`        | `400.0`   | How far a ring neighbor keeps away from the length point of a resonator, in layout units; `0` turns it off                          |
| `length_point_band`             | `0.1`     | How far a length point reaches along its resonator, as a share of `target_resonator_length`; from 0 to 1                            |
| `length_point_price`            | `48`      | Penalty near a length point during recovery and refinement retries; at most 4000                                                    |
| `length_point_pairs`            | `2`       | How many ring neighbors to each side a priced length point holds off; at least one                                                  |
| `coupler_length`                | `200.0`   | The length of the coupler body along the feedline, in layout units; positive                                                        |
| `coupler_height`                | `26.0`    | The height of the coupler body across the feedline, in layout units; positive                                                       |
| `coupler_bias`                  | `0.98`    | The share of `target_resonator_length` that the coupler leaves between itself and the qubit; from 0.5 to 1                          |
| `router_cell_size`              | `10.0`    | The cell size of the router grid, in layout units; positive                                                                         |
| `router_grid_snap`              | `50.0`    | The pitch of the lattice that the router grid lies on, in layout units; `0` or a whole multiple of `router_cell_size`               |
| `refinement_rounds`             | `5`       | Number of refinement sweeps over the ring; `0` turns refinement off                                                                 |
| `refinement_corridor_spacings`  | `6`       | Width of the refinement band on each side of the path, in wire spacings; at least one                                               |
| `refinement_fence_pairs`        | `3`       | Number of ring neighbors on each side that fence the refinement search; at least one                                                |
| `coupler_max_shortfall`         | `0.3`     | The share of `target_resonator_length` that the feedline insertion may leave a resonator short by; from 0 to 1                      |
| `coupler_shift`                 | `200.0`   | How far the feedline insertion moves a merged pair of couplers off the middle between their resonators, in layout units             |
| `coupler_jog`                   | `200.0`   | The straight of the second quarter turn of a jog of a coupler lead, in layout units; `0` offers no jog                              |
| `threads`                       | `0`       | How many processes the feedline insertion and the repair trials run at once; `0` takes the available cores; at most 64              |

Final draws every wire as a sequence of moves with a bend radius of five router
cells, on the router grid of `router_cell_size` layout units. With snapping
enabled and `router_cell_size = 10.0`, a bend radius is 50 layout units and
`min_wire_spacing = 185.0` spans 19 cells. The bend radius is a property of the
move set, so a chip whose `min_bend_radius` is larger than five router cells
needs a larger `router_cell_size`. `plan` and `doctor` reject such a chip. With
snapping disabled, rectangular cells scale a turn into an ellipse. For cell
sides `a <= b`, its smallest radius is `5 * a * a / b`. They also reject a
penalty that comes to more than its limit on the router grid of the chip, and a
`max_relaxation` and `length_point_clearance` whose priced discs hold more than
16 million cells together. With `min_wire_spacing = 185.0` on cells of 10 layout
units, this limit allows a `max_relaxation` of at most 33. They also reject an
`obstacle_penalty_reach`, `length_point_clearance`, `coupler_length`,
`coupler_height`, `coupler_shift` or `coupler_jog` that spans more router cells
than the width plus the height of the router grid. The search for a merged pair
checks every second cell along each axis within `coupler_shift`. The estimated
number of offsets must not exceed 16 million.

The router grid holds the obstacle spacing as a closed band around the artwork,
and an approach band one wire spacing wide in front of every routable port, as
long as `min_straight_length`. A wire leaves its source on a straight run of
that length, except a resonator, which is fed on the segment between two
launchers. The band also reaches back behind the port, three times
`min_straight_length` and six times for a conventional port, until the
feedline-constrained routing opens that part. Behind a conventional port that
stands on an island of artwork in front of its component, the router grid closes
the gap between island and component, so that no wire runs around the island. A
port whose cell lies just in front of its island stands on the island too.

A launcher feed can start on pad artwork. Its mandatory straight run must reach
a free cell and then stay clear of obstacles. The input describes artwork as
polygons without port ownership, so this check uses the connected run of
occupied cells at the feed. A resonator can start at its assigned feed just
outside the launcher rectangle when the feed cell is clear of artwork and
keepout.

The limit of the router grid is 64,000,000 cells. The persistent grids take
about 85 bytes per cell, or 5.4 GB at the limit. Temporary storage and artifacts
add to peak memory. The 69q benchmark routes on about 29,000,000 cells.

Every wire starts on the path that Detail drew. Final runs in phases and keeps a
snapshot of each phase in its artifact. The first phase, `pre-feedline-routing`,
routes the wires before any feedline exists. It sweeps the wires of the inner
circuit for at most `inner_rounds` rounds, then the wires of the ring for at
most `rounds` rounds, forward and backward in turn. A pass ends early after four
rounds without fewer fails. Each wire gets a way of its own inside a band of
`corridor_spacings` (for the inner circuit `inner_corridor_spacings`) wire
spacings around the way it has. Its two neighbors in the ring, or in the inner
circuit, fence the search with the clearance around them. A wire without a way
releases one more ring neighbor at each of up to `max_relaxation` levels, along
the sweep, and searches again. At a level, leaving the lane between its two ring
neighbors costs `wire_proximity_penalty_norm`, and the released wires cost one
clearance more per level around them. A wire that found no way in the round
before also releases both ring neighbors at once and then tries up to
`max_relaxation` levels round the ring against the sweep. The levels stop at the
last other wire of the ring. `max_relaxation = 0` turns the relaxation off. When
no level finds a way, every released wire goes back to what it was.

A resonator gets a meander where its way is shorter than
`target_resonator_length`; a way without room for the meander counts as no way.
The meander stays inside the box that the straight runs of the launchers leave
open, behind the place where the coupler of `coupler_length` by `coupler_height`
goes in later. In the ring, the length point of each resonator neighbor is
closed to the search by `length_point_clearance`: the stretch of the resonator
where the way left to the qubit lies within `length_point_band` of the target
length. The wires that the ring leaves without a way are searched once more with
the length points priced at up to `length_point_price` instead of closed, for
`length_point_pairs` ring neighbors to each side.

The optional `pre-feedline-refinement` phase centers routed ring wires in the
space available to them. It alternates forward and backward sweeps for
`refinement_rounds` rounds. Set this to `0` to turn the phase off; the artifact
then holds no snapshot of it.

Each search stays within `refinement_corridor_spacings` wire spacings of the
current path. The nearest `refinement_fence_pairs` neighbors on each side, the
artwork and the two adjacent length points limit the open space. The penalty is
zero at local maxima of the distance to a wall and rises toward the walls, up to
the limit set by `wire_proximity_penalty_norm`.

If the search fails and length points have both a clearance and a price, the
router retries with priced length points. If a short resonator still cannot fit
its meander, the router retries without the centering penalty.

Refinement keeps the old path if the new one would violate `min_wire_spacing` in
more cells or with a new wire. Below one cell of spacing, it also rejects paths
that increase the number of diagonal crossings or cross a new wire.

The third phase, `feedline-insertion`, puts a coupler on every resonator and
draws the feedline chains of the assignment through them. A coupler is a pad of
`coupler_length` by `coupler_height` with the feedline along its far edge. The
resonator leaves a corner of the near edge in a lead: a quarter turn and a
straight run of 140 layout units, or `min_straight_length` when that is longer,
and 50 layout units more. Where the lead ends, the resonator joins the rest of
its way. So the insertion cuts every resonator at the cell of its way where the
lead and the rest come closest to `target_resonator_length` times
`coupler_bias`. The pad lies a quarter turn off the heading of the nearest
launcher, turned by none, an eighth or a quarter to either side. The resonator
leaves either corner, and the lead may make a jog: a second quarter turn and a
straight run of `coupler_jog`. An option of a coupler is refused when what is
left of the resonator, its lead and jog included, is longer than the target
length and `resonator_length_tolerance`, or shorter than the target length by
more than `coupler_max_shortfall`. These two limits do not apply to a resonator
that feeds a bridge, whose length lies mostly in the wire beyond the bridge. An
option is also refused when its pad, its lead or the run of the feedline along
the pad meets the artwork or the approach of a port, and when its own resonator
touches the run of the feedline along the pad or the straight run off either end
of it. Two neighbors of a chain that no plain wire runs between get options
built as one unit. The link reserves a straight run at each pad and can turn by
an eighth or a quarter between them. The pair can move up to `coupler_shift`
from the midpoint between the two resonators. Such a pair starts on plain
options, and once it stands on a unit, it moves from unit to unit only.

The insertion then searches every chain on its own, greedily: in up to five
passes it weighs every option of every coupler of the chain, with the other
couplers as they stand, and takes the one that leaves the fewest edges without a
way, or the cheapest of those that tie. An option costs 10000 for every eighth
turn of the feedline edges to its two neighbors, the length of the edges in
router cells, the difference of their lengths, 20000 for a jog and 1000000 for
every edge through the box of a meander. A feedline edge keeps the clearance
from the other edges of its chain, the leads and pads of the couplers and the
run off every launcher but its own. Away from their leads it may run close
beside the resonators of the couplers, but not across them, and it may run
across every other wire and the edges of the other chains. It enters the box of
a meander only when it has no other way. The straight run off each end of an
edge may cross the pads and resonators of other couplers, but an edge whose
straight run meets the artwork, or the feedline of its own chain, has no way. A
pad avoids the pads of the other chains wherever another option fits. A chain
whose edges then run through the couplers or the terminal edges of a chain
before it, or whose pads lie on the pads of that chain, is searched again, for
up to three rounds. Last, every resonator is cut back to its coupler, and every
edge keeps the way the search found or is searched again where that way no
longer fits. The insertion does not count a crossing of two chains as a failure;
the feedline-constrained routing finds the two edges open.

In the Final artifact, the incoming edge includes the straight segment along the
far side of the coupler pad. If the chain starts at a termination, its first
edge includes the segment along the first pad. Consecutive routed edges share an
endpoint.

The insertion runs its searches in parallel, at most `threads` processes at
once. Each chain, and each chain that a round searches again, runs in its own
process. Within a chain, a coupler with at least 16 other options weighs them in
runs of at least eight consecutive options, each run in its own process. Every
process is a copy of the stage forked off the state it starts from, so it sees
no work of the other processes, and the stage takes the answers in a fixed
order. So the result and the report do not depend on `threads`. With
`threads = 0`, the insertion takes the performance cores on macOS and, on Linux,
the cores that the process may run on. On Windows, which has no fork, the
searches run one after the other.

Once the couplers are in, a resonator runs from its coupler to its qubit, and it
is short when it is shorter than `target_resonator_length` by more than
`resonator_length_tolerance`. The lead or the pad of a coupler can come within
`min_wire_spacing` of another wire, the lead can join the rest of its resonator
at a sharp corner, and the feedline edges cross the wires that run between two
couplers. The phase reports such wires as `open`, and it counts as bad the wires
that the pre-feedline phases leave without a usable way, the feedline edges
without a way and the couplers whose pad overlaps the pad of another coupler. A
resonator that no coupler option fits keeps its way and gets no coupler; like a
short resonator, it is no failure. The phase reports how many resonators have a
coupler as `couplers`.

The fourth phase, `feedline-constrained-routing`, draws every wire again under
the feedline chains, and its verdicts are the result of the stage. A feedline
edge from a launcher to a coupler, or from a coupler to a launcher, is a
terminal edge; the other edges run between two couplers. The phase routes the
ring in up to `rounds` sweeps with `max_relaxation` levels, as the first phase
does. The ring now holds the terminal edges too: the edge that arrives at a
coupler comes right before the resonator of the coupler, and the edge that
leaves it comes right after. The edge of a chain without a coupler runs from
launcher to launcher and comes after the ring. The inner circuit follows in up
to `inner_rounds` sweeps. The edges between couplers keep the ways of the
insertion. The approach bands open behind the ports when the phase starts.

At a level of the relaxation, the lane of a wire runs between the nearest ways
that bound its room. A feedline edge runs across the ring and a resonator is a
wire to get past, so the lane passes them and runs along the next plain wire
beyond. Each released wire costs `wire_proximity_penalty_norm` within one
clearance around it. On its far side from the wire, the price rises from that
figure to three times it at three clearances. The approaches of the wires around
cost nothing extra. The searches keep these rules:

- A resonator crosses no edge between couplers. The copper of those edges is
  closed to it, and every other edge keeps `min_wire_spacing` from it, except
  the edges of its own coupler, which it meets at the pad.
- A plain wire bridges the edge between the two couplers whose resonators stand
  on either side of it in the ring. It may cross that edge, and only that edge.
- Within `min_wire_spacing` of an edge between couplers, every move of a wire
  starts at a right angle to the edge. In the outer band of that zone, as wide
  as the bend radius, a wire may also turn toward the right angle. A wire may
  not cross an edge near a turn of the edge or within ten cells of an end of the
  edge. The rule does not bind the straight stubs at the ends of a wire.
- The run of a terminal edge at its coupler, and 50 layout units beyond it, are
  closed to every other wire. A terminal edge keeps `min_wire_spacing` from
  every resonator and does not cross the other edges of its chain.
- A pad of a coupler is closed to every wire but the feedline edges.
- The room within `min_wire_spacing` of every edge costs five times the wire
  proximity penalty.

A wire is open when it comes within `min_wire_spacing` of another wire, or when
a feedline edge crosses another edge of its chain. A wire that crosses a
feedline edge off these rules is a `crossing` wire, and it is bad. A resonator
longer than `target_resonator_length` and `resonator_length_tolerance` is
`long`; like a short resonator, it is no failure.

When wires stay bad, a repair turns couplers to other options. The candidates
are the couplers of the bad resonators and edges, the couplers of the nearest
resonators on either side of a bad plain wire in the ring, the couplers near the
places where the bad wires fail, and the couplers of every edge that squeezes a
bad wire against the artwork. In each round the repair tries two options of
every candidate, those farthest from the bad wires first. A trial draws the
edges of the coupler again and routes the wires around it and the bad wires for
up to four sweeps. The edge into the coupler is drawn first, and it keeps
`min_wire_spacing` from the way that the insertion chose for the edge out of it.
In a trial, the straight run off an end of an edge may not touch the edges
between couplers that are drawn or the feedline along the pads of its chain. It
may touch the terminal edges, which the routing draws again, and the way of the
edge out of a turned coupler, which the trial draws again after the edge into
it. A trial whose edges find no way does not count. When the candidates run out
of options, the repair adds their chain neighbors, twice, and then the options
with a jog. A trial does better when it leaves fewer wires bad, or as many wires
bad and fewer wires with any verdict. Of the trials that do better, the repair
takes the best one that still does better when the whole ring is routed again,
and it tries at most 21 of them. It stops when no wire is bad or after 100
trials. The trials of one round run in parallel, at most `threads` processes at
once, each a copy of the stage forked off the same state. So the result and the
report do not depend on `threads`. On Windows the trials run one after the
other.

Final checks `min_wire_spacing` between the occupied cell centers of different
wires on the router grid. The check uses the smaller cell dimension to convert
the rule to cells. Continuous clearance between rendered curves requires a
separate layout check. It counts a failure for each wire without a way of its
own, each wire that comes within `min_wire_spacing` of another wire, each wire
that crosses a feedline edge off the crossing rule, and each wire that meets
itself. Two wires whose ends lie within the clearance of each other meet there,
and the rule does not bind within one and a half clearances of those ends. A
resonator is short when it stays shorter than `target_resonator_length`, or when
the way behind the place where it enters the coupler box is shorter than what
the coupler leaves to the qubit. It is a verdict of its own, not a failure.

## `[run]`

| Key          | Default | Meaning                                                                                                      |
| ------------ | ------- | ------------------------------------------------------------------------------------------------------------ |
| `stop_after` | `""`    | The last step of a run: `capacity`, `global`, `assign`, `corridor`, `detail` or `final`; empty runs them all |

`mqt-scpd list-algorithms` names the implementations that a build ships for each
step. `--stop-after` replaces `stop_after` for one run.
