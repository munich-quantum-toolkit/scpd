<!-- Entries in each category are sorted by merge time, with the latest PRs appearing first. -->

# Changelog

All notable changes to this project will be documented in this file.

The format is based on a mixture of [Keep a Changelog] and [Common Changelog].
This project adheres to [Semantic Versioning], with the exception that minor
releases may include breaking changes.

## [Unreleased]

### Added

- ✨ Add `[stages.final] threads`, `0` (the performance cores) by default: the
  Final stage runs its costly parts as tasks at once, each in a copy of the
  stage forked off the state it starts from, at most `threads` at once with
  nested tasks sharing one budget (a make-style jobserver,
  `mqt-scpd/pipeline/Forked.hpp`), and the answers taken in a fixed order, so
  the result never depends on `threads`. The chains of the coupler insertion
  (prefix A* and greedy) are solved at once against the chip before the
  insertion, and a chain that meets one before it is solved again as it would be
  after it — on the 14 benchmarks the prefix A* comes out byte-identical to the
  chains one after the other; the end options, the segments and the combinations
  of the global SAT search run at once, the first SAT combination in its order
  winning as before; the greedy weighs the options of a coupler and its escape
  pairs in runs at once; the blind repair takes its workers from `threads`
  (`greedy_repair_workers = 0`, the new default). Add `ripup_schedule` and
  `refinement_schedule`, `"feedline-blocks"` by default: after the insertion the
  feedline routing and its refinement run in blocks of the ring, the even blocks
  at once and then the odd (`block_size`), each block swept wire by wire, a wire
  a block drew into another's room drawn again, and the two phases run again
  wire by wire when they leave a bad wire; before the insertion everything runs
  wire by wire as ever, and under the greedy the feedline routing does too.
  `"blocks"` runs the routing and the refinement before the insertion in blocks
  as well, and `"levels"` searches the relaxation levels of a costly wire at
  once. The 14 benchmarks end on the bad wires they ended on before; the A*
  total goes from 1993 s to 1199 s on 8 cores (69q 718 s to 406 s), the greedy
  total from 2416 s to 1665 s ([#XXX]) ([**@FeldmeierMichael**])
- ✨ Add `[stages.final] capacity_cdt_world`, `true` by default together with
  `capacity_cdt`: the bottlenecks of every capacity pass of the coupler
  insertion come from one constrained Delaunay triangulation kept over the
  insertion — the border and the artwork triangulated once, every other wall
  an object inserted into a cached state, the state of a pass built from the
  cached state whose objects are the largest subset of its own (or from the
  common part with the sibling that shares most), so that a pass inserts the
  few objects that differ from the last; the gates of a state are canonical
  (the same objects give the same gates however the state was built), the
  vertex a crossing of two constraints adds is put exactly onto the row or
  column of the constraint being inserted (`CDT_ENABLE_CALLBACK_HANDLER`), and
  the triangulation's set of constraint edges is a flat open-addressing table
  (`cmake/PatchCdt.cmake` on the fetched CDT sources). The gates step of a
  pass takes 1.2–2.4 ms on the benchmark chips (4q to 45q_dense) against
  1.8–7.6 ms with the profiles and the windowed triangulation, with no pass
  refused; `MQT_SCPD_CDT_REPLAY=<file>` writes the world's inputs and the
  objects of every pass for the replay benchmark `CdtWorld.DISABLED_Replay`.
  `THIRD_PARTY_NOTICES.md` lists the libraries the build compiles in with
  their licenses and names the modification of CDT (MPL-2.0); the wheels'
  license expression gains `MPL-2.0` ([#XXX]) ([**@FeldmeierMichael**])
- ✨ Add `[stages.final] wire_launcher_guard`, `0` (off) by default: in every
  phase of the Final stage, the search of a plain wire that leaves an occupied
  launcher keeps
  off the straight run out of the border of the occupied launchers up to this
  many to either side, `min_straight_length` long for the nearest and
  `min_wire_spacing` longer for each one further out, so that the wires that
  leave there can still turn off the border; a launcher is occupied when a
  plain wire leaves it; `wire_launcher_turn_cells` (5) more cells keep
  room for the wire there to turn ([#XXX]) ([**@FeldmeierMichael**])
- ✨ Add `[stages.final] feedline_lattice_edges`, `0` (off) by default: a
  feedline edge between two couplers whose feedline ports lie on a lattice of
  that many steps per launcher pitch takes the lattice way with the fewest
  bends, the shortest of those, drawn in a band round it, or no way at all;
  with `feedline_lattice_direct` the way is drawn straight off its points, an
  arc of the primitives at every turn ([#XXX]) ([**@FeldmeierMichael**])
- ✨ Add `[stages.final] coupler_grid_options`, `0` (off) by default: a lattice
  of that many steps per launcher pitch, laid on the launchers, gives every
  coupler further options, each plain option moved so that its feedline lies
  on the lattice, the middle of its feedline ports on the middle of a lattice
  edge or, for a pad along a diagonal, of a lattice cell, near the resonator's
  way, its lead joined to the way there, kept when the resonator measures at least the target length less
  `length_point_band_percent`; with `coupler_grid_only` a coupler keeps its
  grid options alone, unless none fits it ([#XXX]) ([**@FeldmeierMichael**])
- ✨ Add `[stages.final] capacity_own_run_bonus`, off by default: on, a gate of
  the capacity check with an end on a wire's own port run holds that wire half a
  clearance more where the wire leaves the run straight through the gate
  ([#XXX]) ([**@FeldmeierMichael**])
- ✨ Add `[stages.final] feedline_meander_relaxation`, on by default: off, a
  resonator whose way has no room for its meander keeps the way it found and
  lets no neighbour go in the feedline routing, while `meander_relaxation` still
  decides before the feedlines ([#XXX]) ([**@FeldmeierMichael**])
- ✨ Add `[stages.final] meander_ripup_alternatives`, `0` (off) by default: when
  a wire of a Final sweep finds no way after the ring neighbour drawn just
  before it put a new meander into its way, the sweep moves the neighbour's
  meander to up to this many other placements and draws the wire again after
  each move; when none helps, it draws the wire with the neighbour's meander
  taken out and gives the neighbour a new meander beside the wire's new way.
  `insertMeander` builds these placements on request
  (`MeanderOptions::alternatives`) ([#XXX]) ([**@FeldmeierMichael**])
- ✨ Add `[stages.final] exact_wire_clearance`, off by default: the clearance
  disc a wire of the Final stage closes around its cells holds only the cells
  within `min_wire_spacing` itself, not the cells within the rule rounded up to
  whole cells, so two parallel wires along an axis may run nineteen router cells
  apart instead of twenty, as the design-rule check allows
  (`grid::stencilOf`) ([#XXX]) ([**@FeldmeierMichael**])
- ✨ Add `[stages.final] coupler_merge`, on by default: two neighbouring
  couplers of a chain whose edge no plain wire must cross offer only merged
  options, both pads as one unit linked by `min_straight_length` straight or
  with an eighth or a quarter turn, placed between the two resonators so that
  neither exceeds its target length; the searches let an option stand only
  beside its partner ([#XXX]) ([**@FeldmeierMichael**])
- ✨ Add `[stages.final] edge_launcher_guard`, on by default: a chain's launcher
  keeps a straight run one clearance longer against the chain's own edges for
  every launcher that lies along the border between it and the place where the
  end coupler's resonator reaches its target length, so that the other edges
  cannot shut its terminal edge and the free wires beside it in; the coupler tab
  draws it as the layer "launcher guard" ([#XXX]) ([**@FeldmeierMichael**])
- ✨ Add `[stages.final] local_ring_order`, on by default: a local check keeps
  the wires in their ring order, so that a wire passes a gate between the ends
  of two wires of the ring only when it lies between them, and no longer rounds
  the back of its feedline into the partition its neighbours end in ([#XXX])
  ([**@FeldmeierMichael**])
- ✨ Add the button "Rip up and reroute feedline C" to the coupler tab of a
  feedline on the coupler server: `POST /reroute?chain=C` reroutes the
  feedline's wires and the free wires beside it alone on the options it stands
  on, as the local benchmark does, puts the chip back and draws the ways
  (`CouplerSession.local_reroute`) ([#XXX]) ([**@FeldmeierMichael**])
- ✨ Add `[stages.final] chain_end_blacklist` and `chain_slot_blacklist`, on by
  default: under the capacity rule the chain search blacklists the pairs of
  options at an end of a chain whose refused step closed only wires of that end,
  and the pairs whose edge got fewer crossing slots than wires must cross it,
  and drops a later step on a blacklisted pair unrouted and unchecked ([#XXX])
  ([**@FeldmeierMichael**])
- ✨ Add `[stages.final] coupler_copy_cells`: eight copies of every plain
  coupler option, moved by that many cells on each axis, each with its lead
  joined to the nearest cell of the resonator's way and refused when the
  resonator is then too long or too short; they replace the jogs and open as the
  jogs do ([#XXX]) ([**@FeldmeierMichael**])
- ✨ Add `[stages.final] coupler_line_options`: options whose feedline ports lie
  on a line of their chain, the chord of their neighbours or the line that fits
  the whole chain, turned to the nearest of the eight headings ([#XXX])
  ([**@FeldmeierMichael**])
- ✨ Add `[stages.final] chain_search`: `bidirectional` searches the options of
  a chain from its last waypoint as well and lays the run of a prefix and a
  suffix that meet again from the front; `astar`, the default, searches from the
  front alone ([#XXX]) ([**@FeldmeierMichael**])
- ✨ Place a coupler option by hand on the coupler server: `POST /place` and the
  "Place an option" button of the coupler tab build an option centred on the
  cell clicked, cut the resonator at its nearest cell, put the coupler on it and
  check the feedline and the chip again (`CouplerSession.add_option`) ([#XXX])
  ([**@FeldmeierMichael**])
- ✨ Add `[stages.final] coupler_option_extension`: centred coupler options,
  with the pad's centre on the resonator's way at the place nearest the target
  length and at each listed number of cells further along it, toward the qubit,
  for every allowed offset; `0,20` adds them at the place and twenty cells
  further on, and empty adds none. The plain options stay as they are, and
  `coupler_max_shortfall` does not refuse the centred ones. The chain search
  opens a coupler's centred options only when no run reaches past it with its
  jogs open, or when `chain_rule_refusals` stops it ([#XXX])
  ([**@FeldmeierMichael**])
- ✨ Add `[stages.final] jog_options`: the jogs a coupler option may take in
  front of the pad, as a comma list of lengths in cells, each tried turned to
  either side; empty takes the one jog of 20 cells, as before ([#XXX])
  ([**@FeldmeierMichael**])
- ✨ Add `[stages.final] meander_relaxation` (on by default): a resonator whose
  way has no room for its meander goes into the relaxation, as a wire with no
  way does, and keeps its short way when no level finds one long enough ([#XXX])
  ([**@FeldmeierMichael**])
- ✨ Add the routing stages ([#XXX]) ([**@FeldmeierMichael**]):
  - The Detail stage draws every corridor as a path of cells on the detail grid,
    with an eight-connected search inside the corridor.
  - The Final stage draws every wire as curvature-constrained copper on the
    router grid, inserts the couplers, routes the feedline chains and refines
    them, in five phases: `pre-feedline-routing`, `pre-feedline-refinement`,
    `feedline-insertion`, `feedline-constrained-routing` and
    `feedline-constrained-refinement`. Each phase leaves a snapshot in the
    artifact, and `[run] stop_after` and `--stop-after` take a phase as well as
    a step.
  - The coupler insertion checks every chain of feedline edges against a
    capacity graph of the free space, with the wires of its feedline and the
    free wires beside them, judges the whole chip by the crossing slots of its
    feedline edges, and searches a globally satisfiable state over the chains
    when the chip is not. `[stages.final] capacity_check` turns the check off.
  - Every resonator reaches its target length in every phase: the meander takes
    several loops where one does not fit, the cheapest placement, and a loop
    along the other diagonal only as the last resort; before the couplers it
    stays inside the coupler box and the feedline edges keep out of it; the
    coupler leaves `coupler_bias` (0.98) times the target; and a resonator
    through a bridge carries its length beyond the bridge.
  - `[stages.detail]` and `[stages.final]` hold the parameters of the two
    stages; `docs/routing.md` describes the stages and `docs/configuration.md`
    every key.
  - Both stages report as the planning stages do: the Detail stage one entry per
    round and its result, the Final stage one entry per phase and a result that
    counts every wire, with the wires without a usable way as its fails and the
    resonators off their length as figures beside them;
    `docs/terminal_output.md` shows the two blocks.
- ✨ Add `[debug]`, a configuration section that names the debug pages a run
  writes under `<run>/debug`, and `mqt-scpd plan -d`, which turns every page on
  ([#XXX]) ([**@FeldmeierMichael**]):
  - A dashboard per routing phase, the coupler options with the capacity graph,
    every step check of the chain search and the course of the global SAT
    search, linked from `index.html`. The Final stage records what the pages
    need as JSON, one record at a time, and writes no file itself.
  - `mqt-scpd debug <run>` builds the pages again from the records, and
    `mqt-scpd debug <run> --serve` serves the capacity graph on a local page
    whose tab moves a coupler to another of its options.
  - `global_sat` records every chain state that the global SAT search checks
    locally, the committed state of each chain first, with its options, its
    moved couplers and the check that found it SAT.
  - The coupler session takes `debug` and records its own run to the end of the
    coupler insertion; `chains()` lists every chain, and `local_check()` runs
    the two local checks of the search on a chain with its couplers on given
    options.
  - The local SAT page is a dashboard of the feedlines, a card per feedline. A
    feedline is SAT when a step check of the chain search at its last edge is
    SAT. Its card lists per edge the SAT options, or the UNSAT options of an
    edge with none, each with a link to the step check that the coupler
    session's `step_check()` rebuilds (`/graph?step=`), and below them the
    states the global search checked. The global SAT page lists every
    combination the search checked, and each state number links to its row on
    the local SAT page.
  - `mqt-scpd debug <run> --serve` serves both dashboards at `/sat` and
    `/global`, from the session's own run: a link opens the graph of a state's
    local check or a combination's whole-chip check and says when the verdict
    differs from the record, and another puts a feedline on the state's options.
    After every move the server checks the moved feedlines locally and the chip
    as a whole; the coupler tab shows the three verdicts and can undo, reset to
    the commit and check every feedline.
  - The coupler tab lists every option of a coupler with why the chain search
    closed it and what its step checks found, and every candidate the option
    generator refused, with the reason; `couplers()` and the `coupler-options`
    record carry the reasons, and a `step-skip` record names the steps the chain
    search dropped without a step check.
  - `mqt-scpd debug <run> --serve` answers from the first second: it builds the
    session on a thread of its own, `/status.json` says how far the stage is,
    and `/sat` and `/global` show the records so far under a progress bar and
    fill in as the records come.
- ✅ Add the local and the global SAT benchmark, which measure how well the
  capacity check of the coupler insertion predicts the feedline routing; the
  coupler session's `compare_locally` is their entry, and
  `uvx nox -s sat_benchmarks` runs them ([#XXX]) ([**@FeldmeierMichael**])
- ✨ Add `mqt-scpd sat-bench {local|global} <run>`, which runs a SAT benchmark
  on a run directory and writes its table and page to `<run>/sat-bench`; the
  global benchmark takes the local table of the same runs, and
  `mqt-scpd debug <run> --serve` serves both pages at `/bench/local` and
  `/bench/global`, with links to the check and the routed ways of every case
  ([#XXX]) ([**@FeldmeierMichael**])
- ✨ Add `mqt-scpd drc`, which checks a finished run against the design rules
  and writes `drc.json` beside the artifacts ([#XXX]) ([**@FeldmeierMichael**])
- 🎨 Draw the routing stages with `plot` and `render` ([#XXX])
  ([**@FeldmeierMichael**]):
  - Every wire is a coplanar waveguide in the colors of the figures: the plain
    wires and the feedline edges gray and the resonators light, with the room
    every wire keeps as a translucent band and the couplers as pads.
  - Every wire of the Final stage runs into its ports, over the straight
    approach that the stage keeps clear in front of each port.
  - In the two phases that route under the feedline constraints, and in the end
    state, an air bridge stands where a wire crosses a feedline edge between two
    couplers: a translucent deck on two posts, so that the feedline under it
    stays visible.
  - The wires the Final stage left failing and the resonators off their length
    are marked on layers of their own and counted in the legend.
  - `--phase` draws the snapshot of one phase of the Final stage; the GDS
    carries every phase on a layer of its own.
- 📝 Add a configuration reference that lists every key of `config.toml` with
  its default and meaning ([#140]) ([**@FeldmeierMichael**])
- ✨ Add `mqt-scpd plan`, which runs the planning steps into a run directory
  ([#140]) ([**@FeldmeierMichael**]):
  - `--stop-after` and `[run] stop_after` end a run after a step.
  - `--stage` runs one step again on the copies that the run carries. It refuses
    the step when the chip or a configuration section that an earlier step read
    has changed since that step.
  - `-v`, `-vv` and `-vvv` show the steps, the items and the log of HiGHS.
  - A run prints one block per stage in the format of `docs/terminal_output.md`.
    On a terminal, each block has a live progress line, which `--no-progress`
    turns off.
- ✨ Add `list-algorithms`, and `--stage` and `--run-dir` of `plot` and `render`
  for the planning stages ([#140]) ([**@FeldmeierMichael**]):
  - `plot` and `render` refuse an artifact whose inputs have changed since its
    step, and `inspect` prints such an artifact after a warning.
  - The assign and corridor pictures show the feedline chains.
- 🎨 Draw `plot` pictures like a mask in a layout tool ([#140])
  ([**@FeldmeierMichael**]):
  - Metal is hatched and has an inner contour on a light substrate. A picture
    has a millimeter grid, rulers, corner marks, a scale bar and a caption.
  - Every port is one red marker. Feedlines run in horizontal and vertical steps
    in one color. Corridors are solid dark lines that run on into their target
    port along its direction, with rounded turns.
  - A picture opened on its own has a panel that shows and hides each layer.
  - The capacity picture shows the partition borders. No picture shows the
    gates, the port keep-out or the capacity chains.
  - `plot` and `render` draw a partition border along its cell edges. `plot`
    straightens the staircase of a slanted border.
  - Every planning picture shows the blocked cells of the grid in dark gray
    under the artwork, without strips of free cells too thin to block. The
    capacity, assign and corridor pictures leave out the borders of the
    partitions that the artwork closes in, and shade every partition in a light
    gray that differs from its neighbors.
  - The assign and corridor pictures show the inner wires on the lattice edges
    that the global step selected.
  - The assign picture draws its chords as thick black dashes and leaves out the
    ring of its ports.
- ✨ Add the planning stages. The Capacity stage partitions the free space at
  its bottlenecks, one at the narrowest stretch of each corridor along a grid
  axis or a diagonal, and budgets the wires of every capacity chain. The Global
  stage solves the inner circuit as a mixed-integer program on Hanan lattices.
  Every inner wire leaves through a bridge to the ring. The Global stage counts
  as a fail an inner port that no wire of the circuit reaches, a ring port that
  the gates of its chain have no room for, and a ring port without a bridge that
  its chain does not carry to a launcher. The Assignment stage assigns the ring
  ports to launchers and feedline chains with an integer program, and feeds no
  two of them at one point. The Corridor stage routes every connection through
  the partitions over the border slots inside the launcher ring, which are the
  slots that the Capacity stage budgets. It keeps the crossings of two wires one
  crossing pitch apart. The stages write the artifacts `01-capacity.fb` to
  `04-corridor.fb`. They refuse a detail grid of more than 25,000,000 cells, a
  chip on which the targets of two ports lie on one detail cell, and two ports
  of one capacity chain that can carry an inner wire where the points
  `[design_rules] min_straight_length` in front of them coincide ([#140])
  ([**@FeldmeierMichael**])
- ✨ Add `MQT::ScpdMilp`: a linear model, the HiGHS backend with a progress and
  log observer, MPS output, and the choice of the backend through
  `[stages.solver] backend` or `SCPD_SOLVER`: HiGHS by default, and Gurobi
  through an installed and licensed `gurobipy` when the backend is `gurobi`.
  `[stages.solver] threads` sets the threads of a solve, and both backends
  report the bound, the gap and the node count of a solve ([#140])
  ([**@FeldmeierMichael**])
- ➕ Add the C++ dependencies HiGHS 1.11.0, linked static, and the header-only
  Boost.Polygon and Boost.Config of Boost 1.89.0, all fetched at configure time,
  and the Python dependency `rich`. The wheel carries the licenses of HiGHS, its
  LP file reader, FlatBuffers and nlohmann/json, which its extension links in,
  and its license expression names Apache-2.0, BSL-1.0 and Zlib next to MIT
  ([#140]) ([**@FeldmeierMichael**])
- ✨ Add bridge pairs and components to the configuration: the `bridge_pair` and
  `component` patterns, the `[[ports.bridge_pairs]]` rules, the stage sections
  and `[run]` ([#140]) ([**@FeldmeierMichael**])
- ✨ Add the `--chip` option of `doctor`, `plot`, `render` and `plan`; without
  it, these commands read the `config.toml` of a run directory with the chip
  copy `00-chip.json` beside it ([#140]) ([**@FeldmeierMichael**])
- ✨ Add `MQT::ScpdRouting`: a curvature-constrained A* over eight-way Dubins
  move primitives, with a distance-field heuristic, a bucket queue whose memory
  is that of its largest search, one shared read-only obstacle mask and
  per-thread scratch, an orthogonal search for feedline crossings, the path
  geometry decoder, turns with exact grid endpoints and tangents at the minimum
  bend radius, the self-intersection check and the coupler dogleg with
  complete-candidate validation. Crossing-mask rebuilds preserve the previous
  state on allocation failure ([#134]) ([**@FeldmeierMichael**],
  [**@marcelwa**])
- ✨ Add `MQT::ScpdGrid`: grid metrics and the rule-to-cell conversion
  `cellsFor`, bit grids, obstacle rasterization with the keepout, the exact
  distance transform and the watershed, and add the grid coordinate types
  `DCoord` and `RCoord` to the geometry schema ([#134])
  ([**@FeldmeierMichael**])
- 📝 Document how to run MQT SCPD on the benchmark chips of
  [planar-superconducting-pd](https://github.com/cda-tum/planar-superconducting-pd),
  and check every chip against it in CI ([#111]) ([**@marcelwa**])
- ✨ Add the `mqt-scpd` command line with `doctor`, `plot`, `render` and
  `inspect`: the `config.toml` and chip loaders, the port-role classification,
  the layout SVG, the KLayout adapter and the JSON view of the artifacts, which
  the core renders from the schema's own type tables ([#111])
  ([**@FeldmeierMichael**])
- 👷 Fail CI when the committed schema-generated code is stale ([#98])
  ([**@FeldmeierMichael**])
- ✨ Add semantic validation of the data model in the core and a checked
  artifact read and write layer in C++ and Python ([#98])
  ([**@FeldmeierMichael**])
- ✨ Add the FlatBuffers schemas of the data model, the committed C++ and Python
  code generated from them, and the `nox -s schemas` session ([#98])
  ([**@FeldmeierMichael**])
- 🏗️ Split the core into the eight per-module CMake targets of the architecture
  ([#98]) ([**@FeldmeierMichael**])
- 🐍 Start building CPython 3.15 wheels ([#67]) ([**@denialhaag**])
- ✨ Set up the repository ([#1]) ([**@denialhaag**])

### Changed

- ⚡ Speed up the searches of the Final stage without changing what they draw.
  `routing::DubinsRouter` builds one record of eight bytes per cell from the
  distance field of every search (the field, the two proximity penalties and the
  orthogonal crossing rule of the cell) and reads nothing else while it expands;
  the records and the search scratch are indexed within the box of the corridor,
  so the memory a search touches lies close together; the way a wire already has
  prices an upper bound on its next search (`setIncumbent`), which drops every
  state that cannot beat it and finds the same way; and the state the next pop
  needs, the records of the cells its moves end on and the states they reach are
  loaded ahead of it. The distance field relaxes a cell away from the edge of
  the grid through fixed offsets in the records and reads the corridor only for
  a neighbour it has not reached yet. In a search without a turn bound, a state
  whose moves stay inside the grid skips the walk of the cell trie: the
  expansion reads the cells of every move at fixed offsets in the records, picks
  the moves that can improve their end states without a branch, and pushes them
  in the order the walk would, so the search expands the same states in the same
  order. The search scratch (`routing::SearchScratch`) holds a state in four
  bytes: its cost while the state is open, and once the search closes it, a top
  bit that marks it closed and the move that reached it in place of the cost,
  which the search no longer reads; one bit per state of the window says whether
  the search has reached it, so a state the search has not reached costs no read
  of the array and no array is cleared between searches: 32 bytes per cell where
  it was 64, and no stamp per state. The scratch and the cell records are backed
  by huge pages where the platform grants them on request
  (`grid::adviseHugePages`), which spares the large chips most of their misses
  of the translation lookaside buffer. A search whose target no move can end on,
  which used to cost the whole corridor at every heading, ends at once: a walk
  of a few thousand states backward from the target tells it before the search
  begins. The coupler insertion renders what is left of a resonator once per
  place, builds each pad of a merged unit once per move, hands out join
  candidates off a heap and clears its loop detector by stamp; the corridor
  builder walks its band over a byte map of the box, prices a room a row at a
  time and judges the meetings of its fences on squared distances. A pair round
  of the global SAT search searches the states of its two chain ends only as far
  as the order of its combinations needs them (`pipeline::tryPairRound`), and
  the search of one end option stops at the first run that the local check
  keeps. The open list of the search (`routing::BucketQueue`) moves a block of
  priorities from its coarse level to its fine level with one pass that links
  the entries of each priority into a list where they lie, not a push onto one
  vector per priority, and an entry of the open list packs the state, the move,
  the turns and the low bits of the priority into eight bytes, where it took
  sixteen: an entry that is not stale finds its cost in the record of its state;
  the expansion reads the static penalty of the current cell from the cell's
  record; and `grid::nearestBlocked` goes down the columns sixteen at a time, so
  the rows it reads and writes are whole cache lines. A fill of the wire
  proximity prices (`grid::PriceGrid`) rewrites only the tiles of 32 by 32 cells
  written since the fill before, and a second buffer keeps a second fill value,
  so a fill with the other value swaps the two buffers; the fill of a lane
  polygon takes the edges each row crosses from a table sorted by row. A
  capacity pass of the coupler insertion takes over the memory of the walls and
  the chambers of the pass before it, and `grid::chambersOfCached` writes only
  the chamber labels that change when the labels carry the number of its last
  call (`Chambers::serial`), and reads whether a cell has a refused step from a
  bit per cell. The slot check (`pipeline::slotCheck`) keeps its memory the size
  of the chip per thread, its crossing rule included, and clears only what the
  check before set (`routing::CrossingConstraints::build` clears only the blocks
  of 64 cells that it wrote before); it measures a cell of a slot only against
  the four steps of an edge around the cell where the step is whole, and looks
  into the room between two gates of a fan only from the first to the last
  crossing of each row. A wall of the capacity graph marks, at a cell one step
  from the cell before it, only the part of its disc that the disc before does
  not hold; the crossing stretches keep their crossing rule and their two grids
  from pass to pass and clear only the words that the pass before set; and the
  world of gates takes the cells of a wall in runs. The check of the wires in
  turn (`pipeline::checkInTurn`) measures the step from one gate to the next
  once per check and keeps the memory of its searches from wire to wire. The
  crossing exemption around a coupler comes from a disc of offsets worked out
  once per reach. The room price (`grid::priceRoom`) passes over each row of its
  box from the first open cell to the last, not over the whole row. The slot
  check, the gate filter (`grid::uncrossedBottlenecks`) and the corridor builder
  compare a distance with a bound by the squares of its legs where rounding
  cannot change the answer (`geometry::hypotAtMost`, `geometry::hypotBelow`) and
  pass over pairs whose boxes lie apart; the snap of shared gate ends looks only
  at the eight cells around an end, and the length of a polyline takes a step
  along an axis without a call to `std::hypot`. The corridor builder opens the
  band of its last walk again, without a walk, where the way, the reach and the
  closed cells of the box are the same (`pipeline::BandWalk`); the relaxation
  levels of a wire build its band up to nine times in a row. The feedline
  refinement prices the room around the chain edges once per search, after the
  room price. A wire closes the room of another wire only where the corridor is
  still open: the way is judged in stretches of 64 cells, a stretch whose box,
  grown by the reach of the disc, holds no open cell is left out
  (`grid::BitGrid::allSet`), and a cell far from where the two wires may meet
  closes its whole disc by its leading edges. Two ways are tested for a crossing
  only inside the box that their boxes share, with sorted keys in place of hash
  sets (`routing::pathsCross`). A meander is built cell by cell, and only up to
  the first cell it may not enter. The coupler insertion writes the corridor of
  a feedline edge inside the box of the edge only (`pipeline::writeEdgeBox`),
  and its chain search checks every step on one copy of the chip's wires. Where
  the build targets AVX-512 with VNNI, the expansion without the walk judges the
  moves of a state in the lanes of one vector, in the free search and in the
  orthogonal search: gathers read the records of the cells that the moves sweep
  and end on, and dot products of bytes add the static penalties of the swept
  cells; the orthogonal search tests the crossing rule on the same records. The
  lanes also keep the turn bounds of a free search (`setMaxTurns`,
  `setTurnLowerBound`), which the edge searches of the coupler insertion set, so
  those searches skip the walk too; a free search without a turn bound runs a
  loop that counts no turns. The push and the pop of the open list are inline,
  except for the scan to the next bucket that holds an entry, the refill from
  the coarse level and the growth of a bucket: a bucket is a stack of the
  queue's own, not a `std::vector`, whose push the compiler may make a call. The
  look-ahead of the open list (`routing::BucketQueue::peek`) finds the next pop
  in any bucket of the fine level, so the search loads the data of the next
  state ahead also where the bucket of the current state runs empty. The free
  search grows its distance field only as far as the moves of the states it
  expands read. The orthogonal search reads no distance, so it writes the record
  of every cell the field reaches in any order. The crossing rule of a cell
  comes from a table of 256 entries, one per mask of straight runs
  (`routing::CrossingConstraints::allowedHeadings`). The feedline phases keep
  the rising halo of a way they let go of (`pipeline::risingHaloOf`), so the
  next searches that let go of the same way use it again; one feature transform
  over the box of the halo gives its cells. The prices of a feedline edge go on
  only along the runs of the edge that come within reach of the box a search
  reads (`grid::forEachRunNear`). The room price runs its passes a row at a time
  and keeps its distances over the box alone, in 16 bits where they fit. The
  room of a wire is charged along runs of cells (`grid::DiscCover`), each cell
  once, without a stamp per cell. The coupler insertion builds the base walls
  and the CDT world of its capacity passes once, before the chain tasks fork, so
  that the tasks share them; the CDT world passes keep their object buffers from
  pass to pass, and a pass puts back only the words of the wall mask that the
  pass before drew. The test for a feedline wall near a port reads only the
  drawn cells, 64 at a time, and the raster view of the slot check reads the
  walls of 64 cells at once from its wall mask; a fan check sorts its port slots
  by row with a counting sort. `routing::renderedLength` walks a path once and
  keeps the lengths of its steps, so a step it has measured before costs no call
  to `std::hypot`. On one thread the Final stage of 9q goes from 39.7 s to 8.5
  s, 17q from 44.1 s to 11.8 s, 21q from 148.8 s to 33.9 s, 33q from 187 s to
  61.2 s, 45q from 419 s to 136 s, 57q from 473 s to 152 s and 69q from 1327 s
  to 442 s, with the same output byte for byte on every one of them ([#XXX])
  ([**@FeldmeierMichael**])
- ⚡ Add `[stages.final] refinement_band_margin`, `1` by default: after a wire's
  first refinement search of a pass, a refinement round searches the wire within
  twice its last move plus the margin, in wire spacings, and in the whole band
  again only when the way found reaches the edge of that narrower band or none
  is found. The room is priced on the whole band either way, so a wire that
  moves little, as most do after the first round, is searched in a fraction of
  its band at a fraction of the cost. Both refinements draw other ways than with
  the whole band; `0` keeps the whole band in every round ([#XXX])
  ([**@FeldmeierMichael**])
- 🔧 The `standing` local check of a chain and the window check of the local SAT
  benchmark no longer route the terminal edges of the other chains: they only
  name the mouths between the chains (`SlotGraph::Wire::standing`); in the
  `standing` check they are walls, inflated by the wire clearance as every
  feedline edge is (`InsertionState::terminalChain`); the `alone` check routes
  the chain's terminal edges as wires with their port runs as well, where they
  were thin walls, and so do the step checks of the chain search and the check
  of each chain alone of the whole-chip check ([#XXX]) ([**@FeldmeierMichael**])
- 🔧 Run the local rip-up of the targeted repair and of the local SAT comparison
  for four rounds by default: `[stages.final] research_rounds` is `4` ([#XXX])
  ([**@FeldmeierMichael**])
- 🔧 Turn the targeted repair of the Final stage off by default:
  `[stages.final] repair_trials` is `0` unless a configuration sets it ([#XXX])
  ([**@FeldmeierMichael**])
- 🔥 Stop reading `[grid] launcher_offset_x` and `launcher_offset_y`: the
  capacity step blocks no border of its grid, so the launchers on the edge stay
  free. A configuration that sets them still loads, and `doctor` and `plan` warn
  about each key ([#140]) ([**@FeldmeierMichael**])
- 🎨 Change the output of the commands ([#140]) ([**@FeldmeierMichael**]):
  - `plot`, `render` and `inspect -o` start their result line with `✓`.
  - Every command except `doctor` starts the line of an input or stage error
    with `✗`.
  - `doctor` shows the `bridge_pair` pattern and the solvers it can reach.
  - `doctor` checks what would stop a run of the steps up to `[run] stop_after`,
    as `plan` does before its first stage. Without that key, `doctor` checks all
    four steps and fails a configuration without `launcher_target`.
  - `doctor` warns about each removed key on a line that starts with `WARNING:`.
  - Every command exits with code 130 on Ctrl-C. It stops without a message and
    exits with code 1 when the reader of its output goes away, as with `| head`.
- 🔧 Build the module libraries, the tests and the Python bindings with
  floating-point contraction off (`-ffp-contract=off`, and
  `/clang:-ffp-contract=off` for clang-cl), also inside a parent project that
  defines `MQT::ProjectOptions`, so that a sum of products rounds the same on
  every compiler and target; MSVC does not contract since Visual Studio 2022,
  and the configuration warns for an older MSVC ([#134])
  ([**@FeldmeierMichael**])
- ♻️ Make `[ports.sequences]` required and drop the `detection` and
  `start_component` keys of the configuration schema; the outer port ring is
  configuration only ([#111]) ([**@FeldmeierMichael**])
- 💥 Drop support for x86 macOS and stop publishing the respective wheels
  ([#89]) ([**@denialhaag**])
- ⬆️ Raise the macOS deployment target to 13.3 to enable `std::format` in libc++
  ([#89]) ([**@denialhaag**])
- 💥 Require Python 3.11 or newer ([#89]) ([**@denialhaag**])
- ⬆️ Update `nanobind` to version 3.0.1 ([#83]) ([**@denialhaag**])

### Fixed

- 🐛 Put the terminal edges of a state of the insertion at the ports of the
  options the state names, not of the options the couplers hold: a step of the
  chain search judged the run of its end edge at the wrong port and passed steps
  that close wires; and name the wires a step loses from the state's wires, not
  out of range of the chip's ([#XXX]) ([**@FeldmeierMichael**])
- 🐛 Close the slot of a terminal edge's port run at both flanks when the
  terminal edges are wires: such a run is no static wall, so it had no mouth,
  and a flank whose open end no profile reached had no gate to the wall ahead of
  it ([#XXX]) ([**@FeldmeierMichael**])
- 🐛 Route a chip whose configuration leaves out `[grid]` through the Final
  stage and the coupler session with the grid defaults, as the planning stages
  do, instead of stopping at the Final stage ([#XXX]) ([**@FeldmeierMichael**])
- 🐛 Handle self-addition and self-subtraction of linear expressions, preserve
  port-keepout holes in GDS/OASIS exports, and check launcher order
  independently of the chip's position ([#140]) ([**@FeldmeierMichael**],
  [**@marcelwa**])

<!-- Version links -->

[unreleased]: https://github.com/munich-quantum-toolkit/scpd

<!-- PR links -->

[#XXX]: https://github.com/munich-quantum-toolkit/scpd/pull/XXX
[#140]: https://github.com/munich-quantum-toolkit/scpd/pull/140
[#134]: https://github.com/munich-quantum-toolkit/scpd/pull/134
[#111]: https://github.com/munich-quantum-toolkit/scpd/pull/111
[#98]: https://github.com/munich-quantum-toolkit/scpd/pull/98
[#89]: https://github.com/munich-quantum-toolkit/scpd/pull/89
[#83]: https://github.com/munich-quantum-toolkit/scpd/pull/83
[#67]: https://github.com/munich-quantum-toolkit/scpd/pull/67
[#1]: https://github.com/munich-quantum-toolkit/scpd/pull/1

<!-- Contributor -->

[**@denialhaag**]: https://github.com/denialhaag
[**@FeldmeierMichael**]: https://github.com/FeldmeierMichael
[**@marcelwa**]: https://github.com/marcelwa

<!-- General links -->

[Keep a Changelog]: https://keepachangelog.com/en/1.1.0/
[Common Changelog]: https://common-changelog.org
[Semantic Versioning]: https://semver.org/spec/v2.0.0.html
