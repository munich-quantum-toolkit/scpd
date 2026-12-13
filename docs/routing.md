# Routing

Two stages route a chip after the planning stages: the Detail stage draws every
wire cell by cell, and the Final stage draws the wires again on a finer grid
with turns of the bend radius, places the couplers, and routes the feedlines.
This page describes both stages as they stand, what each phase of the Final
stage does, how to read a run, and every key of their configuration.

## Overview

| Stage  | Artifact       | Reads                                                                                         | Writes                                                                                             |
| ------ | -------------- | --------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------- |
| detail | `05-detail.fb` | The partitions of the capacity plan, the inner connections, the assignment and the corridors  | One eight-connected path per connection of the assignment and per inner connection                 |
| final  | `06-final.fb`  | The inner connections, the assignment with its ring and feedline chains, and the detail paths | The wires, the inner wires, the feedline edges, the couplers, one snapshot per phase, the verdicts |

The Detail stage takes a corridor, which names the partitions a wire passes and
where it crosses from one to the next, and turns it into a path on the detail
grid. The corridor is a seed, not a bound: the crossings of a plan can lie
closer than the wire spacing, so the stage may move a wire off its corridor.

The Final stage takes every detail path as the seed of a search on the router
grid. Every capacity cell is cut into router cells no wider than
`[grid] router_cell_size`, which is about ten layout units on the benchmark
chips, so the wire spacing of 185 layout units is about 18.6 cells there. A
search may not enter a cell within nineteen cells, the rule rounded up, of
another wire's cell, so two parallel wires along an axis run twenty cells
apart. With `[stages.final] exact_wire_clearance` it may not enter a cell
within the rule itself, the distance the design-rule check measures, and the
two wires may run nineteen cells apart. The obstacle mask carries
`min_obstacle_spacing`, so every cell the search may enter already keeps the
obstacle clearance. Everything outside the ring of launcher slots is blocked.
Every length of the configuration is converted onto the grid once, at the start
of the stage; no step converts a figure a second time.

## Detail Routing

The stage runs an eight-connected A\* on the detail grid. A step along an axis
costs 10, a step along a diagonal 14, and the octile distance is the heuristic.
It draws every wire in five passes.

1. **Inside each partition.** A corridor cuts its wire into one piece per
   partition it names, and each piece is searched for inside that partition
   alone, between the two crossings the plan gave it. The pieces of one
   partition are tried in up to `orderings` orders, and the order that draws the
   most pieces is kept. Only this pass reads the partitions.
2. **Joined.** The pieces of a wire are joined in corridor order.
3. **The rescue.** A wire the pieces could not join is searched for once more
   from end to end over the free space. Where that finds nothing, the wires in
   its way are taken out and drawn again after it, one level deep.
4. **Across the borders.** Every wire is drawn again from end to end in up to
   `rounds` sweeps that alternate direction. A wire that holds the rule is left
   alone. A wire that does not is searched in a band `corridor_spacings` wire
   spacings to either side of the way it has, with every cell within the rule of
   another wire cut out. Where the band holds nothing, the relaxation lets go of
   the wires ahead of it in the sweep, one more each time, and then the wires
   behind it, up to `max_relaxation`. Letting go of a wire opens its clearance;
   its copper stays until it is drawn again. The relaxed search is priced rather
   than confined: cells outside the ring of the wire's own ends and its
   neighbours' ways cost more. A wire that finds no way keeps the way it had,
   and the next round asks again.
5. **The inner circuit.** The inner connections have no corridor. They are drawn
   last over the free space the ring leaves.

The clearance is `min_wire_spacing` converted onto the grid, and the stage holds
it against every wire, not only against the two beside a wire in the ring. The
grid counts how many wires guard each cell; a wire charges its room when it is
put down and gives it up when it is taken off, so a search cannot enter a cell
another wire guards. A wire's two ends keep their room while the wire is off the
grid. No two wires share a cell, and no two cross between cells. A step beside
an obstacle costs `obstacle_penalty` more, falling to nothing at
`obstacle_penalty_reach` layout units.

The stage reports, per round, how many wires are still to settle, and at the end
how many wires it drew, how many are unrouted and how many lie within the rule
of another. A fail is a wire without a way or a wire within the rule of another,
counted with every wire down. A wire the stage could not draw carries no cells
in the artifact.

## Final Routing

The Final stage runs five phases. Each phase changes what the phase before it
produced, so each one leaves its own snapshot in the artifact, and `plot` and
`render` draw the one they are asked for. `[run] stop_after` names the last
phase to run; the phases after it do not run, and the stage still counts what it
came to and writes its artifact.

| Phase                             | What runs                                                                                                                | What the snapshot holds                                                                |
| --------------------------------- | ------------------------------------------------------------------------------------------------------------------------ | -------------------------------------------------------------------------------------- |
| `pre-feedline-routing`            | The inner routing, the outer routing and the outer recovery                                                              | Every ring wire and every inner wire with its way and its rendered length; no couplers |
| `pre-feedline-refinement`         | The refinement of the outer routing                                                                                      | The same wires, moved into the room they have                                          |
| `feedline-insertion`              | The coupler insertion: the chain search with its step checks, the commit, the whole-chip check and the global SAT search | Every resonator cut back to its coupler, the coupler bodies and the feedline edges     |
| `feedline-constrained-routing`    | The bridges, the feedline routing, the inner routing under the feedlines, the targeted repair                            | Every wire drawn again under the feedline constraints                                  |
| `feedline-constrained-refinement` | The refinement under the feedline constraints                                                                            | The same, with every resonator at its target length                                    |

One driver runs every routing pass. A pass sweeps its wires in rounds that
alternate direction. For each wire it offers a way inside a band around the way
the wire has, lets go of the wires beside it one at a time when it finds none,
and puts them back when nothing came of it. A way counts as found only when it
holds the rule against every wire with every wire down; a way that exists only
because a neighbour was lifted leaves the wire open, and the next round tries
again.

**Pre-feedline routing.** The inner routing draws the wires of the inner circuit
inside the unit cells, in `inner_rounds` rounds and a band of
`inner_corridor_spacings` wire spacings. The outer routing draws the ring. Every
wire starts on its detail path and is searched in a band `corridor_spacings`
wire spacings to either side of it, fenced by its two ring neighbours. The
relaxation lets go of one neighbour after another along the sweep, up to
`max_relaxation`, and then against the sweep. It prices rather than forbids:
everything outside the lane between the two neighbours' ways costs more, and so
does the halo of every wire let go of. A plain wire keeps
`length_point_radius_cells` from the band where a resonator reaches its target
length, because the coupler insertion puts the pad there; the band is
`length_point_band_percent` of the target length to either side of that point. A
resonator's way is made `target_resonator_length` long: one rectangular loop is
spliced into a straight run of it, as deep as the missing length asks, as near
the qubit as it fits. A way without room for its loop is no way. The outer
recovery ends the phase with one more pass over the wires that still fail, with
the length-point bands off.

**Pre-feedline refinement.** Every ring wire is routed again in
`refinement_rounds` rounds with a price on the room it leaves, so that a wire
with room to spare moves into the middle of it. The band is
`refinement_corridor_spacings` wire spacings, `fence_pairs` ring neighbours to
either side are hard, and nothing is ripped up. After a wire's first search of a
pass, a round searches the wire within twice its last move plus
`refinement_band_margin` wire spacings, and in the whole band again when the way
found reaches the edge of that narrower band or when none is found; the room is
priced on the whole band either way. A way is taken only when the wire's
conflicts do not rise.

**Feedline insertion.** One coupler per drawn resonator, and the feedline chains
through them. The next section describes it in depth.

**Feedline-constrained routing.** Every plain wire between two couplers is told
its bridge, the one feedline edge it crosses. The feedline routing sweeps the
ring with the edges of the chains as members, every wire again under the
feedline constraints, with the meander in the sweep. The inner routing runs
again under the feedlines. The targeted repair re-searches the coupler options
around the wires that still fail.

**Feedline-constrained refinement.** The refinement runs again under the
feedline constraints, in `feedline_refinement_rounds` rounds, and makes every
resonator its target length within `resonator_length_tolerance`. A way is taken
only when the wire's conflicts do not rise and it crosses no feedline. Four
checks run at the end of the insertion and again at the end of this phase: no
feedline within the rule of a coupler lead, no two edges that meet at a coupler
cross, no feedline crosses a resonator, and no two edges of different chains
cross.

## The Coupler Insertion

### Two insertions: A\* or greedy

The coupler insertion places the couplers in one of two ways, chosen by
`chain_search` in `[stages.final]`:

| `chain_search`              | Insertion                                                              | Capacity graph check            | Repair after the feedline routing                     |
| --------------------------- | ---------------------------------------------------------------------- | ------------------------------- | ----------------------------------------------------- |
| `"astar"` (the default, `""`) | The prefix A\* chain search ([below](#the-chains-and-the-chain-search)) | `capacity_check`, on by default | The targeted repair, `repair_trials` (off by default) |
| `"bidirectional"`           | The same search, grown from both ends of a chain                       | `capacity_check`, on by default | The targeted repair, `repair_trials`                  |
| `"greedy"`                  | The research prototype's greedy local search ([below](#the-greedy-local-search)) | **always off**                  | The blind repair, `greedy_repair_trials` (100)        |

The A\* insertion is the default; nothing needs to be set for it:

```toml
[stages.final]
# chain_search = "astar"   # the default
capacity_check = true      # the default
```

The greedy insertion is one key:

```toml
[stages.final]
chain_search = "greedy"
# the blind repair, all optional (the defaults shown):
greedy_repair_trials = 100      # 0 turns the repair off
greedy_repair_workers = 4       # trials of a wave run at once; 1 runs them one by one
greedy_trial_rounds = 4
greedy_trial_stale_rounds = 1
greedy_trial_fail_margin = 1
greedy_local_trials = true
greedy_reach_check = true
```

Under `chain_search = "greedy"` the stage drops three things, whatever their
keys say: the capacity check (`capacity_check`, `capacity_check_chains`, the
whole-chip check and the global SAT search), the coupler box (a coupler stands
anywhere its other rules allow; the routing before the insertion keeps the box)
and the coupler snap (`coupler_snap_pitch` and the keys it brings). Every other
rule that refuses an option holds as under A\*, and `router_grid_snap` stays as
set. The keys `capacity_*`, `chain_rule_*`, `global_sat_*`, `repair_trials` and
`research_*` then do nothing; the `greedy_*` keys do nothing under A\*. The run
line shows `capacity check off`, and the log says `no coupler box (chain_search
= "greedy")` and `greedy local search over N chains`.

### A coupler and its options

A coupler is a pad of `coupler_length` by `coupler_height` layout units and a
lead. Two feedline ports sit at the ends of the far edge; the chain arrives at
one and leaves at the other, and the run along the pad between them is the
coupling. Two resonator ports sit at the ends of the near edge. The lead runs
from a resonator port through a quarter turn onto the coupler's orientation and
then straight for `min_straight_length` plus `coupler_lead_margin_cells` cells.
The tip of the lead lands on the resonator's way. The port a coupler creates
joins the port list of the chip, so the connection of the resonator is complete.

An option of a coupler is one orientation, one resonator port and one jog. The
orientations are the offsets of `coupler_offsets`, counted in eighth turns from
the heading of the nearest launcher. A jog adds a second quarter turn and a
straight run after the lead, which moves the pad sideways off the way. For each
option the insertion walks the cells of the resonator's way in order of how near
the place leaves the length `coupler_bias` times the target, and keeps the first
place that fits. A place is refused when the pad or the lead leaves the coupler
box less `coupler_box_margin_cells`, after a shift of up to
`coupler_shift_cells` into it; when it lies on artwork, on a placed pad or in a
port's approach; when the rest of the way runs through the pad or meets itself;
when the pad covers the tail of another resonator; or when the spliced length
falls more than `coupler_max_shortfall` of the target below it. The coupler box
is the rectangle the launcher slots span, less the launchers' straight runs plus
`launcher_lead`.

With `coupler_grid_options` above 0, a lattice of that many steps per launcher
pitch, laid so that the launchers lie on its rows and columns, gives every
coupler further options, each with its feedline on the lattice, so that a
feedline edge between two couplers can leave and reach it there. Each plain
option without a jog is moved so that the middle of its two feedline ports lies
on the middle of a lattice edge where the pad lies along an axis, its ports next
to the edge's two points, and on the middle of a lattice cell where the pad lies
along a diagonal, both ports on the lattice diagonal through it. Every such
place is tried whose move lands the lead's tip within half a lattice diagonal of
the resonator's way. The lead is joined to the
way where the way lies nearest the tip, as for the copies of
`coupler_copy_cells`. A grid option passes the tests of every option and leaves
the resonator at least the target length less `length_point_band_percent` of
it; a resonator that only feeds a bridge, which no length test bounds, takes the
points within two steps of the plain option's place. Grid options are open from
the start. With `coupler_grid_only`, a coupler keeps its grid options alone and
its other options serve only as their templates; a coupler that no grid option
fits keeps its other options.

With `feedline_lattice_edges` above 0, a feedline edge between two couplers
whose feedline ports lie on a lattice of that many steps per launcher pitch,
laid like the lattice of `coupler_grid_options`, is routed on that lattice: the
way with the fewest bends, the shortest of those, turning only at lattice points
by an eighth or a quarter. A lattice step is open when its cells are open in the
edge's corridor. A turn needs the straight before it to hold the tangent of the
turn before, its own and `min_straight_length`, the first turn the coupler's
straight run and its tangent from the port, and the target port the same from
the last turn. The search draws the edge in a band of seven cells round the
lattice way; with `feedline_lattice_direct` the edge is drawn straight off the
lattice way instead, an arc of the primitives at every turn, begun where the
straight after it runs on the line of cells nearest the lattice line. An edge without a lattice way has no way; no other search stands
in. Use a multiple of `coupler_grid_options`, so that the feedline ports of the
grid options lie on the lattice.

### The chains and the chain search

A chain comes from the assignment: a launcher, the couplers in ring order, and a
launcher or a reflector at the far end. One feedline edge runs between two
waypoints of a chain. Settling a chain means choosing one option per coupler so
that every edge has a way.

The chain search is a best-first search over **prefixes** of options. A node is
the options chosen for the first `k` waypoints. Its price is the real price of
the edges inside the prefix, each routed against the committed chip and the ways
the earlier edges of the same prefix have laid. The heuristic is the cheapest
run of lower bounds from the node to the end of the chain, where the bound of a
step is the least turning a way of the bend radius can make from one pose to
another with nothing in its way. The bound never exceeds a real way, so the
search returns the optimum. A step is routed when the search pops it, and a node
whose bound reaches the cheapest complete run found so far is dropped unpriced.

An edge costs its turns: one eighth turn costs 10000. An edge at a launcher is
weighted by `chain_end_edge_weight`, the bend price of an edge is
`edge_bend_factor` times the outer routing's, and `chain_length_weight` prices
each cell of length. The two edges at each end of a chain are routed again for
every prefix; the edges between are remembered by the pair of options at their
two ends. When the second edge of an end pair finds no way, the pair is laid the
other way round: this edge first, then its predecessor again against it. Each
chain is searched without the edges of the other chains.

With `chain_search = "bidirectional"` a second search runs from the last
waypoint of the chain toward the first. A node of it is a suffix: each step lays
the edge before the suffix against the ways the suffix has laid, and the step
check judges the suffix as it stands. Its heuristic is the cheapest run of
bounds from the first waypoint. The two searches take one priced step each in
turn. When a prefix and a suffix stand on the same option of one waypoint, the
run they make is laid again from the front: the suffix's edges are routed
against the prefix as the search from the front routes them, and become prefixes
of it. Only the search from the front decides the answer, so the answer is the
one `astar` proves; a run found through a suffix only lowers the price that
later prefixes have to beat. No end pair is laid the other way round from the
back, and the search from the back reads the remembered edges but adds none, so
that no way laid against a suffix is taken by a prefix. The line
`bidirectional search` of every go gives the steps priced from the front and
from the back, the meetings laid again and how many joined the chain.

With `coupler_merge` on, two neighbouring couplers of a chain whose edge no
plain wire must cross are merged: their resonators stand side by side in the
ring with nothing between them. The pair gets options built as one unit, and
offers those and no other. A unit is the first pad on an allowed offset
(`coupler_offsets`) and either port, a link from its leaving feedline port, and
the second pad on an allowed offset and port whose arriving feedline port lies
on the link's end, on the link's heading. The link runs `min_straight_length`
straight, or that, the router's arc of an eighth or a quarter turn to either
side and `min_straight_length` straight again. The unit is moved so that the
middle of its two pads lies between the places of the two resonators nearest
their target length, and from there outward in steps of two cells, within
`coupler_shift_cells`, until both resonators, each joined to the cell of its way
nearest its lead's tip, pass the length tests of an option. A unit whose leads
come closer than the clearance to the other coupler, or whose link runs over the
artwork, is refused. Each unit gives both couplers an option naming the other's
as its partner. A search that pairs options, the chain search and the segment
searches of the global SAT search and the repair, lets an option of the pair
stand only beside its partner. The link is the one edge routed with
`min_straight_length` off each pad rather than the length of the pad, and its
cells are open in its corridor. The log says what each pair got, and the coupler
data gives every merged option's partner, turn and link.

With `edge_launcher_guard` on, a chain's launcher can keep a longer straight run
against the chain's own edges. For each end of a chain at a launcher, the
insertion takes the cell where the end coupler's resonator reaches its target
length, before the insertion cuts it, and the cell of the chip's border nearest
it, and counts the launchers that lie between that border cell and the chain's
launcher on the shorter way along the border. For each of them the launcher's
run is `clearance` cells longer, in the corridor of every edge of the chain but
the one that ends at that launcher. Where the end coupler sits far out, over
other wires, the chain's other edges then cannot run round in front of the
launcher and leave its terminal edge and the free wires beside it no way out: on
33q_dense, chain 3 is SAT under the rule only so. The guard depends on no option
of the coupler, so it is found once per insertion; the log says what each end
measured, and the coupler tab draws it as the layer "launcher guard".

The corridor of an edge closes the artwork, everything outside a box around the
edge's two ports, every coupler pad, every lead inflated by the clearance, every
resonator past its lead as an uncrossable line, the straight run of every
launcher but the edge's own plus `edge_launcher_margin_cells`, the chain's own
edges, and the coupler runs of the terminal edges of every chain settled before
plus `terminal_stub_extra_cells`. It opens a straight slot of
`terminal_slot_cells` at each of the edge's two ports, and nothing else.

### The step check

With `capacity_check` on, every step that routes its edge is followed by a check
of the chip as the step leaves it: this chain's couplers up to the far end of
the edge and the prefix's edges up to this one, with no other chain standing. A
step whose edge loses a wire is refused, and the search takes the next option.
After `chain_rule_refusals` refused steps without a complete run, the chain is
searched again without the rule, because a chain left on its first options is
worse than one that loses a wire. The check judges only the wires of the chain's
own feedline and the free wires beside them: the ring wires of no feedline
between this feedline and the next one on either side, and its terminal edges.
The terminal edges the step has drawn are wires, with their port runs at the
launcher and at the coupler, as in the local checks of the global SAT search: a
step whose terminal edge finds no way, or whose terminal edge and free wires
crowd a gap past its room, loses a wire.

With `local_ring_order` on, every local check, the step checks among them, keeps
the wires in their ring order. A gate whose two ends lie on wires of the ring,
on their stubs, leads or pads, lets a wire pass only when that wire lies between
the two in the ring, on the shorter way round. A wire that slips between the
ends of wires it does not lie between would have to cross them. The gates count
wires and not their order, so without the rule a wire could round the back of
its feedline into the partition its neighbours end in: on 33q_dense, wire 60 of
chain 3 passed between the ends of wires 52 to 55 instead of the full gate
beside wire 58. The check of the whole chip keeps no order. The capacity graph
gives every wire's place in the ring (`ring`, `ringSize`) and whether the local
checks keep it (`localRingOrder`).

Under the rule the search keeps blacklists of pairs of options, and drops a
later step that stands a pair on one unrouted, without a step check and without
counting toward `chain_rule_refusals`:

- With `chain_end_blacklist`, one per end of the chain at a launcher, for its
  two couplers. A refused step whose every closed wire belongs to that end puts
  the pair there on the list. A wire belongs to an end when it must cross one of
  the end's two edges, is one of them, or is the resonator of a coupler beside
  them; a free wire, one that crosses no edge of the chain, belongs to the end
  whose edge the step lays. The pair shuts the wires there whatever the chain
  does in between.
- With `chain_slot_blacklist`, one per edge between two couplers. A refused step
  whose edge gets fewer crossing slots than plain wires must cross it puts its
  pair of options on the edge's list: the way of such an edge is remembered by
  its pair of options, so the next prefix lays it with the same slots.

The step-check line of the chain counts the pairs blacklisted and the steps
dropped on them.

### The commit

The commit applies the chosen options: the pad becomes an obstacle, the lead and
the rest of the way become the resonator, and one wire per edge joins the wire
list in chain order with the way the search found. Where the second edge of an
end pair finds no way at the commit, the pair is laid the other way round, as in
the search.

### The capacity graph

The capacity check asks whether every outer wire still has a way through the
gaps the chip leaves. It builds a graph of the free space.

- **Walls.** The border, the artwork, the feedline edges inflated by half the
  clearance, the pads and the leads. A port's straight run is two thin walls
  with a slot between them, closed at the port and open at the far end.
- **Bottlenecks** come from **profile cuts**. The walls that stay through an
  insertion are built once, with a distance field of the walls inside the
  feedline ring and one of the walls outside it. The outline of every wall the
  insertion adds is walked, and the gap from each outline cell to each field and
  to the other added walls is a profile. A bottleneck is a persistent minimum of
  a profile: the gap rises by `bottleneck_rise` on both sides before it falls
  below. Only a gap of at most `bottleneck_wires` wires counts. A cut crosses
  free cells only and no slot. A port run's slot is closed by a cut from each
  flank to the nearest wall ahead, its **mouth**.
- **Chambers** are the pieces the walls and the cuts leave of the free space.
- **Stretches** are the cells of a feedline edge where a wire may cross it: the
  band `crossing_reach_cells` to either side is free, the crossing rule allows
  the cell, and the cell lies past the pin cells at the edge's ends. A stretch
  takes as many wires as it holds crossing points `crossing_spacing` clearances
  apart.
- **Mouths between chains** close the room between the last edge of one chain
  and the first edge of the next with lines between the tips of their terminal
  runs.
- **Gates.** A cut of `L` cells across the wires' heading takes
  `floor(L cos φ / c)` wires, with `c` the clearance and `φ` the angle to the
  nearest heading. From `capacity_margin_from_wires` wires on, the clearance
  counts `capacity_margin` times. With `capacity_own_run_bonus`, a gate at a
  wire's own port run takes that wire half a clearance more where the wire
  leaves the run straight through the gate; a gate narrower than
  `resonator_passage` clearances at a resonator's own run takes no resonator. A gate at a terminal
  edge takes what its width takes, as every other gate does. Every wire may
  cross a terminal edge, because the feedline routing lays the terminal edges
  again.

Every outer wire whose two ends lie in chambers is a demand. A plain wire must
cross exactly the edges it bridges, each once, and no other. A resonator crosses
nothing and may run at most its target length less the run to the port and the
lead, plus the tolerance. A way may be up to `detour_factor` times the shortest.

### The judge

The demands are routed one after another in wire order, each on its way with the
fewest edges over the gates that still take a wire, so that every gate carries a
load. The **slot check** then gives the verdict. It replaces the stretches by
**slots**: a rectangle on a straight piece of a feedline edge, the crossing
reach to either side and one clearance along the edge, on free cells only,
spread evenly along the piece, none within `slot_pin_cells` of an end. A slot
takes one wire between the chambers on its two sides. A slot is placed only
where both of its ends have an **escape**: a turn of the router or a straight
run of `escape_straight_cells` that keeps `escape_stub_margin_cells` from the
walls of a port run. Each wire takes a shortest way over the slots and gates it
may use, and a negotiation raises the price of every slot and gate that is over
until the wires settle. The chip is **SAT** when every wire has a way and no
slot and no gate is over, **UNSAT** otherwise, with the lost wires and the gates
over named.

### The whole-chip check and the global SAT search

After the commit the chip is checked whole, with every chain standing and the
terminal edges as demands. A chip with an undrawn edge is UNSAT. When the check
says UNSAT, the global SAT search looks for another set of options.

1. The chains that own the gates over capacity are the **focus**, with the
   waypoints at both ends of each such edge marked.
2. Per chain, the segment search of the targeted repair yields up to
   `global_sat_runs` runs of options per segment. For a chain outside the focus,
   only the two end segments are searched and only states that move an end
   coupler are kept, up to `global_sat_states`. For a focus chain every segment
   with a marked waypoint is searched and every state is kept.
3. A state is **locally SAT** when either of two checks finds it SAT: with the
   other chains standing as the commit left them, or with the chain alone.
4. **Stage 1** tries every locally SAT state of a focus chain alone.
5. **Stage 2** tries combinations of states over several chains, the focus
   chains always among them, up to `global_sat_tries` combinations in all. Each
   combination starts from the commit, moves the couplers, draws every edge
   again and checks the chip whole.

The first SAT combination stays. Without one, the chip goes back to the commit.

### The greedy local search

With `chain_search = "greedy"` each chain is settled by the research
prototype's greedy local search instead of the prefix search, with no capacity
check:

1. In a pass, every coupler of the chain is weighed on every option it offers,
   the jogs and the centred ones among them, with its neighbours as they stand.
   Its **local cost** routes its two edges one after the other, the second
   against the first at the wire clearance; when that order leaves an edge
   without a way, the other order is tried. The price is 10000 an eighth turn
   of each edge, plus the cells of the edges, plus their difference, plus
   20000 for an option with a second dogleg. An option whose pad meets a
   neighbour's is invalid.
2. The coupler takes its cheapest valid option, a tie included, so that the
   search walks sideways off a plateau. The ways of its edges are what the
   chain holds for them from then on.
3. A pass that moves nothing ends the search; there are at most five.

Only edges of the same chain stand in a search; the other chains' edges do not.
When single moves leave an edge without a way, a joint move of two neighbouring
couplers is tried. A merged pair (`coupler_merge`) moves as one unit.

## The Feedline Routing

### The crossing rule

A plain wire may cross a feedline edge only at a right angle, within
`crossing_reach_cells` of the edge's straight runs, outside the pin cells at the
edge's ends and outside the room around a bend. The search, the obstacle mask
and the count all read the same rule. A terminal edge is outside the rule: it is
a hard obstacle for every wire, and the clearance rule checks it. Each plain
wire between two couplers is told its bridge, the one edge it may cross; every
other edge is fenced, and a way that does not cross the wire's bridge is refused
as no way.

### The ring, the fences and the prices

The pass sweeps the ring of the outer routing with the edges of the chains as
members. A wire is fenced by `fence_pairs` ring neighbours to either side, hard
at the clearance, and by the fixed places of every wire: its lead, the run out
of its source and the run into its target. The coupler run of a terminal edge is
closed to every other wire's search plus `terminal_stub_extra_cells`.

The relaxation lets go of one neighbour after another along the sweep, up to
`max_relaxation`, and then against the sweep. The search is priced inside the
**lane**: the polygon from the wire's source along one neighbour's way to its
target and back along the other's. Everything outside the lane costs more. A
wire let go of keeps a **halo** of `halo_reach` clearances at a flat price, and
past it a price that rises to `rise_peak` times the flat price at `rise_reach`
clearances. A wire that fails every level in two rounds in a row gets one more
level that lets go of both neighbours at once.

### The launcher guard

A plain wire that leaves a launcher and runs along the border passes over the
launchers beside it, and the wires that leave those have to turn off the border
below it. With `wire_launcher_guard` above 0, the search of a wire that leaves
occupied launcher i keeps off the straight run out of the border of occupied
launcher i ± d, for d up to `wire_launcher_guard`, grown by the wire clearance:
`min_straight_length` and `wire_launcher_turn_cells` (5 cells) long for
d = 1, so that the wire that leaves there can turn, and `min_wire_spacing`
longer for each step further out. A launcher is occupied when a plain wire leaves it; the
others are not counted. Two sources within two cells of each other along the
border count as one launcher. The guard holds in every sweep and refinement of
the Final stage, under the feedline constraints as well.

### The meander

A resonator is lengthened by a meander spliced in between two straight cells of
its way: each end turns onto a heading across the pair, and between the two
turned ends a rectangular loop runs out, across and back, its run across at
least `meander_leg_spacing_cells` long. Where one loop would reach past the room
it may use, the meander takes three, five or more shallower loops side by side,
the fewest that fit. Of all placements that fit, the insertion takes the one
whose cells cost least in the search's price field, with a price of 100 per
direction change, as the prototype's strict insertion does. When the pairs a
hundred cells apart along the way leave nothing, every pair up to 150 cells
apart is tried as well. A loop along the axes comes first; only when none fits
does the loop run along the other diagonal of a diagonal way.

Before the couplers, a resonator's way is made long enough from where it enters
the coupler box onwards, since the coupler is spliced in there and whatever lies
before it is cut off; the meander stays inside the coupler box and behind that
cell. The coupler insertion then keeps the feedline edges out of the box of
every such meander, grown by the wire clearance and cut down to the coupler box,
except around the two ends of an edge. The coupler itself leaves `coupler_bias`
times the target to run to the qubit, a little below the target, because the
meander can lengthen a way and never shorten it.

Under the feedline constraints the sweep holds a resonator to within
`sweep_length_band` times `resonator_length_tolerance` of the target, and the
refinement to the tolerance itself. The first `meander_start_margin_cells`
straight cells of the way, by default the straight run of the lead off the
coupler, are left alone. A loop that adds more than the missing length is taken
when the length it lands on lies within the tolerance. When the way a resonator
finds has no room for a meander, it keeps the way it had if that way holds every
rule, or takes a meander into that way when only its length is wrong.

With `meander_ripup_alternatives` above 0, a sweep moves a meander that stands
in the next wire's way. When a wire finds no way after its whole relaxation, and
its ring neighbour drawn just before it put a new meander into its way in the
same round, within the wire's band and the clearance, the rip-up tries two
things in turn. First, it moves the neighbour's meander to each of the other
placements its insertion built, the cheapest first, and draws the wire again
after each move. Each of these placements shares at most a quarter of its box
with the meander and with the other placements, so the loop on the other side
of the way is one of them. Second, it takes the meander out of the neighbour's
way and draws the wire again. When the wire then finds a way, the neighbour gets
a new meander in the corridor of its own first phase, which the wire's new way
now fences: on the way it had, or on the way a new search finds. When neither
has room, the neighbour keeps its way without the meander, too short, and is
drawn again in the next round. When nothing lets the wire through, the
neighbour gets its meander back.

A resonator that reaches its qubit through a bridge carries its length on the
inner wire beyond the bridge: that wire gets the meander and the target length,
and the wire from the coupler to the bridge only feeds it.

### The targeted repair

The repair runs after the sweep on the wires that still fail.

1. **The triage.** Every unrouted, open or crossing wire blames the edges and
   couplers within reach of its conflict. Per chain, the runs of blamed
   waypoints become segments, widened by one free coupler at each end.
2. **The re-search.** The chain search runs on a segment with both ends fixed
   and the couplers between them open, the rest of the chip fenced. Every
   complete run of options it reaches is offered in order of cost.
3. **The legality test.** The couplers take the run's options and the edges the
   search's ways. A window of ring wires is drawn again in `research_rounds`
   rounds: the wires that bridge a segment edge, the resonators of the segment,
   the wires the fails named, every wire whose way lies within the clearance of
   a new edge, and `research_ring_members` ring members to either side of each.
   The run is kept when no wire of the window is unrouted, open or crossing and
   the bad wires of the chip fall. Otherwise the chip is put back.

The budget is `repair_trials` legality tests per chip; zero, the default, turns
the repair off. After an accepted run the triage is built again on the new
state.

### The blind repair

With `chain_search = "greedy"` the targeted repair gives way to the research
prototype's blind repair. While wires fail, it turns couplers near them to
other options and keeps the turn that helps most.

1. **The candidates.** The couplers of the bad resonators and edges, those of
   the nearest resonators on either side of a failing plain wire in the ring,
   the couplers that blame the fails, and those of the edges whose channel holds
   a bad wire, each with its chain neighbours.
2. **The wave.** Each candidate offers its two cheapest untried options, by the
   price the greedy last gave them. Every trial of the wave starts from the
   same state: it turns the coupler (a merged pair as one) and draws again what
   the turn unsettles. With `greedy_local_trials` that is a local rip-up and
   reroute: only the wires the turn makes illegal, the bad wires and the ring
   neighbours up to the next resonator are drawn, every other wire keeps its
   way. A trial runs at most `greedy_trial_rounds` rounds, ends after
   `greedy_trial_stale_rounds` rounds without a new best and gives up once a
   round leaves more wires without a way than the bad wires plus
   `greedy_trial_fail_margin`. `greedy_repair_workers` trials run at once, each
   in a forked copy of the stage; their number does not change the result.
3. **The accept.** The best trial of the wave, by bad wires and then by all
   fails, is turned for good and routed with the feedline routing's full pass.
   When that does not beat the state before, it is put back.
4. **Widening.** Once the candidates are spent, the next ring of chain
   neighbours joins, twice; then the options with a second dogleg.

The budget is `greedy_repair_trials` trials per chip; zero turns the repair off.
With `greedy_reach_check` a search first floods the open cells of its corridor
and is skipped when the flood does not reach its target, which changes no
result but makes the many failing searches of the trials cheap.

## Parallel Tasks

The stage runs its costly parts as tasks at once (`threads`). A task is a copy
of the stage forked off the state it starts from: it shares every page of the
stage until it writes one, so it sees exactly that state whatever its siblings
do, and nothing it does reaches the stage but what it hands back — the wires it
changed, the options its couplers took, its counts and the lines and records it
said, which the stage says again when it takes the answer. The answers are taken
in a fixed order, so the result depends on the schedule alone and never on how
many tasks run at once. How many run at once is one budget for the whole process
tree, nested tasks included: a pipe holds a token for every process beyond the
first, as a make jobserver does.

- **The chains of the coupler insertion.** Every chain is solved in a task
  forked off the state before the insertion, its edge searches marking the tiles
  of the chip they read. The answers are taken in the order of the chains; a
  chain whose tiles meet what a chain before it changed of the others' couplers,
  leads, resonator copper, terminal runs or, under the option guard, edges is
  solved again in the stage against the chains before it as they answered. The
  insertion therefore comes to what the chains one after the other come to.
- **The global SAT search.** The segments whose runs give a chain's states and
  the combinations of one call are searched at once, the end options of a chain
  end as many at a time as run at once; the runs and states are taken in the
  order the search would have reached them, and the first SAT combination in its
  order wins. A pair round tries each of its combinations once the end states it
  stands on are found, so a SAT combination early in its order leaves the other
  end options and the other chain unsearched.
- **The rip-up and reroute** (`ripup_schedule`). Under `levels` the ring is
  swept wire by wire, and a wire whose phase-1 search took long searches its
  relaxation levels at once; the lowest level that finds a way is taken, as the
  levels one after the other would, so nothing changes. Under `blocks` a round
  splits the ring into an even number of blocks (`block_size`) whose seams turn
  from round to round; the even blocks run at once off the state before them,
  then the odd ones off what the even ones left, each block swept wire by wire
  inside.
- **The refinements** (`refinement_schedule`): wire by wire under `searches`, by
  blocks as above under `blocks`.
- **The blind repair** runs the trials of a wave at once
  (`greedy_repair_workers`, `0` for `threads`).

## Reading a Run

The Final stage ends every pass on one line and the stage on one over every
wire. The line counts the wires drawn and the wires with each verdict, with
every wire down. A conflict between two wires counts both wires.

| Verdict    | Meaning                                                                                  |
| ---------- | ---------------------------------------------------------------------------------------- |
| `unrouted` | The wire has no way of its own: it is still on its seed or not on the grid               |
| `open`     | Its way comes within the wire clearance of another wire                                  |
| `crossing` | It crosses a feedline edge other than at a right angle, or enters the room around a bend |
| `short`    | A resonator shorter than `target_resonator_length` less the tolerance                    |
| `long`     | A resonator longer than `target_resonator_length` plus the tolerance                     |

The line also names a wire whose way meets itself; such a wire is carried in the
artifact and named in its tooltip. `Bad` is `unrouted + open + crossing`: the
wires with no usable way. `Fails` is `short + long`: the resonators off their
length. `0 bad wires` means every connection and every feedline edge has a way
that holds the clearance and the crossing rule. `SAT` on the whole-chip check
means every outer wire has a way through the capacity graph with no slot and no
gate over capacity. The two are different claims: the graph is a necessary
condition, and the routing is the result.

A benchmark run is accepted when every connection and every feedline edge is
drawn, `Bad` is 0, `Fails` is 0, the whole-chip check is SAT, and `mqt-scpd drc`
reports no active finding. `Bad` counts wires and the check counts findings, so
a pair of wires too close is two bad wires and one finding.

The end state of `06-final.fb` carries the verdict of every wire.
`plot --stage final` draws a wire with an unrouted, open or crossing bit in red
and a resonator off its length in amber, and names the verdicts in the tooltip;
`render` writes them on layers of their own. `--phase <name>` draws the snapshot
of one phase; the snapshots carry no verdict, because they are not judged.

## Configuration

Every key below is optional. Every length is in layout units unless the key says
`cells`; a cell is a router cell for `[stages.final]` and a detail cell for
`[stages.detail]`. The wire clearance of both stages is `min_wire_spacing`
converted onto the grid, and no key sets it.

### `[stages.detail]`

| Key                      | Default | Meaning                                                                                                                 |
| ------------------------ | ------- | ----------------------------------------------------------------------------------------------------------------------- |
| `router`                 | `""`    | The implementation of the stage; empty takes `pixel-astar`                                                              |
| `corridor_spacings`      | `4`     | How far to either side of its own way a wire may move when it is drawn again across the borders, in wire spacings       |
| `rounds`                 | `30`    | The most sweeps over the wires, in turn forward and backward                                                            |
| `max_relaxation`         | `30`    | How many neighbouring wires a wire without a way may let go of, along the sweep first and then against it               |
| `obstacle_penalty_reach` | `185.0` | How far the price of running beside an obstacle reaches; `0.0` turns the price off                                      |
| `obstacle_penalty`       | `10`    | What a step right beside an obstacle costs, against the 10 a step along an axis costs; it falls to nothing at the reach |
| `orderings`              | `16`    | How many orders the pieces of one partition are tried in; `1` keeps the given order                                     |

### `[stages.final]`

The routing passes:

| Key                             | Default   | Meaning                                                                                                              |
| ------------------------------- | --------- | -------------------------------------------------------------------------------------------------------------------- |
| `router`                        | `""`      | The implementation of the stage; empty takes `dubins`                                                                |
| `corridor_spacings`             | `11`      | The band to either side of its way a ring wire may move in, in wire spacings                                         |
| `inner_corridor_spacings`       | `11`      | The same for the inner circuit                                                                                       |
| `refinement_corridor_spacings`  | `6`       | The band of both refinements, in wire spacings; `0` takes `corridor_spacings`                                        |
| `refinement_band_margin`        | `1`       | A later refinement search's band: twice the wire's last move plus this margin, in spacings; `0` keeps the whole band |
| `rounds`                        | `30`      | The most sweeps of the outer routing and the feedline routing                                                        |
| `inner_rounds`                  | `4`       | The most sweeps of the inner routing                                                                                 |
| `max_relaxation`                | `10`      | How many neighbouring wires a wire without a way may let go of                                                       |
| `refinement_rounds`             | `2`       | The rounds of the pre-feedline refinement; `0` skips it                                                              |
| `feedline_refinement_rounds`    | `2`       | The rounds of the feedline-constrained refinement; `0` skips it                                                      |
| `bend_penalty_norm`             | `2.5`     | What one eighth turn costs, in hundredths of a cell per unit of the grid's width plus height                         |
| `wire_proximity_penalty_norm`   | `0.00125` | What running beside another wire costs, on the same scale                                                            |
| `static_proximity_penalty_norm` | `0.00033` | What running beside an obstacle costs, on the same scale                                                             |
| `obstacle_penalty_reach`        | `100.0`   | How far the price of running beside an obstacle reaches; `0.0` turns the price off                                   |
| `fence_pairs`                   | `3`       | How many ring neighbours to either side a wire is fenced against in the feedline routing and the refinements         |
| `halo_reach`                    | `1`       | The halo of a wire let go of, in clearances                                                                          |
| `rise_reach`                    | `3`       | Where the rising price past the halo reaches its peak, in clearances                                                 |
| `rise_peak`                     | `3`       | The peak of the rising price, as a factor on the flat price                                                          |
| `length_point_radius_cells`     | `40`      | What a wire keeps from the band where a resonator reaches its target length, in cells; `0` turns it off              |
| `length_point_band_percent`     | `10.0`    | The half-width of that band, as a percentage of the target length                                                    |
| `sweep_length_band`             | `1.0`     | The band of lengths the feedline sweep accepts, as a multiple of `resonator_length_tolerance`                        |
| `meander_leg_spacing_cells`     | `25`      | What the two legs of a meander loop keep between them, in cells                                                      |
| `meander_start_margin_cells`    | `-1`      | How many straight cells at the start of a resonator the meander leaves alone; negative takes the lead's straight run |
| `meander_relaxation`            | `true`    | Whether a resonator with no room for its meander lets its neighbours go, as a wire with no way does                  |
| `feedline_meander_relaxation`   | `true`    | Whether `meander_relaxation` holds in the feedline routing as well                                                   |
| `meander_ripup_alternatives`    | `0`       | How many other meanders the rip-up tries for one in the next wire's way; `0` is off                                  |
| `wire_launcher_guard`           | `0`       | How many occupied launchers to either side keep their straight run clear of a wire; `0` is off                       |
| `wire_launcher_turn_cells`      | `5`       | The cells every guard run is kept clear beyond its straight length, for the turn                                     |

The couplers and the chain search:

| Key                          | Default | Meaning                                                                                                                                                |
| ---------------------------- | ------- | ------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `coupler_length`             | `200.0` | The run of the pad the resonator couples along                                                                                                         |
| `coupler_height`             | `26.0`  | How far the feedline lies from the resonator across the pad                                                                                            |
| `coupler_offsets`            | `""`    | The orientations of an option, as a comma list of eighth turns `0` to `7` off the nearest launcher's heading; empty takes every offset but `3` and `4` |
| `coupler_bias`               | `0.98`  | Where the coupler cuts the way, as the share of the target length left to run from the coupler to the qubit                                            |
| `coupler_max_shortfall`      | `0.30`  | How far below the target length a coupler may leave the resonator, as a share of it                                                                    |
| `coupler_box_margin_cells`   | `5`     | What a coupler keeps off every side of the coupler box, in cells                                                                                       |
| `coupler_shift_cells`        | `20`    | How far an option that leaves the box is moved into it before the place is given up, in cells                                                          |
| `coupler_lead_margin_cells`  | `5`     | The straight run of the lead beyond `min_straight_length`, in cells                                                                                    |
| `launcher_lead`              | `10.0`  | How much further than its straight run a launcher keeps the coupler box away                                                                           |
| `edge_launcher_margin_cells` | `6`     | What a feedline edge keeps closed in front of every launcher but its own, beyond the launcher's run, in cells                                          |
| `terminal_slot_cells`        | `20`    | The straight slot a feedline edge keeps open at a port, in cells                                                                                       |
| `terminal_stub_extra_cells`  | `5`     | How far the coupler run of a terminal edge is guarded past the pad, in cells                                                                           |
| `chain_end_edge_weight`      | `0.1`   | The weight of an edge at a launcher in the chain search, against `1` for every other edge                                                              |
| `edge_bend_factor`           | `1.0`   | The bend price of a feedline edge, as a factor on `bend_penalty_norm`                                                                                  |
| `chain_length_weight`        | `0`     | The price of one cell of an edge's length in the chain search; `0` prices length not at all                                                            |
| `repair_trials`              | `0`     | How many legality tests the targeted repair may run per chip; `0` turns the repair off                                                                 |
| `chain_search`               | `"astar"` | The coupler insertion: `astar` or `bidirectional` (prefix search with the capacity check), `greedy` (the prototype's greedy local search, never with the capacity check, the coupler box or the coupler snap) |
| `research_ring_members`      | `2`     | How many ring members beside each window wire the repair draws again                                                                                   |
| `research_rounds`            | `4`     | The rounds of the repair's local pass                                                                                                                  |

The capacity check:

| Key                          | Default  | Meaning                                                                                                                                                                              |
| ---------------------------- | -------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `capacity_check`             | `true`   | Whether the insertion runs the step checks, the whole-chip check and the global SAT search; off, the chains are settled by cost alone                                                |
| `chain_rule_refusals`        | `1500`   | How many steps the capacity rule may refuse before a run of options joins a chain; then the chain is searched again without the rule                                                 |
| `chain_end_blacklist`        | `true`   | Whether the search under the capacity rule blacklists the pairs of options at an end of a chain that close the wires there                                                           |
| `chain_slot_blacklist`       | `true`   | Whether it blacklists the pairs of options whose edge gets fewer crossing slots than wires must cross it                                                                             |
| `local_ring_order`           | `true`   | Whether a local check keeps the wires in their ring order at the gates between the ends of wires of the ring                                                                         |
| `edge_launcher_guard`        | `true`   | Whether a chain's launcher keeps a straight run `clearance` cells longer, for each launcher between, against the chain's own edges                                                   |
| `coupler_merge`              | `true`   | Whether two neighbouring couplers of a chain whose edge no plain wire must cross offer merged options only: both pads as one unit, linked straight or by an eighth or a quarter turn |
| `bottleneck_wires`           | `10`     | The widest gap, in wires, that is still a bottleneck                                                                                                                                 |
| `bottleneck_rise`            | `2.0`    | The least rise of a gap profile on both sides of a minimum, in cells                                                                                                                 |
| `crossing_reach_cells`       | `10`     | The band beside a feedline edge where a wire may cross only at a right angle, in cells                                                                                               |
| `crossing_spacing`           | `1.414…` | The spacing of the crossing points of a stretch, in clearances                                                                                                                       |
| `slot_pin_cells`             | `10`     | The cells at each end of an edge where no slot lies                                                                                                                                  |
| `escape_straight_cells`      | `5`      | The straight run a slot's escape may take, in cells                                                                                                                                  |
| `escape_stub_margin_cells`   | `4`      | What an escape keeps from the walls of a port run, in cells                                                                                                                          |
| `capacity_margin`            | `1.06`   | The factor on the clearance a gate counts with, from `capacity_margin_from_wires` wires on                                                                                           |
| `capacity_margin_from_wires` | `3`      | The fewest wires the factor applies to                                                                                                                                               |
| `resonator_passage`          | `0.8`    | The narrowest gate a resonator passes at its own port run, in clearances                                                                                                             |
| `capacity_own_run_bonus`     | `false`  | Whether a gate at a wire's own port run takes that wire half a clearance more                                                                                                        |
| `detour_factor`              | `1.5`    | How much longer than its shortest way a demand may run through the graph                                                                                                             |
| `room_margin_cells`          | `10`     | The dead length at both ends of a straight run in the room report, in cells                                                                                                          |
| `room_channel_reach_cells`   | `80`     | The reach of the channel rule in the room report, in cells                                                                                                                           |
| `global_sat_runs`            | `8`      | The runs of options the global SAT search collects per segment                                                                                                                       |
| `global_sat_states`          | `8`      | The locally SAT states it keeps per chain outside the focus                                                                                                                          |
| `global_sat_tries`           | `200`    | The whole-chip combinations it tries                                                                                                                                                 |

The greedy insertion and its blind repair (`chain_search = "greedy"` only):

| Key                         | Default | Meaning                                                                                                              |
| --------------------------- | ------- | -------------------------------------------------------------------------------------------------------------------- |
| `greedy_repair_trials`      | `100`   | How many trials the blind repair may run per chip; `0` turns the repair off                                          |
| `greedy_repair_workers`     | `4`     | How many trials of a wave run at once, each in a forked copy of the stage; `1` runs them one by one in the stage    |
| `greedy_trial_rounds`       | `4`     | The most rounds a trial routes its wires in                                                                          |
| `greedy_trial_stale_rounds` | `1`     | How many rounds without a new best end a trial                                                                       |
| `greedy_trial_fail_margin`  | `1`     | A trial gives up once a round leaves more wires without a way than the bad wires and this many                       |
| `greedy_local_trials`       | `true`  | Whether a trial draws only what its turn unsettles and the bad wires (local rip-up and reroute); off, all feedline wires |
| `greedy_reach_check`        | `true`  | Whether a repair search floods its corridor first and skips a target the flood does not reach; changes no result     |

## Debug Pages

A run writes debug pages when its `config.toml` has a `[debug]` section with a
page turned on, or when `mqt-scpd plan` runs with `-d`, which turns every page
on. The Final stage then records what the pages need, one JSON record at a time,
and the run keeps the records under `<run>/debug/data/<kind>.jsonl.gz`. The
pages are built from the records when the stage ends and link from
`<run>/debug/index.html`; `mqt-scpd debug <run>` builds them again from the
records, and `mqt-scpd debug <run> --serve` runs the stage to the end of its
coupler insertion and serves the capacity graph on a local page whose tab moves
a coupler to another option. The core writes no file.

| Key                                         | Page                                                                                                                                                                                                                                             |
| ------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `html`                                      | `index.html`: the links, the lines the run said and what every phase came to                                                                                                                                                                     |
| `pre_feedline_routing_dashboard`            | A table of the pre-feedline routing: a row per wire, the columns grouped by round, the plain search and each relaxation level; each cell opens the page of its search (`#search-<n>`), with what the records say of it and the picture in layers |
| `pre_feedline_refinement_dashboard`         | The same table for the pre-feedline refinement                                                                                                                                                                                                   |
| `feedline_insertion`                        | The coupler options and the capacity graph of the whole-chip check, on the page the graph is laid out on                                                                                                                                         |
| `local_sat`                                 | The feedline dashboard: a card per feedline with the step checks of the chain search and the states the global SAT search checked on it                                                                                                          |
| `global_sat`                                | The global dashboard: the result of the global SAT search, the states kept per chain and every combination with its verdict                                                                                                                      |
| `feedline_constrained_routing_dashboard`    | The table for the feedline-constrained routing                                                                                                                                                                                                   |
| `feedline_constrained_refinement_dashboard` | The table for the feedline-constrained refinement                                                                                                                                                                                                |

Every key is off by default. A run records only the kinds the pages it writes
need: `grid` and `search` for a dashboard, `coupler-options` and
`capacity-graph` for the insertion page, `step-check`, `step-skip`, `global-sat`
and `chain-state` for the SAT pages, and `phase`. The records are plain JSON,
one per line, so a script can read them without the pages.

A `step-check` record gives the option of every waypoint of the chain in
`options` and the coupler of every waypoint in `couplers` (null for a fixed
waypoint). Step `S` lays the edge from waypoint `S` to waypoint `S + 1` and adds
the option at waypoint `S + 1`; the options after it are 0. A `step-skip` record
has the same `chain`, `step`, `edge`, `options` and `couplers` and names in
`why` why the chain search dropped the step without a step check: the edge has
no way, it has no way within the step budget, or it costs more than the best run
so far. The `states` event of `global-sat` gives the option vectors of the
states a chain keeps in `options`, in the order it keeps them; the search
records it when it first collects the chain, so every chain a combination moves
has one. The `states` index of a chain in a `combination` event points into that
list, and index 0 is the committed state.

`global_sat` also records a `chain-state` for every state of a chain that the
global SAT search checks locally, whether the chain has a feedline edge at an
edge over its capacity or not. The first record of each chain the search
collects is the committed state, judged by the same two checks:

| Field       | Meaning                                                                                        |
| ----------- | ---------------------------------------------------------------------------------------------- |
| `chain`     | The chain (the feedline), by index                                                             |
| `committed` | Whether this is the state the commit left                                                      |
| `segment`   | The first waypoint of the segment whose runs reached the state; null for the committed state   |
| `span`      | The edges per segment                                                                          |
| `atOver`    | Whether the chain has a feedline edge at an edge over its capacity                             |
| `options`   | The option of every waypoint; a fixed waypoint keeps 0                                         |
| `couplers`  | The coupler of every waypoint; null for a fixed waypoint                                       |
| `moved`     | The couplers on another option than in the committed state, as `{coupler, from, to}`           |
| `check`     | The check that found the state SAT: `standing`, `alone`, or `none` when neither did            |
| `verdict`   | `SAT` when one of the two checks found the state SAT, else `UNSAT`                             |
| `lost`      | The wires the `standing` check judges and found without a way or crowded                       |
| `seconds`   | The time the slot checks of the state took                                                     |

The `standing` check keeps every other chain as the commit left it and routes
the chain's own wires, the free wires beside them and its terminal edges. The
terminal edges of the other chains stand: they are walls, inflated by the wire
clearance as every feedline edge is, and are not routed; as wires they only name
the mouths between the chains, and the graph of the check leaves them out. The
`alone` check routes the chain without the other chains: its own wires, the free
wires beside them and its terminal edges, as wires with their port runs at the
launcher and at the coupler. It runs only when the `standing` check finds the
state UNSAT.

The feedline dashboard (`local-sat.html`) has a card per feedline, with its
`f<n>` edges. Its badge comes from the local checks of the coupler insertion,
the step checks of the chain search: the feedline is SAT when a step check of
its last edge is SAT, UNSAT when it has step checks but none of its last edge is
SAT, and "no local check" when the chain search made none. The card lists the
step checks by edge: per edge its SAT options, or its UNSAT options when the
edge has no SAT option, and the other step checks behind a summary. A row gives
the edge, the option tried at the edge's far end (`c13: 2`, or
`launcher (end)`), the options of every waypoint, the verdict, the lost and the
closed wires, whether the capacity rule refused the step, the seconds and a
`graph ↗` and a `mover ↗` link. A line counts the options checked, SAT, UNSAT
and refused. A smaller badge gives the global SAT search's outcome for the
feedline: the number of its SAT states, UNSAT, or "not needed" when the search
collected no state of it. Its states follow in a second table: the SAT states,
and the UNSAT states behind a summary; a feedline with no SAT state lists its
UNSAT states. A state row gives the state number in kept order, the segment, the
moved couplers (`c13: 0→1`), the check, the lost wires and a `graph ↗` and a
`mover ↗` link. A bar filters the cards by the badge and searches them by
feedline, edge, coupler or wire. On the global dashboard (`global-sat.html`)
every state number of a combination links to its row on the feedline dashboard,
as `local-sat.html#chain-3-state-2`. A page built from a run's records has its
`graph ↗` and `mover ↗` links off: they need a coupler session.

### Coupler Session

`RunDirectory.coupler_session(config, reporter, verbosity, debug=None)` runs the
Final stage to the end of its coupler insertion, the global SAT search included,
and keeps the state (`pyscpd.CouplerSession`). `debug`, when given, is called
with the kind and the JSON text of every record the `[debug]` section asks for,
from that run and from every later call. Every method answers JSON:

| Method                                    | Answer                                                                                                                                      |
| ----------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------- |
| `couplers()`                              | Every coupler as it stands and every option of each                                                                                         |
| `set_option(coupler, option)`             | Puts a coupler on another option and draws its two feedline edges again                                                                     |
| `add_option(coupler, x, y, offset, port)` | Builds an option of a coupler by hand, centred on the cell (`x`, `y`); see below                                                            |
| `chains()`                                | Per chain: `couplers` (the coupler of every waypoint, null when fixed), `options` (the option of every waypoint) and `edges` (`f<n>` names) |
| `local_check(chain, options)`             | The two checks of a `chain-state` record on `options`, then the couplers go back                                                            |
| `step_check(chain, step, options)`        | The check of a `step-check` record at edge `step` on `options`, then the couplers go back                                                   |
| `graph()`                                 | The capacity graph of the chip as it stands                                                                                                 |
| `insertion_check()`                       | The whole-chip check of the coupler insertion                                                                                               |

`local_check` puts the chain's couplers on `options`, one per waypoint, and
draws their edges as `set_option` does. It then runs the `standing` and the
`alone` check on the session's wires and puts the couplers back. It answers
`chain`, `options`, `undrawn` (the chain's edges with no way) and, for
`standing` and `alone`, the `verdict`, the `lost` wires and the `graph` the
check judged, in the form of `final-capacity-graph.json`. A chain, an option
count or an option that does not exist raises `ValueError`.

`step_check` rebuilds a step check of the chain search. It puts the couplers of
waypoints 0 to `step + 1` on `options` and draws their edges as `set_option`
does, against the chip as it stands. The chain search drew them against the
prefix it grew, so the ways may differ from the search's own. The check then
judges what the step check judged: the chain's couplers up to the far end of
edge `step` and its edges 0 to `step`, with no other chain standing. It routes
and judges the chain's own wires and the free wires beside them. The prefix up
to edge `step - 1` is judged the same way, to give the wires the step closes. It
answers `chain`, `step`, `edge` (the slot of `f<edge>`), `options` (the
waypoints after `step + 1` on 0, as the record holds them), `verdict`, `lost`,
`closed`, `undrawn` and `graph`. A chain, a step, an option count or an option
that does not exist raises `ValueError`.

`local_reroute` rips up the wires of one feedline and routes them again, its
couplers on `options`, as the local benchmark reroutes a feedline: the
feedline's wires and the free wires beside it, under the feedline constraints,
every other wire ignored. The chip is then put back as it was. It answers
`chain`, `options`, `window` (the wires rerouted), `clean`, `failing` (the wires
left unrouted, open or crossing), `blocked` (who each open wire meets),
`rounds`, `seconds` and `wires`: every rerouted wire and every feedline edge of
the chain with its verdict and its way.

`add_option` builds an option by hand. The pad's centre takes the cell (`x`,
`y`), and the resonator is cut at the cell of its way before the insertion that
is nearest to that cell, as a centred option of `coupler_option_extension` is
cut. `offset` names the offset (0 to 7), or -1 for the first that fits: the
offsets of `coupler_offsets` first, then the others. `port` names the port (1 or
2), or 0 for the first that fits. Every test of the option generator applies,
except the shortfall test. An option that fits is appended to the coupler's
options, with `custom` true, and is always open. The coupler stays on its option
until `set_option` moves it. The answer gives `coupler`, `built`, `cell` (the
cut, as an index into the way), `option`, `offset` and `secondPort` of the
option built, and `tried`: every candidate refused, with its reason. A coupler,
a cell, an offset or a port that does not exist raises `ValueError`.

`couplers()` answers `{"couplers": [...]}`, the data of the `coupler-options`
record. The record holds the couplers before the chain search; `couplers()`
holds them as they stand. Per coupler:

| Field            | Meaning                                                                                                          |
| ---------------- | ---------------------------------------------------------------------------------------------------------------- |
| `index`          | The coupler, by index                                                                                            |
| `resonator`      | The resonator it belongs to                                                                                      |
| `chain`, `at`    | Its chain and its waypoint in the chain                                                                          |
| `chosen`         | The option it stands on                                                                                          |
| `jogs`           | Whether the chain search has opened its jog options                                                              |
| `edgeIn`         | The feedline edge into it                                                                                        |
| `edgeOut`        | The feedline edge out of it                                                                                      |
| `way`            | The resonator's way before the insertion: its ends and the cells where it turns                                  |
| `guardStoodDown` | Whether every option the jogs leave lies on a feedline of another chain, so that the search offers them all      |
| `options`        | Every option the generator made, below                                                                           |
| `refused`        | Every candidate of the generator that gave no option: `offset`, `secondPort`, `jog`, `reversed`, `places`, `why` |

A refused candidate is one offset, port and jog for which no place of the
resonator's way fits; `places` counts the places tried and `why` gives the
reason the last one was refused. An offset that `coupler_offsets` leaves out is
a refused candidate too, with `secondPort`, `jog` and `reversed` null and
`places` 0. Per option, `open` says whether the chain search offers it, and
`closed` says why it does not: null, or `{"kind", "why"}` with the kind
`jog-locked` (the coupler has not opened its jogs) or `on-feedline` (the body
lies on a feedline edge of another chain). `onFeedline` names those edges; when
the guard stands down an option can lie on a feedline and still be open. The
other fields of an option are `index`, `orientation`, `offset`, `secondPort`,
`jog`, `reversed` (the direction of the jog), `centred`, `extension`, `custom`
(placed by hand with `add_option`), `moved`, `centre`, `anchor`, `in`, `out`,
`pad`, `lead` and `resonator` (the resonator's length left, in layout units).

### Coupler Server

`mqt-scpd debug <run> --serve [PORT]` builds a coupler session with `local_sat`
and `global_sat` on, keeps the records of its run in memory and answers on
`http://127.0.0.1:PORT` (8765), one request at a time:

| Route                                                    | Answer                                                                                                     |
| -------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------- |
| `GET /`                                                  | The capacity graph of the chip as it stands, with the coupler tab                                          |
| `GET /sat`, `GET /global`                                | The feedline and the global dashboard, with live links                                                     |
| `GET /graph?step=S&chain=C&options=a,b,c`                | The graph of the step check of feedline `C` at step `S`, rebuilt by `step_check`; the couplers go back     |
| `GET /graph?chain=C&options=a,b,c&check=standing\|alone` | The graph of that local check; the couplers go back                                                        |
| `GET /graph?combination=K`                               | The graph of the whole-chip check on combination `K`; the couplers go back                                 |
| `GET /mover?chain=C&options=a,b,c`                       | Puts feedline `C` on the options, keeps them and opens `/` on its first edge with the coupler tab          |
| `POST /option`                                           | `{"coupler", "option"}`: puts one coupler on another option                                                |
| `POST /options`                                          | `{"moves": [{"coupler", "option"}]}`: puts several couplers on other options                               |
| `POST /place`                                            | `{"coupler", "x", "y", "offset"?, "port"?}`: builds an option by hand and puts the coupler on it           |
| `POST /undo`                                             | Takes the last move back                                                                                   |
| `POST /reset`                                            | Puts every feedline back on its committed options; `POST /undo` takes the reset back                       |
| `POST /check-all`                                        | Checks every feedline locally                                                                              |
| `POST /reroute?chain=C`                                  | Rips up and reroutes the wires of feedline `C` alone on the options it stands on (`local_reroute`)         |
| `GET /state.json`                                        | The options of every chain, the whole-chip verdict and the local checks of the chains checked since a move |
| `GET /graph.json`, `GET /couplers.json`                  | The capacity graph and the couplers as data                                                                |
| `GET /bench/local`, `GET /bench/global`                  | The pages of the SAT benchmarks, from the tables in `<run>/sat-bench`, with live links                     |
| `GET /graph?bench=local&case=ID&chain=C`                 | The window slot check of feedline `C` on the state of run `ID`; the couplers go back                       |
| `GET /graph?bench=global&case=K`                         | The whole-chip check on the state of global case `K`; the couplers go back                                 |
| `GET /routed?bench=local&case=ID&chain=C`                | The capacity graph of the state of run `ID`, its wires drawn along the ways the rip-up laid                |
| `GET /routed?bench=global&case=K`                        | The capacity graph of the state of case `K`, its wires drawn along the ways the feedline routing laid      |
| `GET /status.json`                                       | How far the session is; see below                                                                          |

The server answers from the first second. It builds the session on a thread of
its own, and the stage releases the GIL while it runs. Until the session stands,
`GET /status.json` says how far the stage is:

```json
{
  "building": true,
  "failed": false,
  "error": null,
  "phase": "outer recovery",
  "task": "coupler insertion",
  "detail": "chain 2",
  "done": 1,
  "total": 4,
  "seconds": 5.4,
  "records": { "step-check": 21, "step-skip": 1 },
  "lines": ["outer recovery: drawn 58/58 · unrouted 0 · open 0"]
}
```

`phase` is the label of the last step the stage reported, `task` to `total` its
last progress update, `records` the number of records so far by kind, and
`lines` the last 200 lines the stage said. `seconds` stops when the session
stands. Meanwhile `GET /sat` and `GET /global` show the records so far under a
status bar with a progress bar, with the graph and mover links off. Every 1.5 s
the page reads `status.json`. When the number of records grows, the page fetches
itself again and swaps the dashboard in place; the filter, the search text, the
open lists and the scroll position stay. When the session stands, the page loads
once more with its live links. The bench pages answer too, since they read their
tables alone. Every other route answers `503`: an HTML page that shows the
progress and loads itself again when the session stands, or `{"error"}` for data
and moves. When the session cannot be built, `failed` is true, `error` says why,
and the pages show the error and the last lines. Ctrl-C stops the stage at its
next line or progress update.

The banner of a `/graph` page names the check, its verdict and its lost wires,
and compares the verdict with the record of the search. It marks a mismatch in
red. A step check is compared with the first `step-check` record of the same
chain, step and options; the banner says when there are several or none. The
search judged a chain state with every other chain on the commit, so the banner
also names the feedlines that stand elsewhere now. The committed options are
those of the committed `chain-state` record, or those the chain stood on when
the session started.

After every move the server checks each moved feedline locally (`standing` and
`alone`) and the chip as a whole (`insertion_check`), and draws the capacity
graph again. A move answers `action`, `edges`, `lines` and `verdicts`:

```json
{
  "local": [
    {
      "chain": 2,
      "options": [0, 3, 0, 3, 3, 0],
      "undrawn": [],
      "standing": { "verdict": "SAT", "lost": [] },
      "alone": { "verdict": "SAT", "lost": [] }
    }
  ],
  "global": { "verdict": "UNSAT", "lost": [], "over": ["g20"] }
}
```

`over` names the edges over their capacity. The coupler tab shows the three
verdicts and has buttons to undo, to reset and to check every feedline. A move
that fails answers `400` with `{"error"}` and moves nothing.

`POST /place` builds an option by hand with `add_option` and puts the coupler on
it as `POST /option` does. The server then checks the feedline and the chip
again. The answer is that of a move, with `placed` added: what `add_option`
answered. When no option fits, nothing moves and the answer gives `placed` with
`built` false. The coupler tab draws the resonator's way of the coupler picked
as a dotted line. The button "Place an option" turns placing on: each click on
the chip then places an option there, with the offset and the port of the two
list boxes ("first that fits" by default). Escape turns placing off. The log
gives the reason of every candidate refused. `POST /undo` puts the coupler back,
and the option stays among the coupler's options.

On the page of one feedline (`/feedline?chain=C`) the coupler tab also has the
button "Rip up and reroute feedline C". It asks `POST /reroute?chain=C`, which
reroutes the feedline on the options it stands on, a move made by hand included,
and puts the chip back. The log says whether the reroute came out clean, which
wires failed and who each open wire meets, and gives every round of the pass.
The rerouted ways are drawn over the chip until the page loads again: a failing
wire in the colour of an edge over its room, the feedline's edges dashed. The
box "rerouted ways" hides them.

The coupler tab lists every option of the coupler picked: the option it stands
on, the open options and the closed ones with the reason, and then the refused
candidates with the places tried and the reason. A list box filters the list by
these kinds and counts each; `#coupler=8&kind=refused` in the address picks a
coupler and a kind. The pointer on an option row marks its pad on the chip.
Every option can be moved to, a closed one too. The column "Chain search" joins
the `step-check` and `step-skip` records of the run per option. A record counts
for the options at both ends of its edge, and the option at the far end is the
one the step tried. The column gives how often the search tried the option, the
SAT, UNSAT and refused checks with the lost and closed wires, and the dropped
steps with their reasons. An option with only SAT checks that does not stand is
"not chosen: SAT but more expensive". An open option with no record is "never
reached by the search". In the served page, links open the graph of one SAT, one
UNSAT and one refused check (`/graph?step=S&chain=C&options=...`). The insertion
page of a run's records shows the same list without the links and the moves.

## SAT Benchmarks

Two benchmarks measure how well the capacity check predicts the routing. The
**local** benchmark takes a feedline, applies a run of options to its segment,
and compares the slot check of that feedline alone with a rip-up and re-route of
its wires alone. The **global** benchmark takes a whole-chip state and compares
the whole-chip check with the feedline routing of the chip. Each case falls into
one of four classes:

| Class                | The check says | The routing ends |
| -------------------- | -------------- | ---------------- |
| SAT and clean        | SAT            | with no bad wire |
| SAT but failing      | SAT            | with a bad wire  |
| UNSAT but clean      | UNSAT          | with no bad wire |
| UNSAT and failing    | UNSAT          | with a bad wire  |

The agreement is `(SAT and clean + UNSAT and failing) / all`. A case in the
second class is the check too lax; a case in the third is the check too strict.
`mqt-scpd sat-bench {local|global} <run>` runs a benchmark on a run directory;
`docs/benchmarks.md` describes the command and its pages. The tests in
`test/python/benchmarks/` run the same measurement on the benchmark chips with
`MQT_SCPD_SAT_BENCHMARKS=1 uvx nox -s sat_benchmarks`. They take hours on the
large chips, so the ordinary test suite leaves them out.

A case of the local benchmark is one feedline of one run. The slot check judges
it by its **window**: the feedline's wires and the free wires beside them,
routed alone. The terminal edges of the other feedlines stand in the graph to
name the mouths between the chains and are not routed. The `/graph?bench=local`
page runs that check again on the session: it puts the couplers on the run's
options, takes the capacity graph of the chip, keeps the window's wires and the
terminal edges, marks those of the other feedlines as standing and checks it by
the crossing slots (`pyscpd.slot_check`). A window wire is lost when it has no
way or passes an edge over its capacity. The benchmark judged the chip after the
feedline routing, with the run's edges as the segment search drew them; the
session judges the chip after the insertion, with the edges drawn again by
`set_option`. The banner says so and marks a verdict that differs from the
table.
