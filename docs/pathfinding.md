# Pathfinding

The planner works in continuous space, not on a grid. The robot is a convex
polygon (a 400 mm equilateral triangle with a **flat side facing forward**, one
vertex pointing back, every corner cut by 80 mm because the real body is not a
sharp triangle), stones are rotated rectangles and the opponent is a
400 x 400 mm octagon, so the robot is never approximated by a circle.

## How it works

The core planner (`plan_path`) is unchanged and fast: it plans the geometry with
the hull rotated to the goal heading.

1. **Configuration obstacles.** For each obstacle `O`,
   `C_obs = O (+) (-robot(goal.a))` is the set of robot positions that collide
   with it. `C_obs` depends on heading; planning at the goal heading is what the
   controller steers towards. The hull is expanded with `offset_polygon`
   (`ROBOT_CLEARANCE` = required gap + 5 mm), which moves every edge out by
   exactly the margin while keeping the vertex count — so the corridor is
   uniform and the config-space / visibility-graph size (and planning time) is
   unchanged. (A radial vertex push, `inflate_polygon`, only reaches ~half the
   margin at edge midpoints; a Minkowski `grow_polygon` adds vertices and slows
   the search.)
2. **Search.** A* over the visibility graph of the union of those polygons: an
   edge exists when the segment stays outside every `C_obs`.

Then heading is assigned afterwards, so the plan is drivable and smooth:

3. **Assign headings with a clearance-aware DP.** The path is resampled every
   ~60 mm and a dynamic program chooses a heading per sample over a set of
   candidates (15 deg apart) plus the exact start/goal headings. Its cost
   minimises **total spin** (`alpha * |dtheta|`) so the robot keeps a steady
   heading and stones stay in the grippers, charges rotation **extra where the
   feasible heading set is narrow** (tight passages) so it prefers to turn where
   there is room and strafe through the gap at a fixed heading, and mildly
   rewards clearance. Transitions are capped at a turn rate (`deg/mm`), capped
   tighter when a stone is carried. The **last sample is pinned to `goal.a`**, so
   the robot arrives already facing the target — no arrive-then-spin. Feasibility
   needs the exact footprint to keep the required gap (`REQUIRED_CLEARANCE`,
   15 mm) from every collider at every sample, so it never picks a heading that
   hugs a stone; it also pulls toward a little more room. The final path is
   re-checked at five points per segment and any segment under 15 mm is
   widened and re-planned; a path that still cannot reach 15 mm is refused
   (returns no path) rather than hugging an object.

   Obstacles farther than the footprint's radius plus the requirement are
   skipped per sample: no heading can bring a part that close, so the DP only
   tests the handful of stones actually beside the corridor.
4. **Retry with more room.** A heading failure means the geometric corridor
   cannot be driven: either a sample has no feasible heading at all, or the turn
   budget cannot reach the goal heading. Both are answered by widening the search
   shape and planning again (a different corridor is often feasible), and the
   wider shape also gives the DP more headings to choose from. The retries are
   bounded (6 attempts, ending with a disc footprint that fits at any heading),
   and the exact clearance check runs at the end regardless.
5. **Re-tweak if it grazes between samples.** The footprint is re-checked at the
   segment midpoints; a remaining graze widens the clearance and re-plans. When a
   stone is carried the footprint is large and many tight tables are genuinely
   unreachable — that is reported as "no path", not a graze. The retry loop
   stops when the re-rank's hard time budget is spent, so one awkward goal
   cannot stall the 20 ms control loop on its own.

Turning is never instant: `path[i].a` changes by a bounded amount per unit
distance, which is what stopped the robot spinning 180° over 20 cm, and the DP
keeps the total spin down to roughly the net rotation that is actually needed.

The rotation is also spent **early**: the reference heading the DP tracks moves
towards `goal.a` at 75% of the allowed turn rate, so the spin happens where the
corridor is wide instead of in the last metres in front of the quarry cluster.
Tracking a linear ramp instead put the median rotation at 85% of the path; this
brings the median to 25% (and 9% at the first quartile). The reference is
rate-limited on purpose — asking for more turn than the robot can physically make
only pushes the DP into grazing between samples.

The table border is four walls inflated by the robot, and the four corners carry
protected zones (300 mm along x, 200 mm along y) the robot may never touch.

## Output

`pathfind()` returns a list of `position_t`, one per waypoint, with `x`, `y` and
the **heading target** `a` for that point. `DriveControl::drive` already steers
to each point's `a`, so no controller change is needed. The last point carries
the requested goal heading.

A start inside a `C_obs` at its heading is moved out to the nearest free point.
A goal inside a `C_obs` cannot be reached: `pathfind()` returns 0 and logs why.

## Carried stones

The robot can hold up to six stones, one per gripper face (wall 1-4, gate 1-2),
each a 320 x 110 mm block placed at a fixed offset in the robot frame (copied
from `rework_pathfinding`). `pathfindSetGrippers(bool[6])` marks which faces
carry a stone; the planning footprint is the chassis plus each stone block as a
separate convex part, and their hull is only used as a cheap conservative
pre-test. Carrying a stone therefore does not fill the notch between the
grippers, which is real space the robot can drive into. Test mode
starts with every gripper empty and fills one face per quarry stone it picks
up, so the footprint grows and the planned path changes as it collects stones.
On the real robot `Robot::update()` mirrors the stones each `ActuatorFace`
reports holding into `pathfindSetGrippers()`, so the planned footprint and the
stones drawn on the display follow the actual actuators.

The six face offsets and stone size are constants in `pathfind.cpp`. With stones
attached the footprint is much larger, so many random test tables are genuinely
unreachable — that is the geometry, not a planner bug.

A **back** face (wall 3/4) can only be used when the gate on the same side
(gate 1/2) is already holding a stone: `pathfindGripperAvailable()` rejects the
back-right gripper unless the right gate holds a stone, and likewise on the
left.

## Multiple goals

`pathfindBest(start, goals[], n, path[], length, chosen)` ranks up to
`PATHFIND_MAX_GOALS` (20) destinations in **one** search and returns the path to
the cheapest reachable one, plus its index. Planning each goal separately would
repeat the expensive visibility search 20 times; instead:

1. `plan_path_best` builds the configuration space once on a **heading-independent
   disc** (the chassis disc, which fits at any heading), so a single space serves
   every goal, then runs **one Dijkstra** from the start over the shared visibility
   graph. The first goal node settled is the cheapest; the cost to every goal is
   returned for ranking.
2. The cheapest goal is then re-planned with the exact evidence (`planOneGoal`:
   tight footprint at the goal heading, heading DP, retries). If that exact plan
   rejects the goal (tight fit with stones), the next-cheapest is tried.

The cost is therefore near a single plan rather than 20, which is what makes
weighing many stones/quarries affordable inside one control tick.

### The exact re-rank

`pathfindBestExact` is the variant that compares candidates on their **exact**
plan instead of trusting the ranking: every candidate gets its own `planOneGoal`
(tight footprint, contact exception for its own target stone, heading DP,
verification). That is tens of milliseconds per goal, so the same shared search
is used as an **ordering** pass over the whole set:

- one `plan_path_best` on the chassis disc (a few ms, skipped below 5 goals)
  gives an optimistic length per goal, and candidates are visited cheapest first;
- the visit order is not monotonic in the lower bound used for pruning, so the
  loop carries suffix minima of that bound and stops as soon as *no* remaining
  candidate could beat the plan in hand;
- a goal the shared search cannot reach is *tried last*, never dropped: the disc
  ignores the carried stones, so it can be pessimistic about a real solution;
- the soft/hard budgets (100/150 ms) are measured from the start of the ranking,
  and each goal's retry loop is bounded by the same deadline.

Measured over ~450 re-ranks per build, the ordering pass costs ~4 ms on a
many-goal set and takes the 90th percentile re-rank from 75 ms to 45 ms while
leaving the median (few goals) untouched.

Ranking prices the turn as well as the drive: `pathfindGoalCost` adds
`300 mm / 180 deg` per degree of net spin to the geometric length (using the
short way round). So a goal 100 mm away that needs a 180 deg turn costs
`100 + 300 = 400 mm` and loses to a 250 mm goal that is already aligned — the
robot no longer prefers a close target that would force a big spin.

## Code layout

| File | Contents |
|---|---|
| `navigation/geom.hpp/.cpp` | Vectors, convex polygons, distances |
| `navigation/convexPathfind.hpp/.cpp` | Geometry planner (`plan_path`, multi-goal `plan_path_best`) |
| `navigation/pathfind.hpp/.cpp` | API, clearance-aware heading DP, `pathfindBest`, `pathfindReanchor`, fit re-tweak |

## Web display

`GET /get_global` and `GET /get_pathfinding` return:

```json
{
  "obstacles": [{ "kind": "stone", "corners": [{"x": -160, "y": 145}] }],
  "robot": [{"x": 115.5, "y": 200}, {"x": 115.5, "y": -200}, {"x": -230.9, "y": 0}],
  "stones": [{"x": 118, "y": 118}, {"x": 228, "y": 118}, {"x": 228, "y": -118}, {"x": 118, "y": -118}],
  "grippers": [{ "x": 118.4, "y": -165, "a": 0, "active": true }],
  "path": [{ "x": 0, "y": 1200, "a": 12.0 }],
  "found": true,
  "length_mm": 2790.0
}
```

- `robot` is unrotated; the frontend places it at a point and applies that
  point's `a`. Its front is the flat side at +x.
- `path` carries a heading `a` per point, so the display draws the footprint at
  every pose and an arrow marking which way is forward.
- `obstacles[].kind` is one of `stone`, `opponent`, `corner`, `wall`, `gate`
  or `tower`. The wall zones that hold stones are exported as `wall`, `gate`
  or `tower` according to the construction they received, so the display can
  draw built walls and gates distinctly.
- The table border walls (the field's bounding polygon) are still used for
  planning but are not exported; the display shows stones, the opponent, the
  protected corner zones, the built walls/gates/towers, the robot and the path.


The table state also carries the **quarries** (fixed game positions from
`QUARRY_POSITION`). Each entry has `x, y, a, nb, taken` (`taken` = `nb == 0`),
so the UI/consumers know which quarries still hold a stone. Test mode randomises
that state each table; the display draws a green ring when a stone is present and
a grey ring once it has been taken.

A `table.looseStones` array holds stones lying loose on the table (not in a
quarry), as 110 mm cubes; test mode drops one at a random spot each table and
the planner treats it as an obstacle.

## Testing locally

```bash
./build.sh run     # test mode: re-randomises the table and plans every 500 ms
./build.sh test    # planner invariants, multi-goal selection, and the benchmark
```

In `./build.sh run` the table is planned with an incremental cadence so the
display shows continuous motion:

- a **full** multi-goal calculation at the start, then every 500 ms (and
  immediately whenever the robot reaches its target), so the ranking follows
  the opponent and any newly freed gripper. A periodic re-rank keeps the target
  in hand unless another quarry/gripper/side is at least 100 mm cheaper
  (`pathfindGoalCost`), so near-equal candidates do not make it flip-flop. A
  failed plan is retried for up to 2 s, then the world is re-rolled; a scenario
  also ends as soon as every gripper is loaded. Each scenario rolls a fresh
  world (seeded from the clock), and the robot starts on the yellow (-y) side. The candidates are, for every **free gripper face** and
  **both approach sides** of a stone, the pose that takes each quarry stone
  still on the table, so it chooses the best quarry *and* gripper together,
  like the actions do (a loose stone lying on the table is just an obstacle,
  never a target). Only the quarries in the middle of the table really have two
  usable approach sides; for one against a wall the outward pose would be off
  the table and is rejected before any geometry is computed. Candidates are
  taken one per face/side pair per round, with the quarry order rotated per
  pair, so the cap is spread evenly and no gripper or quarry drops out. Each candidate is
  planned exactly and compared with
  `pathfindGoalCost` (path **+ turn**, 300 mm per 180°) via
  `pathfindBestExact` — the shared-disc ranking of `pathfindBest` cannot
  represent poses that sit ~7 cm from a stone, so it would skip them. Candidates
  are tried cheapest-lower-bound first (straight line + turn) and the loop stops
  as soon as the remaining bounds cannot beat the best, so a re-rank does not
  plan all 32 candidates when one is clearly best. The
  chosen pose leaves the gripper about 7 cm short of the stone, measured on the
  quarry's own axis so the last approach runs straight along the gripper normal.
  The gripper only reaches the stone at that distance, so a face whose footprint
  cannot clear the stone there (another stone in the way, or carried stones in
  the way) is refused as a candidate instead of parking further back and taking
  the stone anyway. Every stone therefore stays a planning obstacle: the path is
  never routed through a stone, and the pose has to be drivable on its own. It becomes the robot's target. Inside the
  last 80 mm the sim stops re-anchoring (a near-zero remainder is infeasible for
  the heading DP) and drives straight onto the pose until it sits exactly on it,
  position and heading. Then it **takes the stone** (the quarry is emptied and
  that gripper now carries it) and immediately re-plans the next best target in
  the same world;
- between full plans, **every loop step** nudges the start onto the cached path
  and recalculates only the remainder with `pathfindReanchor` (heading DP, no
  visibility search). The simulated robot advances along the path and turns
  toward its heading target, so the display shows it driving and rotating until
  it arrives.

The `pathfind_bench` group is a testbench for the shared multi-goal search: it
generates random tables, cross-checks the chosen goal against a per-goal naive
baseline (it must be reachable and within 3% of the shortest), and prints the
timing of one shared 20-goal call versus twenty `plan_path` calls. Run it alone
with `robot_tests pathfind_bench` inside the container.
