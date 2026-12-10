# Pathfinding

The planner works in continuous space, not on a grid. The robot is a convex
polygon (a chamfered triangle, flat side facing forward), stones are rectangles,
the opponent is a 400 mm octagon, and the table border plus four protected corner
zones are walls. The robot is never approximated by a circle.

## Layout

| Where | What |
|---|---|
| `core/include/navigation/pathfind.hpp` | `Pathfind`: the object the robot owns |
| `core/src/pathfind/` | `Pathfind` implementation + per-goal retry/ranking |
| `pathfind/include/navigation/PathfindEngine.hpp` | Pure engine: footprint, heading DP, constants |
| `pathfind/src/` | `geom`, `convexPathfind` (A*/Dijkstra), `footprint`, `headingDp` |

`Pathfind` lives in `core`, so it reads the world directly: `updateWorld()` (called
from `Robot::update()`) snapshots the table (quarries, loose stones, built wall
zones, opponent) and the carried stones from the actuator faces. The engine in the
`pathfind` module is pure geometry and never touches `Robot`/`TableState`.

## How a path is planned

1. **Configuration obstacles.** For each obstacle `O`, `C_obs = O + (-robot@goal.a)`.
   Each edge is pushed out by `ROBOT_CLEARANCE` (required gap + 5 mm) with
   `offset_polygon`, which keeps the vertex count so the search stays small.
2. **Search.** A* over the visibility graph of those polygons at the goal heading.
   A start inside an obstacle is walked out; a goal inside one is unreachable.
3. **Headings.** The path is resampled (~30 mm) and a DP picks a heading per sample
   from 15-degree candidates. It minimises total spin (stones stay in the grippers),
   charges turns more where the feasible set is narrow, caps the turn rate (tighter
   when carrying), and pins the last sample to `goal.a`. Feasibility needs the exact
   footprint to keep `REQUIRED_CLEARANCE` (15 mm) from every collider at every sample;
   a plan that still grazes is refused, not kept.
4. **Retry with more room.** A graze or a blocked heading widens the search shape and
   re-plans: driving clearance, then contact clearance, then a heading-independent
   disc. If none works the goal is reported unreachable.

## Multiple goals

`planBest` ranks up to `PATHFIND_MAX_GOALS` goals in one shared Dijkstra on the
chassis disc (which fits at any heading), then re-plans the winner exactly.
`planBestExact` plans every candidate exactly, using the shared search only to
order them and a lower bound to stop early within a time budget. Both rank by
`goalCost` = length + `300 mm / 180 deg` per degree of net turn, so a close goal
that needs a big spin does not beat a slightly farther aligned one.

## Footprint and grippers

The collision shape is the chassis plus one convex part per carried stone; the
convex hull of those parts is only a cheap conservative pre-test, so the notch
between two loaded front grippers (real space) stays drivable.

A face is one of the six grippers (wall 1-4, gate 1-2). A back wall can only be
used after the gate on the same side holds a stone; that rule is
`gripperAvailable()` in `ActuatorsControl`. Faces with no actuator are marked
`disabled` and skipped. Stone size and the carried-stone offset are constants in
`defs/constante.h` (`STONE_LENGTH`, `STONE_WIDTH`, `STONE_CENTER_OFFSET_MM`).

## API

```cpp
robot.pathfind.updateWorld();                       // once per tick
robot.pathfind.plan(start, goal, path, length);     // one goal
robot.pathfind.planBest(start, goals, n, path, length, chosen);
robot.pathfind.planBestExact(start, goals, targetStones, n, path, length, chosen);
double c = Pathfind::goalCost(length, startHeading, goalHeading);
```

`path` is a `position_t[PATHFIND_MAX_POINTS]`, one waypoint per entry with `x`,
`y` and the heading target `a`. A start inside an obstacle is moved out; a goal
inside one returns 0 and is logged.

## Web display

`to_json(json&, const Pathfind&)` (a free function, like `TableState`/`Robot`)
provides the scene for the display: `obstacles` (each with a `kind`),
`robot` (unrotated chassis), `stones` (carried, in the robot frame), `grippers`
(pose + `active`), `path` (with per-point `a`), `found` and `length_mm`.

## Testing

`tests/test_pathfind.cpp` tests the algorithm directly (no `Robot`): `plan_path`,
`plan_path_best`, `goalCost`, the footprint builders and the heading DP.
`pathfind_bench` cross-checks the shared multi-goal search against a naive
per-goal baseline and prints timing.

```bash
./build.sh test    # all groups, including pathfind + pathfind_bench
```
