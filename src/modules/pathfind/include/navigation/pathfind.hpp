#pragma once

#include "defs/structs.hpp" // quarry_t, wallZone_t, position_t
#include "utils/json.hpp"

/// Upper bound on the points a planned path can contain.
constexpr int PATHFIND_MAX_POINTS = 256;

/// Gripper faces that can hold a stone: wall 1-4, gate 1-2.
constexpr int PATHFIND_GRIPPER_COUNT = 6;

/// Marks which grippers currently carry a stone. The footprint grows to include
/// the held stones, so planning and the display follow the real silhouette.
void pathfindSetGrippers(const bool active[PATHFIND_GRIPPER_COUNT]);

/// True when gripper face `face` is free (not holding a stone).
bool pathfindGripperAvailable(int face);

/// Distance from a gripper face to the centre of the stone block it carries,
/// measured along the face normal (mm). A face sits flush with the inner edge
/// of its stone, so this is half the block depth. Used to seat a construction
/// on its zone instead of on the cup.
double pathfindStoneCenterOffset();

/// Poses the robot so gripper face `face` lines up with `stone`, kept a standoff
/// in front of it so the goal is drivable. The heading aligns the face with the
/// stone. Returns false for an invalid or occupied face.
///
/// A stone can be gripped from either of its two faces, so `side` selects the
/// approach: 0 puts the robot on the stone's -`a` side, 1 on the opposite side
/// with the heading turned 180 degrees. Both are geometrically valid; which one
/// is usable depends on what surrounds the stone.
bool pathfindTakePose(int face, position_t stone, int side, position_t& out);

/// Same, approaching from side 0.
bool pathfindTakePose(int face, position_t stone, position_t& out);

/// Diagnostic counters for the last batch of pathfindTakePose calls: poses
/// refused because they would leave the table, and poses refused because the
/// gripper could not reach the stone at the nominal standoff.
void pathfindResetTakePoseRefusals();
void pathfindTakePoseRefusals(int& off_table, int& unreachable, int& blocked);

/// Plans a path around the stones, wall areas and opponent.
///
/// @param path           buffer of at least PATHFIND_MAX_POINTS entries
/// @param path_length_mm polyline length in millimetres
/// @return number of points written, or 0 when the goal is unreachable
int pathfind(position_t start, position_t goal, position_t path[], double& path_length_mm);

/// Upper bound on the goals pathfindBest() and pathfindBestExact() can consider
/// in one call.
constexpr int PATHFIND_MAX_GOALS = 32;

/// Estimated drive cost of a candidate goal, in millimetres: the geometric path
/// length plus the spin needed to finish at its heading, priced so that 180 deg
/// of turning costs about 300 mm of driving. This keeps a very close goal that
/// needs a big turn from looking cheaper than a slightly farther aligned one.
/// `length_mm` may be +inf (unreachable), which propagates.
double pathfindGoalCost(double length_mm, double start_heading, double goal_heading);

/// Plans to the cheapest reachable of several goals using one shared search.
///
/// All goals are ranked in a single geometric search (one configuration space,
/// one Dijkstra), then only the cheapest goal is refined with the exact
/// footprint and heading schedule. This keeps the cost near a single plan
/// instead of one per goal, which matters when weighing many stones at once.
///
/// @param goals          candidate goals (heading `a` is honoured)
/// @param goal_count     number considered, clamped to PATHFIND_MAX_GOALS
/// @param path           buffer of at least PATHFIND_MAX_POINTS entries
/// @param path_length_mm polyline length in millimetres
/// @param chosen_index   set to the index of the chosen goal, or -1
/// @return number of points written, or 0 when no goal is reachable
int pathfindBest(position_t start, const position_t goals[], int goal_count, position_t path[],
                 double& path_length_mm, int& chosen_index);

/// Plans each candidate goal exactly and returns the one with the lowest
/// length + turn cost (like the actions). Use this when candidates sit close to
/// obstacles, where the shared-disc ranking of pathfindBest() is too
/// conservative and would skip them.
/// `targetStones[i]`, when non-null, is the stone goal `i` takes: that stone is
/// exempt from the driving clearance (the robot may touch it, not cross it).
int pathfindBestExact(position_t start, const position_t goals[], const position_t targetStones[],
                      int goal_count, position_t path[], double& path_length_mm,
                      int& chosen_index);

/// Re-anchors a cached path to a new start, without any visibility search.
///
/// Projects `start` onto the cached polyline (nudging the start onto the path),
/// drops the already-traversed prefix, then re-assigns headings from the
/// current heading to the cached goal heading with the clearance-aware DP. This
/// is the cheap per-step update to use between full multi-goal plans.
///
/// @param cached       the previously planned path (x, y, a), count >= 2
/// @param cachedCount  number of cached points
/// @param out          buffer of at least PATHFIND_MAX_POINTS entries
/// @return number of points written, or 0 when the remainder cannot be re-anchored
int pathfindReanchor(position_t start, const position_t cached[], int cachedCount, position_t out[],
                     double& path_length_mm);

/// Remembers the zones the obstacles are rebuilt from on every pathfind().
///
/// Takes plain defs structs (not TableState/Robot) so this module does not
/// depend on the core module, which depends on it. The arrays are read on each
/// plan, so the caller may update the stones between calls.
void pathfindSetup(const quarry_t* quarry, int quarryCount, const quarry_t* looseStones,
                   int looseCount, const wallZone_t* wallZone, int wallZoneCount);

/// Updates the opponent position; it survives the per-call rebuild.
/// Use OPPONENT_POS_UNKNOWN (x >= 2000) to clear it.
void pathfindSetOpponent(position_t opponent);

/// Obstacles and the last planned path, for the web display.
void pathfindToJson(json& out);
