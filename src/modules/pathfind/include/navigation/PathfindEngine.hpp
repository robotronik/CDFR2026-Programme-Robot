// Pure pathfinding engine: geometry, footprints and heading assignment. This
// is what the core module uses to *calculate* paths; it depends only on defs and
// the convex geometry, never on Robot/TableState.

#pragma once

#include <array>
#include <vector>

#include "defs/constante.h" // GRIPPER_POSITION
#include "defs/structs.hpp" // position_t
#include "navigation/convexPathfind.hpp"

namespace pf {

using planner::PlanInput;
using planner::PlanOutput;
using planner::Polygon;
using planner::Vec;

// Upper bound on the points a planned path can contain.
inline constexpr int PATHFIND_MAX_POINTS = 256;
// Upper bound on the goals one best-of-many call can consider.
inline constexpr int PATHFIND_MAX_GOALS = 32;

constexpr double PI = 3.14159265358979323846;

// Hard minimum gap the real robot footprint must keep from every collider
// (stones, walls, opponent). Paths that cannot achieve it are refused.
inline constexpr double REQUIRED_CLEARANCE = 15.0;
// The search footprint is offset a little beyond the requirement so the goal
// heading is comfortably feasible; the heading DP then enforces the exact gap.
inline constexpr double ROBOT_CLEARANCE = REQUIRED_CLEARANCE + 5.0;
// Two rigid bodies parked side by side only have to not touch. Used for the take
// pose - carried stones may end up right next to the stone being grabbed - and
// for the parked goal sample of a plan.
inline constexpr double CONTACT_CLEARANCE = 1.0;
// The last stretch of an approach may use less than the driving clearance: the
// robot has to enter the quarry cluster to reach the stone, and it does that
// slowly. The margin tapers from the full requirement to contact over this
// distance from the goal.
inline constexpr double APPROACH_RELAX_MM = 250.0;


// The robot's collision shape: the chassis plus one polygon per carried stone.
// Their convex hull fills the notches between the parts (a stone on each front
// gripper leaves a real gap in front of the robot), so collision tests use the
// parts themselves and keep the hull only as a cheap conservative first test.
struct Footprint {
        std::vector<Polygon> parts;
        Polygon hull;
        // Farthest point of any part from the robot centre. An obstacle farther
        // than this plus the requirement cannot touch the robot at any heading,
        // which is what lets the heading DP skip most of the table.
        double radius = 0.0;
};

// Chassis and stone geometry.
Polygon buildChassisPolygon();
Polygon buildStonePolygon(int i);
// The footprint for the given gripper-occupancy mask.
Footprint buildFootprint(const bool grippers[GRIPPER_COUNT]);
Polygon buildDiscHull(const Polygon& footprint);
void collectRawObstacles(const PlanInput& in, std::vector<Polygon>& out);
bool sameShape(const Polygon& a, const Polygon& b);

// Heading assignment and clearance evaluation along a fixed geometry.
double wrap180(double d);
double worst_clearance(const Footprint& fp, const Vec* pts, const double* headings, int count,
                       const std::vector<Polygon>& raw, bool hasTargetStone,
                       const Polygon& targetStone);
bool plan_headings(const std::vector<Vec>& poly, const Footprint& footprint,
                   const std::vector<Polygon>& raw, bool hasTargetStone,
                   const Polygon& targetStone, double start_heading, double goal_heading,
                   bool carrying, std::vector<Vec>& out_pts, std::vector<double>& out_headings);

} // namespace pf
