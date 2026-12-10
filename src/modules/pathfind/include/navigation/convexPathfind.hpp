// Grid-free path planning for a holonomic convex robot, exact in continuous space.
#pragma once

#include <array>

#include "navigation/geom.hpp"

namespace planner {

enum class ObstacleKind : uint8_t { Poly,
                                    Circle };

struct ObstacleInput {
        ObstacleKind kind = ObstacleKind::Poly;
        // Poly uses `poly`; Circle uses `center` and `radius`.
        Polygon poly{};
        Vec center{};
        double radius = 0.0;
};

struct PlanInput {
        Vec start{};
        Vec goal{};
        Polygon robot{};
        // Tighter copy of `robot` (contact only) used for `contact_obstacle`: the
        // stone being taken imposes no clearance, the robot just may not drive
        // through it.
        Polygon robot_contact{};
        int contact_obstacle = -1;
        int obstacle_count = 0;
        std::array<ObstacleInput, kMaxShapes> obstacles{};
        double margin = 0.0;

        // Set use_border = false to plan on an unbounded plane.
        bool use_border = true;
        double table_half_x = 1000.0;
        double table_half_y = 1500.0;
};

struct PlanOutput {
        bool found = false;
        int point_count = 0;
        std::array<Vec, kMaxPathPoints> points{};
        double length = kInf;
        // Length plus the priced turns: what the search actually minimises, and
        // what a caller comparing two paths should look at.
        double cost = kInf;
        // The goal lies inside a configuration obstacle, so it cannot be reached.
        bool goal_blocked = false;
};

// Price of a turn, in mm of extra driving per degree of heading change. It makes
// the search prefer a slightly longer route when that avoids swinging the robot
// off the heading it already holds.
inline constexpr double kTurnCostMmPerDeg = 1.0;

// Physical table border: the walls sit just OUTSIDE the field, so the playable
// area is exactly +/-half_x by +/-half_y (no wall intrudes).
inline constexpr double kTableWallMm = 22.0;
inline void border_walls(double half_x, double half_y, Polygon out[4]) {
    const double w = kTableWallMm;
    out[0] = Polygon::rectangle(0.0, -(half_y + w / 2.0), 2.0 * (half_x + w), w);
    out[1] = Polygon::rectangle(0.0, (half_y + w / 2.0), 2.0 * (half_x + w), w);
    out[2] = Polygon::rectangle(-(half_x + w / 2.0), 0.0, w, 2.0 * (half_y + w));
    out[3] = Polygon::rectangle((half_x + w / 2.0), 0.0, w, 2.0 * (half_y + w));
}

// Upper bound on the goals a single multi-goal search can rank.
inline constexpr int kMaxGoals = 32;

// Result of a shared multi-goal search.
struct MultiPlanOutput {
        bool found = false;
        // Index of the cheapest reachable goal, or -1 when none is reachable.
        int goal_index = -1;
        // Path to the chosen goal (empty unless found).
        PlanOutput plan{};
        // Cost (length plus turns) from the start to each goal, kInf when
        // unreachable. Ranking only: the caller re-plans the winner with the exact
        // footprint.
        std::array<double, kMaxGoals> goal_cost{};
};

// Plans a path, or found = false when the goal is unreachable.
PlanOutput plan_path(const PlanInput& input);

// Ranks several goals in one shared search and returns the one with the shortest
// reachable path, plus its geometric path. `input.goal` is ignored; `input.robot`
// must be heading independent (e.g. a disc) so one configuration space serves
// every goal. The distance is measured on that shared, possibly conservative,
// space, so the caller should re-plan the chosen goal with the exact footprint.
MultiPlanOutput plan_path_best(const PlanInput& input, const Vec* goals, int goal_count);

// Configuration obstacles for a scene. Returns the number written to `out`.
int build_config_shapes(const PlanInput& input, std::array<Polygon, kMaxShapes>& out);

} // namespace planner
