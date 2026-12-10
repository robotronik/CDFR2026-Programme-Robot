#include <cmath>
#include <vector>

#include "defs/structs.hpp"
#include "navigation/PathfindEngine.hpp"
#include "navigation/convexPathfind.hpp"
#include "navigation/pathfind.hpp" // Pathfind::goalCost
#include "utils/logger.hpp"

using namespace planner;

namespace {

// One 300 mm square at (300, 0); the robot hull is 400 mm wide.
PlanInput scene(Vec start, Vec goal) {
    PlanInput in;
    const Vec hull[] = {{230.94, 0}, {-115.47, 200}, {-115.47, -200}};
    in.robot = inflate_polygon(Polygon::from_points(hull, 3), 5.0);
    in.start = start;
    in.goal = goal;
    in.obstacle_count = 1;
    in.obstacles[0].poly = Polygon::rectangle(300, 0, 300, 300, 0.0);
    return in;
}

bool near(Vec a, Vec b) { return dist(a, b) < 1e-6; }

} // namespace

bool test_pathfind() {
    bool ok = true;

    // A goal inside a configuration obstacle must fail rather than be relocated.
    {
        PlanOutput r = plan_path(scene({-600, -600}, {300, 0}));
        if (r.found || r.point_count != 0 || !r.goal_blocked) {
            LOG_ERROR("Pathfind test: blocked goal produced a path");
            ok = false;
        }
    }

    // A reachable goal: the path runs from the start to the goal.
    {
        const Vec start{-600, -600};
        const Vec goal{-500, 400};
        PlanOutput r = plan_path(scene(start, goal));
        if (!r.found || r.point_count < 2) {
            LOG_ERROR("Pathfind test: no path to a reachable goal");
            ok = false;
        } else if (!near(r.points[0], start) || !near(r.points[r.point_count - 1], goal)) {
            LOG_ERROR("Pathfind test: path does not run from start to goal");
            ok = false;
        }
    }

    // A start inside an obstacle is escaped, and the path still ends on the goal.
    {
        const Vec goal{-800, 0};
        PlanOutput r = plan_path(scene({300, 0}, goal));
        if (!r.found || r.point_count < 2) {
            LOG_ERROR("Pathfind test: escaped start produced no path");
            ok = false;
        } else if (!near(r.points[r.point_count - 1], goal)) {
            LOG_ERROR("Pathfind test: escaped-start path misses the goal");
            ok = false;
        }
    }

    // Multi-goal: one shared search returns the cheapest reachable goal.
    {
        const Vec start{-600, -600};
        const Vec goals[] = {{-700, -700}, {-800, 0}, {900, 900}};
        PlanInput in = scene(start, {0, 0});
        const MultiPlanOutput r = plan_path_best(in, goals, 3);
        if (!r.found || r.goal_index != 0) {
            LOG_ERROR("Pathfind test: multi-goal picked goal ", r.goal_index, " not the nearest");
            ok = false;
        } else if (!(r.goal_cost[0] < r.goal_cost[1] && r.goal_cost[1] < r.goal_cost[2])) {
            LOG_ERROR("Pathfind test: multi-goal costs are not ordered");
            ok = false;
        } else if (r.plan.point_count < 2 ||
                   !near(r.plan.points[r.plan.point_count - 1], goals[0])) {
            LOG_ERROR("Pathfind test: multi-goal path misses the chosen goal");
            ok = false;
        }
    }

    // Multi-goal: a goal buried in an obstacle is ranked unreachable.
    {
        const Vec start{-600, -600};
        const Vec goals[] = {{300, 0}, {-700, -700}};
        PlanInput in = scene(start, {0, 0});
        const MultiPlanOutput r = plan_path_best(in, goals, 2);
        if (!r.found || r.goal_index != 1) {
            LOG_ERROR("Pathfind test: multi-goal picked a buried goal");
            ok = false;
        } else if (r.goal_cost[0] != kInf) {
            LOG_ERROR("Pathfind test: buried goal cost is not infinite");
            ok = false;
        }
    }

    // Multi-goal: the winner does not depend on the goal order.
    {
        const Vec start{-600, -600};
        const Vec goals[] = {{900, 900}, {-800, 0}, {-700, -700}};
        PlanInput in = scene(start, {0, 0});
        const MultiPlanOutput r = plan_path_best(in, goals, 3);
        if (!r.found || r.goal_index != 2) {
            LOG_ERROR("Pathfind test: multi-goal result depends on goal order");
            ok = false;
        }
    }

    // Multi-goal: no goals (or a null list) is simply not found.
    {
        PlanInput in = scene({-600, -600}, {0, 0});
        const MultiPlanOutput empty = plan_path_best(in, nullptr, 0);
        if (empty.found || empty.goal_index != -1) {
            LOG_ERROR("Pathfind test: empty multi-goal search reported a path");
            ok = false;
        }
    }

    // Goal ranking must price the turn: a close goal needing a big spin must
    // not beat a slightly farther, already-aligned one. 180 deg ~= 300 mm.
    {
        const double kPerDeg = 300.0 / 180.0;
        const double closeBigTurn = Pathfind::goalCost(100.0, 0.0, 180.0); // 100 + 300
        const double farAligned = Pathfind::goalCost(250.0, 0.0, 0.0);     // 250
        const double farBigTurn = Pathfind::goalCost(400.0, 0.0, 180.0);   // 400 + 300
        if (!(closeBigTurn > farAligned) || !(farBigTurn > farAligned)) {
            LOG_ERROR("Pathfind test: turn cost did not penalise the big turn");
            ok = false;
        }
        // The net turn takes the short way across the +/-180 seam: 170 -> -170 is
        // +20 deg, not -340.
        const double seam = Pathfind::goalCost(0.0, 170.0, -170.0);
        if (std::fabs(seam - kPerDeg * 20.0) > 1e-6) {
            LOG_ERROR("Pathfind test: turn cost does not use the shortest way round");
            ok = false;
        }
        if (Pathfind::goalCost(kInf, 0.0, 90.0) != kInf) {
            LOG_ERROR("Pathfind test: turn cost on an infinite length is not infinite");
            ok = false;
        }
    }

    // Footprint: the bare chassis is one part; each held stone adds a part and
    // grows the circumscribed radius the heading DP prunes with.
    {
        bool none[GRIPPER_COUNT] = {false, false, false, false, false, false};
        const pf::Footprint bare = pf::buildFootprint(none);
        if (bare.parts.size() != 1 || bare.radius <= 0.0) {
            LOG_ERROR("Pathfind test: bare footprint is not the single chassis");
            ok = false;
        }
        if (bare.hull.n != pf::buildChassisPolygon().n) {
            LOG_ERROR("Pathfind test: bare footprint hull is not the chassis");
            ok = false;
        }

        bool oneHeld[GRIPPER_COUNT] = {true, false, false, false, false, false};
        const pf::Footprint carried = pf::buildFootprint(oneHeld);
        if (carried.parts.size() != 2) {
            LOG_ERROR("Pathfind test: a carried stone did not add a footprint part");
            ok = false;
        }
        if (carried.radius < bare.radius) {
            LOG_ERROR("Pathfind test: carrying a stone did not grow the footprint radius");
            ok = false;
        }
        // buildStonePolygon is a 4-corner rectangle.
        if (pf::buildStonePolygon(0).n != 4) {
            LOG_ERROR("Pathfind test: a stone polygon is not a rectangle");
            ok = false;
        }
        // The disc fallback circumscribes the hull, so it is at least as large.
        if (pf::buildDiscHull(bare.hull).n < 3) {
            LOG_ERROR("Pathfind test: the disc fallback is not a polygon");
            ok = false;
        }
    }

    // Heading DP: on a clear straight corridor the schedule starts at the start
    // heading, ends pinned to the goal heading, and stays collision-free.
    {
        bool none[GRIPPER_COUNT] = {false, false, false, false, false, false};
        const pf::Footprint footprint = pf::buildFootprint(none);
        const std::vector<Vec> poly = {{0.0, 0.0}, {500.0, 0.0}};
        const std::vector<Polygon> raw; // no obstacles
        const Polygon noTarget{};

        std::vector<Vec> pts;
        std::vector<double> headings;
        const bool planned = pf::plan_headings(poly, footprint, raw, false, noTarget, 0.0, 90.0,
                                               false, pts, headings);
        if (!planned || pts.size() < 2 || headings.size() != pts.size()) {
            LOG_ERROR("Pathfind test: heading DP produced no schedule");
            ok = false;
        } else {
            if (std::fabs(headings.front() - 0.0) > 1e-6 ||
                std::fabs(headings.back() - 90.0) > 1e-6) {
                LOG_ERROR("Pathfind test: heading DP did not pin the start/goal headings");
                ok = false;
            }
            if (!near(pts.front(), {0.0, 0.0}) || !near(pts.back(), {500.0, 0.0})) {
                LOG_ERROR("Pathfind test: heading DP did not span the corridor");
                ok = false;
            }
            const double gap = pf::worst_clearance(footprint, pts.data(), headings.data(),
                                                   int(pts.size()), raw, false, noTarget);
            if (gap < 0.0) {
                LOG_ERROR("Pathfind test: a clear corridor reported a collision (", gap, ")");
                ok = false;
            }
        }
    }

    if (ok) LOG_INFO("Pathfind test - all planning invariants hold");
    return ok;
}
