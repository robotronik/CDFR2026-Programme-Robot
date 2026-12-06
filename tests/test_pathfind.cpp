#include <cmath>

#include "navigation/convexPathfind.hpp"
#include "navigation/pathfind.hpp"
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

    // A reachable goal: the path starts at the start and ends on the goal.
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

    // Multi-goal: a goal buried in an obstacle is ranked unreachable, and the
    // next reachable goal wins even when the buried one is listed first.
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
        const double close_big_turn = pathfindGoalCost(100.0, 0.0, 180.0); // 100 + 300
        const double far_aligned = pathfindGoalCost(250.0, 0.0, 0.0);      // 250
        const double far_big_turn = pathfindGoalCost(400.0, 0.0, 180.0);   // 400 + 300
        if (!(close_big_turn > far_aligned)) {
            LOG_ERROR("Pathfind test: close big-turn goal was not penalised");
            ok = false;
        }
        if (!(far_big_turn > far_aligned)) {
            LOG_ERROR("Pathfind test: turn cost ranked a big turn below a straight shot");
            ok = false;
        }
        // The net turn uses the short way across the +/-180 seam: 170 -> -170 is
        // +20 deg, not -340.
        const double seam = pathfindGoalCost(0.0, 170.0, -170.0);
        if (std::fabs(seam - kPerDeg * 20.0) > 1e-6) {
            LOG_ERROR("Pathfind test: turn cost does not use the shortest way round");
            ok = false;
        }
        // An unreachable goal (infinite length) stays unreachable.
        if (pathfindGoalCost(kInf, 0.0, 90.0) != kInf) {
            LOG_ERROR("Pathfind test: turn cost on an infinite length is not infinite");
            ok = false;
        }
    }

    // Re-anchor: trim a cached straight path back to the new start (nudging an
    // off-path start onto it) and still end on the goal. No visibility search.
    {
        position_t cached[3] = {{0.0, 0.0, 0.0}, {100.0, 0.0, 0.0}, {200.0, 0.0, 0.0}};
        position_t start = {50.0, 5.0, 10.0};
        position_t out[PATHFIND_MAX_POINTS];
        double len = 0.0;
        const int n = pathfindReanchor(start, cached, 3, out, len);
        if (n < 2) {
            LOG_ERROR("Pathfind test: re-anchor produced no path");
            ok = false;
        } else {
            if (std::fabs(out[0].x - 50.0) > 1.0 || std::fabs(out[0].y) > 1.0) {
                LOG_ERROR("Pathfind test: re-anchor did not nudge the start onto the path (",
                          out[0].x, ",", out[0].y, ")");
                ok = false;
            }
            if (out[n - 1].x < 199.0) {
                LOG_ERROR("Pathfind test: re-anchor did not end on the goal");
                ok = false;
            }
        }
        // A single-point cached path is too short to re-anchor.
        if (pathfindReanchor(start, cached, 1, out, len) != 0) {
            LOG_ERROR("Pathfind test: re-anchor accepted a single-point path");
            ok = false;
        }
    }

    // A stone can be gripped from either of its two faces: side 1 mirrors the
    // approach to the opposite side and turns the heading around so the face
    // still looks at the stone.
    {
        position_t stone = {400.0, 200.0, 30.0};
        position_t a{}, b{}, c{};
        const bool haveA = pathfindTakePose(0, stone, 0, a);
        const bool haveB = pathfindTakePose(0, stone, 1, b);
        if (!haveA || !haveB) {
            LOG_ERROR("Pathfind test: a free front gripper found no take pose");
            ok = false;
        } else {
            const double da = std::hypot(a.x - stone.x, a.y - stone.y);
            const double db = std::hypot(b.x - stone.x, b.y - stone.y);
            if (da < 70.0 || db < 70.0) {
                LOG_ERROR("Pathfind test: take pose is too close to the stone (", da, ",", db, ")");
                ok = false;
            }
            // Opposite sides of the stone, same standoff, headings 180 deg apart.
            const double dot = (a.x - stone.x) * (b.x - stone.x) + (a.y - stone.y) * (b.y - stone.y);
            if (dot > 0.0) {
                LOG_ERROR("Pathfind test: take pose side 1 is not on the opposite side");
                ok = false;
            }
            if (std::fabs(da - db) > 1.0) {
                LOG_ERROR("Pathfind test: the two take sides stand off differently (", da, ",", db,
                          ")");
                ok = false;
            }
            if (std::fabs(std::fabs(std::remainder(a.a - b.a, 360.0)) - 180.0) > 1e-6) {
                LOG_ERROR("Pathfind test: take pose sides are not 180 deg apart (", a.a, ",", b.a,
                          ")");
                ok = false;
            }
            // The short form of the call is side 0.
            if (!pathfindTakePose(0, stone, c) || std::fabs(c.x - a.x) > 1e-9 ||
                std::fabs(c.y - a.y) > 1e-9 || std::fabs(c.a - a.a) > 1e-9) {
                LOG_ERROR("Pathfind test: pathfindTakePose(face, stone, out) is not side 0");
                ok = false;
            }
        }
    }

    if (ok) LOG_INFO("Pathfind test - all planning invariants hold");
    return ok;
}
