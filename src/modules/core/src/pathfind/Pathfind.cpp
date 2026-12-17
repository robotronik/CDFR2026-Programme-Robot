// Planning entry points: a single goal, best-of-many goals (cheap and exact),
// and re-anchoring a cached path.

#include "navigation/pathfind.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <vector>

#include "utils/logger.hpp"

namespace {

// Pricing a turn as distance when ranking candidate goals: 180 deg of spin is
// worth roughly 600 mm of driving, so a very close goal that needs a big turn
// is not falsely cheaper than a slightly farther, already-aligned one.
constexpr double TURN_MM_PER_DEG = 600.0 / 180.0;

// Failure counters for the last plan, reported when no goal is reachable.
int gFailPlanPath = 0;
int gFailHeadings = 0;
int gFailGap = 0;
int gFailBudget = 0; // attempts dropped because the re-rank ran out of time

// Passed as the "target stone" reference when no stone is being taken.
const pf::Polygon kNoTargetStone{};

} // namespace

double Pathfind::goalCost(double length, double startHeading, double goalHeading) {
    return length + TURN_MM_PER_DEG * std::fabs(pf::wrap180(goalHeading - startHeading));
}

pf::Polygon Pathfind::attemptShape(Attempt kind, double goalHeading) const {
    if (kind == Attempt::Disc) return pf::buildDiscHull(footprint_.hull);
    // The hull, not the bare chassis: the geometry has to fit what the robot
    // carries at the heading it will hold, otherwise the search routes it down a
    // corridor where the stones only fit at some other heading, and the heading DP
    // then has to pivot away from the goal heading and back - or give up.
    return planner::rotate_polygon(footprint_.hull, goalHeading);
}

double Pathfind::attemptOffset(Attempt kind, double extra) const {
    switch (kind) {
        case Attempt::Contact: return 0.0;
        case Attempt::Disc: return pf::ROBOT_CLEARANCE;
        case Attempt::Driving:
        default: return pf::ROBOT_CLEARANCE + extra;
    }
}

// Exact plan for a single goal: geometry at the goal heading, then the
// clearance-aware heading DP, retrying with a wider corridor and finally a
// heading-independent disc when the tight footprint grazes.
Pathfind::GoalPlan Pathfind::planOneGoal(const position_t& start, const position_t& goal,
                                         std::chrono::steady_clock::time_point deadline) {
    GoalPlan out;
    input_.start = pf::Vec{start.x, start.y};
    input_.goal = pf::Vec{goal.x, goal.y};

    const bool hasTarget =
        input_.contact_obstacle >= 0 && input_.contact_obstacle < input_.obstacle_count;
    const pf::Polygon& target =
        hasTarget ? input_.obstacles[input_.contact_obstacle].poly : kNoTargetStone;

    // The phases a goal is tried under. Four driving attempts widen the corridor
    // on a graze, then contact clearance (only if the goal was blocked), then a
    // heading-independent disc as the guaranteed-fit fallback.
    static constexpr Attempt kSchedule[] = {Attempt::Driving, Attempt::Driving,
                                            Attempt::Driving, Attempt::Driving,
                                            Attempt::Contact, Attempt::Disc};
    constexpr int kAttempts = int(sizeof(kSchedule) / sizeof(kSchedule[0]));
    double extra = 0.0;
    bool contactNeeded = false;
    for (int attempt = 0; attempt < kAttempts; ++attempt) {
        // The re-rank budget is checked between candidates, so one goal with many
        // retries could otherwise stall the loop for half a second on its own.
        if (attempt > 0 && std::chrono::steady_clock::now() > deadline) {
            ++gFailBudget;
            break;
        }
        const Attempt kind = kSchedule[attempt];
        // Only worth the contact attempt when the driving clearance blocked it.
        if (kind == Attempt::Contact && !contactNeeded) continue;
        // The disc is more conservative, so it can only help when a tight plan
        // existed but grazed. With stones attached the disc gets huge (slow and
        // rarely feasible), so it is skipped then.
        const bool chassisOnly = footprint_.parts.size() <= 1;
        if (kind == Attempt::Disc && !(out.have && out.gap < 0.0 && chassisOnly)) break;

        input_.margin = 0.0;
        const pf::Polygon foot = attemptShape(kind, goal.a);
        input_.robot = planner::offset_polygon(foot, attemptOffset(kind, extra));
        // Contact only exempts the chassis: carried stones may reach into the
        // notch between them, and the heading DP still checks every part
        // against the target stone before accepting the path.
        input_.robot_contact =
            planner::rotate_polygon(pf::buildChassisPolygon(), goal.a);
        pf::PlanOutput attemptPlan = planner::plan_path(input_);

        if (!attemptPlan.found || attemptPlan.point_count <= 0) {
            if (!out.have) {
                out.goalBlocked = attemptPlan.goal_blocked;
                ++gFailPlanPath;
            }
            // Blocked by the driving clearance: the contact attempt may still
            // get there; otherwise the goal is simply unreachable.
            if (attemptPlan.goal_blocked) {
                contactNeeded = true;
                continue;
            }
            break;
        }

        // Assign headings: minimal spin, turning where there is room, threading
        // tight gaps at whatever heading fits.
        const std::vector<pf::Vec> poly(attemptPlan.points.begin(),
                                        attemptPlan.points.begin() + attemptPlan.point_count);
        std::vector<pf::Vec> dpPts;
        std::vector<double> dpHd;
        if (!pf::plan_headings(poly, footprint_, raw_, hasTarget, target, start.a, goal.a,
                               carrying_, dpPts, dpHd)) {
            ++gFailHeadings;
            if (!out.have) out.goalBlocked = attemptPlan.goal_blocked;
            if (kind != Attempt::Disc) extra = std::min(extra + 20.0, 150.0);
            continue;
        }

        const double gap = pf::worst_clearance(footprint_, dpPts.data(), dpHd.data(),
                                               int(dpPts.size()), raw_, hasTarget, target);

        pf::PlanOutput cand;
        cand.found = true;
        cand.point_count = int(std::min<size_t>(dpPts.size(), size_t(pf::PATHFIND_MAX_POINTS)));
        cand.length = 0.0;
        std::array<double, pf::PATHFIND_MAX_POINTS> hd{};
        for (int k = 0; k < cand.point_count; ++k) {
            cand.points[k] = dpPts[k];
            hd[k] = dpHd[k];
            if (k > 0) cand.length += dist(dpPts[k - 1], dpPts[k]);
        }

        if (!out.have || gap > out.gap) {
            out.gap = gap;
            out.plan = cand;
            out.headings = hd;
            out.have = true;
        }
        if (gap >= -1e-6) break;
        // Still closer than required somewhere: widen the corridor and retry.
        if (kind != Attempt::Disc) extra = std::min(extra + (-gap) + 5.0, 250.0);
    }

    if (out.have && out.gap < -1e-6) {
        out.have = false;
        ++gFailGap;
    }
    // Keep the displayed inflation tied to the tight goal-heading footprint.
    input_.margin = 0.0;
    input_.robot = planner::offset_polygon(planner::rotate_polygon(footprint_.hull, goal.a),
                                           pf::ROBOT_CLEARANCE);
    return out;
}

// Best-goal plan: goals already ordered cheapest first.
int Pathfind::planOrderedGoals(position_t start, const position_t goals[], const int order[],
                               int orderCount, position_t path[], double& length, int& chosen) {
    for (int o = 0; o < orderCount; ++o) {
        const int gi = order[o];
        const GoalPlan result = planOneGoal(start, goals[gi]);
        if (!result.have || result.plan.point_count <= 0 ||
            result.plan.point_count > pf::PATHFIND_MAX_POINTS) {
            continue;
        }
        last_ = result.plan;
        last_.goal_blocked = result.goalBlocked;
        lastHeadings_ = result.headings;
        if (result.gap < 0.0)
            LOG_WARNING("Pathfinding: best path still grazes an obstacle after re-tweak");
        for (int i = 0; i < last_.point_count; ++i)
            path[i] = {last_.points[i].x, last_.points[i].y, lastHeadings_[i]};
        length = last_.length;
        chosen = gi;
        return last_.point_count;
    }
    return 0;
}

int Pathfind::plan(position_t start, position_t goal, position_t path[], double& length) {
    length = 1e6;
    gFailPlanPath = gFailHeadings = gFailGap = gFailBudget = 0;

    // The stone closest to the goal is the one being taken: it imposes no driving
    // clearance (the robot has to touch it), so mark it for the planner. Only
    // stones qualify, so a wall or corner near the goal is never exempted.
    input_.contact_obstacle = -1;
    // A take pose stands off from the stone by the gripper offset plus the approach
    // standoff (up to ~455 mm for the rear wall faces), so the goal can be much
    // farther from the stone centre than the contact itself.
    double best = 500.0; // mm: farther than this is not the target stone
    for (int i = 0; i < input_.obstacle_count; ++i) {
        if (obstacleType_[i] != ObstacleType::QuarryStone &&
            obstacleType_[i] != ObstacleType::LooseStone)
            continue;
        const pf::Polygon& poly = input_.obstacles[i].poly;
        if (poly.n <= 0) continue;
        double cx = 0.0, cy = 0.0;
        for (int k = 0; k < poly.n; ++k) {
            cx += poly.pts[k].x;
            cy += poly.pts[k].y;
        }
        cx /= poly.n;
        cy /= poly.n;
        const double d = planner::dist(pf::Vec{goal.x, goal.y}, pf::Vec{cx, cy});
        if (d < best) {
            best = d;
            input_.contact_obstacle = i;
        }
    }

    const GoalPlan chosen = planOneGoal(start, goal);
    last_ = chosen.plan;
    last_.goal_blocked = chosen.goalBlocked;
    lastHeadings_ = chosen.headings;

    if (!chosen.have || chosen.plan.point_count <= 0) {
        if (chosen.goalBlocked)
            LOG_ERROR("Pathfinding: target is inside an obstacle, not moving");
        else
            LOG_WARNING("Pathfinding: no path to the target | failures: geometric ", gFailPlanPath,
                        ", heading DP ", gFailHeadings, ", gap ", gFailGap, ", out of time ",
                        gFailBudget);
        return 0;
    }
    if (chosen.gap < 0.0)
        LOG_WARNING("Pathfinding: best path still grazes an obstacle after re-tweak");

    for (int i = 0; i < last_.point_count; ++i)
        path[i] = {last_.points[i].x, last_.points[i].y, lastHeadings_[i]};
    length = last_.length;
    return last_.point_count;
}

int Pathfind::planBest(position_t start, const position_t goals[], int goalCount, position_t path[],
                       double& length, int& chosen) {
    length = 1e6;
    chosen = -1;
    if (goals == nullptr || goalCount <= 0) return 0;
    goalCount = std::min(goalCount, pf::PATHFIND_MAX_GOALS);

    // Rank every goal with ONE shared search on a heading-independent footprint:
    // the chassis disc serves all goals. It is optimistic (ignores carried
    // stones), which only affects the ranking; the chosen goal is re-planned.
    input_.contact_obstacle = -1;
    input_.start = pf::Vec{start.x, start.y};
    input_.margin = 0.0;
    input_.robot = planner::offset_polygon(pf::buildDiscHull(pf::buildChassisPolygon()),
                                           pf::ROBOT_CLEARANCE);

    pf::Vec ranked_goals[pf::PATHFIND_MAX_GOALS];
    for (int i = 0; i < goalCount; ++i) ranked_goals[i] = pf::Vec{goals[i].x, goals[i].y};
    const planner::MultiPlanOutput ranked =
        planner::plan_path_best(input_, ranked_goals, goalCount);

    // Order by estimated drive cost; unreachable goals (infinite length) last.
    int order[pf::PATHFIND_MAX_GOALS];
    int orderCount = 0;
    std::array<bool, pf::PATHFIND_MAX_GOALS> used{};
    while (orderCount < goalCount) {
        int pick = -1;
        double best = planner::kInf;
        for (int i = 0; i < goalCount; ++i) {
            if (used[i]) continue;
            double estimate = ranked.goal_cost[i];
            if (estimate >= planner::kInf)
                estimate = dist(pf::Vec{start.x, start.y}, pf::Vec{goals[i].x, goals[i].y});
            const double cost = goalCost(estimate, start.a, goals[i].a);
            if (cost >= best) continue;
            best = cost;
            pick = i;
        }
        if (pick < 0) break;
        used[pick] = true;
        order[orderCount++] = pick;
    }
    for (int i = 0; i < goalCount; ++i)
        if (!used[i]) order[orderCount++] = i;

    const int count =
        planOrderedGoals(start, goals, order, orderCount, path, length, chosen);
    if (count <= 0) {
        last_ = pf::PlanOutput{};
        LOG_WARNING("Pathfinding: no reachable goal among ", goalCount);
    }
    return count;
}

int Pathfind::planBestExact(position_t start, const position_t goals[],
                            const position_t targetStones[], int goalCount, position_t path[],
                            double& length, int& chosen) {
    length = 1e6;
    chosen = -1;
    if (goals == nullptr || goalCount <= 0) return 0;
    goalCount = std::min(goalCount, pf::PATHFIND_MAX_GOALS);
    gFailPlanPath = gFailHeadings = gFailGap = gFailBudget = 0;

    // Order the candidates with the shared multi-goal search: one geometric
    // search over all goals costs a few milliseconds, where the exact pass below
    // spends tens of milliseconds per goal. The chassis disc is heading
    // independent, so one configuration space serves every goal; it is also
    // optimistic (ignores carried stones), so a goal it cannot reach is only
    // tried later, never dropped. The clock covers the ranking too.
    const auto started = std::chrono::steady_clock::now();
    input_.start = pf::Vec{start.x, start.y};
    input_.margin = 0.0;
    input_.contact_obstacle = -1;
    input_.robot = planner::offset_polygon(pf::buildDiscHull(pf::buildChassisPolygon()),
                                           pf::ROBOT_CLEARANCE);
    pf::Vec goalPoints[pf::PATHFIND_MAX_GOALS];
    for (int i = 0; i < goalCount; ++i) goalPoints[i] = pf::Vec{goals[i].x, goals[i].y};
    constexpr int kSharedMinGoals = 5;
    const planner::MultiPlanOutput shared =
        goalCount < kSharedMinGoals
            ? planner::MultiPlanOutput{}
            : planner::plan_path_best(input_, goalPoints, goalCount);

    // Pruning bound: the straight-line distance plus the turn is a lower bound on
    // goalCost. The order is by shared cost, which is not monotonic in the bound,
    // so losers are skipped rather than ending the loop.
    struct Ranked {
            double bound;
            int index;
    };
    std::vector<Ranked> order;
    order.reserve(size_t(goalCount));
    for (int i = 0; i < goalCount; ++i)
        order.push_back({goalCost(dist(pf::Vec{start.x, start.y}, pf::Vec{goals[i].x, goals[i].y}),
                                  start.a, goals[i].a),
                         i});
    std::stable_sort(order.begin(), order.end(),
                     [](const Ranked& a, const Ranked& b) { return a.bound < b.bound; });
    std::stable_sort(order.begin(), order.end(), [&](const Ranked& a, const Ranked& b) {
        return goalCost(shared.goal_cost[a.index], start.a, goals[a.index].a) <
               goalCost(shared.goal_cost[b.index], start.a, goals[b.index].a);
    });

    // Suffix minima of the bound let the tail be dropped with one comparison.
    std::vector<double> minBoundLeft(order.size() + 1, planner::kInf);
    for (size_t k = order.size(); k-- > 0;)
        minBoundLeft[k] = std::min(minBoundLeft[k + 1], order[k].bound);

    // A re-rank runs twice a second in a 20 ms control loop, so it must never
    // stall for long: once a plan is in hand, stop after the soft budget.
    constexpr double kSoftBudgetMs = 100.0;
    constexpr double kHardBudgetMs = 150.0;

    GoalPlan best;
    int bestIndex = -1;
    double bestCost = planner::kInf;
    int blocked = 0, unreachable = 0;
    for (size_t k = 0; k < order.size(); ++k) {
        if (minBoundLeft[k] >= bestCost) break; // the whole tail cannot beat it
        const int i = order[k].index;
        if (order[k].bound >= bestCost) continue; // cannot beat the plan in hand
        const double elapsed =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started)
                .count();
        if ((bestIndex >= 0 && elapsed > kSoftBudgetMs) || elapsed > kHardBudgetMs) {
            LOG_DEBUG("Pathfinding: re-rank budget reached after ", int(elapsed), " ms");
            break;
        }
        // Find the stone this goal takes, so the planner can let the robot touch it.
        input_.contact_obstacle = -1;
        if (targetStones != nullptr) {
            const position_t& stone = targetStones[i];
            for (int j = 0; j < input_.obstacle_count; ++j) {
                const pf::Polygon& poly = input_.obstacles[j].poly;
                if (poly.n <= 0) continue;
                double cx = 0.0, cy = 0.0;
                for (int m = 0; m < poly.n; ++m) {
                    cx += poly.pts[m].x;
                    cy += poly.pts[m].y;
                }
                cx /= poly.n;
                cy /= poly.n;
                if (std::fabs(cx - stone.x) < 1.0 && std::fabs(cy - stone.y) < 1.0) {
                    input_.contact_obstacle = j;
                    break;
                }
            }
        }
        const GoalPlan cand =
            planOneGoal(start, goals[i], started + std::chrono::milliseconds(int(kHardBudgetMs)));
        if (!cand.have || cand.plan.point_count <= 0) {
            if (cand.goalBlocked)
                ++blocked;
            else
                ++unreachable;
            continue;
        }
        const double cost = goalCost(cand.plan.length, start.a, goals[i].a);
        if (cost < bestCost) {
            bestCost = cost;
            best = cand;
            bestIndex = i;
        }
    }

    if (bestIndex < 0) {
        // How much room the *driving* shape has at the start (negative means the
        // robot is parked tighter than the driving clearance allows).
        double startRoom = planner::kInf;
        {
            planner::PlanInput probe = input_;
            probe.contact_obstacle = -1;
            probe.robot = planner::offset_polygon(
                planner::rotate_polygon(pf::buildChassisPolygon(), start.a), pf::ROBOT_CLEARANCE);
            probe.robot_contact = planner::offset_polygon(
                planner::rotate_polygon(pf::buildChassisPolygon(), start.a), 0.0);
            std::array<pf::Polygon, planner::kMaxShapes> shapes;
            const int sc = planner::build_config_shapes(probe, shapes);
            for (int i = 0; i < sc; ++i)
                startRoom = std::min(
                    startRoom, planner::distance_to_polygon(pf::Vec{start.x, start.y}, shapes[i]));
        }
        LOG_WARNING("Pathfinding: no goal reachable from (", int(start.x), ",", int(start.y), "): ",
                    blocked, " blocked, ", unreachable, " unreachable | failures: geometric ",
                    gFailPlanPath, ", heading DP ", gFailHeadings, ", gap ", gFailGap,
                    ", out of time ", gFailBudget, " | start room ", int(startRoom),
                    " mm, carried ", carrying_);
        last_ = pf::PlanOutput{};
        return 0;
    }

    last_ = best.plan;
    last_.goal_blocked = best.goalBlocked;
    lastHeadings_ = best.headings;
    if (best.gap < 0.0)
        LOG_WARNING("Pathfinding: best path still grazes an obstacle after re-tweak");
    for (int i = 0; i < last_.point_count; ++i)
        path[i] = {last_.points[i].x, last_.points[i].y, lastHeadings_[i]};
    length = last_.length;
    chosen = bestIndex;
    return last_.point_count;
}
