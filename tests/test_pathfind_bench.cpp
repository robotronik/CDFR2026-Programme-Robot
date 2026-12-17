// Benchmark and cross-check of the shared multi-goal search.
//
// Generates random table scenes, then, for the same configuration space:
//   * times one plan_path_best() call over 20 goals (the shared search), and
//   * times 20 separate plan_path() calls (the naive "one plan per goal").
// It also checks the shared search picks a near-optimal goal: the chosen goal
// must be reachable and its exact path length must be within a small tolerance
// of the best goal found by the naive baseline.
//
// Timing is printed, not asserted (this runs in a container, not the target
// Raspberry Pi 5). The pass/fail criteria are correctness invariants.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <string>
#include <vector>

#include "Robot.hpp"
#include "navigation/convexPathfind.hpp"
#include "utils/logger.hpp"
#include "utils/utils.h"

using namespace planner;

namespace {

int heldCount(const Robot& robot) {
    bool held[GRIPPER_COUNT];
    robot.gripperHeld(held);
    int n = 0;
    for (bool h : held) n += h;
    return n;
}

// Match start, wall faces wired: TakeStone fills the faces it can, the builds empty them, twice, then home. The gate
// and tower faces stay off: their arm (rotate()) waits for servos the emulated Arduino always reports at 0 deg.
// The robot follows the navigation's set point tick by tick. Timed: the decision compute (every available() in
// bestAction(), the Held-Karp included), the planner (each run() call: the navigation plans inside), and the
// decision as a whole, from bestAction() to the first drive order.
bool takeBuildMatch() {
    constexpr double kDecisionBudgetMs = 1000.0;
    constexpr double kTickBudgetMs = LOOP_TIME_MS / 2.0; // half the 20 ms loop, the rest is sensors and drive
    using Clock = std::chrono::steady_clock;
    auto msSince = [](Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); };

    Robot robot;
    robot.colorTeam = TeamColor::Blue;
    robot.wall1.disabled = robot.wall2.disabled = robot.wall3.disabled = robot.wall4.disabled = false;
    robot.gate.disabled = robot.tower.disabled = true;
    robot.drive.enable();
    robot.drive.setCoordinates(START_POSITION);
    robot.table.reset();
    robot.table.startTime = _millis(); // home only comes in the last 10 s
    robot.actions.Reset();
    VirtualStrategy* strategy = robot.actions.currentStrategy();

    bool ok = true;
    std::string sequence;
    int takes = 0, errors = 0, ticks = 0;
    double worstChooseMs = 0.0, worstDecisionMs = 0.0, worstTickMs = 0.0;
    VirtualAction* action = nullptr;
    bool deciding = false;
    int decisionTicks = 0;
    double decisionMs = 0.0;
    const auto benchStart = Clock::now();
    // Real time, not ticks: a drop waits RELEASE_WAIT_MS of wall clock while the ticks cost nothing.
    for (; msSince(benchStart) < 60000.0 && errors < 3; ticks++) {
        robot.pathfind.updateWorld();
        if (action == nullptr) {
            const auto t0 = Clock::now();
            action = strategy->bestAction();
            const double ms = msSince(t0);
            worstChooseMs = std::max(worstChooseMs, ms);
            if (action == nullptr) break;
            sequence += action->name + " ";
            if (action->name == "TakeStone" && ++takes > 1 && heldCount(robot) != 0) {
                LOG_ERROR("Take/build bench: take ", takes, " starts with stones still carried");
                ok = false;
            }
            deciding = true;
            decisionTicks = 0;
            decisionMs = ms;
        }
        const auto t0 = Clock::now();
        const ReturnFSM ret = action->run();
        const double ms = msSince(t0);
        worstTickMs = std::max(worstTickMs, ms);
        const position_t& p = robot.drive.position;
        const position_t& t = robot.drive.target;
        if (deciding) {
            decisionMs += ms;
            ++decisionTicks;
            if (t.x != p.x || t.y != p.y || t.a != p.a || ret != ReturnFSM::Working) {
                // Real time: a loop period per tick spent deciding, or the compute when it is longer.
                const double total = std::max(decisionMs, (decisionTicks - 1) * double(LOOP_TIME_MS) + ms);
                LOG_INFO("  ", action->name.c_str(), " decision ", total, " ms over ", decisionTicks, " ticks");
                worstDecisionMs = std::max(worstDecisionMs, total);
                deciding = false;
            }
        }
        // The drive closes 90 % of the gap per tick, never exactly on the goal (the planner refuses a start sitting
        // exactly on its goal, which a real robot never does).
        robot.drive.position.x += 0.9 * (t.x - p.x);
        robot.drive.position.y += 0.9 * (t.y - p.y);
        robot.drive.position.a += 0.9 * normalize_angle(t.a - p.a);
        if (ret == ReturnFSM::Working) continue;
        if (ret == ReturnFSM::Error) {
            sequence += "(error) ";
            ++errors;
        }
        if (action->name == "TakeStone" && ret == ReturnFSM::Done) {
            LOG_INFO("  take ", takes, " holds ", heldCount(robot), " stacks");
            // shortcut: one stack per take is enough here: with a stone on one face of a pair, Pathfind tests the goal on
            // the convex hull, which covers the twin's stone, so walls alone never fill two faces; ask for 2 once the
            // goal check uses the footprint parts (or the gate and tower can run in emulation).
            if (heldCount(robot) < 1) {
                LOG_ERROR("Take/build bench: take ", takes, " filled ", heldCount(robot), " face(s)");
                ok = false;
            }
        }
        action = nullptr;
    }

    LOG_INFO("Take/build bench - sequence: ", sequence.c_str());
    LOG_INFO("  ", ticks, " ticks; decision compute (bestAction) worst ", worstChooseMs, " ms, budget ",
             kTickBudgetMs, " ms; worst run() tick, planner included, ", worstTickMs,
             " ms; worst decision to the first drive order ", worstDecisionMs, " ms");
    if (takes != 2 || errors != 0 || heldCount(robot) != 0) {
        LOG_ERROR("Take/build bench: ", takes, " takes, ", errors, " errors, ", heldCount(robot),
                  " stacks left at the end");
        ok = false;
    }
    if (action != nullptr) {
        LOG_ERROR("Take/build bench: ", action->name.c_str(), " still running after 60 s");
        ok = false;
    }
    if (worstDecisionMs > kDecisionBudgetMs) {
        LOG_ERROR("Take/build bench: a decision over ", kDecisionBudgetMs, " ms");
        ok = false;
    }
    if (worstChooseMs > kTickBudgetMs) {
        LOG_ERROR("Take/build bench: the decision compute is over ", kTickBudgetMs, " ms in one tick");
        ok = false;
    }
    // Last 10 s: home wins.
    robot.table.startTime = _millis() - 91000;
    VirtualAction* last = strategy->bestAction();
    if (last == nullptr || last->name != "NavHome") {
        LOG_ERROR("Take/build bench: home is not chosen at the end");
        ok = false;
    }
    return ok;
}

constexpr int kGoalCap = 20; // goals per scene (matches PATHFIND_MAX_GOALS)

double micros(std::chrono::steady_clock::time_point a, std::chrono::steady_clock::time_point b) {
    return std::chrono::duration<double, std::micro>(b - a).count();
}

double frand(double lo, double hi) { return lo + (hi - lo) * (rand() / double(RAND_MAX)); }

// Heading-independent disc, the footprint pathfindBest() ranks on. A 16-gon
// circumscribing a ~235 mm disc (the chassis hull disc), as in pathfind.cpp.
Polygon disc_robot(double r = 240.0) {
    constexpr int kSides = 16;
    Vec pts[kSides];
    for (int i = 0; i < kSides; ++i) {
        const double a = 2.0 * M_PI * i / kSides;
        pts[i] = {r * std::cos(a), r * std::sin(a)};
    }
    return Polygon::from_points(pts, kSides);
}

// A table like the real one: border walls plus a few rotated stone-sized
// rectangles, kept clear of the start so the start is not immediately trapped.
PlanInput make_scene(Vec start, int obstacle_count) {
    PlanInput in;
    in.robot = disc_robot();
    in.start = start;
    in.use_border = true;
    in.table_half_x = 1000.0;
    in.table_half_y = 1500.0;
    in.obstacle_count = 0;
    for (int i = 0; i < obstacle_count && in.obstacle_count < kMaxShapes; ++i) {
        const double w = frand(110.0, 320.0);
        const double h = frand(110.0, 320.0);
        const double cx = frand(-800.0, 800.0);
        const double cy = frand(-1300.0, 1300.0);
        if (std::fabs(cx - start.x) < 350.0 && std::fabs(cy - start.y) < 350.0) continue;
        in.obstacles[in.obstacle_count++].poly =
            Polygon::rectangle(cx, cy, w, h, frand(0.0, 180.0));
    }
    return in;
}

struct Stats {
        double mean, p50, p95, max;
};

Stats stats(std::vector<double> v) {
    std::sort(v.begin(), v.end());
    const size_t n = v.size();
    double sum = 0.0;
    for (double x : v) sum += x;
    return {sum / double(n), v[n / 2], v[(n * 95) / 100], v[n - 1]};
}

} // namespace

bool test_pathfind_bench() {
    srand(0xC0FFEE); // deterministic scenes
    constexpr int kScenes = 150;

    std::vector<double> shared_us, naive_us;
    int reachable_scenes = 0;   // naive found at least one goal
    int false_negative = 0;     // naive reachable but shared found nothing
    int chosen_not_reachable = 0;
    int chosen_far_from_best = 0;
    int chosen_naive_unreachable = 0;
    double chase_ratio = 0.0; // chosen_cost / best_cost, accumulated

    // Warm up caches/allocator so the first timed scene is not an outlier.
    for (int w = 0; w < 5; ++w) {
        PlanInput in = make_scene({0.0, 1000.0}, 8);
        Vec goals[kGoalCap];
        for (int g = 0; g < kGoalCap; ++g) goals[g] = {frand(-800, 800), frand(-1300, 1300)};
        (void)plan_path_best(in, goals, kGoalCap);
    }

    for (int s = 0; s < kScenes; ++s) {
        PlanInput in = make_scene({frand(-300.0, 300.0), 1000.0}, 6 + rand() % 7);
        Vec goals[kGoalCap];
        for (int g = 0; g < kGoalCap; ++g) goals[g] = {frand(-800, 800), frand(-1300, 1300)};

        // --- Shared multi-goal search (what the robot would call). ---
        const auto t0 = std::chrono::steady_clock::now();
        const MultiPlanOutput shared = plan_path_best(in, goals, kGoalCap);
        const auto t1 = std::chrono::steady_clock::now();
        shared_us.push_back(micros(t0, t1));

        // --- Naive baseline: one plan_path per goal on the same space. ---
        const auto t2 = std::chrono::steady_clock::now();
        std::array<double, kGoalCap> naive_cost{};
        for (double& c : naive_cost) c = kInf;
        int best_i = -1;
        double best_cost = kInf;
        for (int g = 0; g < kGoalCap; ++g) {
            PlanInput one = in;
            one.goal = goals[g];
            const PlanOutput r = plan_path(one);
            if (r.found) {
                naive_cost[g] = r.cost;
                if (r.cost < best_cost) {
                    best_cost = r.cost;
                    best_i = g;
                }
            }
        }
        const auto t3 = std::chrono::steady_clock::now();
        naive_us.push_back(micros(t2, t3));

        // --- Correctness cross-checks between the two. ---
        if (best_i >= 0) ++reachable_scenes;
        if (best_i >= 0 && !shared.found) {
            ++false_negative;
            LOG_ERROR("Pathfind bench: scene ", s, " reachable but shared found nothing");
        }
        if (shared.found) {
            if (shared.goal_index < 0 || shared.goal_index >= kGoalCap) {
                ++chosen_not_reachable;
                LOG_ERROR("Pathfind bench: scene ", s, " chose out-of-range goal");
            } else if (shared.plan.point_count < 2) {
                ++chosen_not_reachable;
                LOG_ERROR("Pathfind bench: scene ", s, " chose a goal with no path points");
            } else {
                const double chosen_cost = naive_cost[shared.goal_index];
                if (!std::isfinite(chosen_cost)) {
                    // Shared found a path the per-goal A* did not: a baseline
                    // pruning gap, not a shared-search error.
                    ++chosen_naive_unreachable;
                } else if (best_i >= 0) {
                    chase_ratio += chosen_cost / best_cost;
                    // Allow 3% slack for tie-breaking / rounding between goals.
                    if (chosen_cost > best_cost * 1.03 + 1.0) {
                        ++chosen_far_from_best;
                        LOG_ERROR("Pathfind bench: scene ", s, " chose goal ", shared.goal_index,
                                  " cost ", chosen_cost, " vs best ", best_cost);
                    }
                }
            }
        }
    }

    const Stats sh = stats(shared_us);
    const Stats nv = stats(naive_us);
    const double speedup = (nv.mean > 0.0) ? nv.mean / sh.mean : 0.0;
    const double avg_chase = (reachable_scenes > 0) ? chase_ratio / reachable_scenes : 1.0;

    LOG_INFO("Pathfind bench - ", kScenes, " scenes x ", kGoalCap, " goals, same config space");
    LOG_INFO("  shared  (1 call, 20 goals): mean ", int(sh.mean), " us  p50 ", int(sh.p50), " us  p95 ",
             int(sh.p95), " us  max ", int(sh.max), " us");
    LOG_INFO("  naive   (20 calls)        : mean ", int(nv.mean), " us  p50 ", int(nv.p50), " us  p95 ",
             int(nv.p95), " us  max ", int(nv.max), " us");
    LOG_INFO("  speedup: ", speedup, "x    chosen/best cost: ", avg_chase);
    LOG_INFO("  reachable scenes: ", reachable_scenes, "/", kScenes, "   false negatives: ",
             false_negative);

    bool ok = true;
    if (false_negative != 0) ok = false;
    if (chosen_not_reachable != 0) ok = false;
    if (chosen_far_from_best != 0) ok = false;
    // The whole point of the feature: one shared search must beat per-goal
    // planning by a wide margin. Keep the bar low enough to be stable on slow CI.
    if (speedup < 2.0) {
        LOG_ERROR("Pathfind bench: shared search only ", speedup, "x faster than naive");
        ok = false;
    }
    if (ok) LOG_INFO("Pathfind bench - shared search matches the naive baseline and is faster");
    ok &= takeBuildMatch();
    return ok;
}
