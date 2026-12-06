#include "navigation/pathfind.hpp"

#include <array>
#include <algorithm>
#include <cmath>
#include <vector>

#include "navigation/convexPathfind.hpp"
#include "utils/logger.hpp"

namespace {

using planner::ObstacleInput;
using planner::ObstacleKind;
using planner::PlanInput;
using planner::PlanOutput;
using planner::Polygon;
using planner::Vec;

// What an obstacle slot represents, so the JSON export can hide the ones the
// operator does not need to see (the table frame and the wall elements).
enum class ObstacleType { Stone,
                          Wall,
                          Corner,
                          Opponent };

constexpr double OPPONENT_SIZE = 400.0;

constexpr double BLOCK_LENGTH = 320.0;
constexpr double BLOCK_WIDTH = 110.0;

constexpr double CORNER_SIZE_X = 300.0;
constexpr double CORNER_SIZE_Y = 200.0;

// Hard minimum gap the real robot footprint must keep from every collider
// (stones, walls, opponent). Paths that cannot achieve it are refused.
constexpr double REQUIRED_CLEARANCE = 30.0;
// The search footprint is offset a little beyond the requirement so the goal
// heading is comfortably feasible; the heading DP then enforces the exact gap.
constexpr double ROBOT_CLEARANCE = REQUIRED_CLEARANCE + 5.0;

constexpr double PI = 3.14159265358979323846;

// Chassis: 400 mm equilateral triangle, flat front side facing +x, apex at the
// back. Copied from rework_pathfinding (RobotShape.hpp).
constexpr double CHASSIS_BASE_HALF_MM = 200.0;
constexpr double CHASSIS_FRONT_MM = 115.0;
constexpr double CHASSIS_APEX_MM = 231.0;

// A held stone is 320 mm wide along the face and 110 mm deep, its inner edge
// FACE_CLEARANCE_MM from the robot centre along the face normal.
constexpr double STONE_WIDTH_MM = 320.0;
constexpr double STONE_DEPTH_MM = 110.0;
constexpr double FACE_CLEARANCE_MM = 55.0;

// The six gripper faces, offsets in the robot frame (x forward, y left, mm, deg).
// Copied from rework_pathfinding (Robot.cpp).
struct GripperPose {
        double x;
        double y;
        double a;
};
constexpr GripperPose kGrippers[PATHFIND_GRIPPER_COUNT] = {
    {118.35680518387329, -165.0, 0.0},      // wall1
    {118.35680518387329, 165.0, 0.0},       // wall2
    {-236.71361036774658, -165.0, 180.0},   // wall3
    {-236.71361036774658, 165.0, 180.0},    // wall4
    {-20.207259421636934, 125.0, 120.0},    // gate1
    {-20.207259421636934, -125.0, -120.0},  // gate2
};

// Which grippers currently hold a stone (set by pathfindSetGrippers).
bool gGripperActive[PATHFIND_GRIPPER_COUNT] = {false, false, false, false, false, false};

Polygon buildChassisPolygon() {
    const Vec hull[] = {
        {CHASSIS_FRONT_MM, CHASSIS_BASE_HALF_MM},
        {CHASSIS_FRONT_MM, -CHASSIS_BASE_HALF_MM},
        {-CHASSIS_APEX_MM, 0.0},
    };
    return Polygon::from_points(hull, 3);
}

// A stone rectangle in the robot frame for gripper `i`.
Polygon buildStonePolygon(int i) {
    const GripperPose& g = kGrippers[i];
    const double ar = g.a * PI / 180.0;
    const Vec normal{std::cos(ar), std::sin(ar)};
    const Vec tangent{-normal.y, normal.x};
    const Vec center{g.x + FACE_CLEARANCE_MM * normal.x, g.y + FACE_CLEARANCE_MM * normal.y};
    const Vec hw = tangent * (STONE_WIDTH_MM / 2.0);
    const Vec hd = normal * (STONE_DEPTH_MM / 2.0);
    const Vec v[4] = {center - hw - hd, center + hw - hd, center + hw + hd, center - hw + hd};
    return Polygon::from_points(v, 4);
}

// The whole footprint: chassis plus any held stones, as one convex hull.
Polygon buildFootprintPolygon() {
    std::vector<Vec> pts;
    const Polygon chassis = buildChassisPolygon();
    for (int i = 0; i < chassis.n; ++i) pts.push_back(chassis.pts[i]);
    for (int i = 0; i < PATHFIND_GRIPPER_COUNT; ++i) {
        if (!gGripperActive[i]) continue;
        const Polygon stone = buildStonePolygon(i);
        for (int k = 0; k < stone.n; ++k) pts.push_back(stone.pts[k]);
    }
    return Polygon::from_points(pts.data(), int(pts.size()));
}

// Circumscribed disc around the footprint. Planning the geometry with this
// footprint fits at any heading, so it is the guaranteed-fit fallback for the
// heading spread.
Polygon buildDiscHull(const Polygon& footprint) {
    constexpr int kSides = 16;
    double r = 0.0;
    for (int i = 0; i < footprint.n; ++i) r = std::max(r, footprint.pts[i].norm());
    r = r / std::cos(PI / kSides);
    Vec pts[kSides];
    for (int i = 0; i < kSides; ++i) {
        const double a = 2.0 * PI * i / kSides;
        pts[i] = {r * std::cos(a), r * std::sin(a)};
    }
    return Polygon::from_points(pts, kSides);
}

// Raw (uninflated) obstacles for the fit check: stones, wall zones, opponent,
// plus the four table border walls.
void collectRawObstacles(const PlanInput& in, std::vector<Polygon>& out) {
    out.clear();
    if (in.use_border) {
        constexpr double kWall = 50.0;
        const double hx = in.table_half_x;
        const double hy = in.table_half_y;
        out.push_back(Polygon::rectangle(0.0, -hy, 2.0 * hx + 2.0 * kWall, kWall));
        out.push_back(Polygon::rectangle(0.0, hy, 2.0 * hx + 2.0 * kWall, kWall));
        out.push_back(Polygon::rectangle(-hx, 0.0, kWall, 2.0 * hy + 2.0 * kWall));
        out.push_back(Polygon::rectangle(hx, 0.0, kWall, 2.0 * hy + 2.0 * kWall));
    }
    for (int i = 0; i < in.obstacle_count; ++i) {
        out.push_back(in.obstacles[i].poly);
    }
}

double lerp_angle(double a, double b, double t) {
    double d = b - a;
    while (d > 180.0) d -= 360.0;
    while (d < -180.0) d += 360.0;
    return a + d * t;
}

// Worst signed clearance of the footprint along the plan, sampling each segment
// at a few headings: > 0 clear, < 0 overlaps. The first pose (the robot's
// current position) is skipped — the robot is already there.
double worst_clearance(const Polygon& footprint, const Vec* pts, const double* headings,
                       int count, const std::vector<Polygon>& raw) {
    double worst = planner::kInf;
    for (int i = 1; i < count; ++i) {
        for (double t : {0.0, 0.25, 0.5, 0.75, 1.0}) {
            const Vec p = pts[i - 1] + (pts[i] - pts[i - 1]) * t;
            const double h = lerp_angle(headings[i - 1], headings[i], t);
            Polygon hull = planner::rotate_polygon(footprint, h);
            for (int k = 0; k < hull.n; ++k) hull.pts[k] = hull.pts[k] + p;
            hull.finalize();
            for (const Polygon& ob : raw) {
                const double g = planner::sat_gap(hull, ob);
                if (g < worst) worst = g;
            }
        }
    }
    return worst;
}

double wrap180(double d) {
    while (d > 180.0) d -= 360.0;
    while (d < -180.0) d += 360.0;
    return d;
}

// Pricing a turn as distance when ranking candidate goals: 180 deg of spin is
// worth roughly 300 mm of driving, so a very close goal that needs a big turn
// is not falsely cheaper than a slightly farther, already-aligned one.
constexpr double TURN_MM_PER_DEG = 300.0 / 180.0;

// Point at arc length `s` along the polyline.
Vec point_at(const std::vector<Vec>& poly, double s) {
    for (size_t i = 1; i < poly.size(); ++i) {
        const double seg = dist(poly[i - 1], poly[i]);
        if (s <= seg) {
            const double t = seg < 1e-9 ? 0.0 : s / seg;
            return poly[i - 1] + (poly[i] - poly[i - 1]) * t;
        }
        s -= seg;
    }
    return poly.back();
}

// Assign headings along a fixed geometry with a DP over (arc-length sample,
// heading). The objective is to minimise total spin (so stones stay in the
// grippers) while keeping every sampled footprint clear. Rotating is charged
// extra where the heading set is narrow (tight passages), so the robot turns
// where there is room and strafes through the gap at a fixed heading. The turn
// rate is capped (deg per mm), and capped tighter when carrying stones.
bool plan_headings(const std::vector<Vec>& poly, const Polygon& footprint,
                   const std::vector<Polygon>& raw, double start_heading,
                   double goal_heading, bool carrying, std::vector<Vec>& out_pts,
                   std::vector<double>& out_headings) {
    if (poly.size() < 2) return false;

    constexpr double kStepDeg = 15.0;   // heading candidates
    constexpr double kSampleMm = 60.0;  // arc-length sample spacing
    constexpr double kSpinW = 1.0;      // cost per degree of rotation
    constexpr double kTightW = 1.0;     // extra spin cost where headings are constrained
    constexpr double kTrackW = 0.8;     // pull toward the evenly spread reference heading
    constexpr double kClearW = 1.0;     // cost per mm under the comfortable clearance
    // Hard floor the footprint must keep from any collider at every sample, so
    // a heading choice can never make the body hug a stone. Soft target above
    // it (kSafeClearance) still pulls toward more room.
    constexpr double kSafeClearance = REQUIRED_CLEARANCE + 15.0;
    const double rate = carrying ? 0.3 : 0.5; // deg per mm

    double total = 0.0;
    for (size_t i = 1; i < poly.size(); ++i) total += dist(poly[i - 1], poly[i]);

    // Resample by arc length, capped so the output fits PATHFIND_MAX_POINTS.
    int M = int(std::ceil(total / kSampleMm)) + 1;
    M = std::max(2, std::min(M, PATHFIND_MAX_POINTS - 6));
    const double step = M > 1 ? total / double(M - 1) : total;
    out_pts.clear();
    out_pts.push_back(poly.front());
    for (int m = 1; m < M; ++m) out_pts.push_back(point_at(poly, std::min(total, m * step)));
    const int N = int(out_pts.size());

    // Candidate headings, plus the exact start/goal ones.
    std::vector<double> hdg;
    for (double a = -180.0; a < 180.0 - 1e-9; a += kStepDeg) hdg.push_back(a);
    auto addH = [&](double a) {
        a = wrap180(a);
        for (double h : hdg)
            if (std::fabs(wrap180(h - a)) < 1e-6) return;
        hdg.push_back(a);
    };
    addH(start_heading);
    addH(goal_heading);
    const int K = int(hdg.size());
    int startIdx = 0, goalIdx = 0;
    for (int k = 0; k < K; ++k) {
        if (std::fabs(wrap180(hdg[k] - wrap180(start_heading))) < 1e-6) startIdx = k;
        if (std::fabs(wrap180(hdg[k] - wrap180(goal_heading))) < 1e-6) goalIdx = k;
    }

    // Feasibility and clearance per (sample, heading). Sample 0 is pinned.
    std::vector<std::vector<double>> clr(N, std::vector<double>(K, 0.0));
    std::vector<std::vector<char>> feas(N, std::vector<char>(K, 0));
    std::vector<double> tight(N, 0.0);
    for (int i = 1; i < N; ++i) {
        int good = 0;
        for (int k = 0; k < K; ++k) {
            Polygon hull = planner::rotate_polygon(footprint, hdg[k]);
            for (int v = 0; v < hull.n; ++v) hull.pts[v] = hull.pts[v] + out_pts[i];
            hull.finalize();
            double mn = planner::kInf;
            for (const Polygon& ob : raw) mn = std::min(mn, planner::sat_gap(hull, ob));
            clr[i][k] = mn;
            feas[i][k] = mn >= REQUIRED_CLEARANCE - 1e-6;
            if (feas[i][k]) ++good;
        }
        tight[i] = 1.0 - double(good) / double(K);
        if (good == 0) return false; // geometry cannot be traversed at any heading
    }
    tight[0] = N > 1 ? tight[1] : 0.0;

    // DP: minimise spin, bounded turn per step, spin penalised in tight spots.
    // Allow at least one heading bucket per sample so a carrying robot can
    // still turn (slowly) instead of being frozen.
    const double maxTurn = std::max(rate * step, kStepDeg);
    std::vector<std::vector<double>> dp(N, std::vector<double>(K, planner::kInf));
    std::vector<std::vector<int>> prev(N, std::vector<int>(K, -1));
    // Evenly spread reference heading along the path (start -> goal by arc
    // length). Tracking it nudges the turn to be distributed instead of done in
    // one burst, without changing the total rotation.
    const double delta = wrap180(goal_heading - start_heading);
    dp[0][startIdx] = 0.0;
    for (int i = 1; i < N; ++i) {
        const double segTight = std::max(tight[i - 1], tight[i]);
        const double ref = start_heading + delta * (double(i) / double(N - 1));
        for (int k = 0; k < K; ++k) {
            if (!feas[i][k]) continue;
            const double clrPen = kClearW * std::max(0.0, kSafeClearance - clr[i][k]);
            const double trackPen = kTrackW * std::fabs(wrap180(hdg[k] - ref));
            for (int j = 0; j < K; ++j) {
                if (dp[i - 1][j] == planner::kInf) continue;
                const double turn = std::fabs(wrap180(hdg[k] - hdg[j]));
                if (turn > maxTurn + 1e-6) continue;
                const double c = dp[i - 1][j] +
                                 kSpinW * turn * (1.0 + kTightW * segTight) + clrPen + trackPen;
                if (c < dp[i][k]) {
                    dp[i][k] = c;
                    prev[i][k] = j;
                }
            }
        }
    }
    if (dp[N - 1][goalIdx] == planner::kInf) return false;

    out_headings.assign(N, 0.0);
    int k = goalIdx;
    for (int i = N - 1; i >= 1; --i) {
        out_headings[i] = hdg[k];
        k = prev[i][k];
        if (k < 0) return false;
    }
    out_headings[0] = start_heading;
    return true;
}

struct PlannerState {
        PlanInput input;
        PlanOutput last;
        // Zones the obstacles are rebuilt from (owned by the caller).
        const quarry_t* quarry = nullptr;
        int quarryCount = 0;
        const quarry_t* looseStones = nullptr;
        int looseCount = 0;
        const wallZone_t* wallZone = nullptr;
        int wallZoneCount = 0;
        bool haveZones = false;
        // Type of each filled slot in `input.obstacles`, parallel to it.
        std::array<ObstacleType, planner::kMaxShapes> obstacleType{};
        // Slot of the opponent in `input.obstacles`, or -1.
        int opponentIndex = -1;
        // Heading assigned to each point of `last` (spread along the path).
        std::array<double, PATHFIND_MAX_POINTS> lastHeadings{};
};

PlannerState state;

void rebuildObstacles();

void resetInput() {
    state.input = PlanInput{};
    state.opponentIndex = -1;
    state.input.robot = buildChassisPolygon();
    state.input.use_border = true;
    state.input.table_half_x = 1000.0;
    state.input.table_half_y = 1500.0;
    state.input.margin = 0.0;
}

// `x_extent` and `y_extent` are full side lengths, before rotation.
bool addObstacle(position_t center, double x_extent, double y_extent, double angleDeg,
                 ObstacleType type) {
    if (state.input.obstacle_count >= planner::kMaxShapes - 1) {
        LOG_WARNING("Pathfinding: too many obstacles");
        return false;
    }
    const int idx = state.input.obstacle_count++;
    ObstacleInput& slot = state.input.obstacles[idx];
    slot.kind = ObstacleKind::Poly;
    slot.poly = Polygon::rectangle(center.x, center.y, x_extent, y_extent, angleDeg);
    state.obstacleType[idx] = type;
    return true;
}

Polygon buildOpponentPolygon(Vec center) {
    constexpr double kHalf = OPPONENT_SIZE / 2.0;
    constexpr double kCut = kHalf * 0.41421356237309503; // kHalf * tan(22.5 deg)
    const Vec octagon[] = {
        {kHalf, kCut},   {kCut, kHalf},   {-kCut, kHalf},   {-kHalf, kCut},
        {-kHalf, -kCut}, {-kCut, -kHalf}, {kCut, -kHalf},   {kHalf, -kCut},
    };
    Vec moved[8];
    for (int i = 0; i < 8; i++) moved[i] = center + octagon[i];
    return Polygon::from_points(moved, 8);
}

void addOpponent(Vec center) {
    if (state.input.obstacle_count >= planner::kMaxShapes - 1) {
        LOG_WARNING("Pathfinding: no room for the opponent");
        return;
    }
    ObstacleInput& slot = state.input.obstacles[state.input.obstacle_count];
    slot.kind = ObstacleKind::Poly;
    slot.poly = buildOpponentPolygon(center);
    // rebuildObstacles() reads this back to carry the opponent over.
    slot.center = center;
    state.obstacleType[state.input.obstacle_count] = ObstacleType::Opponent;
    state.opponentIndex = state.input.obstacle_count++;
}

void moveOpponent(Vec center) {
    if (state.opponentIndex < 0) return;
    ObstacleInput& slot = state.input.obstacles[state.opponentIndex];
    slot.poly = buildOpponentPolygon(center);
    slot.center = center;
}

json polygonToJson(const Polygon& poly) {
    json points = json::array();
    for (int i = 0; i < poly.n; i++) {
        points.push_back({{"x", poly.pts[i].x}, {"y", poly.pts[i].y}});
    }
    return points;
}

// Moves the last obstacle into the opponent's slot to keep the array contiguous.
void removeOpponent() {
    if (state.opponentIndex < 0) return;
    const int last = state.input.obstacle_count - 1;
    if (state.opponentIndex != last) {
        state.input.obstacles[state.opponentIndex] = state.input.obstacles[last];
        state.obstacleType[state.opponentIndex] = state.obstacleType[last];
    }
    state.input.obstacle_count = last;
    state.opponentIndex = -1;
}

// One protected rectangle per table corner, flush with it.
void addCornerZones() {
    const double halfX = state.input.table_half_x;
    const double halfY = state.input.table_half_y;
    const struct { double x, y; } corners[4] = {
        {-1.0, -1.0}, {-1.0, 1.0}, {1.0, -1.0}, {1.0, 1.0}};
    for (const auto& c : corners) {
        position_t zone;
        zone.x = c.x * (halfX - CORNER_SIZE_X / 2.0);
        zone.y = c.y * (halfY - CORNER_SIZE_Y / 2.0);
        zone.a = 0.0;
        addObstacle(zone, CORNER_SIZE_X, CORNER_SIZE_Y, 0.0, ObstacleType::Corner);
    }
}

void rebuildObstacles() {
    if (!state.haveZones) return;
    const bool hadOpponent = state.opponentIndex >= 0;
    Vec opponent{0.0, 0.0};
    if (hadOpponent) opponent = state.input.obstacles[state.opponentIndex].center;

    resetInput();

    for (int i = 0; i < state.quarryCount; ++i) {
        const quarry_t& quarry = state.quarry[i];
        if (quarry.stone_count <= 0) continue;
        addObstacle(quarry.pos, BLOCK_WIDTH, BLOCK_LENGTH, quarry.pos.a, ObstacleType::Stone);
    }

    // Loose stones lying on the table (a 110 mm cube, not the quarry stack).
    for (int i = 0; i < state.looseCount; ++i) {
        const quarry_t& stone = state.looseStones[i];
        if (stone.stone_count <= 0) continue;
        addObstacle(stone.pos, BLOCK_WIDTH, BLOCK_WIDTH, stone.pos.a, ObstacleType::Stone);
    }

    for (int i = 0; i < state.wallZoneCount; ++i) {
        const wallZone_t& zone = state.wallZone[i];
        if (zone.stone_count <= 0) continue;
        addObstacle(zone.pos, BLOCK_WIDTH, BLOCK_LENGTH, zone.pos.a, ObstacleType::Wall);
    }

    addCornerZones();

    if (hadOpponent) addOpponent(opponent);
}

} // namespace

namespace {

// Result of planning one goal with the exact footprint and heading schedule.
struct GoalPlan {
        bool have = false;
        PlanOutput plan{};
        std::array<double, PATHFIND_MAX_POINTS> headings{};
        double gap = -planner::kInf;
        bool goal_blocked = false;
};

// Exact plan for a single goal: geometry at the goal heading, then the
// clearance-aware heading DP, retrying with a wider corridor and finally a
// heading-independent disc when the tight footprint grazes.
GoalPlan planOneGoal(const position_t& start, const position_t& goal, const Polygon& footprint,
                     bool carrying, const std::vector<Polygon>& raw) {
    GoalPlan out;
    state.input.start = Vec{start.x, start.y};
    state.input.goal = Vec{goal.x, goal.y};

    double extra = 0.0;
    constexpr int kAttempts = 3;
    for (int attempt = 0; attempt < kAttempts; ++attempt) {
        // The first attempts use the tight hull at the goal heading; the last
        // uses the disc, which fits at any heading, as a guaranteed fallback.
        const bool useDisc = (attempt == kAttempts - 1);
        // The disc is more conservative, so it can only help when a tight plan
        // existed but grazed. With stones attached the footprint is large and
        // the disc gets huge (slow and rarely feasible), so it is skipped then.
        const bool chassisOnly = (footprint.n <= 3);
        if (useDisc && !(out.have && out.gap < 0.0 && chassisOnly)) break;
        const double attemptExtra = useDisc ? 0.0 : extra;
        state.input.margin = 0.0;
        // Plan at the target heading: the controller turns towards goal.a as it
        // drives. offset_polygon moves each edge out by exactly ROBOT_CLEARANCE
        // (uniform margin) while keeping the vertex count, so the config space
        // stays small and this costs no extra planning time.
        const Polygon foot =
            useDisc ? buildDiscHull(footprint) : planner::rotate_polygon(footprint, goal.a);
        state.input.robot = planner::offset_polygon(foot, ROBOT_CLEARANCE + attemptExtra);
        PlanOutput attemptPlan = planner::plan_path(state.input);

        if (!attemptPlan.found || attemptPlan.point_count <= 0) {
            if (!out.have) {
                // Nothing found and nothing to fall back to: retrying with the
                // same footprint would give the same result.
                out.goal_blocked = attemptPlan.goal_blocked;
                break;
            }
            continue;
        }

        // Assign headings with the clearance-aware DP: minimal spin, turning
        // where there is room, threading tight gaps at whatever heading fits.
        const std::vector<Vec> poly(attemptPlan.points.begin(),
                                    attemptPlan.points.begin() + attemptPlan.point_count);
        std::vector<Vec> dpPts;
        std::vector<double> dpHd;
        if (!plan_headings(poly, footprint, raw, start.a, goal.a, carrying, dpPts, dpHd)) {
            // No heading schedule fits this geometry: widen the corridor.
            if (!out.have) out.goal_blocked = attemptPlan.goal_blocked;
            if (!useDisc) extra = std::min(extra + 20.0, 150.0);
            continue;
        }

        const double gap =
            worst_clearance(footprint, dpPts.data(), dpHd.data(), int(dpPts.size()), raw);

        PlanOutput cand;
        cand.found = true;
        cand.point_count = int(std::min<size_t>(dpPts.size(), size_t(PATHFIND_MAX_POINTS)));
        cand.length = 0.0;
        std::array<double, PATHFIND_MAX_POINTS> hd{};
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
        if (gap >= REQUIRED_CLEARANCE - 1e-6) {
            break;
        }
        // Below the required clearance somewhere along the segment; widen the
        // corridor and retry so the real robot keeps the full gap.
        if (!useDisc) extra = std::min(extra + (REQUIRED_CLEARANCE - gap) + 5.0, 200.0);
    }

    // Refuse a path that still comes closer than the required gap anywhere.
    if (out.have && out.gap < REQUIRED_CLEARANCE - 1e-6) {
        out.have = false;
    }

    // Keep the displayed inflation tied to the tight goal-heading footprint,
    // not whichever repair attempt ran last.
    state.input.margin = 0.0;
    state.input.robot =
        planner::offset_polygon(planner::rotate_polygon(footprint, goal.a), ROBOT_CLEARANCE);
    return out;
}

// Best-goal plan: goals already ordered cheapest first. Fills `path` and
// returns the point count, or 0 when none of them can be reached.
int planOrderedGoals(position_t start, const position_t goals[], const int order[], int order_count,
                     const Polygon& footprint, bool carrying, const std::vector<Polygon>& raw,
                     position_t path[], double& path_length_mm, int& chosen_index) {
    for (int o = 0; o < order_count; ++o) {
        const int gi = order[o];
        const GoalPlan chosen = planOneGoal(start, goals[gi], footprint, carrying, raw);
        if (!chosen.have || chosen.plan.point_count <= 0 ||
            chosen.plan.point_count > PATHFIND_MAX_POINTS) {
            continue;
        }
        state.last = chosen.plan;
        state.lastHeadings = chosen.headings;
        if (chosen.gap < 0.0) {
            LOG_WARNING("Pathfinding: best path still grazes an obstacle after re-tweak");
        }
        for (int i = 0; i < state.last.point_count; ++i) {
            path[i] = {state.last.points[i].x, state.last.points[i].y, state.lastHeadings[i]};
        }
        path_length_mm = state.last.length;
        chosen_index = gi;
        return state.last.point_count;
    }
    return 0;
}

} // namespace

double pathfindGoalCost(double length_mm, double start_heading, double goal_heading) {
    return length_mm + TURN_MM_PER_DEG * std::fabs(wrap180(goal_heading - start_heading));
}

int pathfindReanchor(position_t start, const position_t cached[], int cachedCount, position_t out[],
                     double& path_length_mm) {
    path_length_mm = 1e6;
    if (cached == nullptr || cachedCount < 2) return 0;

    // Project the current position onto the cached polyline: nudge the start
    // back onto the path (the robot has drifted a little since the last plan).
    const Vec p{start.x, start.y};
    int bestSeg = 1;
    double bestT = 0.0;
    double bestD = 1e18;
    for (int i = 1; i < cachedCount; ++i) {
        const Vec a{cached[i - 1].x, cached[i - 1].y};
        const Vec b{cached[i].x, cached[i].y};
        const Vec ab = b - a;
        const double den = ab.dot(ab);
        double t = den < 1e-9 ? 0.0 : (p - a).dot(ab) / den;
        t = std::max(0.0, std::min(1.0, t));
        const Vec q = a + ab * t;
        const double d = (p - q).norm();
        if (d < bestD) {
            bestD = d;
            bestSeg = i;
            bestT = t;
        }
    }
    const Vec a0{cached[bestSeg - 1].x, cached[bestSeg - 1].y};
    const Vec b0{cached[bestSeg].x, cached[bestSeg].y};
    const Vec proj = a0 + (b0 - a0) * bestT;

    // Remaining geometry: the projection, then the cached points after it.
    std::vector<Vec> poly;
    poly.reserve(size_t(cachedCount - bestSeg + 1));
    poly.push_back(proj);
    for (int i = bestSeg; i < cachedCount; ++i) poly.push_back(Vec{cached[i].x, cached[i].y});

    const double goalHeading = cached[cachedCount - 1].a;

    const Polygon footprint = buildFootprintPolygon();
    bool carrying = false;
    for (int i = 0; i < PATHFIND_GRIPPER_COUNT; ++i) carrying = carrying || gGripperActive[i];

    // Obstacles are unchanged since the last full plan (rebuilt then), so the
    // raw set can be reused without rebuilding the search.
    std::vector<Polygon> raw;
    collectRawObstacles(state.input, raw);

    std::vector<Vec> dpPts;
    std::vector<double> dpHd;
    if (!plan_headings(poly, footprint, raw, start.a, goalHeading, carrying, dpPts, dpHd)) return 0;

    PlanOutput res;
    res.found = true;
    res.point_count = int(std::min<size_t>(dpPts.size(), size_t(PATHFIND_MAX_POINTS)));
    res.length = 0.0;
    for (int i = 0; i < res.point_count; ++i) {
        res.points[i] = dpPts[i];
        state.lastHeadings[i] = dpHd[i];
        if (i > 0) res.length += dist(dpPts[i - 1], dpPts[i]);
    }
    state.last = res;

    for (int i = 0; i < res.point_count; ++i) {
        out[i] = {res.points[i].x, res.points[i].y, state.lastHeadings[i]};
    }
    path_length_mm = res.length;
    return res.point_count;
}

int pathfind(position_t start, position_t goal, position_t path[], double& path_length_mm) {
    path_length_mm = 1e6;

    // Rebuilt every call: stones are picked up and dropped, so a cache goes
    // stale as soon as a quarry's count changes.
    rebuildObstacles();

    std::vector<Polygon> raw;
    collectRawObstacles(state.input, raw);

    const Polygon footprint = buildFootprintPolygon();
    bool carrying = false;
    for (int i = 0; i < PATHFIND_GRIPPER_COUNT; ++i) carrying = carrying || gGripperActive[i];

    const GoalPlan chosen = planOneGoal(start, goal, footprint, carrying, raw);

    state.last = chosen.plan;
    state.last.goal_blocked = chosen.goal_blocked;
    state.lastHeadings = chosen.headings;

    if (!chosen.have || chosen.plan.point_count <= 0) {
        if (chosen.goal_blocked) {
            LOG_ERROR("Pathfinding: target is inside an obstacle, not moving");
        } else {
            LOG_WARNING("Pathfinding: no path to the target");
        }
        return 0;
    }
    if (chosen.gap < 0.0) {
        LOG_WARNING("Pathfinding: best path still grazes an obstacle after re-tweak");
    }

    for (int i = 0; i < state.last.point_count; ++i) {
        path[i] = {state.last.points[i].x, state.last.points[i].y, state.lastHeadings[i]};
    }
    path_length_mm = state.last.length;
    return state.last.point_count;
}

int pathfindBest(position_t start, const position_t goals[], int goal_count, position_t path[],
                 double& path_length_mm, int& chosen_index) {
    path_length_mm = 1e6;
    chosen_index = -1;
    if (goals == nullptr || goal_count <= 0) return 0;
    goal_count = std::min(goal_count, PATHFIND_MAX_GOALS);

    rebuildObstacles();

    std::vector<Polygon> raw;
    collectRawObstacles(state.input, raw);

    const Polygon footprint = buildFootprintPolygon();
    bool carrying = false;
    for (int i = 0; i < PATHFIND_GRIPPER_COUNT; ++i) carrying = carrying || gGripperActive[i];

    // Rank every goal with ONE shared search on a heading-independent footprint.
    // The chassis disc does not depend on heading, so a single configuration
    // space serves all goals. It is optimistic (ignores carried stones), which
    // only affects the ranking; the chosen goal is re-planned exactly below.
    state.input.start = Vec{start.x, start.y};
    state.input.margin = 0.0;
    state.input.robot =
        planner::offset_polygon(buildDiscHull(buildChassisPolygon()), ROBOT_CLEARANCE);

    Vec ranked_goals[PATHFIND_MAX_GOALS];
    for (int i = 0; i < goal_count; ++i) ranked_goals[i] = Vec{goals[i].x, goals[i].y};
    const planner::MultiPlanOutput ranked =
        planner::plan_path_best(state.input, ranked_goals, goal_count);

    // Order by estimated drive cost: the shared geometric length plus the spin
    // needed to end at the goal heading. A close goal that needs a big turn is
    // therefore not preferred over a slightly farther, already-aligned one.
    // Unreachable goals (infinite length) sort last.
    int order[PATHFIND_MAX_GOALS];
    int order_count = 0;
    std::array<bool, PATHFIND_MAX_GOALS> used{};
    while (order_count < goal_count) {
        int pick = -1;
        double best = planner::kInf;
        for (int i = 0; i < goal_count; ++i) {
            if (used[i]) continue;
            const double cost = pathfindGoalCost(ranked.goal_cost[i], start.a, goals[i].a);
            if (cost >= best) continue;
            best = cost;
            pick = i;
        }
        if (pick < 0) break;
        used[pick] = true;
        order[order_count++] = pick;
    }
    for (int i = 0; i < goal_count; ++i)
        if (!used[i]) order[order_count++] = i;

    const int count = planOrderedGoals(start, goals, order, order_count, footprint, carrying, raw,
                                       path, path_length_mm, chosen_index);
    if (count <= 0) {
        state.last = PlanOutput{};
        LOG_WARNING("Pathfinding: no reachable goal among ", goal_count);
    }
    return count;
}

int pathfindBestExact(position_t start, const position_t goals[], int goal_count, position_t path[],
                      double& path_length_mm, int& chosen_index) {
    path_length_mm = 1e6;
    chosen_index = -1;
    if (goals == nullptr || goal_count <= 0) return 0;
    goal_count = std::min(goal_count, PATHFIND_MAX_GOALS);

    rebuildObstacles();

    const Polygon footprint = buildFootprintPolygon();
    bool carrying = false;
    for (int i = 0; i < PATHFIND_GRIPPER_COUNT; ++i) carrying = carrying || gGripperActive[i];

    // Plan every candidate exactly and compare length + turn, like the actions.
    // Every stone stays an obstacle: the take pose itself is stood off far enough
    // to clear the stone it targets (see pathfindTakePose), so no goal is
    // rejected by its own target and no path may cross a stone.
    std::vector<Polygon> raw;
    collectRawObstacles(state.input, raw);

    GoalPlan best;
    int bestIndex = -1;
    double bestCost = planner::kInf;
    int blocked = 0, unreachable = 0;
    for (int i = 0; i < goal_count; ++i) {
        const GoalPlan cand = planOneGoal(start, goals[i], footprint, carrying, raw);
        if (!cand.have || cand.plan.point_count <= 0) {
            if (cand.goal_blocked)
                ++blocked;
            else
                ++unreachable;
            continue;
        }
        const double cost = pathfindGoalCost(cand.plan.length, start.a, goals[i].a);
        if (cost < bestCost) {
            bestCost = cost;
            best = cand;
            bestIndex = i;
        }
    }

    if (bestIndex < 0) {
        LOG_WARNING("Pathfinding: no goal reachable from (", int(start.x), ",", int(start.y), "): ",
                    blocked, " blocked, ", unreachable, " unreachable");
        state.last = PlanOutput{};
        return 0;
    }

    state.last = best.plan;
    state.last.goal_blocked = best.goal_blocked;
    state.lastHeadings = best.headings;
    if (best.gap < 0.0) {
        LOG_WARNING("Pathfinding: best path still grazes an obstacle after re-tweak");
    }
    for (int i = 0; i < state.last.point_count; ++i) {
        path[i] = {state.last.points[i].x, state.last.points[i].y, state.lastHeadings[i]};
    }
    path_length_mm = state.last.length;
    chosen_index = bestIndex;
    return state.last.point_count;
}

void pathfindSetup(const quarry_t* quarry, int quarryCount, const quarry_t* looseStones,
                   int looseCount, const wallZone_t* wallZone, int wallZoneCount) {
    state.quarry = quarry;
    state.quarryCount = quarryCount;
    state.looseStones = looseStones;
    state.looseCount = looseCount;
    state.wallZone = wallZone;
    state.wallZoneCount = wallZoneCount;
    state.haveZones = true;
    rebuildObstacles();
}

void pathfindSetGrippers(const bool active[PATHFIND_GRIPPER_COUNT]) {
    if (active == nullptr) return;
    for (int i = 0; i < PATHFIND_GRIPPER_COUNT; ++i) gGripperActive[i] = active[i];
    // A back gripper can only hold a stone when the gate on the same side does:
    // wall3 (back-right, 2) needs gate2 (right, 5), wall4 (back-left, 3) needs
    // gate1 (left, 4). Enforced here too so no caller can leave an invalid state.
    if (gGripperActive[2] && !gGripperActive[5]) gGripperActive[2] = false;
    if (gGripperActive[3] && !gGripperActive[4]) gGripperActive[3] = false;
}

bool pathfindGripperAvailable(int face) {
    if (face < 0 || face >= PATHFIND_GRIPPER_COUNT) return false;
    if (gGripperActive[face]) return false;
    // A back gripper can only be used after the gate on the same side has picked
    // up a stone. y is left-positive, so gate1 (4) is the left gate and gate2
    // (5) the right gate; wall3 (2) is back-right and wall4 (3) back-left.
    constexpr int kBackRight = 2;
    constexpr int kBackLeft = 3;
    constexpr int kGateLeft = 4;  // gate1
    constexpr int kGateRight = 5; // gate2
    if (face == kBackRight && !gGripperActive[kGateRight]) return false;
    if (face == kBackLeft && !gGripperActive[kGateLeft]) return false;
    return true;
}

bool pathfindTakePose(int face, position_t stone, int side, position_t& out) {
    if (!pathfindGripperAvailable(face)) return false;

    const GripperPose& g = kGrippers[face];
    // Heading that rotates the face normal onto the stone's own axis, turned
    // around for side 1 so the same face grips the stone's opposite face.
    const double theta = stone.a + (side ? 180.0 : 0.0) - g.a;
    const double tr = theta * PI / 180.0;
    const double c = std::cos(tr), s = std::sin(tr);

    // Centre of the stone this face would hold, in the robot frame.
    const double ar = g.a * PI / 180.0;
    const Vec normal{std::cos(ar), std::sin(ar)};
    const Vec centre{g.x + FACE_CLEARANCE_MM * normal.x, g.y + FACE_CLEARANCE_MM * normal.y};

    // Robot centre that would put that held stone exactly on the table stone.
    const Vec grab{stone.x - (c * centre.x - s * centre.y),
                   stone.y - (s * centre.x + c * centre.y)};

    const Vec stonePos{stone.x, stone.y};
    // The standoff runs along the quarry's own axis, so the last approach is
    // straight along the robot's heading instead of diagonally out of `grab`.
    // Side 0 grips the stone's -a face and side 1 its opposite one.
    const double backRad = (stone.a + (side ? 0.0 : 180.0)) * PI / 180.0;
    const Vec back{std::cos(backRad), std::sin(backRad)}; // from the stone toward the robot
    const double alongAxis = (grab - stonePos).dot(back); // grab pose position on that axis

    constexpr double kTakeStandoff = 80.0;

    // Only the quarries in the middle of the table have two usable approach
    // sides; for one against a wall the outward pose is off the table. The pose
    // only ever moves further along `back` from here and the table is convex, so
    // a ray that already leaves the table never comes back: reject it before
    // doing any of the footprint work.
    constexpr double kEdgeMargin = 25.0; // half the 50 mm border wall
    const Vec closest = grab + back * kTakeStandoff;
    if (std::fabs(closest.x) > state.input.table_half_x - kEdgeMargin ||
        std::fabs(closest.y) > state.input.table_half_y - kEdgeMargin)
        return false;

    // Stop with the gripper ~80 mm short of the stone, measured on the axis.
    // Already-carried stones can reach far past the reference point, so first back
    // off by however far the footprint reaches toward this stone: parking inside
    // the quarry cluster would just put the pose inside a neighbour's clearance.
    const Polygon footprint = buildFootprintPolygon();
    double standoff = kTakeStandoff;
    if (footprint.n > 0) {
        // Robot-frame direction that maps to world `back` at this heading.
        const Vec dRobot = planner::rotate(back, -theta);
        double minProj = 0.0; // the reference point is at the origin
        for (int k = 0; k < footprint.n; ++k)
            minProj = std::min(minProj, footprint.pts[k].dot(dRobot));
        const double reach = -minProj; // furthest the footprint reaches toward the stone
        const double need = reach + BLOCK_WIDTH / 2.0 + ROBOT_CLEARANCE;
        if (need > alongAxis + standoff) standoff = need - alongAxis;
    }

    // Then refine with the exact gap: the stone stays a planning obstacle, so the
    // pose must be drivable on its own and no path may be routed through it.
    const Polygon stonePoly =
        Polygon::rectangle(stone.x, stone.y, BLOCK_WIDTH, BLOCK_LENGTH, stone.a);
    const Polygon hull = planner::rotate_polygon(footprint, theta);
    for (int attempt = 0; attempt < 4; ++attempt) {
        const Vec p = grab + back * standoff;
        Polygon placed = hull;
        for (int k = 0; k < placed.n; ++k) placed.pts[k] = placed.pts[k] + p;
        placed.finalize();
        // offset_polygon() gives the planner sharp corners, so keep a little
        // slack over the nominal clearance to stay outside its configuration
        // obstacle.
        const double gap = planner::sat_gap(placed, stonePoly);
        if (gap >= ROBOT_CLEARANCE + 5.0) break;
        standoff += ROBOT_CLEARANCE + 5.0 - gap;
    }

    const Vec approach = grab + back * standoff;

    out.x = approach.x;
    out.y = approach.y;
    out.a = wrap180(theta);
    return true;
}

bool pathfindTakePose(int face, position_t stone, position_t& out) {
    return pathfindTakePose(face, stone, 0, out);
}

void pathfindSetOpponent(position_t pos) {
    const bool known = pos.x < 2000.0; // OPPONENT_POS_UNKNOWN is (3000, 0)

    if (!known) {
        removeOpponent();
        return;
    }

    const Vec center{pos.x, pos.y};
    if (state.opponentIndex >= 0) {
        moveOpponent(center);
    } else {
        addOpponent(center);
    }
}

void pathfindToJson(json& out) {
    out = json::object();

    json obstacles = json::array();
    for (int i = 0; i < state.input.obstacle_count; i++) {
        // Wall elements are exported as part of the table construction, not as
        // obstacles; the protected corner zones stay visible as colliders.
        if (state.obstacleType[i] == ObstacleType::Wall) continue;
        const ObstacleInput& ob = state.input.obstacles[i];
        const char* kind = state.obstacleType[i] == ObstacleType::Opponent ? "opponent"
                           : state.obstacleType[i] == ObstacleType::Corner ? "corner"
                                                                          : "stone";
        obstacles.push_back({{"kind", kind}, {"corners", polygonToJson(ob.poly)}});
    }
    out["obstacles"] = obstacles;

    // Unrotated: the frontend places it at `pos` and applies the heading itself.
    out["robot"] = polygonToJson(buildChassisPolygon());

    // Stones currently held by the grippers, in the robot frame, so the display
    // can draw them attached to the robot.
    json stones = json::array();
    for (int i = 0; i < PATHFIND_GRIPPER_COUNT; ++i) {
        if (gGripperActive[i]) stones.push_back(polygonToJson(buildStonePolygon(i)));
    }
    out["stones"] = stones;

    // Every gripper face with its state, so the display can show where they are
    // and whether each is holding a stone.
    json grippers = json::array();
    for (int i = 0; i < PATHFIND_GRIPPER_COUNT; ++i) {
        grippers.push_back({{"x", kGrippers[i].x},
                            {"y", kGrippers[i].y},
                            {"a", kGrippers[i].a},
                            {"active", gGripperActive[i]}});
    }
    out["grippers"] = grippers;

    json path = json::array();
    for (int i = 0; i < state.last.point_count; i++) {
        path.push_back({{"x", state.last.points[i].x},
                        {"y", state.last.points[i].y},
                        {"a", state.lastHeadings[i]}});
    }
    out["path"] = path;
    out["found"] = state.last.found;
    out["length_mm"] = state.last.found ? state.last.length : 0.0;
}
