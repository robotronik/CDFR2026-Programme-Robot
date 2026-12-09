#include "navigation/pathfind.hpp"

#include <array>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <vector>

#include "defs/constante.h" // GRIPPER_POSITION
#include "navigation/convexPathfind.hpp"
#include "utils/logger.hpp"

namespace {

using planner::ObstacleInput;
using planner::ObstacleKind;
using planner::PlanInput;
using planner::PlanOutput;
using planner::Polygon;
using planner::Vec;

// What an obstacle slot represents, so the JSON export can name it for the
// display. The construction kinds mirror the wall zones the obstacles come from.
enum class ObstacleType { Stone,
                          Wall,
                          Gate,
                          Tower,
                          Corner,
                          Opponent };

constexpr double OPPONENT_SIZE = 400.0;

constexpr double BLOCK_LENGTH = 320.0;
constexpr double BLOCK_WIDTH = 110.0;

constexpr double CORNER_SIZE_X = 300.0;
constexpr double CORNER_SIZE_Y = 200.0;

// Hard minimum gap the real robot footprint must keep from every collider
// (stones, walls, opponent). Paths that cannot achieve it are refused.
constexpr double REQUIRED_CLEARANCE = 15.0;
// The search footprint is offset a little beyond the requirement so the goal
// heading is comfortably feasible; the heading DP then enforces the exact gap.
constexpr double ROBOT_CLEARANCE = REQUIRED_CLEARANCE + 5.0;
// Two rigid bodies parked side by side only have to not touch. Used for the take
// pose - carried stones may end up right next to the stone being grabbed - and
// for the parked goal sample of a plan.
constexpr double CONTACT_CLEARANCE = 1.0;
// The last stretch of an approach may use less than the driving clearance: the
// robot has to enter the quarry cluster to reach the stone, and it does that
// slowly. The margin tapers from the full requirement to contact over this
// distance from the goal.
constexpr double APPROACH_RELAX_MM = 250.0;

// Clearance required at a point `d` from the goal.
double requiredNear(double d) {
    if (d >= APPROACH_RELAX_MM) return REQUIRED_CLEARANCE;
    const double t = std::max(0.0, d) / APPROACH_RELAX_MM;
    return CONTACT_CLEARANCE + (REQUIRED_CLEARANCE - CONTACT_CLEARANCE) * t;
}

constexpr double PI = 3.14159265358979323846;

// Chassis: equilateral triangle
constexpr double CHASSIS_RADIUS_MM = 260;
// The real body is not a sharp triangle: its corners are trimmed by this much.
constexpr double CHASSIS_CORNER_CUT_MM = 65.0;

// A held stone is 320 mm wide along the face and 110 mm deep, its inner edge
// FACE_CLEARANCE_MM from the robot centre along the face normal.
constexpr double STONE_WIDTH_MM = 320.0;
constexpr double STONE_DEPTH_MM = 110.0;
constexpr double FACE_CLEARANCE_MM = 55.0;

// Which grippers currently hold a stone (set by pathfindSetGrippers).
bool gGripperActive[PATHFIND_GRIPPER_COUNT] = {false, false, false, false, false, false};

// Cuts `cut` mm off every corner of a convex polygon: each vertex is replaced by
// the two points that far along its two edges, so the corner becomes a flat edge.
Polygon chamferPolygon(const Polygon& poly, double cut) {
    std::vector<Vec> pts;
    for (int i = 0; i < poly.n; ++i) {
        const Vec& cur = poly.pts[i];
        const Vec toPrev = poly.pts[(i + poly.n - 1) % poly.n] - cur;
        const Vec toNext = poly.pts[(i + 1) % poly.n] - cur;
        const double lenPrev = toPrev.norm(), lenNext = toNext.norm();
        if (lenPrev < 1e-9 || lenNext < 1e-9) continue;
        // Never eat more than a bit less than half an edge.
        const double d = std::min(cut, 0.45 * std::min(lenPrev, lenNext));
        pts.push_back(cur + toPrev * (d / lenPrev));
        pts.push_back(cur + toNext * (d / lenNext));
    }
    return Polygon::from_points(pts.data(), int(pts.size()));
}

Polygon buildChassisPolygon() {
    const double r = CHASSIS_RADIUS_MM;
    // Corners sit at 60/180/300 deg: the two front ones share the flat front
    // side, the third is the apex pointing back.
    const double halfSide = r * 0.8660254037844386; // (sqrt(3)/2) * r
    const Vec hull[] = {
        {0.5 * r, halfSide},
        {0.5 * r, -halfSide},
        {-r, 0.0},
    };
    return chamferPolygon(Polygon::from_points(hull, 3), CHASSIS_CORNER_CUT_MM);
}

// A stone rectangle in the robot frame for gripper `i`.
Polygon buildStonePolygon(int i) {
    const position_t& g = GRIPPER_POSITION[i];
    const double ar = g.a * PI / 180.0;
    const Vec normal{std::cos(ar), std::sin(ar)};
    const Vec tangent{-normal.y, normal.x};
    const Vec center{g.x + FACE_CLEARANCE_MM * normal.x, g.y + FACE_CLEARANCE_MM * normal.y};
    const Vec hw = tangent * (STONE_WIDTH_MM / 2.0);
    const Vec hd = normal * (STONE_DEPTH_MM / 2.0);
    const Vec v[4] = {center - hw - hd, center + hw - hd, center + hw + hd, center - hw + hd};
    return Polygon::from_points(v, 4);
}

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

Footprint buildFootprint() {
    Footprint fp;
    const Polygon chassis = buildChassisPolygon();
    fp.parts.push_back(chassis);
    std::vector<Vec> pts;
    for (int i = 0; i < chassis.n; ++i) pts.push_back(chassis.pts[i]);
    for (int i = 0; i < PATHFIND_GRIPPER_COUNT; ++i) {
        if (!gGripperActive[i]) continue;
        const Polygon stone = buildStonePolygon(i);
        fp.parts.push_back(stone);
        for (int k = 0; k < stone.n; ++k) pts.push_back(stone.pts[k]);
    }
    fp.hull = Polygon::from_points(pts.data(), int(pts.size()));
    for (const Vec& p : pts) fp.radius = std::max(fp.radius, p.norm());
    return fp;
}

// Squared gap between a point and a polygon's bounding box; 0 when inside. Used
// as a cheap, conservative lower bound for the real distance.
double aabb_gap_sq(const Polygon& poly, const Vec& p) {
    const double dx = std::max(0.0, std::max(poly.min_corner.x - p.x, p.x - poly.max_corner.x));
    const double dy = std::max(0.0, std::max(poly.min_corner.y - p.y, p.y - poly.max_corner.y));
    return dx * dx + dy * dy;
}

// Rotates and moves a convex shape to `p` at `heading`.
Polygon place(const Polygon& shape, double heading, const Vec& p) {
    Polygon out = planner::rotate_polygon(shape, heading);
    for (int k = 0; k < out.n; ++k) out.pts[k] = out.pts[k] + p;
    out.finalize();
    return out;
}

// Places every part once, for the loops that test many obstacles at one pose.
std::vector<Polygon> placeParts(const Footprint& fp, double heading, const Vec& p) {
    std::vector<Polygon> out;
    out.reserve(fp.parts.size());
    for (const Polygon& part : fp.parts) out.push_back(place(part, heading, p));
    return out;
}

// The footprint placed at one pose. The carried stones are placed lazily, since
// most obstacles are far enough that the hull gap alone proves the pose fits.
class PlacedFootprint {
    public:
        PlacedFootprint(const Footprint& fp, double heading, const Vec& p)
            : fp_(fp), heading_(heading), p_(p), hull_(place(fp.hull, heading, p)) {}

        const Polygon& hull() const { return hull_; }

        const std::vector<Polygon>& parts() {
            if (!partsReady_) {
                parts_ = placeParts(fp_, heading_, p_);
                partsReady_ = true;
            }
            return parts_;
        }

    private:
        const Footprint& fp_;
        double heading_;
        Vec p_;
        Polygon hull_;
        std::vector<Polygon> parts_;
        bool partsReady_ = false;
};

// Signed gap between the footprint at this pose and `obstacle`. The hull is a
// superset of the parts, so a hull gap of at least REQUIRED_CLEARANCE proves the
// parts clear it too: the exact per-part test only runs in the tight cases.
// Gap the *chassis* keeps from `obstacle` at this pose. The hull is a superset, so
// a hull gap of at least the requirement proves the chassis clears too.
double chassisClearance(double hullGap, const std::vector<Polygon>& placedParts,
                        const Polygon& obstacle) {
    // The hull clears the requirement, so the chassis does too: use that bound.
    if (hullGap >= REQUIRED_CLEARANCE || placedParts.empty()) return hullGap;
    // Otherwise measure the chassis itself. It must NOT be clamped by the hull gap:
    // the hull includes the carried stones, which are allowed to sit much closer.
    return planner::sat_gap(placedParts.front(), obstacle);
}

// Feasibility at this pose: the chassis must keep `chassisRequired` from the
// obstacle, while carried stones only have to avoid touching it. The grippers are
// 330 mm apart and hold 320 mm stones, so two carried stones almost touch - that
// is how the machine is built, not a collision.
bool poseFits(double hullGap, const std::vector<Polygon>& placedParts, const Polygon& obstacle,
              double chassisRequired) {
    if (hullGap >= chassisRequired) return true; // superset clears: so does everything
    if (placedParts.empty()) return hullGap >= chassisRequired;
    if (planner::sat_gap(placedParts.front(), obstacle) < chassisRequired) return false;
    for (size_t i = 1; i < placedParts.size(); ++i)
        if (planner::sat_gap(placedParts[i], obstacle) < CONTACT_CLEARANCE) return false;
    return true;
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

bool sameShape(const Polygon& a, const Polygon& b) {
    if (a.n != b.n || a.n <= 0) return false;
    return std::fabs(a.pts[0].x - b.pts[0].x) < 1e-6 && std::fabs(a.pts[0].y - b.pts[0].y) < 1e-6;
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
// Worst *slack* along the plan: how much room the chassis has beyond what the
// approach requires at that point (negative means it is tighter than allowed).
// Working in slack rather than raw gap keeps this consistent with the heading DP,
// which relaxes the requirement as the robot enters the quarry cluster.
double worst_clearance(const Footprint& fp, const Vec* pts, const double* headings, int count,
                       const std::vector<Polygon>& raw, const Polygon* targetStone) {
    double worst = planner::kInf;
    const double reach2 = (fp.radius + REQUIRED_CLEARANCE) * (fp.radius + REQUIRED_CLEARANCE);

    // A start inside an obstacle cannot meet any clearance there. Let the robot
    // drive out of that obstacle before the clearance starts to be enforced.
    bool escaping = false;
    {
        const PlacedFootprint startPose(fp, headings[0], pts[0]);
        for (const Polygon& ob : raw) {
            if (aabb_gap_sq(ob, pts[0]) >= reach2) continue;
            if (planner::sat_gap(startPose.hull(), ob) < 0.0) {
                escaping = true;
                break;
            }
        }
    }

    for (int i = 1; i < count; ++i) {
        // The start (the robot is already parked there) and the goal (the take pose,
        // validated separately) only need contact; only the driving in between needs
        // the full clearance. These are the same exclusions the heading DP makes.
        // Sample fractions along the segment. Kept in a local array: an
        // std::initializer_list built from a conditional would dangle.
        std::array<double, 5> ts{};
        int tn = 0;
        if (i == 1) {
            ts = {0.25, 0.5, 0.75, 1.0};
            tn = 4;
        } else if (i == count - 1) {
            ts = {0.0, 0.25, 0.5, 0.75};
            tn = 4;
        } else {
            ts = {0.0, 0.25, 0.5, 0.75, 1.0};
            tn = 5;
        }
        for (int ti = 0; ti < tn; ++ti) {
            const double t = ts[ti];
            const Vec p = pts[i - 1] + (pts[i] - pts[i - 1]) * t;
            const double h = lerp_angle(headings[i - 1], headings[i], t);
            PlacedFootprint pose(fp, h, p);
            const double required = requiredNear(dist(p, pts[count - 1]));
            double sample = planner::kInf;
            bool overlaps = false;
            for (const Polygon& ob : raw) {
                if (aabb_gap_sq(ob, p) >= reach2) continue;
                const double fast = planner::sat_gap(pose.hull(), ob);
                if (fast >= REQUIRED_CLEARANCE) {
                    sample = std::min(sample, fast - required);
                    continue;
                }
                const std::vector<Polygon>& parts = pose.parts();
                const double g = chassisClearance(fast, parts, ob);
                if (targetStone != nullptr && sameShape(ob, *targetStone)) {
                    // Taken stone: no driving clearance, but no overlap either - for
                    // the chassis or for anything it carries.
                    if (!poseFits(fast, parts, ob, CONTACT_CLEARANCE)) {
                        sample = std::min(sample, -1.0);
                        overlaps = true;
                    }
                    continue;
                }
                sample = std::min(sample, g - required);
                // A carried stone overlapping this obstacle makes the pose invalid
                // however much room the chassis has.
                if (!poseFits(fast, parts, ob, required)) {
                    sample = std::min(sample, -1.0);
                    overlaps = true;
                    break;
                }
            }
            if (escaping && overlaps) continue; // still driving out of the start obstacle
            if (!overlaps) escaping = false;
            worst = std::min(worst, sample);
        }
    }
    if (escaping) return -1.0; // never got clear of the start obstacle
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
bool plan_headings(const std::vector<Vec>& poly, const Footprint& footprint,
                   const std::vector<Polygon>& raw, const Polygon* targetStone,
                   double start_heading, double goal_heading, bool carrying,
                   std::vector<Vec>& out_pts, std::vector<double>& out_headings) {
    if (poly.size() < 2) return false;

    constexpr double kStepDeg = 15.0;   // heading candidates
    constexpr double kSampleMm = 30.0;  // arc-length sample spacing
    constexpr double kSpinW = 1.0;      // cost per degree of rotation
    constexpr double kTightW = 1.0;     // extra spin cost where headings are constrained
    constexpr double kTrackW = 0.8;     // pull toward the early-turn reference heading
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
    // Obstacles no heading can reach are skipped: every part stays within
    // footprint.radius of the sample point, so the AABB gap is a safe lower
    // bound. Roads full of one or two nearby stones dominate the table.
    const double reach2 =
        (footprint.radius + REQUIRED_CLEARANCE) * (footprint.radius + REQUIRED_CLEARANCE);
    std::vector<const Polygon*> near;
    near.reserve(raw.size());
    for (int i = 1; i < N; ++i) {
        near.clear();
        for (const Polygon& ob : raw)
            if (aabb_gap_sq(ob, out_pts[i]) < reach2) near.push_back(&ob);
        const double required = requiredNear(dist(out_pts[i], out_pts.back()));
        int good = 0;
        for (int k = 0; k < K; ++k) {
            PlacedFootprint pose(footprint, hdg[k], out_pts[i]);
            double mn = planner::kInf;
            bool fits = true;
            for (const Polygon* obp : near) {
                const Polygon& ob = *obp;
                const double fast = planner::sat_gap(pose.hull(), ob);
                // The hull outgrows every part, so clearing by the requirement
                // settles the whole pose without placing the carried stones.
                if (fast >= REQUIRED_CLEARANCE) {
                    mn = std::min(mn, fast);
                    continue;
                }
                const std::vector<Polygon>& parts = pose.parts();
                // The stone being taken imposes no driving clearance, but nothing
                // may pass through it: chassis *and* carried stones stay
                // contact-free of it.
                if (targetStone != nullptr && sameShape(ob, *targetStone)) {
                    if (!poseFits(fast, parts, ob, CONTACT_CLEARANCE))
                        mn = std::min(mn, -1.0);
                    continue;
                }
                mn = std::min(mn, chassisClearance(fast, parts, ob));
                // The chassis keeps the driving clearance, tapering to contact as
                // it enters the quarry cluster to reach the stone.
                if (!poseFits(fast, parts, ob, required)) {
                    fits = false;
                    break;
                }
            }
            clr[i][k] = mn;
            feas[i][k] = fits;
            if (feas[i][k]) ++good;
        }
        tight[i] = 1.0 - double(good) / double(K);
        if (good == 0) return false; // no heading fits here at all: not drivable
    }
    tight[0] = N > 1 ? tight[1] : 0.0;

    // DP: minimise spin, bounded turn per step, spin penalised in tight spots.
    // Allow at least one heading bucket per sample so a carrying robot can
    // still turn (slowly) instead of being frozen.
    const double maxTurn = std::max(rate * step, kStepDeg);
    std::vector<std::vector<double>> dp(N, std::vector<double>(K, planner::kInf));
    std::vector<std::vector<int>> prev(N, std::vector<int>(K, -1));
    const double delta = wrap180(goal_heading - start_heading);
    // Reference heading to track: the net rotation, spent as early as the turn
    // rate allows. The spin then happens where the corridor is wide instead of in
    // the last metres in front of the quarry cluster - with a linear reference the
    // rotation finished at 85% of the path (median, measured). Rate-limited on
    // purpose: a reference asking for more than the robot can turn only pushes the
    // DP to graze between samples, and a short path has nothing to front-load.
    const double refRatePerMm = 0.75 * rate; // deg per mm
    dp[0][startIdx] = 0.0;
    for (int i = 1; i < N; ++i) {
        const double segTight = std::max(tight[i - 1], tight[i]);
        const double limit = refRatePerMm * double(i) * step;
        const double ref = start_heading + std::max(-limit, std::min(limit, delta));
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
    // No heading schedule reaches the goal heading: the turn budget ran out. That
    // is not a spot to route around - more room fixes it - so nothing is reported.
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
        // A zone holding stones is a built construction; remember which one so
        // the display can draw walls, gates and towers with their own kind.
        ObstacleType type = ObstacleType::Stone;
        switch (zone.bestConstruction) {
            case ConstructionType::Wall: type = ObstacleType::Wall; break;
            case ConstructionType::Gate: type = ObstacleType::Gate; break;
            case ConstructionType::Tower: type = ObstacleType::Tower; break;
            default: break;
        }
        addObstacle(zone.pos, BLOCK_WIDTH, BLOCK_LENGTH, zone.pos.a, type);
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
int gFailPlanPath = 0;
int gFailHeadings = 0;
int gFailGap = 0;
// Attempts dropped because the re-rank ran out of time.
int gFailBudget = 0;

GoalPlan planOneGoal(const position_t& start, const position_t& goal, const Footprint& footprint,
                     bool carrying, const std::vector<Polygon>& raw,
                     const Polygon* targetStone = nullptr,
                     std::chrono::steady_clock::time_point deadline =
                         std::chrono::steady_clock::time_point::max()) {
    GoalPlan out;
    state.input.start = Vec{start.x, start.y};
    state.input.goal = Vec{goal.x, goal.y};

    double extra = 0.0;
    bool contactNeeded = false;
    // Widen and retry a few times: the plan is verified at points *between* the DP
    // samples, so a corridor that grazes there needs another go with more room.
    constexpr int kAttempts = 6;
    for (int attempt = 0; attempt < kAttempts; ++attempt) {
        // The re-rank budget is checked between candidates, so one goal with many
        // retries could otherwise stall the loop for half a second on its own.
        if (attempt > 0 && std::chrono::steady_clock::now() > deadline) {
            ++gFailBudget;
            break;
        }
        // The first attempts use the chassis at the goal heading with the driving
        // clearance; then one with contact clearance only, for take poses that sit
        // right next to the stone (the heading DP still keeps the drive clear);
        // the last uses the disc, which fits at any heading, as a fallback.
        const bool useDisc = (attempt == kAttempts - 1);
        const bool contact = (attempt == kAttempts - 2);
        // Only worth it when the driving clearance is what rejected the goal.
        if (contact && !contactNeeded) continue;
        // The disc is more conservative, so it can only help when a tight plan
        // existed but grazed. With stones attached the footprint is large and
        // the disc gets huge (slow and rarely feasible), so it is skipped then.
        const bool chassisOnly = (footprint.parts.size() <= 1);
        if (useDisc && !(out.have && out.gap < 0.0 && chassisOnly)) break;
        const double attemptExtra = useDisc ? 0.0 : extra;
        state.input.margin = 0.0;
        // Plan at the target heading: the controller turns towards goal.a as it
        // drives. offset_polygon moves each edge out by exactly the offset
        // (uniform margin) while keeping the vertex count, so the config space
        // stays small and this costs no extra planning time.
        const Polygon foot =
            useDisc ? buildDiscHull(footprint.hull)
                    : planner::rotate_polygon(footprint.parts.front(), goal.a);
        const double offsetMm = useDisc ? ROBOT_CLEARANCE
                                        : (contact ? CONTACT_CLEARANCE
                                                   : ROBOT_CLEARANCE + attemptExtra);
        state.input.robot = planner::offset_polygon(foot, offsetMm);
        state.input.robot_contact = planner::offset_polygon(foot, CONTACT_CLEARANCE);
        PlanOutput attemptPlan = planner::plan_path(state.input);

        if (!attemptPlan.found || attemptPlan.point_count <= 0) {
            if (!out.have) {
                out.goal_blocked = attemptPlan.goal_blocked;
                ++gFailPlanPath;
            }
            // Blocked by the driving clearance: the contact-clearance attempt may
            // still get there. Otherwise the goal is simply unreachable and
            // re-running the same search would only cost time.
            if (attemptPlan.goal_blocked) {
                contactNeeded = true;
                continue;
            }
            break;
        }

        // Assign headings with the clearance-aware DP: minimal spin, turning
        // where there is room, threading tight gaps at whatever heading fits.
        const std::vector<Vec> poly(attemptPlan.points.begin(),
                                    attemptPlan.points.begin() + attemptPlan.point_count);
        std::vector<Vec> dpPts;
        std::vector<double> dpHd;
        if (!plan_headings(poly, footprint, raw, targetStone, start.a, goal.a, carrying, dpPts,
                           dpHd)) {
            ++gFailHeadings;
            if (!out.have) out.goal_blocked = attemptPlan.goal_blocked;
            // No heading schedule fits this corridor: more room is the only lever
            // the geometric search understands, so widen and retry.
            if (!useDisc) extra = std::min(extra + 20.0, 150.0);
            continue;
        }

        const double gap =
            worst_clearance(footprint, dpPts.data(), dpHd.data(), int(dpPts.size()), raw,
                            targetStone);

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
        if (gap >= -1e-6) {
            break;
        }
        // Below the required clearance somewhere along the segment; widen the
        // corridor and retry so the real robot keeps the full gap.
        if (!useDisc) extra = std::min(extra + (-gap) + 5.0, 250.0);
    }

    // Refuse a path that still comes closer than the required gap anywhere.
    if (out.have && out.gap < -1e-6) {
        out.have = false;
        ++gFailGap;
    }

    // Keep the displayed inflation tied to the tight goal-heading footprint,
    // not whichever repair attempt ran last.
    state.input.margin = 0.0;
    state.input.robot = planner::offset_polygon(
        planner::rotate_polygon(footprint.parts.front(), goal.a), ROBOT_CLEARANCE);
    return out;
}

// Best-goal plan: goals already ordered cheapest first. Fills `path` and
// returns the point count, or 0 when none of them can be reached.
int planOrderedGoals(position_t start, const position_t goals[], const int order[], int order_count,
                     const Footprint& footprint, bool carrying, const std::vector<Polygon>& raw,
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

    const Footprint footprint = buildFootprint();
    bool carrying = false;
    for (int i = 0; i < PATHFIND_GRIPPER_COUNT; ++i) carrying = carrying || gGripperActive[i];

    // Obstacles are unchanged since the last full plan (rebuilt then), so the
    // raw set can be reused without rebuilding the search.
    std::vector<Polygon> raw;
    collectRawObstacles(state.input, raw);

    // Keep the stone being taken exempt from the driving clearance, or the last
    // metres of the approach would fail to re-anchor.
    const Polygon* targetStone = nullptr;
    if (state.input.contact_obstacle >= 0 &&
        state.input.contact_obstacle < state.input.obstacle_count)
        targetStone = &state.input.obstacles[state.input.contact_obstacle].poly;

    std::vector<Vec> dpPts;
    std::vector<double> dpHd;
    if (!plan_headings(poly, footprint, raw, targetStone, start.a, goalHeading, carrying, dpPts,
                       dpHd))
        return 0;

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
    gFailPlanPath = 0;
    gFailHeadings = 0;
    gFailGap = 0;
    gFailBudget = 0;

    // Rebuilt every call: stones are picked up and dropped, so a cache goes
    // stale as soon as a quarry's count changes.
    rebuildObstacles();

    std::vector<Polygon> raw;
    collectRawObstacles(state.input, raw);

    const Footprint footprint = buildFootprint();
    bool carrying = false;
    for (int i = 0; i < PATHFIND_GRIPPER_COUNT; ++i) carrying = carrying || gGripperActive[i];

    // The stone closest to the goal is the one being taken: it imposes no driving
    // clearance (the robot has to touch it), so mark it for the planner.
    const Polygon* targetStone = nullptr;
    {
        double best = 300.0; // mm: farther than this is not the target stone
        for (int i = 0; i < state.input.obstacle_count; ++i) {
            const Polygon& poly = state.input.obstacles[i].poly;
            if (poly.n <= 0) continue;
            double cx = 0.0, cy = 0.0;
            for (int k = 0; k < poly.n; ++k) {
                cx += poly.pts[k].x;
                cy += poly.pts[k].y;
            }
            cx /= poly.n;
            cy /= poly.n;
            const double d = planner::dist(Vec{goal.x, goal.y}, Vec{cx, cy});
            if (d < best) {
                best = d;
                targetStone = &poly;
            }
        }
    }

    const GoalPlan chosen = planOneGoal(start, goal, footprint, carrying, raw, targetStone);

    state.last = chosen.plan;
    state.last.goal_blocked = chosen.goal_blocked;
    state.lastHeadings = chosen.headings;

    if (!chosen.have || chosen.plan.point_count <= 0) {
        if (chosen.goal_blocked) {
            LOG_ERROR("Pathfinding: target is inside an obstacle, not moving");
        } else {
            LOG_WARNING("Pathfinding: no path to the target | failures: geometric ", gFailPlanPath,
                        ", heading DP ", gFailHeadings, ", gap ", gFailGap, ", out of time ",
                        gFailBudget);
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

    const Footprint footprint = buildFootprint();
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

int pathfindBestExact(position_t start, const position_t goals[], const position_t targetStones[],
                      int goal_count, position_t path[], double& path_length_mm,
                      int& chosen_index) {
    path_length_mm = 1e6;
    chosen_index = -1;
    if (goals == nullptr || goal_count <= 0) return 0;
    goal_count = std::min(goal_count, PATHFIND_MAX_GOALS);

    rebuildObstacles();

    const Footprint footprint = buildFootprint();
    bool carrying = false;
    for (int i = 0; i < PATHFIND_GRIPPER_COUNT; ++i) carrying = carrying || gGripperActive[i];

    // Plan every candidate exactly and compare length + turn, like the actions.
    // Every stone stays an obstacle: the take pose itself is stood off far enough
    // to clear the stone it targets (see pathfindTakePose), so no goal is
    // rejected by its own target and no path may cross a stone.
    std::vector<Polygon> raw;
    collectRawObstacles(state.input, raw);
    gFailPlanPath = 0;
    gFailHeadings = 0;
    gFailGap = 0;
    gFailBudget = 0;

    // Order the candidates with the shared multi-goal search: one geometric
    // search over all goals costs a few milliseconds, where the exact pass below
    // spends tens of milliseconds per goal, and its lengths predict the exact
    // cost far better than the straight line. The chassis disc is heading
    // independent, so one configuration space serves every goal; it is also
    // optimistic (it ignores the carried stones), which is why a goal it cannot
    // reach is only tried later, never dropped.
    // The clock covers the ranking too: the whole re-rank has to fit the budget.
    const auto started = std::chrono::steady_clock::now();
    state.input.start = Vec{start.x, start.y};
    state.input.margin = 0.0;
    state.input.contact_obstacle = -1;
    state.input.robot =
        planner::offset_polygon(buildDiscHull(buildChassisPolygon()), ROBOT_CLEARANCE);
    Vec goal_points[PATHFIND_MAX_GOALS];
    for (int i = 0; i < goal_count; ++i) goal_points[i] = Vec{goals[i].x, goals[i].y};
    // With only a few candidates the straight-line order is already good enough,
    // and the shared search would cost more than it saves.
    constexpr int kSharedMinGoals = 5;
    const planner::MultiPlanOutput shared =
        goal_count < kSharedMinGoals ? planner::MultiPlanOutput{}
                                     : planner::plan_path_best(state.input, goal_points, goal_count);

    // Pruning bound: the straight-line distance plus the turn is a lower bound on
    // pathfindGoalCost, so a candidate whose bound already loses to the best found
    // plan cannot win. The order is by shared cost, which is not monotonic in the
    // bound, so losers are skipped rather than ending the loop.
    struct Ranked {
            double bound;
            int index;
    };
    std::vector<Ranked> order;
    order.reserve(size_t(goal_count));
    for (int i = 0; i < goal_count; ++i)
        order.push_back({pathfindGoalCost(dist(Vec{start.x, start.y}, Vec{goals[i].x, goals[i].y}),
                                          start.a, goals[i].a),
                         i});
    std::stable_sort(order.begin(), order.end(),
                     [](const Ranked& a, const Ranked& b) { return a.bound < b.bound; });
    std::stable_sort(order.begin(), order.end(), [&](const Ranked& a, const Ranked& b) {
        return pathfindGoalCost(shared.goal_cost[a.index], start.a, goals[a.index].a) <
               pathfindGoalCost(shared.goal_cost[b.index], start.a, goals[b.index].a);
    });

    // The visit order is by shared cost, which is not monotonic in the bound, so
    // the tail can only be dropped using the smallest bound still left: suffix
    // minima make that a single comparison per candidate.
    std::vector<double> minBoundLeft(order.size() + 1, planner::kInf);
    for (size_t k = order.size(); k-- > 0;)
        minBoundLeft[k] = std::min(minBoundLeft[k + 1], order[k].bound);

    // A re-rank runs twice a second in a 20 ms control loop, so it must never
    // stall for long: once a plan is in hand, stop after the soft budget; failing
    // that, never spend more than the hard budget looking for one.
    constexpr double kSoftBudgetMs = 100.0;
    constexpr double kHardBudgetMs = 150.0;

    GoalPlan best;
    int bestIndex = -1;
    double bestCost = planner::kInf;
    int blocked = 0, unreachable = 0;
    for (size_t k = 0; k < order.size(); ++k) {
        if (minBoundLeft[k] >= bestCost) break; // the whole tail cannot beat it
        const int i = order[k].index;
        if (order[k].bound >= bestCost) continue; // this one cannot beat the plan in hand
        const double elapsed =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started)
                .count();
        if ((bestIndex >= 0 && elapsed > kSoftBudgetMs) || elapsed > kHardBudgetMs) {
            LOG_DEBUG("Pathfinding: re-rank budget reached after ", int(elapsed), " ms");
            break;
        }
        // Find the stone this goal takes, so the planner can let the robot touch it.
        const Polygon* target = nullptr;
        state.input.contact_obstacle = -1;
        if (targetStones != nullptr) {
            const position_t& stone = targetStones[i];
            for (int j = 0; j < state.input.obstacle_count; ++j) {
                const Polygon& poly = state.input.obstacles[j].poly;
                if (poly.n <= 0) continue;
                double cx = 0.0, cy = 0.0;
                for (int k = 0; k < poly.n; ++k) {
                    cx += poly.pts[k].x;
                    cy += poly.pts[k].y;
                }
                cx /= poly.n;
                cy /= poly.n;
                if (std::fabs(cx - stone.x) < 1.0 && std::fabs(cy - stone.y) < 1.0) {
                    state.input.contact_obstacle = j;
                    target = &poly;
                    break;
                }
            }
        }
        const GoalPlan cand = planOneGoal(start, goals[i], footprint, carrying, raw, target,
                                          started + std::chrono::milliseconds(int(kHardBudgetMs)));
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
        // How much room the *driving* shape has at the start: negative means the
        // robot is parked tighter than the driving clearance allows (the search
        // then has to escape before it can go anywhere).
        double startRoom = planner::kInf;
        {
            planner::PlanInput probe = state.input;
            probe.contact_obstacle = -1;
            probe.robot = planner::offset_polygon(
                planner::rotate_polygon(buildChassisPolygon(), start.a), ROBOT_CLEARANCE);
            probe.robot_contact = planner::offset_polygon(
                planner::rotate_polygon(buildChassisPolygon(), start.a), CONTACT_CLEARANCE);
            std::array<Polygon, planner::kMaxShapes> shapes;
            const int sc = planner::build_config_shapes(probe, shapes);
            for (int i = 0; i < sc; ++i)
                startRoom = std::min(
                    startRoom, planner::distance_to_polygon(Vec{start.x, start.y}, shapes[i]));
        }
        LOG_WARNING("Pathfinding: no goal reachable from (", int(start.x), ",", int(start.y), "): ",
                    blocked, " blocked, ", unreachable, " unreachable | failures: geometric ",
                    gFailPlanPath, ", heading DP ", gFailHeadings, ", gap ", gFailGap,
                    ", out of time ", gFailBudget,
                    " | start room ", int(startRoom), " mm, carried ", carrying);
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

double pathfindStoneCenterOffset() {
    return FACE_CLEARANCE_MM;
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

int gRefusedOffTable = 0;
int gRefusedUnreachable = 0;
int gRefusedBlocked = 0;

void pathfindResetTakePoseRefusals() {
    gRefusedOffTable = 0;
    gRefusedUnreachable = 0;
    gRefusedBlocked = 0;
}

void pathfindTakePoseRefusals(int& off_table, int& unreachable, int& blocked) {
    off_table = gRefusedOffTable;
    unreachable = gRefusedUnreachable;
    blocked = gRefusedBlocked;
}

bool pathfindTakePose(int face, position_t stone, int side, position_t& out) {
    if (!pathfindGripperAvailable(face)) return false;

    const position_t& g = GRIPPER_POSITION[face];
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

    // The standoff runs along the quarry's own axis, so the last approach is
    // straight along the robot's heading instead of diagonally out of `grab`.
    // Side 0 grips the stone's -a face and side 1 its opposite one.
    const double backRad = (stone.a + (side ? 0.0 : 180.0)) * PI / 180.0;
    const Vec back{std::cos(backRad), std::sin(backRad)}; // from the stone toward the robot

    // Gripper-to-stone distance of the take pose, on the quarry axis.
    constexpr double kTakeStandoff = 70.0;

    // Only the quarries in the middle of the table have two usable approach
    // sides; for one against a wall the outward pose is off the table. The pose
    // only ever moves further along `back` from here and the table is convex, so
    // a ray that already leaves the table never comes back: reject it before
    // doing any of the footprint work.
    constexpr double kEdgeMargin = 25.0; // half the 50 mm border wall
    const Vec closest = grab + back * kTakeStandoff;
    if (std::fabs(closest.x) > state.input.table_half_x - kEdgeMargin ||
        std::fabs(closest.y) > state.input.table_half_y - kEdgeMargin) {
        ++gRefusedOffTable;
        return false;
    }

    // The gripper only reaches the stone at the nominal standoff, so work out how
    // far back the footprint has to stay to clear the stone and refuse the pose
    // when that is further than the gripper can reach. Standing further away and
    // taking the stone anyway would be a lie: another stone is in the way.
    const Footprint footprint = buildFootprint();
    const Polygon stonePoly =
        Polygon::rectangle(stone.x, stone.y, BLOCK_WIDTH, BLOCK_LENGTH, stone.a);
    // The parts, not their hull, decide how close the robot can stand: a stone on
    // each front gripper leaves a real notch in front, and a quarry in that notch
    // is reachable. Carried stones only have to avoid overlapping the target - two
    // rigid stones side by side is a legal pose - so this is a contact test, not
    // the driving clearance used along the path.
    constexpr double kTakeClearance = CONTACT_CLEARANCE;
    std::vector<Polygon> parts;
    for (const Polygon& part : footprint.parts) parts.push_back(planner::rotate_polygon(part, theta));
    double standoff = kTakeStandoff;
    for (int attempt = 0; attempt < 4; ++attempt) {
        const Vec p = grab + back * standoff;
        double gap = planner::kInf;
        for (const Polygon& rotated : parts) {
            Polygon placed = rotated;
            for (int k = 0; k < placed.n; ++k) placed.pts[k] = placed.pts[k] + p;
            placed.finalize();
            gap = std::min(gap, planner::sat_gap(placed, stonePoly));
        }
        if (gap >= kTakeClearance) break;
        standoff += kTakeClearance - gap;
    }
    constexpr double kTakeTolerance = 5.0;
    if (standoff > kTakeStandoff + kTakeTolerance) {
        ++gRefusedUnreachable;
        return false;
    }

    // The pose also has to fit next to everything else: a neighbouring stone in the
    // same cluster can sit where the body would go, and the planner can never
    // reach a goal like that.
    {
        const Vec p = grab + back * kTakeStandoff;
        for (int j = 0; j < state.input.obstacle_count; ++j) {
            const Polygon& ob = state.input.obstacles[j].poly;
            if (sameShape(ob, stonePoly)) continue; // the target, handled above
            double gap = planner::kInf;
            for (const Polygon& rotated : parts) {
                Polygon placed = rotated;
                for (int k = 0; k < placed.n; ++k) placed.pts[k] = placed.pts[k] + p;
                placed.finalize();
                gap = std::min(gap, planner::sat_gap(placed, ob));
            }
            if (gap < CONTACT_CLEARANCE) {
                ++gRefusedBlocked;
                return false;
            }
        }
    }

    const Vec approach = grab + back * kTakeStandoff;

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
        const ObstacleInput& ob = state.input.obstacles[i];
        const char* kind = "stone";
        switch (state.obstacleType[i]) {
            case ObstacleType::Opponent: kind = "opponent"; break;
            case ObstacleType::Wall: kind = "wall"; break;
            case ObstacleType::Gate: kind = "gate"; break;
            case ObstacleType::Tower: kind = "tower"; break;
            case ObstacleType::Corner: kind = "corner"; break;
            default: break;
        }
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
        grippers.push_back({{"x", GRIPPER_POSITION[i].x},
                            {"y", GRIPPER_POSITION[i].y},
                            {"a", GRIPPER_POSITION[i].a},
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
