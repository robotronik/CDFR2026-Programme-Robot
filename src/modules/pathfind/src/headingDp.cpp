// Heading assignment (the DP over arc-length sample x heading) and the
// clearance evaluation used to verify a plan.

#include "navigation/PathfindEngine.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace pf {
namespace {

// Squared gap between a point and a polygon's bounding box; 0 when inside. Used
// as a cheap, conservative lower bound for the real distance.
double aabb_gap_sq(const Polygon& poly, const Vec& p) {
    const double dx = std::max(0.0, std::max(poly.min_corner.x - p.x, p.x - poly.max_corner.x));
    const double dy = std::max(0.0, std::max(poly.min_corner.y - p.y, p.y - poly.max_corner.y));
    return dx * dx + dy * dy;
}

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

// Gap the *chassis* keeps from `obstacle` at this pose. The hull is a superset
// of the parts, so a hull gap of at least the requirement proves the chassis
// clears too: the exact per-part test only runs in the tight cases.
double chassisClearance(double hullGap, const std::vector<Polygon>& placedParts,
                        const Polygon& obstacle) {
    // The hull clears the requirement, so the chassis does too: use that bound.
    if (hullGap >= REQUIRED_CLEARANCE || placedParts.empty()) return hullGap;
    // Otherwise measure the chassis itself. It must NOT be clamped by the hull gap:
    // the hull also covers the carried stones, which stick out well beyond it.
    return planner::sat_gap(placedParts.front(), obstacle);
}

// Feasibility at this pose: the chassis and everything it carries must keep
// `chassisRequired` from the obstacle. Carried stones used to only have to avoid
// touching it, but then a pose could graze in the heading check and still be
// rejected by the final verification of the same path.
bool poseFits(double hullGap, const std::vector<Polygon>& placedParts, const Polygon& obstacle,
              double chassisRequired) {
    if (hullGap >= chassisRequired) return true; // superset clears: so does everything
    if (placedParts.empty()) return hullGap >= chassisRequired;
    for (const Polygon& part : placedParts)
        if (planner::sat_gap(part, obstacle) < chassisRequired) return false;
    return true;
}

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

} // namespace

double wrap180(double d) {
    while (d > 180.0) d -= 360.0;
    while (d < -180.0) d += 360.0;
    return d;
}

// Worst slack along the plan: how much room the chassis has beyond what the
// approach requires at each sampled pose, negative meaning it is tighter than
// allowed. Working in slack (rather than the raw gap) keeps this consistent with
// the heading DP, which relaxes the requirement as the robot enters the quarry
// cluster. The first pose is skipped (the robot is already there).
double worst_clearance(const Footprint& fp, const Vec* pts, const double* headings, int count,
                       const std::vector<Polygon>& raw, bool hasTargetStone,
                       const Polygon& targetStone) {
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

    // Same model as the heading DP: drive the segment holding the current heading,
    // then pivot on the spot to the next one. So the poses that carry the full
    // margin are the ones the DP validated - each sample with its own heading -
    // and the poses in between only have to stay collision free.
    for (int i = 1; i < count; ++i) {
        // The start (the robot is already parked there) and the goal (the take pose,
        // validated separately) only need contact; only the driving in between needs
        // the full clearance.
        const bool isGoal = (i == count - 1);
        // 1.0 is the arrival pose; the rest are on the way there.
        constexpr std::array<double, 4> ts{0.25, 0.5, 0.75, 1.0};
        for (double t : ts) {
            const Vec p = pts[i - 1] + (pts[i] - pts[i - 1]) * t;
            // The arrival pose uses the new heading; the way there holds the old one.
            const bool arrival = t >= 1.0 - 1e-9;
            const double h = arrival ? headings[i] : headings[i - 1];
            const double required = (arrival && !isGoal) ? REQUIRED_CLEARANCE : 0.0;
            PlacedFootprint pose(fp, h, p);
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
                if (hasTargetStone && sameShape(ob, targetStone)) {
                    // Taken stone: no driving clearance, but no overlap either - for
                    // the chassis or for anything it carries.
                    if (!poseFits(fast, parts, ob, 0.0)) {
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

// Assign headings along a fixed geometry with a DP over (arc-length sample,
// heading). The objective is to minimise total spin (so stones stay in the
// grippers) while keeping every sampled footprint clear. Rotating is charged
// extra where the heading set is narrow (tight passages), so the robot turns
// where there is room and strafes through the gap at a fixed heading. Any turn
// rate is allowed, at a price that grows once it passes `rate`.
bool plan_headings(const std::vector<Vec>& poly, const Footprint& footprint,
                   const std::vector<Polygon>& raw, bool hasTargetStone,
                   const Polygon& targetStone, double start_heading, double goal_heading,
                   bool carrying, std::vector<Vec>& out_pts, std::vector<double>& out_headings) {
    if (poly.size() < 2) {
        if (poly.empty()) return false;
        out_pts = poly;
        out_headings = {goal_heading};
        return true;
    }

    constexpr double kStepDeg = 15.0;   // heading candidates
    constexpr double kSampleMm = 60.0;  // arc-length sample spacing
    constexpr double kSpinW = 3.0;      // cost per degree of rotation
    constexpr double kFastW = 1.0;      // extra cost per degree turned faster than `rate`
    constexpr double kTightW = 1.0;     // extra spin cost where headings are constrained
    constexpr double kTrackW = 0.8;     // pull toward the early-turn reference heading
    // Deg per mm of path that cost nothing extra; anything faster pays kFastW.
    const double rate = (carrying ? 0.3 : 0.5) / 3.0;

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
    std::vector<std::vector<char>> feas(N, std::vector<char>(K, 0));
    std::vector<double> tight(N, 0.0);
    // Obstacles no heading can reach are skipped: every part stays within
    // footprint.radius of the sample point, so the AABB gap is a safe lower
    // bound. Roads full of one or two nearby stones dominate the table.
    const double reach2 =
        (footprint.radius + REQUIRED_CLEARANCE) * (footprint.radius + REQUIRED_CLEARANCE);
    std::vector<const Polygon*> near;
    near.reserve(raw.size());
    for (int i = 0; i < N; ++i) {
        near.clear();
        for (const Polygon& ob : raw)
            if (aabb_gap_sq(ob, out_pts[i]) < reach2) near.push_back(&ob);
        // The robot may already be parked close to something at the start; only
        // collision-free is required there (it can rotate before driving off).
        const double required = i == 0 ? 0.0 : REQUIRED_CLEARANCE;
        int good = 0;
        for (int k = 0; k < K; ++k) {
            PlacedFootprint pose(footprint, hdg[k], out_pts[i]);
            bool fits = true;
            for (const Polygon* obp : near) {
                const Polygon& ob = *obp;
                const double fast = planner::sat_gap(pose.hull(), ob);
                // The hull outgrows every part, so clearing by the requirement
                // settles the whole pose without placing the carried stones.
                if (fast >= REQUIRED_CLEARANCE) {
                    continue;
                }
                const std::vector<Polygon>& parts = pose.parts();
                // The stone being taken imposes no driving clearance, but nothing
                // may pass through it: chassis *and* carried stones stay
                // contact-free of it.
                if (hasTargetStone && sameShape(ob, targetStone)) {
                    // The stone being taken imposes no driving clearance, but
                    // neither the chassis nor a carried stone may overlap it.
                    if (!poseFits(fast, parts, ob, 0.0)) {
                        fits = false;
                        break;
                    }
                    continue;
                }
                // The chassis keeps the driving clearance
                // it enters the quarry cluster to reach the stone.
                if (!poseFits(fast, parts, ob, required)) {
                    fits = false;
                    break;
                }
            }
            feas[i][k] = fits;
            if (feas[i][k]) ++good;
        }
        tight[i] = 1.0 - double(good) / double(K);
        if (good == 0) return false; // no heading fits here at all: not drivable
    }
    const double tight0 = tight[0];
    tight[0] = N > 1 ? tight[1] : 0.0;

    // Pivoting happens at a sample, so every heading the pivot sweeps through has
    // to fit there. At most half a turn, so the walk over the grid stays short.
    auto pivotBlocked = [&](int i, int j, int steps) {
        if (steps == 0) return false;
        const int dir = steps > 0 ? 1 : -1;
        for (int t = dir; t != steps; t += dir) {
            int idx = (j + t) % K;
            if (idx < 0) idx += K;
            if (!feas[i][idx]) return true;
        }
        return false;
    };

    // DP: minimise spin. Any turn rate is allowed - the robot can pivot on the
    // spot - it just costs more, so the DP turns where there is room and only pays
    // the fast-turn surcharge where it has to. `rate` is the rate that is free.
    std::vector<std::vector<double>> dp(N, std::vector<double>(K, planner::kInf));
    std::vector<std::vector<int>> prev(N, std::vector<int>(K, -1));
    // Reference heading to track: the goal heading, straight away, so the robot
    // points where it is going as early as the DP can afford and then drives the
    // rest of the path without spinning.
    const double ref = goal_heading;
    const double freeTurn = rate * step; // degrees a step may spend at no surcharge
    dp[0][startIdx] = 0.0;
    // Allow pivoting on the spot at the start before driving off: on a short
    // path the first sample may already be too tight to turn at.
    for (int k = 0; k < K; ++k) {
        if (k == startIdx || !feas[0][k]) continue;
        const int steps = int(std::lround(wrap180(hdg[k] - hdg[startIdx]) / kStepDeg));
        if (pivotBlocked(0, startIdx, steps)) continue;
        const double turn = std::fabs(wrap180(hdg[k] - hdg[startIdx]));
        dp[0][k] = kSpinW * turn * (1.0 + kTightW * tight0);
    }
    for (int i = 1; i < N; ++i) {
        const double segTight = std::max(tight[i - 1], tight[i]);
        for (int k = 0; k < K; ++k) {
            if (!feas[i][k]) continue;
            const double trackPen = kTrackW * std::fabs(wrap180(hdg[k] - ref));
            for (int j = 0; j < K; ++j) {
                if (dp[i - 1][j] == planner::kInf) continue;
                const double turn = std::fabs(wrap180(hdg[k] - hdg[j]));
                // Turning on the spot at this sample sweeps the headings in between.
                const int steps = int(std::lround(wrap180(hdg[k] - hdg[j]) / kStepDeg));
                if (pivotBlocked(i, j, steps)) continue;
                const double fast = std::max(0.0, turn - freeTurn);
                const double c = dp[i - 1][j] +
                                 kSpinW * turn * (1.0 + kTightW * segTight) + kFastW * fast +
                                 trackPen;
                if (c < dp[i][k]) {
                    dp[i][k] = c;
                    prev[i][k] = j;
                }
            }
        }
    }
    // No heading schedule reaches the goal heading at all: some sample has no
    // reachable feasible heading, so this geometry is not drivable.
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

} // namespace pf
