// Heading assignment (the DP over arc-length sample x heading) and the
// clearance evaluation used to verify a plan.

#include "navigation/PathfindEngine.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace pf {
namespace {

double requiredNear(double d) {
    if (d >= APPROACH_RELAX_MM) return REQUIRED_CLEARANCE;
    const double t = std::max(0.0, d) / APPROACH_RELAX_MM;
    return CONTACT_CLEARANCE + (REQUIRED_CLEARANCE - CONTACT_CLEARANCE) * t;
}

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

double lerp_angle(double a, double b, double t) {
    double d = b - a;
    while (d > 180.0) d -= 360.0;
    while (d < -180.0) d += 360.0;
    return a + d * t;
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
                if (hasTargetStone && sameShape(ob, targetStone)) {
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

// Assign headings along a fixed geometry with a DP over (arc-length sample,
// heading). The objective is to minimise total spin (so stones stay in the
// grippers) while keeping every sampled footprint clear. Rotating is charged
// extra where the heading set is narrow (tight passages), so the robot turns
// where there is room and strafes through the gap at a fixed heading. The turn
// rate is capped (deg per mm), and capped tighter when carrying stones.
bool plan_headings(const std::vector<Vec>& poly, const Footprint& footprint,
                   const std::vector<Polygon>& raw, bool hasTargetStone,
                   const Polygon& targetStone, double start_heading, double goal_heading,
                   bool carrying, std::vector<Vec>& out_pts, std::vector<double>& out_headings) {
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
                if (hasTargetStone && sameShape(ob, targetStone)) {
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

} // namespace pf
