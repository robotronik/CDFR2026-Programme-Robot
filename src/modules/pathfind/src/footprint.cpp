// Chassis and carried-stone geometry for the pathfinder.

#include "navigation/PathfindEngine.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace pf {
namespace {

// Chassis: equilateral triangle
constexpr double CHASSIS_RADIUS_MM = 260;
// The real body is not a sharp triangle: its corners are trimmed by this much.
constexpr double CHASSIS_CORNER_CUT_MM = 65.0;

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

} // namespace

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

Polygon buildStonePolygon(int i) {
    const position_t& g = GRIPPER_POSITION[i];
    const double ar = g.a * PI / 180.0;
    const Vec normal{std::cos(ar), std::sin(ar)};
    const Vec tangent{-normal.y, normal.x};
    const Vec center{g.x + STONE_CENTER_OFFSET_MM * normal.x,
                    g.y + STONE_CENTER_OFFSET_MM * normal.y};
    const Vec hw = tangent * (STONE_LENGTH / 2.0);
    const Vec hd = normal * (STONE_WIDTH / 2.0);
    const Vec v[4] = {center - hw - hd, center + hw - hd, center + hw + hd, center - hw + hd};
    return Polygon::from_points(v, 4);
}

Footprint buildFootprint(const bool grippers[GRIPPER_COUNT]) {
    Footprint fp;
    const Polygon chassis = buildChassisPolygon();
    fp.parts.push_back(chassis);
    std::vector<Vec> pts;
    for (int i = 0; i < chassis.n; ++i) pts.push_back(chassis.pts[i]);
    for (int i = 0; i < GRIPPER_COUNT; ++i) {
        if (!grippers[i]) continue;
        const Polygon stone = buildStonePolygon(i);
        fp.parts.push_back(stone);
        for (int k = 0; k < stone.n; ++k) pts.push_back(stone.pts[k]);
    }
    fp.hull = Polygon::from_points(pts.data(), int(pts.size()));
    for (const Vec& p : pts) fp.radius = std::max(fp.radius, p.norm());

    // minRadius = tightest corridor: half the smallest width of the hull, i.e.
    // the smallest projected extent over all hull-edge normals. (Unused for now.)
    double min_width = HUGE_VAL;
    for (int i = 0; i < fp.hull.n; ++i) {
        const Vec e = fp.hull.pts[(i + 1) % fp.hull.n] - fp.hull.pts[i];
        const double len = e.norm();
        if (len < 1e-9) continue;
        const Vec n{-e.y / len, e.x / len};
        double lo = HUGE_VAL, hi = -HUGE_VAL;
        for (int k = 0; k < fp.hull.n; ++k) {
            const double d = fp.hull.pts[k].x * n.x + fp.hull.pts[k].y * n.y;
            lo = std::min(lo, d);
            hi = std::max(hi, d);
        }
        min_width = std::min(min_width, hi - lo);
    }
    fp.minRadius = (min_width < HUGE_VAL) ? 0.5 * min_width : 0.0;
    return fp;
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
        Polygon walls[4];
        planner::border_walls(in.table_half_x, in.table_half_y, walls);
        for (const Polygon& w : walls) out.push_back(w);
    }
    for (int i = 0; i < in.obstacle_count; ++i) {
        out.push_back(in.obstacles[i].poly);
    }
}

bool sameShape(const Polygon& a, const Polygon& b) {
    if (a.n != b.n || a.n <= 0) return false;
    return std::fabs(a.pts[0].x - b.pts[0].x) < 1e-6 && std::fabs(a.pts[0].y - b.pts[0].y) < 1e-6;
}

} // namespace pf
