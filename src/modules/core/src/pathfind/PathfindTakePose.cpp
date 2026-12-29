// Gripper occupancy and take-pose computation.

#include "navigation/pathfind.hpp"

#include "ActuatorsControl.hpp" // gripperAvailable

#include <algorithm>
#include <cmath>
#include <vector>

void Pathfind::resetTakePoseRefusals() const {
    refusedOffTable_ = 0;
    refusedUnreachable_ = 0;
    refusedBlocked_ = 0;
}

void Pathfind::takePoseRefusals(int& offTable, int& unreachable, int& blocked) const {
    offTable = refusedOffTable_;
    unreachable = refusedUnreachable_;
    blocked = refusedBlocked_;
}

bool Pathfind::takePose(int face, position_t stone, int side, position_t& out, position_t* grabPose,
                        bool check_available) {
    if (check_available && !gripperAvailable(face, grippers_.data())) return false;

    const position_t& g = GRIPPER_POSITION[face];
    // Heading that rotates the face normal onto the stone's own axis, turned
    // around for side 1 so the same face grips the stone's opposite face.
    const double theta = stone.a + (side ? 180.0 : 0.0) - g.a;
    const double tr = theta * pf::PI / 180.0;
    const double c = std::cos(tr), s = std::sin(tr);

    const double ar = g.a * pf::PI / 180.0;
    const pf::Vec normal{std::cos(ar), std::sin(ar)};
    const pf::Vec centre{g.x + STONE_CENTER_OFFSET_MM * normal.x,
                         g.y + STONE_CENTER_OFFSET_MM * normal.y};

    const pf::Vec grab{stone.x - (c * centre.x - s * centre.y),
                       stone.y - (s * centre.x + c * centre.y)};

    // The standoff runs along the quarry's own axis, so the last approach is
    // straight along the robot's heading instead of diagonally out of `grab`.
    // Side 0 grips the stone's -a face and side 1 its opposite one.
    const double backRad = (stone.a + (side ? 0.0 : 180.0)) * pf::PI / 180.0;
    const pf::Vec back{std::cos(backRad), std::sin(backRad)}; // stone -> robot

    constexpr double kTakeStandoff = 70.0;

    // Only the quarries in the middle of the table have two usable approach
    // sides; for one against a wall the outward pose is off the table. The pose
    // only ever moves further along `back` from here and the table is convex, so
    // a ray that already leaves the table never comes back: reject it before
    // doing any of the footprint work.
    // The border walls sit outside +/-table_half_x/y, so the field edge is the
    // table edge: a pose must only stay within +/-table_half_x/y.
    constexpr double kEdgeMargin = 0.0;
    const pf::Vec closest = grab + back * kTakeStandoff;
    if (std::fabs(closest.x) > input_.table_half_x - kEdgeMargin ||
        std::fabs(closest.y) > input_.table_half_y - kEdgeMargin) {
        ++refusedOffTable_;
        return false;
    }

    // The gripper only reaches the stone at the nominal standoff, so work out how
    // far back the footprint has to stay to clear the stone and refuse the pose
    // when that is further than the gripper can reach. Standing further away and
    // taking the stone anyway would be a lie: another stone is in the way.
    const pf::Polygon stonePoly =
        pf::Polygon::rectangle(stone.x, stone.y, STONE_WIDTH, STONE_LENGTH, stone.a);
    // The parts, not their hull, decide how close the robot can stand: a stone on
    // each front gripper leaves a real notch in front, and a quarry in that notch
    // is reachable. Carried stones only have to avoid overlapping the target - two
    // rigid stones side by side is a legal pose - so this is a contact test, not
    // the driving clearance used along the path.
    constexpr double kTakeClearance = 0.0; // the grabbed stone may be touched
    std::vector<pf::Polygon> rotatedParts;
    rotatedParts.reserve(footprint_.parts.size());
    for (const pf::Polygon& part : footprint_.parts)
        rotatedParts.push_back(planner::rotate_polygon(part, theta));
    auto placeParts = [&](const pf::Vec& p) {
        std::vector<pf::Polygon> placedParts = rotatedParts;
        for (pf::Polygon& placed : placedParts) {
            for (int k = 0; k < placed.n; ++k) placed.pts[k] = placed.pts[k] + p;
            placed.finalize();
        }
        return placedParts;
    };
    auto minPartGap = [](const std::vector<pf::Polygon>& parts, const pf::Polygon& obstacle) {
        double gap = planner::kInf;
        for (const pf::Polygon& part : parts)
            gap = std::min(gap, planner::sat_gap(part, obstacle));
        return gap;
    };
    double standoff = kTakeStandoff;
    for (int attempt = 0; attempt < 4; ++attempt) {
        const pf::Vec p = grab + back * standoff;
        const double gap = minPartGap(placeParts(p), stonePoly);
        if (gap >= kTakeClearance) break;
        standoff += kTakeClearance - gap;
    }
    constexpr double kTakeTolerance = 5.0;
    if (standoff > kTakeStandoff + kTakeTolerance) {
        ++refusedUnreachable_;
        return false;
    }

    // The pose also has to fit next to everything else: a neighbouring stone in the
    // same cluster can sit where the body would go, and the planner can never
    // reach a goal like that.
    {
        const std::vector<pf::Polygon> placedParts = placeParts(grab + back * kTakeStandoff);
        for (int j = 0; j < input_.obstacle_count; ++j) {
            const pf::Polygon& ob = input_.obstacles[j].poly;
            if (pf::sameShape(ob, stonePoly)) continue; // the target, handled above
            // The planner's driving shape keeps ROBOT_CLEARANCE from every
            // obstacle other than the stone being taken; a goal closer than
            // that is rejected as inside an obstacle.
            if (minPartGap(placedParts, ob) < pf::ROBOT_CLEARANCE) {
                ++refusedBlocked_;
                return false;
            }
        }
    }

    const pf::Vec approach = grab + back * kTakeStandoff;
    out.x = approach.x;
    out.y = approach.y;
    out.a = pf::wrap180(theta);
    if (grabPose != nullptr) {
        grabPose->x = grab.x;
        grabPose->y = grab.y;
        grabPose->a = out.a;
    }
    return true;
}
