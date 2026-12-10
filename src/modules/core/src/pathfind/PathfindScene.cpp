// Builds the table obstacles and the JSON view from the robot's table state.

#include "navigation/pathfind.hpp"

#include <vector>

#include "Robot.hpp"
#include "utils/logger.hpp"

namespace {

constexpr double OPPONENT_SIZE = 400.0;
constexpr double CORNER_SIZE_X = 300.0;
constexpr double CORNER_SIZE_Y = 200.0;
// OPPONENT_POS_UNKNOWN is (3000, 0): x >= 2000 means "no opponent".
constexpr double OPPONENT_UNKNOWN_X = 2000.0;

pf::Polygon buildOpponentPolygon(pf::Vec center) {
    constexpr double kHalf = OPPONENT_SIZE / 2.0;
    constexpr double kCut = kHalf * 0.41421356237309503; // kHalf * tan(22.5 deg)
    const pf::Vec octagon[] = {
        {kHalf, kCut},   {kCut, kHalf},   {-kCut, kHalf},   {-kHalf, kCut},
        {-kHalf, -kCut}, {-kCut, -kHalf}, {kCut, -kHalf},   {kHalf, -kCut},
    };
    pf::Vec moved[8];
    for (int i = 0; i < 8; i++) moved[i] = center + octagon[i];
    return pf::Polygon::from_points(moved, 8);
}

json polygonToJson(const pf::Polygon& poly) {
    json points = json::array();
    for (int i = 0; i < poly.n; i++)
        points.push_back({{"x", poly.pts[i].x}, {"y", poly.pts[i].y}});
    return points;
}

} // namespace

Pathfind::Pathfind(Robot& robot) : robot_(robot) {}

void Pathfind::updateWorld() {
    // Order matches GRIPPER_POSITION: wall1-4 then gate1-2.
    grippers_ = {robot_.wall1.hasAnyStone(), robot_.wall2.hasAnyStone(),
                 robot_.wall3.hasAnyStone(), robot_.wall4.hasAnyStone(),
                 robot_.gate1.hasAnyStone(), robot_.gate2.hasAnyStone()};
    // A back gripper only holds a stone when the gate on the same side does:
    // wall3 (2) needs gate2 (5), wall4 (3) needs gate1 (4).
    if (grippers_[2] && !grippers_[5]) grippers_[2] = false;
    if (grippers_[3] && !grippers_[4]) grippers_[3] = false;

    rebuildObstacles();
    pf::collectRawObstacles(input_, raw_);
    footprint_ = pf::buildFootprint(grippers_.data());
    carrying_ = anyGripper();
}

bool Pathfind::anyGripper() const {
    for (bool g : grippers_)
        if (g) return true;
    return false;
}

// `xExtent` and `yExtent` are full side lengths, before rotation.
void Pathfind::addObstacle(position_t center, double xExtent, double yExtent, double angleDeg,
                           ObstacleType type) {
    if (input_.obstacle_count >= planner::kMaxShapes - 1) {
        LOG_WARNING("Pathfinding: too many obstacles");
        return;
    }
    const int idx = input_.obstacle_count++;
    planner::ObstacleInput& slot = input_.obstacles[idx];
    slot.kind = planner::ObstacleKind::Poly;
    slot.poly = pf::Polygon::rectangle(center.x, center.y, xExtent, yExtent, angleDeg);
    obstacleType_[idx] = type;
}

void Pathfind::addCornerZones() {
    const double halfX = input_.table_half_x;
    const double halfY = input_.table_half_y;
    const struct {
            double x, y;
    } corners[4] = {{-1.0, -1.0}, {-1.0, 1.0}, {1.0, -1.0}, {1.0, 1.0}};
    for (const auto& c : corners) {
        position_t zone;
        zone.x = c.x * (halfX - CORNER_SIZE_X / 2.0);
        zone.y = c.y * (halfY - CORNER_SIZE_Y / 2.0);
        zone.a = 0.0;
        addObstacle(zone, CORNER_SIZE_X, CORNER_SIZE_Y, 0.0, ObstacleType::Corner);
    }
}

void Pathfind::rebuildObstacles() {
    input_ = planner::PlanInput{};
    input_.contact_obstacle = -1;
    input_.robot = pf::buildChassisPolygon();
    input_.use_border = true;
    input_.table_half_x = 1000.0;
    input_.table_half_y = 1500.0;
    input_.margin = 0.0;

    for (int i = 0; i < QUARRY_ZONE_COUNT; ++i) {
        const quarry_t& quarry = robot_.table.quarry[i];
        if (quarry.stone_count <= 0) continue;
        addObstacle(quarry.pos, STONE_WIDTH, STONE_LENGTH, quarry.pos.a,
                    ObstacleType::Stone);
    }

    // Loose stones lying on the table (a 110 mm cube, not the quarry stack).
    for (int i = 0; i < robot_.table.looseStoneCount; ++i) {
        const quarry_t& stone = robot_.table.looseStones[i];
        if (stone.stone_count <= 0) continue;
        addObstacle(stone.pos, STONE_WIDTH, STONE_WIDTH, stone.pos.a, ObstacleType::Stone);
    }

    for (int i = 0; i < WALL_ZONE_COUNT; ++i) {
        const wallZone_t& zone = robot_.table.wallZone[i];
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
        addObstacle(zone.pos, STONE_WIDTH, STONE_LENGTH, zone.pos.a, type);
    }

    addCornerZones();

    const position_t& opp = robot_.table.opponentPos;
    if (opp.x < OPPONENT_UNKNOWN_X && input_.obstacle_count < planner::kMaxShapes) {
        const int idx = input_.obstacle_count++;
        planner::ObstacleInput& slot = input_.obstacles[idx];
        slot.kind = planner::ObstacleKind::Poly;
        slot.poly = buildOpponentPolygon(pf::Vec{opp.x, opp.y});
        slot.center = pf::Vec{opp.x, opp.y};
        obstacleType_[idx] = ObstacleType::Opponent;
    }
}

void to_json(json& out, const Pathfind& pathfind) {
    out = json::object();

    json obstacles = json::array();
    for (int i = 0; i < pathfind.input_.obstacle_count; i++) {
        const char* kind = "stone";
        switch (pathfind.obstacleType_[i]) {
            case ObstacleType::Opponent: kind = "opponent"; break;
            case ObstacleType::Wall: kind = "wall"; break;
            case ObstacleType::Gate: kind = "gate"; break;
            case ObstacleType::Tower: kind = "tower"; break;
            case ObstacleType::Corner: kind = "corner"; break;
            default: break;
        }
        obstacles.push_back(
            {{"kind", kind}, {"corners", polygonToJson(pathfind.input_.obstacles[i].poly)}});
    }
    out["obstacles"] = obstacles;

    // Unrotated: the frontend places it at `pos` and applies the heading itself.
    out["robot"] = polygonToJson(pf::buildChassisPolygon());

    json stones = json::array();
    for (int i = 0; i < GRIPPER_COUNT; ++i) {
        if (pathfind.grippers_[i]) stones.push_back(polygonToJson(pf::buildStonePolygon(i)));
    }
    out["stones"] = stones;

    json grippers = json::array();
    for (int i = 0; i < GRIPPER_COUNT; ++i) {
        grippers.push_back({{"x", GRIPPER_POSITION[i].x},
                            {"y", GRIPPER_POSITION[i].y},
                            {"a", GRIPPER_POSITION[i].a},
                            {"active", pathfind.grippers_[i]}});
    }
    out["grippers"] = grippers;

    json path = json::array();
    for (int i = 0; i < pathfind.last_.point_count; i++) {
        path.push_back({{"x", pathfind.last_.points[i].x},
                        {"y", pathfind.last_.points[i].y},
                        {"a", pathfind.lastHeadings_[i]}});
    }
    out["path"] = path;
    out["found"] = pathfind.last_.found;
    out["length_mm"] = pathfind.last_.found ? pathfind.last_.length : 0.0;
}
