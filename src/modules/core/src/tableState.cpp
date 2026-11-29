#include "TableState.hpp"
#include "Robot.hpp"
#include "defs/constante.h"

TableState::TableState(Robot& robot)
    : robot_(robot) {
    opponentPos.x = 3000;
    opponentPos.y = 0; // when the opponent is not detected we stay in slow mode near 0,0
    startTime = 0;
    reset();
}

TableState::~TableState() {}

void TableState::reset() {
    /* reset of specific The legend of Camelot */
    elements.clear();
    initQuarry();
    initConstructionZones();
}

// Function to check if a point (px, py) lies inside the rectangle
bool TableState::isPointInsideRectangle(float px, float py, float cx, float cy, float w, float h) const {
    float left = cx - w / 2, right = cx + w / 2;
    float bottom = cy - h / 2, top = cy + h / 2;
    return (px >= left && px <= right && py >= bottom && py <= top);
}

bool TableState::isRobotInArrivalArea(position_t position) const {
    // Returns true if the robot is in the arrival zone
    int robotSmallRadius = 100;
    int w = 450;
    int h = 600;
    int c_x = -550 - w / 2;
    int c_y = robot_.colorTeam == TeamColor::Blue ? (900 + h / 2) : (-900 - h / 2);
    return isPointInsideRectangle(position.x, position.y, c_x, c_y, w + 2 * robotSmallRadius, h + 2 * robotSmallRadius);
}

int TableState::getScore(const position_t& robotPos) const {
    int totalScore = 0;
    // TODO, should be "completely inside" and not just "in"
    if (isRobotInArrivalArea(robotPos))
        totalScore += 5;
    return totalScore;
}

void TableState::initConstructionZones() {
    for (int i = 0; i < WALL_ZONE_COUNT; i++) {
        wallZone[i].pos = WALL_POSITION[i];
        wallZone[i].stone_count = 0;
        wallZone[i].bestConstruction = ConstructionType::Unconstructed;
        wallZone[i].idx = i;
        wallZone[i].colorTeam = i < WALL_ZONE_COUNT / 2 ? TeamColor::Blue : TeamColor::Yellow;
    }
    for (int i = 0; i < TOWER_ZONE_COUNT; i++) {
        towerZone[i].pos = TOWER_POSITION[i];
        towerZone[i].stone_count = 0;
        towerZone[i].bestConstruction = ConstructionType::Unconstructed;
        towerZone[i].idx = i;
        towerZone[i].colorTeam = i < TOWER_ZONE_COUNT / 2 ? TeamColor::Blue : TeamColor::Yellow;
    }
}

bool TableState::hasEmptyConstructionZone() const {
    return hasEmptyWall() || hasEmptyTower();
}

bool TableState::hasEmptyTower() const {
    for (towerZone_t tower : towerZone) {
        if (tower.stone_count == 0 && tower.colorTeam == robot_.colorTeam) {
            return true;
        }
    }
    return false;
}

bool TableState::hasEmptyWall() const {
    for (wallZone_t wall : wallZone) {
        if (wall.stone_count == 0 && wall.colorTeam == robot_.colorTeam) {
            return true;
        }
    }
    return false;
}

int TableState::countMissingTowers() const {
    int count = 4;
    for (towerZone_t tower : towerZone) {
        if (tower.bestConstruction == ConstructionType::Tower && tower.colorTeam == robot_.colorTeam) {
            count--;
        }
    }
    return count;
}

int TableState::countMissingWalls() const {
    int count = 5;
    for (wallZone_t wall : wallZone) {
        if (wall.bestConstruction == ConstructionType::Wall && wall.colorTeam == robot_.colorTeam) {
            count--;
        }
    }
    return count;
}

bool TableState::isGateNeeded() const {
    for (wallZone_t wall : wallZone) {
        if (wall.bestConstruction == ConstructionType::Gate && wall.colorTeam == robot_.colorTeam) {
            return false;
        }
    }
    return true;
}

void TableState::initQuarry() {
    for (int i = 0; i < QUARRY_ZONE_COUNT; i++) {
        quarry[i].pos = QUARRY_POSITION[i];
        quarry[i].stone_count = 3;
        quarry[i].idx = i;
        quarry[i].trustFactor = 1.0f;
    }
}

bool TableState::hasQuarryAvailable(int idx) {
    return quarry[idx].stone_count > 0;
}

bool TableState::hasAvailableQuarry() {
    for (int i = 0; i < QUARRY_ZONE_COUNT; i++) {
        if (hasQuarryAvailable(i)) {
            return true;
        }
    }
    return false;
}
// Serialize tableState
void to_json(json& j, const TableState& ts) {
    j = json{
        {"opponentPos", ts.opponentPos},
        {"startTime", ts.startTime}};
}

void TableState::updateMapStatus(const MatTableData& data) {
    elements = data.elements;

    if (!data.opponentVisible) {
        return;
    }
    opponentPos.x = data.opponentX;
    opponentPos.y = data.opponentY;
    opponentPos.a = data.opponentA;
}