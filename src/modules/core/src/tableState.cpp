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
    looseStones.clear();
    initQuarry();
    initConstructionZones();
}

void TableState::initConstructionZones() {
    for (int i = 0; i < WALL_ZONE_COUNT; i++) {
        wallZone[i].pos = WALL_POSITION[i];
        wallZone[i].stones.clear();
        wallZone[i].bestConstruction = ConstructionType::Unconstructed;
        wallZone[i].idx = i;
        wallZone[i].colorTeam = i < WALL_ZONE_COUNT / 2 ? TeamColor::Blue : TeamColor::Yellow;
    }
    for (int i = 0; i < TOWER_ZONE_COUNT; i++) {
        towerZone[i].pos = TOWER_POSITION[i];
        towerZone[i].stones.clear();
        towerZone[i].bestConstruction = ConstructionType::Unconstructed;
        towerZone[i].idx = i;
        towerZone[i].colorTeam = i < TOWER_ZONE_COUNT / 2 ? TeamColor::Blue : TeamColor::Yellow;
    }
}

bool TableState::hasEmptyConstructionZone() {
    return hasEmptyWall() || hasEmptyTower();
}

bool TableState::hasEmptyTower() {
    for (towerZone_t tower : towerZone) {
        if (tower.stones.empty() && tower.colorTeam == robot_.colorTeam) {
            return true;
        }
    }
    return false;
}

bool TableState::hasEmptyWall() {
    for (wallZone_t wall : wallZone) {
        if (wall.stones.empty() && wall.colorTeam == robot_.colorTeam) {
            return true;
        }
    }
    return false;
}

int TableState::countMissingTowers() {
    int count = 4;
    for (towerZone_t tower : towerZone) {
        if (tower.bestConstruction == ConstructionType::Tower && tower.colorTeam == robot_.colorTeam) {
            count--;
        }
    }
    return count;
}

int TableState::countMissingWalls() {
    int count = 5;
    for (wallZone_t wall : wallZone) {
        if (wall.bestConstruction == ConstructionType::Wall && wall.colorTeam == robot_.colorTeam) {
            count--;
        }
    }
    return count;
}

bool TableState::isGateNeeded() {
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
        quarry[i].stones.clear();
        for (int level = 0; level < 3; ++level) {
            StoneObject stone;
            stone.pos = QUARRY_POSITION[i];
            stone.heightLevel = level;
            quarry[i].stones.push_back(stone);
        }
        quarry[i].idx = i;
        quarry[i].trustFactor = 1.0f;
    }
}

bool TableState::hasQuarryAvailable(int idx) {
    return !quarry[idx].stones.empty();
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

// Quarry zones: fixed table position and whether the stone has been taken.
    json quarries = json::array();
    for (int i = 0; i < QUARRY_ZONE_COUNT; ++i) {
        const quarry_t& q = ts.quarry[i];
        quarries.push_back({{"x", q.pos.x},
                            {"y", q.pos.y},
                            {"a", q.pos.a},
                            {"nb", q.stones.size()},
                            {"taken", q.stones.empty()}});
    }
    j["quarry"] = quarries;

    json loose = json::array();
    for (const StoneObject& stone : ts.looseStones) {
        loose.push_back({{"x", stone.pos.x},
                         {"y", stone.pos.y},
                         {"a", stone.pos.a},
                         {"level", stone.heightLevel},
                         {"vertical", stone.vertical},
                         {"carrying", stone.carrying}});
    }
    j["looseStones"] = loose;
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

void TableState::setLidarOpponentAllowed(bool allowed) {
    lidarOpponentAllowed.store(allowed);
}

void TableState::updateOpponentFromLidar(position_t position) {
    if (!lidarOpponentAllowed.load()) return;
    opponentPos.x = position.x;
    opponentPos.y = position.y;
    opponentInAction(position);
}

void TableState::opponentInAction(position_t /*position*/) {}