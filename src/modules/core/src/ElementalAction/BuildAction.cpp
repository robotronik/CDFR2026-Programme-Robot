#include "actions/ElementalAction/BuildAction.hpp"

#include "ActuatorsControl.hpp"
#include "Robot.hpp"
#include "TableState.hpp"
#include "defs/constante.h"
#include "defs/structs.hpp"
#include "navigation/navigation.hpp"
#include "navigation/pathfind.hpp"
#include "utils/logger.hpp"
#include "utils/utils.h"
#include <math.h>

BuildAction::BuildAction(Robot& robot, ConstructionType type, ActuatorFace* face)
    : robot(robot), type(type), face(face) {
    switch (type) {
    case ConstructionType::Wall:
        name = "BuildWall";
        break;
    case ConstructionType::Tower:
        name = "BuildTower";
        break;
    case ConstructionType::Gate:
        name = "BuildGate";
        gate = static_cast<Gate*>(face);
        break;
    default:
        name = "Build";
        break;
    }
    reset();
}

ReturnFSM BuildAction::run() {
    switch (state) {
    case State::Moving: {
        NavReturn nav = robot.navigation.goTo(target, true);
        if (nav == NavReturn::Error) {
            LOG_ERROR("Build: navigation to the construction zone failed");
            reset();
            return ReturnFSM::Error;
        }
        if (nav != NavReturn::Done) return ReturnFSM::Working;
        stop();
        state = State::Building;
        return ReturnFSM::Working;
    }
    case State::Building:
        switch (type) {
        case ConstructionType::Wall:
            return runWall();
        case ConstructionType::Tower:
            return runTower();
        case ConstructionType::Gate:
            return runGate();
        default:
            return ReturnFSM::Error;
        }
    }
    return ReturnFSM::Error;
}

bool BuildAction::stop() {
    robot.drive.stopMotion();
    return true;
}

void BuildAction::reset() {
    state = State::Moving;
    selectedZone = -1;
    target = {0, 0, 0};
    bestPathLength = 0;
    step = 0;
}

bool BuildAction::available(float& reward) {
    if (face == nullptr || !face->hasAnyStone()) return false;
    if (!constructionNeeded()) return false;
    if (!findBestConstructionZone()) {
        reward = 0.0f;
        return false;
    }
    moveTargetToConstructionPosition();
    reward = static_cast<float>(static_cast<int>(type)) / static_cast<float>(bestPathLength);
    return true;
}

bool BuildAction::fullBlock() {
    return true;
}

bool BuildAction::movementBlock() {
    return true;
}

bool BuildAction::constructionNeeded() {
    switch (type) {
    case ConstructionType::Wall:
        return robot.table.hasEmptyWall() && robot.table.countMissingWalls();
    case ConstructionType::Tower:
        return robot.table.hasEmptyTower() && robot.table.countMissingTowers();
    case ConstructionType::Gate:
        return robot.table.isGateNeeded() && robot.table.hasEmptyWall() && robot.table.countMissingWalls();
    default:
        return false;
    }
}

bool BuildAction::findBestConstructionZone() {
    const position_t robotPos = robot.drive.getPosition();
    const int side = robot.colorTeam == TeamColor::Blue ? 1 : -1;
    position_t path[1024];
    selectedZone = -1;
    bestPathLength = INFINITY;

    if (type == ConstructionType::Tower) {
        for (int i = 0; i < TOWER_ZONE_COUNT; i++) {
            towerZone_t* zone = &robot.table.towerZone[i];
            if (zone->stone_count != 0 || zone->colorTeam != robot.colorTeam) continue;

            double zonePathLength;
            if (!pathfind(robotPos, zone->pos, path, zonePathLength)) continue;

            const towerZone_t* best = selectedZone < 0 ? nullptr : &robot.table.towerZone[selectedZone];
            if (best == nullptr || side * zone->pos.y > side * best->pos.y ||
                (zone->pos.y == best->pos.y && zonePathLength < bestPathLength)) {
                selectedZone = i;
                bestPathLength = zonePathLength;
            }
        }
        if (selectedZone >= 0) target = robot.table.towerZone[selectedZone].pos;
    } else {
        for (int i = 0; i < WALL_ZONE_COUNT; i++) {
            wallZone_t* zone = &robot.table.wallZone[i];
            if (zone->stone_count != 0 || zone->colorTeam != robot.colorTeam) continue;

            double zonePathLength;
            if (!pathfind(robotPos, zone->pos, path, zonePathLength)) continue;

            const wallZone_t* best = selectedZone < 0 ? nullptr : &robot.table.wallZone[selectedZone];
            if (best == nullptr || side * zone->pos.y > side * best->pos.y ||
                (zone->pos.y == best->pos.y && zonePathLength < bestPathLength)) {
                selectedZone = i;
                bestPathLength = zonePathLength;
            }
        }
        if (selectedZone >= 0) target = robot.table.wallZone[selectedZone].pos;
    }
    return selectedZone >= 0;
}

void BuildAction::completeZone() {
    if (selectedZone < 0) return;
    if (type == ConstructionType::Tower){
        robot.table.towerZone[selectedZone].stone_count = 1;
        robot.table.towerZone[selectedZone].bestConstruction = ConstructionType::Tower;
    }
    else{
        robot.table.wallZone[selectedZone].stone_count = 3;
        robot.table.wallZone[selectedZone].bestConstruction = type;
    }
}

bool BuildAction::moveTargetToConstructionPosition() {
    // TODO change for proper offset depending on actuator
    // TODO 2 placement in area should be more dependent on strategy and not fix
    target.a = target.a - face->offset.a;
    target.x = target.x - face->offset.x * cos(target.a * DEG_TO_RAD) + face->offset.y * sin(target.a * DEG_TO_RAD);
    target.y = target.y - face->offset.x * sin(target.a * DEG_TO_RAD) - face->offset.y * cos(target.a * DEG_TO_RAD);
    return true;
}

// Wall FSM: release the carried stones, let the air circuit settle, done.
ReturnFSM BuildAction::runWall() {
    if (face->dropAllStonesAndWait()) {
        completeZone();
        LOG_GREEN_INFO("Build: wall dropped");
        reset();
        return ReturnFSM::Done;
    }
    return ReturnFSM::Working;
}

// Tower FSM: raise the tower arm, drop the stones, let the air circuit settle.
// rotate() advances one servo step per call, so it is polled until the arm
// reports that it has reached the tower position.
ReturnFSM BuildAction::runTower() {
    switch (step) {
    case 0:
        if (face->rotate(1))
            step++;
        break;

    case 1:
        if (face->dropAllStonesAndWait()) {
            completeZone();
            LOG_GREEN_INFO("Build: tower dropped");
            reset();
            return ReturnFSM::Done;
        }
        break;

    default:
        LOG_ERROR("Build tower: invalid step ", step);
        reset();
        return ReturnFSM::Error;
    }
    return ReturnFSM::Working;
}

// Gate FSM: raise the gate arm, drop the stones, let the air circuit settle.
// rotate() advances one servo step per call, so it is polled until the arm
// reports that it has reached the gate position.
ReturnFSM BuildAction::runGate() {
    switch (step) {
    case 0:
        if (gate->rotate(1)) 
            step++;
        break;

    case 1:
        if (gate->dropAllStonesAndWait()) {
            completeZone();
            LOG_GREEN_INFO("Build gate: gate built");
            reset();
            return ReturnFSM::Done;
        }
        break;

    default:
        LOG_ERROR("Build gate: invalid step ", step);
        reset();
        return ReturnFSM::Error;
    }
    return ReturnFSM::Working;
}
