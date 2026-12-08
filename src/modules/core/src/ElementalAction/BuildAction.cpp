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
#include <cmath>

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
    releaseStartTime = 0;
    releaseStarted = false;
    step = 0;
    gateStepStartTime = 0;
    gateTarget = {0, 0, 0};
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
    if (!releaseStarted) {
        if (!face->releaseStone(0)) return ReturnFSM::Error; // In practice can't fail
        releaseStartTime = _millis();
        releaseStarted = true;
        return ReturnFSM::Working;
    }
    if (_millis() - releaseStartTime < RELEASE_WAIT_MS) return ReturnFSM::Working;
    // we close the air circuit (in practice can't fail)
    if (!face->disableElectro(-1)) return ReturnFSM::Error;
    completeZone();
    LOG_GREEN_INFO("Build: wall dropped");
    reset();
    return ReturnFSM::Done;
}

// Tower FSM.
// TODO: the tower has its own placement sequence (different from a plain wall
// drop); implement it here. For now it reuses the wall drop behaviour.
ReturnFSM BuildAction::runTower() {
    if (!releaseStarted) {
        if (!face->releaseStone(0)) return ReturnFSM::Error; // In practice can't fail
        releaseStartTime = _millis();
        releaseStarted = true;
        return ReturnFSM::Working;
    }
    if (_millis() - releaseStartTime < RELEASE_WAIT_MS) return ReturnFSM::Working;
    // we close the air circuit (in practice can't fail)
    if (!face->disableElectro(-1)) return ReturnFSM::Error;
    completeZone();
    LOG_GREEN_INFO("Build: tower dropped");
    reset();
    return ReturnFSM::Done;
}

// Gate FSM: move left, drop two stones, move right, then place the final stone.
ReturnFSM BuildAction::runGate() {
    unsigned long delayAfterPreviousStep = 0;
    switch (step) {
    case 1: delayAfterPreviousStep = 1000; break;
    case 2: delayAfterPreviousStep = 1000; break;
    case 3: delayAfterPreviousStep = 1000; break;
    case 4: delayAfterPreviousStep = 1000; break;
    case 5: delayAfterPreviousStep = 1000; break;
    default: break;
    }
    if (step > 0 && _millis() - gateStepStartTime < delayAfterPreviousStep)
        return ReturnFSM::Working;

    switch (step) {
    case 0: {
        const bool rotationDone = gate->rotate(1);
        const bool armDone = gate->MinPositionArmTower(0);
        if (!rotationDone || !armDone) return ReturnFSM::Working;

        const double faceAngle = (robot.drive.position.a + gate->offset.a) * DEG_TO_RAD;
        gateTarget = robot.drive.position;
        gateTarget.x -= 100 * std::sin(faceAngle);
        gateTarget.y += 100 * std::cos(faceAngle);
        ++step;
        gateStepStartTime = _millis();
        return ReturnFSM::Working;
    }

    case 1: {
        NavReturn res = robot.navigation.goTo(gateTarget, false, true);
        if (res == NavReturn::Error) {
            LOG_ERROR("Build gate: navigation to the left of the face failed");
            reset();
            return ReturnFSM::Error;
        }
        if (res != NavReturn::Done) return ReturnFSM::Working;
        ++step;
        gateStepStartTime = _millis();
        return ReturnFSM::Working;
    }

    case 2: {
        const bool firstStoneDropped = gate->dropStone(0);
        const bool secondStoneDropped = gate->dropStone(1);
        if (!firstStoneDropped || !secondStoneDropped) return ReturnFSM::Working;

        const double faceAngle = (robot.drive.position.a + gate->offset.a) * DEG_TO_RAD;
        gateTarget = robot.drive.position;
        gateTarget.x += 100 * std::sin(faceAngle);
        gateTarget.y -= 100 * std::cos(faceAngle);
        ++step;
        gateStepStartTime = _millis();
        return ReturnFSM::Working;
    }

    case 3: {
        NavReturn res = robot.navigation.goTo(gateTarget, false, true);
        if (res == NavReturn::Error) {
            LOG_ERROR("Build gate: navigation to the right of the face failed");
            reset();
            return ReturnFSM::Error;
        }
        if (res != NavReturn::Done) return ReturnFSM::Working;
        ++step;
        gateStepStartTime = _millis();
        return ReturnFSM::Working;
    }

    case 4: {
        const bool rotationDone = gate->rotate(2);
        const bool blockDone = gate->flipBlock(1);
        if (!rotationDone || !blockDone) return ReturnFSM::Working;
        ++step;
        gateStepStartTime = _millis();
        return ReturnFSM::Working;
    }

    case 5: {
        if (!gate->dropStone(2)) return ReturnFSM::Working;
        completeZone();
        LOG_GREEN_INFO("Build gate: gate built");
        reset();
        return ReturnFSM::Done;
    }

    default:
        LOG_ERROR("Build gate: invalid step ", step);
        reset();
        return ReturnFSM::Error;
    }
}
