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
            // Path to the chosen zone became impossible: look for another one.
            if (!findBestConstructionZone()) {
                LOG_ERROR("Build: no reachable construction zone left");
                reset();
                return ReturnFSM::Error;
            }
            LOG_WARNING("Build: path to zone impossible, retargeting");
            return ReturnFSM::Working;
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
    case State::Backoff: {
        // Step back from the construction, straight, so the next action does
        // not start clipped into it.
        NavReturn nav = robot.navigation.goTo(backoffTarget, false, true, false);
        if (nav == NavReturn::Error || nav == NavReturn::Done) {
            reset();
            return ReturnFSM::Done;
        }
        return ReturnFSM::Working;
    }
    }
    return ReturnFSM::Error;
}

void BuildAction::beginBackoff() {
    const position_t p = robot.drive.position;
    // Back off opposite to where the gripper face points (robot heading plus
    // the face's mounting angle), not just along the robot heading.
    const double faceDeg = face != nullptr ? p.a + face->offset.a : p.a;
    const double rad = faceDeg * DEG_TO_RAD;
    backoffTarget = p;
    backoffTarget.x -= BACKOFF_DISTANCE_MM * cos(rad);
    backoffTarget.y -= BACKOFF_DISTANCE_MM * sin(rad);
    reset();
    state = State::Backoff;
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
    // findBestConstructionZone() already set `target` to the offset pose it
    // planned to, so the path, reward and drive target all agree.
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
    // Plan to the pose the robot will actually drive to (the construction
    // seated on the zone), not the raw zone centre, so the chosen length, the
    // displayed path and the drive target are all the same pose.
    position_t bestTarget{0, 0, 0};

    if (type == ConstructionType::Tower) {
        for (int i = 0; i < TOWER_ZONE_COUNT; i++) {
            towerZone_t* zone = &robot.table.towerZone[i];
            if (zone->stone_count != 0 || zone->colorTeam != robot.colorTeam) continue;

            const position_t candidate = constructionTarget(zone->pos);
            double zonePathLength;
            if (!robot.pathfind.plan(robotPos, candidate, path, zonePathLength)) continue;

            const towerZone_t* best = selectedZone < 0 ? nullptr : &robot.table.towerZone[selectedZone];
            if (best == nullptr || side * zone->pos.y > side * best->pos.y ||
                (zone->pos.y == best->pos.y && zonePathLength < bestPathLength)) {
                selectedZone = i;
                bestPathLength = zonePathLength;
                bestTarget = candidate;
            }
        }
    } else {
        for (int i = 0; i < WALL_ZONE_COUNT; i++) {
            wallZone_t* zone = &robot.table.wallZone[i];
            if (zone->stone_count != 0 || zone->colorTeam != robot.colorTeam) continue;

            const position_t candidate = constructionTarget(zone->pos);
            double zonePathLength;
            if (!robot.pathfind.plan(robotPos, candidate, path, zonePathLength)) continue;

            const wallZone_t* best = selectedZone < 0 ? nullptr : &robot.table.wallZone[selectedZone];
            if (best == nullptr || side * zone->pos.y > side * best->pos.y ||
                (zone->pos.y == best->pos.y && zonePathLength < bestPathLength)) {
                selectedZone = i;
                bestPathLength = zonePathLength;
                bestTarget = candidate;
            }
        }
    }
    if (selectedZone >= 0) target = bestTarget;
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

position_t BuildAction::constructionTarget(const position_t& zone) const {
    // `zone` is the zone pose: (x, y) is the centre of the construction and
    // `a` its outward normal. Put the robot so the gripper face points along
    // that normal (robot heading = zone normal - face heading), then subtract
    // the face offset expressed in the robot frame to place the face itself.
    // Finally pull back along the outward normal by the carried stone's reach,
    // so the stone block (which sticks out beyond the face) is centred on the
    // zone instead of overshooting it.
    // TODO placement in the area should depend on the strategy, not be fixed here.
    if (face == nullptr) return zone;

    const double zoneA = zone.a;
    const double robotA = zoneA - face->offset.a;
    const double rad = robotA * DEG_TO_RAD;
    const double c = cos(rad);
    const double s = sin(rad);
    const double normalRad = zoneA * DEG_TO_RAD;
    const double reach = STONE_CENTER_OFFSET_MM;

    position_t out;
    out.a = robotA;
    out.x = zone.x - (face->offset.x * c - face->offset.y * s) - reach * cos(normalRad);
    out.y = zone.y - (face->offset.x * s + face->offset.y * c) - reach * sin(normalRad);
    return out;
}

// Wall FSM: release the carried stones, let the air circuit settle, done.
ReturnFSM BuildAction::runWall() {
    if (face->dropAllStonesAndWait()) {
        completeZone();
        LOG_GREEN_INFO("Build: wall dropped");
        beginBackoff();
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
            beginBackoff();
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
            beginBackoff();
        }
        break;

    default:
        LOG_ERROR("Build gate: invalid step ", step);
        reset();
        return ReturnFSM::Error;
    }
    return ReturnFSM::Working;
}
