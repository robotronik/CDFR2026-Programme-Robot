#include "actions/ElementalAction/GateDropAction.hpp"
#include "actions/ActuatorsControl.hpp"
#include "actions/Robot.hpp"
#include "defs/constante.h"
#include "defs/tableState.hpp"
#include "navigation/navigation.h"
#include "navigation/pathfind.h"
#include "utils/logger.hpp"
#include <cmath>

GateDropAction::GateDropAction(TableState* tableState, Robot* robot, Gate* gate)
    : tableState(tableState), robot(robot), gate(gate) {
    nom = "GateDrop";
    reset();
}

ReturnFSM GateDropAction::run() {
    if (state == GateDropState::Moving) {
        NavReturn res = robot->navigation().goTo(target, true);
        if (res == NavReturn::Error) {
            LOG_ERROR("GateDrop: navigation to the construction zone failed");
            reset();
            return ReturnFSM::Error;
        }
        if (res != NavReturn::Done) return ReturnFSM::Working;
        stop();
        state = GateDropState::Dropping;
    }

    switch (step) {
    case 0:
        if (!gate->rotate(1)) return ReturnFSM::Working;
        break;

    case 1:
        if (!gate->dropStone(0) || !gate->dropStone(1)) return ReturnFSM::Working;
        returnTarget = robot->drive.position;
        retreatTarget = returnTarget;
        retreatTarget.x -= 150 * std::cos(retreatTarget.a * DEG_TO_RAD);
        retreatTarget.y -= 150 * std::sin(retreatTarget.a * DEG_TO_RAD);
        break;

    case 2: {
        NavReturn res = robot->navigation().goTo(retreatTarget, false, true);
        if (res == NavReturn::Error) {
            LOG_ERROR("GateDrop: navigation to retreat target failed");
            reset();
            return ReturnFSM::Error;
        }
        if (res != NavReturn::Done) return ReturnFSM::Working;
        break;
    }

    case 3:
        if (!gate->rotate(2)) return ReturnFSM::Working;
        break;

    case 4:
        if (!gate->flipBlock(1)) return ReturnFSM::Working;
        break;

    case 5: {
        NavReturn res = robot->navigation().goTo(returnTarget, false, true);
        if (res == NavReturn::Error) {
            LOG_ERROR("GateDrop: navigation back to the gate failed");
            reset();
            return ReturnFSM::Error;
        }
        if (res != NavReturn::Done) return ReturnFSM::Working;
        break;
    }

    case 6:
        if (!gate->dropStone(2)) return ReturnFSM::Working;
        break;

    case 7:
        if (!gate->rotate(0)) return ReturnFSM::Working;
        break;
    }

    if (++step < STEP_COUNT) return ReturnFSM::Working;
    selected_zone->nb = 3;
    LOG_GREEN_INFO("GateDrop: gate built");
    reset();
    return ReturnFSM::Done;
}

bool GateDropAction::stop() {
    robot->drive.stopMotion();
    return true;
}

void GateDropAction::reset() {
    state = GateDropState::Moving;
    selected_zone = nullptr;
    target = {0, 0, 0};
    best_path_length = 0;
    step = 0;
    retreatTarget = {0, 0, 0};
    returnTarget = {0, 0, 0};
}

bool GateDropAction::available(float& reward) {
    if (!gate->hasAnyStone()) return false;
    if (!tableState->isGateNeeded()) return false;
    if (findBestConstructionZone()) {
        moveTargetToConstructionPosition();
        reward = static_cast<float>(static_cast<int>(ConstructionType::Gate)) / static_cast<float>(best_path_length);
        return true;
    }
    reward = 0.0f;
    return false;
}

bool GateDropAction::fullBlock() {
    return true;
}

bool GateDropAction::movementBlock() {
    return true;
}

bool GateDropAction::findBestConstructionZone() {
    if (!tableState->hasEmptyWall()) return false;
    if (!tableState->countMissingWalls()) return false;
    position_t robot_pos = robot->drive.getPosition();
    selected_zone = nullptr;

    best_path_length = INFINITY;
    position_t path[1024];
    const int side = robot->colorTeam == ColorTeam::Blue ? 1 : -1;
    for (int i = 0; i < WALL_ZONE_COUNT; i++) {
        wallZone_t* zone = &tableState->wallZone[i];
        if (zone->nb != 0 || zone->colorTeam != robot->colorTeam) continue;

        double zone_path_length;
        if (!pathfind(robot_pos, zone->pos, path, zone_path_length)) continue;

        if (selected_zone == nullptr || side * zone->pos.y > side * selected_zone->pos.y ||
            (zone->pos.y == selected_zone->pos.y && zone_path_length < best_path_length)) {
            selected_zone = zone;
            best_path_length = zone_path_length;
        }
    }
    if (selected_zone != nullptr) {
        target = selected_zone->pos;
    }
    return selected_zone != nullptr;
}

bool GateDropAction::moveTargetToConstructionPosition() {
    target.a = target.a - gate->getOffset().a;
    target.x = target.x - gate->getOffset().x * cos(target.a * DEG_TO_RAD) + gate->getOffset().y * sin(target.a * DEG_TO_RAD);
    target.y = target.y - gate->getOffset().x * sin(target.a * DEG_TO_RAD) - gate->getOffset().y * cos(target.a * DEG_TO_RAD);
    return true;
}
