#include "actions/ElementalAction/TowerDropAction.hpp"
#include "utils/logger.hpp"
#include "utils/utils.h"
#include <cmath>

TowerDropAction::TowerDropAction(TableState* tableState, Robot* robot)
    : tableState(tableState), robot(robot) {
    this->nom = "TowerDrop";
    reset();
}

ReturnFSM TowerDropAction::run() {
    switch (state) {
    case TowerDropState::Moving: {
        NavReturn nav_result = robot->navigation().goTo(target, true);
        if (nav_result == NavReturn::Done) {
            stop();
            if (!selected_face->releaseStone()) return ReturnFSM::Error; // In practice can't fail
            releaseStartTime = _millis();
            state = TowerDropState::Releasing;
        } else if (nav_result == NavReturn::Error) {
            LOG_ERROR("Tower drop error");
            reset();
            return ReturnFSM::Error;
        }
        break;
    }
    case TowerDropState::Releasing:
        // Wait for the release to complete
        if (_millis() - releaseStartTime >= RELEASE_WAIT_MS) {
            // we close the air circuit
            // In practice can't fail
            if (!selected_face->disableElectro()) return ReturnFSM::Error;
            successManagement();
            LOG_GREEN_INFO("Tower drop success");
            return ReturnFSM::Done;
        }
        break;
    }
    return ReturnFSM::Working;
}

bool TowerDropAction::successManagement() {
    selected_zone->nb = 3;
    reset();
    return true;
}

bool TowerDropAction::stop() {
    robot->drive.stopMotion();
    return true;
}

void TowerDropAction::reset() {
    state = TowerDropState::Moving;
    releaseStartTime = 0;
    target = {0, 0, 0};
    best_path_length = INFINITY;
    selected_face = &robot->gate1; // TODO implement a way to chose face
    selected_zone = nullptr;
}

bool TowerDropAction::available(float& reward) {
    if (!selected_face->hasAnyStone()) return false;
    if (findBestConstructionZone()) {
        moveTargetToConstructionPosition();
        reward = (float)static_cast<int>(ConstructionType::Tower) / best_path_length;
        return true;
    } else {
        reward = 0.0f;
        return false;
    }
}

bool TowerDropAction::fullBlock() {
    return true;
}

bool TowerDropAction::movementBlock() {
    return true;
}

bool TowerDropAction::findBestConstructionZone() {
    if (!tableState->hasEmptyTower()) return false;
    if (!tableState->countMissingTowers()) return false;
    position_t robot_pos = robot->drive.getPosition();
    selected_zone = nullptr;

    best_path_length = INFINITY;
    position_t path[1024];
    const int side = robot->colorTeam == ColorTeam::Blue ? 1 : -1;
    for (int i = 0; i < TOWER_ZONE_COUNT; i++) {
        towerZone_t* zone = &tableState->towerZone[i];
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

bool TowerDropAction::moveTargetToConstructionPosition() {
    // TODO change for proper offset depending on actuator
    // TODO 2 placement in area should be more dependent on strategy and not fix
    target.a = target.a - selected_face->getOffset().a;
    target.x = target.x - selected_face->getOffset().x * cos(target.a * DEG_TO_RAD) + selected_face->getOffset().y * sin(target.a * DEG_TO_RAD);
    target.y = target.y - selected_face->getOffset().x * sin(target.a * DEG_TO_RAD) - selected_face->getOffset().y * cos(target.a * DEG_TO_RAD);
    return true;
}
