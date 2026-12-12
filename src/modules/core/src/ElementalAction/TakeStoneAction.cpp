#include "actions/ElementalAction/TakeStoneAction.hpp"
#include "defs/constante.h"
#include "defs/structs.hpp"
#include "TableState.hpp"
#include "Robot.hpp"
#include "drive_interface.h"
#include "navigation/driveControl.hpp" // for position_t
#include "navigation/navigation.hpp" // for nav_return_t & position_t
#include "navigation/pathfind.hpp"
#include "utils/logger.hpp"

TakeStoneAction::TakeStoneAction(Robot& robot)
    : robot(robot) {
    name = "TakeStone";
    reset();
}

float TakeStoneAction::getBestQuarry(const position_t& from) {
    if (!robot.table.hasAvailableQuarry()) {
        return -1;
    }

    quarry_t* best = nullptr;
    position_t bestTarget{0, 0, 0};
    int bestApproach = 0;
    int bestStones = -1;
    double minDistance = INFINITY;
    double minCost = INFINITY;

    position_t path[1024]; // Assuming a maximum path length
    for (int i = 0; i < QUARRY_ZONE_COUNT; i++) {
        quarry_t* candidate = &robot.table.quarry[i];
        if (!candidate->stone_count) {
            continue;
        }

        position_t targets[2];
        const int targetCount = bestPositionToTake(candidate->pos, targets);
        for (int j = 0; j < targetCount; j++) {
            double distance;
            if (!pathfind(from, targets[j], path, distance)) {
                continue;
            }
            position_t stone = candidate->pos;
            if (j == 1) stone.a -= 180;
            if (distance < minCost && candidate->stone_count >= bestStones) {
                minCost = distance;
                minDistance = distance;
                best = candidate;
                bestTarget = targets[j];
                bestApproach = j;
                bestStones = candidate->stone_count;
            }
        }
    }

    if (best != nullptr) {
        quarry = best;
        target = bestTarget;
        position_t stone = best->pos;
        if (bestApproach == 1) stone.a -= 180;
        diffPos = robotPosSuctionCupOffset(robotTakeOffset(stone, from)); // This is allowed
        return (float)minDistance;
    }
    return -1;
}

// TODO add the 5.5 cm offset of the stone

position_t TakeStoneAction::robotTakeOffset(const position_t stone, const position_t& from) const {
    const int offsetStone = -150; // offset to tune
    position_t stonePos;
    double angle;
    if (stone.y == 0) {
        angle = (stone.a + 180) * DEG_TO_RAD;
    } else {
        angle = stone.a * DEG_TO_RAD;
    }
    stonePos.a = stone.a;
    stonePos.x = stone.x - offsetStone * cos(angle);
    stonePos.y = stone.y + offsetStone * sin(angle);
    return stonePos;
}
position_t TakeStoneAction::robotPosSuctionCupOffset(const position_t& stone) const {
    const position_t offsetface = selected_face->offset;
    position_t face;
    face.a = stone.a - offsetface.a;
    const double angle = face.a * DEG_TO_RAD;
    face.x = stone.x - offsetface.x * cos(angle) + offsetface.y * sin(angle);
    face.y = stone.y - offsetface.x * sin(angle) - offsetface.y * cos(angle);
    return face;
}

ActuatorFace* TakeStoneAction::getBestPossibleFace() {

    return nullptr;
}

int TakeStoneAction::bestPositionToTake(const position_t& stone, position_t targets[2]) const {
    const position_t face = robotPosSuctionCupOffset(stone);

    targets[0] = face;
    if (stone.x == 950) {
        targets[0].x -= OFFSET_TARGET.x;
        return 1;
    }
    if (stone.x == -950) {
        targets[0].x += OFFSET_TARGET.x;
        return 1;
    } else {
        targets[0].y += OFFSET_TARGET.y;
        position_t oppositeStone = stone;
        oppositeStone.a -= 180;
        targets[1] = robotPosSuctionCupOffset(oppositeStone);
        targets[1].y -= OFFSET_TARGET.y;
        return 2;
    }
}

float TakeStoneAction::bestTake(const position_t& from) {
    return getBestQuarry(from); // TODO also handle stealing stones, or picking stones up from outside a quarry
}

ReturnFSM TakeStoneAction::run() {
    switch (state) {
    case TakeStoneState::APPROACH: {
        NavReturn res1 = robot.navigation.goTo(target, true, false, false);
        switch (res1) {
        case NavReturn::Paused:
            LOG_DEBUG("TakeStone: nav is paused");
            break;
        case NavReturn::Error:
            errorManagement();
            return ReturnFSM::Error;
        case NavReturn::Done:
            approachStartTime = _millis();
            state = TakeStoneState::GRAB;
            break;
        case NavReturn::InProcess:
            break;
        }
        break;
    }
    case TakeStoneState::GRAB: {
        bool grabbed = false;
        if (_millis() - approachStartTime >= 1500UL) {
            grabbed = true;
        } else {
            selected_face->grabStone(); // TODO: implement face selection
            NavReturn res2 = robot.navigation.goTo(diffPos, false, true, false); // TODO: fast mode
            switch (res2) {
            case NavReturn::Paused:
                LOG_DEBUG("TakeStone: nav is paused");
                break;
            case NavReturn::Error:
                // Contact approach became impossible: go back to searching.
                if (!retargetQuarry())
                    return ReturnFSM::Error;
                state = TakeStoneState::APPROACH;
                break;
            case NavReturn::Done:
                grabbed = true;
                break;
            case NavReturn::InProcess:
                break;
            }
        }
        if (grabbed) {
            quarry->stone_count = 0;
            selected_face->fillStones();
            LOG_GREEN_INFO("TakeStone: stone grabbed");
            state = TakeStoneState::BACKOFF;
        }
        break;
    }
    case TakeStoneState::BACKOFF: {
        // Back straight out to the approach pose, undoing the forward grab move
        // so the robot does not clip the wall on the next action.
        NavReturn res3 = robot.navigation.goTo(target, false, false, false);
        switch (res3) {
        case NavReturn::Paused:
            LOG_DEBUG("TakeStone: nav is paused");
            break;
        case NavReturn::Error:
        case NavReturn::Done:
            reset();
            return ReturnFSM::Done;
        case NavReturn::InProcess:
            break;
        }
        break;
    }
    }
    return ReturnFSM::Working;
}

bool TakeStoneAction::stop() {
    robot.drive.stopMotion();
    return true;
}

// The latched target is no longer reachable: search again from where we are.
// Returns false (after resetting) if no quarry can be reached any more.
bool TakeStoneAction::retargetQuarry() {
    LOG_WARNING("TakeStone: path to quarry impossible, searching another target");
    if (getBestQuarry(robot.drive.getPosition()) < 0) {
        LOG_ERROR("TakeStone: no reachable quarry left");
        reset();
        return false;
    }
    return true;
}

bool TakeStoneAction::errorManagement() {
    LOG_ERROR("TakeStone: erreur de navigation vers ", name.c_str());
    stop();
    reset();
    return true;
}

void TakeStoneAction::reset() {
    selected_face = &robot.gate1;
    value = 23; // TODO change to be max value of points the opponent can make with 3 stones
    state = TakeStoneState::APPROACH;
    approachStartTime = 0;
    quarry = nullptr;
    target = {0, 0, 0};
    diffPos = {0, 0, 0};
}

bool TakeStoneAction::available(float& reward) {
    if (selected_face->hasAnyStone()) return false;
    if (!robot.table.hasAvailableQuarry()) return false;
    if (!robot.table.countMissingWalls()) return false; // TODO: take towers into account
    float dist = bestTake(robot.drive.getPosition());
    if (dist != -1) {
        reward = value / dist;
        return true;
    }
    return false;
}

bool TakeStoneAction::fullBlock() {
    return false;
}

bool TakeStoneAction::movementBlock() {
    return true; // the action always blocks the opponent's move
}
