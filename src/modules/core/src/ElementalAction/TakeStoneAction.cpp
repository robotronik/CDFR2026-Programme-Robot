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

    // One candidate per quarry: its closer approach side. Then only the few
    // nearest (straight-line + turn) are handed to planBestExact, which is
    // expensive (multiple exact plans), so this keeps it inside its budget.
    constexpr int kMaxCandidates = 3;

    position_t goals[QUARRY_ZONE_COUNT];
    position_t targetStones[QUARRY_ZONE_COUNT];
    quarry_t* goalQuarry[QUARRY_ZONE_COUNT];
    int goalSide[QUARRY_ZONE_COUNT];
    double goalEst[QUARRY_ZONE_COUNT];
    int goalCount = 0;

    for (int i = 0; i < QUARRY_ZONE_COUNT; i++) {
        quarry_t* candidate = &robot.table.quarry[i];
        if (candidate->stones.empty()) {
            continue;
        }

        position_t targets[2];
        bestPositionToTake(candidate->stones[0].pos, targets);
        int bestSide = -1;
        double bestEst = INFINITY;
        for (int j = 0; j < 2; j++) {
            const double straight = hypot(targets[j].x - from.x, targets[j].y - from.y);
            const double est = Pathfind::goalCost(straight, from.a, targets[j].a);
            if (est < bestEst) {
                bestEst = est;
                bestSide = j;
            }
        }
        if (bestSide < 0) {
            continue;
        }
        goals[goalCount] = targets[bestSide];
        targetStones[goalCount] = candidate->stones[0].pos;
        goalQuarry[goalCount] = candidate;
        goalSide[goalCount] = bestSide;
        goalEst[goalCount] = bestEst;
        goalCount++;
    }
    if (goalCount == 0) {
        return -1;
    }

    // Keep the kMaxCandidates nearest candidates.
    int selected[QUARRY_ZONE_COUNT];
    int selectedCount = 0;
    bool used[QUARRY_ZONE_COUNT] = {};
    while (selectedCount < kMaxCandidates && selectedCount < goalCount) {
        int pick = -1;
        double best = INFINITY;
        for (int i = 0; i < goalCount; i++) {
            if (used[i] || goalEst[i] >= best) {
                continue;
            }
            best = goalEst[i];
            pick = i;
        }
        if (pick < 0) {
            break;
        }
        used[pick] = true;
        selected[selectedCount++] = pick;
    }

    position_t selGoals[kMaxCandidates];
    position_t selStones[kMaxCandidates];
    for (int k = 0; k < selectedCount; k++) {
        selGoals[k] = goals[selected[k]];
        selStones[k] = targetStones[selected[k]];
    }

    position_t path[pf::PATHFIND_MAX_POINTS];
    double length = 0.0;
    int chosen = -1;
    if (robot.pathfind.planBestExact(from, selGoals, selStones, selectedCount, path, length, chosen) <=
            0 ||
        chosen < 0) {
        return -1;
    }

    const int g = selected[chosen];
    quarry = goalQuarry[g];
    target = goals[g];
    position_t stone = quarry->stones[0].pos;
    if (goalSide[g] == 1) stone.a -= 180;
    diffPos = robotPosSuctionCupOffset(robotTakeOffset(stone, from)); // This is allowed
    return (float)length;
}

// TODO add the 5.5 cm offset of the stone

position_t TakeStoneAction::robotTakeOffset(const position_t stone, const position_t& from) const {
    const int offsetStone = 10; // offset to tune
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

void TakeStoneAction::bestPositionToTake(const position_t& stone, position_t targets[2]) const {
    for (int side = 0; side < 2; ++side) {
        position_t s = stone;
        if (side) s.a -= 180;
        const position_t face = robotPosSuctionCupOffset(s);
        const double back = (s.a + 180.0) * DEG_TO_RAD;
        targets[side] = face;
        targets[side].x += OFFSET_TARGET * cos(back);
        targets[side].y += OFFSET_TARGET * sin(back);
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
            // Path to the chosen quarry became impossible: search another one.
            if (!retargetQuarry())
                return ReturnFSM::Error;
            break;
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
            selected_face->clearStones();
            for (int i = 0; i < 3 && i < static_cast<int>(quarry->stones.size()); ++i) {
                selected_face->stones[i] = quarry->stones[i];
                selected_face->stones[i].carrying = true;
            }
            quarry->stones.clear();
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
    selected_face = &robot.gate;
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
