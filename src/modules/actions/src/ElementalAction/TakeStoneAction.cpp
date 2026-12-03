#include "actions/ElementalAction/TakeStoneAction.hpp"
#include "actions/ActuatorsControl.hpp"
#include "defs/constante.h"
#include "defs/structs.hpp"
#include "defs/tableState.hpp"
#include "actions/RobotControl.hpp"
#include "drive_interface.h"
#include "navigation/driveControl.h" // pour position_t
#include "navigation/navigation.h" // pour nav_return_t & position_t
#include "navigation/pathfind.h"
#include "utils/logger.hpp"

TakeStoneAction::TakeStoneAction(TableState* tableState, RobotControl* robot)
    : tableState(tableState), robot(robot) {
    nom = "TakeStone";
    reset();
}

float TakeStoneAction::getBestQuarry(const position_t& from) {
    if (!tableState->hasAvailableQuarry()) {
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
        quarry_t* candidate = &tableState->quarry[i];
        if (!candidate->nb) {
            continue;
        }

        position_t targets[2];
        const int targetCount = BestPositionToTake(candidate->pos, targets);
        for (int j = 0; j < targetCount; j++) {
            double distance;
            if (!pathfind(from, targets[j], path, distance)) {
                continue;
            }
            position_t stone = candidate->pos;
            if (j == 1) stone.a -= 180;
            if (distance < minCost && candidate->nb >= bestStones) {
                minCost = distance;
                minDistance = distance;
                best = candidate;
                bestTarget = targets[j];
                bestApproach = j;
                bestStones = candidate->nb;
            }
        }
    }

    if (best != nullptr) {
        quarry = best;
        posprepa = bestTarget;
        position_t stone = best->pos;
        if (bestApproach == 1) stone.a -= 180;
        posprise = RobotPosSuctionCupOffset(RobotTakeOffset(stone));
        return (float)minDistance;
    }
    return -1;
}

// TODO add the 5.5 cm offset of the stone

position_t TakeStoneAction::RobotTakeOffset(const position_t stone) const {
    const int offsetStone = -150; //offset a regler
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
position_t TakeStoneAction::RobotPosSuctionCupOffset(const position_t& stone) const {
    const position_t offsetface = selected_face->getOffset();
    position_t face;
    face.a = stone.a - offsetface.a;
    const double angle = face.a * DEG_TO_RAD;
    face.x = stone.x - offsetface.x * cos(angle) + offsetface.y * sin(angle);
    face.y = stone.y - offsetface.x * sin(angle) - offsetface.y * cos(angle);
    return face;
}

int TakeStoneAction::BestPositionToTake(const position_t& stone, position_t targets[2]) const {
    const position_t face = RobotPosSuctionCupOffset(stone);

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
        targets[1] = RobotPosSuctionCupOffset(oppositeStone);
        targets[1].y -= OFFSET_TARGET.y;
        return 2;
    }
}



ReturnFSM TakeStoneAction::run() {
    switch (state) {
    case TakeStoneState::MOVE1: {
        NavReturn res1 = navigation.goTo(posprepa, true, false, false);
        switch (res1) {
        case NavReturn::Paused:
            LOG_DEBUG("TakeStone: nav is paused");
            break;
        case NavReturn::Error:
            errorManagement();
            return ReturnFSM::Error;
        case NavReturn::Done:
            approachStartTime = _millis();
            state = TakeStoneState::MOVE2;
            break;
        case NavReturn::InProcess:
            break;
        }
        break;
    }
    case TakeStoneState::MOVE2:
        if (_millis() - approachStartTime >= 1500UL) {
            successManagement();
            return ReturnFSM::Done;
        }
        selected_face->wTake(); //TODO need to implement face selection
        NavReturn res2 = navigation.goTo(posprise, false, true, true); //TODO fast mode
        switch (res2) {
        case NavReturn::Paused:
            LOG_DEBUG("TakeStone: nav is paused");
            break;
        case NavReturn::Error:
            errorManagement();
            return ReturnFSM::Error;
        case NavReturn::Done:
            successManagement();
            return ReturnFSM::Done;
        case NavReturn::InProcess:
            break;
        }
        break;
    }
    return ReturnFSM::Working;
}

bool TakeStoneAction::stop() {
    robot->drive.stopMotion();
    return true;
}

bool TakeStoneAction::errorManagement() {
    LOG_ERROR("TakeStone: erreur de navigation vers ", nom.c_str());
    reset();
    return true;
}

bool TakeStoneAction::successManagement() {
    LOG_GREEN_INFO("TakeStone: arrivé à ", nom.c_str());
    quarry->nb = 0;
    selected_face->stoneCount = 3;
    reset();
    return true;
}

void TakeStoneAction::reset() {
    stop();
    selected_face = &robot->wall1;
    value = 23; // TODO change to be max value of points the opponent can make with 3 stones
    state = TakeStoneState::MOVE1;
    approachStartTime = 0;
    quarry = nullptr;
    target = {0, 0, 0};
    diffpos = {0, 0, 0};
}

bool TakeStoneAction::available(float& reward) {
    if (selected_face->stoneCount != 0) return false;
    bool hasDropSpace = false;
    for (const auto& zone : tableState->wallZone) {
        if (zone.colorTeam == tableState->colorTeam && zone.nb == 0) {
            hasDropSpace = true;
            break;
        }
    }
    if (!hasDropSpace) return false;
    float dist = BestTake(robot->drive.getPosition());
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
    return true; //the action always blocks the movement of the opponent
}





bool TakeStoneAction::BestTake(const position_t& from) {
    if (getBestQuarry(from) != -1){
        return true;
    }
    //TODO remplacer les constants suivantes en fonction de ce que le mat dnneras comme info
    position_t bestTarget{0, 0, 0};
    stone_t* best = nullptr;
    int bestApproach = 0;
    int bestStones = -1;
    double minDistance = INFINITY;
    double minCost = INFINITY;
    position_t path[1024];
    for (int i = 0;i < nbstoneonthefield;i++) {
        for (bool face = 0;)
        stone_t* stone = &tableState->stone[i];
         double distance;
            if (!pathfind(from, targets[j], path, distance)) {
                continue;
            }
            position_t stone = candidate->pos;
            if (j == 1) stone.a -= 180;
            if (distance < minCost && candidate->nb >= bestStones) {
                minCost = distance;
                minDistance = distance;
                best = candidate;
                bestTarget = targets[j];
                bestApproach = j;
                bestStones = candidate->nb;
            }
    }
     if (best != nullptr) {
        posprepa = bestTarget;
        position_t stone = best->pos;
        if (bestApproach == 1) stone.a -= 180;
        posprise = RobotPosSuctionCupOffset(RobotTakeOffset(stone));
        return (float)minDistance;
    }
    return -1;
    
}


//TODO verifier sila trigo est bien
void TakeStoneAction::TakePos(position_t target,const bool face, position_t* posprepa, position_t* posprise) {
    position_t TakePos[2];
    //Offset Face
    const position_t offsetface = selected_face->getOffset();//getOffset et selected face
    TakePos[0].a = target.a - offsetface.a;
    const double angle = TakePos[0].a * DEG_TO_RAD;
    TakePos[0].x = target.x - offsetface.x * cos(angle) + offsetface.y * sin(angle);
    TakePos[0].y = target.y - offsetface.x * sin(angle) - offsetface.y * cos(angle);

    double anglebis;
    if (face == true){
        anglebis = TakePos[0].a * DEG_TO_RAD;
    }
    else {
        anglebis = (TakePos[0].a + 180) * DEG_TO_RAD;
    }
    
    
    //Offset block
    
    TakePos[1].a = TakePos[0].a;
    TakePos[1].x = TakePos[0].x - OFFSET_TARGETbis * cos(anglebis);
    TakePos[1].y = TakePos[0].y + OFFSET_TARGETbis * sin(anglebis);

    //pos 1 pour arriver enface

    TakePos[0].a = TakePos[0].a;
    TakePos[0].x = TakePos[0].x - OFFSET_TARGETbis * cos(anglebis);
    TakePos[0].y = TakePos[0].y + OFFSET_TARGETbis * sin(anglebis);
    *posprepa = TakePos[0];
    *posprise = TakePos[1];
}