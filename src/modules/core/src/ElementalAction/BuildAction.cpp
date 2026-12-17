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

BuildAction::BuildAction(Robot& robot, ConstructionType type)
    : robot(robot), type(type),
      faces{&robot.gate, &robot.tower, &robot.wall1, &robot.wall2, &robot.wall3, &robot.wall4} {
    switch (type) {
    case ConstructionType::Wall:
        name = "BuildWall";
        break;
    case ConstructionType::Tower:
        name = "BuildTower";
        break;
    case ConstructionType::Gate:
        name = "BuildGate";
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
            // Path to the chosen zone became impossible: the next one by estimate.
            refused[selectedFace][selectedZone] = true;
            if (++failures >= kMaxExactPlans || !findBestConstructionZone()) {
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
    selectedFace = -1;
    selectedZone = -1;
    failures = 0;
    target = {0, 0, 0};
    bestPathLength = 0;
    step = 0;
}

// Estimate only (polled by every bestAction()): the navigation plans the chosen zone in run().
bool BuildAction::available(float& reward) {
    if (!constructionNeeded()) return false;
    if (!findBestConstructionZone()) {
        reward = 0.0f;
        return false;
    }
    // Gain first (gate 20, wall 8, tower 6 points), then the nearest (_build.choices).
    reward = static_cast<float>(static_cast<int>(type)) + 1.0f / (1.0f + static_cast<float>(bestPathLength));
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

// Carried stacks this build may release: the gate stack makes the gate (a wall once the gate is built), the tower
// stack a tower, wall1-4 walls. The gate goes after wall3 and the tower after wall4 (_build.RELEASE_AFTER).
bool BuildAction::releasable(int f, bool gateNeeded) const {
    if (!faces[f]->hasAnyStone()) return false;
    switch (type) {
    case ConstructionType::Gate:
        return f == 0 && !robot.wall3.hasAnyStone();
    case ConstructionType::Tower:
        return f == 1 && !robot.wall4.hasAnyStone();
    case ConstructionType::Wall:
        return f >= 2 || (f == 0 && !gateNeeded && !robot.wall3.hasAnyStone());
    default:
        return false;
    }
}

// The nearest free zone by estimate (Pathfind::goalCost on the straight line), over every stack this build may
// release; no path is planned here (_build.choices).
bool BuildAction::findBestConstructionZone() {
    const position_t robotPos = robot.drive.getPosition();
    const bool gateNeeded = robot.table.isGateNeeded();
    // While the gate stack waits, no wall takes the last free door wall and no tower the round zone next to a free
    // one (_build.DOOR_WALLS, NEXT_ROUND: door walls 0 and 4 sit by round zones 0 and 3).
    const bool gateWaits = gateNeeded && robot.gate.hasAnyStone();
    bool doorFree[2] = {false, false};
    for (const wallZone_t& z : robot.table.wallZone)
        if (z.stone_count == 0 && z.colorTeam == robot.colorTeam && TableState::isDoorWall(z.idx))
            doorFree[z.idx % (WALL_ZONE_COUNT / 2) != 0] = true;
    const int freeDoors = doorFree[0] + doorFree[1];

    const bool tower = type == ConstructionType::Tower;
    const int count = tower ? TOWER_ZONE_COUNT : WALL_ZONE_COUNT;
    selectedFace = -1;
    selectedZone = -1;
    bestPathLength = INFINITY;
    for (int f = 0; f < GRIPPER_COUNT; f++) {
        if (!releasable(f, gateNeeded)) continue;
        for (int i = 0; i < count; i++) {
            const position_t& pos = tower ? robot.table.towerZone[i].pos : robot.table.wallZone[i].pos;
            const int stones = tower ? robot.table.towerZone[i].stone_count : robot.table.wallZone[i].stone_count;
            const TeamColor color = tower ? robot.table.towerZone[i].colorTeam : robot.table.wallZone[i].colorTeam;
            if (stones != 0 || color != robot.colorTeam || refused[f][i]) continue;
            const bool door = !tower && TableState::isDoorWall(i);
            if (type == ConstructionType::Gate && !door) continue;
            if (type == ConstructionType::Wall && gateWaits && door && freeDoors <= 1) continue;
            const int round = i % (TOWER_ZONE_COUNT / 2);
            if (tower && gateWaits && ((round == 0 && doorFree[0]) || (round == TOWER_ZONE_COUNT / 2 - 1 && doorFree[1])))
                continue;
            const position_t cand = constructionTarget(pos, faces[f]);
            const double est = Pathfind::goalCost(std::hypot(cand.x - robotPos.x, cand.y - robotPos.y), robotPos.a, cand.a);
            if (est < bestPathLength) {
                bestPathLength = est;
                selectedFace = f;
                selectedZone = i;
                target = cand;
            }
        }
    }
    if (selectedFace >= 0) face = faces[selectedFace];
    return selectedZone >= 0;
}

void BuildAction::completeZone() {
    if (selectedZone < 0) return;
    // The table changed: the zones refused so far get another chance.
    for (auto& row : refused)
        for (bool& r : row) r = false;
    if (type == ConstructionType::Tower){
        robot.table.towerZone[selectedZone].stone_count = 1;
        robot.table.towerZone[selectedZone].bestConstruction = ConstructionType::Tower;
    }
    else{
        robot.table.wallZone[selectedZone].stone_count = 3;
        robot.table.wallZone[selectedZone].bestConstruction = type;
    }
}

position_t BuildAction::constructionTarget(const position_t& zone, const ActuatorFace* face) const {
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
        if (face->rotate(1))
            step++;
        break;

    case 1:
        if (face->dropAllStonesAndWait()) {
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
