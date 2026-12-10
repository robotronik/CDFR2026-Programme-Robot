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
            // Path to the chosen zone became impossible: look for another one.
            ++farSideFailures;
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
    farSideFailures = 0;
    target = {0, 0, 0};
    bestPathLength = 0;
    releaseStartTime = 0;
    releaseStarted = false;
    step = 0;
    retreatTarget = {0, 0, 0};
    returnTarget = {0, 0, 0};
}

bool BuildAction::available(float& reward) {
    if (face == nullptr || !face->hasAnyStone()) return false;
    if (!constructionNeeded()) return false;
    if (!findBestConstructionZone()) {
        reward = 0.0f;
        return false;
    }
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
    position_t bestTarget{0, 0, 0};

    // Prefer the far end, but only the far corner NEAREST to the robot: if that
    // one is free and reachable, build there; otherwise give up on the far end
    // and take the closest reachable zone.
    auto choose = [&](auto* zones, int count) {
        double farY = 0.0;
        bool haveFar = false;
        for (int i = 0; i < count; i++) {
            if (zones[i].colorTeam != robot.colorTeam) continue;
            const double v = side * zones[i].pos.y;
            if (!haveFar || v > farY) {
                farY = v;
                haveFar = true;
            }
        }
        if (!haveFar) return;

        // Nearest free far-end corner, by straight distance to the robot.
        int farIdx = -1;
        double farDist = INFINITY;
        for (int i = 0; i < count; i++) {
            const auto& z = zones[i];
            if (z.stone_count != 0 || z.colorTeam != robot.colorTeam) continue;
            if (std::fabs(side * z.pos.y - farY) > 1e-6) continue;
            const double d = std::hypot(z.pos.x - robotPos.x, z.pos.y - robotPos.y);
            if (d < farDist) {
                farDist = d;
                farIdx = i;
            }
        }
        if (farIdx >= 0 && farSideFailures < 2) {
            // Forced: build at the far end. If the planner cannot get there it
            // says so on the way, and run() retargets from the closest zone.
            const position_t cand = constructionTarget(zones[farIdx].pos);
            double len = 0.0;
            const bool ok = robot.pathfind.plan(robotPos, cand, path, len);
            selectedZone = farIdx;
            bestPathLength = ok ? len : std::hypot(cand.x - robotPos.x, cand.y - robotPos.y);
            bestTarget = cand;
            return;
        }

        // Far end not usable: closest reachable free zone.
        for (int i = 0; i < count; i++) {
            const auto& z = zones[i];
            if (z.stone_count != 0 || z.colorTeam != robot.colorTeam) continue;
            const position_t cand = constructionTarget(z.pos);
            double len = 0.0;
            if (!robot.pathfind.plan(robotPos, cand, path, len)) continue;
            if (selectedZone < 0 || len < bestPathLength) {
                selectedZone = i;
                bestPathLength = len;
                bestTarget = cand;
            }
        }
    };

    if (type == ConstructionType::Tower)
        choose(robot.table.towerZone, TOWER_ZONE_COUNT);
    else
        choose(robot.table.wallZone, WALL_ZONE_COUNT);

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
    if (!releaseStarted) {
        if (!face->releaseStone()) return ReturnFSM::Error; // In practice can't fail
        releaseStartTime = _millis();
        releaseStarted = true;
        return ReturnFSM::Working;
    }
    if (_millis() - releaseStartTime < RELEASE_WAIT_MS) return ReturnFSM::Working;
    // we close the air circuit (in practice can't fail)
    if (!face->disableElectro()) return ReturnFSM::Error;
    completeZone();
    LOG_GREEN_INFO("Build: wall dropped");
    beginBackoff();
    return ReturnFSM::Working;
}

// Tower FSM.
// TODO: the tower has its own placement sequence (different from a plain wall
// drop); implement it here. For now it reuses the wall drop behaviour.
ReturnFSM BuildAction::runTower() {
    if (!releaseStarted) {
        if (!face->releaseStone()) return ReturnFSM::Error; // In practice can't fail
        releaseStartTime = _millis();
        releaseStarted = true;
        return ReturnFSM::Working;
    }
    if (_millis() - releaseStartTime < RELEASE_WAIT_MS) return ReturnFSM::Working;
    // we close the air circuit (in practice can't fail)
    if (!face->disableElectro()) return ReturnFSM::Error;
    completeZone();
    LOG_GREEN_INFO("Build: tower dropped");
    beginBackoff();
    return ReturnFSM::Working;
}

// Gate FSM: rotate the arm, drop two stones, back off, flip the block, come
// back, drop the third stone and reset the rotation.
ReturnFSM BuildAction::runGate() {
    switch (step) {
    case 0:
        if (!gate->rotate(1)) return ReturnFSM::Working;
        break;

    case 1:
        if (!gate->dropStone(0) || !gate->dropStone(1)) return ReturnFSM::Working;
        returnTarget = robot.drive.position;
        retreatTarget = returnTarget;
        retreatTarget.x -= 150 * std::cos(retreatTarget.a * DEG_TO_RAD);
        retreatTarget.y -= 150 * std::sin(retreatTarget.a * DEG_TO_RAD);
        break;

    case 2: {
        NavReturn res = robot.navigation.goTo(retreatTarget, false, true);
        if (res == NavReturn::Error) {
            LOG_ERROR("Build gate: navigation to retreat target failed");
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
        NavReturn res = robot.navigation.goTo(returnTarget, false, true);
        if (res == NavReturn::Error) {
            LOG_ERROR("Build gate: navigation back to the gate failed");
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

    if (++step < GATE_STEP_COUNT) return ReturnFSM::Working;
    completeZone();
    LOG_GREEN_INFO("Build gate: gate built");
    beginBackoff();
    return ReturnFSM::Working;
}
