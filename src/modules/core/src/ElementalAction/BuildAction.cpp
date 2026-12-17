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
    step = 0;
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
            if (!z.stones.empty() || z.colorTeam != robot.colorTeam) continue;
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
            if (!z.stones.empty() || z.colorTeam != robot.colorTeam) continue;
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

position_t BuildAction::dropPose() const {
    const position_t p = robot.drive.getPosition();
    const double faceRad = face->offset.a * DEG_TO_RAD;
    const double cx = face->offset.x + STONE_CENTER_OFFSET_MM * cos(faceRad);
    const double cy = face->offset.y + STONE_CENTER_OFFSET_MM * sin(faceRad);
    const double robotRad = p.a * DEG_TO_RAD;
    position_t out;
    out.x = p.x + cx * cos(robotRad) - cy * sin(robotRad);
    out.y = p.y + cx * sin(robotRad) + cy * cos(robotRad);
    out.a = normalize_angle(p.a + face->offset.a);
    return out;
}

void BuildAction::completeZone() {
    if (selectedZone < 0 || face == nullptr) return;
    const position_t drop = dropPose();
    if (type == ConstructionType::Tower) {
        StoneObject stone = face->stones[0];
        stone.pos = drop;
        stone.heightLevel = 0;
        stone.vertical = true;
        stone.carrying = false;
        auto& zone = robot.table.towerZone[selectedZone];
        zone.stones.assign(1, stone);
        zone.bestConstruction = ConstructionType::Tower;
        return;
    }

    auto& zone = robot.table.wallZone[selectedZone];
    zone.stones.clear();
    if (type == ConstructionType::Gate) {
        const double rad = drop.a * DEG_TO_RAD;
        const double lx = -sin(rad);
        const double ly = cos(rad);
        const double offset = STONE_WIDTH / 2.0;
        for (int i = 0; i < 2; ++i) {
            StoneObject pillar = face->stones[i];
            pillar.pos = drop;
            pillar.pos.x += (i == 0 ? -offset : offset) * lx;
            pillar.pos.y += (i == 0 ? -offset : offset) * ly;
            pillar.heightLevel = 0;
            pillar.vertical = true;
            pillar.carrying = false;
            zone.stones.push_back(pillar);
        }
        StoneObject lintel = face->stones[2];
        lintel.pos = drop;
        lintel.heightLevel = 3;
        lintel.vertical = false;
        lintel.carrying = false;
        zone.stones.push_back(lintel);
    } else {
        for (int i = 0; i < 3; ++i) {
            StoneObject stone = face->stones[i];
            stone.pos = drop;
            stone.heightLevel = i;
            stone.vertical = false;
            stone.carrying = false;
            zone.stones.push_back(stone);
        }
    }
    zone.bestConstruction = type;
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
