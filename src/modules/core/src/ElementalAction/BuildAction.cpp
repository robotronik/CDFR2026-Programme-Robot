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
            refused[selectedFace][selectedZone][selectedFlip] = true;
            if (++failures >= kMaxExactPlans || !findBestConstructionZone()) {
                LOG_ERROR("Build: no reachable construction zone left");
                retryAtMs = _millis() + kRetryAfterMs;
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
    selectedFlip = 0;
    droppedStone = -1;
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
    // Build order: highest zone first (y max to y min), then gate > wall > tower, then nearest.
    const double zoneY = type == ConstructionType::Tower ? robot.table.towerZone[selectedZone].pos.y
                                                         : robot.table.wallZone[selectedZone].pos.y;
    reward = static_cast<float>((zoneY + 2000.0) * 100.0) + static_cast<float>(static_cast<int>(type)) +
             1.0f / (1.0f + static_cast<float>(bestPathLength));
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

// The free zone highest in y first (y max to y min, then nearest by estimate) over every stack this build may
// release; no path is planned here (_build.choices).
bool BuildAction::findBestConstructionZone() {
    // Another take/build changed the carried faces or the built zones: zones
    // refused before get another chance now that the footprint differs.
    unsigned mask = 0;
    for (int f = 0; f < GRIPPER_COUNT; f++)
        if (faces[f]->hasAnyStone()) mask |= 1u << f;
    unsigned wallCount = 0, towerCount = 0;
    for (const wallZone_t& z : robot.table.wallZone)
        wallCount += !z.stones.empty() && z.colorTeam == robot.colorTeam;
    for (const towerZone_t& z : robot.table.towerZone)
        towerCount += !z.stones.empty() && z.colorTeam == robot.colorTeam;
    const unsigned sig = mask | (wallCount << 6) | (towerCount << 10);
    const bool retry = retryAtMs != 0 && _millis() >= retryAtMs;
    if (sig != heldMask || retry) {
        heldMask = sig;
        retryAtMs = 0;
        for (auto& faceRow : refused)
            for (auto& zoneRow : faceRow)
                for (bool& r : zoneRow) r = false;
    }
    const position_t robotPos = robot.drive.getPosition();
    const bool gateNeeded = robot.table.isGateNeeded();
    // While the gate stack waits, no wall takes the last free door wall and no tower the round zone next to a free
    // one (_build.DOOR_WALLS, NEXT_ROUND: door walls 0 and 4 sit by round zones 0 and 3).
    const bool gateWaits = gateNeeded && robot.gate.hasAnyStone();
    bool doorFree[2] = {false, false};
    for (const wallZone_t& z : robot.table.wallZone)
        if (z.stones.empty() && z.colorTeam == robot.colorTeam && TableState::isDoorWall(z.idx))
            doorFree[z.idx % (WALL_ZONE_COUNT / 2) != 0] = true;
    const int freeDoors = doorFree[0] + doorFree[1];

    const bool tower = type == ConstructionType::Tower;
    const int count = tower ? TOWER_ZONE_COUNT : WALL_ZONE_COUNT;
    selectedFace = -1;
    selectedZone = -1;
    bestPathLength = INFINITY;
    double bestZoneY = -INFINITY;
    for (int f = 0; f < GRIPPER_COUNT; f++) {
        if (!releasable(f, gateNeeded)) continue;
        for (int i = 0; i < count; i++) {
            const position_t& pos = tower ? robot.table.towerZone[i].pos : robot.table.wallZone[i].pos;
            const bool empty = tower ? robot.table.towerZone[i].stones.empty()
                                     : robot.table.wallZone[i].stones.empty();
            const TeamColor color = tower ? robot.table.towerZone[i].colorTeam : robot.table.wallZone[i].colorTeam;
            if (!empty || color != robot.colorTeam) continue;
            const bool door = !tower && TableState::isDoorWall(i);
            if (type == ConstructionType::Gate && !door) continue;
            if (type == ConstructionType::Wall && gateWaits && door && freeDoors <= 1) continue;
            const int round = i % (TOWER_ZONE_COUNT / 2);
            if (tower && gateWaits && ((round == 0 && doorFree[0]) || (round == TOWER_ZONE_COUNT / 2 - 1 && doorFree[1])))
                continue;
            // The construction itself is symmetric under a half turn (wall/gate
            // stone stack, vertical tower stone), so try approaching from both
            // sides before declaring the zone unreachable.
            for (int flip = 0; flip < 2; flip++) {
                if (refused[f][i][flip]) continue;
                position_t zonePos = pos;
                zonePos.a = normalize_angle(zonePos.a + 180.0 * flip);
                const position_t cand = constructionTarget(zonePos, faces[f]);
                const double est = Pathfind::goalCost(position_distance(cand, robotPos), robotPos.a, cand.a);
                // Build from y max to y min so a construction never blocks the approach to a zone above it.
                if (pos.y > bestZoneY + 1e-6 || (std::fabs(pos.y - bestZoneY) <= 1e-6 && est < bestPathLength)) {
                    bestZoneY = pos.y;
                    bestPathLength = est;
                    selectedFace = f;
                    selectedZone = i;
                    selectedFlip = flip;
                    target = cand;
                }
            }
        }
    }
    if (selectedFace >= 0) face = faces[selectedFace];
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
    // The table changed: the zones refused so far get another chance.
    retryAtMs = 0;
    for (auto& faceRow : refused)
        for (auto& zoneRow : faceRow)
            for (bool& r : zoneRow) r = false;
    const position_t drop = dropPose();
    if (type == ConstructionType::Tower) {
        const int slot = droppedStone >= 0 ? droppedStone : 0;
        StoneObject stone = face->stones[slot];
        stone.pos = drop;
        const position_t carriedOffset = face->stoneOffsets[slot];
        const double robotRad = robot.drive.position.a * DEG_TO_RAD;
        stone.pos.x += carriedOffset.x * cos(robotRad) - carriedOffset.y * sin(robotRad);
        stone.pos.y += carriedOffset.x * sin(robotRad) + carriedOffset.y * cos(robotRad);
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

// Tower FSM: raise the tower arm, drop one stone, let the air circuit settle.
// rotate() advances one servo step per call, so it is polled until the arm
// reports that it has reached the tower position.
ReturnFSM BuildAction::runTower() {
    switch (step) {
    case 0:
        if (face->rotate(1))
            step++;
        break;

    case 1:
        if (droppedStone < 0) {
            for (int i = 0; i < 3; i++)
                if (face->stones[i].carrying) {
                    droppedStone = i;
                    break;
                }
        }
        if (droppedStone >= 0 && face->dropOneStoneAndWait(droppedStone)) {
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
