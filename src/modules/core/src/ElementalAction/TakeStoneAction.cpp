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

#include <algorithm>
#include <chrono>
#include <cmath>

namespace {

constexpr int kWide = 20; // Held-Karp rounds handed to the face assignment (_take.WIDE)
constexpr double kAlignedMm = 5.0; // off-line tolerance of two stones taken by the faces of a pair (_take.ALIGNED)
constexpr double kAdjacentMm = 520.0; // pairs only between neighbouring quarries (_take.ADJACENT, quick pass)
constexpr double kPenaltyMm = 750.0; // _take.PENALTY: 1 s at the simulator's 750 mm/s, per COSTLY quarry
constexpr double kReachMm = 200.0; // a side is usable when the robot stays this far onto the table
constexpr double kInf = 1e18;

// Held-Karp tables, (subset, last): fixed size, refilled per decision.
double hkCost[1 << QUARRY_ZONE_COUNT][QUARRY_ZONE_COUNT];
signed char hkPrev[1 << QUARRY_ZONE_COUNT][QUARRY_ZONE_COUNT];
// First take of a round whose body fits on the real table now (Pathfind::takePose), refilled per decision.
bool enterable[QUARRY_ZONE_COUNT][GRIPPER_COUNT][2];

double msSince(std::chrono::steady_clock::time_point t) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count();
}

// Same angle, on one line and neighbours: the two faces of a pair take them in a row (_take.aligned).
bool aligned(const position_t& a, const position_t& b) {
    const double r = a.a * DEG_TO_RAD; // a quarry's angle is its face normal: the line runs across it
    return std::fabs(std::remainder(a.a - b.a, 180.0)) < 1e-6 &&
           std::fabs((b.x - a.x) * cos(r) + (b.y - a.y) * sin(r)) < kAlignedMm &&
           hypot(b.x - a.x, b.y - a.y) <= kAdjacentMm;
}

// The simulator's stocks 1 and 5 (_take.COSTLY), mirrored for yellow.
bool costly(int quarry, TeamColor color) {
    return color == TeamColor::Yellow ? quarry == 3 || quarry == 8 : quarry == 0 || quarry == 5;
}

// A round cut short still delivered what it grabbed (_take drops the stones it cannot take and carries on).
ReturnFSM endOfRound(ActuatorFace* const faces[GRIPPER_COUNT]) {
    for (int f = 0; f < GRIPPER_COUNT; f++)
        if (faces[f]->hasAnyStone()) return ReturnFSM::Done;
    return ReturnFSM::Error;
}

} // namespace

TakeStoneAction::TakeStoneAction(Robot& robot)
    : robot(robot),
      faces{&robot.gate, &robot.tower, &robot.wall1, &robot.wall2, &robot.wall3, &robot.wall4} {
    name = "TakeStone";
    reset();
}

// Faces that may take a stack this round: wired, empty, and with a free zone left for what they will carry. The gate
// stack needs a door wall until the gate is built, the tower stack a tower zone, every other stack a wall.
void TakeStoneAction::destinations(bool allowed[GRIPPER_COUNT]) {
    const bool gateNeeded = robot.table.isGateNeeded();
    int doors = 0, walls = 0, towers = 0;
    for (const wallZone_t& z : robot.table.wallZone) {
        if (!z.stones.empty() || z.colorTeam != robot.colorTeam) continue;
        walls++;
        doors += TableState::isDoorWall(z.idx);
    }
    for (const towerZone_t& z : robot.table.towerZone)
        towers += z.stones.empty() && z.colorTeam == robot.colorTeam;

    auto claim = [&](int f) {
        if (f == 1) return towers-- > 0;
        if (f == 0 && gateNeeded && doors-- <= 0) return false;
        return walls-- > 0;
    };
    // Stacks already carried keep their zone first.
    for (int f = 0; f < GRIPPER_COUNT; f++) {
        allowed[f] = false;
        if (faces[f]->hasAnyStone()) claim(f);
    }
    for (int f = 0; f < GRIPPER_COUNT; f++)
        if (!faces[f]->hasAnyStone() && !faces[f]->disabled) allowed[f] = claim(f);
}

// Estimated cost (mm) of taking order[at..] then driving home, faces in out[]; kInf if a stone gets no face.
// _take.assign, quick pass: per stone the best-ranked face of the first group of tries that leads to a full round.
double TakeStoneAction::assign(const int order[], int count, int at, position_t pose, bool held[GRIPPER_COUNT],
                               const bool allowed[GRIPPER_COUNT], const Move* previous, Move out[]) {
    if (at == count) return Pathfind::goalCost(hypot(home.x - pose.x, home.y - pose.y), pose.a, home.a);

    const int q = order[at];
    const position_t& stone = robot.table.quarry[q].stones[0].pos;
    const position_t* next =
        at + 1 < count ? &robot.table.quarry[order[at + 1]].stones[0].pos : nullptr;
    if (next && !aligned(stone, *next)) next = nullptr;
    if (previous && !aligned(robot.table.quarry[previous->quarry].stones[0].pos, stone)) previous = nullptr;

    auto usable = [&](int f) { return allowed[f] && gripperAvailable(f, held); };
    auto twin = [&](int f) {
        for (int g = 0; g < GRIPPER_COUNT; g++)
            if (g != f && usable(g) && std::fabs(normalize_angle(GRIPPER_POSITION[g].a - GRIPPER_POSITION[f].a)) < 1e-6)
                return g;
        return -1;
    };

    // A side is usable when the robot taking it stays on the table (the quarries on a border have one).
    bool side[2];
    for (int s = 0; s < 2; s++) {
        const double back = (stone.a + (s ? 0.0 : 180.0)) * DEG_TO_RAD;
        side[s] = std::fabs(stone.x + kReachMm * cos(back)) < TABLE_X_MAX &&
                  std::fabs(stone.y + kReachMm * sin(back)) < TABLE_Y_MAX;
    }

    // _take.cup_tries: the previous face's twin on the same side, then a free pair, then every free face.
    Move tries[3][2 * GRIPPER_COUNT];
    int sizes[3] = {0, 0, 0};
    const int previousTwin = previous ? twin(previous->face) : -1;
    if (previousTwin >= 0 && side[previous->side]) tries[0][sizes[0]++] = {q, previousTwin, previous->side};
    int lead = -1;
    for (int f = 0; f < GRIPPER_COUNT && lead < 0; f++)
        if (usable(f) && twin(f) >= 0) lead = f;
    for (int s = 0; s < 2; s++) {
        if (!side[s]) continue;
        if (next && lead >= 0) {
            tries[1][sizes[1]++] = {q, lead, s};
            tries[1][sizes[1]++] = {q, twin(lead), s};
        }
        for (int f = 0; f < GRIPPER_COUNT; f++)
            if (usable(f)) tries[2][sizes[2]++] = {q, f, s};
    }

    for (int g = 0; g < 3; g++) {
        int pick = -1, pickRank = 0;
        double pickCost = kInf, pickHeading = 0.0;
        for (int i = 0; i < sizes[g]; i++) {
            const Move& m = tries[g][i];
            if (refused[q][m.face][m.side] || (at == 0 && !enterable[q][m.face][m.side])) continue;
            const double heading = normalize_angle(stone.a + (m.side ? 180.0 : 0.0) - GRIPPER_POSITION[m.face].a);
            const double cost = Pathfind::goalCost(hypot(stone.x - pose.x, stone.y - pose.y), pose.a, heading);
            // _take.cup_rank: the free twin on the side of the next stone (the pair slides to it), then a lone stone
            // that does not spoil a free pair, then the cheapest.
            held[m.face] = true;
            const int other = twin(m.face);
            held[m.face] = false;
            bool toward = false;
            if (next && other >= 0) {
                const double dx = GRIPPER_POSITION[other].x - GRIPPER_POSITION[m.face].x;
                const double dy = GRIPPER_POSITION[other].y - GRIPPER_POSITION[m.face].y;
                const double h = heading * DEG_TO_RAD;
                toward = (dx * cos(h) - dy * sin(h)) * (next->x - stone.x) + (dx * sin(h) + dy * cos(h)) * (next->y - stone.y) > 0;
            }
            const int rank = 2 * !toward + (!next && twin(m.face) >= 0);
            if (pick < 0 || rank < pickRank || (rank == pickRank && cost < pickCost)) {
                pick = i;
                pickRank = rank;
                pickCost = cost;
                pickHeading = heading;
            }
        }
        if (pick < 0) continue;

        const Move chosen = tries[g][pick];
        held[chosen.face] = true;
        const double rest = assign(order, count, at + 1, position_t{stone.x, stone.y, pickHeading}, held, allowed, &chosen, out);
        held[chosen.face] = false;
        if (rest >= kInf) continue;
        out[at] = chosen;
        return pickCost + (costly(q, robot.colorTeam) ? kPenaltyMm : 0.0) + rest;
    }
    return kInf;
}

// Chooses the rounds from the real table (_take.Take.think): straight-line Held-Karp over the quarries left, then the
// face assignment on the kWide cheapest, estimated only. Nothing here plans a path.
bool TakeStoneAction::think() {
    const auto started = std::chrono::steady_clock::now();
    const position_t from = robot.drive.getPosition();
    VirtualStrategy* strategy = robot.actions.currentStrategy();
    home = strategy ? strategy->finishingPosition() : FINAL_POSITION;

    int stocks[QUARRY_ZONE_COUNT];
    int n = 0;
    for (int q = 0; q < QUARRY_ZONE_COUNT; q++)
        if (!robot.table.quarry[q].stones.empty()) stocks[n++] = q;

    bool allowed[GRIPPER_COUNT], held[GRIPPER_COUNT];
    destinations(allowed);
    robot.gripperHeld(held);
    int freeFaces = 0;
    for (bool a : allowed) freeFaces += a;
    // A first take the body cannot fit (a neighbour stack in the way) would only cost an exact plan to refuse.
    for (int i = 0; i < n; i++)
        for (int f = 0; f < GRIPPER_COUNT; f++)
            for (int s = 0; s < 2; s++) {
                position_t pose;
                enterable[stocks[i]][f][s] = allowed[f] && robot.pathfind.takePose(f, robot.table.quarry[stocks[i]].stones[0].pos, s, pose);
            }

    double d[QUARRY_ZONE_COUNT][QUARRY_ZONE_COUNT];
    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++) {
            const position_t& a = robot.table.quarry[stocks[i]].stones[0].pos;
            const position_t& b = robot.table.quarry[stocks[j]].stones[0].pos;
            d[i][j] = hypot(b.x - a.x, b.y - a.y);
        }

    // A stone no face can take makes every round holding it fail: one stone fewer.
    hasTour = false;
    for (int k = std::min(freeFaces, n); k > 0 && !hasTour; k--) {
        // _take.held_karp, one round per (subset, last stone).
        // shortcut: drops _take's "first stone" index (10x the states), which keeps a round that clears a blocking
        // stone first; add it back if the planner keeps refusing such rounds.
        const int full = 1 << n;
        for (int m = 0; m < full; m++)
            for (int l = 0; l < n; l++) hkCost[m][l] = kInf;
        for (int i = 0; i < n; i++) {
            const position_t& p = robot.table.quarry[stocks[i]].stones[0].pos;
            hkCost[1 << i][i] = hypot(p.x - from.x, p.y - from.y);
            hkPrev[1 << i][i] = -1;
        }
        for (int m = 1; m < full; m++) {
            if (__builtin_popcount(m) >= k) continue;
            for (int l = 0; l < n; l++) {
                const double c = hkCost[m][l];
                if (!(m >> l & 1) || c >= kInf) continue;
                for (int i = 0; i < n; i++) {
                    if (m >> i & 1) continue;
                    const int grown = m | 1 << i;
                    if (c + d[l][i] < hkCost[grown][i]) {
                        hkCost[grown][i] = c + d[l][i];
                        hkPrev[grown][i] = static_cast<signed char>(l);
                    }
                }
            }
        }

        // The kWide cheapest rounds of k stones, the way home included.
        struct Ends {
                double cost;
                int mask, last;
        } wide[kWide];
        int wideCount = 0;
        for (int m = 1; m < full; m++) {
            if (__builtin_popcount(m) != k) continue;
            for (int l = 0; l < n; l++) {
                if (hkCost[m][l] >= kInf) continue;
                const position_t& p = robot.table.quarry[stocks[l]].stones[0].pos;
                const double c = hkCost[m][l] + hypot(home.x - p.x, home.y - p.y);
                if (wideCount == kWide && c >= wide[kWide - 1].cost) continue;
                int slot = std::min(wideCount, kWide - 1);
                for (; slot > 0 && wide[slot - 1].cost > c; slot--) wide[slot] = wide[slot - 1];
                wide[slot] = {c, m, l};
                wideCount = std::min(wideCount + 1, kWide);
            }
        }

        // Faces on each, estimated; the cheapest is kept.
        for (int w = 0; w < wideCount; w++) {
            int order[GRIPPER_COUNT];
            for (int mask = wide[w].mask, last = wide[w].last, at = k - 1; last >= 0; at--) {
                order[at] = stocks[last];
                const int prev = hkPrev[mask][last];
                mask &= ~(1 << last);
                last = prev;
            }
            Round round;
            round.length = k;
            round.cost = assign(order, k, 0, from, held, allowed, nullptr, round.moves);
            if (round.cost >= kInf || (hasTour && round.cost >= tour.cost)) continue;
            tour = round;
            hasTour = true;
        }
    }
    LOG_DEBUG("TakeStone: think ", msSince(started), " ms, a round of ", hasTour ? tour.length : 0,
              " stones, first quarry ", hasTour ? tour.moves[0].quarry : -1, " face ", hasTour ? tour.moves[0].face : -1);
    return hasTour;
}

float TakeStoneAction::getBestQuarry(const position_t& from) {
    if (!robot.table.hasAvailableQuarry()) {
        return -1;
    }

    // The round (Held-Karp on straight-line estimates, no path planned), chosen once and then followed take by
    // take: each call latches the current take, so its path is planned when the robot leaves for it.
    if (!hasTour && !think()) {
        return -1;
    }
    const Move& m = tour.moves[leg];
    selected_face = getBestPossibleFace();
    quarry = &robot.table.quarry[m.quarry];
    position_t targets[2];
    bestPositionToTake(quarry->stones[0].pos, targets);
    target = targets[m.side];
    position_t stone = quarry->stones[0].pos;
    if (m.side == 1) stone.a -= 180;
    diffPos = robotPosSuctionCupOffset(robotTakeOffset(stone, from)); // This is allowed
    return (float)Pathfind::goalCost(hypot(target.x - from.x, target.y - from.y), from.a, target.a);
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

// The face of the current take of the round (think() chose it).
ActuatorFace* TakeStoneAction::getBestPossibleFace() {
    return hasTour ? faces[tour.moves[leg].face] : nullptr;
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
                return endOfRound(faces);
            break;
        case NavReturn::Done:
            approachStartTime = _millis();
            state = TakeStoneState::GRAB;
            legPlanned = true;
            break;
        case NavReturn::InProcess:
            if (!legPlanned)
                LOG_DEBUG("TakeStone: take ", leg, " planned, ", failures, " refused before");
            legPlanned = true;
            break;
        }
        break;
    }
    case TakeStoneState::GRAB: {
        bool grabbed = false;
        if (_millis() - approachStartTime >= 1500UL) {
            grabbed = true;
        } else {
            selected_face->grabStone();
            NavReturn res2 = robot.navigation.goTo(diffPos, false, true, false); // TODO: fast mode
            switch (res2) {
            case NavReturn::Paused:
                LOG_DEBUG("TakeStone: nav is paused");
                break;
            case NavReturn::Error:
                // Contact approach became impossible: go back to searching.
                if (!retargetQuarry())
                    return endOfRound(faces);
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
            // Next take of the round, planned now that the robot leaves for it.
            if (++leg < tour.length && getBestQuarry(robot.drive.getPosition()) >= 0) {
                legPlanned = false;
                state = TakeStoneState::APPROACH;
                break;
            }
            rounds++;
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
    // Never this take again this round, and a new round from here (_take.Take.update).
    if (hasTour) {
        const Move& m = tour.moves[leg];
        refused[m.quarry][m.face][m.side] = true;
    }
    hasTour = false;
    leg = 0;
    legPlanned = false;
    if (++failures > kMaxExactPlans || getBestQuarry(robot.drive.getPosition()) < 0) {
        LOG_ERROR("TakeStone: no reachable quarry left");
        rounds++; // a failed round counts, so an unreachable table is not retried every tick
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
    selected_face = nullptr;
    value = 23; // TODO change to be max value of points the opponent can make with 3 stones
    state = TakeStoneState::APPROACH;
    approachStartTime = 0;
    quarry = nullptr;
    target = {0, 0, 0};
    diffPos = {0, 0, 0};
    hasTour = false;
    leg = 0;
    legPlanned = false;
    failures = 0;
    for (auto& faceSides : refused)
        for (auto& sides : faceSides)
            sides[0] = sides[1] = false;
}

// Estimates only (Held-Karp, no path planned): run() then drives the round chosen here.
bool TakeStoneAction::available(float& reward) {
    if (rounds >= kRounds) return false;
    if (!robot.table.hasAvailableQuarry()) return false;
    hasTour = false; // the round from where the robot is now
    leg = 0;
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
