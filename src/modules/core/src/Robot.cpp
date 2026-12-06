#include "Robot.hpp"

#include <unistd.h>

#include <algorithm>
#include <cstdlib>
#include <ctime>

#include "actions/MainActionFSM.hpp"
#include "SensorControl.hpp"
#include "actions/calibration.hpp"
#include "i2c/Arduino.hpp"
#include "manual_mode.hpp"
#include "navigation/navigation.hpp"
#include "utils/debugSound.hpp"
#include "utils/logger.hpp"
#include <cmath>

#include "TableState.hpp"
#include "lidar/lidarAnalize.hpp"
#include "navigation/pathfind.hpp"
#include "utils/utils.h"

namespace {
// Actuator pin assignments, only needed to build the faces.
const ActuatorFace::actuatorsIdx_t IDX_GATE{
    .pumpIdx = PUMP_1_NUM,
    .electroIdx = {EV_7_NUM, EV_6_NUM, EV_5_NUM},
    .servoIdx = {SERVO_SPIN_1, SERVO_SPIN_2, SERVO_SPIN_3}};
const ActuatorFace::actuatorsIdx_t IDX_TOWER{
    .pumpIdx = -1,
    .electroIdx = {-1, -1, -1},
    .servoIdx = {SERVO_SPIN_4, SERVO_NUM_6, SERVO_NUM_7}};
const ActuatorFace::actuatorsIdx_t IDX_WALL1{
    .pumpIdx = -1,
    .electroIdx = {-1, -1, -1},
    .servoIdx = {-1, -1, -1}};
const ActuatorFace::actuatorsIdx_t IDX_WALL2{
    .pumpIdx = -1,
    .electroIdx = {-1, -1, -1},
    .servoIdx = {SERVO_CLAW_CLOSE_1, -1, -1}};
const ActuatorFace::actuatorsIdx_t IDX_WALL3{
    .pumpIdx = -1,
    .electroIdx = {-1, -1, -1},
    .servoIdx = {-1, -1, -1}};
const ActuatorFace::actuatorsIdx_t IDX_WALL4{
    .pumpIdx = -1,
    .electroIdx = {-1, -1, -1},
    .servoIdx = {-1, -1, -1}};
} // namespace

Robot::Robot()
    : arduino(),
      sensor(arduino),
      drive(),
      actuators(arduino),
      gate(IDX_GATE, GRIPPER_POSITION[0], actuators),
      tower(IDX_TOWER, GRIPPER_POSITION[1], actuators),
      wall1(IDX_WALL1, GRIPPER_POSITION[2], actuators),
      wall2(IDX_WALL2, GRIPPER_POSITION[3], actuators),
      wall3(IDX_WALL3, GRIPPER_POSITION[4], actuators),
      wall4(IDX_WALL4, GRIPPER_POSITION[5], actuators),
      table(*this),
      navigation(*this),
      actions(*this) {
    // Order matches GRIPPER_POSITION: gate, tower, then wall1-4.
    actuatorFaces[0] = &gate;
    actuatorFaces[1] = &tower;
    actuatorFaces[2] = &wall1;
    actuatorFaces[3] = &wall2;
    actuatorFaces[4] = &wall3;
    actuatorFaces[5] = &wall4;
    // Only gate is wired on this robot
    wall1.disabled = true;
    wall2.disabled = true;
    wall3.disabled = true;
    wall4.disabled = true;
    tower.disabled = true;
}

Robot::~Robot() = default;

bool Robot::homeActuators() {
    actuators.homeActuators();
    bool allHomed = true;
    for (ActuatorFace* face : actuatorFaces) {
        if (face->disabled) continue;
        if (!face->home()) {
            allHomed = false;
        }
    }
    return allHomed;
}

void Robot::startMatchHardware(position_t startPos) {
    actuators.enableActuators();
    drive.enable();
    drive.setCoordinates(startPos);
    navigation.goTo(startPos);
    homeActuators();
    sensor.lidar.startSpin();
    sensor.cam.start();
}

void Robot::stopMatchHardware() {
    drive.disable();
    actuators.disableActuators();
    sensor.lidar.stopSpin();
    sensor.cam.stop();
}

void Robot::switchTeamSide(TeamColor color) {
    if (color == TeamColor::None) return;
    if (currentState == RobotState::Run) return;
    if (color == colorTeam) return;

    LOG_INFO("Color switch detected");
    colorTeam = color;

    switch (color) {
    case TeamColor::Blue:
        LOG_INFO("Switching to BLUE");
        arduino.RGB_Blinking(0, 0, 255);
        break;
    case TeamColor::Yellow:
        LOG_INFO("Switching to YELLOW");
        arduino.RGB_Blinking(255, 56, 0);
        break;
    default:
        break;
    }
}

void Robot::requestColor(TeamColor color) {
    std::lock_guard<std::mutex> lock(requestMutex);
    requestedColor = color;
    hasColorRequest = true;
}

void Robot::requestStop() {
    std::lock_guard<std::mutex> lock(requestMutex);
    hasStopRequest = true;
}

void Robot::updateTeamStrat() {
    TeamColor color = TeamColor::None;
    bool hasColor = false;
    {
        std::lock_guard<std::mutex> lock(requestMutex);
        hasColor = hasColorRequest;
        color = requestedColor;
        hasColorRequest = false;
    }

    if (hasColor)
        switchTeamSide(color);
}

bool Robot::startup() {
    if (!arduino.init()) {
        LOG_ERROR("Arduino init failed");
        return false;
    }
    arduino.RGB_Blinking(255, 0, 0); // Red blinking

    if (!drive.init()) {
        LOG_ERROR("Drive init failed");
        return false;
    }

    sensor.init();

    if (isLidarEnabled && !sensor.lidar.setup("/dev/ttyAMA0", 256000)) {
        LOG_ERROR("Cannot find the lidar");
        return false;
    }

    // The mat thread retries in the background until the mat is reachable and is
    // only stopped at exit.
    if (!sensor.mat.start())
        LOG_ERROR("MAT not connected at init, retrying in the background");

    drive.reset();

    manual_init();
    pathfindSetup(table.quarry, QUARRY_ZONE_COUNT, table.looseStones, table.looseStoneCount,
                  table.wallZone, WALL_ZONE_COUNT);

    LOG_GREEN_INFO("Init sequence done");
    debugSound::play("start.wav");
    return true;
}

void Robot::shutdown() {
    sensor.mat.stop();
    sensor.lidar.Stop();
    sensor.cam.stop();

    if (!isEmulatingI2C) {
        drive.disable();
        arduino.RGB_Solid(0, 0, 0); // OFF

        for (int i = 0; i < 60; i++) {
            if (actuators.homeActuators())
                break;
            delay(100);
        }
        actuators.disableActuators();
    }

    debugSound::play("shutdown.wav");
    sleep(1); // Let the sound start: the process is about to exit.
}

void Robot::update() {
    drive.update();
    // Feature localiser prior position
    sensor.cam.setPrior(drive.position);

    if (currentState == RobotState::Init || currentState == RobotState::Fin)
        return;

    if (isLidarEnabled)
        pollLidar();
    pollMat();
}

bool Robot::step() {
    update();

    bool shouldExit = false;

    switch (currentState) {
    case RobotState::Init: {
        if (isStateInit) {
            LOG_GREEN_INFO("INIT");
            stopMatchHardware();
            table.reset();
            arduino.RGB_Rainbow();
        }

        updateTeamStrat();
        actions.updateStrategyRequests();

        if (sensor.readButtonSensor() && !sensor.readLatchSensor() && colorTeam != TeamColor::None &&
            actions.currentStrategy() != nullptr)
            nextState = RobotState::Calibration;
        break;
    }
    case RobotState::Calibration: {
        static bool has_calib = false;
        if (isStateInit) {
            LOG_GREEN_INFO("CALIBRATION");
            startMatchHardware(actions.currentStrategy()->startingPosition());
            table.opponentPos = OPPONENT_POS_UNKNOWN;
            calibrationAge = -1; // Force a fresh camera localisation
        }

        if (manual_ctrl) {
            // Debug escape hatch: allow driving without ever seeing an aruco tag.
            if (calibrationAge == -1 && colorTeam != TeamColor::None) {
                const position_t home = actions.currentStrategy()->startingPosition();
                drive.setCoordinates(home);
                navigation.goTo(home);
                LOG_INFO("Manual mode before calibration: assuming home position");
            }
            nextState = RobotState::Manual;
            break;
        }

        if (calibrationAge == -1) {
            // Get a camera fix; the OTOS calibration compares its moves against it.
            // Navigation only tries once per call and reports Done either way, so keep
            // asking until the fix lands (which resets the calibration age).
            navigation.go();
        } else if (!has_calib) {
            // Move to the calibration poses, then back to the strategy starting position
            if (calibrateOtos(*this, actions.currentStrategy()->startingPosition())) {
                LOG_GREEN_INFO("Calibration successful");
                has_calib = true;
            }
        } else {
            nextState = RobotState::WaitStart;
        }
        break;
    }
    case RobotState::WaitStart: {
        if (isStateInit) {
            LOG_GREEN_INFO("WAITSTART");
        }

        if (sensor.readLatchSensor())
            nextState = RobotState::Run;
        if (manual_ctrl)
            nextState = RobotState::Manual;
        break;
    }
    case RobotState::Run: {
        if (isStateInit) {
            LOG_GREEN_INFO("RUN");
            table.reset();
            table.startTime = _millis();
            actions.Reset();
        }
        bool finished = actions.RunFSM();

        if (_millis() > table.startTime + MATCH_DURATION_MS || finished || sensor.readButtonSensor())
            nextState = RobotState::Fin;
        break;
    }
    case RobotState::Test: {
        if (isStateInit) {
            LOG_GREEN_INFO("TEST");
        }

        runTests();
        break;
    }
    case RobotState::Manual: {
        if (isStateInit) {
            LOG_GREEN_INFO("MANUAL");
            arduino.RGB_Blinking(255, 0, 255); // Purple blinking
        }
        navigation.go();

        // Execute the function as long as it returns false
        manual_loop();
        if (!manual_ctrl) {
            shouldExit = true;
        }
        break;
    }
    case RobotState::Fin: {
        if (isStateInit) {
            LOG_GREEN_INFO("FIN");
            debugSound::play("end.wav");
            arduino.RGB_Solid(0, 255, 0);
            manual_clearFunc();
            stopMatchHardware();
        }

        // Wait for the operator to release the latch, then quit
        if (!sensor.readLatchSensor()) {
            shouldExit = true;
        }
        break;
    }
    } // switch (currentState)

    // A stop request from the REST API forces the Fin state.
    bool stopRequested = false;
    {
        std::lock_guard<std::mutex> lock(requestMutex);
        if (hasStopRequest) {
            hasStopRequest = false;
            stopRequested = true;
        }
    }
    if (stopRequested)
        nextState = RobotState::Fin;
    else if (isTestMode && currentState != RobotState::Fin)
        nextState = RobotState::Test;

    isStateInit = false;
    if (currentState != nextState) {
        isStateInit = true;
        currentState = nextState;
    }

    return shouldExit;
}

namespace {

double randomRange(double lo, double hi) {
    return lo + (hi - lo) * (rand() / double(RAND_MAX));
}

// Test-mode plan cache: one full multi-goal calculation every 5 s, and a cheap
// re-anchor on every loop step in between (project the moving start onto the
// cached path, then re-plan the remainder to the same goal). This shows the
// display an incrementally replanned path instead of a full 20-goal search once
// per tick.
struct PlanCache {
        int chosen = -1;
        int chosenQuarry = -1;
        int chosenFace = -1;
        int chosenSide = -1;
        double cost = 0.0; // pathfindGoalCost of the current target, in mm
        position_t chosenGoal{};
        position_t path[PATHFIND_MAX_POINTS];
        int count = 0;
        position_t simStart{}; // simulated robot position, advanced each step
        bool have = false;
};
PlanCache planCache;
unsigned long lastFullPlanMs = 0;
bool firstPlan = true;
// Set when the last full plan found nothing left to do in this scenario: every
// gripper loaded, or no stone left in the quarries.
bool scenarioFinished = false;
// Diagnostics for the "no candidate" report.
int lastGoalAttempts = 0;
int lastGoalAccepted = 0;
// Which gripper faces currently hold a stone (kept in sync with the planner).
bool simGrippers[PATHFIND_GRIPPER_COUNT] = {};

// When the current path is lost (e.g. the opponent moved into it), re-plan to
// any quarry for a bounded time, then give up and start a fresh scenario.
constexpr unsigned long kRecoveryRetryMs = 250;
constexpr unsigned long kRecoveryGiveUpMs = 2000;

// How often the whole candidate set is re-ranked from where the robot now is.
// Each re-rank re-plans every candidate, so this trades CPU for reacting to the
// opponent, to a freed gripper and to a new best opportunity.
constexpr unsigned long kRerankPeriodMs = 500;
// A periodic re-rank only abandons the target in hand when the best alternative
// is cheaper by this much, so near-equal candidates do not make it flip-flop.
constexpr double kSwitchMarginMm = 100.0;
unsigned long lastRecoveryMs = 0;
unsigned long recoveryStartMs = 0;

// Test-mode opponent motion: constant velocity, bouncing off the side walls so
// the display shows the opponent moving (and the robot replanning around it).
struct OpponentMotion {
        double vx = 0.0;
        double vy = 0.0;
};
OpponentMotion opponentMotion;

constexpr double kOpponentSpeed = 5.0; // mm per loop step
constexpr double kOpponentMaxX = 780.0;
constexpr double kOpponentMaxY = 1050.0;

void moveOpponentStep(TableState& table) {
    table.opponentPos.x += opponentMotion.vx;
    table.opponentPos.y += opponentMotion.vy;
    if (table.opponentPos.x > kOpponentMaxX || table.opponentPos.x < -kOpponentMaxX) {
        opponentMotion.vx = -opponentMotion.vx;
        table.opponentPos.x = std::clamp(table.opponentPos.x, -kOpponentMaxX, kOpponentMaxX);
    }
    if (table.opponentPos.y > kOpponentMaxY || table.opponentPos.y < -kOpponentMaxY) {
        opponentMotion.vy = -opponentMotion.vy;
        table.opponentPos.y = std::clamp(table.opponentPos.y, -kOpponentMaxY, kOpponentMaxY);
    }
    pathfindSetOpponent(table.opponentPos);
}

// Closest point on the polyline to `p`, with that segment's heading (a = 0 is
// +x, a = 90 is +y). "Nudges" a drifted position back onto the path.
void projectOntoPath(const position_t path[], int count, position_t p, position_t& onPath,
                     double* arc_out = nullptr) {
    if (arc_out != nullptr) *arc_out = 0.0;
    if (count < 2) {
        onPath = count == 1 ? path[0] : p;
        return;
    }
    double bestD = 1e18;
    int bestSeg = 1;
    double bestT = 0.0;
    for (int i = 1; i < count; ++i) {
        const double ax = path[i - 1].x, ay = path[i - 1].y;
        const double dx = path[i].x - ax, dy = path[i].y - ay;
        const double den = dx * dx + dy * dy;
        double t = den < 1e-9 ? 0.0 : ((p.x - ax) * dx + (p.y - ay) * dy) / den;
        t = std::max(0.0, std::min(1.0, t));
        const double qx = ax + dx * t, qy = ay + dy * t;
        const double d = (p.x - qx) * (p.x - qx) + (p.y - qy) * (p.y - qy);
        if (d < bestD) {
            bestD = d;
            bestSeg = i;
            bestT = t;
        }
    }
    const double ax = path[bestSeg - 1].x, ay = path[bestSeg - 1].y;
    const double bx = path[bestSeg].x, by = path[bestSeg].y;
    onPath.x = ax + (bx - ax) * bestT;
    onPath.y = ay + (by - ay) * bestT;
    onPath.a = std::atan2(by - ay, bx - ax) * 180.0 / M_PI;
    if (arc_out != nullptr) {
        double arc = 0.0;
        for (int i = 1; i < bestSeg; ++i)
            arc += std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
        *arc_out = arc + std::hypot(bx - ax, by - ay) * bestT;
    }
}

// Randomise the world (quarries, loose stone, opponent, grippers) and return a
// fresh home start. Does not plan; the caller decides when to plan.
position_t randomizeWorld(TableState& table) {
    // Seed once, or every run would replay the same sequence of tables.
    // CDFR_SIM_SEED replays one sequence, for comparing two planner versions.
    static const bool seeded = [] {
        const char* seed = std::getenv("CDFR_SIM_SEED");
        std::srand(seed != nullptr ? static_cast<unsigned>(std::strtoul(seed, nullptr, 10))
                                   : static_cast<unsigned>(std::time(nullptr)));
        return true;
    }();
    (void)seeded;

    // Quarries sit at their fixed game positions; randomise which ones have
    // already been taken (empty) and which still hold stones, so the obstacle
    // layout varies table to table.
    for (auto& w : table.wallZone) w.stone_count = 0;
    for (int i = 0; i < QUARRY_ZONE_COUNT; ++i) {
        table.quarry[i].pos = QUARRY_POSITION[i];
        table.quarry[i].idx = i;
        table.quarry[i].trustFactor = 1.0f;
        table.quarry[i].stone_count = (rand() % 2 == 0) ? 0 : 3; // taken or not
    }

    // Drop one loose stone somewhere on the table, away from the side walls.
    table.looseStoneCount = 1;
    table.looseStones[0].pos.x = randomRange(-600.0, 600.0);
    table.looseStones[0].pos.y = randomRange(-950.0, 950.0);
    table.looseStones[0].pos.a = randomRange(0.0, 180.0);
    table.looseStones[0].stone_count = 1;

    // The opponent is a 400 mm octagon, fed through the table state so the
    // display and the planner see the same position. It may sit on a stone.
    table.opponentPos.x = randomRange(-780.0, 780.0);
    table.opponentPos.y = randomRange(-1050.0, 1050.0);
    table.opponentPos.a = 0.0;

    // Give it a random drift so it keeps moving between plans.
    const double dir = randomRange(0.0, 2.0 * M_PI);
    opponentMotion.vx = std::cos(dir) * kOpponentSpeed;
    opponentMotion.vy = std::sin(dir) * kOpponentSpeed;

    // Push the fresh zones and opponent to the planner.
    pathfindSetup(table.quarry, QUARRY_ZONE_COUNT, table.looseStones, table.looseStoneCount,
                  table.wallZone, WALL_ZONE_COUNT);
    pathfindSetOpponent(table.opponentPos);

    // Start empty: the robot only gains stones by picking them up, so it never
    // spawns already holding a (rear) stone. The footprint and planned path grow
    // as it collects stones during the run.
    for (bool& g : simGrippers) g = false;
    pathfindSetGrippers(simGrippers);

    // Home start on the yellow (-y) side, clear of the side walls (a carried
    // stone reaches ~400 mm from the reference point) and of the corner zones
    // (|x| >= 450 at the ends).
    position_t home = {randomRange(-380.0, 380.0), -1000.0, randomRange(-180.0, 180.0)};
    return home;
}

// Candidate destinations: for every free gripper face and both approach sides,
// the pose that takes each quarry stone still on the table. Fills
// goalQuarry[]/goalFace[]/goalSide[] so the caller knows which quarry, gripper
// and side the chosen goal uses. Ranking all of them picks the best quarry and
// gripper to use, mirroring the actions. Loose stones are deliberately ignored:
// the simulation only targets quarries.
int buildGoals(const TableState& table, position_t goals[], int goalQuarry[], int goalFace[],
               int goalSide[], int maxGoals) {
    // A stone can be gripped from either of its two faces, and both sides are
    // offered to the planner: pathfindTakePose rejects the side that would put
    // the robot off the table (the outward side of a quarry against a wall), so
    // it costs no candidate slot. One goal per face/side pair per round, with the
    // quarry order rotated per pair, so the cap is spread evenly and neither a
    // pair nor a quarry is starved.
    int goalCount = 0;
    lastGoalAttempts = 0;
    lastGoalAccepted = 0;
    pathfindResetTakePoseRefusals();
    for (int round = 0; round < QUARRY_ZONE_COUNT && goalCount < maxGoals; ++round) {
        int pair = 0;
        for (int face = 0; face < PATHFIND_GRIPPER_COUNT && goalCount < maxGoals; ++face) {
            if (!pathfindGripperAvailable(face)) continue;
            for (int side = 0; side < 2 && goalCount < maxGoals; ++side, ++pair) {
                const int i = (round + pair) % QUARRY_ZONE_COUNT;
                if (table.quarry[i].stone_count <= 0) continue;
                position_t pose;
                ++lastGoalAttempts;
                if (!pathfindTakePose(face, table.quarry[i].pos, side, pose)) continue;
                ++lastGoalAccepted;
                goals[goalCount] = pose;
                goalQuarry[goalCount] = i;
                goalFace[goalCount] = face;
                goalSide[goalCount] = side;
                ++goalCount;
            }
        }
    }
    return goalCount;
}

// Take one stone from the quarry we just reached, using the gripper face whose
// take pose we arrived at. Keeps simGrippers and the planner in sync.
bool pickupStone(TableState& table) {
    const int q = planCache.chosenQuarry;
    const int face = planCache.chosenFace;
    if (q < 0 || q >= QUARRY_ZONE_COUNT || face < 0 || face >= PATHFIND_GRIPPER_COUNT) return false;
    quarry_t& stone = table.quarry[q];
    if (stone.stone_count <= 0 || simGrippers[face]) return false;
    // Remove the stone from the table: the quarry is now empty, so it stops
    // being an obstacle and its ring shows as taken.
    stone.stone_count = 0;
    simGrippers[face] = true;
    pathfindSetGrippers(simGrippers);
    const position_t& at = planCache.simStart;
    const double residual =
        std::hypot(at.x - planCache.chosenGoal.x, at.y - planCache.chosenGoal.y);
    LOG_INFO("Test: took the stone from quarry ", q, " with gripper ", face, " at (", int(at.x),
             ",", int(at.y), ",", int(at.a), ") off by ", residual, " mm, ",
             int(std::hypot(at.x - stone.pos.x, at.y - stone.pos.y)), " mm from the stone | grippers=",
             int(simGrippers[0]), int(simGrippers[1]), int(simGrippers[2]), int(simGrippers[3]),
             int(simGrippers[4]), int(simGrippers[5]));
    return true;
}

// One full multi-goal calculation from `start`, cached for the per-step
// re-anchor. Sets planCache.have = false when no goal is reachable.
//
// `keepCurrentUnlessBetter` is for the periodic re-rank: it keeps the cached
// path when the best alternative is not clearly cheaper than the target in hand.
void fullMultiPlan(const TableState& table, DriveControl& drive, position_t start,
                   bool keepCurrentUnlessBetter = false) {
    const int prevQuarry = planCache.chosenQuarry;
    const int prevFace = planCache.chosenFace;
    const int prevSide = planCache.chosenSide;
    const double prevCost = planCache.cost;
    const bool hadPlan = planCache.have;
    scenarioFinished = false;

    planCache.simStart = start; // remember the retry position on failure
    planCache.chosenQuarry = -1;
    planCache.chosenFace = -1;
    planCache.chosenSide = -1;
    position_t goals[PATHFIND_MAX_GOALS];
    int goalQuarry[PATHFIND_MAX_GOALS];
    int goalFace[PATHFIND_MAX_GOALS];
    int goalSide[PATHFIND_MAX_GOALS];
    const int goalCount =
        buildGoals(table, goals, goalQuarry, goalFace, goalSide, PATHFIND_MAX_GOALS);
    position_t goalStones[PATHFIND_MAX_GOALS];
    for (int i = 0; i < goalCount; ++i) goalStones[i] = table.quarry[goalQuarry[i]].pos;
    position_t path[PATHFIND_MAX_POINTS];
    double length = 0.0;
    int chosen = -1;
    const int count =
        pathfindBestExact(start, goals, goalStones, goalCount, path, length, chosen);
    if (count > 0) {
        const double cost = pathfindGoalCost(length, start.a, goals[chosen].a);
        const bool sameTarget = hadPlan && goalQuarry[chosen] == prevQuarry &&
                                goalFace[chosen] == prevFace && goalSide[chosen] == prevSide;
        if (keepCurrentUnlessBetter && hadPlan && !sameTarget && cost + kSwitchMarginMm >= prevCost) {
            // The alternative is not clearly better: stay on the path in hand.
            planCache.chosenQuarry = prevQuarry;
            planCache.chosenFace = prevFace;
            planCache.chosenSide = prevSide;
            return;
        }
        for (int i = 0; i < count; ++i) planCache.path[i] = path[i];
        planCache.count = count;
        planCache.chosen = chosen;
        planCache.chosenQuarry = goalQuarry[chosen];
        planCache.chosenFace = goalFace[chosen];
        planCache.chosenSide = goalSide[chosen];
        planCache.cost = cost;
        planCache.chosenGoal = goals[chosen];
        planCache.simStart = path[0];
        planCache.have = count >= 2;
        drive.target = planCache.chosenGoal;
        // A periodic re-rank is silent unless it actually changes the target.
        if (!keepCurrentUnlessBetter) {
            LOG_INFO("Test: full ", goalCount, "-goal plan -> quarry ", planCache.chosenQuarry,
                     " face ", planCache.chosenFace, " side ", planCache.chosenSide, " with ",
                     int(length), " mm");
        } else if (!sameTarget) {
            LOG_INFO("Test: re-ranked to quarry ", planCache.chosenQuarry, " face ",
                     planCache.chosenFace, " side ", planCache.chosenSide, " (was quarry ",
                     prevQuarry, " face ", prevFace, ")");
        }
    } else {
        planCache.have = false;
        // Do not keep pointing at the goal we could not plan to, or the arrival
        // check would immediately re-fire and spin instead of recovering.
        planCache.chosen = -1;
        // Nothing plannable. Two very different situations: no take pose exists at
        // all, or poses exist but none could be planned to.
        if (goalCount > 0) {
            int offTable = 0, unreachablePose = 0, blockedPose = 0;
            pathfindTakePoseRefusals(offTable, unreachablePose, blockedPose);
            LOG_WARNING("Test: no path to any of ", goalCount, " take poses (", lastGoalAccepted,
                        "/", lastGoalAttempts, " poses accepted: ", offTable, " off-table, ",
                        unreachablePose, " out-of-reach, ", blockedPose, " blocked by a stone, held ",
                        int(simGrippers[0]), int(simGrippers[1]), int(simGrippers[2]),
                        int(simGrippers[3]), int(simGrippers[4]), int(simGrippers[5]), ")");
        } else {
            int freeFaces = 0;
            for (int f = 0; f < PATHFIND_GRIPPER_COUNT; ++f) freeFaces += pathfindGripperAvailable(f);
            int stonesLeft = 0;
            for (int i = 0; i < QUARRY_ZONE_COUNT; ++i) stonesLeft += table.quarry[i].stone_count > 0;
            if (freeFaces == 0) {
                scenarioFinished = true;
                LOG_INFO("Test: all grippers loaded");
            } else if (stonesLeft == 0) {
                scenarioFinished = true;
                LOG_INFO("Test: no stone left in the quarries");
            } else {
                // Stones and free grippers remain, but no face can reach one right
                // now. Retry, then roll the world.
                int offTable = 0, unreachable = 0, blockedPose = 0;
                pathfindTakePoseRefusals(offTable, unreachable, blockedPose);
                LOG_WARNING("Test: no reachable take pose (", freeFaces, " free grippers, ",
                            stonesLeft, " stones left, ", lastGoalAccepted, "/", lastGoalAttempts,
                            " poses, ", offTable, " off-table, ", unreachable, " out-of-reach, ",
                            blockedPose, " blocked by a stone, held ",
                            int(simGrippers[0]), int(simGrippers[1]), int(simGrippers[2]),
                            int(simGrippers[3]), int(simGrippers[4]), int(simGrippers[5]), ")");
            }
        }
    }
}

double wrapDeg(double d) {
    while (d > 180.0) d -= 360.0;
    while (d < -180.0) d += 360.0;
    return d;
}

// Heading the plan asks for at arc length `s`, interpolated the short way round
// between waypoints. The DP stores one heading per sample, so this is what the
// robot should be facing at that point of the path.
double plannedHeadingAt(const position_t path[], int count, double s) {
    if (count <= 0) return 0.0;
    if (count == 1) return path[0].a;
    double acc = 0.0;
    for (int i = 1; i < count; ++i) {
        const double seg = std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
        if (acc + seg >= s || i == count - 1) {
            const double t = seg > 1e-9 ? std::max(0.0, std::min(1.0, (s - acc) / seg)) : 0.0;
            return wrapDeg(path[i - 1].a + wrapDeg(path[i].a - path[i - 1].a) * t);
        }
        acc += seg;
    }
    return path[count - 1].a;
}

double pathLength(const position_t path[], int count) {
    double total = 0.0;
    for (int i = 1; i < count; ++i)
        total += std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
    return total;
}

// The sim is only there once it sits on the planned pose, position and heading.
constexpr double kArriveMm = 1.0;
constexpr double kArriveDeg = 1.0;

bool arrivedAtTarget() {
    if (planCache.chosen < 0) return false;
    const double dx = planCache.simStart.x - planCache.chosenGoal.x;
    const double dy = planCache.simStart.y - planCache.chosenGoal.y;
    if (dx * dx + dy * dy > kArriveMm * kArriveMm) return false;
    return std::fabs(wrapDeg(planCache.simStart.a - planCache.chosenGoal.a)) <= kArriveDeg;
}

// Cheap per-step update: move the simulated robot along the cached path (with
// some sideways drift and a bounded heading change), nudge its position back
// onto the path, then re-plan only the remainder to the same goal with the
// heading DP — no visibility search. Sets planCache.have = false when it can no
// longer re-anchor (caller re-plans).
void reanchorStep(DriveControl& drive) {
    // Final approach: re-anchoring a near-zero-length remainder is infeasible for
    // the heading DP, so inside 80 mm drive straight onto the goal pose and turn
    // onto its heading, with no path projection or drift to fight. That is what
    // lands the robot exactly on the target instead of stopping a cm short.
    if (planCache.chosen >= 0) {
        const double gdx = planCache.chosenGoal.x - planCache.simStart.x;
        const double gdy = planCache.chosenGoal.y - planCache.simStart.y;
        const double gd = std::sqrt(gdx * gdx + gdy * gdy);
        if (gd < 80.0) {
            constexpr double kMaxTurnDeg = 6.0;
            position_t landing = planCache.simStart;
            const double step = std::min(8.0, gd);
            if (gd > 1e-9) {
                landing.x += gdx / gd * step;
                landing.y += gdy / gd * step;
            }
            const double turn = wrapDeg(planCache.chosenGoal.a - landing.a);
            landing.a = wrapDeg(landing.a + std::max(-kMaxTurnDeg, std::min(kMaxTurnDeg, turn)));
            drive.setCoordinates(landing);
            planCache.simStart = landing;
            drive.target = planCache.chosenGoal;
            return;
        }
    }

    if (planCache.count < 2) {
        // Nothing left to trim; keep the plan only if we are basically there
        // (the caller turns that into a fresh scenario), else re-plan.
        if (!arrivedAtTarget()) planCache.have = false;
        return;
    }

    position_t sim = planCache.simStart; // carries the simulated heading in .a
    const position_t next = planCache.path[1];
    double dx = next.x - sim.x, dy = next.y - sim.y;
    const double d = std::sqrt(dx * dx + dy * dy);
    double step = 0.0;
    if (d > 1e-6) {
        const double ux = dx / d, uy = dy / d;
        step = std::min(8.0, d);
        sim.x += ux * step;
        sim.y += uy * step;
        sim.x += -uy * 12.0; // perpendicular drift
        sim.y += ux * 12.0;
    }

    // Nudge the position onto the cached path, then turn at the rate the plan asks
    // for: the average rotation over the next 20 cm, applied per millimetre driven.
    // Chasing the heading of the *next waypoint* was wrong - the DP pins its first
    // sample to the current heading, so one waypoint ahead is almost the present
    // heading and the displayed rotation fell further behind the plan the faster
    // the plan turned. Averaging a window also smooths the 15 deg heading lattice.
    position_t snapped;
    double arc = 0.0;
    projectOntoPath(planCache.path, planCache.count, sim, snapped, &arc);
    constexpr double kRateWindowMm = 200.0;
    const double ahead = std::min(arc + kRateWindowMm, pathLength(planCache.path, planCache.count));
    const double window = std::max(1.0, ahead - arc);
    const double ratePerMm =
        wrapDeg(plannedHeadingAt(planCache.path, planCache.count, ahead) -
                plannedHeadingAt(planCache.path, planCache.count, arc)) /
        window;
    // Cap on the step: the heading DP allows at least 15 deg per 30 mm sample even
    // when carrying, i.e. 0.5 deg/mm, so the sim must be able to turn that fast or
    // it falls behind a plan it was given.
    constexpr double kMaxTurnRatePerMm = 15.0 / 30.0;
    const double maxTurn = kMaxTurnRatePerMm * step;
    const double turn = std::max(-maxTurn, std::min(maxTurn, ratePerMm * step));
    sim.a = wrapDeg(sim.a + turn);
    snapped.a = sim.a;
    drive.setCoordinates(snapped);

    position_t path[PATHFIND_MAX_POINTS];
    double length = 0.0;
    const int count = pathfindReanchor(snapped, planCache.path, planCache.count, path, length);
    if (count > 0) {
        for (int i = 0; i < count; ++i) planCache.path[i] = path[i];
        planCache.count = count;
        planCache.simStart = snapped; // keep x, y and the rotated heading
    } else {
        planCache.have = false; // cannot re-anchor: force a fresh full plan
    }
    drive.target = planCache.chosenGoal;
}

} // namespace

void Robot::runTests() {
    /*
        * Call test functions here.
        * They will be executed in loop until the program is stopped.
    */
    const unsigned long now = _millis();

    // The opponent keeps moving every step, whether the robot re-anchors or
    // replans, so the planner reacts to a dynamic obstacle.
    moveOpponentStep(table);

    if (firstPlan) {
        // First scenario: fresh world, plan from home.
        firstPlan = false;
        lastFullPlanMs = now;
        recoveryStartMs = 0;
        const position_t home = randomizeWorld(table);
        drive.setCoordinates(home);
        fullMultiPlan(table, drive, home);
        return;
    }

    // Arrived at the take pose: pick up that quarry's stone, then choose the
    // next best target in the same world (no re-roll). Checked before the
    // failure branch so arriving right at the goal still counts.
    if (arrivedAtTarget()) {
        pickupStone(table);
        lastFullPlanMs = now;
        recoveryStartMs = 0;
        fullMultiPlan(table, drive, drive.position);
        return;
    }

    if (scenarioFinished) {
        // Every gripper is loaded or every quarry is empty: nothing left to do.
        LOG_INFO("Test: scenario finished, new scenario");
        scenarioFinished = false;
        recoveryStartMs = 0;
        lastFullPlanMs = now;
        const position_t home = randomizeWorld(table);
        drive.setCoordinates(home);
        fullMultiPlan(table, drive, home);
        return;
    }

    if (!planCache.have) {
        // The current path was lost (e.g. the opponent moved into it). Try to
        // re-plan the best path to any quarry from where we are, in the same
        // world, for up to kRecoveryGiveUpMs before abandoning the scenario.
        if (recoveryStartMs == 0) {
            recoveryStartMs = now;
            LOG_INFO("Test: path lost, re-planning to any quarry");
        }
        if (now - lastRecoveryMs >= kRecoveryRetryMs) {
            lastRecoveryMs = now;
            fullMultiPlan(table, drive, drive.position);
        }
        if (planCache.have) {
            recoveryStartMs = 0;
            return;
        }
        if (now - recoveryStartMs >= kRecoveryGiveUpMs) {
            // Could not recover (e.g. a stone spawned on the robot): new world.
            LOG_INFO("Test: still blocked after ", int(kRecoveryGiveUpMs), " ms, new scenario");
            recoveryStartMs = 0;
            lastFullPlanMs = now;
            const position_t home = randomizeWorld(table);
            drive.setCoordinates(home);
            fullMultiPlan(table, drive, home);
        }
        return;
    }

    // Between full plans: cheap per-step nudge + recalc. Every kRerankPeriodMs,
    // re-rank every candidate from where the robot now is, keeping the target in
    // hand unless another quarry/gripper is clearly cheaper.
    if (now - lastFullPlanMs >= kRerankPeriodMs) {
        lastFullPlanMs = now;
        recoveryStartMs = 0;
        fullMultiPlan(table, drive, drive.position, /*keepCurrentUnlessBetter=*/true);
        return;
    }
    reanchorStep(drive);
}

void Robot::pollLidar() {
    static position_t opponentPos = OPPONENT_POS_UNKNOWN;
    const bool isDataValid = (fabs(drive.velocity.a) <= 45.0) ||
                             (position_distance(drive.position, opponentPos) < 1000);

    if (!sensor.lidar.getData())
        return;

    convertAngularToAxial(sensor.lidar.data, sensor.lidar.count, drive.position, 150);

    // Only update the opponent position if the robot is not moving too fast, to
    // avoid noise.
    const bool running = currentState == RobotState::Run || currentState == RobotState::Manual;
    if (isDataValid && position_opponentV2(sensor.lidar.data, sensor.lidar.count, drive.position, opponentPos) &&
        running &&
        // No match clock yet (startTime == 0): nothing to wait for. Otherwise
        // ignore the first second of the match to avoid false readings.
        (table.startTime == 0 || _millis() - table.startTime > 1000)) {
        table.opponentPos.x = opponentPos.x;
        table.opponentPos.y = opponentPos.y;
        opponentInAction(opponentPos);
    }

    pathfindSetup(table.quarry, QUARRY_ZONE_COUNT, table.looseStones, table.looseStoneCount,
                  table.wallZone, WALL_ZONE_COUNT);
    pathfindSetOpponent(table.opponentPos);
}

void Robot::pollMat() {
    // The mat background thread refreshes the table: only read the latest data,
    // without blocking the loop.
    MatTableData matData;
    mastStatus = sensor.mat.latest(matData);
    if (mastStatus)
        table.updateMapStatus(matData);
}

void Robot::opponentInAction(position_t /*position*/) {}

void to_json(json& j, const Robot& robot) {
    j = json{
        {"state", static_cast<int>(robot.state())},
        {"colorTeam", static_cast<int>(robot.colorTeam)},
        {"mastStatus", robot.mastStatus},
        {"calibrationAge", robot.calibrationAge}};
}
