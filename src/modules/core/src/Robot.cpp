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

    // Test mode drives the simulated grippers itself; the real robot mirrors the
    // stones the actuator faces actually hold so the display shows them.
    if (!isTestMode)
        syncPathfindGrippers();
}

void Robot::syncPathfindGrippers() {
    // Order matches pathfind's kGrippers: wall1-4 then gate1-2.
    const bool held[PATHFIND_GRIPPER_COUNT] = {
        wall1.hasAnyStone(), wall2.hasAnyStone(), wall3.hasAnyStone(),
        wall4.hasAnyStone(), gate1.hasAnyStone(), gate2.hasAnyStone(),
    };
    pathfindSetGrippers(held);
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


void Robot::runTests() {
    /*
        * Call test functions here.
        * They will be executed in loop until the program is stopped.
    */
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
