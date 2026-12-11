#include "Robot.hpp"

#include <unistd.h>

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
const ActuatorFace::actuatorsIdx_t IDX_GATE1{
    .pumpIdx = PUMP_1_NUM,
    .electroIdx = {EV_7_NUM, -1, -1},
    .servoIdx = {SERVO_SPIN_1, SERVO_SPIN_2, -1}};
const ActuatorFace::actuatorsIdx_t IDX_GATE2{
    .pumpIdx = -1,
    .electroIdx = {-1, -1, -1},
    .servoIdx = {SERVO_SPIN_3, SERVO_SPIN_4, -1}};
} // namespace

Robot::Robot()
    : arduino(),
      sensor(arduino),
      drive(),
      actuators(arduino),
      wall1(IDX_WALL1, position_t{-70, 120, 120}, actuators),
      wall2(IDX_WALL2, position_t{0, 0, 0}, actuators),
      wall3(IDX_WALL3, position_t{0, 0, 0}, actuators),
      wall4(IDX_WALL4, position_t{0, 0, 0}, actuators),
      gate1(IDX_GATE1, position_t{-70, 120, 120}, actuators),
      gate2(IDX_GATE2, position_t{0, 0, 0}, actuators),
      table(*this),
      navigation(*this),
      actions(*this) {
    actuatorFaces[0] = &wall2;
    actuatorFaces[1] = &gate1;
}

Robot::~Robot() = default;

bool Robot::homeActuators() {
    actuators.homeActuators();
    bool allHomed = true;
    for (ActuatorFace* face : actuatorFaces) {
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
    pathfind_setup(table.quarry, QUARRY_ZONE_COUNT, table.wallZone, WALL_ZONE_COUNT);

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

        if (runTests())
            shouldExit = true;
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
    else if ((isTestMode || unitTestMode) && currentState != RobotState::Fin)
        nextState = RobotState::Test;

    isStateInit = false;
    if (currentState != nextState) {
        isStateInit = true;
        currentState = nextState;
    }

    return shouldExit;
}

namespace {

// ------------------------------------------------------
//                HARDWARE CHECKS (HIL)
// ------------------------------------------------------
// Read-only bench checks: the camera is started and its controls are written,
// the lidar motor is spun up to produce a scan, and both boards are queried.
// No actuator motion is commanded.

constexpr int FRAME_TIMEOUT_MS = 5000;
constexpr int LIDAR_TIMEOUT_MS = 5000;
constexpr int LIDAR_MIN_POINTS = 50;
constexpr double LIDAR_MAX_RANGE_MM = 12000.0;

int checkFailures = 0;

bool check(const char* name, bool ok) {
    if (ok) {
        LOG_GREEN_INFO("HIL PASS  ", name);
    } else {
        LOG_ERROR("HIL FAIL  ", name);
        checkFailures++;
    }
    return ok;
}

void skip(const char* name) {
    LOG_WARNING("HIL SKIP  ", name);
}

bool sameFloat(float a, float b) {
    return std::fabs(a - b) < 1e-5f;
}

bool waitForFrame(Cam& cam) {
    std::vector<uchar> jpeg;
    const unsigned long start = _millis();
    while (_millis() - start < FRAME_TIMEOUT_MS) {
        if (cam.getRawPreview(jpeg) && !jpeg.empty())
            return true;
        usleep(50 * 1000);
    }
    return false;
}

void testCamera(Cam& cam) {
    cam.start();
    if (!check("camera: a frame arrives", waitForFrame(cam)))
        return;

    // Write the three hardware controls, then check that the values read back
    // and that frames still arrive. The previous values are restored so the
    // bench is left as it was found.
    const float ev = cam.getExposureValue();
    const float contrast = cam.getContrast();
    const float brightness = cam.getBrightness();

    cam.setExposureValue(ev + 1.0f);
    cam.setContrast(contrast + 0.2f);
    cam.setBrightness(brightness + 0.1f);

    check("camera: exposure value round-trip", sameFloat(cam.getExposureValue(), ev + 1.0f));
    check("camera: contrast round-trip", sameFloat(cam.getContrast(), contrast + 0.2f));
    check("camera: brightness round-trip", sameFloat(cam.getBrightness(), brightness + 0.1f));
    check("camera: frames still arrive after a control change", waitForFrame(cam));

    cam.setExposureValue(ev);
    cam.setContrast(contrast);
    cam.setBrightness(brightness);
}

void testLidar(Lidar& lidar, bool lidarEnabled) {
    if (!lidarEnabled) {
        skip("lidar: not enabled on this target");
        return;
    }
    lidar.startSpin();

    bool gotScan = false;
    const unsigned long start = _millis();
    while (_millis() - start < LIDAR_TIMEOUT_MS) {
        if (lidar.getData() && lidar.count > 0) {
            gotScan = true;
            break;
        }
        usleep(50 * 1000);
    }
    lidar.stopSpin();

    if (!check("lidar: a scan arrives", gotScan))
        return;

    check("lidar: point count is not empty", lidar.count > 0 && lidar.count <= SIZEDATALIDAR);

    // Only the ranges the sensor can actually measure are meaningful; a bench
    // with little in view still yields a few of them.
    int plausible = 0;
    double shortest = LIDAR_MAX_RANGE_MM;
    double longest = 0.0;
    for (int i = 0; i < lidar.count; i++) {
        const double dist = lidar.data[i].dist;
        if (dist > 0.0 && dist <= LIDAR_MAX_RANGE_MM) {
            plausible++;
            if (dist < shortest) shortest = dist;
            if (dist > longest) longest = dist;
        }
    }
    LOG_INFO("HIL lidar: ", lidar.count, " points, ", plausible,
             " with a plausible range (", shortest, " .. ", longest, " mm)");

    check("lidar: enough plausible ranges", plausible >= LIDAR_MIN_POINTS);
    check("lidar: ranges are not all identical", longest > shortest);
}

void testI2c(Arduino& arduino, DriveControl& drive, bool emulatingI2c) {
    if (emulatingI2c) {
        skip("i2c: boards are emulated on this target");
        return;
    }

    // Arduino board: read-only queries, nothing is commanded to move.
    bool sensor = false;
    check("i2c: arduino answers (sensor read)", arduino.readSensor(BUTTON_SENSOR_NUM, sensor));

    int32_t stepper = 0;
    check("i2c: arduino answers (stepper read)", arduino.getStepper(stepper, STEPPER_NUM_2));

    int servo = 0;
    check("i2c: arduino answers (servo read)", arduino.getServo(SERVO_CLAW_CLOSE_1, servo));

    // Drive board: update() reads the motion and the target over I2C.
    drive.update();
    LOG_INFO("HIL drive: position (", drive.position.x, ", ", drive.position.y, ", ",
             drive.position.a, ")");
    check("i2c: drive board answers (motion read)",
          std::isfinite(drive.position.x) && std::isfinite(drive.position.y) &&
              std::isfinite(drive.position.a));
}

} // namespace

bool Robot::runTests() {
    // TEST is also the host API-test state, which runs no hardware checks.
    if (!unitTestMode)
        return false;

    static bool alreadyRun = false;
    if (alreadyRun)
        return false;
    alreadyRun = true;

    LOG_GREEN_INFO("===== HIL hardware checks =====");
    testCamera(sensor.cam);
    testLidar(sensor.lidar, isLidarEnabled);
    testI2c(arduino, drive, isEmulatingI2C);
    LOG_GREEN_INFO("===== HIL hardware checks done: ", checkFailures, " failure(s) =====");

    // shutting down stops the camera and the lidar for us.
    return true;
}

void Robot::pollLidar() {
    static position_t opponentPos = OPPONENT_POS_UNKNOWN;
    const bool isDataValid = (fabs(drive.velocity.a) <= 45.0) ||
                             (position_distance(drive.position, opponentPos) < 1000);

    if (!sensor.lidar.getData())
        return;

    convertAngularToAxial(sensor.lidar.data, sensor.lidar.count, drive.position, 150);
    pathfind_fill_lidar(&sensor.lidar, table.quarry, QUARRY_ZONE_COUNT, table.wallZone, WALL_ZONE_COUNT);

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
