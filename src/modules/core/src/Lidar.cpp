#include "Lidar.hpp"

#include "Robot.hpp"
#include "lidar/lidarAnalize.hpp"
#include "utils/logger.hpp"

#include <cmath>

namespace {

constexpr int LIDAR_TABLE_NARROW_MM = 150;
constexpr double MAX_ANGULAR_VELOCITY_DEG = 45.0;
constexpr double OPPONENT_CLOSE_DISTANCE_MM = 1000.0;

} // namespace

Lidar::Lidar(Robot& robotRef)
    : robot(robotRef) {
}

Lidar::~Lidar() {
    Stop();
}

bool Lidar::setup() {
    Delete();

    if (!driver.open()) {
        LOG_ERROR("Error, cannot open the lidar");
        Delete();
        return false;
    }

    driver.logInfo();

    if (!driver.startScan()) {
        LOG_ERROR("Error, cannot start the lidar scan");
        Delete();
        return false;
    }

    isReady = true;
    return true;
}

void Lidar::Stop(void) {
    stopSpin();
    driver.stop();
    Delete();
}

void Lidar::Delete() {
    driver.close();
    isReady = false;
    count = 0;
    lastOpponent = OPPONENT_POS_UNKNOWN;
}

void Lidar::startSpin() {
    robot.arduino.SetLidarPWM(150);
    isSpinning = true;
}

void Lidar::stopSpin() {
    robot.arduino.SetLidarPWM(0);
    isSpinning = false;
}

void Lidar::poll() {
    if (!isReady) return;
    if (!isSpinning) startSpin();

    lidarScan_t scan;
    if (!driver.readScan(scan)) return;

    count = scan.count;
    if (count > SIZEDATALIDAR) count = SIZEDATALIDAR;
    for (int i = 0; i < count; i++) {
        data[i].onTable = 0;
        data[i].dist = scan.points[i].dist;
        data[i].angle = scan.points[i].angle;
    }

    position_t position = robot.drive.position;
    position_t velocity = robot.drive.velocity;
    for (int i = 0; i < count; i++) {
        position_t pointPosition = position;
        if (enableCorrection) {
            double dt = scan.points[i].timeOffsetMs / 1000.0;
            pointPosition.x += velocity.x * dt;
            pointPosition.y += velocity.y * dt;
            pointPosition.a += velocity.a * dt;
        }
        convertAngularToAxial(&data[i], 1, pointPosition, LIDAR_TABLE_NARROW_MM);
    }

    position_t opponent = {0.0, 0.0, 0.0};
    bool hasOpponent = position_opponentV2(data, count, position, opponent);

    // Ignore samples taken while turning fast unless the robot is close to the
    // last accepted opponent position. The velocity will also drive motion
    // compensation in the future.
    const bool isDataValid = hasOpponent &&
                             ((fabs(velocity.a) <= MAX_ANGULAR_VELOCITY_DEG) ||
                              (position_distance(position, lastOpponent) < OPPONENT_CLOSE_DISTANCE_MM));
    const bool running = robot.state() == RobotState::Run || robot.state() == RobotState::Manual;
    // No match clock yet (startTime == 0): nothing to wait for. Otherwise ignore
    // the first second of the match to avoid false readings.
    const bool acceptOpponent = running && (robot.table.startTime == 0 || _millis() - robot.table.startTime > 1000);

    if (isDataValid && acceptOpponent) {
        lastOpponent = opponent;
        robot.table.updateOpponentFromLidar(opponent);
    }
}
