#include "Lidar.hpp"

#include "TableState.hpp"
#include "lidar/lidarAnalize.hpp"
#include "utils/logger.hpp"

#include <cmath>

namespace {

constexpr int SCAN_READ_TIMEOUT_MS = 20;
constexpr int SCAN_IDLE_SLEEP_MS = 1;
constexpr int LIDAR_TABLE_NARROW_MM = 150;
constexpr double MAX_ANGULAR_VELOCITY_DEG = 45.0;
constexpr double OPPONENT_CLOSE_DISTANCE_MM = 1000.0;

} // namespace

Lidar::Lidar(Arduino& arduinoRef, TableState& tableRef)
    : arduino(arduinoRef),
      table(tableRef) {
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
    stopWorker();
    driver.close();
    isReady = false;
    resetSnapshot();
}

void Lidar::startSpin() {
    arduino.SetLidarPWM(150);
    isSpinning = true;
    startWorker();
}

void Lidar::stopSpin() {
    stopWorker();
    arduino.SetLidarPWM(0);
    isSpinning = false;
}

void Lidar::setRobotMotion(position_t position, position_t velocity) {
    std::lock_guard<std::mutex> lock(mutex);
    robotPose = position;
    robotVelocity = velocity;
}

void Lidar::startWorker() {
    if (!isReady) return;
    if (worker.joinable()) {
        if (running.load()) return;
        worker.join();
    }
    running.store(true);
    worker = std::thread(&Lidar::workerLoop, this);
}

void Lidar::stopWorker() {
    running.store(false);
    if (worker.joinable()) {
        worker.join();
    }
}

void Lidar::workerLoop() {
    lidarScan_t points;
    lidarAnalize_t scan[LIDAR_MAX_SCAN_POINTS];
    position_t lastOpponent = OPPONENT_POS_UNKNOWN;

    while (running.load()) {
        if (!driver.readScan(points, SCAN_READ_TIMEOUT_MS)) {
            usleep(SCAN_IDLE_SLEEP_MS * 1000);
            continue;
        }

        int pointCount = points.count;
        if (pointCount > LIDAR_MAX_SCAN_POINTS) pointCount = LIDAR_MAX_SCAN_POINTS;
        for (int i = 0; i < pointCount; i++) {
            scan[i].onTable = 0;
            scan[i].dist = points.points[i].dist;
            scan[i].angle = points.points[i].angle;
        }

        position_t pose;
        position_t velocity;
        {
            std::lock_guard<std::mutex> lock(mutex);
            pose = robotPose;
            velocity = robotVelocity;
        }

        bool hasOpp = false;
        position_t opponent = {0.0, 0.0, 0.0};
        if (pointCount > 0) {
            convertAngularToAxial(scan, pointCount, pose, LIDAR_TABLE_NARROW_MM);
            hasOpp = position_opponentV2(scan, pointCount, pose, opponent);
        }

        {
            std::lock_guard<std::mutex> lock(mutex);
            latestCount = pointCount;
            for (int i = 0; i < pointCount; i++)
                latestData[i] = scan[i];
            scanSequence++;
        }

        // Ignore samples taken while turning fast unless the opponent is close
        // to the last accepted position. The velocity will also drive motion
        // compensation in the future.
        const bool isDataValid = hasOpp && ((fabs(velocity.a) <= MAX_ANGULAR_VELOCITY_DEG) ||
                                            (position_distance(pose, lastOpponent) < OPPONENT_CLOSE_DISTANCE_MM));
        if (isDataValid) {
            lastOpponent = opponent;
            table.updateOpponentFromLidar(opponent);
        }
    }
}

void Lidar::resetSnapshot() {
    std::lock_guard<std::mutex> lock(mutex);
    latestCount = 0;
    scanSequence = 0;
    consumedSequence = 0;
    count = 0;
}

bool Lidar::getData() {
    if (!isReady) return false;
    if (!isSpinning) startSpin();

    std::lock_guard<std::mutex> lock(mutex);
    if (scanSequence == consumedSequence) return false;
    consumedSequence = scanSequence;

    count = latestCount;
    if (count > SIZEDATALIDAR) count = SIZEDATALIDAR;
    for (int i = 0; i < count; i++) {
        data[i] = latestData[i];
    }
    return true;
}
