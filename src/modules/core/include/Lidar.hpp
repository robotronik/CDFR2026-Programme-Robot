#pragma once

#include <atomic>
#include <mutex>
#include <thread>
#include <unistd.h>
#include "defs/structs.hpp"
#include "defs/constante.h"
#include "i2c/Arduino.hpp"
#include "lidar/LidarDriver.hpp"

#define SIZEDATALIDAR 15000

class TableState;

// Owns the lidar link and a worker thread that reads scans and runs the analysis
// (cartesian conversion and opponent detection). The main loop only fetches the
// latest scan.
class Lidar {
    public:
        Lidar(Arduino& arduino, TableState& table);
        ~Lidar();

        Lidar(const Lidar&) = delete;
        Lidar& operator=(const Lidar&) = delete;

        lidarAnalize_t data[SIZEDATALIDAR];
        int count = 0;

        bool setup();

        // Robot pose and velocity used by the worker thread to place the scan on
        // the table and validate the opponent detection.
        void setRobotMotion(position_t position, position_t velocity);

        // Copies the latest analysed scan into data/count; true if a new one arrived.
        bool getData();

        void startSpin();
        void stopSpin();

        void Stop(void);
        void Delete();

    private:
        void startWorker();
        void stopWorker();
        void workerLoop();
        void resetSnapshot();

        bool isSpinning = false;
        bool isReady = false;
        LidarDriver driver;
        Arduino& arduino;
        TableState& table;

        std::atomic<bool> running{false};
        std::thread worker;
        mutable std::mutex mutex;
        position_t robotPose = {0.0, 0.0, 0.0};
        position_t robotVelocity = {0.0, 0.0, 0.0};
        lidarAnalize_t latestData[LIDAR_MAX_SCAN_POINTS];
        int latestCount = 0;
        unsigned long long scanSequence = 0;
        unsigned long long consumedSequence = 0;
};

static inline void delay(unsigned int ms) {
    usleep(ms * 1000);
}
