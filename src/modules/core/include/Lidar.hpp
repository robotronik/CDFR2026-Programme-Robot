#pragma once

#include <unistd.h>
#include "defs/constante.h"
#include "defs/structs.hpp"
#include "lidar/LidarDriver.hpp"

#define SIZEDATALIDAR LIDAR_MAX_SCAN_POINTS

class Robot;

// Owns the lidar link and runs the scan analysis on the main thread. poll() is
// non-blocking: it drains pending data, keeps the newest complete scan and
// publishes it in data/count.
class Lidar {
    public:
        Lidar(Robot& robot);
        ~Lidar();

        Lidar(const Lidar&) = delete;
        Lidar& operator=(const Lidar&) = delete;

        lidarAnalize_t data[SIZEDATALIDAR];
        int count = 0;
        bool enableCorrection = true;

        bool setup();
        void poll();

        void startSpin();
        void stopSpin();

        void Stop(void);
        void Delete();

    private:
        bool isSpinning = false;
        bool isReady = false;
        LidarDriver driver;
        Robot& robot;
        position_t lastOpponent = OPPONENT_POS_UNKNOWN;
};

static inline void delay(unsigned int ms) {
    usleep(ms * 1000);
}
