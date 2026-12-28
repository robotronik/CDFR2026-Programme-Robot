#pragma once

#include <memory>
#include <unistd.h>
#include "defs/structs.hpp"
#include "defs/constante.h"
#include "i2c/Arduino.hpp"

#define SIZEDATALIDAR 15000

class RpLidar;

class Lidar {
    public:
        Lidar(Arduino& arduino);
        ~Lidar();

        lidarAnalize_t data[SIZEDATALIDAR];
        int count = 0;

        bool setup(const char* serialPort, int baudrate);

        bool getData();

        void startSpin();
        void stopSpin();

        void Stop(void);
        void Delete();

    private:
        bool isSpinning = false;
        std::unique_ptr<RpLidar> driver;
        Arduino& arduino;
};

static inline void delay(unsigned int ms) {
    usleep(ms * 1000);
}