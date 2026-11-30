#pragma once

#include <unistd.h>
#include <rplidar.h>
#include "defs/structs.hpp"
#include "defs/constante.h"
#include "i2c/Arduino.hpp"

#define SIZEDATALIDAR 15000


// TODO: don't pull the whole `sl` namespace into this public header; qualify
// the rplidar types or move the using-directive into Lidar.cpp.
using namespace sl;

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
    bool isSpinning;
    ILidarDriver* drv;
    Arduino& arduino;
};

static inline void delay(sl_word_size_t ms){
    while (ms>=1000){
        usleep(1000*1000);
        ms-=1000;
    };
    if (ms!=0)
        usleep(ms*1000);
}