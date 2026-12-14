#pragma once

#include "defs/structs.hpp"
#include "defs/constante.h"
#include "i2c/Arduino.hpp"

#define SIZEDATALIDAR 15000

namespace sl {
class ILidarDriver;
}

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
    sl::ILidarDriver* drv;
    Arduino& arduino;
};
