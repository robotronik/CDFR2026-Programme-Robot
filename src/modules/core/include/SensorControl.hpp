#pragma once

#include "lidar/Lidar.hpp"
#include "mat/mat.hpp"
#include "vision/Cam.hpp"

class Arduino;

class SensorControl {
    private:
        Arduino* arduino_;

    public:
        explicit SensorControl(Arduino* arduino);

        bool readButtonSensor();
        bool readLatchSensor();
        bool readLimitSwitchBottom();
        bool readLimitSwitchTop();

        Lidar lidar;
        Cam cam;
        Mat mat;
};
