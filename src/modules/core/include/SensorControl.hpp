#pragma once

#include "lidar/Lidar.hpp"
#include "mat/Mat.hpp"
#include "vision/Cam.hpp"

class Arduino;

class SensorControl {
    private:
        Arduino& arduino_;

    public:
        explicit SensorControl(Arduino& arduino);

        // Selects and configures the camera (see Cam::init).
        void init();

        bool readButtonSensor();
        bool readLatchSensor();
        bool readLimitSwitchBottom();
        bool readLimitSwitchTop();

        Lidar lidar;
        Cam cam;
        Mat mat;
};
