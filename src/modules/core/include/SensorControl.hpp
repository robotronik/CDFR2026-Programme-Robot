#pragma once

#include "Lidar.hpp"
#include "mat/Mat.hpp"
#include "vision/Cam.hpp"

class Arduino;
class TableState;

class SensorControl {
    private:
        Arduino& arduino_;

    public:
        SensorControl(Arduino& arduino, TableState& table);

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
