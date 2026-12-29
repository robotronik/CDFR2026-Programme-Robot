#include "SensorControl.hpp"
#include "defs/constante.h"
#include "Robot.hpp"
#include "i2c/Arduino.hpp"

SensorControl::SensorControl(Robot& robot)
    : arduino_(robot.arduino),
      lidar(robot),
      cam(),
      mat() {
}

void SensorControl::init() {
#ifndef EMULATE_CAM
    cam.init(0, "data/OV9281_1280_800.yaml", "data/FieldBW.png");
#else
    cam.init(-1, "", "");
#endif
}

// ------------------------------------------------------
//                    INPUT SENSOR
// ------------------------------------------------------

// Returns true if button sensor was high for the last N calls
bool SensorControl::readButtonSensor() {
    static int count = 0;
    bool state;
    if (!arduino_.readSensor(BUTTON_SENSOR_NUM, state)) return false;
    if (state)
        count++;
    else
        count = 0;
    return (count >= 5);
}

// Returns true if the latch sensor is disconnected
bool SensorControl::readLatchSensor() {
    static int count = 0;
    static bool prev_state = false;
    bool state;
    if (!arduino_.readSensor(LATCH_SENSOR_NUM, state)) return prev_state;
    if (!state)
        count++;
    else
        count = 0;
    prev_state = state;
    return (count >= 5);
}

bool SensorControl::readLimitSwitchBottom() {
    bool state;
    if (!arduino_.readSensor(LS_BOTTOM_NUM, state)) return false;
    return state;
}

bool SensorControl::readLimitSwitchTop() {
    bool state;
    if (!arduino_.readSensor(LS_TOP_NUM, state)) return false;
    return state;
}
