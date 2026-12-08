#include "defs/constante.h"
#include "ActuatorsControl.hpp"
#include "i2c/Arduino.hpp"
#include "utils/logger.hpp"

ActuatorsControl::ActuatorsControl(Arduino& arduino)
    : arduino(arduino) {
    for (int i = 0; i < SERVO_COUNT; i++)
        lastServoTarget[i] = -1;
}

// ------------------------------------------------------
//                   SERVO CONTROL
// ------------------------------------------------------

// Servo control
bool ActuatorsControl::moveServoAndWait(int servo, int target, int speed) {
    int s = -1;

    if (servo < 1 || servo > SERVO_COUNT) {
        LOG_WARNING("Invalid servo id: ", servo);
        return true;
    }

    int index = servo - 1;
    if (lastServoTarget[index] != target) {
        if (speed != 0)
            arduino.moveServoSpeed(servo, target, speed);
        else
            arduino.moveServo(servo, target);
        lastServoTarget[index] = target;
    }

    if (!arduino.getServo(servo, s)) return false;

    return s == target;
}

// ------------------------------------------------------
//                  PUMP CONTROL
// ------------------------------------------------------

bool ActuatorsControl::setPumpState(bool state, int pumpIdx) {
    if (pumpIdx <= 0) return true;
    return arduino.writeSensor(pumpIdx, state);
}

bool ActuatorsControl::setElectroState(bool state, int electroIdx) {
    if (electroIdx <= 0) return true;
    return arduino.writeSensor(electroIdx, state);
}
// ------------------------------------------------------
//                   STEPPER CONTROL
// ------------------------------------------------------

// Example of stepper control
// Moves the platforms elevator to a predefined level
// 0:startpos, 1:lowest, 2:Banner, 3:highest
bool ActuatorsControl::moveColumnsElevator(int level) {
    static int previousLevel = -1;

    int target = 0;
    switch (level) {
    case 0:
        target = 0;
        break;
    case 1:
        target = 6000;
        break;
    case 2:
        target = 8000;
        break;
    case 3:
        target = 20000;
        break;
    }
    if (previousLevel != level) {
        previousLevel = level;
        arduino.moveStepper(target, STEPPER_NUM_2);
    }
    int32_t currentValue;
    if (!arduino.getStepper(currentValue, STEPPER_NUM_2)) return false; // TODO Might need to change this (throw error)
    return (currentValue == target);
}

// ------------------------------------------------------
//                GLOBAL SET/RES CONTROL
// ------------------------------------------------------

// Returns true if actuators are home
bool ActuatorsControl::homeActuators() {
    return true; // add specific home if needed proper home is done in the different faces
}

void ActuatorsControl::enableActuators() {
    for (int i = 0; i < 4; i++) {
        arduino.enableStepper(i);
    }
    arduino.enableServos();
}

void ActuatorsControl::disableActuators() {
    arduino.stopMotorDC();
    for (int i = 0; i < 4; i++) {
        arduino.disableStepper(i);
    }
    setPumpState(false, PUMP_1_NUM);
    arduino.disableServos();
}

// ------------------------------------------------------
//                   Walls CONTROL
// ------------------------------------------------------

bool Wall::home() {
    disableElectro(-1);
    actuator.setPumpState(false, idx.pumpIdx);
    return deployBackGripper(false);
}

bool ActuatorFace::releaseStone(int index) {
    if (!enableElectro(index) || !actuator.setPumpState(false, idx.pumpIdx))
        return false;
    clearStones();
    return true;
}

bool ActuatorFace::grabStone() {
    return disableElectro(-1) && actuator.setPumpState(true, idx.pumpIdx);
}

bool ActuatorFace::enableElectro(int index) {
    if (index < 0 || index >= 3) {
        LOG_ERROR("Invalid electrovalve index: ", index);
        return false;
    }
    return actuator.setElectroState(true, idx.electroIdx[index]);
}

bool ActuatorFace::disableElectro(int index) {
    if (index < -1 || index >= 3) {
        LOG_ERROR("Invalid electrovalve index: ", index);
        return false;
    }
    if (index >= 0)
        return actuator.setElectroState(false, idx.electroIdx[index]);

    bool success = true;
    for (int i = 0; i < 3; i++) {
        const bool disabled = actuator.setElectroState(false, idx.electroIdx[i]);
        success = disabled && success;
    }
    return success;
}

bool ActuatorFace::deployBackGripper(bool state) {
    return actuator.moveServoAndWait(idx.servoIdx[0], state ? 0 : 120, 360);
}
// ------------------------------------------------------
//                   Towers CONTROL
// ------------------------------------------------------

bool Tower::home() {
    disableElectro(-1);
    actuator.setPumpState(false, idx.pumpIdx);
    return rotate(0);
}

bool ActuatorFace::dropStone(int index) {
    if (index < 0 || index >= 3) {
        LOG_ERROR("Invalid stone index: ", index);
        return false;
    }
    if (!actuator.setElectroState(true, idx.electroIdx[index])) 
        return false;
    setStone(index, false);
    if (!hasAnyStone()) 
        return actuator.setPumpState(false, idx.pumpIdx);
    return true;
}

bool ActuatorFace::rotate(int position) {
    constexpr int ROTATION_SPEED = 50;
    constexpr int ANGLES[3] = {180, // Position 0 : Initial position
                               90,  // Position 1 : Tower Position
                               0};  // Position 2 : Graal Position

    if (position < 0 || position > 2) {
        LOG_ERROR("Invalid tower position: ", position);
        return false;
    }

    if (position == 0) {
        rotateSequenceStep = 0;
        const bool armDone = MinPositionArmTower(0);
        const bool rotationDone = actuator.moveServoAndWait(idx.servoIdx[0], ANGLES[0], ROTATION_SPEED);
        return armDone && rotationDone;
    }

    if (position == 2) {
        rotateSequenceStep = 0;
        return actuator.moveServoAndWait(idx.servoIdx[0], ANGLES[2], ROTATION_SPEED);
    }

    switch (rotateSequenceStep) {
    case 0:
        if (!MinPositionArmTower(2)) return false;
        rotateSequenceStep = 1;
        return false;
    case 1:
        if (!actuator.moveServoAndWait(idx.servoIdx[0], ANGLES[1], ROTATION_SPEED)) return false;
        rotateSequenceStep = 2;
        return false;
    case 2:
        if (!MinPositionArmTower(0)) return false;
        rotateSequenceStep = 0;
        return true;
    default:
        LOG_ERROR("Invalid rotation sequence step: ", rotateSequenceStep);
        rotateSequenceStep = 0;
        return false;
    }
}

// ------------------------------------------------------
//                   Gate CONTROL
// ------------------------------------------------------

bool Gate::home() {
    disableElectro(-1);
    actuator.setPumpState(false, idx.pumpIdx);
    bool a = rotate(0);
    bool b = flipBlock(0);
    return a && b;
}

bool Gate::flipBlock(int position) {
    constexpr int ANGLES[3] = {100, // Position 0 : Initial position
                               50,  // Position 1 : Gate Position
                               20};  // Position 2 : Graal Position

    if (position < 0 || position > 2) {
        LOG_ERROR("Invalid gate block flip position: ", position);
        return false;
    }

    return actuator.moveServoAndWait(idx.servoIdx[1], ANGLES[position], 360);
}

bool ActuatorFace::MinPositionArmTower(int position) {
    constexpr int POSITIONS[3] = {10,  // Position 0 : Min position
                                  90, // Position 1 : Middle Position
                                  180}; // Position 2 : Max Position
    
    if (position < 0 || position > 2) {
        LOG_ERROR("Invalid gate arm position: ", position);
        return false;
    }

    return actuator.moveServoAndWait(idx.servoIdx[2], POSITIONS[position], 360);
}
