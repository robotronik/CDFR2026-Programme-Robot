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
    return arduino.setPump(pumpIdx, state);
}

bool ActuatorsControl::setElectroState(bool state, int electroIdx) {
    if (electroIdx <= 0) return true;
    return arduino.setElectro(electroIdx, state);
}

// ------------------------------------------------------
//                GLOBAL SET/RES CONTROL
// ------------------------------------------------------

// Returns true if actuators are home
bool ActuatorsControl::homeActuators() {
    return true; // add specific home if needed proper home is done in the different faces
}

void ActuatorsControl::enableActuators() {
    arduino.enablePower();
}

void ActuatorsControl::disableActuators() {
    for (int i = 1; i <= PUMP_COUNT; i++) {
        setPumpState(false, i);
    }
    for (int i = 1; i <= EV_COUNT; i++) {
        setElectroState(false, i);
    }
    arduino.disablePower();
}

// ------------------------------------------------------
//                   Walls CONTROL
// ------------------------------------------------------

bool Wall::home() {
    disableElectro();
    actuator.setPumpState(false, idx.pumpIdx);
    return deployBackGripper(false);
}

bool ActuatorFace::releaseStone() {
    if (!enableElectro() || !actuator.setPumpState(false, idx.pumpIdx)) 
        return false;
    clearStones();
    return true;
}

bool ActuatorFace::grabStone() {
    return disableElectro() && actuator.setPumpState(true, idx.pumpIdx);
}

bool ActuatorFace::enableElectro() {
    return actuator.setElectroState(true, idx.electroIdx[0]);
}

bool ActuatorFace::disableElectro() {
    return actuator.setElectroState(false, idx.electroIdx[0]);
}

bool ActuatorFace::deployBackGripper(bool state) {
    return actuator.moveServoAndWait(idx.servoIdx[0], state ? 0 : 120, 360);
}
// ------------------------------------------------------
//                   Towers CONTROL
// ------------------------------------------------------

bool Tower::home() {
    disableElectro();
    actuator.setPumpState(false, idx.pumpIdx);
    return rotate(0);
}

bool ActuatorFace::dropStone(int index) {
    if (!actuator.setElectroState(true, idx.electroIdx[index])) 
        return false;
    setStone(index, false);
    if (!hasAnyStone()) 
        actuator.setPumpState(false, idx.pumpIdx);
    bool ok = true;
    for (int i = 0; i < 3; i++)
        ok = actuator.setElectroState(false, idx.electroIdx[i]) && ok;
    return ok;
}

bool ActuatorFace::rotate(int position) {
    constexpr int ANGLES[3] = {180, // Position 0 : Initial position
                               90,  // Position 1 : Tower Position
                               0};  // Position 2 : Gate Position

    if (position < 0 || position > 2) {
        LOG_ERROR("Invalid tower position: ", position);
        return false;
    }

    return actuator.moveServoAndWait(idx.servoIdx[0], ANGLES[position], 50);
}

// ------------------------------------------------------
//                   Gate CONTROL
// ------------------------------------------------------

bool Gate::home() {
    disableElectro();
    actuator.setPumpState(false, idx.pumpIdx);
    bool a = rotate(0);
    bool b = flipBlock(0);
    return a && b;
}

bool Gate::flipBlock(int position) {
    constexpr int ANGLES[3] = {90, // Position 0 : Initial position
                               60,  // Position 1 : Gate Position
                               20};  // Position 2 : Graal Position

    if (position < 0 || position > 2) {
        LOG_ERROR("Invalid gate block flip position: ", position);
        return false;
    }

    return actuator.moveServoAndWait(idx.servoIdx[1], ANGLES[position], 360);
}
