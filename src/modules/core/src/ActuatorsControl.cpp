#include "defs/constante.h"
#include "ActuatorsControl.hpp"
#include "i2c/Arduino.hpp"
#include "utils/logger.hpp"
#include "utils/utils.h"
#include <math.h>

#define MIN(a, b) (((a) < (b)) ? (a) : (b))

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

bool ActuatorsControl::deployBackGripper(bool state) {
    return moveServoAndWait(SERVO_CLAW_CLOSE_1, state ? 0 : 120, 360);
}

// ------------------------------------------------------
//                  PUMP CONTROL
// ------------------------------------------------------

void ActuatorsControl::setPumpState(bool state, int pumpIdx) {
    if (pumpIdx <= 0) return;
    arduino.writeSensor(pumpIdx, state);
}

void ActuatorsControl::setElectroState(bool state, int electroIdx) {
    if (electroIdx <= 0) return;
    arduino.writeSensor(electroIdx, state);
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
    return deployBackGripper(false);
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
//                   Faces Control
// ------------------------------------------------------

bool Wall::home() {
    disableAllElectro();
    actuators.setPumpState(false, idx.pumpIdx);
    return true;
}

bool ActuatorFace::releaseStone(int index) {
    if (!enableElectro(index)) return false;
    actuators.setPumpState(false, idx.pumpIdx);
    clearStones();
    return true;
}

bool ActuatorFace::grabStone() {
    disableAllElectro();
    actuators.setPumpState(true, idx.pumpIdx);
    return true;
}

bool ActuatorFace::enableElectro(int index) {
    if (index < 0 || index >= 3) {
        LOG_ERROR("Invalid electrovalve index: ", index);
        return false;
    }
    actuators.setElectroState(true, idx.electroIdx[index]);
    return true;
}

bool ActuatorFace::disableElectro(int index) {
    if (index < 0 || index >= 3) {
        LOG_ERROR("Invalid electrovalve index: ", index);
        return false;
    }
    actuators.setElectroState(false, idx.electroIdx[index]);
    return true;
}

bool ActuatorFace::enableAllElectro() {
    for (int i = 0; i < 3; i++)
        actuators.setElectroState(true, idx.electroIdx[i]);
    return true;
}

bool ActuatorFace::disableAllElectro() {
    for (int i = 0; i < 3; i++)
        actuators.setElectroState(false, idx.electroIdx[i]);
    return true;
}

bool Tower::home() {
    disableAllElectro();
    actuators.setPumpState(false, idx.pumpIdx);
    return rotate(0);
}

bool ActuatorFace::dropStone(int index) {
    if (index < 0 || index >= 3) {
        LOG_INFO("Invalid stone index: ", index);
        return false;
    }
    actuators.setElectroState(true, idx.electroIdx[index]);
    setStone(index, false);
    if (!hasAnyStone())
        actuators.setPumpState(false, idx.pumpIdx);
    return true;
}

// Release the three carried stones at the same time: first state opens the
// electrovalves, the second one closes them once the release time is over.
bool ActuatorFace::dropAllStonesAndWait() {
    if (dropAllStep == 0) {
        dropStone(0);
        dropStone(1);
        dropStone(2);
        dropAllStartTime = _millis();
        dropAllStep = 1;
        return false;
    }
    if (_millis() - dropAllStartTime < RELEASE_WAIT_MS) return false;
    disableAllElectro();
    dropAllStep = 0;
    return true;
}

// Release a single carried stone and wait for the air circuit to settle. The
// other stones stay on the face, so its count only drops by one.
bool ActuatorFace::dropOneStoneAndWait(int index) {
    if (index < 0 || index >= 3) {
        LOG_INFO("Invalid stone index: ", index);
        return false;
    }
    if (dropAllStep == 0) {
        dropStone(index);
        dropAllStartTime = _millis();
        dropAllStep = 1;
        return false;
    }
    if (_millis() - dropAllStartTime < RELEASE_WAIT_MS) return false;
    disableElectro(index);
    dropAllStep = 0;
    return true;
}

// θ2 (deg, 0 = arm pointing down) for a tilt θ1 (deg, 0 flat .. 90 up); NaN if out of reach
static double armAngle(double theta1) {
    constexpr double L1 = 320 + 20, L4 = 52, L5 = 76, L6 = 42.75, L8 = 220, d = 86.75, L3 = 212.6, L7 = 56;
    const double t = theta1 * DEG_TO_RAD;
    const double e = d - L6;
    const double v = L8 + L7 - L3 * cos(t) - L1 / 2 * sin(t);
    const double r2 = e * e + v * v;
    return (atan2(e, v) + acos((L4 * L4 - L5 * L5 + r2) / (2 * L4 * sqrt(r2)))) * RAD_TO_DEG;
}

bool ActuatorFace::rotate(int position) {
    constexpr int TOWER_POSITION_STEP = 9;
    constexpr int TOWER_ROTATION_EXTRA_DEGREES = 5;
    constexpr int ARM_LOW_POSITION = 20;

    if (position < 0 || position > 2) {
        LOG_ERROR("Invalid tower position: ", position);
        return false;
    }
    if (position == 2) // Graal
        return actuators.moveServoAndWait(idx.servoIdx[0], 0, 360); //position servo Graal : 0°
    const int tiltAngle = rotateSequenceStep * 10;
    const double calculatedArmAngle = armAngle(tiltAngle);
    int armCommand = isnan(calculatedArmAngle) ? 180 : MIN(180, (int)lround(calculatedArmAngle));
    const bool atTarget = position == 1 ? rotateSequenceStep == TOWER_POSITION_STEP : rotateSequenceStep == 0;
    if (atTarget) armCommand = ARM_LOW_POSITION;

    const int towerOffset = rotateSequenceStep == TOWER_POSITION_STEP ? TOWER_ROTATION_EXTRA_DEGREES : 0;
    const int rotationServoTarget = 180 - tiltAngle - towerOffset;
    const bool rotationDone = actuators.moveServoAndWait(idx.servoIdx[0], rotationServoTarget, 360);
    const bool armDone = actuators.moveServoAndWait(idx.servoIdx[2], armCommand, 360);
    if (!rotationDone || !armDone) return false;

    // Finish at the target, otherwise advance one step toward it.
    if (atTarget) {
        if (position == 1)
            shapeCarriedStones();
        return true;
    }
    rotateSequenceStep += position == 1 ? 1 : -1;
    return false;
}

static position_t faceTangent(const position_t& face) {
    const double rad = face.a * DEG_TO_RAD;
    return position_t{-sin(rad), cos(rad), 0.0};
}

void Tower::shapeCarriedStones() {
    // A tower load carries three separate pillars (one per tower zone): lay them
    // out side by side, standing on their edge.
    const position_t tangent = faceTangent(offset);
    int count = 0;
    for (int i = 0; i < 3; ++i)
        if (stones[i].carrying) ++count;
    int index = 0;
    for (int i = 0; i < 3; ++i) {
        if (!stones[i].carrying) continue;
        const double along = (index - (count - 1) * 0.5) * STONE_WIDTH;
        stones[i].vertical = true;
        stones[i].heightLevel = 0;
        stoneOffsets[i] = position_t{tangent.x * along, tangent.y * along, 0.0};
        ++index;
    }
}

void Gate::shapeCarriedStones() {
    // Door load: two vertical pillars side by side, lintel on top at level 3.
    const position_t tangent = faceTangent(offset);
    for (int i = 0; i < 3; ++i) {
        if (!stones[i].carrying) continue;
        if (i < 2) {
            const double along = (i == 0 ? -0.5 : 0.5) * STONE_WIDTH;
            stones[i].vertical = true;
            stones[i].heightLevel = 0;
            stoneOffsets[i] = position_t{tangent.x * along, tangent.y * along, 0.0};
        } else {
            stones[i].vertical = false;
            stones[i].heightLevel = 3;
            stoneOffsets[i] = position_t{0.0, 0.0, 0.0};
        }
    }
}

// ------------------------------------------------------
//                   Gate CONTROL
// ------------------------------------------------------

bool Gate::home() {
    disableAllElectro();
    actuators.setPumpState(false, idx.pumpIdx);
    return rotate(0);
}

bool gripperAvailable(int face, const bool held[GRIPPER_COUNT]) {
    if (face < 0 || face >= GRIPPER_COUNT) return false;
    if (held[face]) return false;
    // Back walls need the gate on the same side loaded first: wall3 (4) needs
    // the gate (0), wall4 (5) needs the tower (1). y is left-positive.
    constexpr int kGateRight = 0;  // gate
    constexpr int kGateLeft = 1;   // tower
    constexpr int kBackRight = 4;  // wall3
    constexpr int kBackLeft = 5;   // wall4
    if (face == kBackRight && !held[kGateRight]) return false;
    if (face == kBackLeft && !held[kGateLeft]) return false;
    return true;
}
