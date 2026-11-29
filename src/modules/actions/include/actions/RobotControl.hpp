#pragma once
#include "actions/ActuatorsControl.hpp"
#include "defs/constante.h"
#include "navigation/driveControl.h"

class Arduino;

/*
    Single entry point to the robot's hardware: owns the chassis (DriveControl)
    and actuator (ActuatorsControl) control, and exposes the game elements built
    by the robot. Modules that need the hardware only receive this instance.
*/
class RobotControl {
    private:
        Gate::actuatorsIdx_t idxWall1{
            .pumpIdx = -1,
            .electroIdx = {-1, -1, -1},
            .servoIdx = {-1, -1, -1}};
        Gate::actuatorsIdx_t idxWall2{
            .pumpIdx = -1,
            .electroIdx = {-1, -1, -1},
            .servoIdx = {SERVO_CLAW_CLOSE_1, -1, -1}};
        Gate::actuatorsIdx_t idxWall3{
            .pumpIdx = -1,
            .electroIdx = {-1, -1, -1},
            .servoIdx = {-1, -1, -1}};
        Gate::actuatorsIdx_t idxWall4{
            .pumpIdx = -1,
            .electroIdx = {-1, -1, -1},
            .servoIdx = {-1, -1, -1}};
        Gate::actuatorsIdx_t idxGate1{
            .pumpIdx = PUMP_1_NUM,
            .electroIdx = {EV_7_NUM, -1, -1},
            .servoIdx = {SERVO_SPIN_1, SERVO_SPIN_2, -1}};
        Gate::actuatorsIdx_t idxGate2{
            .pumpIdx = -1,
            .electroIdx = {-1, -1, -1},
            .servoIdx = {SERVO_SPIN_3, SERVO_SPIN_4, -1}};

    public:
        explicit RobotControl(Arduino* arduino);

        DriveControl drive;
        ActuatorsControl actuators;

        Wall wall1;
        Wall wall2;
        Wall wall3;
        Wall wall4;
        Gate gate1;
        Gate gate2;

        Wall* wallTable[2];
        bool homeActuators();
};
