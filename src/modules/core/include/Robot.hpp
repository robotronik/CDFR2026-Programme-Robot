#pragma once
#include <mutex>

#include "ActuatorsControl.hpp"
#include "SensorControl.hpp"
#include "TableState.hpp"
#include "actions/MainActionFSM.hpp"
#include "defs/constante.h"
#include "defs/structs.hpp"
#include "i2c/Arduino.hpp"
#include "navigation/driveControl.hpp"
#include "navigation/navigation.hpp"

enum class RobotState {
    Init = 0,
    Calibration = 1,
    WaitStart = 2,
    Run = 3,
    Fin = 4,
    Manual = 5,
    Test = 6
};

class Robot {
    private:
        ActuatorFace::actuatorsIdx_t idxWall1{
            .pumpIdx = -1,
            .electroIdx = {-1, -1, -1},
            .servoIdx = {-1, -1, -1}};
        ActuatorFace::actuatorsIdx_t idxWall2{
            .pumpIdx = -1,
            .electroIdx = {-1, -1, -1},
            .servoIdx = {SERVO_CLAW_CLOSE_1, -1, -1}};
        ActuatorFace::actuatorsIdx_t idxWall3{
            .pumpIdx = -1,
            .electroIdx = {-1, -1, -1},
            .servoIdx = {-1, -1, -1}};
        ActuatorFace::actuatorsIdx_t idxWall4{
            .pumpIdx = -1,
            .electroIdx = {-1, -1, -1},
            .servoIdx = {-1, -1, -1}};
        ActuatorFace::actuatorsIdx_t idxGate1{
            .pumpIdx = PUMP_1_NUM,
            .electroIdx = {EV_7_NUM, -1, -1},
            .servoIdx = {SERVO_SPIN_1, SERVO_SPIN_2, -1}};
        ActuatorFace::actuatorsIdx_t idxGate2{
            .pumpIdx = -1,
            .electroIdx = {-1, -1, -1},
            .servoIdx = {SERVO_SPIN_3, SERVO_SPIN_4, -1}};

    public:
        Robot();
        ~Robot();

        Arduino arduino;
        SensorControl sensor;
        DriveControl drive;

    private:
        ActuatorsControl actuators;

    public:
        Wall wall1;
        Wall wall2;
        Wall wall3;
        Wall wall4;
        Gate gate1;
        Gate gate2;

        // Match state
        TeamColor colorTeam = TeamColor::None;
        int calibrationAge = 0;
        bool mastStatus = false;

        TableState table;
        Navigation navigation;
        ActionFSM actions;

    private:
        ActuatorFace* wallTable[2];

        // Match state machine.
        RobotState currentState = RobotState::Init;
        RobotState nextState = RobotState::Init;
        bool isStateInit = true;
        void runTests();

        // Pending requests from the API thread, drained on the main thread.
        std::mutex requestMutex;
        bool hasColorRequest = false;
        TeamColor requestedColor = TeamColor::None;
        bool hasStateRequest = false;
        RobotState requestedState = RobotState::Init;

        // Internal helpers.
        bool homeActuators();
        void update();
        void startMatchHardware(position_t startPos);
        void stopMatchHardware();
        void switchTeamSide(TeamColor color);
        void updateTeamStrat();

        // Per-loop sensor polling
        void pollLidar();
        void pollMat();
        // TODO: detect the opponent's action from its position.
        void opponentInAction(position_t position);

    public:
        // One-time bring-up
        // Returns false if a required device (the lidar) cannot be opened.
        bool startup();
        // Full teardown of the devices at process exit.
        void shutdown();

        // Run one match-loop iteration
        // Returns true when the program should stop.
        bool step();

        // Current match state (read by the REST API).
        RobotState state() const { return currentState; }

        // Thread-safe request entry points (called from the API thread) and the
        // main-thread consumers that apply them.
        void requestColor(TeamColor color);
        void requestState(RobotState state);
};

// Serialize the robot-owned match state (team colour, mast, state, ...).
void to_json(json& j, const Robot& robot);
