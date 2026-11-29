#pragma once
#include <mutex>
#include <string>
#include <vector>

#include "ActuatorsControl.hpp"
#include "SensorControl.hpp"
#include "TableState.hpp"
#include "actions/MainActionFSM.hpp"
#include "defs/constante.h"
#include "defs/structs.hpp"
#include "i2c/Arduino.hpp"
#include "navigation/driveControl.h"
#include "navigation/navigation.h"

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

        TableState table;
        Navigation navigation;

        // Match state
        ColorTeam colorTeam = ColorTeam::None;
        int calibrationAge = 0;
        bool mastStatus = false;

    private:
        Wall* wallTable[2];

        ActionFSM actions;

        // Match state machine.
        RobotState currState = RobotState::Init;
        RobotState nextState = RobotState::Init;
        bool isStateInit = true;
        void runTests();

        // Pending requests from the API thread, drained on the main thread.
        std::mutex requestMutex_;
        bool hasColorRequest_ = false;
        ColorTeam requestedColor_ = ColorTeam::None;
        bool hasStateRequest_ = false;
        RobotState requestedState_ = RobotState::Init;

        // Internal helpers.
        bool homeActuators();
        void update();
        void startMatchHardware(position_t startPos);
        void stopMatchHardware();
        void switchTeamSide(ColorTeam color);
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
        RobotState state() const { return currState; }

        // Strategy queries/requests (delegated to the owned action FSM).
        std::string strategyName() const;
        std::vector<std::string> strategyNames() const;
        bool hasStrategy(const std::string& name) const;

        // Thread-safe request entry points (called from the API thread) and the
        // main-thread consumers that apply them.
        void requestColor(ColorTeam color);
        void requestStrategy(const std::string& name);
        void requestState(RobotState state);
};

// Serialize the robot-owned match state (team colour, mast, state, ...).
void to_json(json& j, const Robot& robot);
