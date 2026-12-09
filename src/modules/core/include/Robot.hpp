#pragma once
#include <mutex>

#include "ActuatorsControl.hpp"
#include "SensorControl.hpp"
#include "TableState.hpp"
#include "actions/MainActionFSM.hpp"
#include "defs/structs.hpp"
#include "i2c/Arduino.hpp"
#include "navigation/driveControl.hpp"
#include "navigation/navigation.hpp"
#include "navigation/pathfind.hpp"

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
    public:
        Robot();
        ~Robot();

        Arduino arduino;
        SensorControl sensor;
        DriveControl drive;
        ActuatorsControl actuators;

    public:
        Gate gate;
        Gate tower;
        Wall wall1;
        Wall wall2;
        Wall wall3;
        Wall wall4;

        // Match state
        TeamColor colorTeam = TeamColor::None;
        int calibrationAge = 0;
        bool mastStatus = false;

        TableState table;
        Navigation navigation;
        ActionFSM actions;
        Pathfind pathfind;

        ActuatorFace* actuatorFaces[GRIPPER_COUNT];

    private:
        // Match state machine.
        RobotState currentState = RobotState::Init;
        RobotState nextState = RobotState::Init;
        bool isStateInit = true;
        void runTests();

        // Pending requests from the API thread, drained on the main thread.
        std::mutex requestMutex;
        bool hasColorRequest = false;
        TeamColor requestedColor = TeamColor::None;
        bool hasStopRequest = false;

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

        // Gripper occupancy (gate, tower, wall1-4), with the back-wall dependency
        // applied. Centralised on Robot (which owns the faces) so the planner
        // reads it from the robot instead of each face inline.
        void gripperHeld(bool held[GRIPPER_COUNT]) const;
        bool isCarrying() const;

        // Run the test loop instead of the match state machine.
        bool isTestMode = false;
        bool isLidarEnabled = true;
        // Runtime switches so host builds (simulator, tests) can run without a
        // mat or a camera, the way isLidarEnabled already gates the lidar.
        bool isMatEnabled = true;
        bool isCameraEnabled = true;
        bool isEmulatingI2C = false;

        // Thread-safe request entry points (called from the API thread) and the
        // main-thread consumers that apply them.
        void requestColor(TeamColor color);
        void requestStop();
};

// Serialize the robot-owned match state (team colour, mast, state, ...).
void to_json(json& j, const Robot& robot);
