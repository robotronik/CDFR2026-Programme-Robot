#pragma once
#include "ActuatorsControl.hpp"
#include "actions/VirtualAction.hpp"
#include "defs/structs.hpp"
#include "drive_interface.h"

class Robot;

class TakeStoneAction : public VirtualAction {
    private:
        Robot& robot;

        enum class TakeStoneState {
            APPROACH,
            GRAB,
            BACKOFF,
        };

        const double OFFSET_TARGET = 100.0; // standoff from the stone before the grab approach (mm)
        int value = 23; // TODO change to be max value of points the opponent can make with 3 stones
        TakeStoneState state;
        unsigned long approachStartTime = 0;

        // TODO: store indices into Robot::table instead of raw pointers, so a
        // table reset() cannot leave them dangling (cf. BuildAction).
        quarry_t* quarry;
        ActuatorFace* selected_face;
        position_t target;
        position_t diffPos;

        float bestTake(const position_t& from);
        float getBestQuarry(const position_t& from);
        bool retargetQuarry();
        position_t robotPosSuctionCupOffset(const position_t& stone) const;
        int bestPositionToTake(const position_t& stone, position_t targets[2]) const; // offset to line the correct face up with the stone
        position_t robotTakeOffset(position_t stone, const position_t& from) const; // offset from the stone centre to its face
        ActuatorFace* getBestPossibleFace();

    public:
        TakeStoneAction(Robot& robot);
        ~TakeStoneAction() override = default;

        ReturnFSM run() override;
        bool stop() override;
        void reset() override;
        bool available(float& reward) override;
        bool fullBlock() override;
        bool movementBlock() override;

    protected:
        bool errorManagement();
};