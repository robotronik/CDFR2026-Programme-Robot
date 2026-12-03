#pragma once
#include "actions/ActuatorsControl.hpp"
#include "actions/VirtualAction.hpp"
#include "defs/structs.hpp"
#include "defs/tableState.hpp"
#include "drive_interface.h"

class RobotControl;

class TakeStoneAction : public VirtualAction {
    private:
        TableState* tableState;
        RobotControl* robot;

        enum class TakeStoneState {
            MOVE1,
            MOVE2,
        };

        const position_t OFFSET_TARGET = {250, 250, 0};
        const int OFFSET_TARGETbis = 250;//offset a regler
        const int offsetStone = -150; //offset a regler
        int value = 23; // TODO change to be max value of points the opponent can make with 3 stones
        TakeStoneState state;
        unsigned long approachStartTime = 0;

        quarry_t* quarry;
        Wall* selected_face;
        position_t target;
        position_t diffpos;
        position_t posprepa;
        position_t posprise;

        void TakePos(position_t target,const bool face, position_t* posprepa, position_t* posprise);
        bool BestTake(const position_t& from);
        float getBestQuarry(const position_t& from);
        position_t RobotPosSuctionCupOffset(const position_t& stone) const;
        int BestPositionToTake(const position_t& stone, position_t targets[2]) const; //offset pour avoir la bonne face sur la pierre
        position_t RobotTakeOffset(position_t stone) const; //offset centre/face pierre

    public:
        TakeStoneAction(TableState* tableState, RobotControl* robot);
        ~TakeStoneAction() override = default;

        ReturnFSM run() override;
        bool stop() override;
        void reset() override;
        bool available(float& reward) override;
        bool fullBlock() override;
        bool movementBlock() override;

    protected:
        bool errorManagement();
        bool successManagement();
};