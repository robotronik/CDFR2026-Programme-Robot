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

        // One take of a round: quarry index, gripper face, stone side (bestPositionToTake).
        struct Move {
                int quarry;
                int face;
                int side;
        };
        // A round (_take.py): a stack per free face, in order, and its estimated cost (mm, Pathfind::goalCost).
        struct Round {
                double cost;
                int length;
                Move moves[GRIPPER_COUNT];
        };
        static constexpr int kMaxExactPlans = 5; // takes the planner may refuse per round (_take.CANDIDATES)
        static constexpr int kRounds = 2; // take/build rounds per match, as the simulator's CYCLES

        const double OFFSET_TARGET = 100.0; // standoff from the stone before the grab approach (mm)
        int value = 23; // TODO change to be max value of points the opponent can make with 3 stones
        TakeStoneState state;
        unsigned long approachStartTime = 0;
        int rounds = 0; // rounds done this match, kept across reset()

        ActuatorFace* faces[GRIPPER_COUNT]; // gate, tower, wall1-4
        Round tour; // chosen by think()
        bool hasTour = false;
        int leg = 0; // its take being driven
        bool legPlanned = false; // the navigation accepted the current leg
        // Takes the planner refused this round (quarry, face, side): think() leaves them out.
        bool refused[QUARRY_ZONE_COUNT][GRIPPER_COUNT][2] = {};
        int failures = 0;
        position_t home{0, 0, 0};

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
        void bestPositionToTake(const position_t& stone, position_t targets[2]) const; // both approach sides for this face
        position_t robotTakeOffset(position_t stone, const position_t& from) const; // offset from the stone centre to its face
        ActuatorFace* getBestPossibleFace();
        void destinations(bool allowed[GRIPPER_COUNT]);
        bool think();
        double assign(const int order[], int count, int at, position_t pose, bool held[GRIPPER_COUNT],
                      const bool allowed[GRIPPER_COUNT], const Move* previous, Move out[]);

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