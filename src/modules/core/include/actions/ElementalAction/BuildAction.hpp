#pragma once
#include "actions/VirtualAction.hpp"
#include "defs/structs.hpp"

class Robot;
class ActuatorFace;
class Gate;

/*
    Builds one construction (wall, tower or gate) in the team's free zone:
    navigates there, then runs the type-specific placement sequence. The kind
    of construction is chosen at construction time (ConstructionType) so the
    strategy can weigh the three candidates independently.
*/
class BuildAction : public VirtualAction {
    public:
        BuildAction(Robot& robot, ConstructionType type, ActuatorFace* face);
        ~BuildAction() override = default;

        ReturnFSM run() override;
        bool stop() override;
        void reset() override;
        bool available(float& reward) override;
        bool fullBlock() override;
        bool movementBlock() override;

    private:
        bool constructionNeeded();
        bool findBestConstructionZone();
        bool moveTargetToConstructionPosition();
        void completeZone();
        ReturnFSM runDrop();
        ReturnFSM runGate();

        static constexpr int GATE_STEP_COUNT = 8;
        static constexpr unsigned long RELEASE_WAIT_MS = 200;

        enum class State {
            Moving,
            Dropping,
        };

        Robot& robot;
        ConstructionType type;
        ActuatorFace* face;
        Gate* gate = nullptr;

        State state = State::Moving;
        int selectedZone = -1; // index into wallZone (Wall/Gate) or towerZone (Tower)
        position_t target{0, 0, 0};
        double bestPathLength = 0;

        unsigned long releaseStartTime = 0;
        int step = 0;
        position_t retreatTarget{0, 0, 0};
        position_t returnTarget{0, 0, 0};
};
