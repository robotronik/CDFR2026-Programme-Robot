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
        // Robot pose that seats the carried construction on the given zone.
        position_t constructionTarget(const position_t& zone) const;
        void completeZone();

        // Per-construction FSMs, run once the robot has reached the zone.
        ReturnFSM runWall();
        ReturnFSM runTower();
        ReturnFSM runGate();

        static constexpr int GATE_STEP_COUNT = 8;
        static constexpr unsigned long RELEASE_WAIT_MS = 200;
        static constexpr double BACKOFF_DISTANCE_MM = 75.0;
        void beginBackoff(); // step back from the construction, then Done next tick

        // Outer FSM: drive to the zone, hand over to the construction FSM, then
        // back off so the next action does not start clipped into the build.
        enum class State {
            Moving,
            Building,
            Backoff,
        };

        Robot& robot;
        ConstructionType type;
        ActuatorFace* face;
        Gate* gate = nullptr;

        State state = State::Moving;
        int selectedZone = -1; // index into wallZone (Wall/Gate) or towerZone (Tower)
        // Failed attempts at the forced far corner. The first plan happens while the
        // robot is still moving off the take, so it can fail from a pose the robot
        // is about to leave; give it a second, then settle for the closest zone
        // rather than bounce between corners for ever.
        int farSideFailures = 0;
        position_t target{0, 0, 0};
        double bestPathLength = 0;

        unsigned long releaseStartTime = 0;
        bool releaseStarted = false;
        int step = 0;
        position_t retreatTarget{0, 0, 0};
        position_t returnTarget{0, 0, 0};
        position_t backoffTarget{0, 0, 0};
};
