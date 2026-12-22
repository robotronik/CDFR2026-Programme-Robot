#pragma once
#include "actions/VirtualAction.hpp"
#include "defs/constante.h"
#include "defs/structs.hpp"

class Robot;
class ActuatorFace;

/*
    Builds one construction (wall, tower or gate) in the team's free zone:
    navigates there, then runs the type-specific placement sequence. The kind
    of construction is chosen at construction time (ConstructionType) so the
    strategy can weigh the three candidates independently.
*/
class BuildAction : public VirtualAction {
    public:
        BuildAction(Robot& robot, ConstructionType type);
        ~BuildAction() override = default;

        ReturnFSM run() override;
        bool stop() override;
        void reset() override;
        bool available(float& reward) override;
        bool fullBlock() override;
        bool movementBlock() override;

    private:
        bool constructionNeeded();
        bool releasable(int f, bool gateNeeded) const;
        bool findBestConstructionZone();
        // Robot pose that seats the construction carried by `face` on the given zone.
        position_t constructionTarget(const position_t& zone, const ActuatorFace* face) const;
        // Table pose of the carried stone stack at the current robot pose.
        position_t dropPose() const;
        void completeZone();

        // Per-construction FSMs, run once the robot has reached the zone.
        ReturnFSM runWall();
        ReturnFSM runTower();
        ReturnFSM runGate();

        static constexpr double BACKOFF_DISTANCE_MM = 75.0;
        // Zones handed to the planner per build (_build.TRIES is 300, but each try here is a full plan).
        static constexpr int kMaxExactPlans = 5;
        // Zones refused are retried after this delay so a temporary blocker (the opponent) does not disable a build.
        static constexpr unsigned long kRetryAfterMs = 1000;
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
        ActuatorFace* faces[GRIPPER_COUNT]; // gate, tower, wall1-4
        ActuatorFace* face = nullptr; // the face this build releases

        State state = State::Moving;
        int selectedFace = -1; // index into faces
        int selectedZone = -1; // index into wallZone (Wall/Gate) or towerZone (Tower)
        int selectedFlip = 0; // 0/1: which half-turn approach of the zone
        int droppedStone = -1; // tower stone released by the current drop (one per column)
        // Zones the navigation refused, per face and approach side, skipped until the
        // carried/built state changes or the retry delay expires (_build.Build.banned).
        // Sized for wallZone, the larger zone list.
        bool refused[GRIPPER_COUNT][WALL_ZONE_COUNT][2] = {};
        int failures = 0;
        unsigned heldMask = 0; // carried faces when refused was filled; a change clears the bans
        unsigned long retryAtMs = 0; // when the refused zones get another chance
        position_t target{0, 0, 0};
        double bestPathLength = 0; // straight-line estimate (Pathfind::goalCost), no path is planned

        int step = 0;
        position_t backoffTarget{0, 0, 0};
};
