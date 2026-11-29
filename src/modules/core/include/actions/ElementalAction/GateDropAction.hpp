#pragma once
#include "actions/VirtualAction.hpp"
#include "defs/structs.hpp"

class Robot;
class Gate;
class TableState;

/*
    Action de pose de la porte : rejoint la zone de construction, puis construit
    la porte (rotation vers la position tour, depot de deux pierres, recul pour
    laisser tourner le bras, bascule du bloc, retour, depot de la troisieme
    pierre et rotation vers la position initiale).

    Cette sequence mele navigation et actionneurs, elle vit donc avec les
    actions plutot que dans ActuatorsControl (qui ne pilote que le materiel).
*/
class GateDropAction : public VirtualAction {
    public:
        GateDropAction(TableState* tableState, Robot* robot, Gate* gate);
        ~GateDropAction() override = default;

        ReturnFSM run() override;
        bool stop() override;
        void reset() override;
        bool available(float& reward) override;
        bool fullBlock() override;
        bool movementBlock() override;

    private:
        bool findBestConstructionZone();
        bool moveTargetToConstructionPosition();

        static constexpr int STEP_COUNT = 8;

        enum class GateDropState {
            Moving,
            Dropping,
        };

        TableState* tableState;
        Robot* robot;
        Gate* gate;

        GateDropState state = GateDropState::Moving;
        wallZone_t* selected_zone = nullptr;
        position_t target{0, 0, 0};
        double best_path_length = 0;

        int step = 0;
        position_t retreatTarget{0, 0, 0};
        position_t returnTarget{0, 0, 0};
};
