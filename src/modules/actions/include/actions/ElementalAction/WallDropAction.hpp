#pragma once
#include "actions/VirtualAction.hpp"
#include "defs/structs.hpp"
#include "drive_interface.h"
#include "navigation/navigation.h" // for NavReturn & position_t
#include "defs/tableState.hpp"
#include "navigation/pathfind.h"
#include "actions/Robot.hpp"

/*
    Action de pose : pose les pierres portees dans une zone de construction
    libre (wall area) de l'equipe, puis rend la main.
*/
class WallDropAction : public VirtualAction {
    public:
        WallDropAction(TableState* tableState, Robot* robot);
        ~WallDropAction() override = default;

        ReturnFSM run() override;
        bool stop() override;
        void reset() override;
        bool available(float& reward) override;
        bool fullBlock() override;
        bool movementBlock() override;

    protected:
        /*
            Error management and sucess management not used but still could bin in the future
            bool errorManagement();
        */

    private:
        TableState* tableState;
        Robot* robot;

        bool findBestConstructionZone();
        bool moveTargetToConstructionPosition();
        bool successManagement();

        enum class WallDropState {
            Moving,
            Releasing,
        };

        Wall* selected_face;
        wallZone_t* selected_zone;
        position_t target;
        double best_path_length;
        WallDropState state = WallDropState::Moving;
        unsigned long releaseStartTime = 0;
        static constexpr unsigned long RELEASE_WAIT_MS = 200;
};