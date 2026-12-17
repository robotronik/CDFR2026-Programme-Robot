#pragma once
#include "defs/structs.hpp"
#include "mat/matTypes.hpp"
#include "defs/constante.h"
#include <utils/json.hpp>
#include <vector>

using json = nlohmann::json;

class Robot;

class TableState {
    public:
        TableState(Robot& robot);
        ~TableState();

        void reset();

        /* common data */
        position_t opponentPos;
        unsigned long startTime;

        void updateMapStatus(const MatTableData& data); // update of tableState relative to data recived by mast

        // Called by Lidar on the main thread when a valid detection is ready.
        void updateOpponentFromLidar(position_t position);

        /* data the Legend of Camelot */
        // Game objects seen by the mat, cached by updateMapStatus().
        // Strategies use them to target the element closest to the robot.
        std::vector<MatGameElement> elements;
        quarry_t quarry[10];
        std::vector<StoneObject> looseStones;
        bool hasAvailableQuarry();
        bool hasQuarryAvailable(int idx);

        wallZone_t wallZone[WALL_ZONE_COUNT];
        towerZone_t towerZone[TOWER_ZONE_COUNT];

        bool hasEmptyWall();
        bool hasEmptyTower();
        bool hasEmptyConstructionZone();
        int countMissingTowers();
        int countMissingWalls();
        bool isGateNeeded();
        // The two walls of a team next to its throne, the only ones the gate goes on (_build.DOOR_WALLS).
        static bool isDoorWall(int wallIdx) {
            const int local = wallIdx % (WALL_ZONE_COUNT / 2);
            return local == 0 || local == WALL_ZONE_COUNT / 2 - 1;
        }

    private:
        Robot& robot_;
        void opponentInAction(position_t position);
        void initQuarry();
        void initConstructionZones();
};

// Serialize tableState
void to_json(json& j, const TableState& ts);
