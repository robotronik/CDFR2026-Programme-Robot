#pragma once
#include "defs/structs.hpp"
#include "mat/matTypes.hpp"
#include "defs/constante.h"
#include <atomic>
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

        // Lidar worker thread hooks: the main loop allows the update, the worker
        // calls updateOpponentFromLidar() when it detects the opponent.
        void setLidarOpponentAllowed(bool allowed);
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

    private:
        Robot& robot_;
        std::atomic<bool> lidarOpponentAllowed{false};
        void opponentInAction(position_t position);
        void initQuarry();
        void initConstructionZones();
};

// Serialize tableState
void to_json(json& j, const TableState& ts);
