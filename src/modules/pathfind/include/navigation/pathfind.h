#pragma once

#include "defs/structs.hpp" // quarry_t, wallZone_t (& position_t)
#include "lidar/Lidar.hpp"

// Pathfinding function
// Returns the length number of elements of the path found, or 0 if no path found (<= 0 indicates failure)
int pathfind(position_t start, position_t goal, position_t path[], double& path_length_mm);

// Obstacles are read from the table's stone/construction zones (plain defs structs,
// so this module does not depend on TableState/Robot).
void pathfind_setup(const quarry_t* quarry, int quarryCount, const wallZone_t* wallZone, int wallZoneCount);
void pathfind_place_border();
void pathfind_fill_lidar(Lidar* lidar, const quarry_t* quarry, int quarryCount, const wallZone_t* wallZone,
                         int wallZoneCount);