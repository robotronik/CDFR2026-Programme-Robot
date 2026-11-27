#pragma once
#include "TableState.hpp"

class Robot;

bool calibrateOtos(Robot& robot, position_t startPos, bool skip_calibration = true);
bool calibrateCamera(Robot& robot);
