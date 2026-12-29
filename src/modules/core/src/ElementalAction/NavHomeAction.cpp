#include "actions/ElementalAction/NavHomeAction.hpp"
#include "Robot.hpp"
#include "utils/logger.hpp"
#include "navigation/navigation.hpp" //For NavReturn & position_t
#include "navigation/pathfind.hpp"

NavHomeAction::NavHomeAction(Robot& robot)
    : robot(robot) {
    name = "NavHome";
    duration = 2000.0f;
}

position_t NavHomeAction::homePosition() const {
    VirtualStrategy* strategy = robot.actions.currentStrategy();
    return strategy ? strategy->finishingPosition() : position_t{0, 0, 0};
}

ReturnFSM NavHomeAction::run() {
    const position_t homePos = homePosition();
    NavReturn res = robot.navigation.goTo(homePos, true);
    if (res == NavReturn::Error) {
        errorManagement();
        return ReturnFSM::Error;
    }
    if (res == NavReturn::Done) {
        successManagement();
        done = true;
        return ReturnFSM::Done;
    }
    return ReturnFSM::Working;
}

bool NavHomeAction::errorManagement() {
    LOG_ERROR("RETURN_TO_HOME: Navigation error");
    return true;
}

bool NavHomeAction::successManagement() {
    LOG_GREEN_INFO("RETURN_TO_HOME: Done");
    return true;
}

bool NavHomeAction::stop() {
    robot.drive.stopMotion();
    return true;
}

void NavHomeAction::reset() {
    done = false;
}

bool NavHomeAction::available(float& reward) {
    // Return already done: not a candidate until it is re-armed.
    if (done) return false;
    if (_millis() - robot.table.startTime < 90000) return false;
    const position_t homePos = homePosition();
    double path_length_mm;
    position_t path[1024];
    LOG_INFO("position du robot x=", robot.drive.getPosition().x,
             " y=", robot.drive.getPosition().y,
             " a=", robot.drive.getPosition().a,
             ", position homePos x=", homePos.x,
             " y=", homePos.y,
             " a=", homePos.a);
    if (!robot.pathfind.plan(robot.drive.getPosition(), homePos, path, path_length_mm)) {
        return false;
    }
    reward = (float)value / (float)path_length_mm;
    return true;
}

bool NavHomeAction::fullBlock() {
    return true;
}

bool NavHomeAction::movementBlock() {
    return true;
}