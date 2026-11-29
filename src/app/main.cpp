#include <signal.h>
#include <thread>
#include <unistd.h> // for usleep

#include "Robot.hpp"
#include "restAPI/restAPI.hpp"
#include "utils/logger.hpp"
#include "utils/utils.h"

#ifndef __CROSS_COMPILE_ARM__
    // Desktop build: no real lidar / I2C hardware.
#define DISABLE_LIDAR
#define TEST_API_ONLY
#define EMULATE_I2C
#endif

// Signal Management
bool exit_requested = false;
void ctrlc(int) {
    LOG_INFO("Stop Signal Received");
    exit_requested = true;
}

int main() {
    LOG_DEBUG("LOG ID : ", log_main_get_id());

    Robot robot;
    RestAPI api(&robot);

    signal(SIGTERM, ctrlc);
    signal(SIGINT, ctrlc);
    setProgramPriority();

    if (!robot.startup())
        return -1;

    // Start the api server in a separate thread.
    std::thread api_server_thread([&] {
        api.start();
    });

#ifdef TEST_API_ONLY
    robot.requestState(RobotState::Test);
#endif

    // Main loop: the Robot runs its own state machine; the app only paces the
    // loop (sensor refresh + match state are handled inside Robot::step()).
    while (!exit_requested) {
        const unsigned long loopStartTime = _millis();

        if (robot.step())
            break;

        // State machine runs at a constant rate.
        if (_millis() > loopStartTime + LOOP_TIME_MS)
            LOG_WARNING("Main loop took to long to exectute", (_millis() - loopStartTime - LOOP_TIME_MS), "ms");
        while (_millis() < loopStartTime + LOOP_TIME_MS) {
            usleep(100);
        }
    }

    robot.shutdown();

    api.stop();
    api_server_thread.join();

    LOG_GREEN_INFO("Stopped");
    return 0;
}
