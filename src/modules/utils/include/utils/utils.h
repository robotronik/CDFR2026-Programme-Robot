#ifndef UTILS_H
#define UTILS_H

#include <time.h>
#include <unistd.h>
#include <sched.h>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>

unsigned long _millis();

inline void delay(unsigned long ms) {
    while (ms >= 1000) {
        usleep(1000 * 1000);
        ms -= 1000;
    }
    if (ms != 0)
        usleep(ms * 1000);
}

inline std::string currentTimeFormatted() {
    time_t temps;
    struct tm date;
    char buffer[32];
    time(&temps);
    date = *localtime(&temps);
    strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", &date);
    return std::string(buffer);
}

inline void setProgramPriority(int val = 99) // Max priority
{
    struct sched_param param;
    param.sched_priority = 99;  // Highest priority for SCHED_FIFO

    if (sched_setscheduler(0, SCHED_FIFO, &param) == -1) {
        perror("sched_setscheduler failed");
        throw std::runtime_error("sched_setscheduler failed. Make sure the programs runs in SUDO");
    }
    printf("Program priority set to %d\n", val);
}

#endif //UTILS_H