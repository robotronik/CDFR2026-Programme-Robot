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

void setProgramPriority(int val = 99); // Max priority

#endif //UTILS_H