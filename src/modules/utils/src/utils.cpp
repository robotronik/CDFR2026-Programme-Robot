#include "utils/utils.h"
#include "utils/logger.hpp"

unsigned long _millis() {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts); // Utilisation de CLOCK_MONOTONIC pour éviter les changements d'horloge
    return (ts.tv_sec * 1000) + (ts.tv_nsec / 1000000); // Conversion en millisecondes
}

void setProgramPriority(int val)
{
    struct sched_param param;
    param.sched_priority = val;

    if (sched_setscheduler(0, SCHED_FIFO, &param) == -1) {
        LOG_ERROR("Could not set program priority, are you running in SUDO?");
    }
    LOG_INFO("Successfully set program priority to ", val);
}