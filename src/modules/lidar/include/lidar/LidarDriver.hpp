#pragma once

#include <memory>

constexpr int LIDAR_MAX_SCAN_POINTS = 8192;

// A measurement point in a hardware-neutral unit: degrees and millimetres.
struct lidarScanPoint_t {
        float angle = 0;
        float dist = 0;
        float timeOffsetMs = 0; // relative to the end of the scan
};

struct lidarScan_t {
        lidarScanPoint_t points[LIDAR_MAX_SCAN_POINTS];
        int count = 0;
};

// Hardware link behind Lidar. Its implementation is swapped per build:
// RpLidar.cpp on the robot, sim_lidar.cpp in the action simulator.
class LidarDriver {
    public:
        LidarDriver();
        ~LidarDriver();
        LidarDriver(const LidarDriver&) = delete;
        LidarDriver& operator=(const LidarDriver&) = delete;

        bool open();
        void close();
        void logInfo();
        bool startScan();
        void stop();
        // Non-blocking: drains pending data and returns the newest complete scan.
        bool readScan(lidarScan_t& scan);

    private:
        struct Impl;
        std::unique_ptr<Impl> impl;
};
