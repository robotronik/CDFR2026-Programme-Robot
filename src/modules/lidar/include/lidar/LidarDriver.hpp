#pragma once

#include <memory>

constexpr int LIDAR_MAX_SCAN_POINTS = 8192;

// A measurement point in a hardware-neutral unit: degrees and millimetres.
struct lidarScanPoint_t {
        float angle = 0;
        float dist = 0;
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
        // Returns true with a complete scan sorted by angle when one is ready.
        bool readScan(lidarScan_t& scan, int timeoutMs);

    private:
        struct Impl;
        std::unique_ptr<Impl> impl;
};
