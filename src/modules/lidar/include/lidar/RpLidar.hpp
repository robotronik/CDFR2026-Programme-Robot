#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "lidar/RpProtocol.hpp"

// Minimal synchronous RPLIDAR link (serial port + protocol subset) used by
// Lidar. Owns the serial file descriptor and the incremental scan state.
class RpLidar {
    public:
        RpLidar() = default;
        ~RpLidar();

        RpLidar(const RpLidar&) = delete;
        RpLidar& operator=(const RpLidar&) = delete;

        bool open(const char* device, int baudrate);
        void close();

        bool getInfo(rplidar::rpDeviceInfo_t& info);
        bool getHealth(rplidar::rpHealth_t& health);
        bool getScanModes(std::vector<rplidar::rpScanMode_t>& modes);

        bool startScan();
        void stop();

    // Reads whatever scan data is available within timeoutMs. Returns true when
    // a complete 360-degree scan was assembled; partial data is kept between
    // calls so a zero timeout stays non-blocking.
        bool readScan(std::vector<rplidar::rpNode_t>& out, int timeoutMs);

    private:
        bool sendCommand(uint8_t cmd, const std::vector<uint8_t>& payload);
        bool transact(uint8_t cmd, const std::vector<uint8_t>& payload, uint8_t answerType,
                      std::vector<uint8_t>& response, int timeoutMs);
        bool readResponseHeader(rplidar::rpResponseHeader_t& header, int timeoutMs);
        bool readExact(uint8_t* destination, size_t count, int timeoutMs);
        bool fillRx(int timeoutMs);
        bool fillUntil(size_t count, std::chrono::steady_clock::time_point deadline);
        bool configSupported(bool& supported);
        bool getLidarConf(uint32_t type, const std::vector<uint8_t>& extra, std::vector<uint8_t>& out);
        bool queryU8(uint32_t type, const std::vector<uint8_t>& extra, uint8_t& value);
        bool queryU16(uint32_t type, const std::vector<uint8_t>& extra, uint16_t& value);
        bool queryU32(uint32_t type, const std::vector<uint8_t>& extra, uint32_t& value);
        bool getTypicalMode(uint16_t& modeId);

        void processScanPayload(const uint8_t* data, size_t length);
        void feedNode(const rplidar::rpNode_t& node);
        void resetScanState();

        int fd = -1;
        std::vector<uint8_t> rx;
        rplidar::rpDeviceInfo_t info;
        bool hasInfo = false;

        uint8_t answerType = 0;
        size_t scanPayloadLength = 0;
        rplidar::rpCapsuleState_t capsuleState;

        std::vector<rplidar::rpNode_t> currentScan;
        std::vector<rplidar::rpNode_t> readyScan;
        bool hasReadyScan = false;
};
