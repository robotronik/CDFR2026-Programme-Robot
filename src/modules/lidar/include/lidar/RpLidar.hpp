#pragma once

#include <cstddef>
#include <cstdint>

#include "lidar/LidarDriver.hpp"
#include "lidar/RpProtocol.hpp"

constexpr int RP_RX_BUFFER_SIZE = 4096;
constexpr int RP_RESPONSE_BUFFER_SIZE = 256;
constexpr int RP_MAX_SCAN_MODES = 8;

// RPLIDAR A2M12 protocol implementation: synchronous serial link and the
// minimal protocol subset. Owns the serial file descriptor and scan state.
class RpLidar {
    public:
        RpLidar() = default;
        ~RpLidar();

        RpLidar(const RpLidar&) = delete;
        RpLidar& operator=(const RpLidar&) = delete;

        bool open();
        void close();
        void logInfo();

        bool startScan();
        void stop();

        bool readScan(lidarScan_t& out, int timeoutMs);

    private:
        bool getInfo(rplidar::rpDeviceInfo_t& outInfo);
        bool getHealth(rplidar::rpHealth_t& health);
        bool getScanModes();
        bool readScanNodes(rplidar::rpNode_t* out, int& outCount, int maxCount, int timeoutMs);
        bool sendCommand(uint8_t cmd, const uint8_t* payload, size_t payloadSize);
        bool transact(uint8_t cmd, const uint8_t* payload, size_t payloadSize, uint8_t answerType,
                      uint8_t* response, size_t responseCapacity, size_t& responseSize, int timeoutMs);
        bool readResponseHeader(rplidar::rpResponseHeader_t& header, int timeoutMs);
        bool readExact(uint8_t* destination, size_t count, int timeoutMs);
        bool fillRx(int timeoutMs);
        bool fillUntil(size_t count, unsigned long deadline);
        bool configSupported(bool& supported);
        bool getLidarConf(uint32_t type, const uint8_t* extra, size_t extraSize,
                          uint8_t* out, size_t outCapacity, size_t& outSize);
        bool queryU8(uint32_t type, const uint8_t* extra, size_t extraSize, uint8_t& value);
        bool queryU16(uint32_t type, const uint8_t* extra, size_t extraSize, uint16_t& value);
        bool queryU32(uint32_t type, const uint8_t* extra, size_t extraSize, uint32_t& value);
        bool getTypicalMode(uint16_t& modeId);

        void processScanPayload(const uint8_t* data, size_t length);
        void feedNode(const rplidar::rpNode_t& node);
        void resetScanState();

        int fd = -1;
        uint8_t rx[RP_RX_BUFFER_SIZE];
        size_t rxCount = 0;
        rplidar::rpDeviceInfo_t info;
        rplidar::rpScanMode_t scanModes[RP_MAX_SCAN_MODES];
        int scanModeCount = 0;
        rplidar::rpHealth_t health;
        bool hasInfo = false;

        uint8_t answerType = 0;
        size_t scanPayloadLength = 0;
        rplidar::rpCapsuleState_t capsuleState;

        rplidar::rpNode_t currentScan[rplidar::MAX_SCAN_NODES];
        int currentCount = 0;
        rplidar::rpNode_t readyScan[rplidar::MAX_SCAN_NODES];
        int readyCount = 0;
        bool hasReadyScan = false;
};
