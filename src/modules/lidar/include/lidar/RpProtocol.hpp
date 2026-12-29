#pragma once

#include <cstddef>
#include <cstdint>

// Minimal RPLIDAR A2M12 protocol layer, derived from Slamtec's public
// "RPLIDAR Interface Protocol and Application Notes" (rev 2.1):
// https://www.slamtec.com  (LR001_SLAMTEC_rplidar_protocol_v2.1_en.pdf)
namespace rplidar {

constexpr uint8_t CMD_SYNC_BYTE = 0xA5;
constexpr uint8_t ANS_SYNC_BYTE1 = 0xA5;
constexpr uint8_t ANS_SYNC_BYTE2 = 0x5A;
constexpr uint8_t CMD_HAS_PAYLOAD = 0x80;

constexpr uint8_t CMD_STOP = 0x25;
constexpr uint8_t CMD_SCAN = 0x20;
constexpr uint8_t CMD_GET_INFO = 0x50;
constexpr uint8_t CMD_GET_HEALTH = 0x52;
constexpr uint8_t CMD_EXPRESS_SCAN = 0x82;
constexpr uint8_t CMD_GET_LIDAR_CONF = 0x84;

constexpr uint8_t ANS_TYPE_DEVINFO = 0x04;
constexpr uint8_t ANS_TYPE_DEVHEALTH = 0x06;
constexpr uint8_t ANS_TYPE_GET_LIDAR_CONF = 0x20;
constexpr uint8_t ANS_TYPE_MEASUREMENT = 0x81;
constexpr uint8_t ANS_TYPE_CAPSULED = 0x82;
constexpr uint8_t ANS_TYPE_CAPSULED_ULTRA = 0x84;

constexpr size_t NORMAL_NODE_SIZE = 5;
constexpr size_t CAPSULE_SIZE = 84;
constexpr size_t ULTRA_CAPSULE_SIZE = 132;

constexpr uint32_t CONF_SCAN_MODE_US_PER_SAMPLE = 0x71;
constexpr uint32_t CONF_SCAN_MODE_ANS_TYPE = 0x75;
constexpr uint32_t CONF_SCAN_MODE_TYPICAL = 0x7C;

constexpr uint8_t HEALTH_STATUS_ERROR = 2;

constexpr uint8_t QUALITY_SHIFT = 2;
constexpr uint8_t HQ_FLAG_SYNCBIT = 0x1;
constexpr uint8_t MEASUREMENT_CHECKBIT = 0x1;
constexpr uint8_t MEASUREMENT_ANGLE_SHIFT = 1;

constexpr uint8_t CAPSULE_SYNC_1 = 0xA;
constexpr uint8_t CAPSULE_SYNC_2 = 0x5;
constexpr uint16_t CAPSULE_SYNCBIT = 0x8000;

constexpr int MAX_SCAN_NODES = 8192;

struct rpNode_t {
        uint16_t angleZQ14 = 0;
        uint32_t distMmQ2 = 0;
        uint8_t quality = 0;
        uint8_t flag = 0;
};

struct rpDeviceInfo_t {
        uint8_t model = 0;
        uint16_t firmwareVersion = 0;
        uint8_t hardwareVersion = 0;
        uint8_t serialNumber[16] = {};
};

struct rpHealth_t {
        uint8_t status = 0;
        uint16_t errorCode = 0;
};

struct rpResponseHeader_t {
        uint32_t length = 0;
        uint8_t type = 0;
        bool loop = false;
};

// The capsule format interpolates a capsule against the previous one, so the
// decoder keeps the last payload between calls.
struct rpCapsuleState_t {
        bool hasPrevious = false;
        uint8_t previous[CAPSULE_SIZE] = {};
};

struct rpUltraCapsuleState_t {
        bool hasPrevious = false;
        uint8_t previous[ULTRA_CAPSULE_SIZE] = {};
};

uint16_t readU16LE(const uint8_t* data);
uint32_t readU32LE(const uint8_t* data);
void writeU32LE(uint8_t* data, uint32_t value);

size_t encodeRequest(uint8_t cmd, const uint8_t* payload, size_t payloadSize, uint8_t* frame);
bool parseResponseHeader(const uint8_t* data, size_t size, rpResponseHeader_t& header);

bool decodeNormalNode(const uint8_t* data, size_t size, rpNode_t& node);
bool decodeCapsulePayload(rpCapsuleState_t& state, const uint8_t* data, size_t size,
                          rpNode_t* nodes, int& count, int maxCount, bool& newScan);
bool decodeUltraCapsulePayload(rpUltraCapsuleState_t& state, const uint8_t* data, size_t size,
                               rpNode_t* nodes, int& count, int maxCount, bool& newScan);

// Sorts nodes by angle and fills the gaps of invalid samples, matching the
// SDK's ascendScanData so downstream analysis sees an ordered scan.
bool ascendScan(rpNode_t* nodes, size_t count);

} // namespace rplidar
