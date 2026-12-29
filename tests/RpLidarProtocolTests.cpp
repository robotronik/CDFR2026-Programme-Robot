#include "lidar/RpProtocol.hpp"
#include "utils/logger.hpp"

#include <cstring>
#include <string>

static bool check(bool condition, const std::string& message) {
    if (!condition) LOG_WARNING("RPLIDAR protocol test failed: ", message);
    return condition;
}

static uint16_t makeAngle(float degrees) {
    return static_cast<uint16_t>(degrees * 16384.f / 90.f);
}

static void fillCapsule(uint8_t* buffer, uint16_t startAngleSyncQ6, uint16_t distanceQ2) {
    std::memset(buffer, 0, 84);
    buffer[2] = static_cast<uint8_t>(startAngleSyncQ6 & 0xFF);
    buffer[3] = static_cast<uint8_t>(startAngleSyncQ6 >> 8);
    buffer[4] = static_cast<uint8_t>(distanceQ2 & 0xFF);
    buffer[5] = static_cast<uint8_t>(distanceQ2 >> 8);

    uint8_t checksum = 0;
    for (int i = 2; i < 84; i++)
        checksum ^= buffer[i];
    buffer[0] = static_cast<uint8_t>((0xA << 4) | (checksum & 0xF));
    buffer[1] = static_cast<uint8_t>((0x5 << 4) | ((checksum >> 4) & 0xF));
}

static void fillUltraCapsule(uint8_t* buffer, uint16_t startAngleSyncQ6, uint32_t combinedX3) {
    std::memset(buffer, 0, rplidar::ULTRA_CAPSULE_SIZE);
    buffer[2] = static_cast<uint8_t>(startAngleSyncQ6 & 0xFF);
    buffer[3] = static_cast<uint8_t>(startAngleSyncQ6 >> 8);
    for (int i = 0; i < 32; i++) {
        buffer[4 + i * 4] = static_cast<uint8_t>(combinedX3 & 0xFF);
        buffer[5 + i * 4] = static_cast<uint8_t>((combinedX3 >> 8) & 0xFF);
        buffer[6 + i * 4] = static_cast<uint8_t>((combinedX3 >> 16) & 0xFF);
        buffer[7 + i * 4] = static_cast<uint8_t>((combinedX3 >> 24) & 0xFF);
    }

    uint8_t checksum = 0;
    for (size_t i = 2; i < rplidar::ULTRA_CAPSULE_SIZE; i++)
        checksum ^= buffer[i];
    buffer[0] = static_cast<uint8_t>((0xA << 4) | (checksum & 0xF));
    buffer[1] = static_cast<uint8_t>((0x5 << 4) | ((checksum >> 4) & 0xF));
}

bool test_rpLidarProtocol() {
    bool ok = true;

    // Request framing: no payload.
    {
        uint8_t frame[32];
        size_t frameSize = rplidar::encodeRequest(rplidar::CMD_GET_INFO, nullptr, 0, frame);
        ok &= check(frameSize == 2 && frame[0] == 0xA5 && frame[1] == 0x50, "GET_INFO frame");
    }

    // Request framing: payload + XOR checksum.
    {
        uint8_t payload[4] = {0x70, 0x00, 0x00, 0x00};
        uint8_t frame[32];
        size_t frameSize = rplidar::encodeRequest(rplidar::CMD_GET_LIDAR_CONF, payload, sizeof(payload), frame);
        uint8_t expectedChecksum = 0;
        for (size_t i = 0; i + 1 < frameSize; i++)
            expectedChecksum ^= frame[i];
        ok &= check(frameSize == 2 + 1 + sizeof(payload) + 1, "config frame size");
        ok &= check(frame[2] == sizeof(payload), "config frame payload size");
        ok &= check(frame[frameSize - 1] == expectedChecksum, "config frame checksum");
    }

    // Response header: 30-bit length + loop flag + type.
    {
        uint8_t header[7] = {0xA5, 0x5A, 0x54, 0x00, 0x00, 0x40, 0x82};
        rplidar::rpResponseHeader_t parsed;
        ok &= check(rplidar::parseResponseHeader(header, sizeof(header), parsed), "header parse");
        ok &= check(parsed.length == 84, "header length");
        ok &= check(parsed.loop, "header loop flag");
        ok &= check(parsed.type == 0x82, "header type");
        header[0] = 0x00;
        ok &= check(!rplidar::parseResponseHeader(header, sizeof(header), parsed), "reject bad sync");
    }

    // Normal node decode (5 bytes).
    {
        rplidar::rpNode_t node;
        uint8_t raw[5] = {0x01, 0x01, 0x00, 0x04, 0x00};
        ok &= check(rplidar::decodeNormalNode(raw, sizeof(raw), node), "normal node decode");
        ok &= check(node.distMmQ2 == 4, "normal node distance");
        raw[0] = 0x00; // sync bit and inverse missing
        ok &= check(!rplidar::decodeNormalNode(raw, sizeof(raw), node), "reject bad normal node");
    }

    // Capsule decode: first capsule buffers, second interpolates.
    {
        rplidar::rpCapsuleState_t state;
        rplidar::rpNode_t nodes[64];
        int nodeCount = 0;
        bool newScan = false;

        uint8_t capsule[84];
        fillCapsule(capsule, 0x0040, 1000);
        ok &= check(rplidar::decodeCapsulePayload(state, capsule, sizeof(capsule), nodes, nodeCount, 64, newScan), "first capsule");
        ok &= check(nodeCount == 0, "first capsule emits nothing");
        ok &= check(!newScan, "first capsule not a new scan");

        fillCapsule(capsule, 0x0080, 2000);
        ok &= check(rplidar::decodeCapsulePayload(state, capsule, sizeof(capsule), nodes, nodeCount, 64, newScan), "second capsule");
        ok &= check(nodeCount == 32, "second capsule emits 32 nodes");
        ok &= check(nodes[0].distMmQ2 == 1000, "interpolated distance comes from previous capsule");
        ok &= check(nodes[0].quality != 0, "interpolated quality");

        // Corrupt checksum: rejected and state reset.
        fillCapsule(capsule, 0x00C0, 3000);
        capsule[10] ^= 0xFF;
        ok &= check(!rplidar::decodeCapsulePayload(state, capsule, sizeof(capsule), nodes, nodeCount, 64, newScan), "reject bad checksum");
        ok &= check(!state.hasPrevious, "state reset after bad checksum");

        // Sync bit marks a new scan and discards the previous capsule.
        fillCapsule(capsule, 0x8040, 4000);
        ok &= check(rplidar::decodeCapsulePayload(state, capsule, sizeof(capsule), nodes, nodeCount, 64, newScan), "new scan capsule");
        ok &= check(newScan, "new scan flag");
        ok &= check(nodeCount == 0, "new scan capsule emits nothing");
    }

    // Ultra capsule decode: 96 samples per packet, interpolated from the previous capsule.
    {
        rplidar::rpUltraCapsuleState_t state;
        rplidar::rpNode_t nodes[96];
        int nodeCount = 0;
        bool newScan = false;

        uint8_t capsule[rplidar::ULTRA_CAPSULE_SIZE];
        fillUltraCapsule(capsule, 0x0000, 100);
        ok &= check(rplidar::decodeUltraCapsulePayload(state, capsule, sizeof(capsule), nodes, nodeCount, 96, newScan), "first ultra capsule");
        ok &= check(nodeCount == 0, "first ultra capsule emits nothing");
        ok &= check(!newScan, "first ultra capsule not a new scan");

        fillUltraCapsule(capsule, 0x0040, 100);
        ok &= check(rplidar::decodeUltraCapsulePayload(state, capsule, sizeof(capsule), nodes, nodeCount, 96, newScan), "second ultra capsule");
        ok &= check(nodeCount == 96, "second ultra capsule emits 96 nodes");
        ok &= check(nodes[0].distMmQ2 == 400, "ultra capsule major distance");
        ok &= check(nodes[95].distMmQ2 == 400, "ultra capsule last distance");
        ok &= check(nodes[0].quality != 0, "ultra capsule quality");

        fillUltraCapsule(capsule, 0x8040, 100);
        ok &= check(rplidar::decodeUltraCapsulePayload(state, capsule, sizeof(capsule), nodes, nodeCount, 96, newScan), "ultra new scan capsule");
        ok &= check(newScan, "ultra new scan flag");
        ok &= check(nodeCount == 0, "ultra new scan capsule emits nothing");

        fillUltraCapsule(capsule, 0x0080, 100);
        capsule[10] ^= 0xFF;
        ok &= check(!rplidar::decodeUltraCapsulePayload(state, capsule, sizeof(capsule), nodes, nodeCount, 96, newScan), "reject bad ultra checksum");
        ok &= check(!state.hasPrevious, "ultra state reset after bad checksum");
    }

    // ascendScan sorts by angle and rejects an all-invalid scan.
    {
        rplidar::rpNode_t nodes[4] = {};
        nodes[0].angleZQ14 = makeAngle(180.f);
        nodes[0].distMmQ2 = 100;
        nodes[1].angleZQ14 = makeAngle(0.f);
        nodes[1].distMmQ2 = 100;
        nodes[2].angleZQ14 = makeAngle(270.f);
        nodes[2].distMmQ2 = 100;
        nodes[3].angleZQ14 = makeAngle(90.f);
        nodes[3].distMmQ2 = 100;

        ok &= check(rplidar::ascendScan(nodes, 4), "ascend valid scan");
        for (int i = 1; i < 4; i++) {
            float prev = nodes[i - 1].angleZQ14 * 90.f / 16384.f;
            float cur = nodes[i].angleZQ14 * 90.f / 16384.f;
            ok &= check(prev <= cur, "ascend sorted");
        }

        rplidar::rpNode_t invalid[2] = {};
        ok &= check(!rplidar::ascendScan(invalid, 2), "ascend rejects all-invalid scan");
    }

    return ok;
}
