#include "lidar/RpProtocol.hpp"

#include <cstdlib>
#include <cstring>

namespace rplidar {

uint16_t readU16LE(const uint8_t* data) {
    return static_cast<uint16_t>(data[0]) | (static_cast<uint16_t>(data[1]) << 8);
}

uint32_t readU32LE(const uint8_t* data) {
    return static_cast<uint32_t>(data[0]) |
           (static_cast<uint32_t>(data[1]) << 8) |
           (static_cast<uint32_t>(data[2]) << 16) |
           (static_cast<uint32_t>(data[3]) << 24);
}

void writeU32LE(uint8_t* data, uint32_t value) {
    data[0] = static_cast<uint8_t>(value & 0xFF);
    data[1] = static_cast<uint8_t>((value >> 8) & 0xFF);
    data[2] = static_cast<uint8_t>((value >> 16) & 0xFF);
    data[3] = static_cast<uint8_t>((value >> 24) & 0xFF);
}

size_t encodeRequest(uint8_t cmd, const uint8_t* payload, size_t payloadSize, uint8_t* frame) {
    size_t size = 0;
    uint8_t checksum = CMD_SYNC_BYTE ^ cmd;
    frame[size] = CMD_SYNC_BYTE;
    size++;
    frame[size] = cmd;
    size++;

    if (cmd & CMD_HAS_PAYLOAD) {
        frame[size] = static_cast<uint8_t>(payloadSize);
        size++;
        checksum ^= static_cast<uint8_t>(payloadSize);
        for (size_t i = 0; i < payloadSize; i++) {
            frame[size] = payload[i];
            size++;
            checksum ^= payload[i];
        }
        frame[size] = checksum;
        size++;
    }
    return size;
}

bool parseResponseHeader(const uint8_t* data, size_t size, rpResponseHeader_t& header) {
    if (size < 7) return false;
    if (data[0] != ANS_SYNC_BYTE1 || data[1] != ANS_SYNC_BYTE2) return false;

    uint32_t word = readU32LE(data + 2);
    header.loop = ((word >> 30) & 0x1) != 0;
    header.length = word & 0x3FFFFFFF;
    header.type = data[6];
    return true;
}

bool decodeNormalNode(const uint8_t* data, size_t size, rpNode_t& node) {
    if (size < 5) return false;

    uint8_t syncQuality = data[0];
    uint16_t angleQ6Checkbit = readU16LE(data + 1);
    uint16_t distanceQ2 = readU16LE(data + 3);

    // A valid node has a sync bit and its inverse in the quality byte, and the
    // check bit set in the angle word.
    if ((((syncQuality >> 1) ^ syncQuality) & 0x1) == 0) return false;
    if ((angleQ6Checkbit & MEASUREMENT_CHECKBIT) == 0) return false;

    node.flag = syncQuality & HQ_FLAG_SYNCBIT;
    node.quality = static_cast<uint8_t>((syncQuality >> QUALITY_SHIFT) << QUALITY_SHIFT);
    node.distMmQ2 = distanceQ2;
    node.angleZQ14 = static_cast<uint16_t>((((angleQ6Checkbit >> MEASUREMENT_ANGLE_SHIFT) << 8) / 90));
    return true;
}

static size_t capsuleCabinOffset(size_t index) {
    return 4 + index * 5;
}

bool decodeCapsulePayload(rpCapsuleState_t& state, const uint8_t* data, size_t size,
                          rpNode_t* nodes, int& count, int maxCount, bool& newScan) {
    count = 0;
    newScan = false;
    if (size < sizeof(state.previous)) return false;

    if ((data[0] >> 4) != CAPSULE_SYNC_1 || (data[1] >> 4) != CAPSULE_SYNC_2) {
        state.hasPrevious = false;
        return false;
    }

    uint8_t receivedChecksum = static_cast<uint8_t>((data[0] & 0xF) | ((data[1] & 0xF) << 4));
    uint8_t checksum = 0;
    for (size_t i = 2; i < sizeof(state.previous); i++)
        checksum ^= data[i];
    if (checksum != receivedChecksum) {
        state.hasPrevious = false;
        return false;
    }

    uint16_t currentStartAngleSyncQ6 = readU16LE(data + 2);
    newScan = (currentStartAngleSyncQ6 & CAPSULE_SYNCBIT) != 0;
    if (newScan) state.hasPrevious = false;

    if (state.hasPrevious) {
        uint16_t previousStartAngleSyncQ6 = readU16LE(state.previous + 2);
        int currentStartAngleQ8 = (currentStartAngleSyncQ6 & 0x7FFF) << 2;
        int prevStartAngleQ8 = (previousStartAngleSyncQ6 & 0x7FFF) << 2;

        int diffAngleQ8 = currentStartAngleQ8 - prevStartAngleQ8;
        if (prevStartAngleQ8 > currentStartAngleQ8) diffAngleQ8 += (360 << 8);

        int angleIncQ16 = diffAngleQ8 << 3;
        int currentAngleRawQ16 = prevStartAngleQ8 << 8;

        for (int pos = 0; pos < 16; pos++) {
            const uint8_t* cabin = state.previous + capsuleCabinOffset(static_cast<size_t>(pos));
            uint16_t distanceAngle1 = readU16LE(cabin);
            uint16_t distanceAngle2 = readU16LE(cabin + 2);
            uint8_t offsetAnglesQ3 = cabin[4];

            int distQ2[2] = {distanceAngle1 & 0xFFFC, distanceAngle2 & 0xFFFC};
            int angleOffset1Q3 = (offsetAnglesQ3 & 0xF) | ((distanceAngle1 & 0x3) << 4);
            int angleOffset2Q3 = (offsetAnglesQ3 >> 4) | ((distanceAngle2 & 0x3) << 4);

            int angleQ6[2];
            int syncBit[2];

            angleQ6[0] = (currentAngleRawQ16 - (angleOffset1Q3 << 13)) >> 10;
            syncBit[0] = (((currentAngleRawQ16 + angleIncQ16) % (360 << 16)) < angleIncQ16) ? 1 : 0;
            currentAngleRawQ16 += angleIncQ16;

            angleQ6[1] = (currentAngleRawQ16 - (angleOffset2Q3 << 13)) >> 10;
            syncBit[1] = (((currentAngleRawQ16 + angleIncQ16) % (360 << 16)) < angleIncQ16) ? 1 : 0;
            currentAngleRawQ16 += angleIncQ16;

            for (int cpos = 0; cpos < 2; cpos++) {
                if (angleQ6[cpos] < 0) angleQ6[cpos] += (360 << 6);
                if (angleQ6[cpos] >= (360 << 6)) angleQ6[cpos] -= (360 << 6);

                rpNode_t node;
                node.flag = static_cast<uint8_t>(syncBit[cpos] | ((!syncBit[cpos]) << 1));
                node.quality = static_cast<uint8_t>(distQ2[cpos] ? (0x2F << QUALITY_SHIFT) : 0);
                node.angleZQ14 = static_cast<uint16_t>((angleQ6[cpos] << 8) / 90);
                node.distMmQ2 = static_cast<uint32_t>(distQ2[cpos]);
                if (count < maxCount) {
                    nodes[count] = node;
                    count++;
                }
            }
        }
    }

    std::memcpy(state.previous, data, sizeof(state.previous));
    state.hasPrevious = true;
    return true;
}

static float nodeAngle(const rpNode_t& node) {
    return node.angleZQ14 * 90.f / 16384.f;
}

static void setNodeAngle(rpNode_t& node, float angle) {
    node.angleZQ14 = static_cast<uint16_t>(static_cast<uint32_t>(angle * 16384.f / 90.f));
}

static int compareNodeAngle(const void* left, const void* right) {
    const rpNode_t* a = static_cast<const rpNode_t*>(left);
    const rpNode_t* b = static_cast<const rpNode_t*>(right);
    float angleA = nodeAngle(*a);
    float angleB = nodeAngle(*b);
    if (angleA < angleB) return -1;
    if (angleA > angleB) return 1;
    return 0;
}

bool ascendScan(rpNode_t* nodes, size_t count) {
    if (count == 0) return false;

    float incOriginAngle = 360.f / static_cast<float>(count);

    size_t i = 0;
    for (i = 0; i < count; i++) {
        if (nodes[i].distMmQ2 == 0) continue;
        while (i != 0) {
            i--;
            float expectAngle = nodeAngle(nodes[i + 1]) - incOriginAngle;
            if (expectAngle < 0.0f) expectAngle = 0.0f;
            setNodeAngle(nodes[i], expectAngle);
        }
        break;
    }
    if (i == count) return false;

    int tail = static_cast<int>(count) - 1;
    for (; tail >= 0; tail--) {
        if (nodes[tail].distMmQ2 == 0) continue;
        while (tail != static_cast<int>(count) - 1) {
            tail++;
            float expectAngle = nodeAngle(nodes[tail - 1]) + incOriginAngle;
            if (expectAngle > 360.0f) expectAngle -= 360.0f;
            setNodeAngle(nodes[tail], expectAngle);
        }
        break;
    }

    float frontAngle = nodeAngle(nodes[0]);
    for (size_t k = 1; k < count; k++) {
        if (nodes[k].distMmQ2 != 0) continue;
        float expectAngle = frontAngle + k * incOriginAngle;
        if (expectAngle > 360.0f) expectAngle -= 360.0f;
        setNodeAngle(nodes[k], expectAngle);
    }

    qsort(nodes, count, sizeof(rpNode_t), compareNodeAngle);
    return true;
}

} // namespace rplidar
