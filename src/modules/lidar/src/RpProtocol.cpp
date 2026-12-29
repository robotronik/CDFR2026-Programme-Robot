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

static uint32_t varBitScaleDecode(uint32_t scaled, uint32_t& scaleLevel) {
    static const uint32_t kScaledBase[] = {3328, 1792, 1280, 512, 0};
    static const uint32_t kScaledLevel[] = {4, 3, 2, 1, 0};
    static const uint32_t kTargetBase[] = {1u << 14, 1u << 12, 1u << 11, 1u << 9, 0};

    for (int i = 0; i < 5; i++) {
        int remain = static_cast<int>(scaled) - static_cast<int>(kScaledBase[i]);
        if (remain >= 0) {
            scaleLevel = kScaledLevel[i];
            return kTargetBase[i] + (static_cast<uint32_t>(remain) << scaleLevel);
        }
    }
    return 0;
}

bool decodeUltraCapsulePayload(rpUltraCapsuleState_t& state, const uint8_t* data, size_t size,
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

        int angleIncQ16 = (diffAngleQ8 << 3) / 3;
        int currentAngleRawQ16 = prevStartAngleQ8 << 8;

        for (int pos = 0; pos < 32; pos++) {
            uint32_t combinedX3 = readU32LE(state.previous + 4 + pos * 4);

            int distMajor = static_cast<int>(combinedX3 & 0xFFF);
            int distPredict1 = (static_cast<int>(combinedX3 << 10)) >> 22;
            int distPredict2 = static_cast<int>(combinedX3) >> 22;
            int distMajor2;

            uint32_t scaleLevel1 = 0;
            uint32_t scaleLevel2 = 0;

            if (pos == 31)
                distMajor2 = static_cast<int>(readU32LE(data + 4) & 0xFFF);
            else
                distMajor2 = static_cast<int>(readU32LE(state.previous + 4 + (pos + 1) * 4) & 0xFFF);

            distMajor = static_cast<int>(varBitScaleDecode(static_cast<uint32_t>(distMajor), scaleLevel1));
            distMajor2 = static_cast<int>(varBitScaleDecode(static_cast<uint32_t>(distMajor2), scaleLevel2));

            int distBase1 = distMajor;
            int distBase2 = distMajor2;
            if (!distMajor && distMajor2) {
                distBase1 = distMajor2;
                scaleLevel1 = scaleLevel2;
            }

            int distQ2[3];
            distQ2[0] = distMajor << 2;
            if (static_cast<uint32_t>(distPredict1) == 0xFFFFFE00 || static_cast<uint32_t>(distPredict1) == 0x1FF) {
                distQ2[1] = 0;
            } else {
                distPredict1 = distPredict1 << scaleLevel1;
                distQ2[1] = (distPredict1 + distBase1) << 2;
            }

            if (static_cast<uint32_t>(distPredict2) == 0xFFFFFE00 || static_cast<uint32_t>(distPredict2) == 0x1FF) {
                distQ2[2] = 0;
            } else {
                distPredict2 = distPredict2 << scaleLevel2;
                distQ2[2] = (distPredict2 + distBase2) << 2;
            }

            for (int cabin = 0; cabin < 3; cabin++) {
                int syncBit = (((currentAngleRawQ16 + angleIncQ16) % (360 << 16)) < angleIncQ16) ? 1 : 0;

                int offsetAngleMeanQ16 = static_cast<int>(7.5 * 3.1415926535 * (1 << 16) / 180.0);
                if (distQ2[cabin] >= (50 * 4)) {
                    const int k1 = 98361;
                    const int k2 = static_cast<int>(k1 / distQ2[cabin]);
                    offsetAngleMeanQ16 = static_cast<int>(8 * 3.1415926535 * (1 << 16) / 180) -
                                         (k2 << 6) - (k2 * k2 * k2) / 98304;
                }

                int angleQ6 = (currentAngleRawQ16 -
                               static_cast<int>(offsetAngleMeanQ16 * 180 / 3.14159265)) >>
                              10;
                currentAngleRawQ16 += angleIncQ16;

                if (angleQ6 < 0) angleQ6 += (360 << 6);
                if (angleQ6 >= (360 << 6)) angleQ6 -= (360 << 6);

                rpNode_t node;
                node.flag = static_cast<uint8_t>(syncBit | ((!syncBit) << 1));
                node.quality = static_cast<uint8_t>(distQ2[cabin] ? (0x2F << QUALITY_SHIFT) : 0);
                node.angleZQ14 = static_cast<uint16_t>((angleQ6 << 8) / 90);
                node.distMmQ2 = static_cast<uint32_t>(distQ2[cabin]);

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
