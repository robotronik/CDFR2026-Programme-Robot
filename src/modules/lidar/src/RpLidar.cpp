#include "lidar/RpLidar.hpp"

#include "utils/logger.hpp"
#include "utils/utils.h"

#include <asm/ioctls.h>
#include <asm/termbits.h>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <iomanip>
#include <poll.h>
#include <sstream>
#include <sys/ioctl.h>
#include <unistd.h>

extern "C" int tcflush(int fildes, int queue_selector);

namespace {

constexpr const char* LIDAR_DEVICE_PATH = "/dev/ttyAMA0";
constexpr int LIDAR_BAUDRATE = 256000;
constexpr int DEFAULT_TIMEOUT_MS = 1000;
constexpr int STOP_DELAY_US = 100 * 1000;
constexpr size_t REQUEST_BUFFER_SIZE = 32;
constexpr size_t READ_CHUNK_SIZE = 1024;
constexpr int CAPSULE_NODE_BUFFER_SIZE = 64;

int remainingMs(unsigned long deadline) {
    unsigned long now = _millis();
    if (now >= deadline) return -1;
    return static_cast<int>(deadline - now);
}

std::string formatSerialNumber(const uint8_t* serialNumber) {
    std::ostringstream stream;
    stream << std::hex << std::uppercase << std::setfill('0');
    for (int i = 0; i < 16; i++) {
        stream << std::setw(2) << static_cast<int>(serialNumber[i]);
    }
    return stream.str();
}

std::string formatFirmwareVersion(uint16_t firmwareVersion) {
    std::ostringstream stream;
    stream << (firmwareVersion >> 8) << "."
           << std::setw(2) << std::setfill('0') << (firmwareVersion & 0xFF);
    return stream.str();
}

} // namespace

RpLidar::~RpLidar() {
    close();
}

bool RpLidar::open() {
    close();

    fd = ::open(LIDAR_DEVICE_PATH, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        LOG_ERROR("Cannot open lidar port ", LIDAR_DEVICE_PATH, ": ", std::strerror(errno));
        return false;
    }

    struct termios2 settings;
    std::memset(&settings, 0, sizeof(settings));
    settings.c_cflag = BOTHER | CS8 | CLOCAL | CREAD;
    settings.c_cflag &= ~(CSTOPB | PARENB | CRTSCTS);
    settings.c_iflag &= ~(IXON | IXOFF | IXANY);
    settings.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    settings.c_oflag &= ~OPOST;
    settings.c_cc[VMIN] = 0;
    settings.c_cc[VTIME] = 0;
    settings.c_ispeed = static_cast<speed_t>(LIDAR_BAUDRATE);
    settings.c_ospeed = static_cast<speed_t>(LIDAR_BAUDRATE);

    if (ioctl(fd, TCSETS2, &settings) != 0) {
        LOG_ERROR("Cannot configure lidar serial port: ", std::strerror(errno));
        close();
        return false;
    }

    tcflush(fd, TCIFLUSH);
    rxCount = 0;

    if (!getInfo(info)) {
        LOG_ERROR("Error, cannot retrieve the lidar device info");
        close();
        return false;
    }
    if (!getScanModes()) {
        LOG_ERROR("Error: Unable to retrieve scan modes.");
        close();
        return false;
    }
    if (!getHealth(health)) {
        LOG_ERROR("Error, cannot retrieve the lidar health code");
        close();
        return false;
    }
    if (health.status == rplidar::HEALTH_STATUS_ERROR) {
        LOG_ERROR("Error, slamtec lidar internal error detected. Please reboot the device to retry.");
        close();
        return false;
    }
    return true;
}

void RpLidar::logInfo() {
    LOG_INFO("============================");
    LOG_INFO("SLAMTEC LIDAR S/N: ", formatSerialNumber(info.serialNumber));
    LOG_INFO("Firmware Ver: ", formatFirmwareVersion(info.firmwareVersion));
    LOG_INFO("Hardware Rev: ", static_cast<int>(info.hardwareVersion));
    LOG_INFO("Supported Scan Modes:");
    for (int i = 0; i < scanModeCount; i++) {
        const rplidar::rpScanMode_t& mode = scanModes[i];
        LOG_INFO("Mode ID: ", static_cast<int>(mode.id));
        LOG_INFO("Mode Name: ", mode.name);
        LOG_INFO("Time per Sample: ", mode.usPerSample, " us");
        LOG_INFO("Max Distance: ", mode.maxDistance, " m");
        LOG_INFO("Answer Type: ", static_cast<int>(mode.ansType));
    }
    LOG_INFO("SLAMTEC Lidar health status : ", static_cast<int>(health.status));
    LOG_INFO("============================");
}

void RpLidar::close() {
    if (fd >= 0) {
        ::close(fd);
        fd = -1;
    }
    rxCount = 0;
    scanPayloadLength = 0;
    answerType = 0;
    resetScanState();
}

bool RpLidar::sendCommand(uint8_t cmd, const uint8_t* payload, size_t payloadSize) {
    if (fd < 0) return false;

    uint8_t frame[REQUEST_BUFFER_SIZE];
    size_t frameSize = rplidar::encodeRequest(cmd, payload, payloadSize, frame);
    size_t sent = 0;
    unsigned long deadline = _millis() + DEFAULT_TIMEOUT_MS;

    while (sent < frameSize) {
        ssize_t written = ::write(fd, frame + sent, frameSize - sent);
        if (written > 0) {
            sent += static_cast<size_t>(written);
            continue;
        }
        if (written < 0 && errno == EINTR) continue;
        if (written < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            int remaining = remainingMs(deadline);
            if (remaining < 0) {
                LOG_ERROR("Lidar write timeout");
                return false;
            }
            struct pollfd pfd = {fd, POLLOUT, 0};
            if (poll(&pfd, 1, remaining) <= 0) {
                LOG_ERROR("Lidar write timeout");
                return false;
            }
            continue;
        }
        LOG_ERROR("Lidar write failed: ", std::strerror(errno));
        return false;
    }
    return true;
}

bool RpLidar::fillRx(int timeoutMs) {
    if (fd < 0) return false;

    struct pollfd pfd = {fd, POLLIN, 0};
    int ready = poll(&pfd, 1, timeoutMs);
    if (ready < 0) {
        if (errno == EINTR) return true;
        LOG_ERROR("Lidar poll failed: ", std::strerror(errno));
        return false;
    }
    if (ready == 0) return false;
    if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
        LOG_ERROR("Lidar serial error");
        return false;
    }

    uint8_t buffer[READ_CHUNK_SIZE];
    bool gotData = false;
    for (;;) {
        size_t freeSpace = static_cast<size_t>(RP_RX_BUFFER_SIZE) - rxCount;
        if (freeSpace == 0) break;
        size_t maxRead = freeSpace < sizeof(buffer) ? freeSpace : sizeof(buffer);

        ssize_t count = ::read(fd, buffer, maxRead);
        if (count > 0) {
            std::memcpy(rx + rxCount, buffer, static_cast<size_t>(count));
            rxCount += static_cast<size_t>(count);
            gotData = true;
            continue;
        }
        if (count == 0) break;
        if (errno == EINTR) continue;
        if (errno == EAGAIN || errno == EWOULDBLOCK) break;
        LOG_ERROR("Lidar read failed: ", std::strerror(errno));
        return false;
    }
    return gotData;
}

bool RpLidar::fillUntil(size_t count, unsigned long deadline) {
    while (rxCount < count) {
        int remaining = remainingMs(deadline);
        if (remaining < 0) return false;
        if (!fillRx(remaining)) return false;
    }
    return true;
}

bool RpLidar::readResponseHeader(rplidar::rpResponseHeader_t& header, int timeoutMs) {
    unsigned long deadline = _millis() + timeoutMs;

    for (;;) {
        if (!fillUntil(7, deadline)) return false;

        size_t syncIndex = rxCount;
        for (size_t i = 0; i + 1 < rxCount; i++) {
            if (rx[i] == rplidar::ANS_SYNC_BYTE1 && rx[i + 1] == rplidar::ANS_SYNC_BYTE2) {
                syncIndex = i;
                break;
            }
        }
        if (syncIndex == rxCount) {
            rx[0] = rx[rxCount - 1];
            rxCount = 1;
            continue;
        }
        if (syncIndex > 0) {
            size_t remaining = rxCount - syncIndex;
            std::memmove(rx, rx + syncIndex, remaining);
            rxCount = remaining;
        }

        if (!fillUntil(7, deadline)) return false;
        if (!rplidar::parseResponseHeader(rx, 7, header)) return false;
        size_t remaining = rxCount - 7;
        std::memmove(rx, rx + 7, remaining);
        rxCount = remaining;
        return true;
    }
}

bool RpLidar::readExact(uint8_t* destination, size_t count, int timeoutMs) {
    unsigned long deadline = _millis() + timeoutMs;
    if (!fillUntil(count, deadline)) return false;
    std::memcpy(destination, rx, count);
    size_t remaining = rxCount - count;
    std::memmove(rx, rx + count, remaining);
    rxCount = remaining;
    return true;
}

bool RpLidar::transact(uint8_t cmd, const uint8_t* payload, size_t payloadSize, uint8_t expectedType,
                       uint8_t* response, size_t responseCapacity, size_t& responseSize, int timeoutMs) {
    responseSize = 0;
    if (!sendCommand(cmd, payload, payloadSize)) return false;

    rplidar::rpResponseHeader_t header;
    if (!readResponseHeader(header, timeoutMs)) {
        LOG_ERROR("No lidar response header");
        return false;
    }
    if (header.type != expectedType) {
        LOG_ERROR("Unexpected lidar response type ", static_cast<int>(header.type), ", expected ", static_cast<int>(expectedType));
        return false;
    }
    if (header.length > responseCapacity) {
        LOG_ERROR("Lidar response too large: ", static_cast<int>(header.length));
        return false;
    }

    responseSize = header.length;
    if (!readExact(response, responseSize, timeoutMs)) {
        LOG_ERROR("Incomplete lidar response payload");
        return false;
    }
    return true;
}

bool RpLidar::getInfo(rplidar::rpDeviceInfo_t& outInfo) {
    uint8_t response[RP_RESPONSE_BUFFER_SIZE];
    size_t responseSize = 0;
    if (!transact(rplidar::CMD_GET_INFO, nullptr, 0, rplidar::ANS_TYPE_DEVINFO,
                  response, sizeof(response), responseSize, DEFAULT_TIMEOUT_MS)) return false;
    if (responseSize < 20) {
        LOG_ERROR("Lidar device info too short");
        return false;
    }

    outInfo.model = response[0];
    outInfo.firmwareVersion = rplidar::readU16LE(response + 1);
    outInfo.hardwareVersion = response[3];
    std::memcpy(outInfo.serialNumber, response + 4, 16);

    info = outInfo;
    hasInfo = true;
    return true;
}

bool RpLidar::getHealth(rplidar::rpHealth_t& outHealth) {
    uint8_t response[RP_RESPONSE_BUFFER_SIZE];
    size_t responseSize = 0;
    if (!transact(rplidar::CMD_GET_HEALTH, nullptr, 0, rplidar::ANS_TYPE_DEVHEALTH,
                  response, sizeof(response), responseSize, DEFAULT_TIMEOUT_MS)) return false;
    if (responseSize < 3) {
        LOG_ERROR("Lidar health response too short");
        return false;
    }

    outHealth.status = response[0];
    outHealth.errorCode = rplidar::readU16LE(response + 1);
    return true;
}

bool RpLidar::getLidarConf(uint32_t type, const uint8_t* extra, size_t extraSize,
                           uint8_t* out, size_t outCapacity, size_t& outSize) {
    outSize = 0;
    if (extraSize > 4) return false;

    uint8_t payload[8];
    rplidar::writeU32LE(payload, type);
    for (size_t i = 0; i < extraSize; i++) {
        payload[4 + i] = extra[i];
    }

    uint8_t response[RP_RESPONSE_BUFFER_SIZE];
    size_t responseSize = 0;
    if (!transact(rplidar::CMD_GET_LIDAR_CONF, payload, 4 + extraSize, rplidar::ANS_TYPE_GET_LIDAR_CONF,
                  response, sizeof(response), responseSize, DEFAULT_TIMEOUT_MS)) return false;
    if (responseSize < 4) {
        LOG_ERROR("Lidar config response too short");
        return false;
    }
    if (rplidar::readU32LE(response) != type) {
        LOG_ERROR("Lidar config type mismatch");
        return false;
    }

    size_t payloadSize = responseSize - 4;
    if (payloadSize > outCapacity) payloadSize = outCapacity;
    std::memcpy(out, response + 4, payloadSize);
    outSize = payloadSize;
    return true;
}

bool RpLidar::queryU8(uint32_t type, const uint8_t* extra, size_t extraSize, uint8_t& value) {
    uint8_t raw[RP_RESPONSE_BUFFER_SIZE];
    size_t rawSize = 0;
    if (!getLidarConf(type, extra, extraSize, raw, sizeof(raw), rawSize)) return false;
    if (rawSize < 1) return false;
    value = raw[0];
    return true;
}

bool RpLidar::queryU16(uint32_t type, const uint8_t* extra, size_t extraSize, uint16_t& value) {
    uint8_t raw[RP_RESPONSE_BUFFER_SIZE];
    size_t rawSize = 0;
    if (!getLidarConf(type, extra, extraSize, raw, sizeof(raw), rawSize)) return false;
    if (rawSize < 2) return false;
    value = rplidar::readU16LE(raw);
    return true;
}

bool RpLidar::queryU32(uint32_t type, const uint8_t* extra, size_t extraSize, uint32_t& value) {
    uint8_t raw[RP_RESPONSE_BUFFER_SIZE];
    size_t rawSize = 0;
    if (!getLidarConf(type, extra, extraSize, raw, sizeof(raw), rawSize)) return false;
    if (rawSize < 4) return false;
    value = rplidar::readU32LE(raw);
    return true;
}

bool RpLidar::configSupported(bool& supported) {
    if (!hasInfo && !getInfo(info)) return false;
    supported = ((info.model >> 4) >= 4) || (info.firmwareVersion >= 0x0118);
    return true;
}

bool RpLidar::getScanModes() {
    scanModeCount = 0;
    bool supported = false;
    if (!configSupported(supported)) return false;
    if (!supported) return true;

    uint16_t count = 0;
    if (!queryU16(rplidar::CONF_SCAN_MODE_COUNT, nullptr, 0, count)) return false;
    if (count > RP_MAX_SCAN_MODES) count = RP_MAX_SCAN_MODES;

    for (uint16_t id = 0; id < count; id++) {
        rplidar::rpScanMode_t mode;
        mode.id = id;
        uint8_t extra[2] = {static_cast<uint8_t>(id & 0xFF), static_cast<uint8_t>(id >> 8)};

        uint32_t usPerSampleQ8 = 0;
        uint32_t maxDistanceQ8 = 0;
        uint8_t ansType = 0;
        if (!queryU32(rplidar::CONF_SCAN_MODE_US_PER_SAMPLE, extra, 2, usPerSampleQ8)) return false;
        if (!queryU32(rplidar::CONF_SCAN_MODE_MAX_DISTANCE, extra, 2, maxDistanceQ8)) return false;
        if (!queryU8(rplidar::CONF_SCAN_MODE_ANS_TYPE, extra, 2, ansType)) return false;

        mode.usPerSample = usPerSampleQ8 / 256.0f;
        mode.maxDistance = maxDistanceQ8 / 256.0f;
        mode.ansType = ansType;

        uint8_t nameRaw[RP_RESPONSE_BUFFER_SIZE];
        size_t nameSize = 0;
        if (!getLidarConf(rplidar::CONF_SCAN_MODE_NAME, extra, 2, nameRaw, sizeof(nameRaw), nameSize)) return false;
        size_t nameLength = nameSize;
        if (nameLength > sizeof(mode.name) - 1) nameLength = sizeof(mode.name) - 1;
        std::memcpy(mode.name, nameRaw, nameLength);
        mode.name[nameLength] = '\0';

        scanModes[scanModeCount] = mode;
        scanModeCount++;
    }
    return true;
}

bool RpLidar::getTypicalMode(uint16_t& modeId) {
    bool supported = false;
    if (!configSupported(supported)) return false;
    if (!supported) {
        modeId = 1; // legacy express scan mode
        return true;
    }
    return queryU16(rplidar::CONF_SCAN_MODE_TYPICAL, nullptr, 0, modeId);
}

bool RpLidar::startScan() {
    if (fd < 0) return false;
    stop();

    bool supported = false;
    if (!configSupported(supported)) return false;

    uint16_t typicalMode = 1;
    uint8_t ansType = rplidar::ANS_TYPE_CAPSULED;
    if (supported) {
        if (!getTypicalMode(typicalMode)) return false;
        uint8_t extra[2] = {static_cast<uint8_t>(typicalMode & 0xFF), static_cast<uint8_t>(typicalMode >> 8)};
        if (!queryU8(rplidar::CONF_SCAN_MODE_ANS_TYPE, extra, 2, ansType)) return false;
    }

    uint8_t command = rplidar::CMD_SCAN;
    uint8_t payload[5];
    size_t payloadSize = 0;
    if (ansType == rplidar::ANS_TYPE_MEASUREMENT) {
        command = rplidar::CMD_SCAN;
    } else if (ansType == rplidar::ANS_TYPE_CAPSULED) {
        command = rplidar::CMD_EXPRESS_SCAN;
        uint8_t workingMode = supported ? static_cast<uint8_t>(typicalMode) : 0;
        payload[0] = workingMode;
        payload[1] = 0;
        payload[2] = 0;
        payload[3] = 0;
        payload[4] = 0;
        payloadSize = 5;
    } else {
        LOG_ERROR("Unsupported lidar scan answer type ", static_cast<int>(ansType));
        return false;
    }

    resetScanState();
    rxCount = 0;
    if (!sendCommand(command, payload, payloadSize)) return false;

    rplidar::rpResponseHeader_t header;
    if (!readResponseHeader(header, DEFAULT_TIMEOUT_MS)) {
        LOG_ERROR("No response from lidar scan command");
        return false;
    }
    if (header.type != ansType) {
        LOG_ERROR("Unexpected lidar scan response type ", static_cast<int>(header.type));
        return false;
    }
    if (header.length == 0 || header.length > 1024) {
        LOG_ERROR("Invalid lidar scan payload length ", static_cast<int>(header.length));
        return false;
    }

    answerType = ansType;
    scanPayloadLength = header.length;
    return true;
}

void RpLidar::stop() {
    if (fd < 0) return;
    sendCommand(rplidar::CMD_STOP, nullptr, 0);
    usleep(STOP_DELAY_US);
    rxCount = 0;
    scanPayloadLength = 0;
    answerType = 0;
    resetScanState();
}

void RpLidar::resetScanState() {
    currentCount = 0;
    readyCount = 0;
    hasReadyScan = false;
    capsuleState = rplidar::rpCapsuleState_t{};
}

void RpLidar::feedNode(const rplidar::rpNode_t& node) {
    if (node.flag & rplidar::HQ_FLAG_SYNCBIT) {
        if (currentCount > 0) {
            for (int i = 0; i < currentCount; i++)
                readyScan[i] = currentScan[i];
            readyCount = currentCount;
            currentCount = 0;
            hasReadyScan = true;
        }
    } else if (currentCount == 0) {
        return; // no scan started yet, drop the partial data
    }

    if (currentCount >= rplidar::MAX_SCAN_NODES) {
        currentScan[currentCount - 1] = node;
    } else {
        currentScan[currentCount] = node;
        currentCount++;
    }
}

void RpLidar::processScanPayload(const uint8_t* data, size_t length) {
    if (answerType == rplidar::ANS_TYPE_MEASUREMENT) {
        rplidar::rpNode_t node;
        if (!rplidar::decodeNormalNode(data, length, node)) return;
        feedNode(node);
        return;
    }

    if (answerType == rplidar::ANS_TYPE_CAPSULED) {
        rplidar::rpNode_t nodes[CAPSULE_NODE_BUFFER_SIZE];
        int nodeCount = 0;
        bool newScan = false;
        if (!rplidar::decodeCapsulePayload(capsuleState, data, length, nodes, nodeCount, CAPSULE_NODE_BUFFER_SIZE, newScan)) return;
        if (newScan) currentCount = 0;
        for (int i = 0; i < nodeCount; i++)
            feedNode(nodes[i]);
    }
}

bool RpLidar::readScan(lidarScan_t& out, int timeoutMs) {
    rplidar::rpNode_t nodes[rplidar::MAX_SCAN_NODES];
    int nodeCount = 0;
    if (!readScanNodes(nodes, nodeCount, rplidar::MAX_SCAN_NODES, timeoutMs)) return false;

    rplidar::ascendScan(nodes, static_cast<size_t>(nodeCount));

    out.count = 0;
    for (int i = 0; i < nodeCount; i++) {
        if ((nodes[i].quality >> rplidar::QUALITY_SHIFT) == 0) continue;
        if (out.count >= LIDAR_MAX_SCAN_POINTS) break;
        out.points[out.count].angle = (nodes[i].angleZQ14 * 90.f) / 16384.f;
        out.points[out.count].dist = nodes[i].distMmQ2 / 4.0f;
        out.count++;
    }
    return true;
}

bool RpLidar::readScanNodes(rplidar::rpNode_t* out, int& outCount, int maxCount, int timeoutMs) {
    outCount = 0;
    if (fd < 0 || scanPayloadLength == 0) return false;

    if (hasReadyScan) {
        outCount = readyCount;
        if (outCount > maxCount) outCount = maxCount;
        for (int i = 0; i < outCount; i++)
            out[i] = readyScan[i];
        hasReadyScan = false;
        readyCount = 0;
        return true;
    }

    unsigned long deadline = _millis() + timeoutMs;
    for (;;) {
        while (rxCount >= scanPayloadLength) {
            processScanPayload(rx, scanPayloadLength);
            size_t remaining = rxCount - scanPayloadLength;
            std::memmove(rx, rx + scanPayloadLength, remaining);
            rxCount = remaining;
            if (hasReadyScan) {
                outCount = readyCount;
                if (outCount > maxCount) outCount = maxCount;
                for (int i = 0; i < outCount; i++)
                    out[i] = readyScan[i];
                hasReadyScan = false;
                readyCount = 0;
                return true;
            }
        }

        int remaining = remainingMs(deadline);
        if (remaining < 0) remaining = 0;
        if (!fillRx(remaining)) return false;
    }
}
