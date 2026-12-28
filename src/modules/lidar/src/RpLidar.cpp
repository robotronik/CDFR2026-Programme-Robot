#include "lidar/RpLidar.hpp"

#include "utils/logger.hpp"

#include <algorithm>
#include <asm/ioctls.h>
#include <asm/termbits.h>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>

extern "C" int tcflush(int fildes, int queue_selector);

namespace {

constexpr int DEFAULT_TIMEOUT_MS = 1000;
constexpr int STOP_DELAY_US = 100 * 1000;

int remainingMs(std::chrono::steady_clock::time_point deadline) {
    auto now = std::chrono::steady_clock::now();
    if (now >= deadline) return -1;
    return static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
}

} // namespace

RpLidar::~RpLidar() {
    close();
}

bool RpLidar::open(const char* device, int baudrate) {
    close();

    fd = ::open(device, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        LOG_ERROR("Cannot open lidar port ", device, ": ", std::strerror(errno));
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
    settings.c_ispeed = static_cast<speed_t>(baudrate);
    settings.c_ospeed = static_cast<speed_t>(baudrate);

    if (ioctl(fd, TCSETS2, &settings) != 0) {
        LOG_ERROR("Cannot configure lidar serial port: ", std::strerror(errno));
        close();
        return false;
    }

    tcflush(fd, TCIFLUSH);
    rx.clear();
    return true;
}

void RpLidar::close() {
    if (fd >= 0) {
        ::close(fd);
        fd = -1;
    }
    rx.clear();
    scanPayloadLength = 0;
    answerType = 0;
    resetScanState();
}

bool RpLidar::sendCommand(uint8_t cmd, const std::vector<uint8_t>& payload) {
    if (fd < 0) return false;

    std::vector<uint8_t> frame = rplidar::encodeRequest(cmd, payload);
    size_t sent = 0;
    auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(DEFAULT_TIMEOUT_MS);

    while (sent < frame.size()) {
        ssize_t written = ::write(fd, frame.data() + sent, frame.size() - sent);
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

    uint8_t buffer[1024];
    bool gotData = false;
    for (;;) {
        ssize_t count = ::read(fd, buffer, sizeof(buffer));
        if (count > 0) {
            rx.insert(rx.end(), buffer, buffer + count);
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

bool RpLidar::fillUntil(size_t count, std::chrono::steady_clock::time_point deadline) {
    while (rx.size() < count) {
        int remaining = remainingMs(deadline);
        if (remaining < 0) return false;
        if (!fillRx(remaining)) return false;
    }
    return true;
}

bool RpLidar::readResponseHeader(rplidar::rpResponseHeader_t& header, int timeoutMs) {
    auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);

    for (;;) {
        if (!fillUntil(7, deadline)) return false;

        size_t syncIndex = rx.size();
        for (size_t i = 0; i + 1 < rx.size(); ++i) {
            if (rx[i] == rplidar::ANS_SYNC_BYTE1 && rx[i + 1] == rplidar::ANS_SYNC_BYTE2) {
                syncIndex = i;
                break;
            }
        }
        if (syncIndex == rx.size()) {
            uint8_t last = rx.back();
            rx.clear();
            rx.push_back(last);
            continue;
        }
        if (syncIndex > 0) rx.erase(rx.begin(), rx.begin() + syncIndex);

        if (!fillUntil(7, deadline)) return false;
        if (!rplidar::parseResponseHeader(rx.data(), 7, header)) return false;
        rx.erase(rx.begin(), rx.begin() + 7);
        return true;
    }
}

bool RpLidar::readExact(uint8_t* destination, size_t count, int timeoutMs) {
    auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    if (!fillUntil(count, deadline)) return false;
    std::copy(rx.begin(), rx.begin() + count, destination);
    rx.erase(rx.begin(), rx.begin() + count);
    return true;
}

bool RpLidar::transact(uint8_t cmd, const std::vector<uint8_t>& payload, uint8_t expectedType,
                       std::vector<uint8_t>& response, int timeoutMs) {
    if (!sendCommand(cmd, payload)) return false;

    rplidar::rpResponseHeader_t header;
    if (!readResponseHeader(header, timeoutMs)) {
        LOG_ERROR("No lidar response header");
        return false;
    }
    if (header.type != expectedType) {
        LOG_ERROR("Unexpected lidar response type ", static_cast<int>(header.type), ", expected ", static_cast<int>(expectedType));
        return false;
    }

    response.resize(header.length);
    if (!readExact(response.data(), header.length, timeoutMs)) {
        LOG_ERROR("Incomplete lidar response payload");
        return false;
    }
    return true;
}

bool RpLidar::getInfo(rplidar::rpDeviceInfo_t& outInfo) {
    std::vector<uint8_t> response;
    if (!transact(rplidar::CMD_GET_INFO, {}, rplidar::ANS_TYPE_DEVINFO, response, DEFAULT_TIMEOUT_MS)) return false;
    if (response.size() < 20) {
        LOG_ERROR("Lidar device info too short");
        return false;
    }

    outInfo.model = response[0];
    outInfo.firmwareVersion = rplidar::readU16LE(response.data() + 1);
    outInfo.hardwareVersion = response[3];
    std::memcpy(outInfo.serialNumber, response.data() + 4, 16);

    info = outInfo;
    hasInfo = true;
    return true;
}

bool RpLidar::getHealth(rplidar::rpHealth_t& health) {
    std::vector<uint8_t> response;
    if (!transact(rplidar::CMD_GET_HEALTH, {}, rplidar::ANS_TYPE_DEVHEALTH, response, DEFAULT_TIMEOUT_MS)) return false;
    if (response.size() < 3) {
        LOG_ERROR("Lidar health response too short");
        return false;
    }

    health.status = response[0];
    health.errorCode = rplidar::readU16LE(response.data() + 1);
    return true;
}

bool RpLidar::getLidarConf(uint32_t type, const std::vector<uint8_t>& extra, std::vector<uint8_t>& out) {
    std::vector<uint8_t> payload(4 + extra.size());
    rplidar::writeU32LE(payload.data(), type);
    if (!extra.empty()) std::copy(extra.begin(), extra.end(), payload.begin() + 4);

    std::vector<uint8_t> response;
    if (!transact(rplidar::CMD_GET_LIDAR_CONF, payload, rplidar::ANS_TYPE_GET_LIDAR_CONF, response, DEFAULT_TIMEOUT_MS)) return false;
    if (response.size() < 4) {
        LOG_ERROR("Lidar config response too short");
        return false;
    }
    if (rplidar::readU32LE(response.data()) != type) {
        LOG_ERROR("Lidar config type mismatch");
        return false;
    }

    out.assign(response.begin() + 4, response.end());
    return true;
}

bool RpLidar::queryU8(uint32_t type, const std::vector<uint8_t>& extra, uint8_t& value) {
    std::vector<uint8_t> raw;
    if (!getLidarConf(type, extra, raw)) return false;
    if (raw.size() < 1) return false;
    value = raw[0];
    return true;
}

bool RpLidar::queryU16(uint32_t type, const std::vector<uint8_t>& extra, uint16_t& value) {
    std::vector<uint8_t> raw;
    if (!getLidarConf(type, extra, raw)) return false;
    if (raw.size() < 2) return false;
    value = rplidar::readU16LE(raw.data());
    return true;
}

bool RpLidar::queryU32(uint32_t type, const std::vector<uint8_t>& extra, uint32_t& value) {
    std::vector<uint8_t> raw;
    if (!getLidarConf(type, extra, raw)) return false;
    if (raw.size() < 4) return false;
    value = rplidar::readU32LE(raw.data());
    return true;
}

bool RpLidar::configSupported(bool& supported) {
    if (!hasInfo && !getInfo(info)) return false;
    supported = ((info.model >> 4) >= 4) || (info.firmwareVersion >= 0x0118);
    return true;
}

bool RpLidar::getScanModes(std::vector<rplidar::rpScanMode_t>& modes) {
    modes.clear();
    bool supported = false;
    if (!configSupported(supported)) return false;
    if (!supported) return true;

    uint16_t count = 0;
    if (!queryU16(rplidar::CONF_SCAN_MODE_COUNT, {}, count)) return false;

    for (uint16_t id = 0; id < count; ++id) {
        rplidar::rpScanMode_t mode;
        mode.id = id;
        std::vector<uint8_t> extra = {static_cast<uint8_t>(id & 0xFF), static_cast<uint8_t>(id >> 8)};

        uint32_t usPerSampleQ8 = 0;
        uint32_t maxDistanceQ8 = 0;
        uint8_t ansType = 0;
        if (!queryU32(rplidar::CONF_SCAN_MODE_US_PER_SAMPLE, extra, usPerSampleQ8)) return false;
        if (!queryU32(rplidar::CONF_SCAN_MODE_MAX_DISTANCE, extra, maxDistanceQ8)) return false;
        if (!queryU8(rplidar::CONF_SCAN_MODE_ANS_TYPE, extra, ansType)) return false;

        mode.usPerSample = usPerSampleQ8 / 256.0f;
        mode.maxDistance = maxDistanceQ8 / 256.0f;
        mode.ansType = ansType;

        std::vector<uint8_t> nameRaw;
        if (!getLidarConf(rplidar::CONF_SCAN_MODE_NAME, extra, nameRaw)) return false;
        size_t nameLength = std::min(nameRaw.size(), sizeof(mode.name) - 1);
        std::memcpy(mode.name, nameRaw.data(), nameLength);
        mode.name[nameLength] = '\0';

        modes.push_back(mode);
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
    return queryU16(rplidar::CONF_SCAN_MODE_TYPICAL, {}, modeId);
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
        std::vector<uint8_t> extra = {static_cast<uint8_t>(typicalMode & 0xFF), static_cast<uint8_t>(typicalMode >> 8)};
        if (!queryU8(rplidar::CONF_SCAN_MODE_ANS_TYPE, extra, ansType)) return false;
    }

    uint8_t command = rplidar::CMD_SCAN;
    std::vector<uint8_t> payload;
    if (ansType == rplidar::ANS_TYPE_MEASUREMENT) {
        command = rplidar::CMD_SCAN;
    } else if (ansType == rplidar::ANS_TYPE_CAPSULED) {
        command = rplidar::CMD_EXPRESS_SCAN;
        uint8_t workingMode = supported ? static_cast<uint8_t>(typicalMode) : 0;
        payload = {workingMode, 0, 0, 0, 0};
    } else {
        LOG_ERROR("Unsupported lidar scan answer type ", static_cast<int>(ansType));
        return false;
    }

    resetScanState();
    rx.clear();
    if (!sendCommand(command, payload)) return false;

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
        LOG_ERROR("Invalid lidar scan payload length ", header.length);
        return false;
    }

    answerType = ansType;
    scanPayloadLength = header.length;
    return true;
}

void RpLidar::stop() {
    if (fd < 0) return;
    sendCommand(rplidar::CMD_STOP, {});
    usleep(STOP_DELAY_US);
    rx.clear();
    scanPayloadLength = 0;
    answerType = 0;
    resetScanState();
}

void RpLidar::resetScanState() {
    currentScan.clear();
    readyScan.clear();
    hasReadyScan = false;
    capsuleState = rplidar::rpCapsuleState_t{};
}

void RpLidar::feedNode(const rplidar::rpNode_t& node) {
    if (node.flag & rplidar::HQ_FLAG_SYNCBIT) {
        if (!currentScan.empty()) {
            readyScan.swap(currentScan);
            currentScan.clear();
            hasReadyScan = true;
        }
    } else if (currentScan.empty()) {
        return; // no scan started yet, drop the partial data
    }

    if (currentScan.size() >= rplidar::MAX_SCAN_NODES) {
        currentScan.back() = node;
    } else {
        currentScan.push_back(node);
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
        std::vector<rplidar::rpNode_t> nodes;
        bool newScan = false;
        if (!rplidar::decodeCapsulePayload(capsuleState, data, length, nodes, newScan)) return;
        if (newScan) currentScan.clear();
        for (const rplidar::rpNode_t& node : nodes)
            feedNode(node);
    }
}

bool RpLidar::readScan(std::vector<rplidar::rpNode_t>& out, int timeoutMs) {
    out.clear();
    if (fd < 0 || scanPayloadLength == 0) return false;

    if (hasReadyScan) {
        out.swap(readyScan);
        readyScan.clear();
        hasReadyScan = false;
        return true;
    }

    auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    for (;;) {
        while (rx.size() >= scanPayloadLength) {
            processScanPayload(rx.data(), scanPayloadLength);
            rx.erase(rx.begin(), rx.begin() + static_cast<std::ptrdiff_t>(scanPayloadLength));
            if (hasReadyScan) {
                out.swap(readyScan);
                readyScan.clear();
                hasReadyScan = false;
                return true;
            }
        }

        int remaining = remainingMs(deadline);
        if (remaining < 0) remaining = 0;
        if (!fillRx(remaining)) return false;
    }
}
