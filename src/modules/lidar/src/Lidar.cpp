#include "lidar/Lidar.hpp"

#include "lidar/RpLidar.hpp"
#include "utils/logger.hpp"

#include <iomanip>
#include <sstream>
#include <vector>

static std::string formatSerialNumber(const uint8_t* serialNumber) {
    std::ostringstream stream;
    stream << std::hex << std::uppercase << std::setfill('0');
    for (int i = 0; i < 16; ++i) {
        stream << std::setw(2) << static_cast<int>(serialNumber[i]);
    }
    return stream.str();
}

static std::string formatFirmwareVersion(uint16_t firmwareVersion) {
    std::ostringstream stream;
    stream << (firmwareVersion >> 8) << "."
           << std::setw(2) << std::setfill('0') << (firmwareVersion & 0xFF);
    return stream.str();
}

Lidar::Lidar(Arduino& arduinoRef)
    : arduino(arduinoRef) {
}

Lidar::~Lidar() {
    Stop();
}

bool Lidar::setup(const char* serialPort, int baudrate) {
    driver = std::make_unique<RpLidar>();

    if (!driver->open(serialPort, baudrate)) {
        LOG_ERROR("Error, cannot bind to the specified serial port ", serialPort);
        Delete();
        return false;
    }

    rplidar::rpDeviceInfo_t info;
    if (!driver->getInfo(info)) {
        LOG_ERROR("Error, cannot retrieve the lidar device info");
        Delete();
        return false;
    }

    LOG_INFO("============================");
    LOG_INFO("SLAMTEC LIDAR S/N: ", formatSerialNumber(info.serialNumber));
    LOG_INFO("Firmware Ver: ", formatFirmwareVersion(info.firmwareVersion));
    LOG_INFO("Hardware Rev: ", static_cast<int>(info.hardwareVersion));

    std::vector<rplidar::rpScanMode_t> scanModes;
    if (!driver->getScanModes(scanModes)) {
        LOG_ERROR("Error: Unable to retrieve scan modes.");
        Delete();
        return false;
    }

    LOG_INFO("Supported Scan Modes:");
    for (const auto& mode : scanModes) {
        LOG_INFO("Mode ID: ", static_cast<int>(mode.id));
        LOG_INFO("Mode Name: ", mode.name);
        LOG_INFO("Time per Sample: ", mode.usPerSample, " us");
        LOG_INFO("Max Distance: ", mode.maxDistance, " m");
        LOG_INFO("Answer Type: ", static_cast<int>(mode.ansType));
    }

    rplidar::rpHealth_t health;
    if (!driver->getHealth(health)) {
        LOG_ERROR("Error, cannot retrieve the lidar health code");
        Delete();
        return false;
    }
    LOG_INFO("SLAMTEC Lidar health status : ", static_cast<int>(health.status));
    if (health.status == rplidar::HEALTH_STATUS_ERROR) {
        LOG_ERROR("Error, slamtec lidar internal error detected. Please reboot the device to retry.");
        Delete();
        return false;
    }

    LOG_INFO("============================");

    if (!driver->startScan()) {
        LOG_ERROR("Error, cannot start the lidar scan");
        Delete();
        return false;
    }

    return true;
}

void Lidar::Stop(void) {
    if (driver) {
        driver->stop();
        Delete();
    }
    stopSpin();
}

void Lidar::Delete() {
    if (driver) {
        driver->close();
        driver.reset();
    }
}

void Lidar::startSpin() {
    arduino.SetLidarPWM(150);
    isSpinning = true;
}

void Lidar::stopSpin() {
    arduino.SetLidarPWM(0);
    isSpinning = false;
}

bool Lidar::getData() {
    if (!driver) return false;
    if (!isSpinning) startSpin();

    std::vector<rplidar::rpNode_t> nodes;
    if (!driver->readScan(nodes, 0)) return false;

    rplidar::ascendScan(nodes);

    count = 0;
    for (const rplidar::rpNode_t& node : nodes) {
        bool valid = (node.quality >> rplidar::QUALITY_SHIFT) != 0;
        if (!valid) continue;
        if (count >= SIZEDATALIDAR) break;

        data[count].onTable = 0;
        data[count].dist = node.distMmQ2 / 4.0f;
        data[count].angle = (node.angleZQ14 * 90.f) / 16384.f;
        count++;
    }
    return true;
}
