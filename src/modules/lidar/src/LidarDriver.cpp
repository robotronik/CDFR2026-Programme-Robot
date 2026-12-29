#include "lidar/LidarDriver.hpp"

#include "lidar/RpLidar.hpp"

struct LidarDriver::Impl {
        RpLidar rp;
};

LidarDriver::LidarDriver()
    : impl(std::make_unique<Impl>()) {
}

LidarDriver::~LidarDriver() = default;

bool LidarDriver::open() {
    return impl->rp.open();
}

void LidarDriver::close() {
    impl->rp.close();
}

void LidarDriver::logInfo() {
    impl->rp.logInfo();
}

bool LidarDriver::startScan() {
    return impl->rp.startScan();
}

void LidarDriver::stop() {
    impl->rp.stop();
}

bool LidarDriver::readScan(lidarScan_t& scan, int timeoutMs) {
    return impl->rp.readScan(scan, timeoutMs);
}
