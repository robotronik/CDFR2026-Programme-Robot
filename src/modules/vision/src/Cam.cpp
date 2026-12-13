#include "vision/Cam.hpp"

#include <chrono>
#include <cmath>

#include <opencv2/imgcodecs.hpp>

#include "utils/logger.hpp"
#include "vision/Angles.hpp"
#include "vision/CaptureDevice.hpp"

position_t cameraToRobot(const position_t& cameraPose) {
    const double robotA = cameraPose.a - OFFSET_CAM_A;
    const double rad = robotA * vision::DEG_TO_RAD;
    const double c = std::cos(rad);
    const double s = std::sin(rad);

    position_t robotPose = {0.0, 0.0, 0.0};
    robotPose.x = cameraPose.x - (OFFSET_CAM_X * c - OFFSET_CAM_Y * s);
    robotPose.y = cameraPose.y - (OFFSET_CAM_X * s + OFFSET_CAM_Y * c);
    robotPose.a = vision::normalizeAngle(robotA);
    LOG_DEBUG("Camera pose: (", cameraPose.x, ", ", cameraPose.y, ", ", cameraPose.a,
              ") -> Robot pose: (", robotPose.x, ", ", robotPose.y, ", ", robotPose.a, ")");
    return robotPose;
}

position_t robotToCamera(const position_t& robotPose) {
    const double rad = robotPose.a * vision::DEG_TO_RAD;
    const double c = std::cos(rad);
    const double s = std::sin(rad);

    position_t cameraPose = {0.0, 0.0, 0.0};
    cameraPose.x = robotPose.x + (OFFSET_CAM_X * c - OFFSET_CAM_Y * s);
    cameraPose.y = robotPose.y + (OFFSET_CAM_X * s + OFFSET_CAM_Y * c);
    cameraPose.a = vision::normalizeAngle(robotPose.a + OFFSET_CAM_A);
    return cameraPose;
}

void Cam::init(int camNumber, const char* calibrationFilePath, const char* mapFilePath) {
    id = camNumber;
    if (id < 0) {
        LOG_INFO("Emulating Cam");
        return;
    }

    if (!detector.loadCalibration(calibrationFilePath)) {
        LOG_ERROR("Cam ", id, " failed to load calibration from ", calibrationFilePath);
    }
    controls = vision::loadCameraControls(calibrationFilePath);

    if (!featuresLocalizer.loadCalibration(calibrationFilePath)) {
        LOG_ERROR("Cam ", id, " failed to load the feature localiser calibration");
    }
    if (!featuresLocalizer.loadMap(mapFilePath)) {
        LOG_ERROR("Cam ", id, " failed to load the feature map from ", mapFilePath);
    }
}

Cam::Cam(int width, int height)
    : width(width), height(height) {}

Cam::~Cam() {
    stop();
}

void Cam::start() {
    if (id < 0 || running.load()) {
        return;
    }

    {
        std::lock_guard<std::mutex> lock(mutex);
        detections.clear();
        hasLocalisation = false;
        frame.release();
    }

    running.store(true);
    worker = std::thread(&Cam::workerLoop, this);
    LOG_GREEN_INFO("Cam ", id, " started");
}

void Cam::stop() {
    running.store(false);
    // The worker thread releases the camera itself (see workerLoop): libcamera
    // requires the device to be closed on the same thread that opened it.
    if (worker.joinable()) {
        worker.join();
    }
}

void Cam::setPrior(const position_t& robotPose) {
    std::lock_guard<std::mutex> lock(mutex);
    priorRobot = robotPose;
    hasPrior = true;
}

void Cam::setExposureValue(float ev) {
    std::lock_guard<std::mutex> lock(captureMutex);
    controls.exposureValue = ev;
    if (capture) {
        capture->setExposureValue(ev);
    }
}

void Cam::setContrast(float contrast) {
    std::lock_guard<std::mutex> lock(captureMutex);
    controls.contrast = contrast;
    if (capture) {
        capture->setContrast(contrast);
    }
}

void Cam::setBrightness(float brightness) {
    std::lock_guard<std::mutex> lock(captureMutex);
    controls.brightness = brightness;
    if (capture) {
        capture->setBrightness(brightness);
    }
}

float Cam::getExposureValue() const {
    std::lock_guard<std::mutex> lock(captureMutex);
    return controls.exposureValue;
}

float Cam::getContrast() const {
    std::lock_guard<std::mutex> lock(captureMutex);
    return controls.contrast;
}

float Cam::getBrightness() const {
    std::lock_guard<std::mutex> lock(captureMutex);
    return controls.brightness;
}

void Cam::workerLoop() {
    // Open the camera on the capture thread: libcamera requires every camera
    // operation (open, configure, start, dispatch, close) to run on one thread.
    {
        std::lock_guard<std::mutex> lock(captureMutex);
        capture = vision::makeCaptureDevice();
        capture->setExposureValue(controls.exposureValue);
        capture->setContrast(controls.contrast);
        capture->setBrightness(controls.brightness);
        if (!capture->open(id, width, height)) {
            LOG_ERROR("Cam ", id, " cannot open the camera");
            running.store(false);
            return;
        }
    }

    while (running.load()) {
        cv::Mat captured;
        {
            std::lock_guard<std::mutex> lock(captureMutex);
            capture->captureFrame(captured);
        }
        if (captured.empty()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
        }

        const std::vector<vision::DetectionResult> found = detector.detect(captured);

        vision::CameraPosition arucoPosition;
        const bool hasArucoPosition = vision::ArucoDetector::locate(found, arucoPosition);
        vision::CameraPosition position = arucoPosition;
        bool localised = hasArucoPosition;

        // Snapshot the prior so setPrior() from another thread cannot race the
        // feature localiser.
        position_t priorPose;
        bool usePrior;
        {
            std::lock_guard<std::mutex> lock(mutex);
            priorPose = priorRobot;
            usePrior = hasPrior;
        }

        if (usePrior) {
            const position_t cameraPrior = robotToCamera(priorPose);
            featuresLocalizer.setPrior({cameraPrior.x, cameraPrior.y, CAMERA_HEIGHT_MM,
                                        cameraPrior.a});
        }
        vision::CameraPosition featurePosition;
        const bool hasFeature = featuresLocalizer.locate(captured, featurePosition, usePrior);

        // Prefer the feature result, else the markers.
        localised = hasFeature || hasArucoPosition;
        if (hasFeature) {
            position = featurePosition;
        }

        std::lock_guard<std::mutex> lock(mutex);
        detections = found;
        frame = captured;
        hasLocalisation = localised;
        if (localised) {
            localisation.x = position.x;
            localisation.y = position.y;
            localisation.a = position.heading;
        }
    }

    // Closed on the opening thread (see the note above).
    std::lock_guard<std::mutex> lock(captureMutex);
    capture->close();
}

bool Cam::getLocalisation(position_t& cameraPose) const {
    std::lock_guard<std::mutex> lock(mutex);
    if (!hasLocalisation) {
        return false;
    }
    cameraPose = localisation;
    return true;
}

std::vector<vision::DetectionResult> Cam::getDetections() const {
    std::lock_guard<std::mutex> lock(mutex);
    return detections;
}

bool Cam::getRawPreview(std::vector<uchar>& jpeg) const {
    cv::Mat snapshot;
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (frame.empty()) {
            return false;
        }
        // Shallow copy: the capture thread rebinds frame instead of writing into
        // the buffer this reference points to.
        snapshot = frame;
    }

    return cv::imencode(".jpg", snapshot, jpeg);
}

std::vector<vision::StoneDetection> Cam::getStoneDetections(const position_t& cameraPose) const {
    std::vector<vision::StoneDetection> elements;

    std::lock_guard<std::mutex> lock(mutex);
    for (const vision::DetectionResult& detection : detections) {
        vision::StoneDetection element;
        if (vision::ArucoDetector::stoneDetectionFromTag(detection, cameraPose, element)) {
            elements.push_back(element);
        }
    }

    return elements;
}
