#include "vision/Cam.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>

#include "utils/logger.hpp"
#include "vision/Angles.hpp"
#include "vision/CaptureDevice.hpp"

// The AKAZE feature localiser is disabled: the camera localises on the ArUco
// markers only. Comment out to run both localisers again.
#ifndef DISABLE_FEATURE_LOCALISATION
#define DISABLE_FEATURE_LOCALISATION
#endif

namespace {

// Rotation from the camera's optical frame (x right, y down, z forward) to the
// table frame (x/y in the plane, z up), looking along `headingDeg` and pitched
// `pitchDeg` down.
cv::Matx33d cameraToTableRotation(double headingDeg, double pitchDeg) {
    const double a = headingDeg * vision::kDegToRad;
    const double p = pitchDeg * vision::kDegToRad;
    const double ca = std::cos(a), sa = std::sin(a);
    const double cp = std::cos(p), sp = std::sin(p);

    // Columns are the camera axes expressed in the table frame.
    return cv::Matx33d(
         sa, -sp * ca, cp * ca,
        -ca, -sp * sa, cp * sa,
          0,      -cp,     -sp);
}

} // namespace

position_t cameraToRobot(const position_t& cameraPose) {
    const double robotA = cameraPose.a - OFFSET_CAM_A;
    const double rad = robotA * vision::kDegToRad;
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
    const double rad = robotPose.a * vision::kDegToRad;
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
    detector.setMarkerSize(vision::ArucoDetector::kStoneId, STONE_TAG_MM);
    detector.registerLandmarkTags();
    controls = vision::loadCameraControls(calibrationFilePath);

#ifndef DISABLE_FEATURE_LOCALISATION
    if (!featuresLocalizer.loadCalibration(calibrationFilePath)) {
        LOG_ERROR("Cam ", id, " failed to load the feature localiser calibration");
    }
    if (!featuresLocalizer.loadMap(mapFilePath)) {
        LOG_ERROR("Cam ", id, " failed to load the feature map from ", mapFilePath);
    }
#else
    (void)mapFilePath; // Only the feature localiser uses the field map.
#endif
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

#ifndef DISABLE_FEATURE_LOCALISATION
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
#endif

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

void fillStoneDetection(StoneDetection& element, double x, double y, double z, double yaw,
                        double markerAxisZ) {
    // A flat stone has the marker's x axis horizontal; standing on an edge turns
    // that axis vertical (cos 45 deg = 0.7 cutoff). The test's flat captures read
    // |xaxis.z| < 0.02, the vertical one ~1.
    constexpr double kVerticalAxisZ = 0.7;
    element.vertical = std::fabs(markerAxisZ) > kVerticalAxisZ;

    // On a flat stone the marker yaw sits 90 deg off the stone heading; a vertical
    // stone's heading is the yaw itself.
    element.pos = {x, y, vision::normalizeAngle(element.vertical ? yaw : yaw - 90.0)};

    // A flat stone at level n sits at z = 55 + 110n; a vertical stone stands on
    // the table (z = 0), i.e. level 0.
    if (element.vertical) {
        element.heightLevel = 0;
    } else {
        constexpr double kHalfSideMm = STONE_SIDE_MM / 2.0;
        element.heightLevel = std::clamp(
            static_cast<int>(std::lround((z - kHalfSideMm) / STONE_SIDE_MM)), 0, 3);
    }
}

bool Cam::stoneDetectionFromTag(const vision::DetectionResult& detection,
                                const position_t& cameraPose,
                                StoneDetection& element,
                                double cameraHeightMm,
                                double cameraPitchDeg) {
    if (detection.id != vision::ArucoDetector::kStoneId || !detection.hasPose) {
        return false;
    }

    const cv::Matx33d cameraToTable = cameraToTableRotation(cameraPose.a, cameraPitchDeg);
    const cv::Vec3d cameraPosition{cameraPose.x, cameraPose.y, cameraHeightMm};

    cv::Matx33d elementToCamera;
    cv::Rodrigues(detection.rvec, elementToCamera);
    const cv::Matx33d elementToTable = cameraToTable * elementToCamera;

    // Lift the marker pose from the optical frame into the table frame.
    const cv::Vec3d tagPosition = cameraPosition + cameraToTable * detection.tvec;

    // The cube centre is half a side inwards along the tag's outward normal.
    const cv::Vec3d normal = elementToTable * cv::Vec3d(0.0, 0.0, 1.0);
    const cv::Vec3d cubePosition = tagPosition - (STONE_SIDE_MM / 2.0) * normal;

    // The marker's x axis in the table frame: horizontal on a flat stone, turned
    // vertical when it stands on an edge. fillStoneDetection uses its z component to
    // flag vertical and to pick the heading convention.
    const double yaw = std::atan2(elementToTable(1, 0), elementToTable(0, 0)) * vision::kRadToDeg;
    fillStoneDetection(element, cubePosition[0], cubePosition[1], cubePosition[2], yaw,
                       elementToTable(2, 0));
    return true;
}

std::vector<StoneDetection> Cam::getStoneDetections(const position_t& cameraPose) const {
    std::vector<StoneDetection> elements;

    std::lock_guard<std::mutex> lock(mutex);
    for (const vision::DetectionResult& detection : detections) {
        StoneDetection element;
        if (stoneDetectionFromTag(detection, cameraPose, element)) {
            elements.push_back(element);
        }
    }

    return elements;
}
