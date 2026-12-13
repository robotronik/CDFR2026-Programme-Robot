#include "vision/ArucoDetector.hpp"

#include <algorithm>
#include <cmath>

#include <opencv2/calib3d.hpp>

#include "utils/logger.hpp"

namespace vision {

namespace {

// ArUco dictionary used by the competition markers.
constexpr int PREDEFINED_DICTIONARY = cv::aruco::DICT_4X4_50;

// ArUco id carried by the stones (the 110 mm cubes).
constexpr int STONE_ID = 13;

// Detection parameters, mirroring the previous Python service
// (pi_detect_aruco.py).
void configureParameters(cv::aruco::DetectorParameters& p) {
    p.adaptiveThreshWinSizeMin = 3;
    p.adaptiveThreshWinSizeMax = 23;
    p.adaptiveThreshWinSizeStep = 10;
    // Low-contrast tags need a small adaptive-threshold constant (13); larger
    // values missed the real captures in tests/data/aruco_loc.
    p.adaptiveThreshConstant = 13;

    p.minMarkerPerimeterRate = 0.03;
    p.maxMarkerPerimeterRate = 4.0;
    p.polygonalApproxAccuracyRate = 0.03;
    p.minCornerDistanceRate = 0.05;
    p.minDistanceToBorder = 3;
    p.minMarkerDistanceRate = 0.05;

    p.cornerRefinementMethod = cv::aruco::CORNER_REFINE_CONTOUR;
    p.cornerRefinementWinSize = 5;
    p.cornerRefinementMaxIterations = 30;
    p.cornerRefinementMinAccuracy = 0.1;

    p.markerBorderBits = 1;
    p.perspectiveRemovePixelPerCell = 4;
    p.perspectiveRemoveIgnoredMarginPerCell = 0.13;
    p.maxErroneousBitsInBorderRate = 0.35;
    p.minOtsuStdDev = 5.0;
    p.errorCorrectionRate = 0.6;

    p.detectInvertedMarker = false;
    p.useAruco3Detection = true;
}

std::vector<cv::Point3f> markerObjectPoints(double markerLength) {
    const float h = static_cast<float>(markerLength / 2.0);
    return {
        {-h,  h, 0.0f},
        { h,  h, 0.0f},
        { h, -h, 0.0f},
        {-h, -h, 0.0f},
    };
}

// Rotation from the camera's optical frame (x right, y down, z forward) to the
// table frame (x/y in the plane, z up), looking along `headingDeg` and pitched
// `pitchDeg` down.
cv::Matx33d cameraToTableRotation(double headingDeg, double pitchDeg) {
    const double a = headingDeg * RAD_PER_DEG;
    const double p = pitchDeg * RAD_PER_DEG;
    const double ca = std::cos(a), sa = std::sin(a);
    const double cp = std::cos(p), sp = std::sin(p);

    // Columns are the camera axes expressed in the table frame.
    return cv::Matx33d(
         sa, -sp * ca, cp * ca,
        -ca, -sp * sa, cp * sa,
          0,      -cp,     -sp);
}

// Fills `element` from a cube pose in the table frame: x/y/z in mm, the marker
// yaw in deg and the z component of the marker's x axis in the table frame.
void fillStoneDetection(StoneDetection& element, double x, double y, double z, double yaw,
                        double markerAxisZ) {
    // A flat stone has the marker's x axis horizontal; standing on an edge turns
    // that axis vertical (cos 45 deg = 0.7 cutoff).
    constexpr double kVerticalAxisZ = 0.7;
    element.vertical = std::fabs(markerAxisZ) > kVerticalAxisZ;

    // On a flat stone the marker yaw sits 90 deg off the stone heading; a vertical
    // stone's heading is the yaw itself.
    element.pos = {x, y, normalizeAngle(element.vertical ? yaw : yaw - 90.0)};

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

} // namespace

ArucoDetector::ArucoDetector() {
    auto params = cv::makePtr<cv::aruco::DetectorParameters>();
    configureParameters(*params);

    detector = cv::makePtr<cv::aruco::ArucoDetector>(
        cv::aruco::getPredefinedDictionary(PREDEFINED_DICTIONARY), *params);
}

bool ArucoDetector::loadCalibration(const std::string& calibrationFilePath) {
    cv::FileStorage fs(calibrationFilePath, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        LOG_ERROR("failed to open calibration file ", calibrationFilePath);
        return false;
    }

    fs["camera_matrix"] >> cameraMatrix;
    fs["dist_coeffs"] >> distCoeffs;
    fs.release();

    if (cameraMatrix.empty() || distCoeffs.empty()) {
        LOG_ERROR("calibration file ", calibrationFilePath,
                  " is missing camera_matrix or dist_coeffs");
        cameraMatrix.release();
        distCoeffs.release();
        calibrated = false;
        return false;
    }

    calibrated = true;
    LOG_INFO("loaded calibration from ", calibrationFilePath);
    return true;
}

std::vector<DetectionResult> ArucoDetector::detect(const cv::Mat& frame) {
    std::vector<DetectionResult> results;
    if (frame.empty()) {
        return results;
    }
    if (frame.channels() != 1) {
        LOG_ERROR("ArucoDetector::detect expects a grayscale frame, got ", frame.channels(),
                  " channels");
        return results;
    }

    std::vector<std::vector<cv::Point2f>> markerCorners;
    std::vector<int> ids;

    detector->detectMarkers(frame, markerCorners, ids);

    results.reserve(ids.size());
    for (size_t i = 0; i < ids.size(); ++i) {
        DetectionResult result;
        result.id = ids[i];
        result.corners = markerCorners[i];

        // The detector knows its markers: the stone face and the landmark tags
        // each have a fixed size; only those get a pose.
        double markerMm = 0.0;
        if (result.id == STONE_ID) {
            markerMm = STONE_TAG_MM;
        } else if (fieldPosition(result.id) != nullptr) {
            markerMm = LANDMARK_TAG_MM;
        }
        if (markerMm > 0.0 && calibrated) {
            const std::vector<cv::Point3f> objectPoints = markerObjectPoints(markerMm);
            cv::solvePnP(objectPoints, result.corners, cameraMatrix, distCoeffs, result.rvec,
                         result.tvec, false);
            result.hasPose = true;
        }
        results.push_back(std::move(result));
    }

    return results;
}

// The field's landmark tags, ids 20..23, at the table corners.
const std::map<int, cv::Point2d>& ArucoDetector::landmarkTags() {
    static const std::map<int, cv::Point2d> positions = {
        {20, {-400.0, -900.0}}, // Top-right
        {21, {-400.0,  900.0}}, // Top-left
        {22, { 400.0, -900.0}}, // Bottom-left
        {23, { 400.0,  900.0}}, // Bottom-right
    };
    return positions;
}

const cv::Point2d* ArucoDetector::fieldPosition(int tagId) {
    const std::map<int, cv::Point2d>& positions = landmarkTags();
    const auto it = positions.find(tagId);
    return it == positions.end() ? nullptr : &it->second;
}

bool ArucoDetector::cameraPositionForTag(const DetectionResult& detection, double tagFieldX,
                                         double tagFieldY, CameraPosition& position) {
    if (!detection.hasPose) {
        return false;
    }

    cv::Matx33d rotation;
    cv::Rodrigues(detection.rvec, rotation);

    // Camera position in the marker frame: -R^T * tvec.
    const cv::Vec3d camera = -(rotation.t() * detection.tvec);

    // The tag is a known landmark; axis swap and signs are the field convention,
    // verified against captures with a known true pose.
    position.x = tagFieldX - camera[1];
    position.y = tagFieldY + camera[0];
    position.z = camera[2];

    // Heading is the rotation about the vertical axis, negated; the +180 turns the
    // marker's forward axis into the camera's.
    const double yaw = std::atan2(-rotation(0, 1), rotation(0, 0)) * DEG_PER_RAD;
    position.heading = normalizeAngle(-yaw + 180.0);
    return true;
}

bool ArucoDetector::locate(const std::vector<DetectionResult>& detections,
                           CameraPosition& position) {
    double sumX = 0.0, sumY = 0.0, sumZ = 0.0;
    double sumCos = 0.0, sumSin = 0.0;
    int count = 0;

    for (const DetectionResult& detection : detections) {
        const cv::Point2d* field = fieldPosition(detection.id);
        if (field == nullptr) {
            continue;
        }

        CameraPosition estimate;
        if (!cameraPositionForTag(detection, field->x, field->y, estimate)) {
            continue;
        }

        sumX += estimate.x;
        sumY += estimate.y;
        sumZ += estimate.z;
        sumCos += std::cos(estimate.heading * RAD_PER_DEG);
        sumSin += std::sin(estimate.heading * RAD_PER_DEG);
        ++count;
    }

    if (count == 0) {
        return false;
    }

    position.x = sumX / count;
    position.y = sumY / count;
    position.z = sumZ / count;
    position.heading = std::atan2(sumSin, sumCos) * DEG_PER_RAD;
    return true;
}

bool ArucoDetector::stoneDetectionFromTag(const DetectionResult& detection,
                                          const position_t& cameraPose, StoneDetection& element,
                                          double cameraHeightMm, double cameraPitchDeg) {
    if (detection.id != STONE_ID || !detection.hasPose) {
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
    // vertical when it stands on an edge. fillStoneDetection uses its z component
    // to flag vertical and to pick the heading convention.
    const double yaw = std::atan2(elementToTable(1, 0), elementToTable(0, 0)) * DEG_PER_RAD;
    fillStoneDetection(element, cubePosition[0], cubePosition[1], cubePosition[2], yaw,
                       elementToTable(2, 0));
    return true;
}

} // namespace vision
