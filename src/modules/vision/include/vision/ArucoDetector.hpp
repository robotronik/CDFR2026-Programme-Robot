#pragma once

#include <map>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>

#include "drive_interface.h"
#include "vision/CameraGeometry.hpp"

namespace vision {

// One detected ArUco marker. `rvec`/`tvec` are set only when `hasPose` is true.
struct DetectionResult {
    int id = -1;
    std::vector<cv::Point2f> corners;
    cv::Vec3d rvec{0.0, 0.0, 0.0};
    cv::Vec3d tvec{0.0, 0.0, 0.0};
    bool hasPose = false;
};

// Stone geometry: a 110 mm cube carrying an 80 mm ArUco marker on each face.
constexpr double STONE_SIDE_MM = 110.0;
constexpr double STONE_TAG_MM = 80.0;

// A stone on the table: planar pose (mm/deg, `pos.a` = heading), stacking level
// and whether it stands on an edge.
struct StoneDetection {
    position_t pos = {0.0, 0.0, 0.0}; // x, y in mm, a = heading in deg
    int heightLevel = 0;              // 0..3: flat stone at z = 55 + level*110 mm
    bool vertical = false;            // standing on an edge (marker x axis vertical)
};

// ArUco subsystem: detects markers, localises from the landmark tags and places
// the stones. It never captures; Cam hands each frame over.
class ArucoDetector {
public:
    ArucoDetector();

    ArucoDetector(const ArucoDetector&) = delete;
    ArucoDetector& operator=(const ArucoDetector&) = delete;

    // Loads camera_matrix and dist_coeffs (needed for the marker poses).
    bool loadCalibration(const std::string& calibrationFilePath);

    // Detects markers on a grayscale (CV_8UC1) frame.
    std::vector<DetectionResult> detect(const cv::Mat& frame);

    // The four landmark tags (ids 20..23) at the table corners, and their size.
    static constexpr double LANDMARK_TAG_MM = 100.0;
    static const std::map<int, cv::Point2d>& landmarkTags();

    // Field position (mm) of a known tag, or nullptr when unknown.
    static const cv::Point2d* fieldPosition(int tagId);

    // Camera position from detections; false when no pose-bearing landmark tag.
    static bool locate(const std::vector<DetectionResult>& detections,
                       CameraPosition& position);

    // Places one detection as the centre of its stone; false when it is not a
    // stone (ArUco id 13) with a usable pose. Height/pitch default to the mount.
    static bool stoneDetectionFromTag(const DetectionResult& detection,
                                      const position_t& cameraPose, StoneDetection& element,
                                      double cameraHeightMm = CAMERA_HEIGHT_MM,
                                      double cameraPitchDeg = CAMERA_PITCH_DEG);

private:
    static bool cameraPositionForTag(const DetectionResult& detection, double tagFieldX,
                                     double tagFieldY, CameraPosition& position);

    cv::Ptr<cv::aruco::ArucoDetector> detector;

    cv::Mat cameraMatrix;
    cv::Mat distCoeffs;
    bool calibrated = false;
};

} // namespace vision
