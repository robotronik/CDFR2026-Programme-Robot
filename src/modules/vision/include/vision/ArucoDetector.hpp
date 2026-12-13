#pragma once

#include <map>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>

#include "drive_interface.h" // for position_t
#include "vision/CameraGeometry.hpp"

namespace vision {

// One detected ArUco marker. `rvec`/`tvec` are set only when `hasPose` is true,
// which needs a loaded calibration and a registered size for the id (mm).
struct DetectionResult {
    int id = -1;
    std::vector<cv::Point2f> corners;
    cv::Vec3d rvec{0.0, 0.0, 0.0};
    cv::Vec3d tvec{0.0, 0.0, 0.0};
    bool hasPose = false;
};

// Stones are 110 mm cubes whose faces carry an 80 mm ArUco marker; the marker
// size sets the pose scale, the cube side places the marker above the centre.
constexpr double STONE_SIDE_MM = 110.0;
constexpr double STONE_TAG_MM = 80.0;

// A stone (110 mm cube) on the table: its planar pose, stacking level and
// whether it stands on an edge. `pos` is in millimetres and degrees; `pos.a` is
// the stone heading.
struct StoneDetection {
    position_t pos = {0.0, 0.0, 0.0}; // x, y in mm, a = heading in deg
    int heightLevel = 0;              // 0..3: a flat stone sits at z = 55 + level*110 mm
    bool vertical = false;            // standing on an edge (marker's x axis vertical)
};

// ArUco subsystem: detects markers on a grayscale frame, localises the camera
// from the fixed landmark tags and places the stones. It never captures frames;
// Cam owns the CaptureDevice and hands each frame over.
class ArucoDetector {
public:
    // ArUco id carried by the stones (the 110 mm cubes).
    static constexpr int STONE_ID = 13;

    ArucoDetector();

    ArucoDetector(const ArucoDetector&) = delete;
    ArucoDetector& operator=(const ArucoDetector&) = delete;

    // Loads camera_matrix and dist_coeffs (needed for the marker poses).
    bool loadCalibration(const std::string& calibrationFilePath);

    // Detects markers on a grayscale frame (CV_8UC1). Anything else is rejected:
    // the whole capture path is single-channel.
    std::vector<DetectionResult> detect(const cv::Mat& frame);

    // ---- Landmark localisation ----

    // Side length of a landmark tag, in millimetres.
    static constexpr double LANDMARK_TAG_MM = 100.0;

    // The four landmark tags (ids 20..23) at the table corners, id -> field
    // position in millimetres. The one place the field tags are defined.
    static const std::map<int, cv::Point2d>& landmarkTags();

    // Field position (mm) of a known tag, or nullptr when the id is unknown.
    static const cv::Point2d* fieldPosition(int tagId);

    // Camera position from already-computed detections. False when none of them is
    // a pose-bearing landmark tag.
    static bool locate(const std::vector<DetectionResult>& detections,
                       CameraPosition& position);

    // ---- Stone placement ----

    // Places one detection as the centre of its cube. False when it is not a
    // stone (STONE_ID) with a usable pose. The camera height and pitch default to
    // the mounted geometry; the tests override them for captures taken at other
    // heights.
    static bool stoneDetectionFromTag(const DetectionResult& detection,
                                      const position_t& cameraPose, StoneDetection& element,
                                      double cameraHeightMm = CAMERA_HEIGHT_MM,
                                      double cameraPitchDeg = CAMERA_PITCH_DEG);

private:
    // Camera position implied by one pose-bearing detection of a known tag.
    static bool cameraPositionForTag(const DetectionResult& detection, double tagFieldX,
                                     double tagFieldY, CameraPosition& position);

    cv::Ptr<cv::aruco::ArucoDetector> detector;

    cv::Mat cameraMatrix;
    cv::Mat distCoeffs;
    bool calibrated = false;
};

} // namespace vision
