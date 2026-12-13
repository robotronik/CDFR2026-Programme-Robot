#pragma once

#include <map>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>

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

// ArUco subsystem: detects markers on a grayscale frame and localises the camera
// from the fixed landmark tags. It never captures frames; Cam owns the
// CaptureDevice and hands each frame over.
class ArucoDetector {
public:
    // ArUco id carried by the stones (the 110 mm cubes).
    static constexpr int kStoneId = 13;

    ArucoDetector();

    ArucoDetector(const ArucoDetector&) = delete;
    ArucoDetector& operator=(const ArucoDetector&) = delete;

    // Loads camera_matrix and dist_coeffs (needed for the marker poses).
    bool loadCalibration(const std::string& calibrationFilePath);

    // Physical marker size in calibration units (mm). Pose is estimated only for
    // ids with a registered size.
    void setMarkerSize(int id, double size);

    // Detects markers on a grayscale frame (CV_8UC1). Anything else is rejected:
    // the whole capture path is single-channel.
    std::vector<DetectionResult> detect(const cv::Mat& frame);

    // ---- Landmark localisation ----

    // Side length of a landmark tag, in millimetres.
    static constexpr double kLandmarkTagMm = 100.0;

    // The four landmark tags (ids 20..23) at the table corners, id -> field
    // position in millimetres. The one place the field tags are defined.
    static const std::map<int, cv::Point2d>& landmarkTags();

    // Field position (mm) of a known tag, or nullptr when the id is unknown.
    static const cv::Point2d* fieldPosition(int tagId);

    // Registers the landmark tag sizes on this detector, so detect() returns
    // poses for them.
    void registerLandmarkTags();

    // Camera position from already-computed detections. False when none of them is
    // a pose-bearing landmark tag.
    static bool locate(const std::vector<DetectionResult>& detections,
                       CameraPosition& position);

private:
    // Camera position implied by one pose-bearing detection of a known tag.
    static bool cameraPositionForTag(const DetectionResult& detection, double tagFieldX,
                                     double tagFieldY, CameraPosition& position);

    cv::Ptr<cv::aruco::ArucoDetector> detector;

    cv::Mat cameraMatrix;
    cv::Mat distCoeffs;
    bool calibrated = false;

    std::map<int, double> markerSizes;
};

} // namespace vision
