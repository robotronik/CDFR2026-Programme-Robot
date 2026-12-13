#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>

#include "drive_interface.h" // for position_t
#include "vision/ArucoDetector.hpp"
#include "vision/CaptureDevice.hpp"
#include "vision/FeaturesLocalizer.hpp"

// Camera offset in the robot frame, in millimetres and degrees.
constexpr double OFFSET_CAM_X = 129.0;
constexpr double OFFSET_CAM_Y = 4.5;
constexpr double OFFSET_CAM_A = 0.0;

// Stones are 110 mm cubes whose faces carry an 80 mm ArUco id 13 marker;
// the marker size sets the pose scale, the cube side places the marker above the
// cube centre.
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

// Fills `element` from a cube pose in the table frame: x/y/z in mm, the marker
// yaw in deg and the z component of the marker's x axis in the table frame. Sets
// the vertical flag (the x axis turned vertical, i.e. the stone standing on an
// edge), the planar pose (heading = yaw - 90 for a flat stone, yaw otherwise) and
// the stacking level (from z; 0 when vertical, since a vertical stone stands on
// the table at z = 0).
void fillStoneDetection(StoneDetection& element, double x, double y, double z, double yaw,
                        double markerAxisZ);

// Table-pose conversion between the camera frame and the robot frame, which are
// offset by (OFFSET_CAM_X, OFFSET_CAM_Y) and OFFSET_CAM_A.
position_t cameraToRobot(const position_t& cameraPose);
position_t robotToCamera(const position_t& robotPose);

// Captures frames on its own thread and localises the camera on the field. Both
// localisers run every frame; when both succeed the feature result is reported.
// ArUco detection also feeds the stone detections.
class Cam {
public:
    Cam(int width, int height);
    ~Cam();

    Cam(const Cam&) = delete;
    Cam& operator=(const Cam&) = delete;

    // Selects the camera and loads its calibrations. A negative camNumber
    // emulates a camera that is never started.
    void init(int camNumber, const char* calibrationFilePath, const char* mapFilePath);

    // Starts/stops the capture thread.
    void start();
    void stop();

    // Odometry estimate of the robot's pose; restricts the feature search.
    void setPrior(const position_t& robotPose);

    // Latest camera pose on the table (use cameraToRobot() for the robot pose).
    bool getLocalisation(position_t& cameraPose) const;

    // Marker detections of the latest frame, with their pose (rvec/tvec) when
    // available. A copy, so it is safe to inspect from another thread.
    std::vector<vision::DetectionResult> getDetections() const;

    // JPEG of the latest frame without any overlay.
    bool getRawPreview(std::vector<uchar>& jpeg) const;

    // Controls
    void setExposureValue(float ev);
    void setContrast(float contrast);
    void setBrightness(float brightness);
    float getExposureValue() const;
    float getContrast() const;
    float getBrightness() const;

    // Stones in the latest frame, placed from the given camera pose.
    std::vector<StoneDetection> getStoneDetections(const position_t& cameraPose) const;

    // Places one detection as the centre of its cube. False when it is not a
    // stone with a usable pose. The camera height and pitch default to the
    // mounted geometry; the tests override them for captures taken at other
    // heights.
    static bool stoneDetectionFromTag(const vision::DetectionResult& detection,
                                      const position_t& cameraPose,
                                      StoneDetection& element,
                                      double cameraHeightMm = CAMERA_HEIGHT_MM,
                                      double cameraPitchDeg = CAMERA_PITCH_DEG);

private:
    void workerLoop();

    int id = -1;
    int width;
    int height;
    std::atomic<bool> running{false};
    std::thread worker;

    // Detects the markers for the stones; it does not capture.
    vision::ArucoDetector detector;
    vision::FeaturesLocalizer featuresLocalizer;

    // The capture backend (V4L2 or libcamera), chosen by makeCaptureDevice() and
    // guarded with the controls so a live REST change cannot race an open().
    std::unique_ptr<vision::CaptureDevice> capture;
    mutable std::mutex captureMutex;
    vision::CameraControls controls;

    mutable std::mutex mutex;
    std::vector<vision::DetectionResult> detections;
    cv::Mat frame;
    bool hasLocalisation = false;
    position_t localisation = {0.0, 0.0, 0.0};

    bool hasPrior = false;
    position_t priorRobot = {0.0, 0.0, 0.0};
};
