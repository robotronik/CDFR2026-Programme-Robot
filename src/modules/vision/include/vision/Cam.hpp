#pragma once

#include <atomic>
#include <mutex>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>

#include "drive_interface.h" // for position_t
#include "vision/ArucoDetector.hpp"
#include "vision/FeaturesLocalizer.hpp"

// Camera offset in the robot frame, in millimetres and degrees.
constexpr double OFFSET_CAM_X = 129.0;
constexpr double OFFSET_CAM_Y = 4.5;
constexpr double OFFSET_CAM_A = 0.0;

// Game elements are 110 mm cubes whose faces carry an 80 mm ArUco id 13 marker;
// the marker size sets the pose scale, the cube side places the marker above the
// cube centre.
constexpr double GAME_ELEMENT_SIDE_MM = 110.0;
constexpr double GAME_ELEMENT_TAG_MM = 80.0;

// A game element's table pose in millimetres and degrees. The yaw follows the
// marker's own axes (a flat marker oriented like the field tags reads ~90 deg).
struct GameElement {
    // TODO: reuse position_t and model height as steps (1,2,3 + a vertical flag),
    // moving this to structs.hpp so the mat logic can share it.
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
};

// Table-pose conversion between the camera frame and the robot frame, which are
// offset by (OFFSET_CAM_X, OFFSET_CAM_Y) and OFFSET_CAM_A.
position_t cameraToRobot(const position_t& cameraPose);
position_t robotToCamera(const position_t& robotPose);

// Captures frames on its own thread and localises the camera on the field. Both
// localisers run every frame; when both succeed the feature result is reported.
// ArUco detection also feeds the game elements and the preview.
class Cam {
public:
    Cam() = default;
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

    // JPEG of the latest frame with the detected markers outlined and labelled.
    bool getPreview(std::vector<uchar>& jpeg) const;

    // JPEG of the latest frame without any overlay.
    bool getRawPreview(std::vector<uchar>& jpeg) const;

    // Controls
    void setExposureValue(float ev) { detector.setExposureValue(ev); }
    void setContrast(float contrast) { detector.setContrast(contrast); }
    void setBrightness(float brightness) { detector.setBrightness(brightness); }
    float getExposureValue() const { return detector.getExposureValue(); }
    float getContrast() const { return detector.getContrast(); }
    float getBrightness() const { return detector.getBrightness(); }

    // Game elements in the latest frame, placed from the given camera pose.
    std::vector<GameElement> getGameElements(const position_t& cameraPose) const;

    // Places one detection as the centre of its cube. False when it is not a
    // game element with a usable pose.
    static bool gameElementFromTag(const vision::DetectionResult& detection,
                                   const position_t& cameraPose,
                                   GameElement& element);

private:
    void workerLoop();

    int id = -1;
    std::atomic<bool> running{false};
    std::thread worker;

    // Owns the capture device; detects the markers for the preview and elements.
    vision::ArucoDetector detector;
    vision::FeaturesLocalizer featuresLocalizer;

    mutable std::mutex mutex;
    std::vector<vision::DetectionResult> detections;
    cv::Mat frame;
    bool hasLocalisation = false;
    position_t localisation = {0.0, 0.0, 0.0};

    bool hasPrior = false;
    position_t priorRobot = {0.0, 0.0, 0.0};
};
