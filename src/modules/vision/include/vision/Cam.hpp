#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>

#include "drive_interface.h"
#include "vision/ArucoDetector.hpp"
#include "vision/CaptureDevice.hpp"
#include "vision/FeaturesLocalizer.hpp"

// Camera <-> robot frame conversion (offsets in CameraGeometry.hpp).
position_t cameraToRobot(const position_t& cameraPose);
position_t robotToCamera(const position_t& robotPose);

// Captures frames on its own thread and localises the camera; both localisers
// run every frame, the feature result preferred, and ArUco also feeds the stones.
class Cam {
public:
    Cam(int width, int height);
    ~Cam();

    // Selects the camera and loads its calibrations; negative camNumber emulates
    // a camera that is never started.
    void init(int camNumber, const char* calibrationFilePath, const char* mapFilePath);

    void start();
    void stop();

    // Odometry prior; restricts the feature search.
    void setPrior(const position_t& robotPose);

    // Latest camera pose (use cameraToRobot() for the robot pose).
    bool getLocalisation(position_t& cameraPose) const;

    // Detections of the latest frame. A copy, safe to read from another thread.
    std::vector<vision::DetectionResult> getDetections() const;

    bool getRawPreview(std::vector<uchar>& jpeg) const;

    void setExposureValue(float ev);
    void setContrast(float contrast);
    void setBrightness(float brightness);
    float getExposureValue() const;
    float getContrast() const;
    float getBrightness() const;

    // Stones in the latest frame, placed from the given camera pose.
    std::vector<vision::StoneDetection> getStoneDetections(const position_t& cameraPose) const;

private:
    void workerLoop();
    // Pushes `controls` to the device; call with captureMutex held.
    void applyControls();

    int id = -1;
    int width;
    int height;
    std::atomic<bool> running{false};
    std::thread worker;

    vision::ArucoDetector detector;
    vision::FeaturesLocalizer featuresLocalizer;

    // V4L2 or libcamera (see makeCaptureDevice), guarded with the controls.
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
