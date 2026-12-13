#pragma once

#include <memory>
#include <string>

#include <opencv2/core.hpp>

namespace vision {

// Camera sensor controls, in normalised units (exposure in EV).
struct CameraControls {
    float exposureValue = 1.5f;
    float contrast = 1.3f;
    float brightness = 0.0f;
};

// Reads the optional exposure_value/contrast/brightness from a calibration file,
// keeping the defaults when a key is absent or the file cannot be opened.
CameraControls loadCameraControls(const std::string& calibrationFilePath);

// A grayscale frame source. Cam owns one and never learns which backend it is
// (V4L2 on x86_64, libcamera on the Raspberry Pi).
class CaptureDevice {
public:
    virtual ~CaptureDevice() = default;

    // Opens the device and negotiates the closest size it supports.
    virtual bool open(int deviceIndex, int width, int height) = 0;
    virtual void close() = 0;
    virtual bool isOpen() const = 0;

    // Grabs the next frame as CV_8UC1. Returns false on timeout or error.
    virtual bool captureFrame(cv::Mat& outFrame) = 0;

    virtual void setExposureValue(float ev) = 0;
    virtual void setContrast(float contrast) = 0;
    virtual void setBrightness(float brightness) = 0;
};

// Builds the platform's capture backend: libcamera on the Pi (cross build), V4L2
// otherwise.
std::unique_ptr<CaptureDevice> makeCaptureDevice();

} // namespace vision
