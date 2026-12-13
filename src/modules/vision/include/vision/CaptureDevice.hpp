#pragma once

#include <memory>
#include <string>

#include <opencv2/core.hpp>

namespace vision {

// Camera sensor controls (exposure in EV).
struct CameraControls {
    float exposureValue = 1.5f;
    float contrast = 1.3f;
    float brightness = 0.0f;
};

// Reads exposure_value/contrast/brightness from a calibration file, keeping the
// defaults when a key is absent.
CameraControls loadCameraControls(const std::string& calibrationFilePath);

// A grayscale frame source; Cam owns one and never learns the backend.
class CaptureDevice {
public:
    virtual ~CaptureDevice() = default;

    virtual bool open(int deviceIndex, int width, int height) = 0;
    virtual void close() = 0;
    virtual bool isOpen() const = 0;

    // Next frame as CV_8UC1; false on timeout or error.
    virtual bool captureFrame(cv::Mat& outFrame) = 0;

    virtual void setExposureValue(float ev) = 0;
    virtual void setContrast(float contrast) = 0;
    virtual void setBrightness(float brightness) = 0;
};

// libcamera on the Pi (cross build), V4L2 otherwise.
std::unique_ptr<CaptureDevice> makeCaptureDevice();

} // namespace vision
