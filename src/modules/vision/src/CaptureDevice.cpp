#include "vision/CaptureDevice.hpp"

#include <opencv2/core.hpp>

#include "vision/V4l2Capture.hpp"
#ifdef CAMERA_USE_LIBCAMERA
#  include "vision/LibcameraCamera.hpp"
#endif

namespace vision {

CameraControls loadCameraControls(const std::string& calibrationFilePath) {
    CameraControls controls;
    cv::FileStorage fs(calibrationFilePath, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        return controls;
    }

    double value = 0.0;
    if (!fs["exposure_value"].empty()) {
        fs["exposure_value"] >> value;
        controls.exposureValue = static_cast<float>(value);
    }
    if (!fs["contrast"].empty()) {
        fs["contrast"] >> value;
        controls.contrast = static_cast<float>(value);
    }
    if (!fs["brightness"].empty()) {
        fs["brightness"] >> value;
        controls.brightness = static_cast<float>(value);
    }
    return controls;
}

std::unique_ptr<CaptureDevice> makeCaptureDevice() {
#ifdef CAMERA_USE_LIBCAMERA
    return std::make_unique<LibcameraCamera>();
#else
    return std::make_unique<V4l2Capture>();
#endif
}

} // namespace vision
