#pragma once

#include <opencv2/core.hpp>
#include <opencv2/videoio.hpp>

#include "vision/CaptureDevice.hpp"

namespace vision {

// V4L2/UVC webcam backend (x86_64). Exposure/contrast/brightness are no-ops.
class V4l2Capture : public CaptureDevice {
public:
    bool open(int deviceIndex, int width, int height) override;
    void close() override;
    bool isOpen() const override;
    bool captureFrame(cv::Mat& outFrame) override;

    void setExposureValue(float) override {}
    void setContrast(float) override {}
    void setBrightness(float) override {}

private:
    cv::VideoCapture capture;
};

} // namespace vision
