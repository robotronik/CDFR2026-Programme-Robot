#include "vision/V4l2Capture.hpp"

#include <opencv2/imgproc.hpp>

#include "utils/logger.hpp"

namespace vision {

bool V4l2Capture::open(int deviceIndex, int width, int height) {
    if (capture.isOpened()) {
        capture.release();
    }

    // GStreamer fails to start for plain UVC webcams; use V4L2, fall back otherwise.
#ifdef __linux__
    capture.open(deviceIndex, cv::CAP_V4L2);
    if (!capture.isOpened()) {
        capture.open(deviceIndex);
    }
#else
    capture.open(deviceIndex);
#endif
    if (!capture.isOpened()) {
        LOG_ERROR("failed to open camera device ", deviceIndex);
        return false;
    }

    // The driver picks the closest mode, so trust the size read back.
    capture.set(cv::CAP_PROP_FRAME_WIDTH, width);
    capture.set(cv::CAP_PROP_FRAME_HEIGHT, height);

    const int actualWidth = static_cast<int>(capture.get(cv::CAP_PROP_FRAME_WIDTH));
    const int actualHeight = static_cast<int>(capture.get(cv::CAP_PROP_FRAME_HEIGHT));
    if (actualWidth != width || actualHeight != height) {
        LOG_WARNING("camera ", deviceIndex, " does not support ", width, "x", height, ", using ",
                    actualWidth, "x", actualHeight);
    }

    const int fourcc = static_cast<int>(capture.get(cv::CAP_PROP_FOURCC));
    char fourccText[5] = {0};
    for (int i = 0; i < 4; ++i) {
        fourccText[i] = static_cast<char>((fourcc >> (8 * i)) & 0xFF);
    }
    LOG_GREEN_INFO("camera ", deviceIndex, " opened at ", actualWidth, "x", actualHeight, " (",
                   fourccText, ")");
    return true;
}

void V4l2Capture::close() {
    if (capture.isOpened()) {
        capture.release();
    }
}

bool V4l2Capture::isOpen() const {
    return capture.isOpened();
}

bool V4l2Capture::captureFrame(cv::Mat& outFrame) {
    if (!capture.isOpened()) {
        return false;
    }

    capture >> outFrame;
    if (outFrame.empty()) {
        outFrame.release();
        return false;
    }

    if (outFrame.channels() == 3) {
        cv::cvtColor(outFrame, outFrame, cv::COLOR_BGR2GRAY);
    } else if (outFrame.channels() == 4) {
        cv::cvtColor(outFrame, outFrame, cv::COLOR_BGRA2GRAY);
    }
    return true;
}

} // namespace vision
