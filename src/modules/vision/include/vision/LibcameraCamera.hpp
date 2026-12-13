#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include <libcamera/base/object.h>
#include <libcamera/formats.h>
#include <libcamera/libcamera.h>

#include "vision/CaptureDevice.hpp"

// RGB888/BGR888 became RGB24/BGR24 in libcamera 0.3; CMake picks the selector.
#ifdef CAMERA_LIBCAMERA_FORMAT_RGB24
#  define CAMERA_FORMAT_RGB24 libcamera::formats::RGB24
#  define CAMERA_FORMAT_BGR24 libcamera::formats::BGR24
#else
#  define CAMERA_FORMAT_RGB24 libcamera::formats::RGB888
#  define CAMERA_FORMAT_BGR24 libcamera::formats::BGR888
#endif

namespace vision {

// Non-owning view of one captured frame (`data`: packed pixels, `stride` bytes
// per row); valid until the next capture.
struct RawFrame {
    int width = 0;
    int height = 0;
    int stride = 0;
    int format = 0;
    const uint8_t* data = nullptr;
};

// libcamera capture backend (Pi 5). Owns the camera pipeline; derives from
// libcamera::Object so requestCompleted is marshalled onto this thread.
class LibcameraCamera : public libcamera::Object, public CaptureDevice {
public:
    LibcameraCamera() = default;
    ~LibcameraCamera() override;

    LibcameraCamera(const LibcameraCamera&) = delete;
    LibcameraCamera& operator=(const LibcameraCamera&) = delete;

    bool open(int deviceIndex, int width, int height) override;
    void close() override;
    bool isOpen() const override { return opened; }

    void setExposureValue(float ev) override;
    void setContrast(float contrast) override;
    void setBrightness(float brightness) override;

    // Next frame as grayscale CV_8UC1; false on timeout or unsupported format.
    bool captureFrame(cv::Mat& outFrame) override;

private:
    bool configure(int width, int height);
    bool allocateBuffers();
    void queueAll();
    void onRequestCompleted(libcamera::Request* request);
    bool grabRaw(RawFrame& out);
    void fillRawFrame(RawFrame& out) const;
    void applyControls(libcamera::Request* request) const;

    float exposureValue = 1.5f;
    float contrast = 1.3f;
    float brightness = 0.0f;

    std::unique_ptr<libcamera::CameraManager> manager;
    std::shared_ptr<libcamera::Camera> camera;
    std::unique_ptr<libcamera::CameraConfiguration> config;
    libcamera::Stream* stream = nullptr;
    std::unique_ptr<libcamera::FrameBufferAllocator> allocator;
    std::vector<std::unique_ptr<libcamera::Request>> requests;

    const libcamera::FrameBuffer* ready = nullptr;

    bool opened = false;
    // libcamera 0.2 has no Camera::isRunning().
    bool started = false;

    int width = 0;
    int height = 0;
    int stride = 0;
    libcamera::PixelFormat pixelFormat;

    // Owned copy of the latest frame (mutable: fillRawFrame is const).
    mutable std::vector<uint8_t> buffer;
};

} // namespace vision
