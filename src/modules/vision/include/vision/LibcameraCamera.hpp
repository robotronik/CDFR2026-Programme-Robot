#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include <libcamera/base/object.h>
#include <libcamera/formats.h>
#include <libcamera/libcamera.h>

#include "vision/CaptureDevice.hpp"

// The 24-bit packed RGB/BGR format constants were renamed in libcamera 0.3:
// RGB888/BGR888 became RGB24/BGR24. CMake probes the installed header and
// defines the selector, so the frame converters compile against either.
#ifdef CAMERA_LIBCAMERA_FORMAT_RGB24
#  define CAMERA_FORMAT_RGB24 libcamera::formats::RGB24
#  define CAMERA_FORMAT_BGR24 libcamera::formats::BGR24
#else
#  define CAMERA_FORMAT_RGB24 libcamera::formats::RGB888
#  define CAMERA_FORMAT_BGR24 libcamera::formats::BGR888
#endif

namespace vision {

// Non-owning view of one captured frame: `data` points to packed pixels with
// `stride` bytes per row. The layout is libcamera-specific and is converted to
// grayscale by this backend. The buffer is only valid until the next capture.
struct RawFrame {
    int width = 0;
    int height = 0;
    int stride = 0;
    int format = 0;
    const uint8_t* data = nullptr;
};

// libcamera capture backend: owns the camera and the whole capture pipeline
// (configuration, buffers, request queue). On the Pi 5 the OV9281 sits behind the
// PiSP ISP, so the plain V4L2 node only exposes raw Bayer frames OpenCV cannot
// decode; libcamera drives the sensor -> ISP -> frame pipeline.
//
// Deriving from libcamera::Object is required: libcamera delivers
// requestCompleted on its own internal thread, and only an Object's signal
// connection is marshalled onto the thread that created it (the capture thread
// that pumps the dispatcher). The latest frame is copied into an owned buffer
// that stays valid until the next capture.
class LibcameraCamera : public libcamera::Object, public CaptureDevice {
public:
    LibcameraCamera() = default;
    ~LibcameraCamera() override;

    LibcameraCamera(const LibcameraCamera&) = delete;
    LibcameraCamera& operator=(const LibcameraCamera&) = delete;

    // Starts the camera manager, acquires a camera and configures it for the
    // requested size (clamped to what the sensor can deliver).
    bool open(int deviceIndex, int width, int height) override;

    // Stops and releases everything acquired by open().
    void close() override;

    bool isOpen() const override { return opened; }

    // Controls
    void setExposureValue(float ev) override;
    void setContrast(float contrast) override;
    void setBrightness(float brightness) override;

    // Waits for the next frame (bounded by a timeout) and converts it to grayscale
    // CV_8UC1. False on timeout or a format it cannot unpack.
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
    // libcamera 0.2 has no Camera::isRunning(); track it to stop/queue only once
    // capture has started.
    bool started = false;

    // Configured stream metrics, to interpret the completed frame's planes.
    int width = 0;
    int height = 0;
    int stride = 0;
    libcamera::PixelFormat pixelFormat;

    // Owned copy of the latest frame, repacked so it outlives the mmap'ed camera
    // buffer. Mutable because fillRawFrame() is const.
    mutable std::vector<uint8_t> buffer;
};

} // namespace vision
