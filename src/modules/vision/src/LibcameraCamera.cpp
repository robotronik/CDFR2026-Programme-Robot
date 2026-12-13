#include "vision/LibcameraCamera.hpp"

#include <chrono>
#include <cstring>

#include <sys/mman.h>

#include <opencv2/imgproc.hpp>

#include <libcamera/base/event_dispatcher.h>
#include <libcamera/base/thread.h>
#include <libcamera/control_ids.h>
#include <libcamera/formats.h>

#include "utils/logger.hpp"

namespace vision {

namespace {

// Give up the frame wait after this long so a stalled driver cannot hang capture.
constexpr int kAcquireTimeoutMs = 1000;

// Converts one libcamera frame into a grayscale cv::Mat: the whole pipeline works
// on luminance only. The result owns its pixels, so it stays valid after the
// camera buffer is recycled. Returns false for formats it cannot unpack.
bool convertToGray(const RawFrame& raw, cv::Mat& out) {
    if (raw.data == nullptr || raw.width <= 0 || raw.height <= 0) {
        return false;
    }

    switch (raw.format) {
    case libcamera::formats::R8: {
        const cv::Mat gray(raw.height, raw.width, CV_8UC1, const_cast<uint8_t*>(raw.data),
                           raw.stride);
        out = gray.clone();
        return true;
    }
    case libcamera::formats::R10:
    case libcamera::formats::R12:
    case libcamera::formats::R16: {
        const cv::Mat gray16(raw.height, raw.width, CV_16UC1, const_cast<uint8_t*>(raw.data),
                             raw.stride);
        gray16.convertTo(out, CV_8U, 1.0 / 256.0);
        return true;
    }
    case libcamera::formats::BGRA8888:
    case libcamera::formats::RGBA8888:
#ifdef CAMERA_LIBCAMERA_HAVE_XRGB8888
    case libcamera::formats::ARGB8888:
    case libcamera::formats::ABGR8888:
    case libcamera::formats::XRGB8888:
    case libcamera::formats::XBGR8888:
#endif
    {
        const cv::Mat bgra(raw.height, raw.width, CV_8UC4, const_cast<uint8_t*>(raw.data),
                           raw.stride);
        // libcamera's "RGBA" is stored R,G,B,A in memory, i.e. BGRA byte order;
        // the XRGB/ARGB groups use the opposite order.
        if (raw.format == libcamera::formats::RGBA8888 ||
            raw.format == libcamera::formats::BGRA8888) {
            cv::cvtColor(bgra, out, cv::COLOR_BGRA2GRAY);
        } else {
            cv::cvtColor(bgra, out, cv::COLOR_RGBA2GRAY);
        }
        return true;
    }
    case CAMERA_FORMAT_BGR24: {
        const cv::Mat bgr(raw.height, raw.width, CV_8UC3, const_cast<uint8_t*>(raw.data),
                          raw.stride);
        cv::cvtColor(bgr, out, cv::COLOR_BGR2GRAY);
        return true;
    }
    case CAMERA_FORMAT_RGB24: {
        const cv::Mat rgb(raw.height, raw.width, CV_8UC3, const_cast<uint8_t*>(raw.data),
                          raw.stride);
        cv::cvtColor(rgb, out, cv::COLOR_RGB2GRAY);
        return true;
    }
    case libcamera::formats::YUYV: {
        const cv::Mat yuyv(raw.height, raw.width, CV_8UC2, const_cast<uint8_t*>(raw.data),
                           raw.stride);
        cv::cvtColor(yuyv, out, cv::COLOR_YUV2GRAY_YUYV);
        return true;
    }
    case libcamera::formats::UYVY: {
        const cv::Mat uyvy(raw.height, raw.width, CV_8UC2, const_cast<uint8_t*>(raw.data),
                           raw.stride);
        cv::cvtColor(uyvy, out, cv::COLOR_YUV2GRAY_UYVY);
        return true;
    }
    case libcamera::formats::NV12:
    case libcamera::formats::NV21:
    case libcamera::formats::YUV420: {
        // The ISP's Y plane alone: the chroma planes of the monochrome OV9281 are
        // pure noise, and the detector only needs luminance.
        const cv::Mat gray(raw.height, raw.width, CV_8UC1, const_cast<uint8_t*>(raw.data),
                           raw.stride);
        out = gray.clone();
        return true;
    }
    default:
        return false;
    }
}

} // namespace

LibcameraCamera::~LibcameraCamera() {
    close();
}

void LibcameraCamera::onRequestCompleted(libcamera::Request* request) {
    if (request->status() == libcamera::Request::RequestCancelled) {
        return;
    }
    // Requeue the buffer to keep the pipeline fed; publish the first available.
    if (started) {
        request->reuse(libcamera::Request::ReuseBuffers);
        applyControls(request);
        camera->queueRequest(request);
    }
    if (ready == nullptr) {
        ready = request->buffers().begin()->second;
    }
}

bool LibcameraCamera::open(int deviceIndex, int requestedWidth, int requestedHeight) {
    close();

    manager = std::make_unique<libcamera::CameraManager>();
    if (manager->start() < 0) {
        LOG_ERROR("Libcamera - failed to start the camera manager");
        manager.reset();
        return false;
    }

    if (manager->cameras().empty()) {
        LOG_ERROR("Libcamera - no camera detected");
        manager->stop();
        manager.reset();
        return false;
    }

    // Select the requested device when the index is in range, else the first
    // camera (with a single CsiCameraProvider, a device index implies no
    // ordering).
    std::string selected;
    const auto cameras = manager->cameras();
    if (deviceIndex >= 0 && static_cast<std::size_t>(deviceIndex) < cameras.size()) {
        selected = cameras[deviceIndex]->id();
    }
    if (selected.empty() || manager->get(selected) == nullptr) {
        selected = cameras.front()->id();
    }

    camera = manager->get(selected);
    if (!camera || camera->acquire() < 0) {
        LOG_ERROR("Libcamera - failed to acquire camera '", selected, "' (busy?)");
        camera.reset();
        manager->stop();
        manager.reset();
        return false;
    }

    if (!configure(requestedWidth, requestedHeight) || !allocateBuffers()) {
        camera->release();
        camera.reset();
        manager->stop();
        manager.reset();
        return false;
    }

    ready = nullptr;
    started = false;
    opened = true;
    LOG_GREEN_INFO("Libcamera - camera '", selected, "' opened at ", width, "x", height,
                   " (", pixelFormat.toString(), ")");
    return true;
}

bool LibcameraCamera::configure(int requestedWidth, int requestedHeight) {
    std::unique_ptr<libcamera::CameraConfiguration> configuration =
        camera->generateConfiguration({libcamera::StreamRole::Viewfinder});
    if (!configuration) {
        LOG_ERROR("Libcamera - failed to generate a camera configuration");
        return false;
    }

    libcamera::StreamConfiguration& streamConfig = configuration->at(0);
    // YUV420 passes through the Pi 5's hardware ISP (contrast/brightness/
    // exposure); convertToGray keeps only the Y plane.
    streamConfig.pixelFormat = libcamera::formats::YUV420;
    streamConfig.size.width = static_cast<unsigned int>(requestedWidth);
    streamConfig.size.height = static_cast<unsigned int>(requestedHeight);

    libcamera::CameraConfiguration::Status status = configuration->validate();
    if (status == libcamera::CameraConfiguration::Invalid) {
        LOG_WARNING("Libcamera - YUV420 format invalid for camera, falling back to default configuration");
        configuration = camera->generateConfiguration({libcamera::StreamRole::Viewfinder});
        if (!configuration) {
            LOG_ERROR("Libcamera - failed to generate a fallback camera configuration");
            return false;
        }
        libcamera::StreamConfiguration& fallbackStreamConfig = configuration->at(0);
        fallbackStreamConfig.size.width = static_cast<unsigned int>(requestedWidth);
        fallbackStreamConfig.size.height = static_cast<unsigned int>(requestedHeight);
        status = configuration->validate();
        if (status == libcamera::CameraConfiguration::Invalid) {
            LOG_ERROR("Libcamera - camera configuration is invalid");
            return false;
        }
    }
    if (status == libcamera::CameraConfiguration::Adjusted) {
        LOG_WARNING("Libcamera - requested ", requestedWidth, "x", requestedHeight, " adjusted to ",
                    configuration->at(0).size.width, "x", configuration->at(0).size.height, " (",
                    configuration->at(0).pixelFormat.toString(), ")");
    }

    if (camera->configure(configuration.get()) < 0) {
        LOG_ERROR("Libcamera - failed to apply the camera configuration");
        return false;
    }

    // configure() may replace the configuration; read the negotiated values back.
    const libcamera::StreamConfiguration& negotiated = configuration->at(0);
    stream = negotiated.stream();
    if (stream == nullptr) {
        LOG_ERROR("Libcamera - the camera configuration has no stream");
        return false;
    }

    width = static_cast<int>(negotiated.size.width);
    height = static_cast<int>(negotiated.size.height);
    stride = static_cast<int>(negotiated.stride);
    pixelFormat = negotiated.pixelFormat;

    config = std::move(configuration);
    return true;
}

bool LibcameraCamera::allocateBuffers() {
    allocator = std::make_unique<libcamera::FrameBufferAllocator>(camera);
    if (allocator->allocate(stream) < 0) {
        LOG_ERROR("Libcamera - failed to allocate frame buffers");
        return false;
    }

    const std::vector<std::unique_ptr<libcamera::FrameBuffer>>& buffers = allocator->buffers(stream);
    if (buffers.empty()) {
        LOG_ERROR("Libcamera - no frame buffers were allocated");
        return false;
    }

    requests.clear();
    for (const std::unique_ptr<libcamera::FrameBuffer>& buffer : buffers) {
        std::unique_ptr<libcamera::Request> request = camera->createRequest();
        if (request == nullptr) {
            LOG_ERROR("Libcamera - failed to create a capture request");
            return false;
        }
        if (request->addBuffer(stream, buffer.get()) < 0) {
            LOG_ERROR("Libcamera - failed to attach a buffer to a request");
            return false;
        }
        applyControls(request.get());
        requests.push_back(std::move(request));
    }
    return true;
}

void LibcameraCamera::applyControls(libcamera::Request* request) const {
    if (request == nullptr) {
        return;
    }
    request->controls().set(libcamera::controls::ExposureValue, exposureValue);
    request->controls().set(libcamera::controls::Contrast, contrast);
    request->controls().set(libcamera::controls::Brightness, brightness);
}

void LibcameraCamera::setExposureValue(float ev) {
    exposureValue = ev;
}

void LibcameraCamera::setContrast(float value) {
    contrast = value;
}

void LibcameraCamera::setBrightness(float value) {
    brightness = value;
}

void LibcameraCamera::queueAll() {
    for (const std::unique_ptr<libcamera::Request>& request : requests) {
        if (camera->queueRequest(request.get()) < 0) {
            LOG_ERROR("Libcamera - failed to queue a capture request");
        }
    }
}

bool LibcameraCamera::captureFrame(cv::Mat& outFrame) {
    RawFrame raw;
    if (!grabRaw(raw) || !convertToGray(raw, outFrame)) {
        outFrame.release();
        return false;
    }
    return true;
}

bool LibcameraCamera::grabRaw(RawFrame& out) {
    if (!opened) {
        return false;
    }

    if (!started) {
        if (camera->start() < 0) {
            LOG_ERROR("Libcamera - failed to start the camera");
            return false;
        }
        started = true;
        camera->requestCompleted.connect(this, &LibcameraCamera::onRequestCompleted);
        queueAll();
    }

    // Drain the dispatcher until a frame arrives or the timeout expires.
    ready = nullptr;
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(kAcquireTimeoutMs);
    libcamera::EventDispatcher* dispatcher =
        libcamera::Thread::current()->eventDispatcher();
    while (ready == nullptr && dispatcher != nullptr) {
        dispatcher->processEvents();
        if (ready == nullptr && std::chrono::steady_clock::now() >= deadline) {
            break;
        }
    }

    if (ready == nullptr) {
        // Reporting a missing frame is the capture loop's job (Cam), for every
        // backend.
        return false;
    }

    fillRawFrame(out);
    ready = nullptr;
    return true;
}

void LibcameraCamera::fillRawFrame(RawFrame& out) const {
    out.width = width;
    out.height = height;
    out.stride = stride;
    out.format = pixelFormat;
    out.data = nullptr;

    // libcamera returned a std::vector<Plane> up to 0.6 and a Span<const Plane>
    // from 0.7; `auto` keeps both working.
    const auto& planes = ready->planes();
    if (planes.empty()) {
        return;
    }

    // Publish plane 0 only: for a planar format it is the Y plane, which carries
    // all the luminance the grayscale pipeline uses, and a packed format keeps
    // every byte of the image in its first plane.
    const libcamera::FrameBuffer::Plane& plane = planes.front();
    const std::size_t length = static_cast<std::size_t>(plane.length);
    void* mapped = mmap(nullptr, length, PROT_READ, MAP_SHARED, plane.fd.get(), 0);
    if (mapped == MAP_FAILED) {
        LOG_WARNING("Libcamera - failed to map the frame buffer");
        return;
    }
    buffer.resize(length);
    std::memcpy(buffer.data(), mapped, length);
    munmap(mapped, length);
    out.data = buffer.data();
}

void LibcameraCamera::close() {
    if (!opened && !camera && !manager) {
        return;
    }

    if (camera && started) {
        camera->requestCompleted.disconnect(this, &LibcameraCamera::onRequestCompleted);
        camera->stop();
        started = false;
    }

    // Requests are owned by the vector and destroyed here; the frame buffers
    // they reference are freed with the allocator below.
    requests.clear();
    ready = nullptr;

    allocator.reset();
    stream = nullptr;
    config.reset();
    buffer.clear();
    pixelFormat = libcamera::PixelFormat();

    if (camera) {
        camera->release();
        camera.reset();
    }
    if (manager) {
        manager->stop();
        manager.reset();
    }

    opened = false;
}

} // namespace vision
