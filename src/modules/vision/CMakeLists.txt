add_library(vision OBJECT)

target_sources(vision
    PRIVATE
        src/ArucoDetector.cpp
        src/Cam.cpp
        src/CaptureDevice.cpp
        src/FeaturesLocalizer.cpp
        src/V4l2Capture.cpp
)

# libcamera capture is ARM-only: the x86_64 build uses the V4L2 backend so it runs
# without libcamera installed.
if(CMAKE_CROSSCOMPILING)
    target_sources(vision PRIVATE src/LibcameraCamera.cpp)
endif()

target_include_directories(vision
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# OpenCV: native ArUco marker detection and frame handling. The images install
# only the module packages (no OpenCVConfig.cmake), so find the headers and link
# the modules by name.
find_path(OpenCV_INCLUDE_DIR opencv2/core.hpp PATH_SUFFIXES opencv4 REQUIRED)
target_include_directories(vision SYSTEM PUBLIC ${OpenCV_INCLUDE_DIR})

target_link_libraries(vision
    PUBLIC
        utils
        defs
        external_robot_interfaces
        project_compiler_options
        Threads::Threads
        opencv_core
        opencv_imgproc
        opencv_imgcodecs
        opencv_videoio
        opencv_calib3d
        opencv_features2d
        opencv_objdetect
)

# libcamera: native capture on the Raspberry Pi 5 (OV9281 behind the PiSP ISP,
# whose frames the V4L2 backend cannot decode).
if(CMAKE_CROSSCOMPILING)
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(LIBCAMERA IMPORTED_TARGET libcamera)
    if(NOT TARGET PkgConfig::LIBCAMERA)
        message(FATAL_ERROR "libcamera not found for the ARM target (install libcamera-dev:arm64)")
    endif()
    target_link_libraries(vision PUBLIC PkgConfig::LIBCAMERA)
    target_compile_definitions(vision PUBLIC CAMERA_USE_LIBCAMERA)

    # The libcamera `base/` headers are internal: some packages omit them, the Pi
    # package ships ones that refuse to compile. Provide our own ABI-compatible
    # declarations, include-dir first so they win over any installed copy.
    target_include_directories(vision PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include/compat)

    # The packed RGB/BGR and XRGB/ARGB format names moved between libcamera
    # releases (the Pi fork lags upstream). Probe the installed header instead of
    # trusting the version string, so the frame converter always compiles.
    find_path(LIBCAMERA_FORMATS_HEADER
        NAMES libcamera/formats.h
        PATHS ${LIBCAMERA_INCLUDE_DIRS}
        NO_DEFAULT_PATH)
    if(LIBCAMERA_FORMATS_HEADER)
        file(READ "${LIBCAMERA_FORMATS_HEADER}/libcamera/formats.h" LIBCAMERA_FORMATS_H)
        if(LIBCAMERA_FORMATS_H MATCHES "PixelFormat[ \t]+RGB24")
            target_compile_definitions(vision PUBLIC CAMERA_LIBCAMERA_FORMAT_RGB24)
        endif()
        if(LIBCAMERA_FORMATS_H MATCHES "PixelFormat[ \t]+XRGB8888")
            target_compile_definitions(vision PUBLIC CAMERA_LIBCAMERA_HAVE_XRGB8888)
        endif()
    else()
        if(LIBCAMERA_VERSION VERSION_GREATER_EQUAL "0.3")
            target_compile_definitions(vision PUBLIC CAMERA_LIBCAMERA_FORMAT_RGB24)
        endif()
        if(LIBCAMERA_VERSION VERSION_GREATER_EQUAL "0.2")
            target_compile_definitions(vision PUBLIC CAMERA_LIBCAMERA_HAVE_XRGB8888)
        endif()
    endif()

    # Allow unresolved symbols in linked shared objects (target libraries resolve
    # theirs at runtime on the Pi); unresolved symbols in our own objects remain
    # errors.
    target_link_options(vision INTERFACE -Wl,--allow-shlib-undefined)
endif()
