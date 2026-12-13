#pragma once

#include <cmath>

// Field size in millimetres; the map and the rectified patch are both gridded
// from FIELD_WIDTH_MM.
constexpr double FIELD_WIDTH_MM = 2000.0;

// Camera mounting, measured on the real robot from the landmark-tag poses
// (tests/data/aruco_loc): height above the table and downward tilt. The field of
// view comes from the calibration instead, so any lens works.
constexpr double CAMERA_HEIGHT_MM = 217.0;
constexpr double CAMERA_PITCH_DEG = 43.1;

// Camera offset from the robot frame, in millimetres and degrees.
constexpr double OFFSET_CAM_X = 129.0;
constexpr double OFFSET_CAM_Y = 4.5;
constexpr double OFFSET_CAM_A = 0.0;

namespace vision {

// Angle helpers shared by the localisers and the pose conversions.
constexpr double RAD_PER_DEG = M_PI / 180.0; // radians per degree
constexpr double DEG_PER_RAD = 180.0 / M_PI; // degrees per radian

// Wraps an angle into ]-180, 180].
inline double normalizeAngle(double angle) {
    while (angle > 180.0)
        angle -= 360.0;
    while (angle <= -180.0)
        angle += 360.0;
    return angle;
}

// Camera field pose: x/y in millimetres, z the height above the ground, heading
// in degrees normalized to ]-180, 180].
struct CameraPosition {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double heading = 0.0;
};

} // namespace vision
