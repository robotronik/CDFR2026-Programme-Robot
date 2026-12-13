#pragma once

#include <cmath>

namespace vision {

// Angle helpers shared by the localisers and the pose conversions.
constexpr double DEG_TO_RAD = M_PI / 180.0;
constexpr double RAD_TO_DEG = 180.0 / M_PI;

// Wraps an angle into ]-180, 180].
inline double normalizeAngle(double angle) {
    while (angle > 180.0) angle -= 360.0;
    while (angle <= -180.0) angle += 360.0;
    return angle;
}

} // namespace vision
