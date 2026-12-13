#pragma once

#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>

#include "vision/CameraGeometry.hpp"

namespace vision {

// Constant capture pixel -> ground mapping, built once per frame size. Ground
// positions are in the robot frame (x forwards, y left, origin under the camera).
struct GroundWarper {
    double mm_per_px = 4.0;
    double x0 = 0.0; // ground bounds, millimetres
    double y0 = 0.0;
    cv::Size out_size;
    cv::Mat homography; // CV_64F 3x3, capture pixel -> ground mm

    cv::Point2d robotMm(const cv::Point2d& px) const;
    cv::Point2d cameraPatchPx() const;
};

// Localises the robot by matching ground features between a rectified capture and
// the field map; a match is a scale-free rigid motion fitted by RANSAC.
class FeaturesLocalizer {
public:
    FeaturesLocalizer();

    // Odometry prior; restricts the match to a window around it.
    void setPrior(const CameraPosition& value) { prior = value; }

    bool loadCalibration(const std::string& cameraFilePath);
    bool loadMap(const std::string& mapFilePath);

    // Rectifies a grayscale frame, matches it against the map and fills
    // `position`; `hasStartingPosition` restricts the search around the prior.
    bool locate(const cv::Mat& frame, CameraPosition& position, bool hasStartingPosition);

private:
    bool buildWarper(const cv::Size& size);

    CameraPosition prior;

    cv::Mat camera_matrix;
    cv::Mat dist_coeffs;
    bool calibrated = false;

    GroundWarper warper;
    cv::Size warper_size;

    cv::Mat capture_to_patch_x;
    cv::Mat capture_to_patch_y;

    double map_mm_per_px = 1.0;
    cv::Point2d map_origin_px;
    cv::Mat map_descriptors;
    std::vector<cv::Point2d> map_points_px;

    cv::Ptr<cv::AKAZE> detector;
    cv::Ptr<cv::BFMatcher> matcher;
};

} // namespace vision
