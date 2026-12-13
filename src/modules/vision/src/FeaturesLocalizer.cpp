#include "vision/FeaturesLocalizer.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "utils/logger.hpp"

namespace vision {

namespace {

// Working grid (mm/px): map and patch share it, so a match is scale-free.
constexpr double kMmPerPx = 1.5;

// Box high-pass (removes glare) + CLAHE (local contrast) before AKAZE, on the
// map and every patch, so the same markings are detected across lighting.
constexpr int kHighpassKernel = 15;      // box size, pixels (odd)
// High-pass gain; raises signal and noise together, so stays at 1.0.
constexpr double kHighpassGain = 1.0;
// Low clip limit: stops CLAHE amplifying noise in flat panels.
constexpr double kClaheClip = 0.5;       // CLAHE clip limit
constexpr int kClaheTile = 8;            // CLAHE tile grid

// Cropped fraction of the (trapezoid) footprint; the rest is mostly black.
constexpr double kPatchCrop = 0.85;

// AKAZE MLDB; the 486-bit width is required or OpenCV returns 1-byte descriptors.
constexpr float kAkazeThreshold = 0.0002f;
constexpr int kAkazeDescriptorSize = 486;
constexpr int kAkazeDescriptorChannels = 3;

// Two octave layers: coarser scales add no keypoints on this map.
constexpr int kAkazeOctaveLayers = 2;

// Lowe's ratio test.
constexpr float kRatioTest = 0.95f;

// RANSAC fit of the map-to-patch rigid motion.
constexpr double kRansacMm = 8.0;
constexpr double kRansacConfidence = 0.999;
constexpr int kRansacMaxIters = 5000;
constexpr int kRansacRefineIters = 10;
// Minimum inliers; prefer no fix over a spurious one.
constexpr double kMinInliers = 15.0;
constexpr double kMinInlierSpanMm = 300.0;

// Odometry prior yaw slack.
constexpr double kPriorYawSlackDeg = 15.0;

// Reject a fitted turn the prior rules out (the texture admits 180 deg flips).
constexpr double kPriorHeadingToleranceDeg = 25.0;

cv::Mat normalizeIllumination(const cv::Mat& gray) {
    cv::Mat background;
    cv::boxFilter(gray, background, CV_8U, cv::Size(kHighpassKernel, kHighpassKernel));
    cv::Mat highpass;
    cv::subtract(gray, background, highpass, cv::noArray(), CV_16S);
    cv::Mat normalized;
    highpass.convertTo(normalized, CV_8U, kHighpassGain, 128.0);

    cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(kClaheClip,
                                               cv::Size(kClaheTile, kClaheTile));
    cv::Mat out;
    clahe->apply(normalized, out);
    return out;
}

// Bounding box grown point by point.
struct Bounds2d {
    double minX = 1e18, minY = 1e18;
    double maxX = -1e18, maxY = -1e18;

    void add(double x, double y) {
        minX = std::min(minX, x);
        maxX = std::max(maxX, x);
        minY = std::min(minY, y);
        maxY = std::max(maxY, y);
    }

    bool empty() const { return minX > maxX; }
    double width() const { return maxX - minX; }
    double height() const { return maxY - minY; }
};

// Camera-to-ground rotation (columns: right, up, forward), pitched down.
cv::Matx33d cameraRotation(double pitchDeg) {
    const double p = pitchDeg * RAD_PER_DEG;
    const double cp = std::cos(p);
    const double sp = std::sin(p);
    return cv::Matx33d(
         1.0,  0.0,  0.0,
         0.0,   cp,  -sp,
         0.0,  -sp,  -cp);
}

// Pixel -> ground mm homography from the calibrated intrinsics.
cv::Matx33d captureHomography(const cv::Matx33d& cameraMatrix,
                              double pitchDeg, double heightMm) {
    cv::Matx33d kInv = cameraMatrix.inv();
    // Negate the vertical row (image rows grow downward).
    kInv(1, 0) = -kInv(1, 0);
    kInv(1, 1) = -kInv(1, 1);
    kInv(1, 2) = -kInv(1, 2);
    const cv::Matx33d m = cameraRotation(pitchDeg) * kInv;

    const double camY = heightMm / 1000.0;
    const cv::Matx33d h(
        -camY * m(0, 0), -camY * m(0, 1), -camY * m(0, 2),
        -camY * m(2, 0), -camY * m(2, 1), -camY * m(2, 2),
              m(1, 0),        m(1, 1),        m(1, 2));
    const cv::Matx33d to_mm(1000.0, 0.0, 0.0, 0.0, 1000.0, 0.0, 0.0, 0.0, 1.0);
    return to_mm * h;
}

// Ground area (x0, y0, x1, y1) mm a capture covers, sampled on a grid.
void groundBounds(const cv::Matx33d& H, int width, int height,
                  double& x0, double& y0, double& x1, double& y1) {
    constexpr int kSamples = 65;
    Bounds2d bounds;
    for (int iy = 0; iy < kSamples; ++iy) {
        const double v = (height - 1) * iy / double(kSamples - 1);
        for (int ix = 0; ix < kSamples; ++ix) {
            const double u = (width - 1) * ix / double(kSamples - 1);
            const cv::Vec3d p = H * cv::Vec3d(u, v, 1.0);
            if (p[2] >= -1e-9) {
                continue;
            }
            bounds.add(p[0] / p[2], p[1] / p[2]);
        }
    }
    if (bounds.empty()) {
        x0 = y0 = 0.0;
        x1 = y1 = 1.0;
        return;
    }
    x0 = bounds.minX;
    y0 = bounds.minY;
    x1 = bounds.maxX;
    y1 = bounds.maxY;
}

// Map pixels -> field mm (x right, y up, origin at the field centre).
cv::Point2d mapPxToFieldMm(const cv::Point2d& px, const cv::Point2d& originPx,
                           double mmPerPx) {
    return cv::Point2d((px.x - originPx.x) * mmPerPx,
                       (originPx.y - px.y) * mmPerPx);
}

// Mutually-best matches passing the ratio test; index arrays into the inputs.
void matchFeatures(const cv::Mat& queryDesc, const cv::Mat& trainDesc,
                   cv::BFMatcher& matcher, float ratio,
                   std::vector<int>& queryIdx, std::vector<int>& trainIdx) {
    queryIdx.clear();
    trainIdx.clear();
    if (queryDesc.rows < 2 || trainDesc.rows < 2) {
        return;
    }

    auto oneWay = [&](const cv::Mat& src, const cv::Mat& dst) {
        std::vector<std::vector<cv::DMatch>> knn;
        matcher.knnMatch(src, dst, knn, 2);
        std::vector<int> kept(src.rows, -1);
        for (const std::vector<cv::DMatch>& pair : knn) {
            if (pair.size() < 2) {
                continue;
            }
            if (pair[0].distance < ratio * pair[1].distance) {
                kept[pair[0].queryIdx] = pair[0].trainIdx;
            }
        }
        return kept;
    };

    const std::vector<int> forward = oneWay(queryDesc, trainDesc);
    const std::vector<int> backward = oneWay(trainDesc, queryDesc);
    for (int q = 0; q < static_cast<int>(forward.size()); ++q) {
        const int t = forward[q];
        if (t < 0 || t >= static_cast<int>(backward.size())) {
            continue;
        }
        if (backward[t] == q) {
            queryIdx.push_back(q);
            trainIdx.push_back(t);
        }
    }
}

// RANSAC fit train = R*query + t (scale fixed at 1).
bool solveRigid(const std::vector<cv::Point2d>& query,
                const std::vector<cv::Point2d>& train,
                cv::Mat& transform, cv::Mat& inlierMask) {
    const int minInliers = static_cast<int>(kMinInliers);
    if (static_cast<int>(query.size()) < minInliers ||
        query.size() != train.size()) {
        return false;
    }

    cv::Mat from(static_cast<int>(query.size()), 2, CV_32F);
    cv::Mat to(static_cast<int>(train.size()), 2, CV_32F);
    for (int i = 0; i < static_cast<int>(query.size()); ++i) {
        from.at<float>(i, 0) = static_cast<float>(query[i].x);
        from.at<float>(i, 1) = static_cast<float>(query[i].y);
        to.at<float>(i, 0) = static_cast<float>(train[i].x);
        to.at<float>(i, 1) = static_cast<float>(train[i].y);
    }

    transform = cv::estimateAffinePartial2D(
        from, to, inlierMask, cv::RANSAC, kRansacMm / kMmPerPx,
        kRansacMaxIters, kRansacConfidence, kRansacRefineIters);
    if (transform.empty() || inlierMask.empty()) {
        return false;
    }

    const uchar* mask = inlierMask.ptr<uchar>(0);
    int count = 0;
    for (int i = 0; i < inlierMask.rows; ++i) {
        count += mask[i] != 0;
    }
    if (count < minInliers) {
        return false;
    }

    // Scale is fixed at 1: a wrong scale could otherwise pass.
    const double scale = std::hypot(transform.at<double>(0, 0),
                                    transform.at<double>(1, 0));
    if (scale < 0.9 || scale > 1.1) {
        return false;
    }

    // Require inliers spread across the patch (not a tight, repeated-texture cluster).
    Bounds2d spread;
    for (int i = 0; i < inlierMask.rows; ++i) {
        if (!mask[i]) {
            continue;
        }
        spread.add(query[i].x, query[i].y);
    }
    if (std::hypot(spread.width(), spread.height()) < kMinInlierSpanMm / kMmPerPx) {
        return false;
    }
    return true;
}

// Robot field pose from the patch->map transform.
CameraPosition poseFromTransform(const cv::Mat& transform,
                                 const cv::Point2d& cameraPatchPx,
                                 const cv::Point2d& mapOriginPx,
                                 double mapMmPerPx) {
    const double mx = transform.at<double>(0, 0) * cameraPatchPx.x +
                      transform.at<double>(0, 1) * cameraPatchPx.y +
                      transform.at<double>(0, 2);
    const double my = transform.at<double>(1, 0) * cameraPatchPx.x +
                      transform.at<double>(1, 1) * cameraPatchPx.y +
                      transform.at<double>(1, 2);
    const cv::Point2d mm = mapPxToFieldMm(cv::Point2d(mx, my), mapOriginPx, mapMmPerPx);

    CameraPosition position;
    position.x = mm.x;
    position.y = mm.y;
    position.z = CAMERA_HEIGHT_MM;
    // Fitted angle is clockwise (y down); field yaw is anticlockwise.
    position.heading = normalizeAngle(
        90.0 - std::atan2(transform.at<double>(1, 0),
                          transform.at<double>(0, 0)) * DEG_PER_RAD);
    return position;
}

// Field-mm window the prior could be seeing; false when the patch has no ground.
bool cameraViewWindow(const cv::Mat& rectified, const GroundWarper& warper,
                      const CameraPosition& prior, double positionSlackMm,
                      double yawSlackDeg, cv::Rect2d& window) {
    cv::Mat content;
    cv::compare(rectified, 0, content, cv::CMP_NE);
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(content, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    std::vector<cv::Point> points;
    for (const std::vector<cv::Point>& contour : contours) {
        points.insert(points.end(), contour.begin(), contour.end());
    }
    if (points.empty()) {
        return false;
    }

    std::vector<cv::Point> hull;
    cv::convexHull(points, hull);

    std::vector<cv::Point2d> robot;
    robot.reserve(hull.size());
    for (const cv::Point& p : hull) {
        robot.push_back(warper.robotMm(cv::Point2d(p.x, p.y)));
    }

    std::vector<double> angles;
    if (yawSlackDeg <= 0.0) {
        angles.push_back(0.0);
    } else {
        for (int i = 0; i < 9; ++i) {
            angles.push_back(-yawSlackDeg + 2.0 * yawSlackDeg * i / 8.0);
        }
    }

    Bounds2d bounds;
    for (double a : angles) {
        const double r = (prior.heading + a) * RAD_PER_DEG;
        const double c = std::cos(r);
        const double s = std::sin(r);
        for (const cv::Point2d& p : robot) {
            bounds.add(prior.x + p.x * c - p.y * s,
                       prior.y + p.x * s + p.y * c);
        }
    }
    if (bounds.empty()) {
        return false;
    }

    const double pad = std::max(0.0, positionSlackMm);
    window = cv::Rect2d(bounds.minX - pad, bounds.minY - pad,
                        bounds.width() + 2.0 * pad, bounds.height() + 2.0 * pad);
    return true;
}

} // namespace

cv::Point2d GroundWarper::robotMm(const cv::Point2d& px) const {
    const double rawX = px.x * mm_per_px + x0;
    const double rawY = px.y * mm_per_px + y0;
    return cv::Point2d(-rawY, -rawX);
}

cv::Point2d GroundWarper::cameraPatchPx() const {
    return cv::Point2d(-x0 / mm_per_px, -y0 / mm_per_px);
}

FeaturesLocalizer::FeaturesLocalizer()
    : detector(cv::AKAZE::create(cv::AKAZE::DESCRIPTOR_MLDB, kAkazeDescriptorSize,
                                  kAkazeDescriptorChannels, kAkazeThreshold,
                                  /* nOctaves = */ 4, kAkazeOctaveLayers)),
      matcher(cv::makePtr<cv::BFMatcher>(cv::NORM_HAMMING, false)) {}

bool FeaturesLocalizer::loadCalibration(const std::string& cameraFilePath) {
    cv::FileStorage fs(cameraFilePath, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        LOG_ERROR("failed to open calibration file ", cameraFilePath);
        return false;
    }
    fs["camera_matrix"] >> camera_matrix;
    fs["dist_coeffs"] >> dist_coeffs;
    fs.release();

    if (camera_matrix.rows != 3 || camera_matrix.cols != 3) {
        LOG_ERROR("calibration file ", cameraFilePath,
                  " has no usable camera_matrix");
        camera_matrix.release();
        dist_coeffs.release();
        calibrated = false;
        return false;
    }
    camera_matrix.convertTo(camera_matrix, CV_64F);
    dist_coeffs.convertTo(dist_coeffs, CV_64F);
    calibrated = true;
    warper_size = cv::Size();
    LOG_INFO("loaded calibration from ", cameraFilePath);
    return true;
}

bool FeaturesLocalizer::loadMap(const std::string& mapFilePath) {
    cv::Mat gray = cv::imread(mapFilePath, cv::IMREAD_GRAYSCALE);
    if (gray.empty()) {
        LOG_ERROR("failed to read map ", mapFilePath);
        return false;
    }

    // Resample to kMmPerPx so the map and patch share a grid.
    const double nativeMmPerPx = FIELD_WIDTH_MM / gray.cols;
    if (std::fabs(nativeMmPerPx - kMmPerPx) > 1e-6) {
        const double factor = nativeMmPerPx / kMmPerPx;
        cv::resize(gray, gray,
                   cv::Size(std::max(1, static_cast<int>(std::lround(gray.cols * factor))),
                            std::max(1, static_cast<int>(std::lround(gray.rows * factor)))),
                   0.0, 0.0, cv::INTER_AREA);
    }

    map_mm_per_px = FIELD_WIDTH_MM / static_cast<double>(gray.cols);
    map_origin_px = cv::Point2d(gray.cols / 2.0 - 0.5, gray.rows / 2.0 - 0.5);

    // Same normalisation as the patches, so descriptors compare.
    const cv::Mat normalized = normalizeIllumination(gray);

    std::vector<cv::KeyPoint> keypoints;
    detector->detectAndCompute(normalized, cv::noArray(), keypoints, map_descriptors);
    map_points_px.clear();
    map_points_px.reserve(keypoints.size());
    for (const cv::KeyPoint& kp : keypoints) {
        map_points_px.push_back(kp.pt);
    }

    LOG_INFO("map ", mapFilePath, " ", gray.cols, "x", gray.rows,
             " (", map_mm_per_px, " mm/px), ", map_points_px.size(), " keypoints");
    return true;
}

bool FeaturesLocalizer::buildWarper(const cv::Size& size) {
    if (size.width <= 0 || size.height <= 0) {
        return false;
    }

    cv::Matx33d cameraMatrix;
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            cameraMatrix(r, c) = camera_matrix.at<double>(r, c);
        }
    }

    const cv::Matx33d H =
        captureHomography(cameraMatrix, CAMERA_PITCH_DEG, CAMERA_HEIGHT_MM);

    double x0, y0, x1, y1;
    groundBounds(H, size.width, size.height, x0, y0, x1, y1);
    const double pad = 0.02 * std::max(x1 - x0, y1 - y0);
    x0 -= pad;
    y0 -= pad;
    x1 += pad;
    y1 += pad;

    // Crop the footprint rectangle (mostly black) to kPatchCrop.
    const double cx = 0.5 * (x0 + x1);
    const double cy = 0.5 * (y0 + y1);
    const double halfW = 0.5 * kPatchCrop * (x1 - x0);
    const double halfH = 0.5 * kPatchCrop * (y1 - y0);
    x0 = cx - halfW;
    x1 = cx + halfW;
    y0 = cy - halfH;
    y1 = cy + halfH;

    const double scale = 1.0 / kMmPerPx;
    warper.mm_per_px = kMmPerPx;
    warper.x0 = x0;
    warper.y0 = y0;
    warper.out_size = cv::Size(
        std::max(1, static_cast<int>(std::lround((x1 - x0) * scale))),
        std::max(1, static_cast<int>(std::lround((y1 - y0) * scale))));

    const cv::Matx33d S(scale, 0.0, -x0 * scale,
                        0.0, scale, -y0 * scale,
                        0.0, 0.0, 1.0);
    warper.homography = cv::Mat(S * H).clone();
    warper_size = size;

    // Fold undistortion + ground warp into one capture->patch remap.
    cv::Mat undistortX, undistortY;
    cv::initUndistortRectifyMap(camera_matrix, dist_coeffs, cv::noArray(),
                                camera_matrix, size, CV_32FC1, undistortX, undistortY);

    cv::Mat homographyInv;
    cv::invert(warper.homography, homographyInv);
    const cv::Matx33d patchToUndistorted(homographyInv.ptr<double>());
    cv::Mat patchGridX(warper.out_size, CV_32F), patchGridY(warper.out_size, CV_32F);
    for (int r = 0; r < warper.out_size.height; ++r) {
        for (int c = 0; c < warper.out_size.width; ++c) {
            const cv::Vec3d q = patchToUndistorted * cv::Vec3d(c, r, 1.0);
            patchGridX.at<float>(r, c) = static_cast<float>(q[0] / q[2]);
            patchGridY.at<float>(r, c) = static_cast<float>(q[1] / q[2]);
        }
    }
    cv::remap(undistortX, capture_to_patch_x, patchGridX, patchGridY, cv::INTER_LINEAR);
    cv::remap(undistortY, capture_to_patch_y, patchGridX, patchGridY, cv::INTER_LINEAR);

    // Outside the undistorted frame there is no data: map far away so it stays black.
    cv::Mat patchValid = (patchGridX >= 0.0f) &
                         (patchGridX <= static_cast<float>(size.width - 1)) &
                         (patchGridY >= 0.0f) &
                         (patchGridY <= static_cast<float>(size.height - 1));
    capture_to_patch_x.setTo(-1e6f, ~patchValid);
    capture_to_patch_y.setTo(-1e6f, ~patchValid);

    LOG_INFO("warp ", warper.out_size.width, "x",
             warper.out_size.height, " at ", kMmPerPx, " mm/px");
    return true;
}

bool FeaturesLocalizer::locate(const cv::Mat& frame, CameraPosition& position,
                               bool hasStartingPosition) {
    if (!calibrated || frame.empty() || map_points_px.empty()) {
        return false;
    }
    if (frame.channels() != 1) {
        LOG_ERROR("FeaturesLocalizer::locate expects a grayscale frame, got ",
                  frame.channels(), " channels");
        return false;
    }
    if (warper_size != frame.size() && !buildWarper(frame.size())) {
        return false;
    }

    cv::Mat rectified;
    cv::remap(frame, rectified, capture_to_patch_x, capture_to_patch_y,
              cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));

    // Detect on the normalised patch; cameraViewWindow uses the raw one.
    const cv::Mat normalized = normalizeIllumination(rectified);

    std::vector<cv::KeyPoint> patchKeypoints;
    cv::Mat patchDescriptors;
    detector->detectAndCompute(normalized, cv::noArray(), patchKeypoints,
                                patchDescriptors);
    if (patchKeypoints.empty() || patchDescriptors.empty()) {
        return false;
    }

    std::vector<cv::Point2d> patchPoints;
    patchPoints.reserve(patchKeypoints.size());
    for (const cv::KeyPoint& kp : patchKeypoints) {
        patchPoints.push_back(kp.pt);
    }

    // Restrict to the prior's window, else the whole map.
    std::vector<int> candidates;
    candidates.reserve(map_points_px.size());
    cv::Rect2d window;
    if (hasStartingPosition && cameraViewWindow(rectified, warper, prior, 0.0,
                                                kPriorYawSlackDeg, window)) {
        for (int i = 0; i < static_cast<int>(map_points_px.size()); ++i) {
            const cv::Point2d mm = mapPxToFieldMm(map_points_px[i], map_origin_px,
                                                  map_mm_per_px);
            if (mm.x >= window.x && mm.x <= window.x + window.width &&
                mm.y >= window.y && mm.y <= window.y + window.height) {
                candidates.push_back(i);
            }
        }
    } else {
        for (int i = 0; i < static_cast<int>(map_points_px.size()); ++i) {
            candidates.push_back(i);
        }
    }
    if (static_cast<int>(candidates.size()) < 2) {
        return false;
    }

    cv::Mat candidateDescriptors(candidates.size(), map_descriptors.cols,
                                 map_descriptors.type());
    std::vector<cv::Point2d> candidatePoints;
    candidatePoints.reserve(candidates.size());
    for (int k = 0; k < static_cast<int>(candidates.size()); ++k) {
        map_descriptors.row(candidates[k]).copyTo(candidateDescriptors.row(k));
        candidatePoints.push_back(map_points_px[candidates[k]]);
    }

    std::vector<int> queryIdx, trainIdx;
    matchFeatures(patchDescriptors, candidateDescriptors, *matcher, kRatioTest,
                  queryIdx, trainIdx);

    std::vector<cv::Point2d> query, train;
    query.reserve(queryIdx.size());
    train.reserve(trainIdx.size());
    for (size_t i = 0; i < queryIdx.size(); ++i) {
        query.push_back(patchPoints[queryIdx[i]]);
        train.push_back(candidatePoints[trainIdx[i]]);
    }

    cv::Mat transform, inlierMask;
    if (!solveRigid(query, train, transform, inlierMask)) {
        return false;
    }

    position = poseFromTransform(transform, warper.cameraPatchPx(),
                                 map_origin_px, map_mm_per_px);

    // Reject a turn the prior rules out.
    if (hasStartingPosition &&
        std::fabs(normalizeAngle(position.heading - prior.heading)) >
            kPriorHeadingToleranceDeg) {
        return false;
    }
    /*
    LOG_INFO("fix (", position.x, ", ", position.y,
             ") mm, heading ", position.heading, " deg, ", query.size(),
             " matches, ", cv::countNonZero(inlierMask), " inliers");
    */
    return true;
}

} // namespace vision
