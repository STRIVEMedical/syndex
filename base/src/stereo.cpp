// Loads the saved stereo calibration and triangulates the LED's XYZ position, in the console
// coordinate frame, from its pixel coordinates in the two cameras. Reports an out-of-volume
// state instead of clamping.
//
// For: Base (Raspberry Pi 5)

#include "stereo.h"

#include <algorithm>
#include <cmath>
#include <vector>
#include <opencv2/calib3d.hpp>

bool Stereo::load(const std::string& path) {
    loaded_ = false;
    cv::FileStorage file;
    try {
        if (!file.open(path, cv::FileStorage::READ)) {
            return false;
        }
        file["K1"] >> k1_;    // left camera: focal length and image center
        file["D1"] >> d1_;    // left lens distortion
        file["K2"] >> k2_;
        file["D2"] >> d2_;
        file["R"] >> r_;      // rotation and translation from the left to the right camera
        file["T"] >> t_;
    } catch (const cv::Exception&) {
        return false;
    }
    loaded_ = !k1_.empty() && !d1_.empty() && !k2_.empty() && !d2_.empty() &&
              !r_.empty() && !t_.empty();
    return loaded_;
}

StereoResult Stereo::triangulate(const cv::Point2d& left, const cv::Point2d& right,
                                 const StereoLimits& limits) const {
    StereoResult result;
    if (!loaded_) {
        return result;
    }

    // Step 1: remove lens distortion. The outputs are directions from each camera, no longer
    // pixels.
    std::vector<cv::Point2d> leftIn{left}, rightIn{right}, leftRay, rightRay;
    cv::undistortPoints(leftIn, leftRay, k1_, d1_);
    cv::undistortPoints(rightIn, rightRay, k2_, d2_);

    // Step 2: find where the two rays meet.
    const cv::Mat p1 = cv::Mat::eye(3, 4, CV_64F);
    cv::Mat p2(3, 4, CV_64F);
    r_.copyTo(p2(cv::Rect(0, 0, 3, 3)));
    t_.copyTo(p2(cv::Rect(3, 0, 1, 3)));

    cv::Mat homogeneous;
    cv::triangulatePoints(p1, p2, leftRay, rightRay, homogeneous);
    homogeneous.convertTo(homogeneous, CV_64F);

    const double w = homogeneous.at<double>(3, 0);
    if (std::abs(w) < 1e-12) {
        result.status = StereoStatus::OutOfVolume;   // parallel rays: infinitely far
        return result;
    }
    result.xyz = cv::Point3d(homogeneous.at<double>(0, 0) / w,
                             homogeneous.at<double>(1, 0) / w,
                             homogeneous.at<double>(2, 0) / w);

    // Step 3: project the 3D point back into both cameras. If it doesn't land near the input
    // pixels, the two blobs were not the same physical spot.
    const std::vector<cv::Point3d> point{result.xyz};
    std::vector<cv::Point2d> backLeft, backRight;
    cv::Mat rvec;
    cv::Rodrigues(r_, rvec);
    cv::projectPoints(point, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0), k1_, d1_, backLeft);
    cv::projectPoints(point, rvec, t_, k2_, d2_, backRight);
    result.errorPx = std::max(cv::norm(backLeft[0] - left), cv::norm(backRight[0] - right));

    if (result.errorPx > limits.maxErrorPx) {
        result.status = StereoStatus::Mismatch;
    } else if (result.xyz.z < limits.minZ || result.xyz.z > limits.maxZ) {
        result.status = StereoStatus::OutOfVolume;
    } else {
        result.status = StereoStatus::Ok;
    }
    return result;
}
