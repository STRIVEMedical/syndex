// Checks Stereo with a made-up calibration, so it runs on a laptop with no cameras.

#include "stereo.h"

#include <cstdio>
#include <vector>
#include <opencv2/calib3d.hpp>

static int failures = 0;

static void check(bool ok, const char* name) {
    std::printf("%s  %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) {
        ++failures;
    }
}

int main() {
    const cv::Mat k = (cv::Mat_<double>(3, 3) << 900, 0, 640, 0, 900, 400, 0, 0, 1);
    const cv::Mat d = (cv::Mat_<double>(1, 5) << -0.1, 0.02, 0, 0, 0);
    const cv::Mat r = cv::Mat::eye(3, 3, CV_64F);
    const cv::Mat t = (cv::Mat_<double>(3, 1) << -0.04, 0, 0);   // right camera 4 cm to the right

    const char* path = "stereo_test_calibration.yml";
    {
        cv::FileStorage file(path, cv::FileStorage::WRITE);
        file << "K1" << k << "D1" << d << "K2" << k << "D2" << d << "R" << r << "T" << t;
    }

    Stereo stereo;
    check(stereo.triangulate({1, 1}, {1, 1}).status == StereoStatus::NotCalibrated,
          "before load: not calibrated");
    check(!stereo.load("does_not_exist.yml"), "missing file: load fails");
    check(stereo.load(path), "calibration loads");

    // Projects a known 3D point into both cameras.
    auto pixels = [&](const cv::Point3d& p, cv::Point2d& left, cv::Point2d& right) {
        std::vector<cv::Point2d> a, b;
        const std::vector<cv::Point3d> in{p};
        cv::projectPoints(in, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0), k, d, a);
        cv::projectPoints(in, cv::Vec3d(0, 0, 0), t, k, d, b);
        left = a[0];
        right = b[0];
    };

    cv::Point2d left, right;
    const cv::Point3d truth(0.05, -0.03, 0.30);
    pixels(truth, left, right);
    StereoResult res = stereo.triangulate(left, right);
    check(res.status == StereoStatus::Ok && cv::norm(res.xyz - truth) < 1e-4,
          "known point recovered");

    res = stereo.triangulate(left, {right.x, right.y + 20});
    check(res.status == StereoStatus::Mismatch, "unrelated blobs rejected");

    pixels({0.0, 0.0, 3.0}, left, right);
    res = stereo.triangulate(left, right);
    check(res.status == StereoStatus::OutOfVolume, "far point reported out of volume");

    std::remove(path);
    std::printf("%d failure(s)\n", failures);
    return failures == 0 ? 0 : 1;
}
