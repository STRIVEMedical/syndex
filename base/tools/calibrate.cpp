// Standalone executable that calibrates each camera's intrinsics and the stereo pair with
// OpenCV and saves the results to base/calibration/ for stereo to load. Run it again whenever
// the cameras or enclosure are disturbed.
//
// Usage:
//   syndex_calibrate capture <folder> [exposureUs] [gain]      (Pi only)
//   syndex_calibrate solve <folder> <cols> <rows> <squareMm> [output.yml]
//
// <cols> and <rows> count the checkerboard's INNER corners (a board of 10x7 squares is 9 6).
//
// For: Base (Raspberry Pi 5)

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#ifdef SYNDEX_HAS_CAMERA
#include "camera.h"
#endif

static std::string imagePath(const std::string& folder, const char* side, int index) {
    char name[32];
    std::snprintf(name, sizeof(name), "/%s_%02d.png", side, index);
    return folder + name;
}

#ifdef SYNDEX_HAS_CAMERA
static int capture(const std::string& folder, int exposureUs, float gain) {
    // A checkerboard needs far more light than the LED does, hence the long exposure.
    CameraSettings settings;
    settings.exposureUs = exposureUs;
    settings.gain = gain;
    settings.frameRate = 30;

    Camera camera;
    if (!camera.open(settings)) {
        std::printf("FAILED to open the cameras\n");
        return 1;
    }

    std::printf("Hold the board still, press Enter to take a pair, or type q and Enter to stop.\n");
    int count = 0;
    std::string line;
    while (std::getline(std::cin, line) && line != "q") {
        FramePair pair;
        bool ok = true;
        for (int i = 0; i < 5 && ok; ++i) {     // skip older frames
            ok = camera.grab(pair, 1000);
        }
        if (!ok || pair.right.empty()) {
            std::printf("no stereo pair, try again\n");
            continue;
        }
        if (!cv::imwrite(imagePath(folder, "left", count), pair.left) ||
            !cv::imwrite(imagePath(folder, "right", count), pair.right)) {
            std::printf("could not save into %s (does the folder exist?)\n", folder.c_str());
            return 1;
        }
        std::printf("saved pair %d\n", count);
        ++count;
    }
    return 0;
}
#endif

static int solve(const std::string& folder, cv::Size board, double squareM,
                 const std::string& output) {
    std::vector<cv::Point3f> corners3d;
    for (int row = 0; row < board.height; ++row) {
        for (int col = 0; col < board.width; ++col) {
            corners3d.emplace_back(static_cast<float>(col * squareM),
                                   static_cast<float>(row * squareM), 0.0f);
        }
    }

    std::vector<std::vector<cv::Point3f>> objects;
    std::vector<std::vector<cv::Point2f>> leftPoints, rightPoints;
    cv::Size imageSize;

    // Pictures are numbered from 00 with no gaps, so stop at the first missing one.
    for (int i = 0; i < 100 && cv::haveImageReader(imagePath(folder, "left", i)); ++i) {
        const cv::Mat left = cv::imread(imagePath(folder, "left", i), cv::IMREAD_GRAYSCALE);
        const cv::Mat right = cv::imread(imagePath(folder, "right", i), cv::IMREAD_GRAYSCALE);
        if (left.empty() || right.empty()) {
            continue;
        }
        imageSize = left.size();

        std::vector<cv::Point2f> a, b;
        const bool foundLeft = cv::findChessboardCorners(left, board, a);
        const bool foundRight = cv::findChessboardCorners(right, board, b);
        if (!foundLeft || !foundRight) {
            std::printf("pair %d: board not found (left %d, right %d), skipped\n", i, foundLeft,
                        foundRight);
            continue;
        }
        const cv::TermCriteria stop(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 30, 0.001);
        cv::cornerSubPix(left, a, cv::Size(5, 5), cv::Size(-1, -1), stop);
        cv::cornerSubPix(right, b, cv::Size(5, 5), cv::Size(-1, -1), stop);

        objects.push_back(corners3d);
        leftPoints.push_back(a);
        rightPoints.push_back(b);
    }

    if (objects.size() < 8) {
        std::printf("FAILED: only %zu usable pairs, need at least 8 (20 is better)\n",
                    objects.size());
        return 1;
    }

    cv::Mat k1, d1, k2, d2, r, t, e, f;
    std::vector<cv::Mat> rvecs, tvecs;
    const double rmsLeft =
        cv::calibrateCamera(objects, leftPoints, imageSize, k1, d1, rvecs, tvecs);
    const double rmsRight =
        cv::calibrateCamera(objects, rightPoints, imageSize, k2, d2, rvecs, tvecs);
    const double rmsStereo = cv::stereoCalibrate(objects, leftPoints, rightPoints, k1, d1, k2, d2,
                                                 imageSize, r, t, e, f, cv::CALIB_FIX_INTRINSIC);

    cv::FileStorage file(output, cv::FileStorage::WRITE);
    if (!file.isOpened()) {
        std::printf("FAILED: cannot write %s\n", output.c_str());
        return 1;
    }
    file << "imageWidth" << imageSize.width << "imageHeight" << imageSize.height;
    file << "K1" << k1 << "D1" << d1 << "K2" << k2 << "D2" << d2 << "R" << r << "T" << t;
    file << "rmsStereo" << rmsStereo;

    const double baseline = cv::norm(t);
    const double focal = k1.at<double>(0, 0);
    std::printf("used %zu pairs\n", objects.size());
    std::printf("reprojection error (px): left %.3f, right %.3f, stereo %.3f (aim below 0.5)\n",
                rmsLeft, rmsRight, rmsStereo);
    std::printf("baseline: %.1f mm (the cameras are meant to be 40 mm apart)\n", baseline * 1000);
    std::printf("depth error per 0.1 px of LED error at 0.30 m: %.1f mm\n",
                0.30 * 0.30 / (focal * baseline) * 0.1 * 1000);
    if (t.at<double>(0) > 0) {
        std::printf("WARNING: left and right look swapped (or a camera is mounted rotated)\n");
    }
    std::printf("saved %s\n", output.c_str());
    return 0;
}

int main(int argc, char** argv) {
    const std::string mode = argc > 1 ? argv[1] : "";

    if (mode == "solve" && argc >= 6) {
        const cv::Size board(std::atoi(argv[3]), std::atoi(argv[4]));
        const double squareM = std::atof(argv[5]) / 1000.0;
        if (board.width > 2 && board.height > 2 && squareM > 0) {
            return solve(argv[2], board, squareM, argc > 6 ? argv[6] : "stereo.yml");
        }
    }

    if (mode == "capture" && argc >= 3) {
#ifdef SYNDEX_HAS_CAMERA
        return capture(argv[2], argc > 3 ? std::atoi(argv[3]) : 10000,
                       argc > 4 ? static_cast<float>(std::atof(argv[4])) : 2.0f);
#else
        std::printf("capture needs libcamera: run it on the Pi\n");
        return 1;
#endif
    }

    std::printf("usage:\n"
                "  syndex_calibrate capture <folder> [exposureUs] [gain]\n"
                "  syndex_calibrate solve <folder> <cols> <rows> <squareMm> [output.yml]\n");
    return 1;
}
