// Loads the saved stereo calibration and triangulates the LED's XYZ position, in the console
// coordinate frame, from its pixel coordinates in the two cameras. Reports an out-of-volume
// state instead of clamping.
//
// For: Base (Raspberry Pi 5)

#ifndef STEREO_H
#define STEREO_H

#include <string>
#include <opencv2/core.hpp>

enum class StereoStatus {
    Ok,
    NotCalibrated,     // load() has not succeeded
    Mismatch,          // the two points cannot be the same spot (reflection, wrong blob)
    OutOfVolume,       // a consistent point, but outside the working depth range
};

struct StereoResult {
    StereoStatus status = StereoStatus::NotCalibrated;
    cv::Point3d xyz;          // meters, left-camera frame: x right, y down, z away from the lens
    double errorPx = 0.0;     // how far the 3D point lands from the two input pixels
};

// Working limits. Placeholders: set them from the real console dimensions.
struct StereoLimits {
    double minZ = 0.05;       // meters
    double maxZ = 1.00;
    double maxErrorPx = 2.0;
};

// TODO: the output is in the left camera's frame. Add the transform to the console frame once
// that frame is defined.
class Stereo {
public:
    // Reads the file written by syndex_calibrate. Returns false if missing or incomplete.
    bool load(const std::string& path);

    StereoResult triangulate(const cv::Point2d& left, const cv::Point2d& right,
                             const StereoLimits& limits = StereoLimits()) const;

private:
    cv::Mat k1_, d1_, k2_, d2_, r_, t_;
    bool loaded_ = false;
};

#endif
