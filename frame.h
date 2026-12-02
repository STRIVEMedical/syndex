// Common interface for anything that produces stereo frame pairs, so led_detect can be
// developed and tested on a laptop (file or webcam source) without libcamera or the Pi.
//
// For: Base (Raspberry Pi 5) and laptop development

#ifndef FRAME_SOURCE_H
#define FRAME_SOURCE_H

#include <cstdint>
#include <opencv2/core.hpp>

// One stereo capture: a frame from each camera plus when each was taken.
// This is what led_detect consumes; keep it stable.
struct FramePair {
    cv::Mat left;                    // 8-bit grayscale (CV_8UC1), camera 0
    cv::Mat right;                   // 8-bit grayscale (CV_8UC1), camera 1
    int64_t timestampLeftNs = 0;     // sensor timestamp from libcamera, nanoseconds
    int64_t timestampRightNs = 0;
    uint64_t frameId = 0;            // counts delivered pairs, starting at 0. It has NO gaps even
                                     // when frames are lost; use CameraStats for loss counts.
};

class FrameSource {
public:
    virtual ~FrameSource() = default;

    // Blocks until a new pair is available or timeoutMs elapses.
    // Returns false on timeout, end of stream, or device failure.
    virtual bool grab(FramePair& out, int timeoutMs) = 0;
};

#endif