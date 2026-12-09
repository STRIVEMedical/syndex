// The image data that flows from capture into LED detection, and the interface anything that
// supplies it must implement. The real cameras (camera.h) are one FrameSource; a replay of saved
// images can be another, so led_detect and stereo can be developed and tested without the Pi
// hardware.
//
// For: Base (Raspberry Pi 5)

#ifndef FRAME_SOURCE_H
#define FRAME_SOURCE_H

#include <cstdint>
#include <opencv2/core.hpp>         // cv::Mat (needs libopencv-dev; linked in CMakeLists.txt)

// One stereo capture: a frame from each camera plus when each was taken.
// This is what led_detect consumes; keep it stable.
struct FramePair {
    cv::Mat left;                    // 8-bit grayscale (CV_8UC1), camera 0
    cv::Mat right;                   // 8-bit grayscale (CV_8UC1), camera 1
    int64_t timestampLeftNs = 0;     // sensor timestamp from libcamera, nanoseconds
    int64_t timestampRightNs = 0;
    uint64_t frameId = 0;            // increments per pair; gaps mean dropped frames
};

// Anything that can produce FramePairs.
class FrameSource {
public:
    virtual ~FrameSource() = default;

    // Blocks until the next pair is available or timeoutMs elapses. Fills 'out' with its own
    // copies of the pixels. Returns false on timeout, disconnect or end of data.
    virtual bool grab(FramePair& out, int timeoutMs) = 0;
};

#endif
