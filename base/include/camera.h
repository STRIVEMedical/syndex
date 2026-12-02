// Captures synchronized frames from both OV9281 global-shutter cameras through libcamera, with
// locked exposure/gain and a short exposure so the IR LED is a small, sharp blob. Reports
// camera disconnects, frame timeouts and dropped frames to faults.
//
// For: Base (Raspberry Pi 5)

#ifndef CAMERA_H
#define CAMERA_H

#include <cstdint>
#include <memory>

#include "frame_source.h"            // FramePair and the FrameSource interface

// Settings applied to both cameras in open(). Fixed (no auto-exposure) so a pixel value means
// the same thing from frame to frame.
struct CameraSettings {
    int width = 1280;                // OV9281 full resolution
    int height = 800;
    int exposureUs = 100;            // short, so the IR LED is a small sharp blob (tune on hardware)
    float gain = 1.0f;               // analogue gain (tune on hardware)
    int frameRate = 100;             // frames per second requested from each camera

    // true: grab() skips any queued backlog and returns the newest matching pair, so latency
    // stays low when the consumer is slower than the camera. false: grab() returns every pair
    // in order (use for recording or offline analysis).
    bool latestOnly = true;
};

// Health counters the faults module can poll. Each counter has one meaning, so they can be
// compared against thresholds independently.
struct CameraStats {
    uint64_t pairsDelivered = 0;     // pairs returned by grab()
    uint64_t framesLost = 0;         // per-camera gaps in libcamera's sequence counter
    uint64_t framesDiscarded = 0;    // frames thrown away: queue overflow, latestOnly skipping,
                                     // or no partner from the other camera
    uint64_t captureErrors = 0;      // libcamera delivered a frame with a non-success status
    uint64_t timeouts = 0;           // grab() calls that returned false for timeout
    bool disconnected = false;       // a camera was unplugged; close() and open() to recover
};

class Camera : public FrameSource {
public:
    Camera();
    ~Camera() override;              // closes the cameras if still open

    // The cameras are hardware handles, so a Camera cannot be copied.
    Camera(const Camera&) = delete;
    Camera& operator=(const Camera&) = delete;

    // Finds both cameras, applies the settings and starts streaming.
    // Returns false if either camera is missing, busy, or fails to start, or if the settings
    // are invalid.
    bool open(const CameraSettings& settings = CameraSettings());

    // Blocks until a new pair arrives or timeoutMs elapses. Fills 'out' with its own copies of
    // the pixels (safe to keep after the next grab). Returns false on timeout or disconnect;
    // stats().disconnected tells the two apart.
    // Call grab() from one thread at a time.
    bool grab(FramePair& out, int timeoutMs) override;

    // Stops streaming and releases the cameras. Safe to call twice.
    // Do not call while another thread is inside grab().
    void close();

    bool isOpen() const;
    CameraStats stats() const;

private:
    // All libcamera state (CameraManager, camera handles, buffers, request queue) lives in
    // Impl, defined in camera.cpp. That keeps libcamera headers out of this file, so the other
    // modules that include camera.h don't depend on libcamera.
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

#endif