// Captures synchronized frames from both OV9281 global-shutter cameras through libcamera, with
// locked exposure/gain and a short exposure so the IR LED is a small, sharp blob. Reports
// camera disconnects, frame timeouts and dropped frames to faults.
//
// For: Base (Raspberry Pi 5)
//
// UNTESTED DRAFT: written without access to the Pi. Things marked VERIFY depend on the libcamera
// version and the OV9281 driver and must be checked on the hardware.

#include "camera.h"

#include <libcamera/libcamera.h>

#include <sys/mman.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <map>
#include <mutex>
#include <vector>

// No "using namespace libcamera": libcamera has its own class named Camera, which would make
// our Camera ambiguous. Every libcamera name is written as lc::Name instead.
namespace lc = libcamera;

// Bring-up switch: set to 1 to test a single camera first, then 2 for the stereo pair.
// With 1, FramePair::right stays empty.
static constexpr size_t kNumCameras = 2;

// Frames waiting for their partner. If the consumer is slow, the oldest are discarded.
static constexpr size_t kMaxQueuedFrames = 4;

namespace {

struct Frame {
    cv::Mat image;          // own copy of the pixels
    int64_t timestampNs;    // sensor timestamp
    uint64_t sequence;      // libcamera's per-camera frame counter
};

}  // namespace

// ---------------------------------------------------------------------------------------------
// Impl: all libcamera state.
// ---------------------------------------------------------------------------------------------
struct Camera::Impl {
    // One camera's worth of state.
    struct Slot {
        Impl* owner = nullptr;
        size_t index = 0;
        std::shared_ptr<lc::Camera> cam;
        bool acquired = false;         // only release() a camera we actually acquired
        std::unique_ptr<lc::CameraConfiguration> config;
        lc::Stream* stream = nullptr;
        std::unique_ptr<lc::FrameBufferAllocator> allocator;
        std::vector<std::unique_ptr<lc::Request>> requests;

        struct Mapping {
            uint8_t* base = nullptr;
            size_t length = 0;
        };
        std::map<const lc::FrameBuffer*, Mapping> mappings;

        int width = 0;
        int height = 0;
        unsigned int stride = 0;

        std::deque<Frame> queue;       // guarded by owner->mutex
        int64_t lastSequence = -1;     // guarded by owner->mutex
        bool started = false;

        // Runs on libcamera's thread each time a frame completes.
        void onRequestComplete(lc::Request* request) {
            if (request->status() == lc::Request::RequestCancelled) {
                return;
            }

            const lc::FrameBuffer* buffer = request->buffers().at(stream);
            const lc::FrameMetadata& meta = buffer->metadata();

            // VERIFY: in older libcamera, metadata().get() returns a pointer, not an optional.
            const auto ts = request->metadata().get(lc::controls::SensorTimestamp);
            const int64_t timestampNs = ts.value_or(0);

            Frame frame;
            frame.timestampNs = timestampNs;
            frame.sequence = meta.sequence;

            const bool success = (meta.status == lc::FrameMetadata::FrameSuccess);

            // Copy the Y (brightness) plane out of the camera's buffer. The buffer is handed
            // straight back to libcamera below, so the Mat must own its pixels (clone).
            // VERIFY: if reads from the mapping are slow or stale, wrap the copy in
            // DMA_BUF_IOCTL_SYNC (start/end read) on the buffer's fd.
            const auto it = mappings.find(buffer);
            if (success && it != mappings.end()) {
                const size_t offset = buffer->planes()[0].offset;
                cv::Mat view(height, width, CV_8UC1, it->second.base + offset, stride);
                frame.image = view.clone();
            }

            {
                std::lock_guard<std::mutex> lock(owner->mutex);

                if (!success) {
                    owner->stats.captureErrors++;
                }

                // Count only frames that never arrived at all. Frames that arrived with an
                // error are counted in captureErrors, so move lastSequence past them too.
                if (lastSequence >= 0 && frame.sequence > static_cast<uint64_t>(lastSequence) + 1) {
                    owner->stats.framesLost += frame.sequence - lastSequence - 1;
                }
                lastSequence = static_cast<int64_t>(frame.sequence);

                if (!frame.image.empty()) {
                    queue.push_back(std::move(frame));
                    while (queue.size() > kMaxQueuedFrames) {
                        queue.pop_front();
                        owner->stats.framesDiscarded++;
                    }
                }
            }
            owner->cv.notify_all();

            // Give the buffer back so the camera can fill it again.
            request->reuse(lc::Request::ReuseBuffers);
            applyControls(request);
            cam->queueRequest(request);
        }

        void onDisconnected() {
            {
                std::lock_guard<std::mutex> lock(owner->mutex);
                owner->disconnected = true;
            }
            owner->cv.notify_all();
        }

        // Locks exposure and gain. Controls are cleared by Request::reuse(), so this runs for
        // every request, every time.
        void applyControls(lc::Request* request) const {
            lc::ControlList& c = request->controls();
            c.set(lc::controls::AeEnable, false);
            c.set(lc::controls::ExposureTime, owner->settings.exposureUs);
            c.set(lc::controls::AnalogueGain, owner->settings.gain);
            const int64_t frameUs = 1000000 / owner->settings.frameRate;
            c.set(lc::controls::FrameDurationLimits,
                  lc::Span<const int64_t, 2>({frameUs, frameUs}));
        }
    };

    CameraSettings settings;
    CameraStats stats;                       // guarded by mutex
    std::unique_ptr<lc::CameraManager> manager;
    std::vector<std::unique_ptr<Slot>> slots;

    std::mutex mutex;
    std::condition_variable cv;
    bool open = false;
    bool disconnected = false;               // guarded by mutex
    uint64_t nextFrameId = 0;

    bool setUpSlot(Slot& slot, std::shared_ptr<lc::Camera> cam);
    void tearDown();
};

bool Camera::Impl::setUpSlot(Slot& slot, std::shared_ptr<lc::Camera> cam) {
    slot.cam = cam;

    if (cam->acquire()) {
        std::fprintf(stderr, "camera: could not acquire camera %zu (in use?)\n", slot.index);
        return false;
    }
    slot.acquired = true;

    // VERIFY: the OV9281 is monochrome. We ask the ISP for YUV420 and use only the Y plane as
    // the grayscale image. If the driver offers a direct 8-bit mono format (a raw stream), use
    // that instead: it skips the ISP and avoids wasted chroma planes.
    slot.config = cam->generateConfiguration({lc::StreamRole::VideoRecording});
    if (!slot.config || slot.config->empty()) {
        std::fprintf(stderr, "camera: no configuration for camera %zu\n", slot.index);
        return false;
    }

    lc::StreamConfiguration& sc = slot.config->at(0);
    sc.size.width = settings.width;
    sc.size.height = settings.height;
    sc.pixelFormat = lc::formats::YUV420;
    sc.bufferCount = 4;

    if (slot.config->validate() == lc::CameraConfiguration::Invalid) {
        std::fprintf(stderr, "camera: configuration invalid for camera %zu\n", slot.index);
        return false;
    }

    // validate() may have adjusted the format. The Y-plane copy only works for YUV420, so
    // refuse anything else instead of reading the wrong layout.
    if (sc.pixelFormat != lc::formats::YUV420) {
        std::fprintf(stderr, "camera: camera %zu gave pixel format %s, need YUV420\n",
                     slot.index, sc.pixelFormat.toString().c_str());
        return false;
    }

    if (cam->configure(slot.config.get())) {
        std::fprintf(stderr, "camera: configure failed for camera %zu\n", slot.index);
        return false;
    }

    // validate() may have adjusted the size/stride, so read them back.
    slot.stream = sc.stream();
    slot.width = static_cast<int>(sc.size.width);
    slot.height = static_cast<int>(sc.size.height);
    slot.stride = sc.stride;

    slot.allocator = std::make_unique<lc::FrameBufferAllocator>(cam);
    if (slot.allocator->allocate(slot.stream) < 0) {
        std::fprintf(stderr, "camera: buffer allocation failed for camera %zu\n", slot.index);
        return false;
    }

    // Map each buffer into memory once, so reading a frame is a copy and not an mmap.
    for (const std::unique_ptr<lc::FrameBuffer>& buf : slot.allocator->buffers(slot.stream)) {
        size_t length = 0;
        for (const lc::FrameBuffer::Plane& p : buf->planes()) {
            length = std::max(length, static_cast<size_t>(p.offset) + p.length);
        }
        void* mem = mmap(nullptr, length, PROT_READ, MAP_SHARED, buf->planes()[0].fd.get(), 0);
        if (mem == MAP_FAILED) {
            std::fprintf(stderr, "camera: mmap failed for camera %zu\n", slot.index);
            return false;
        }
        slot.mappings[buf.get()] = {static_cast<uint8_t*>(mem), length};

        std::unique_ptr<lc::Request> request = cam->createRequest();
        if (!request || request->addBuffer(slot.stream, buf.get()) < 0) {
            std::fprintf(stderr, "camera: request setup failed for camera %zu\n", slot.index);
            return false;
        }
        slot.applyControls(request.get());
        slot.requests.push_back(std::move(request));
    }

    cam->requestCompleted.connect(&slot, &Slot::onRequestComplete);
    cam->disconnected.connect(&slot, &Slot::onDisconnected);
    return true;
}

void Camera::Impl::tearDown() {
    for (std::unique_ptr<Slot>& slot : slots) {
        if (slot->cam) {
            if (slot->started) {
                slot->cam->stop();
                slot->started = false;
            }
            slot->cam->requestCompleted.disconnect(slot.get());
            slot->cam->disconnected.disconnect(slot.get());
        }
        for (auto& m : slot->mappings) {
            munmap(m.second.base, m.second.length);
        }
        slot->mappings.clear();
        slot->requests.clear();
        slot->allocator.reset();
        if (slot->cam) {
            if (slot->acquired) {
                slot->cam->release();
                slot->acquired = false;
            }
            slot->cam.reset();
        }
    }
    slots.clear();
    if (manager) {
        manager->stop();
        manager.reset();
    }
    open = false;
}

// ---------------------------------------------------------------------------------------------
// Camera
// ---------------------------------------------------------------------------------------------
Camera::Camera() : impl_(std::make_unique<Impl>()) {}

Camera::~Camera() {
    close();
}

bool Camera::open(const CameraSettings& settings) {
    if (impl_->open) {
        return true;
    }

    if (settings.width <= 0 || settings.height <= 0 || settings.frameRate <= 0 ||
        settings.exposureUs <= 0 || settings.gain <= 0.0f) {
        std::fprintf(stderr, "camera: invalid settings\n");
        return false;
    }

    impl_->settings = settings;
    impl_->nextFrameId = 0;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        impl_->stats = CameraStats();
        impl_->disconnected = false;
    }

    impl_->manager = std::make_unique<lc::CameraManager>();
    if (impl_->manager->start()) {
        std::fprintf(stderr, "camera: CameraManager failed to start\n");
        impl_->tearDown();
        return false;
    }

    const auto cameras = impl_->manager->cameras();
    if (cameras.size() < kNumCameras) {
        std::fprintf(stderr, "camera: found %zu camera(s), need %zu\n", cameras.size(), kNumCameras);
        impl_->tearDown();
        return false;
    }

    // VERIFY: index 0 is the left camera and index 1 the right one. libcamera orders cameras by
    // discovery, which may not match which port is physically on the left. Check on the Pi and
    // swap here if needed (and keep it consistent with calibration). If anything else with a
    // camera is attached, select by camera id() instead of by position.
    for (size_t i = 0; i < kNumCameras; ++i) {
        auto slot = std::make_unique<Impl::Slot>();
        slot->owner = impl_.get();
        slot->index = i;
        Impl::Slot* raw = slot.get();
        impl_->slots.push_back(std::move(slot));
        if (!impl_->setUpSlot(*raw, cameras[i])) {
            impl_->tearDown();
            return false;
        }
    }

    // Start both cameras back to back to keep their frames close in time.
    // VERIFY: without a hardware sync line they free-run, so grab() pairs frames by timestamp
    // and the two frames can differ by up to half a frame period (5 ms at 100 fps). Log
    // timestampLeftNs - timestampRightNs on the Pi to see the real spread.
    for (std::unique_ptr<Impl::Slot>& slot : impl_->slots) {
        if (slot->cam->start()) {
            std::fprintf(stderr, "camera: start failed for camera %zu\n", slot->index);
            impl_->tearDown();
            return false;
        }
        slot->started = true;
    }
    for (std::unique_ptr<Impl::Slot>& slot : impl_->slots) {
        for (std::unique_ptr<lc::Request>& request : slot->requests) {
            slot->cam->queueRequest(request.get());
        }
    }

    impl_->open = true;
    return true;
}

bool Camera::grab(FramePair& out, int timeoutMs) {
    if (!impl_->open) {
        return false;
    }

    // Two frames count as simultaneous if closer than half a frame period.
    const int64_t toleranceNs = 500000000LL / impl_->settings.frameRate;

    std::unique_lock<std::mutex> lock(impl_->mutex);
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);

    for (;;) {
        if (impl_->disconnected) {
            return false;
        }

        bool allReady = true;
        for (const auto& slot : impl_->slots) {
            if (slot->queue.empty()) {
                allReady = false;
            }
        }

        if (allReady) {
            // Low-latency mode: drop any backlog so we match the newest frames, not old ones.
            if (impl_->settings.latestOnly) {
                for (const auto& slot : impl_->slots) {
                    while (slot->queue.size() > 1) {
                        slot->queue.pop_front();
                        impl_->stats.framesDiscarded++;
                    }
                }
            }

            // Find the oldest and newest head frames.
            Impl::Slot* oldest = impl_->slots[0].get();
            int64_t newestTs = oldest->queue.front().timestampNs;
            for (const auto& slot : impl_->slots) {
                const int64_t ts = slot->queue.front().timestampNs;
                if (ts < oldest->queue.front().timestampNs) {
                    oldest = slot.get();
                }
                newestTs = std::max(newestTs, ts);
            }

            if (newestTs - oldest->queue.front().timestampNs <= toleranceNs) {
                // Matched: pop one frame from each camera.
                Frame left = std::move(impl_->slots[0]->queue.front());
                impl_->slots[0]->queue.pop_front();
                out.left = std::move(left.image);
                out.timestampLeftNs = left.timestampNs;

                if (impl_->slots.size() > 1) {
                    Frame right = std::move(impl_->slots[1]->queue.front());
                    impl_->slots[1]->queue.pop_front();
                    out.right = std::move(right.image);
                    out.timestampRightNs = right.timestampNs;
                } else {
                    out.right = cv::Mat();
                    out.timestampRightNs = 0;
                }

                out.frameId = impl_->nextFrameId++;
                impl_->stats.pairsDelivered++;
                return true;
            }

            // Not a match: the oldest frame has no partner, so discard it and look again.
            oldest->queue.pop_front();
            impl_->stats.framesDiscarded++;
            continue;
        }

        if (impl_->cv.wait_until(lock, deadline) == std::cv_status::timeout) {
            impl_->stats.timeouts++;
            return false;
        }
    }
}

void Camera::close() {
    if (impl_) {
        impl_->tearDown();
    }
}

bool Camera::isOpen() const {
    return impl_ && impl_->open;
}

CameraStats Camera::stats() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    CameraStats copy = impl_->stats;
    copy.disconnected = impl_->disconnected;
    return copy;
}