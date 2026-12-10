// Hardware check for the Pi: opens the cameras, grabs one stereo pair, saves it as left.png and
// right.png, and runs the LED detector on both.
//
// Usage: syndex_capture_test [exposureUs] [gain]      e.g. syndex_capture_test 200 2.0
//
// For: Base (Raspberry Pi 5)

#include <cstdio>
#include <cstdlib>
#include <opencv2/imgcodecs.hpp>

#include "camera.h"
#include "led_detect.h"

static void report(const char* name, const cv::Mat& image) {
    if (image.empty()) {
        std::printf("%s: no image\n", name);
        return;
    }
    const std::string file = std::string(name) + ".png";
    if (!cv::imwrite(file, image)) {
        std::printf("%s: could not save %s\n", name, file.c_str());
    }

    double darkest = 0.0, brightest = 0.0;
    cv::minMaxLoc(image, &darkest, &brightest);
    const auto blobs = findLeds(image);
    std::printf("%s: %dx%d, brightest pixel %.0f, %zu LED candidate(s)\n",
                name, image.cols, image.rows, brightest, blobs.size());
    for (const LedBlob& b : blobs) {
        std::printf("    x=%.2f y=%.2f area=%d peak=%d\n", b.x, b.y, b.area, b.peak);
    }
}

int main(int argc, char** argv) {
    CameraSettings settings;
    if (argc > 1) {
        settings.exposureUs = std::atoi(argv[1]);
    }
    if (argc > 2) {
        settings.gain = static_cast<float>(std::atof(argv[2]));
    }
    std::printf("exposure %d us, gain %.1f\n", settings.exposureUs, settings.gain);

    Camera camera;
    if (!camera.open(settings)) {
        std::printf("FAILED to open the cameras\n");
        return 1;
    }

    // The first frames may arrive before exposure and gain take effect, so skip some.
    FramePair pair;
    for (int i = 0; i < 30; ++i) {
        if (!camera.grab(pair, 1000)) {
            const CameraStats s = camera.stats();
            std::printf("FAILED to grab (disconnected=%d, timeouts=%llu, discarded=%llu)\n",
                        s.disconnected, static_cast<unsigned long long>(s.timeouts),
                        static_cast<unsigned long long>(s.framesDiscarded));
            return 1;
        }
    }

    report("left", pair.left);
    report("right", pair.right);
    std::printf("left/right time difference: %.3f ms\n",
                (pair.timestampRightNs - pair.timestampLeftNs) / 1e6);
    return 0;
}
