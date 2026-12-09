// Finds the 850 nm IR LED blob in each camera image (threshold, contour, sub-pixel centroid)
// and rejects reflections and ambient-IR false detections. Reports when the LED is not visible
// in one or both cameras.
//
// For: Base (Raspberry Pi 5)

#ifndef LED_DETECT_H
#define LED_DETECT_H

#include <vector>
#include <opencv2/core.hpp>

// One bright spot that passed the filters.
struct LedBlob {
    float x = 0.0f;                  // center in pixels, with fractions (sub-pixel)
    float y = 0.0f;
    int area = 0;                    // number of pixels in the spot
    int peak = 0;                    // brightest pixel value, 0-255
    float score = 0.0f;              // total brightness above the threshold; higher is stronger
};

// Filter limits. These are starting guesses: tune them on real images.
struct LedDetectSettings {
    int threshold = 200;             // pixels must be brighter than this
    int minArea = 4;                 // smaller spots are treated as noise
    int maxArea = 600;               // bigger spots are windows, lamps or large reflections
    float minFill = 0.5f;            // spot pixels / bounding box area (a disc is about 0.79)
    float maxAspect = 2.0f;          // long side / short side of the box (rejects streaks)
};

// Finds the LED-like spots in one 8-bit grayscale image, strongest first.
// An empty result means no LED is visible in that image. Run it on FramePair::left and
// FramePair::right separately.
std::vector<LedBlob> findLeds(const cv::Mat& gray,
                              const LedDetectSettings& settings = LedDetectSettings());

#endif
