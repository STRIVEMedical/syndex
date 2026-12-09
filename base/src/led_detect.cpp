// Finds the 850 nm IR LED blob in each camera image (threshold, contour, sub-pixel centroid)
// and rejects reflections and ambient-IR false detections. Reports when the LED is not visible
// in one or both cameras.
//
// For: Base (Raspberry Pi 5)

#include "led_detect.h"

#include <algorithm>
#include <cstdint>
#include <opencv2/imgproc.hpp>

std::vector<LedBlob> findLeds(const cv::Mat& gray, const LedDetectSettings& settings) {
    std::vector<LedBlob> blobs;
    if (gray.empty() || gray.type() != CV_8UC1) {
        return blobs;
    }

    // Step 1: threshold. Pixels brighter than the limit become 255, everything else 0.
    cv::Mat mask;
    cv::threshold(gray, mask, settings.threshold, 255, cv::THRESH_BINARY);

    // Step 2: group touching bright pixels into spots. Each spot gets its own number in
    // 'labels' (0 is the background), plus its bounding box and pixel count in 'stats'.
    cv::Mat labels, stats, centroids;
    const int count = cv::connectedComponentsWithStats(mask, labels, stats, centroids, 8, CV_32S);

    for (int label = 1; label < count; ++label) {
        const int left = stats.at<int>(label, cv::CC_STAT_LEFT);
        const int top = stats.at<int>(label, cv::CC_STAT_TOP);
        const int width = stats.at<int>(label, cv::CC_STAT_WIDTH);
        const int height = stats.at<int>(label, cv::CC_STAT_HEIGHT);
        const int area = stats.at<int>(label, cv::CC_STAT_AREA);

        // Step 3: reject spots that don't look like a small round LED.
        if (area < settings.minArea || area > settings.maxArea) {
            continue;
        }
        const float fill = static_cast<float>(area) / (width * height);
        const float aspect = static_cast<float>(std::max(width, height)) / std::min(width, height);
        if (fill < settings.minFill || aspect > settings.maxAspect) {
            continue;
        }

        // Step 4: brightness-weighted center. Brighter pixels pull the center toward
        // themselves, which gives a position finer than one pixel.
        double sumW = 0.0, sumX = 0.0, sumY = 0.0;
        int peak = 0;
        for (int row = top; row < top + height; ++row) {
            const uint8_t* pixels = gray.ptr<uint8_t>(row);
            const int* owners = labels.ptr<int>(row);
            for (int col = left; col < left + width; ++col) {
                if (owners[col] != label) {
                    continue;
                }
                const double w = pixels[col] - settings.threshold;   // always > 0 here
                sumW += w;
                sumX += w * col;
                sumY += w * row;
                peak = std::max(peak, static_cast<int>(pixels[col]));
            }
        }

        LedBlob blob;
        blob.x = static_cast<float>(sumX / sumW);
        blob.y = static_cast<float>(sumY / sumW);
        blob.area = area;
        blob.peak = peak;
        blob.score = static_cast<float>(sumW);
        blobs.push_back(blob);
    }

    // Strongest first, so blobs[0] is the best guess for the LED.
    std::sort(blobs.begin(), blobs.end(),
              [](const LedBlob& a, const LedBlob& b) { return a.score > b.score; });
    return blobs;
}
