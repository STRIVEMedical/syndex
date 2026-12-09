// Checks findLeds() on synthetic images, so it runs on a laptop with no cameras.

#include "led_detect.h"

#include <cmath>
#include <cstdio>
#include <opencv2/imgproc.hpp>

static int failures = 0;

static void check(bool ok, const char* name) {
    std::printf("%s  %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) {
        ++failures;
    }
}

// A dark 1280x800 frame with a little noise, like a short exposure.
static cv::Mat darkFrame() {
    cv::Mat img(800, 1280, CV_8UC1);
    cv::randu(img, 5, 20);
    return img;
}

// Draws a soft round spot centered at (cx, cy), which may be between pixels.
static void drawSpot(cv::Mat& img, double cx, double cy, double sigma) {
    for (int y = 0; y < img.rows; ++y) {
        for (int x = 0; x < img.cols; ++x) {
            const double d2 = (x - cx) * (x - cx) + (y - cy) * (y - cy);
            const double v = 300.0 * std::exp(-d2 / (2 * sigma * sigma));
            if (v > img.at<uchar>(y, x)) {
                img.at<uchar>(y, x) = cv::saturate_cast<uchar>(v);
            }
        }
    }
}

static bool near(const LedBlob& b, double x, double y) {
    return std::abs(b.x - x) < 0.25 && std::abs(b.y - y) < 0.25;
}

int main() {
    {
        check(findLeds(darkFrame()).empty(), "dark frame: nothing found");
    }
    {
        cv::Mat img = darkFrame();
        drawSpot(img, 310.4, 240.7, 4.0);
        const auto blobs = findLeds(img);
        check(blobs.size() == 1 && near(blobs[0], 310.4, 240.7), "one LED: sub-pixel position");
    }
    {
        cv::Mat img = darkFrame();
        drawSpot(img, 640.0, 400.0, 4.0);
        cv::rectangle(img, cv::Rect(50, 50, 200, 100), cv::Scalar(255), cv::FILLED);  // window
        cv::rectangle(img, cv::Rect(900, 600, 60, 3), cv::Scalar(255), cv::FILLED);   // streak
        img.at<uchar>(10, 10) = 255;                                                  // hot pixel
        const auto blobs = findLeds(img);
        check(blobs.size() == 1 && near(blobs[0], 640.0, 400.0),
              "window, streak and hot pixel rejected");
    }
    {
        cv::Mat img = darkFrame();
        drawSpot(img, 300.0, 300.0, 5.0);
        drawSpot(img, 800.0, 500.0, 3.0);
        const auto blobs = findLeds(img);
        check(blobs.size() == 2 && near(blobs[0], 300.0, 300.0) && near(blobs[1], 800.0, 500.0),
              "two LEDs: both found, stronger first");
    }
    {
        check(findLeds(cv::Mat()).empty(), "empty image: nothing found");
    }

    std::printf("%d failure(s)\n", failures);
    return failures == 0 ? 0 : 1;
}
