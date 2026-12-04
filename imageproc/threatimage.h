#ifndef THREATIMAGE_H
#define THREATIMAGE_H

#include <map>
#include <string>
#include <vector>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "canvas.h"

class ThreatImage {
  private:
    enum WatermarkPosition { TOP_LEFT, TOP_CENTER, TOP_RIGHT, BOTTOM_LEFT, BOTTOM_CENTER, BOTTOM_RIGHT };

  public:
    static void fillBlackLines(cv::Mat& image, int minimumHeight, int maximumHeight);
    static cv::Mat irToTemperature(const cv::Mat& irImage, const cv::Mat& ref);
    static cv::Mat irToRain(const cv::Mat& irImage, const cv::Mat& ref);
    static cv::Mat invertIR(const cv::Mat& image);
    static cv::Mat addRainOverlay(const cv::Mat& image, const cv::Mat& rain);
    static cv::Mat gamma(const cv::Mat& image, double gamma);
    static cv::Mat sharpen(const cv::Mat& image);
    static cv::Mat equalize(const cv::Mat& image);

    // Constrast 0.0-inf, brightnes -225 to 255
    static cv::Mat contrast(const cv::Mat& image, double contrast, double brightness);
    static void drawWatermark(cv::Mat image, const std::string& date, const std::string& satelliteName) {
        MatCanvas canvas(image);
        drawWatermark(canvas, date, satelliteName);
    }
    static void drawWatermark(Canvas& canvas, const std::string& date, const std::string& satelliteName);

    // Single-channel versions, for working one channel at a time. Each gives exactly the channel the
    // colour version gives for a picture made of these channels.
    //
    // fillBlackLines: gaps are found the way the colour version finds them in a picture whose channels
    // are `combination` (a gap is where any of them is 0), and `plane` is filled across those gaps.
    static void fillBlackLines(cv::Mat& plane, const std::vector<const cv::Mat*>& combination, int minimumHeight, int maximumHeight);
    static cv::Mat invertIRPlane(const cv::Mat& plane);
    // A 24-bit BMP from three channels, written row by row; the same file cv::imwrite makes.
    static bool writeBmp(const std::string& fileName, const cv::Mat& blue, const cv::Mat& green, const cv::Mat& red);
    static bool isNightPass(const cv::Mat& image, float treshold);

  private:
    static void fill(cv::Mat& image, int x, int start, int end);
    static cv::Vec3b blend(const cv::Vec3b& color, const cv::Vec3b& backColor, float amount);

    static void replaceAll(std::string& str, const std::string& from, const std::string& to);

  private:
    static std::map<std::string, WatermarkPosition> WatermarkPositionLookup;

    static constexpr int SCAN_WIDTH = 112;
    static void fillPlane(cv::Mat& plane, int x, int start, int end);
};

#endif // THREATIMAGE_H
