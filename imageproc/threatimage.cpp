#include "threatimage.h"

#include <cstdio>

#include <iostream>
#include <opencv2/imgcodecs.hpp>

#include "settings.h"
#include "version.h"

std::map<std::string, ThreatImage::WatermarkPosition> ThreatImage::WatermarkPositionLookup{
    {"top_left", WatermarkPosition::TOP_LEFT},
    {"top_center", WatermarkPosition::TOP_CENTER},
    {"top_right", WatermarkPosition::TOP_RIGHT},
    {"bottom_left", WatermarkPosition::BOTTOM_LEFT},
    {"bottom_center", WatermarkPosition::BOTTOM_CENTER},
    {"bottom_right", WatermarkPosition::BOTTOM_RIGHT},
};

void ThreatImage::fillBlackLines(cv::Mat& bitmap, int minimumHeight, int maximumHeight) {
    int start = 0;
    int end;
    bool found = false;

    for(int x = 0; x < bitmap.size().width; x += SCAN_WIDTH) {
        for(int y = 0; y < bitmap.size().height; y++) {
            const cv::Vec3b& pixel = bitmap.at<cv::Vec3b>(y, x + 4);

            if(!found && (pixel[0] == 0 || pixel[1] == 0 || pixel[2] == 0)) // Check 4th one, first column on image is black
            {
                found = true;
                start = y;
            }

            if(found && pixel[0] != 0 && pixel[1] != 0 && pixel[2] != 0) // Check 4th one, first column on image is black
            {
                found = false;
                end = y;
                if((end - start) >= minimumHeight && (end - start) <= maximumHeight) {
                    int blankHeight = end - start;
                    if(start - ((blankHeight / 2) + 1) > 0 && bitmap.size().height > (end + (blankHeight / 2 + 1))) {
                        fill(bitmap, x, start, end);
                    }
                }
            }
        }
    }
}

cv::Mat ThreatImage::irToTemperature(const cv::Mat& irImage, const cv::Mat& ref) {
    if(ref.cols != 256) {
        return cv::Mat();
    }

    cv::Mat thermalImage = cv::Mat::zeros(irImage.size(), irImage.type());

    for(int x = 0; x < irImage.cols; x++) {
        for(int y = 0; y < irImage.rows; y++) {
            uint8_t temp = irImage.at<cv::Vec3b>(y, x)[0];
            thermalImage.at<cv::Vec3b>(y, x) = ref.at<cv::Vec3b>(0, temp);
        }
    }
    return thermalImage;
}

cv::Mat ThreatImage::irToRain(const cv::Mat& irImage, const cv::Mat& ref) {
    if(ref.cols != 256) {
        return cv::Mat();
    }

    cv::Mat rainImage = cv::Mat::zeros(irImage.size(), irImage.type());

    for(int x = 0; x < irImage.cols; x++) {
        for(int y = 0; y < irImage.rows; y++) {
            uint8_t temp = irImage.at<cv::Vec3b>(y, x)[0];
            rainImage.at<cv::Vec3b>(y, x) = ref.at<cv::Vec3b>(0, temp);
        }
    }

    cv::Mat result = cv::Mat::zeros(irImage.size(), irImage.type());
    cv::Mat grayScale;
    cv::Mat alpha;

    cv::cvtColor(irImage, grayScale, cv::COLOR_BGR2GRAY);
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(grayScale, contours, cv::RETR_TREE, cv::CHAIN_APPROX_SIMPLE);
    for(std::size_t i = 0; i < contours.size(); i++) {
        cv::drawContours(grayScale, contours, i, cv::Scalar(255, 255, 255), -1);
    }

    // create alpha mask
    cv::threshold(grayScale, alpha, 0, 255, cv::THRESH_BINARY);

    // apply mask
    cv::bitwise_and(rainImage, rainImage, result, alpha);


    return result;
}

cv::Mat ThreatImage::invertIR(const cv::Mat& image) {
    cv::Mat result = cv::Mat::zeros(image.size(), image.type());
    cv::Mat grayScale;
    cv::Mat alpha;

    cv::cvtColor(image, grayScale, cv::COLOR_BGR2GRAY);
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(grayScale, contours, cv::RETR_TREE, cv::CHAIN_APPROX_SIMPLE);
    for(std::size_t i = 0; i < contours.size(); i++) {
        cv::drawContours(grayScale, contours, i, cv::Scalar(255, 255, 255), -1);
    }

    // create mask
    cv::threshold(grayScale, alpha, 0, 255, cv::THRESH_BINARY);

    // invert colors
    cv::bitwise_not(image, image);

    // apply mask
    cv::bitwise_and(image, image, result, alpha);

    return result;
}

cv::Mat ThreatImage::addRainOverlay(const cv::Mat& image, const cv::Mat& rain) {
    cv::Mat rainImage = cv::Mat::zeros(image.size(), image.type());
    cv::Mat grayScale;
    cv::Mat alpha;

    // create mask
    cv::cvtColor(rain, grayScale, cv::COLOR_BGR2GRAY);
    cv::threshold(grayScale, alpha, 0, 255, cv::THRESH_BINARY);

    // create masked image
    cv::bitwise_and(image, image, rainImage, cv::Scalar::all(1.0) - alpha);

    // add rain overlay
    cv::bitwise_and(rain, rain, rainImage, alpha);

    return rainImage;
}

cv::Mat ThreatImage::gamma(const cv::Mat& image, double gamma) {
    cv::Mat newImage = image.clone();
    cv::Mat lookUpTable(1, 256, CV_8U);
    uchar* p = lookUpTable.ptr();

    for(int i = 0; i < 256; ++i) {
        p[i] = cv::saturate_cast<uchar>(std::pow(i / 255.0, gamma) * 255.0);
    }

    LUT(image, lookUpTable, newImage);

    return newImage;
}

cv::Mat ThreatImage::sharpen(const cv::Mat& image) {
    cv::Mat result(image.size().height, image.size().width, image.type());
    cv::GaussianBlur(image, result, cv::Size(0, 0), 11);
    cv::addWeighted(image, 1.5, result, -0.5, 0, result);
    return result;
}

cv::Mat ThreatImage::equalize(const cv::Mat& image) {
    cv::Mat ycrcb;

    cv::cvtColor(image, ycrcb, cv::COLOR_BGR2YCrCb);

    std::vector<cv::Mat> channels;
    cv::split(ycrcb, channels);

    cv::equalizeHist(channels[0], channels[0]);

    cv::Mat result;
    cv::merge(channels, ycrcb);

    cv::cvtColor(ycrcb, result, cv::COLOR_YCrCb2BGR);

    return result;
}

cv::Mat ThreatImage::contrast(const cv::Mat& image, double contrast, double brightness) {
    cv::Mat result;
    image.convertTo(result, image.type(), contrast, brightness);
    return result;
}

void ThreatImage::drawWatermark(Canvas& canvas, const std::string& date, const std::string& satelliteName) {
    int x = 0;
    int y = 0;
    Settings& settings = Settings::getInstance();
    double fontScale = cv::getFontScaleFromHeight(cv::FONT_ITALIC, settings.getWaterMarkSize() * settings.getProjectionScale(), settings.getWaterMarkLineWidth());

    std::string watermarkText = settings.getWaterMarkText();
    const std::string versionStr = std::to_string(VERSION_MAJOR) + "." + std::to_string(VERSION_MINOR) + "." + std::to_string(VERSION_FIX);

    WatermarkPosition position = TOP_CENTER;
    auto itr = WatermarkPositionLookup.find(settings.getWaterMarkPlace());
    if(itr != WatermarkPositionLookup.end()) {
        position = itr->second;
    }

    replaceAll(watermarkText, "%date%", date);
    replaceAll(watermarkText, "%sat%", satelliteName);
    replaceAll(watermarkText, "%version%", versionStr);
    replaceAll(watermarkText, "\\n", "\n");

    size_t lineCount = std::count(watermarkText.begin(), watermarkText.end(), '\n') + 1;

    int n = 1;
    std::string line;
    std::istringstream istream(watermarkText);
    while(getline(istream, line, '\n')) {
        int baseLine;
        cv::Size textSize = cv::getTextSize(line, cv::FONT_ITALIC, fontScale, settings.getWaterMarkLineWidth(), &baseLine);
        int textHeight = baseLine + textSize.height;
        int margin = textSize.height;

        switch(position) {
            case TOP_LEFT:
                x = margin;
                y = n * (textHeight + baseLine);
                break;
            case TOP_CENTER:
                x = (canvas.size().width - textSize.width) / 2;
                y = n * (textHeight + baseLine);
                break;
            case TOP_RIGHT:
                x = canvas.size().width - textSize.width - margin;
                y = n * (textHeight + baseLine);
                break;
            case BOTTOM_LEFT:
                x = margin;
                y = canvas.size().height - (lineCount * (textHeight + baseLine)) + (n * (textHeight + baseLine)) - margin;
                break;
            case BOTTOM_CENTER:
                x = (canvas.size().width - textSize.width) / 2;
                y = canvas.size().height - (lineCount * (textHeight + baseLine)) + (n * (textHeight + baseLine)) - margin;
                break;
            case BOTTOM_RIGHT:
                x = canvas.size().width - textSize.width - textHeight - margin;
                y = canvas.size().height - (lineCount * (textHeight + baseLine)) + (n * (textHeight + baseLine)) - margin;
                break;
        }

        canvas.putText(line, cv::Point(x, y), cv::FONT_HERSHEY_COMPLEX, fontScale, cv::Scalar(0, 0, 0), settings.getWaterMarkLineWidth() + 1, cv::LINE_AA);
        canvas.putText(line, cv::Point(x, y), cv::FONT_HERSHEY_COMPLEX, fontScale, cv::Scalar(settings.getWaterMarkColor().B, settings.getWaterMarkColor().G, settings.getWaterMarkColor().R), settings.getWaterMarkLineWidth(), cv::LINE_AA);

        n++;
    }
}

bool ThreatImage::isNightPass(const cv::Mat& image, float treshold) {
    if(image.size().width > 0 && image.size().height > 0) {
        cv::Scalar result = cv::mean(image);

        if(result[0] < treshold && result[1] < treshold && result[2] < treshold) {
            std::cout << "Night pass mean calculation, CH1:" << result[0] << " CH2:" << result[1] << " CH3:" << result[2] << std::endl;
            return true;
        }
    }
    return false;
}

void ThreatImage::fill(cv::Mat& image, int x, int start, int end) {
    int blankHeight = end - start;

    for(int i = 0; i < SCAN_WIDTH; i++) {
        for(int y = start, z = 0; z < (blankHeight / 2) + 1; y++, z++) {
            const cv::Vec3b& color1 = image.at<cv::Vec3b>(start - z - 1, x + i);
            const cv::Vec3b& color2 = image.at<cv::Vec3b>(end + z + 1, x + i);

            float alpha = static_cast<float>(z) / blankHeight;
            image.at<cv::Vec3b>(y, x + i) = blend(color2, color1, alpha);
            image.at<cv::Vec3b>(end - z, x + i) = blend(color1, color2, alpha);
        }
    }
}

cv::Vec3b ThreatImage::blend(const cv::Vec3b& color, const cv::Vec3b& backColor, float amount) {
    uint8_t r = static_cast<uint8_t>((color[2] * amount) + backColor[2] * (1 - amount));
    uint8_t g = static_cast<uint8_t>((color[1] * amount) + backColor[1] * (1 - amount));
    uint8_t b = static_cast<uint8_t>((color[0] * amount) + backColor[0] * (1 - amount));
    return cv::Vec3b(b, g, r);
}

void ThreatImage::replaceAll(std::string& str, const std::string& from, const std::string& to) {
    size_t start_pos = 0;
    while((start_pos = str.find(from, start_pos)) != std::string::npos) {
        str.replace(start_pos, from.length(), to);
        start_pos += to.length();
    }
}

void ThreatImage::fillBlackLines(cv::Mat& plane, const std::vector<const cv::Mat*>& combination, int minimumHeight, int maximumHeight) {
    // The same steps as the colour version, reading the combination's channels instead of the picture's.
    int start = 0;
    int end;
    bool found = false;

    for(int x = 0; x < plane.size().width; x += SCAN_WIDTH) {
        for(int y = 0; y < plane.size().height; y++) {
            bool anyZero = false;
            for(const cv::Mat* channel : combination) {
                if(channel->at<uint8_t>(y, x + 4) == 0) {
                    anyZero = true;
                }
            }

            if(!found && anyZero) {
                found = true;
                start = y;
            }

            if(found && !anyZero) {
                found = false;
                end = y;
                if((end - start) >= minimumHeight && (end - start) <= maximumHeight) {
                    int blankHeight = end - start;
                    if(start - ((blankHeight / 2) + 1) > 0 && plane.size().height > (end + (blankHeight / 2 + 1))) {
                        fillPlane(plane, x, start, end);
                    }
                }
            }
        }
    }
}

void ThreatImage::fillPlane(cv::Mat& plane, int x, int start, int end) {
    int blankHeight = end - start;

    for(int i = 0; i < SCAN_WIDTH; i++) {
        for(int y = start, z = 0; z < (blankHeight / 2) + 1; y++, z++) {
            const uint8_t value1 = plane.at<uint8_t>(start - z - 1, x + i);
            const uint8_t value2 = plane.at<uint8_t>(end + z + 1, x + i);
            const cv::Vec3b color1(value1, value1, value1);
            const cv::Vec3b color2(value2, value2, value2);

            float alpha = static_cast<float>(z) / blankHeight;
            plane.at<uint8_t>(y, x + i) = blend(color2, color1, alpha)[0];
            plane.at<uint8_t>(end - z, x + i) = blend(color1, color2, alpha)[0];
        }
    }
}

cv::Mat ThreatImage::invertIRPlane(const cv::Mat& plane) {
    cv::Mat grayScale = plane.clone();
    cv::Mat alpha;
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(grayScale, contours, cv::RETR_TREE, cv::CHAIN_APPROX_SIMPLE);
    for(std::size_t i = 0; i < contours.size(); i++) {
        cv::drawContours(grayScale, contours, i, cv::Scalar(255, 255, 255), -1);
    }
    cv::threshold(grayScale, alpha, 0, 255, cv::THRESH_BINARY);
    grayScale.release();

    cv::Mat inverted;
    cv::bitwise_not(plane, inverted);
    cv::Mat result = cv::Mat::zeros(plane.size(), plane.type());
    cv::bitwise_and(inverted, inverted, result, alpha);
    return result;
}

bool ThreatImage::writeBmp(const std::string& fileName, const cv::Mat& blue, const cv::Mat& green, const cv::Mat& red) {
    for(const cv::Mat* channel : {&blue, &green, &red}) {
        if(channel->empty() || channel->type() != CV_8UC1 || channel->size() != blue.size()) {
            std::cout << "Saving image " << fileName << " failed: the channels do not match" << std::endl;
            return false;
        }
    }
    std::FILE* file = std::fopen(fileName.c_str(), "wb");
    if(!file) {
        return false;
    }
    const int width = blue.cols;
    const int height = blue.rows;
    const int fileStep = (width * 3 + 3) & -4;
    const uint32_t headerSize = 14 + 40;
    const uint32_t fileSize = static_cast<uint32_t>(fileStep) * height + headerSize;

    std::vector<uint8_t> header;
    auto word = [&](uint16_t value) {
        header.push_back(value & 0xff);
        header.push_back(value >> 8);
    };
    auto dword = [&](uint32_t value) {
        word(value & 0xffff);
        word(value >> 16);
    };
    header.push_back('B');
    header.push_back('M');
    dword(fileSize);
    dword(0);
    dword(headerSize);
    dword(40);
    dword(width);
    dword(height);
    word(1);
    word(24);
    for(int i = 0; i < 6; i++) {
        dword(0);
    }
    bool ok = std::fwrite(header.data(), 1, header.size(), file) == header.size();

    std::vector<uint8_t> row(fileStep, 0);
    for(int y = height - 1; y >= 0; y--) {
        const uint8_t* b = blue.ptr<uint8_t>(y);
        const uint8_t* g = green.ptr<uint8_t>(y);
        const uint8_t* r = red.ptr<uint8_t>(y);
        for(int x = 0; x < width; x++) {
            row[x * 3 + 0] = b[x];
            row[x * 3 + 1] = g[x];
            row[x * 3 + 2] = r[x];
        }
        if(ok && std::fwrite(row.data(), 1, row.size(), file) != row.size()) {
            ok = false;
        }
    }
    ok = std::fflush(file) == 0 && !std::ferror(file) && ok;
    ok = std::fclose(file) == 0 && ok;
    return ok;
}
