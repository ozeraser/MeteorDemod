#pragma once

#include <cstdio>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

#include <jpeglib.h>

// Writes a JPEG file a few rows at a time, so the whole picture never has to be in memory.
// Uses the same libjpeg settings as cv::imwrite with only IMWRITE_JPEG_QUALITY given, so for the same
// pixels the file comes out the same.
class JpegStreamWriter {
  public:
    JpegStreamWriter() = default;
    JpegStreamWriter(const JpegStreamWriter&) = delete;
    JpegStreamWriter& operator=(const JpegStreamWriter&) = delete;
    ~JpegStreamWriter();

    // A 3-channel (BGR) picture of width x height pixels.
    bool open(const std::string& fileName, int width, int height, int quality);
    // The next rows of the picture: CV_8UC3, width columns.
    void write(const cv::Mat& rows);
    // Completes the file. Returns false if it could not be written in full.
    bool finish();

  private:
    void close();

    std::FILE* mFile = nullptr;
    jpeg_compress_struct mInfo{};
    jpeg_error_mgr mError{};
    bool mStarted = false;
    int mRowsWritten = 0;
    std::vector<unsigned char> mRow;
};
