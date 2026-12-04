#pragma once

#include <csetjmp>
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

    // A 3-channel (BGR) picture of width x height pixels. Returns false if the file cannot be started.
    bool open(const std::string& fileName, int width, int height, int quality);
    // The next rows of the picture: CV_8UC3, width columns. Does nothing once writing has failed.
    void write(const cv::Mat& rows);
    // Completes the file. Returns false if it could not be written in full.
    bool finish();
    // True while the file is open and nothing has gone wrong.
    bool isOpen() const {
        return mStarted;
    }

  private:
    // libjpeg's standard handler ends the program on a fatal error (for example when the disk is full).
    // This one jumps back to the method that called libjpeg instead, which cleans up and reports it.
    struct ErrorManager {
        jpeg_error_mgr pub;
        std::jmp_buf jump;
    };
    static void errorExit(j_common_ptr info);
    void fail();
    void close();

    std::string mFileName;
    std::FILE* mFile = nullptr;
    jpeg_compress_struct mInfo{};
    ErrorManager mError{};
    bool mCreated = false;
    bool mStarted = false;
    int mRowsWritten = 0;
    std::vector<unsigned char> mRow;
};
