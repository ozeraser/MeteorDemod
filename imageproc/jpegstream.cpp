#include "jpegstream.h"

#include <algorithm>
#include <iostream>

JpegStreamWriter::~JpegStreamWriter() {
    close();
}

bool JpegStreamWriter::open(const std::string& fileName, int width, int height, int quality) {
    close();
    mFile = std::fopen(fileName.c_str(), "wb");
    if(!mFile) {
        std::cout << "Saving image " << fileName << " failed: cannot open the file" << std::endl;
        return false;
    }
    // libjpeg's standard error handler prints the message and ends the program on a fatal error.
    mInfo.err = jpeg_std_error(&mError);
    jpeg_create_compress(&mInfo);
    jpeg_stdio_dest(&mInfo, mFile);

    // As OpenCV's JpegEncoder::write (OpenCV 4.6) does with only a quality given.
    mInfo.image_width = width;
    mInfo.image_height = height;
    mInfo.input_components = 3;
    mInfo.in_color_space = JCS_RGB;
    jpeg_set_defaults(&mInfo);
    mInfo.restart_interval = 0;
    jpeg_set_quality(&mInfo, std::min(std::max(quality, 0), 100), TRUE);
    jpeg_start_compress(&mInfo, TRUE);

    mStarted = true;
    mRowsWritten = 0;
    mRow.resize(static_cast<std::size_t>(width) * 3);
    return true;
}

void JpegStreamWriter::write(const cv::Mat& rows) {
    if(!mStarted) {
        return;
    }
    CV_Assert(rows.type() == CV_8UC3 && rows.cols == static_cast<int>(mInfo.image_width));
    for(int y = 0; y < rows.rows; y++) {
        const unsigned char* bgr = rows.ptr<unsigned char>(y);
        for(int x = 0; x < rows.cols; x++) {
            mRow[x * 3 + 0] = bgr[x * 3 + 2];
            mRow[x * 3 + 1] = bgr[x * 3 + 1];
            mRow[x * 3 + 2] = bgr[x * 3 + 0];
        }
        JSAMPROW row = mRow.data();
        jpeg_write_scanlines(&mInfo, &row, 1);
        mRowsWritten++;
    }
}

bool JpegStreamWriter::finish() {
    if(!mStarted) {
        return false;
    }
    const bool complete = mRowsWritten == static_cast<int>(mInfo.image_height);
    if(complete) {
        jpeg_finish_compress(&mInfo);
    }
    jpeg_destroy_compress(&mInfo);
    mStarted = false;
    const bool written = std::fflush(mFile) == 0 && !std::ferror(mFile);
    std::fclose(mFile);
    mFile = nullptr;
    return complete && written;
}

void JpegStreamWriter::close() {
    if(mStarted) {
        jpeg_destroy_compress(&mInfo);
        mStarted = false;
    }
    if(mFile) {
        std::fclose(mFile);
        mFile = nullptr;
    }
}
