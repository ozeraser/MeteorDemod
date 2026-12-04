#pragma once

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <string>
#include <vector>

// Something the map overlay and the watermark can be drawn on.
//
// MatCanvas draws straight onto a picture, as the program always did. DrawList records the drawing
// instead, so it can be replayed onto a picture a band of rows at a time: the overlay only depends on
// where things are in the projected picture, so it is worked out once per pass and then drawn onto
// every picture type, without any picture having to exist in full.
class Canvas {
  public:
    virtual ~Canvas() = default;

    // An open polyline, 8-connected (as cv::polylines with lineType LINE_8).
    virtual void polylines(const std::vector<cv::Point>& points, const cv::Scalar& color, int thickness) = 0;
    // As cv::circle with lineType LINE_8; thickness cv::FILLED fills it.
    virtual void circle(cv::Point center, int radius, const cv::Scalar& color, int thickness) = 0;
    virtual void putText(const std::string& text, cv::Point origin, int fontFace, double fontScale, const cv::Scalar& color, int thickness, int lineType) = 0;
    virtual void drawMarker(cv::Point position, const cv::Scalar& color, int markerType, int markerSize, int thickness) = 0;
    virtual cv::Size size() const = 0;
};

class MatCanvas : public Canvas {
  public:
    explicit MatCanvas(const cv::Mat& image)
        : mImage(image) {}

    void polylines(const std::vector<cv::Point>& points, const cv::Scalar& color, int thickness) override {
        cv::polylines(mImage, points, false, color, thickness);
    }
    void circle(cv::Point center, int radius, const cv::Scalar& color, int thickness) override {
        cv::circle(mImage, center, radius, color, thickness);
    }
    void putText(const std::string& text, cv::Point origin, int fontFace, double fontScale, const cv::Scalar& color, int thickness, int lineType) override {
        cv::putText(mImage, text, origin, fontFace, fontScale, color, thickness, lineType);
    }
    void drawMarker(cv::Point position, const cv::Scalar& color, int markerType, int markerSize, int thickness) override {
        cv::drawMarker(mImage, position, color, markerType, markerSize, thickness);
    }
    cv::Size size() const override {
        return mImage.size();
    }

  private:
    cv::Mat mImage; // shares the picture's pixels
};

class DrawList : public Canvas {
  public:
    // pictureSize: the size of the whole picture the drawing belongs to.
    explicit DrawList(cv::Size pictureSize)
        : mSize(pictureSize) {}

    void polylines(const std::vector<cv::Point>& points, const cv::Scalar& color, int thickness) override;
    void circle(cv::Point center, int radius, const cv::Scalar& color, int thickness) override;
    void putText(const std::string& text, cv::Point origin, int fontFace, double fontScale, const cv::Scalar& color, int thickness, int lineType) override;
    void drawMarker(cv::Point position, const cv::Scalar& color, int markerType, int markerSize, int thickness) override;
    cv::Size size() const override {
        return mSize;
    }

    // Sorts the recorded drawing into bands of bandRows rows. Call once, before drawOnto().
    void prepare(int bandRows);

    // Draws everything that touches rows [firstRow, firstRow + band.rows) of the picture onto band,
    // which holds those rows. The result is exactly what drawing on the whole picture would give.
    void drawOnto(cv::Mat& band, int firstRow) const;

    std::size_t count() const {
        return mOps.size();
    }

  private:
    enum class Kind { Line, Circle, Text, Marker };
    struct Op {
        Kind kind;
        cv::Point p1, p2; // line ends; circle centre, text origin and marker position in p1
        cv::Scalar color;
        int thickness;
        int radius = 0;     // circle
        int lineType = cv::LINE_8;
        int fontFace = 0;   // text
        double fontScale = 0;
        std::string text;
        int markerType = 0; // marker
        int markerSize = 0;
        cv::Rect box; // every pixel the operation can touch, with room to spare
    };

    void add(Op op);
    void draw(const Op& op, cv::Mat& image, cv::Point offset) const;

    cv::Size mSize;
    std::vector<Op> mOps;
    int mBandRows = 0;
    std::vector<std::vector<std::size_t>> mBands; // per band, the operations touching it, in drawing order
};
