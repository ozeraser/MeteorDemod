#include "canvas.h"

#include <algorithm>

// A polyline is recorded as separate lines. For solid (not anti-aliased) colour this draws exactly the
// same pixels: cv::polylines draws each segment in turn with a round cap at its end (and at the start of
// the first), and a line's extra start cap falls on the end cap of the segment before it.
void DrawList::polylines(const std::vector<cv::Point>& points, const cv::Scalar& color, int thickness) {
    for(std::size_t i = 1; i < points.size(); i++) {
        Op op{Kind::Line, points[i - 1], points[i], color, thickness};
        const int margin = thickness + 2;
        op.box = cv::Rect(cv::Point(std::min(op.p1.x, op.p2.x) - margin, std::min(op.p1.y, op.p2.y) - margin),
                          cv::Point(std::max(op.p1.x, op.p2.x) + margin + 1, std::max(op.p1.y, op.p2.y) + margin + 1));
        add(std::move(op));
    }
}

void DrawList::circle(cv::Point center, int radius, const cv::Scalar& color, int thickness) {
    Op op{Kind::Circle, center, center, color, thickness};
    op.radius = radius;
    const int reach = radius + std::max(thickness, 1) + 2;
    op.box = cv::Rect(center.x - reach, center.y - reach, 2 * reach + 1, 2 * reach + 1);
    add(std::move(op));
}

void DrawList::putText(const std::string& text, cv::Point origin, int fontFace, double fontScale, const cv::Scalar& color, int thickness, int lineType) {
    Op op{Kind::Text, origin, origin, color, thickness};
    op.text = text;
    op.fontFace = fontFace;
    op.fontScale = fontScale;
    op.lineType = lineType;
    int baseLine = 0;
    const cv::Size textSize = cv::getTextSize(text, fontFace, fontScale, thickness, &baseLine);
    // Generous: italic letters lean out of the measured box, and anti-aliasing spreads a pixel further.
    const int margin = textSize.height + thickness + 4;
    op.box = cv::Rect(cv::Point(origin.x - margin, origin.y - textSize.height - margin), cv::Point(origin.x + textSize.width + margin, origin.y + baseLine + margin));
    add(std::move(op));
}

void DrawList::drawMarker(cv::Point position, const cv::Scalar& color, int markerType, int markerSize, int thickness) {
    Op op{Kind::Marker, position, position, color, thickness};
    op.markerType = markerType;
    op.markerSize = markerSize;
    const int reach = markerSize + thickness + 2;
    op.box = cv::Rect(position.x - reach, position.y - reach, 2 * reach + 1, 2 * reach + 1);
    add(std::move(op));
}

void DrawList::add(Op op) {
    // Anything entirely outside the picture draws nothing.
    if((op.box & cv::Rect(cv::Point(0, 0), mSize)).area() > 0) {
        mOps.push_back(std::move(op));
    }
}

void DrawList::prepare(int bandRows) {
    CV_Assert(bandRows > 0);
    mBandRows = bandRows;
    mBands.assign((mSize.height + bandRows - 1) / bandRows, {});
    for(std::size_t i = 0; i < mOps.size(); i++) {
        const cv::Rect& box = mOps[i].box;
        const int first = std::max(0, box.y) / bandRows;
        const int last = std::min(mSize.height - 1, box.y + box.height - 1) / bandRows;
        for(int band = first; band <= last && band < static_cast<int>(mBands.size()); band++) {
            mBands[band].push_back(i);
        }
    }
}

void DrawList::draw(const Op& op, cv::Mat& image, cv::Point offset) const {
    switch(op.kind) {
        case Kind::Line:
            cv::line(image, op.p1 - offset, op.p2 - offset, op.color, op.thickness);
            break;
        case Kind::Circle:
            cv::circle(image, op.p1 - offset, op.radius, op.color, op.thickness);
            break;
        case Kind::Text:
            cv::putText(image, op.text, op.p1 - offset, op.fontFace, op.fontScale, op.color, op.thickness, op.lineType);
            break;
        case Kind::Marker:
            cv::drawMarker(image, op.p1 - offset, op.color, op.markerType, op.markerSize, op.thickness);
            break;
    }
}

void DrawList::drawOnto(cv::Mat& band, int firstRow) const {
    CV_Assert(mBandRows > 0 && firstRow >= 0 && firstRow % mBandRows == 0 && firstRow / mBandRows < static_cast<int>(mBands.size()));
    CV_Assert(band.cols == mSize.width && band.rows <= mBandRows && firstRow + band.rows <= mSize.height);
    const cv::Rect picture(cv::Point(0, 0), mSize);
    const cv::Rect bandArea(0, firstRow, band.cols, band.rows);

    for(std::size_t index : mBands[firstRow / mBandRows]) {
        const Op& op = mOps[index];
        // Drawing must never be cut off anywhere the whole picture would not cut it off, or lines can
        // come out a pixel different. So the operation is drawn onto a patch that holds all of it (as far
        // as the picture reaches), and the rows of the patch that belong to this band are copied back.
        const cv::Rect patchArea = op.box & picture;
        const cv::Rect shared = patchArea & bandArea;
        if(shared.area() == 0) {
            continue;
        }
        if(patchArea.y >= bandArea.y && patchArea.y + patchArea.height <= bandArea.y + bandArea.height) {
            // It fits inside the band: draw straight onto it. Sideways it is cut off at the same edges
            // as the whole picture would be.
            draw(op, band, cv::Point(0, firstRow));
            continue;
        }
        cv::Mat patch(patchArea.size(), band.type(), cv::Scalar::all(0));
        const cv::Rect inPatch(shared.x - patchArea.x, shared.y - patchArea.y, shared.width, shared.height);
        const cv::Rect inBand(shared.x, shared.y - firstRow, shared.width, shared.height);
        band(inBand).copyTo(patch(inPatch)); // anti-aliased text blends with what is underneath
        draw(op, patch, patchArea.tl());
        patch(inPatch).copyTo(band(inBand));
    }
}
