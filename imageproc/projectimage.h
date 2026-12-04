#pragma once

#include <map>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
//#include <opencv2/shape/shape_transformer.hpp>
#include <tps.h>

#include "canvas.h"

#include "pixelgeolocationcalculator.h"

class ProjectImage {
  public:
    enum Projection { Equidistant, Mercator, Rectify };

  public:
    static std::list<ProjectImage> createCompositeProjector(Projection projection, const std::list<PixelGeolocationCalculator>& gcpCalclulators, float scale, int earthRadius = 6378, int altitude = 825);

  public:
    ProjectImage(Projection projection, const PixelGeolocationCalculator& geolocationCalculator, float scale, int earthRadius = 6378, int altitude = 825);

    void calculateTransformation(const cv::Size& imageSize);
    cv::Mat project(const cv::Mat& image); // warp() and then drawOverlay()
    cv::Mat warp(const cv::Mat& image);     // the projected picture, without map overlay
    void drawOverlay(cv::Mat& image) {
        drawMapOverlay(image);
    }
    void drawOverlay(Canvas& canvas); // the map overlay (graticules, borders, coastlines, cities, receiver)

    // The size of the projected picture, once calculateTransformation() has run.
    int width() const {
        return mWidth;
    }
    int height() const {
        return mHeight;
    }
    // The map (where in the source picture each output pixel comes from) for output rows
    // [firstRow, firstRow + rows), for cv::remap. Equidistant and Mercator projections only.
    void fillBandMap(int firstRow, int rows, cv::Mat& mapX, cv::Mat& mapY) const;

  private:
    void calculateImageBoundaries();
    void rectify(const cv::Size& imageSize);
    void drawMapOverlay(cv::Mat& image);
    cv::MarkerTypes stringToMarkerType(const std::string& markerType);
    bool transform(double& x, double& y);
    bool equidistantCheck(float latitude, float longitude, float centerLatitude, float centerLongitude);

  protected:
    Projection mProjection;
    const PixelGeolocationCalculator& mGeolocationCalculator;
    float mScale;
    int mEarthRadius;
    int mAltitude; // Meteor MN2 orbit altitude
    float mTheta;
    int mInc;
    int mHalfChord;
    float mScanAngle;
    int mNewImageHalfWidth;
    int mOriginalImageHalfWidth;
    CoordGeodetic mCenterCoordinate;
    int mWidth;
    int mHeight;
    int mXStart;
    int mYStart;
    bool mBoundariesCalcNeeded = true;
    cv::Mat mMapX; // full-size maps, only for the Rectify projection
    cv::Mat mMapY;
    cv::Mat mCoarseMapX; // Equidistant and Mercator: the map worked out every mMapStep pixels
    cv::Mat mCoarseMapY;
    int mMapStep; // 4 with CoarseProjectionMap=true, 1 (every pixel, exact) with false
    bool mExactOnDemand = false; // exact map: nothing is stored, each band works its rows out when asked
    static constexpr int COARSE_MAP_STEP = 4;
    static constexpr int PROJECT_BAND_ROWS = 64;
    bool mFlip = false;

    cv::Ptr<cv::ThinPlateSplineShapeTransformer> mTransformer;

    static std::map<std::string, cv::MarkerTypes> MarkerLookup;

    static constexpr int SWATH = 2800; // Meteor M2M swath width
};
