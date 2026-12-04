#pragma once

#include <array>
#include <memory>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <vector>

#include "segment.h"
#include "threatimage.h"

namespace decoder {
namespace protocol {
namespace lrpt {
namespace msumr {

class Image {
    struct ac_table_rec {
        int run;
        int size;
        int len;
        uint32_t mask;
        uint32_t code;
    };


  public:
    enum APIDs { APID64 = 64, APID65, APID66, APID67, APID68, APID69 };

  public:
    Image();
    virtual ~Image();

    cv::Mat getRGBImage(APIDs redAPID, APIDs greenAPID, APIDs blueAPID, bool fillBlackLines = true, bool invertR = false, bool invertG = false, bool invertB = false);
    cv::Mat getChannelImage(APIDs APID, bool fillBlackLines = true);
    void releaseChannels() {
        for(auto& chunks : mPlanes) {
            std::vector<std::unique_ptr<uint8_t[]>>().swap(chunks);
        }
    }
    // One channel as a single-channel picture (the same pixels getChannelImage() would give before
    // filling black lines). The channel's own store is freed as it is copied out.
    cv::Mat takeChannel(APIDs APID);

  public:
    bool isChannel64Available() const {
        return mIsChannel64Available;
    }
    bool isChannel65Available() const {
        return mIsChannel65Available;
    }
    bool isChannel66Available() const {
        return mIsChannel66Available;
    }
    bool isChannel67Available() const {
        return mIsChannel67Available;
    }
    bool isChannel68Available() const {
        return mIsChannel68Available;
    }
    bool isChannel69Available() const {
        return mIsChannel69Available;
    }

  protected:
    void decode(uint16_t apid, uint16_t packetCount, const Segment& segment);
    void decMCUs(const uint8_t* packet, int len, int apd, int pck_cnt, int mcu_id, uint8_t q);

    int getLastY() const {
        return mLastY;
    }

    int getCurrentY() const {
        return mCurY;
    }

  private:
    void initHuffmanTable();
    void initCos();
    int getDcReal(uint16_t word);
    int getAcReal(uint16_t word);
    bool progressImage(int apd, int mcuID, int pckCnt);
    void fillDqtByQ(std::array<int, 64>& dqt, int q);
    int mapRange(int cat, int vl);
    void filtIdct8x8(std::array<float, 64>& res, std::array<float, 64>& inp);
    void fillPix(std::array<float, 64>& imgDct, int apd, int mcu_id, int m);

  private:
    bool mIsChannel64Available;
    bool mIsChannel65Available;
    bool mIsChannel66Available;
    bool mIsChannel67Available;
    bool mIsChannel68Available;
    bool mIsChannel69Available;

    // The decoded pixels, one store per channel (APID 64..69), each in chunks of 8 rows (one MCU row).
    // A channel only takes memory for the rows it has actually sent, and growing never copies.
    std::array<std::vector<std::unique_ptr<uint8_t[]>>, 6> mPlanes;
    int mAllocatedRows = 0; // rows the store covers; pixels in it that were never written read as 0
    uint8_t channelValue(int index, int x, int y) const {
        const auto& chunks = mPlanes[index];
        const std::size_t chunk = y / 8;
        if(chunk >= chunks.size() || !chunks[chunk]) {
            return 0;
        }
        return chunks[chunk][(y % 8) * cMCUPerLine * 8 + x];
    }
    int mLastMCU, mCurY, mLastY, mFirstPacket, mPrevPacket;
    std::array<int, 65536> mAcLookup{}, mDcLookup{};
    std::array<ac_table_rec, 162> mAcTable{};
    std::array<std::array<float, 8>, 8> mCosine{};
    std::array<float, 8> mAlpha;

  private:
    static constexpr uint16_t cMCUPerPacket = 14;
    static constexpr uint16_t cMCUPerLine = 196;
};


} // namespace msumr
} // namespace lrpt
} // namespace protocol
} // namespace decoder
