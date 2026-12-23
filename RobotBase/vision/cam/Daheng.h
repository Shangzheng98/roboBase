//
// Created by jsz on 2/15/20.
//

#ifndef ROBOTBASE_DAHENG_H
#define ROBOTBASE_DAHENG_H

#include <memory>
#include <opencv2/core.hpp>
#include "GxIAPI.h"

class Daheng {
public:
    Daheng() = default;
    ~Daheng();
    Daheng(const Daheng &) = delete;
    Daheng &operator=(const Daheng &) = delete;

    bool init();
    // A successful frame owns its pixels. On failure img is empty.
    bool getImage(cv::Mat &img);
    uint64_t getFrameNumber() const { return frameNumber_; }

private:
    void close();

    bool libraryOpen_ = false;
    GX_DEV_HANDLE device_ = nullptr;
    bool acquiring_ = false;
    std::unique_ptr<uint8_t[]> payload_;
    int32_t payloadSize_ = 0;
    uint64_t frameNumber_ = 0;
};

#endif //ROBOTBASE_DAHENG_H
