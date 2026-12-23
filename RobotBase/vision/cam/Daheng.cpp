//
// Created by jsz on 2/15/20.
//

#include "Daheng.h"
#include "DxImageProc.h"
#include <limits>
#include <new>
#include <utility>

namespace {
constexpr int width = 640;
constexpr int height = 480;
}

Daheng::~Daheng() {
    close();
}

void Daheng::close() {
    if (acquiring_) {
        GXSendCommand(device_, GX_COMMAND_ACQUISITION_STOP);
        acquiring_ = false;
    }
    if (device_) {
        GXCloseDevice(device_);
        device_ = nullptr;
    }
    payload_.reset();
    if (libraryOpen_) {
        GXCloseLib();
        libraryOpen_ = false;
    }
}

bool Daheng::init() {
    if (acquiring_) return true;
    if (GXInitLib() != GX_STATUS_SUCCESS) return false;
    libraryOpen_ = true;

    uint32_t count = 0;
    char index[] = "1";
    GX_OPEN_PARAM params{index, GX_OPEN_INDEX, GX_ACCESS_EXCLUSIVE};
    GX_DEV_HANDLE device = nullptr;
    if (GXUpdateDeviceList(&count, 1000) != GX_STATUS_SUCCESS || count == 0 ||
        GXOpenDevice(&params, &device) != GX_STATUS_SUCCESS || !device) {
        close();
        return false;
    }
    device_ = device;

    // Query payload size only after setting the dimensions. GX_FRAME_DATA
    // uses a signed 32-bit byte count and Raw8 requires one byte per pixel.
    int64_t bytes = 0;
    if (GXSetInt(device_, GX_INT_WIDTH, width) != GX_STATUS_SUCCESS ||
        GXSetInt(device_, GX_INT_HEIGHT, height) != GX_STATUS_SUCCESS ||
        GXSetFloat(device_, GX_FLOAT_EXPOSURE_TIME, 1500) != GX_STATUS_SUCCESS ||
        GXGetInt(device_, GX_INT_PAYLOAD_SIZE, &bytes) != GX_STATUS_SUCCESS ||
        bytes < width * height || bytes > std::numeric_limits<int32_t>::max()) {
        close();
        return false;
    }
    payloadSize_ = static_cast<int32_t>(bytes);
    payload_.reset(new (std::nothrow) uint8_t[payloadSize_]);
    if (!payload_ || GXSendCommand(device_, GX_COMMAND_ACQUISITION_START) != GX_STATUS_SUCCESS) {
        close();
        return false;
    }
    acquiring_ = true;
    return true;
}

bool Daheng::getImage(cv::Mat &img) {
    img.release();
    if (!acquiring_ || GXFlushQueue(device_) != GX_STATUS_SUCCESS) return false;

    GX_FRAME_DATA frame{};
    frame.pImgBuf = payload_.get();
    frame.nImgSize = payloadSize_;
    if (GXGetImage(device_, &frame, 100) != GX_STATUS_SUCCESS ||
        frame.nStatus != GX_FRAME_STATUS_SUCCESS ||
        frame.nWidth != width || frame.nHeight != height ||
        frame.nImgSize < width * height || frame.nImgSize > payloadSize_) {
        return false;
    }

    // Convert directly into a fresh Mat. A previously queued Mat can still
    // reference the preceding frame, even if the caller reuses img.
    cv::Mat rgb(height, width, CV_8UC3);
    if (DxRaw8toRGB24(payload_.get(), rgb.data, width, height,
                      RAW2RGB_NEIGHBOUR3, BAYERBG, false) != DX_OK) {
        return false;
    }
    img = std::move(rgb);
    ++frameNumber_;
    return true;
}
