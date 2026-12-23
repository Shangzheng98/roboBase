// Link this file in place of the Galaxy SDK for hardware-free tests.
#include "fake_camera.h"
#include "vision/cam/GxIAPI.h"
#include "vision/cam/DxImageProc.h"
#include <chrono>
#include <cstring>
#include <thread>

namespace fake_camera {
// Keep the test executable inert unless the test harness requests a stream.
// camera_test selects its own fault before each init().
Fault fault = Fault::Init;
bool libraryOpen = false;
bool deviceOpen = false;
bool acquiring = false;
int conversions = 0;
constexpr int pixels = 640 * 480;

// The lifecycle test needs a paced stream of black frames. By default,
// vary the pixels on each conversion so unit tests can detect aliasing.
bool stream = [] {
    const char *value = std::getenv("ROBOBASE_FAKE_STREAM");
    return value && std::strcmp(value, "1") == 0;
}();
} // namespace fake_camera

using namespace fake_camera;

GX_API GXInitLib() {
    CAMERA_CHECK(!libraryOpen);
    if (stream) fault = std::getenv("ROBOBASE_FAKE_TIMEOUT") ? Fault::Timeout : Fault::None;
    if (fault == Fault::Init) return GX_STATUS_ERROR;
    libraryOpen = true;
    return GX_STATUS_SUCCESS;
}

GX_API GXUpdateDeviceList(uint32_t *count, uint32_t) {
    CAMERA_CHECK(libraryOpen);
    *count = fault == Fault::NoCamera ? 0 : 1;
    return GX_STATUS_SUCCESS;
}

GX_API GXOpenDevice(GX_OPEN_PARAM *, GX_DEV_HANDLE *device) {
    CAMERA_CHECK(libraryOpen && !deviceOpen && fault != Fault::NoCamera);
    if (fault == Fault::Open) return GX_STATUS_ERROR;
    *device = &deviceOpen;
    deviceOpen = true;
    return GX_STATUS_SUCCESS;
}

GX_API GXSetInt(GX_DEV_HANDLE, GX_FEATURE_ID_CMD feature, int64_t value) {
    CAMERA_CHECK(deviceOpen);
    CAMERA_CHECK((feature == GX_INT_WIDTH && value == 640) || (feature == GX_INT_HEIGHT && value == 480));
    return fault == Fault::Settings ? GX_STATUS_ERROR : GX_STATUS_SUCCESS;
}

GX_API GXSetFloat(GX_DEV_HANDLE, GX_FEATURE_ID_CMD feature, double value) {
    CAMERA_CHECK(feature == GX_FLOAT_EXPOSURE_TIME && value == 1500);
    return GX_STATUS_SUCCESS;
}

GX_API GXGetInt(GX_DEV_HANDLE, GX_FEATURE_ID_CMD feature, int64_t *value) {
    CAMERA_CHECK(feature == GX_INT_PAYLOAD_SIZE);
    *value = fault == Fault::Payload ? pixels - 1 : pixels;
    return GX_STATUS_SUCCESS;
}

GX_API GXSendCommand(GX_DEV_HANDLE device, GX_FEATURE_ID_CMD command) {
    CAMERA_CHECK(device == &deviceOpen && deviceOpen);
    if (command == GX_COMMAND_ACQUISITION_START) {
        CAMERA_CHECK(!acquiring);
        if (fault == Fault::Start) return GX_STATUS_ERROR;
        acquiring = true;
    } else {
        CAMERA_CHECK(command == GX_COMMAND_ACQUISITION_STOP && acquiring);
        acquiring = false;
    }
    return GX_STATUS_SUCCESS;
}

GX_API GXCloseDevice(GX_DEV_HANDLE device) {
    CAMERA_CHECK(device == &deviceOpen && deviceOpen && !acquiring);
    deviceOpen = false;
    return GX_STATUS_SUCCESS;
}

GX_API GXCloseLib() {
    CAMERA_CHECK(libraryOpen && !deviceOpen);
    libraryOpen = false;
    return GX_STATUS_SUCCESS;
}

GX_API GXFlushQueue(GX_DEV_HANDLE) {
    CAMERA_CHECK(acquiring);
    return fault == Fault::Flush ? GX_STATUS_ERROR : GX_STATUS_SUCCESS;
}

GX_API GXGetImage(GX_DEV_HANDLE, GX_FRAME_DATA *frame, uint32_t timeout) {
    CAMERA_CHECK(acquiring && frame->pImgBuf && frame->nImgSize == pixels && timeout == 100);
    if (stream) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    if (fault == Fault::Timeout) return GX_STATUS_TIMEOUT;
    frame->nStatus = fault == Fault::Incomplete ? GX_FRAME_STATUS_INCOMPLETE : GX_FRAME_STATUS_SUCCESS;
    frame->nWidth = fault == Fault::Dimensions ? 641 : 640;
    frame->nHeight = 480;
    frame->nImgSize = fault == Fault::ShortFrame ? pixels - 1 : pixels;
    return GX_STATUS_SUCCESS;
}

VxInt32 DHDECL DxRaw8toRGB24(void *, void *out, VxUint32 width, VxUint32 height,
                            DX_BAYER_CONVERT_TYPE method, DX_PIXEL_COLOR_FILTER filter, bool flip) {
    CAMERA_CHECK(width == 640 && height == 480 && method == RAW2RGB_NEIGHBOUR3 && filter == BAYERBG && !flip);
    if (fault == Fault::Conversion) return DX_PARAMETER_INVALID;
    ++conversions;
    std::memset(out, stream ? 0 : conversions, pixels * 3);
    return DX_OK;
}
