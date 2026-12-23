#pragma once

#include <cstdio>
#include <cstdlib>

#define CAMERA_CHECK(condition) do { if (!(condition)) { \
    std::fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #condition); \
    std::abort(); \
} } while (false)

namespace fake_camera {

enum class Fault {
    None, Init, NoCamera, Open, Settings, Payload, Start,
    Flush, Timeout, Incomplete, Dimensions, ShortFrame, Conversion
};

extern Fault fault;
extern bool libraryOpen;
extern bool deviceOpen;
extern bool acquiring;
extern int conversions;
extern bool stream;

} // namespace fake_camera
