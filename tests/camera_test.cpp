#include "fake_camera.h"
#include "vision/cam/Daheng.h"
#include <type_traits>

int main() {
    using namespace fake_camera;
    stream = false;
    static_assert(!std::is_copy_constructible<Daheng>::value, "camera must have a single owner");
    cv::Mat frame;
    {
        Daheng camera;
        CAMERA_CHECK(!camera.getImage(frame) && frame.empty());
        for (Fault error : {Fault::Init, Fault::NoCamera, Fault::Open, Fault::Settings,
                            Fault::Payload, Fault::Start}) {
            fault = error;
            CAMERA_CHECK(!camera.init() && !libraryOpen && !deviceOpen && !acquiring);
            CAMERA_CHECK(!camera.getImage(frame) && frame.empty());
        }

        fault = Fault::None;
        CAMERA_CHECK(camera.init() && camera.init());
        CAMERA_CHECK(camera.getImage(frame) && frame.type() == CV_8UC3);
        const cv::Mat queued = frame;
        CAMERA_CHECK(camera.getImage(frame) && frame.data[0] == 2 && queued.data[0] == 1);
        for (Fault error : {Fault::Flush, Fault::Timeout, Fault::Incomplete,
                            Fault::Dimensions, Fault::ShortFrame, Fault::Conversion}) {
            frame = queued;
            fault = error;
            CAMERA_CHECK(!camera.getImage(frame) && frame.empty());
            CAMERA_CHECK(camera.getFrameNumber() == 2 && conversions == 2);
        }
        fault = Fault::None;
        CAMERA_CHECK(camera.getImage(frame) && camera.getFrameNumber() == 3);
    }
    CAMERA_CHECK(!libraryOpen && !deviceOpen && !acquiring && frame.data[0] == 3);
}
