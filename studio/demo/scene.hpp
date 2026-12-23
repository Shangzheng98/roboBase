#pragma once

#include <opencv2/core.hpp>

namespace demo {
// One loop is 144 frames at 24 fps. Each call owns its 640×480 BGR pixels.
cv::Mat frame(int index, bool redLights);
} // namespace demo
