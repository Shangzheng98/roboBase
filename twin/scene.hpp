#pragma once
#include "geometry.hpp"
#include <vector>

namespace twin {
struct Render {
    cv::Mat bgr;
    // One four-bit mask per supplied body. A bit indicates both lamps are visible.
    std::vector<unsigned> visible;
};
// Bodies are ordered by permanent simulation id. Draw farther bodies first.
// shutterX in [0,639] draws a 108px foreground pillar. -1 disables it.
// light in [0.25,1], blur in [0,19] pixels. Red lamps for both robots.
Render render(const std::vector<Pose>& bodies, int shutterX, double light, int blur);
}
