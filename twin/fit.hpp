#pragma once
#include "geometry.hpp"
#include "../studio/ai/model.hpp"
#include <vector>

namespace twin {
struct Fit {
    Pose pose; // yaw modulo pi/2
    std::vector<Corners> measured; // ordered image-space lamp endpoints actually used
    double residual; // pixels
};
// Per-frame image measurements only. No simulation state or trajectory.
std::vector<Fit> fit(const cv::Mat& bgr, const std::vector<ai::Detection>& boxes);
}
