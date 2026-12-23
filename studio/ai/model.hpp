#pragma once

#include <opencv2/core.hpp>
#include <opencv2/dnn.hpp>
#include <string>
#include <vector>

namespace ai {

struct Detection {
    cv::Rect box;
    float score;
};

// One instance per offline playback session. Coordinates are in the source image.
class Model {
public:
    explicit Model(const std::string& modelPath);
    std::vector<Detection> detect(const cv::Mat& bgr, bool redLights);

private:
    cv::dnn::Net net_;
};

} // namespace ai
