#pragma once

#include "../ai/model.hpp"

namespace imported {

// For offline comparisons with a local ONNX export that includes postprocessing.
// Scores and boxes are returned in the same format as the bundled image model.
class Yolo {
public:
    Yolo(const std::string& path, int size, int classId, float minScore);
    std::vector<ai::Detection> detect(const cv::Mat& bgr);

private:
    cv::dnn::Net net_;
    int size_;
    int classId_;
    float minScore_;
};

} // namespace imported
