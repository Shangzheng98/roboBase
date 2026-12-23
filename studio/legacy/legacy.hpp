// Created by jsz on 12/19/19.
// Offline adapter for RobotBase/vision/autoAim at 8cb6856.
#pragma once

#include <opencv2/core.hpp>
#include <vector>

namespace legacy {

struct Result {
    cv::Rect roi;                     // Region searched in this frame.
    std::vector<cv::Point2f> points;  // Empty or four corners in full-frame pixels.
};

// Keep one detector per clip. The historical crop depends on earlier frames.
class Detector {
public:
    explicit Detector(bool redLights) : color_(redLights ? 0 : 1) {}
    Result detect(const cv::Mat &bgr);

private:
    cv::Rect GetRoi(const cv::Mat &img);
    cv::Rect last_target_;
    int lost_count = 0;
    int color_;
    static constexpr int color_th_ = 13;
    static constexpr int gray_th_ = 24;
};

} // namespace legacy
