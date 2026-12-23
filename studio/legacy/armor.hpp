//
// Created by jsz on 12/28/19.
//

#pragma once

#include <opencv2/core.hpp>
#include <cstddef>
#include <vector>

namespace legacy {

struct LED_bar {
    LED_bar() = default;
    explicit LED_bar(const cv::RotatedRect &r) : rect(r) {}

    cv::RotatedRect rect;
    bool matched = false;
    std::size_t match_index = 0;
    float match_factor = 0;
};

struct armor {
    armor(const LED_bar &left, const LED_bar &right);
    int get_average_intensity(const cv::Mat &img);
    void max_match(std::vector<LED_bar> &LEDs, std::size_t i, std::size_t j);
    bool is_suitable_size();

    LED_bar led_bars[2];
    float error_angle;
    cv::Point2i center;
    cv::Rect2i rect;
};

} // namespace legacy
