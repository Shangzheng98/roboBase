#include "model.hpp"

#include <opencv2/imgproc.hpp>
#include <cmath>
#include <stdexcept>

namespace ai {
namespace {
constexpr int width = 160;
constexpr int height = 120;
constexpr int stride = 4;
constexpr float confidence = 0.7f;
}

Model::Model(const std::string& modelPath) : net_(cv::dnn::readNetFromONNX(modelPath)) {}

std::vector<Detection> Model::detect(const cv::Mat& bgr, bool redLights) {
    if (bgr.empty() || bgr.type() != CV_8UC3)
        throw std::invalid_argument("Panel detection requires a non-empty 8-bit BGR image");

    cv::Mat small, channels[3], difference;
    cv::resize(bgr, small, {width, height}, 0, 0, cv::INTER_AREA);
    cv::split(small, channels);
    const int primary = redLights ? 2 : 0;
    // Saturating subtraction maps red and blue queries into the same feature space.
    cv::subtract(channels[primary], cv::max(channels[1], channels[2 - primary]), difference);
    // A flat color field has no pair, even if zero padding creates a border response.
    double minimum, maximum;
    cv::minMaxLoc(difference, &minimum, &maximum);
    if (minimum == maximum) return {};
    net_.setInput(cv::dnn::blobFromImage(difference, 1.0 / 255));
    const cv::Mat output = net_.forward();
    if (output.dims != 4 || output.type() != CV_32F || output.size[0] != 1 ||
        output.size[1] != 5 || output.size[2] != height / stride || output.size[3] != width / stride)
        throw std::runtime_error("Expected a 1 x 5 x 30 x 40 panel detector output");

    const float sx = static_cast<float>(bgr.cols) / width;
    const float sy = static_cast<float>(bgr.rows) / height;
    const cv::Rect frame(0, 0, bgr.cols, bgr.rows);
    std::vector<cv::Rect> boxes;
    std::vector<float> scores;
    for (int y = 0; y < output.size[2]; ++y) {
        for (int x = 0; x < output.size[3]; ++x) {
            const auto value = [&](int c) { return output.ptr<float>(0, c, y)[x]; };
            const float score = 1.f / (1.f + std::exp(-value(0)));
            if (!(score > confidence)) continue;

            // Invert the center offsets and size normalization used in train.py.
            const float cx = (x + value(1)) * stride;
            const float cy = (y + value(2)) * stride;
            const float w = 24 + 12 * value(3);
            const float h = 12 + 8 * value(4);
            if (!(cx >= 0 && cx < width && cy >= 0 && cy < height &&
                  w > 0 && w <= width && h > 0 && h <= height)) continue;
            const cv::Rect box(cvRound((cx - w / 2) * sx), cvRound((cy - h / 2) * sy),
                               cvRound(w * sx), cvRound(h * sy));
            const cv::Rect clipped = box & frame;
            if (clipped.empty()) continue;
            boxes.push_back(clipped);
            scores.push_back(score);
        }
    }

    std::vector<int> keep;
    cv::dnn::NMSBoxes(boxes, scores, confidence, 0.35f, keep);
    std::vector<Detection> detections;
    for (int i : keep) detections.push_back({boxes[i], scores[i]});
    return detections;
}

} // namespace ai
