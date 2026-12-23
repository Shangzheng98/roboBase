#include "yolo.hpp"

#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace imported {

Yolo::Yolo(const std::string& path, int size, int classId, float minScore)
    : size_(size), classId_(classId), minScore_(minScore) {
    if (path.empty() || size < 1 || size > 4096 || classId < -1 ||
        !std::isfinite(minScore) || minScore < 0 || minScore > 1)
        throw std::invalid_argument("Expected an ONNX path, size 1..4096, class >= -1 and confidence 0..1");
    net_ = cv::dnn::readNetFromONNX(path);
    if (net_.empty() || net_.getUnconnectedOutLayersNames().size() != 1)
        throw std::runtime_error("Expected a single postprocessed ONNX output");
}

std::vector<ai::Detection> Yolo::detect(const cv::Mat& bgr) {
    if (bgr.empty() || bgr.dims != 2 || bgr.type() != CV_8UC3)
        throw std::invalid_argument("Expected a non-empty 8-bit BGR image");

    // Letterbox without stretching. Keep the exact resized dimensions for odd padding.
    const double gain = static_cast<double>(size_) / std::max(bgr.cols, bgr.rows);
    const int width = std::max(1, cvRound(bgr.cols * gain));
    const int height = std::max(1, cvRound(bgr.rows * gain));
    const int left = (size_ - width) / 2;
    const int top = (size_ - height) / 2;
    cv::Mat square(size_, size_, CV_8UC3, cv::Scalar::all(114));
    cv::resize(bgr, square(cv::Rect(left, top, width, height)), {width, height});
    net_.setInput(cv::dnn::blobFromImage(square, 1.0 / 255, {}, {}, true));
    const cv::Mat rows = net_.forward();

    if (rows.dims != 3 || rows.type() != CV_32F || rows.size[0] != 1 ||
        rows.size[2] < 6 || (rows.size[2] - 6) % 3 != 0)
        throw std::runtime_error("Expected [1,N,6+3*K] float32 rows after postprocessing, not raw logits");

    const auto restore = [](double value, int padding, int resized, int original) {
        return std::clamp((value - padding) * original / resized, 0.0, static_cast<double>(original));
    };
    std::vector<ai::Detection> detections;
    for (int i = 0; i < rows.size[1]; ++i) {
        const float* p = rows.ptr<float>(0, i);
        const float score = p[4];
        const double label = p[5];
        // Check the contract even for predictions below the requested threshold.
        // Raw [1,N,C] heads can have the same column count as processed rows.
        if (!std::all_of(p, p + rows.size[2], [](float value) { return std::isfinite(value); }) ||
            score < 0 || score > 1 || std::floor(label) != label ||
            (score > 0 && (label < 0 || p[2] <= p[0] || p[3] <= p[1])))
            throw std::runtime_error("Expected finite pixel xyxy boxes, confidence 0..1 and integer class IDs");
        if (score == 0 || score < minScore_ || (classId_ >= 0 && label != classId_)) continue;

        const int x1 = cvFloor(restore(p[0], left, width, bgr.cols));
        const int y1 = cvFloor(restore(p[1], top, height, bgr.rows));
        const int x2 = cvCeil(restore(p[2], left, width, bgr.cols));
        const int y2 = cvCeil(restore(p[3], top, height, bgr.rows));
        if (x2 > x1 && y2 > y1)
            detections.push_back({cv::Rect(x1, y1, x2 - x1, y2 - y1), score});
    }
    return detections;
}

} // namespace imported
