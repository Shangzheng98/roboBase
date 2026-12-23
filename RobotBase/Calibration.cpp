#include "Calibration.h"

#include <cmath>
#include <stdexcept>
#include <string>

namespace {
cv::Mat readArray(const cv::FileNode &node, const char *key, int rows, int columns) {
    cv::Mat values(rows, columns, CV_64F);
    const std::string error = std::string(key) + " must contain " +
                              std::to_string(values.total()) + " finite numbers";
    if (!node.isSeq() || node.size() != values.total()) throw std::runtime_error(error);
    auto *out = values.ptr<double>();
    for (const auto &value : node) {
        if (!value.isReal() && !value.isInt()) throw std::runtime_error(error);
        const double number = static_cast<double>(value);
        if (!std::isfinite(number)) throw std::runtime_error(error);
        *out++ = number;
    }
    return values;
}
}

Calibration readCalibration(const char *path) {
    cv::FileStorage fs(path, cv::FileStorage::READ | cv::FileStorage::FORMAT_JSON);
    if (!fs.isOpened()) throw std::runtime_error(std::string("Cannot open ") + path);
    Calibration calibration{readArray(fs["cameraMatrix"], "cameraMatrix", 3, 3),
                            readArray(fs["distCoeffs"], "distCoeffs", 1, 5)};
    const auto &m = calibration.cameraMatrix;
    if (m.at<double>(0, 0) <= 0 || m.at<double>(1, 1) <= 0 ||
        m.at<double>(2, 0) != 0 || m.at<double>(2, 1) != 0 || m.at<double>(2, 2) != 1)
        throw std::runtime_error("cameraMatrix needs positive focal lengths and last row [0, 0, 1]");
    return calibration;
}
