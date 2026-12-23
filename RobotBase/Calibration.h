#pragma once

#include <opencv2/core.hpp>

struct Calibration {
    cv::Mat cameraMatrix;
    cv::Mat distCoeffs;
};

// Check the same data for --check and hardware startup, before opening devices.
Calibration readCalibration(const char *path);
