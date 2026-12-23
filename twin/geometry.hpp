#pragma once
#include <opencv2/core.hpp>
#include <array>
#include <cmath>

namespace twin {
// Fixed orthographic rig, distances in cm, angles in radians.
// +x points right, +y toward the camera, +z up. Lamp mid-height is z = 0.
constexpr int width = 640, height = 384;
constexpr double radius = 25, halfSpan = 12, halfHeight = 6, quarter = CV_PI / 2;
constexpr int fps = 24;
inline cv::Point2d project(double x, double y, double z = 0) {
    return {320 + 3*x, 186 + 1.5*y - std::sqrt(6.75)*z};
}
inline cv::Point2d normal(double yaw) { return {std::sin(yaw),std::cos(yaw)}; }
struct Pose { double x, y, yaw; };
using Corners = std::array<cv::Point2d,4>;
inline Corners corners(const Pose& body, int face) {
    const auto n = normal(body.yaw + face*quarter);
    const auto c = cv::Point2d(body.x,body.y) + n*radius;
    const auto t = cv::Point2d(n.y,-n.x)*halfSpan;
    return {project(c.x-t.x,c.y-t.y,halfHeight),project(c.x+t.x,c.y+t.y,halfHeight),
            project(c.x+t.x,c.y+t.y,-halfHeight),project(c.x-t.x,c.y-t.y,-halfHeight)};
}
} // namespace twin
