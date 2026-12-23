//
// Created by jsz on 12/19/19.
//

#include "legacy.hpp"
#include "armor.hpp"

#include <opencv2/imgproc.hpp>
#include <cmath>
#include <limits>

namespace legacy {
using namespace cv;
using namespace std;

namespace {

constexpr int coordinateLimit = numeric_limits<int>::max() / 32;

bool makeRectSafe(cv::Rect &rect, const cv::Size &size) {
    if (rect.x < 0)
        rect.x = 0;
    if (rect.x + rect.width > size.width)
        rect.width = size.width - rect.x;
    if (rect.y < 0)
        rect.y = 0;
    if (rect.y + rect.height > size.height)
        rect.height = size.height - rect.y;
    return !(rect.width <= 0 || rect.height <= 0);
}

// Skip degenerate fits before integer casts, cropping and boundingRect.
// Reserve room for subsequent sums, differences and the legacy ROI scale.
bool validFit(const RotatedRect &r) {
    constexpr float limit = static_cast<float>(coordinateLimit);
    return abs(r.center.x) < limit && abs(r.center.y) < limit &&
           r.size.width > 0 && r.size.width < limit &&
           r.size.height > 0 && r.size.height < limit && isfinite(r.angle);
}

} // namespace

cv::Rect Detector::GetRoi(const cv::Mat &img) {
    Size img_size = img.size();
    Rect rect_tmp = last_target_;
    Rect rect_roi;
    if (rect_tmp.x == 0 || rect_tmp.y == 0
        || rect_tmp.width == 0 || rect_tmp.height == 0
        || lost_count >= 15) {
        last_target_ = Rect(0, 0, img_size.width, img_size.height);
        rect_roi = Rect(0, 0, img_size.width, img_size.height);
        return rect_roi;
    } else {
        float scale = 2;
        if (lost_count <= 35)
            scale = 2.3;
        else if (lost_count <= 60)
            scale = 3;
        else if (lost_count <= 100)
            scale = 3.5;

        int w = int(rect_tmp.width * scale);
        int h = int(rect_tmp.height * scale);
        int x = int(rect_tmp.x - (w - rect_tmp.width) * 0.5f);
        int y = int(rect_tmp.y - (h - rect_tmp.height) * 0.5f);

        rect_roi = Rect(x, y, w, h);

        if (!makeRectSafe(rect_roi, img_size)) {
            rect_roi = Rect(0, 0, img_size.width, img_size.height);
        }
    }
    return rect_roi;
}

Result Detector::detect(const cv::Mat &img) {
    if (img.empty() || img.dims != 2 || img.type() != CV_8UC3) return {};
    if (img.cols > coordinateLimit || img.rows > coordinateLimit) return {};
    const Rect roi = GetRoi(img);
    Result result{roi, {}};
    Mat roi_image = img(roi);
    Point2f offset_roi_point(roi.x, roi.y);
    vector<Mat> BGR_channels;
    vector<LED_bar> LED_bars;
    Mat binary_brightness_img, binary_color_img, gray, color_result_img;

    cvtColor(roi_image, gray, COLOR_BGR2GRAY);
    split(roi_image, BGR_channels);
    if (color_ == 0) // opposite red
    {
        subtract(BGR_channels[2], BGR_channels[1], color_result_img);
    } else {
        subtract(BGR_channels[0], BGR_channels[2], color_result_img);
    }
    threshold(gray, binary_brightness_img, gray_th_, 255, THRESH_BINARY);
    threshold(color_result_img, binary_color_img, color_th_, 255, THRESH_BINARY);

    vector<vector<Point> > contours_light;
    vector<vector<Point> > contours_brightness;
    findContours(binary_color_img, contours_light, RETR_EXTERNAL, CHAIN_APPROX_NONE);
    findContours(binary_brightness_img, contours_brightness, RETR_EXTERNAL, CHAIN_APPROX_NONE);

    // Keep the early return: these frames did not increment lost_count in 2020.
    if (contours_brightness.size() < 2 || contours_light.size() < 2 || contours_brightness.size() > 10 ||
        contours_light.size() > 10) {
        return result;
    }

    for (unsigned int i = 0; i < contours_brightness.size(); i++) {
        double area = contourArea(contours_brightness[i]);
        if (contours_brightness[i].size() < 5) continue; // fitEllipse precondition
        if (area > 1e5) {
            continue;
        }
        for (unsigned int j = 0; j < contours_light.size(); j++) {
            if (pointPolygonTest(contours_light[j], contours_brightness[i][0], false) >= 0.0) {
                double length = arcLength(contours_brightness[i], true); // 灯条周长
                if (length > 20 && length < 4000) {
                    RotatedRect RRect = fitEllipse(contours_brightness[i]);
                    if (!validFit(RRect)) break;
                    if (RRect.angle > 90.0f)
                        RRect.angle = RRect.angle - 180.0f;

                    if (fabs(RRect.angle) < 30) {
                        LED_bars.emplace_back(RRect);
                    }
                }
                break;
            }
        }
    }

    for (size_t i = 0; i < LED_bars.size(); i++) {
        for (size_t j = i + 1; j < LED_bars.size(); j++) {
            armor temp_armor(LED_bars.at(i), LED_bars.at(j));
            if (temp_armor.error_angle < 7.0f && temp_armor.is_suitable_size() &&
                temp_armor.get_average_intensity(gray) < 70) {
                temp_armor.max_match(LED_bars, i, j);
            }
        }
    }

    vector<armor> final_armor_list;

    for (size_t i = 0; i < LED_bars.size(); i++) {
        if (LED_bars.at(i).matched) {
            LED_bars.at(LED_bars.at(i).match_index).matched = false; //clear another matching flag
            armor arm_tmp(LED_bars.at(i), LED_bars.at(LED_bars.at(i).match_index));
            final_armor_list.push_back(arm_tmp);
        }
    }

    // Use a pointer so the original 1e8 cutoff cannot leave an uninitialized target.
    float dist = 1e8;
    const armor *best = nullptr;
    Point2f roi_center(roi.width / 2, roi.height / 2);
    for (const auto &i : final_armor_list) {
        const float dx = pow(i.center.x - roi_center.x, 2.0f);
        const float dy = pow(i.center.y - roi_center.y, 2.0f);
        if (dx + dy < dist) {
            best = &i;
            dist = dx + dy;
        }
    }
    if (best) {
        const armor &target = *best;
        Point2f point_tmp[4];
        Point2f point_2d[4];
        // 左右灯条分类，本别提取装甲板四个外角点
        RotatedRect R, L;
        if (target.led_bars[0].rect.center.x > target.led_bars[1].rect.center.x) {
            R = target.led_bars[0].rect;
            L = target.led_bars[1].rect;
        } else {
            R = target.led_bars[1].rect;
            L = target.led_bars[0].rect;
        }
        L.points(point_tmp);
        point_2d[0] = point_tmp[1];
        point_2d[3] = point_tmp[0];
        R.points(point_tmp);
        point_2d[1] = point_tmp[2];
        point_2d[2] = point_tmp[3];
        for (const auto &point : point_2d) {
            result.points.push_back(point + offset_roi_point);
        }
        last_target_ = boundingRect(result.points);
        lost_count = 0;
    } else if (lost_count < numeric_limits<int>::max()) {
        ++lost_count;
    }
    return result;
}

} // namespace legacy
