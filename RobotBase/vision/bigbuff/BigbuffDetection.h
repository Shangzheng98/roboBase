//
// Created by eric on 2/15/20.
//

#ifndef ROBOTBASE_BIGBUFFDETECTION_H
#define ROBOTBASE_BIGBUFFDETECTION_H

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <ctime>
#include "../../Robogrinder_SDK/serial_port.h"
#include "../../common.h"
#include "../../Calibration.h"
#include "../control.h"
#include <boost/circular_buffer.hpp>
#if ROBOBASE_GUI
#include <iostream>
#include <opencv2/highgui.hpp>
#define DISP(a) std::cout<<a<<std::endl
#define SHOW_IM(name, im) cv::imshow(name,im)
#else
#define DISP(a)
#define SHOW_IM(name,im)
#endif

#define LEN_RATIO(a, b) (a>b)?(a/b):(b/a)

struct frame_info {

    clock_t f_time;
    cv::Point2f center;
    cv::Point2f angular_vector;
    std::vector<cv::Point2f> armor_points;

};



class BigbufDetector {

public:

    int OFFSET_YAW = 3600;
    int OFFSET_PITCH = 3600;

    // constructor: information about camera
    BigbufDetector(serial_port &sp, const Calibration &calibration);

    ~BigbufDetector ()= default;

    void feed_im(cv::Mat &input_image,OtherParam othter_param);

    void make_prediction();

    int color_th_ = 130;//131
    int gray_th_ = 25;//24


private:
    float x, y, z, width = 140.0f, height = 60.0f;

    cv::Mat image;
    cv::Mat RGBim;

    OtherParam otherParam;

    clock_t t_ms = clock();
    std::vector<cv::Point3f> real_armor_points;
    const int THR_R_min = 32, THR_G_min = 43, THR_B_min = 22, THR_R_max = 255, THR_G_max = 255, THR_B_max = 255;
    const int THR_S_min = 0, THR_S_max = 100, THR_V_min = 0, THR_V_max = 100;

    const cv::Mat cameraMatrix;
    const cv::Mat distCoeffs;

    boost::circular_buffer<frame_info> frame_buffer;

    // PERF: 预计算形态学核，避免每帧 getStructuringElement 重复分配
    cv::Mat dilate_kernel_5_;
    cv::Mat erode_kernel_3_;

    serial_port &sp;


    void filte_image(cv::Mat &im, uint8_t color);

    bool locate_target(cv::Mat &im);

    bool contour_valid(std::vector<cv::Point> &contour);

    void drawContour_Rec(cv::RotatedRect rect, cv::Mat &src);

};


#endif //ROBOTBASE_BIGBUFFDETECTION_H
