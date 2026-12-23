//
// Created by jsz on 5/19/20.
//

#pragma once

#include "FrameQueue.h"
#include "../Calibration.h"
#include "../Robogrinder_SDK/serial_port.h"
#include "../vision/cam/Daheng.h"
#include <atomic>

class ThreadManagement {
public:
    bool run(const Calibration &calibration, const char *port, const std::atomic<bool> &interrupted);

private:
    void imageProduce();
    void communicate(const std::atomic<bool> &interrupted);
    void process(const Calibration &calibration, const std::atomic<bool> &interrupted);

    FrameQueue queue_;
    Daheng camera_;
    serial_port serialPort_;
};
