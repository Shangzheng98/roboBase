//
// Created by jsz on 5/19/20.
//

#include "Thread_management.h"
#include "../vision/autoAim/autoAim.h"
#include "../vision/bigbuff/BigbuffDetection.h"
#include <cstdio>
#include <stdexcept>
#include <thread>

bool ThreadManagement::run(const Calibration &calibration, const char *port,
                           const std::atomic<bool> &interrupted) {
    if (!camera_.init()) throw std::runtime_error("Cannot initialize Daheng camera");
    if (!serialPort_.open_port(port, B115200))
        throw std::runtime_error(std::string("Cannot open serial port ") + port);

    // No worker may outlive the devices. A startup failure, worker exception
    // or signal wakes a blocked consumer before either join.
    std::atomic<bool> failed{false};
    auto guard = [&](auto task) {
        try {
            task();
        } catch (const std::exception &e) {
            std::fprintf(stderr, "RobotBase: %s\n", e.what());
            failed = true;
        }
        queue_.stop();
    };

    std::thread producer, receiver;
    guard([&] {
        producer = std::thread(guard, [&] { imageProduce(); });
        receiver = std::thread(guard, [&] { communicate(interrupted); });
        std::puts("Ready. Waiting for a mode from STM32.");
        std::fflush(stdout);
        process(calibration, interrupted);
    });
    if (producer.joinable()) producer.join();
    if (receiver.joinable()) receiver.join();
    return !failed;
}

void ThreadManagement::imageProduce() {
    using Clock = FrameQueue::Clock;
    auto lastFrame = Clock::now();
    while (!queue_.stopped()) {
        cv::Mat frame;
        const auto started = Clock::now();
        if (!camera_.getImage(frame)) {
            if (Clock::now() - lastFrame >= std::chrono::seconds(2))
                throw std::runtime_error("No valid camera frame for two seconds");
            // Some SDK errors return immediately instead of waiting for a frame.
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }
        lastFrame = Clock::now();
        queue_.push(std::move(frame), started);
    }
}

void ThreadManagement::communicate(const std::atomic<bool> &interrupted) {
    while (!interrupted && !queue_.stopped()) {
        serial_recive_data packet;
        const auto result = serialPort_.receive_data(packet);
        if (interrupted || queue_.stopped()) return;
        switch (result) {
            case serial_port::ReadResult::frame:
                queue_.select(static_cast<uint8_t>(packet.rawData[4]));
                break;
            case serial_port::ReadResult::timeout:
                break;
            case serial_port::ReadResult::error:
                throw std::runtime_error("Serial connection lost");
        }
    }
}

void ThreadManagement::process(const Calibration &calibration, const std::atomic<bool> &interrupted) {
    // Both modes share one consumer. Keep OpenCV windows on the main thread.
    ArmorDetector armor(calibration);
    BigbufDetector buff(serialPort_, calibration);

    OtherParam params;
    params.level = 1;
    params.color = RED;  // Preserve the competition default for id 0.
    cv::Mat frame;
    while (queue_.take(frame, params.mode) && !interrupted) {
        if (params.mode == AUTOAIM)
            armor.armorTask(frame, params, serialPort_);
        else if (params.mode == BIGBUFF)
            buff.feed_im(frame, params);
#if ROBOBASE_GUI
        cv::waitKey(1);
#endif
    }
}
