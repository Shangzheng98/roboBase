#pragma once

#include "../common.h"
#include <boost/circular_buffer.hpp>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <opencv2/core.hpp>
#include <utility>

// A frame and its mode are taken together. A switch clears all queued work.
// Use the start of acquisition to reject frames still in flight at the switch.
class FrameQueue {
public:
    using Clock = std::chrono::steady_clock;

    void select(uint8_t requested, Clock::time_point now = Clock::now()) {
        std::lock_guard<std::mutex> lock(mutex_);
        const mode next = requested == AUTOAIM ? AUTOAIM : requested == BIGBUFF ? BIGBUFF : IDLE;
        if (stopped_ || next == mode_) return;
        frames_.clear();
        mode_ = next;
        // Retain the original one-second pause without blocking the serial reader.
        readyAt_ = now + std::chrono::seconds(1);
    }

    void push(cv::Mat frame, Clock::time_point started) {
        if (frame.empty()) return;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stopped_ || mode_ == IDLE || started < readyAt_) return;
            frames_.push_back(std::move(frame));
        }
        ready_.notify_one();
    }

    bool take(cv::Mat &frame, uint8_t &activeMode) {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [this] { return stopped_ || !frames_.empty(); });
        if (stopped_) return false;
        activeMode = mode_;
        frame = std::move(frames_.front());
        frames_.pop_front();
        return true;
    }

    bool stopped() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return stopped_;
    }

    void stop() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopped_ = true;
            frames_.clear();
        }
        ready_.notify_all();
    }

private:
    mutable std::mutex mutex_;
    std::condition_variable ready_;
    boost::circular_buffer<cv::Mat> frames_{30};
    Clock::time_point readyAt_{};
    mode mode_ = IDLE;
    bool stopped_ = false;
};
