#include "ThreadManagement/FrameQueue.h"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <future>

using namespace std::chrono_literals;

namespace {
void check(bool ok, const char *message) {
    if (!ok) {
        std::fprintf(stderr, "%s\n", message);
        std::exit(EXIT_FAILURE);
    }
}

cv::Mat image(int id) {
    return cv::Mat(1, 1, CV_8U, cv::Scalar(id));
}
}

int main() {
    const auto start = FrameQueue::Clock::now();
    FrameQueue queue;
    uint8_t active = IDLE;
    cv::Mat next;

    // No initial BIGBUFF packet should be lost, even though BIGBUFF is enum 0.
    queue.select(BIGBUFF, start);
    queue.push(image(1), start + 999ms);
    queue.select(BIGBUFF, start + 500ms);  // repeated packets do not extend pause
    queue.push({}, start + 1s);
    queue.push(image(2), start + 1s);
    check(queue.take(next, active) && active == BIGBUFF && next.data[0] == 2,
          "first mode, repeated mode, settling time or empty image");

    queue.push(image(3), start + 2s);
    queue.select(AUTOAIM, start + 3s);
    queue.push(image(4), start + 2s);  // acquired before the switch, delivered after
    queue.push(image(5), start + 4s);
    check(queue.take(next, active) && active == AUTOAIM && next.data[0] == 5,
          "stale queued or in-flight frame survived a mode switch");

    for (int i = 1; i <= 31; ++i) queue.push(image(i), start + 5s);
    check(queue.take(next, active) && next.data[0] == 2, "expected bounded 30-frame FIFO");
    queue.select(255, start + 6s);
    queue.push(image(6), start + 8s);
    auto waiting = std::async(std::launch::async, [&] { return queue.take(next, active); });
    check(waiting.wait_for(50ms) == std::future_status::timeout, "unknown mode should idle");
    queue.stop();
    check(!waiting.get(), "stop failed to unblock a waiting consumer");
    queue.select(BIGBUFF, start + 9s);
    queue.push(image(7), start + 11s);
    check(!queue.take(next, active), "queue reopened after shutdown");
}
