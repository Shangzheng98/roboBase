#include "../RobotBase/Robogrinder_SDK/serial_port.h"

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <poll.h>
#include <thread>
#include <type_traits>
#include <unistd.h>

namespace {
using Result = serial_port::ReadResult;
static_assert(!std::is_copy_constructible_v<serial_port>);
static_assert(!std::is_copy_assignable_v<serial_port>);

void check(bool ok, const char *message) {
    if (!ok) {
        std::cerr << message << '\n';
        std::exit(EXIT_FAILURE);
    }
}

int open_master() {
    const int fd = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
    check(fd >= 0 && grantpt(fd) == 0 && unlockpt(fd) == 0, "PTY setup failed");
    return fd;
}

void check_input() {
    const int master = open_master();
    serial_port port;
    serial_recive_data received;
    check(port.receive_data(received) == Result::error, "unopened port accepted");
    check(!port.open_port("/dev/null", B115200), "non-TTY accepted");
    check(port.open_port(ptsname(master), B115200), "open failed");
    check(!port.open_port(ptsname(master), B115200), "descriptor replaced");

    received.rawData[0] = 1;
    const auto start = std::chrono::steady_clock::now();
    check(port.receive_data(received) == Result::timeout, "idle port did not time out");
    const auto elapsed = std::chrono::steady_clock::now() - start;
    check(elapsed > std::chrono::milliseconds(10) && elapsed < std::chrono::seconds(2),
          "idle wait must be bounded and avoid spinning");
    check(received.rawData[0] == 0, "stale data after timeout");

    // A wrong ID followed by a split header, then two packets without a gap.
    const uint8_t prefix[] = {0xaf, 2, 0xaf};
    const uint8_t frames[] = {0xaf, 3, 0, '\r', '\n', 0xff, 17, 19, 8, 9,
                              0xaf, 3, 2, 3, 4, 5, 6, 7, 8, 9};
    check(write(master, prefix, sizeof(prefix)) == sizeof(prefix), "prefix write failed");
    check(port.receive_data(received) == Result::timeout, "partial header accepted");
    check(write(master, frames + 1, sizeof(frames) - 1) == sizeof(frames) - 1, "write failed");
    for (int offset : {0, 10}) {
        check(port.receive_data(received) == Result::frame, "missing frame");
        check(std::memcmp(received.rawData, frames + offset, 10) == 0, "frame changed");
    }

    check(write(master, frames, 5) == 5, "partial write failed");
    check(port.receive_data(received) == Result::timeout, "truncated packet accepted");
    check(port.receive_data(received) == Result::timeout, "expected idle timeout");
    check(write(master, frames + 10, 10) == 10, "fresh write failed");
    check(port.receive_data(received) == Result::frame &&
          std::memcmp(received.rawData, frames + 10, 10) == 0, "stale partial packet");

    close(master);
    check(port.receive_data(received) == Result::error, "disconnect ignored");
    check(received.rawData[0] == 0, "stale data after disconnect");
}

void check_output_and_close() {
    const int master = open_master();
    {
        serial_port port;
        check(port.open_port(ptsname(master), B115200), "open failed");
        serial_gimbal_data data;
        data.size = 2;
        data.rawData[0] = '\n';
        data.rawData[1] = 0xff;
        port.send_data(data);
        uint8_t bytes[4]{};
        pollfd peer{master, POLLIN, 0};
        check(poll(&peer, 1, 500) == 1 && read(master, bytes, sizeof(bytes)) == data.size &&
              std::memcmp(bytes, data.rawData, 2) == 0, "output changed");

        serial_recive_data received;
        std::thread reader([&] {
            check(port.receive_data(received) != Result::frame, "unexpected input");
        });
        data.size = sizeof(data.rawData) + 1;
        port.send_data(data);
        reader.join();
        check(port.receive_data(received) == Result::error, "invalid size ignored");
        data.size = 2;
        port.send_data(data);
        check(poll(&peer, 1, 0) == 0, "data sent after failure");
    }
    pollfd peer{master, POLLIN, 0};
    check(poll(&peer, 1, 500) == 1 && (peer.revents & POLLHUP), "slave descriptor leaked");
    close(master);
}

void check_stalled_peer() {
    const int master = open_master();
    serial_port port;
    check(port.open_port(ptsname(master), B115200), "open failed");
    // Do not drain the PTY. Once its queue fills, a write must fail closed.
    serial_gimbal_data data;
    data.size = sizeof(data.rawData);
    for (int i = 0; i < 100000; ++i) port.send_data(data);
    serial_recive_data received;
    check(port.receive_data(received) == Result::error, "stalled peer ignored");
    close(master);
}
} // namespace

int main() {
    check_input();
    check_output_and_close();
    check_stalled_peer();
}
