//
// Created by jsz on 3/8/20.
//

#include "serial_port.h"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

serial_port::~serial_port() {
    if (fd_ >= 0) {
        ::close(fd_);
    }
}

bool serial_port::open_port(const char *name, speed_t baudrate) {
    std::lock_guard<std::mutex> lock(io_mutex_);
    if (fd_ >= 0 || !name) return false;

    const int fd = ::open(name, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) return false;

    termios settings{};
    if (tcgetattr(fd, &settings) != 0) {
        ::close(fd);
        return false;
    }

    cfmakeraw(&settings);
    settings.c_iflag &= ~static_cast<tcflag_t>(IXOFF | IXANY);
    settings.c_cflag &= ~(CSTOPB | CRTSCTS);
    settings.c_cflag |= CLOCAL | CREAD;
    if (cfsetispeed(&settings, baudrate) != 0 ||
        cfsetospeed(&settings, baudrate) != 0 ||
        tcsetattr(fd, TCSANOW, &settings) != 0) {
        ::close(fd);
        return false;
    }

    fd_ = fd;
    return true;
}

void serial_port::send_data(const serial_gimbal_data &data) {
    std::lock_guard<std::mutex> lock(io_mutex_);
    if (fd_ < 0 || failed_) return;
    // Never retry a partial packet or replace the descriptor under the reader.
    const auto size = static_cast<std::size_t>(data.size);
    if (data.size <= 0 || size > sizeof(data.rawData) ||
        ::write(fd_, data.rawData, size) != data.size) {
        failed_ = true;
    }
}

serial_port::ReadResult serial_port::receive_data(serial_recive_data &data) {
    data = {};
    std::unique_lock<std::mutex> lock(io_mutex_);
    if (fd_ < 0 || failed_) return ReadResult::error;

    pollfd input{fd_, POLLIN, 0};
    lock.unlock();
    const int ready = ::poll(&input, 1, 100);
    const int poll_error = errno;
    lock.lock();
    if (failed_) return ReadResult::error;
    if (ready == 0) {
        used_ = 0;  // Discard a truncated packet after a full idle interval.
        return ReadResult::timeout;
    }
    if (ready < 0 && poll_error == EINTR) return ReadResult::timeout;
    if (ready < 0 || (input.revents & (POLLERR | POLLHUP | POLLNVAL))) {
        failed_ = true;
        return ReadResult::error;
    }

    auto *bytes = pending_.rawData;
    const auto n = ::read(fd_, bytes + used_, sizeof(pending_.rawData) - used_);
    if (n < 0 && (errno == EAGAIN || errno == EINTR)) return ReadResult::timeout;
    if (n <= 0) {
        failed_ = true;
        return ReadResult::error;
    }
    used_ += static_cast<std::size_t>(n);

    // Keep a split header for the next read. Never flush a queued second packet.
    while (used_ && (static_cast<uint8_t>(bytes[0]) != pending_.head ||
                     (used_ >= 2 && static_cast<uint8_t>(bytes[1]) != pending_.id))) {
        --used_;
        std::memmove(bytes, bytes + 1, used_);
    }
    if (used_ != sizeof(pending_.rawData)) return ReadResult::timeout;

    data = pending_;
    used_ = 0;
    return ReadResult::frame;
}
