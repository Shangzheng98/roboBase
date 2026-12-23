//
// Created by jsz on 3/8/20.
//

#ifndef SERIAL_PORT_SERIAL_PORT_H
#define SERIAL_PORT_SERIAL_PORT_H

#include "message.h"
#include <cstddef>
#include <mutex>
#include <termios.h>

class serial_port {
public:
    enum class ReadResult { frame, timeout, error };

    serial_port() = default;
    ~serial_port();
    serial_port(const serial_port &) = delete;
    serial_port &operator=(const serial_port &) = delete;

    // Open before starting the workers. Only the owner closes the descriptor,
    // after the reader and writers have joined.
    bool open_port(const char *name, speed_t baudrate);
    void send_data(const serial_gimbal_data &data);
    // A single reader polls once per call. Only 'frame' carries valid data.
    ReadResult receive_data(serial_recive_data &data);

private:
    int fd_ = -1;
    std::mutex io_mutex_;
    bool failed_ = false;
    serial_recive_data pending_;
    std::size_t used_ = 0;
};

#endif // SERIAL_PORT_SERIAL_PORT_H
