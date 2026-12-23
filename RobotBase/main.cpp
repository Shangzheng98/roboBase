#include "Calibration.h"
#include <cstdio>
#include <cstring>
#include <exception>

#ifdef ROBOBASE_HARDWARE
#include "ThreadManagement/Thread_management.h"
#include <atomic>
#include <csignal>

namespace {
std::atomic<bool> interrupted{false};
static_assert(std::atomic<bool>::is_always_lock_free, "Signal handler requires lock-free atomics");
void onSignal(int) {
    interrupted.store(true, std::memory_order_relaxed);
}
}
#endif

static void usage(FILE *out) {
    std::fputs("Usage: RobotBase [--check [config.json] | --welcome | --help]\n", out);
#ifdef ROBOBASE_HARDWARE
    std::fputs("       RobotBase [--config FILE] [--serial DEVICE]\n", out);
#endif
}

int main(int argc, char *argv[]) {
    // The original VT Robogrinder welcome page, 2020-02-22 (d2adc55).
    printf("+----------------------------+\n");
    printf("|                            |\n");
    printf("|                            |\n");
    printf("|        VT Robogrinder      |\n");
    printf("|                            |\n");
    printf("|                            |\n");
    printf("+----------------------------+\n");

    if (argc == 2 && std::strcmp(argv[1], "--welcome") == 0) return 0;
    if (argc == 2 && std::strcmp(argv[1], "--help") == 0) {
        usage(stdout);
        return 0;
    }

    const char *config = "config.json";
    try {
        if (argc >= 2 && argc <= 3 && std::strcmp(argv[1], "--check") == 0) {
            if (argc == 3) config = argv[2];
            readCalibration(config);
            std::printf("OpenCV %s | calibration OK: %s\n", CV_VERSION, config);
            return 0;
        }

#ifdef ROBOBASE_HARDWARE
        const char *port = "/dev/ttyUSB0";
        for (int i = 1; i < argc; i += 2) {
            if (i + 1 < argc && std::strcmp(argv[i], "--config") == 0) config = argv[i + 1];
            else if (i + 1 < argc && std::strcmp(argv[i], "--serial") == 0) port = argv[i + 1];
            else {
                usage(stderr);
                return 2;
            }
        }
        const auto calibration = readCalibration(config);
        std::signal(SIGINT, onSignal);
        std::signal(SIGTERM, onSignal);
        ThreadManagement management;
        return management.run(calibration, port, interrupted) ? 0 : 1;
#else
        std::fputs("Offline build. No Galaxy SDK linked.\n", stderr);
        usage(stderr);
        return 2;
#endif
    } catch (const std::exception &e) {
        std::fprintf(stderr, "RobotBase: %s\n", e.what());
        return 1;
    }
}
