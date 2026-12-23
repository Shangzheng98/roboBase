#include "report.hpp"
#include "demo/scene.hpp"
#include "import/yolo.hpp"
#include <opencv2/videoio.hpp>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <memory>
#include <stdexcept>

namespace fs = std::filesystem;
namespace {
using Clock = std::chrono::steady_clock;
struct Options {
    fs::path input, yolo, out = "roboBase3.html";
    bool red = true;
    int start = 0, frames = 600, size = 640, classId = -1;
    float confidence = 0.5f;
};

int number(const std::string &s, int lo, int hi) {
    size_t used = 0;
    const int n = std::stoi(s, &used);
    if (used != s.size() || n < lo || n > hi)
        throw std::runtime_error("Out of range: " + s);
    return n;
}

Options parse(int argc, char **argv) {
    Options opt;
    bool custom = false;
    for (int i = 1; i < argc; ++i) {
        const std::string key(argv[i]);
        if (key == "--help" || key == "-h") {
            std::cout << R"(roboBase 3.0  /  VT Robogrinder
  roboBase3 [--input local.mp4] [--out report.html] [--color red|blue]
            [--start 0] [--frames 600]
            [--yolo detector.onnx [--size 640] [--class -1] [--confidence 0.5]]
Without input, replay the 144-frame synthetic demo. Starts are zero-based.
Use a fresh output filename. See studio/README.md for the ONNX contract.
)";
            std::exit(0);
        }
        if (++i == argc) throw std::runtime_error("Missing value for " + key);
        const std::string s(argv[i]);
        if (s.empty()) throw std::runtime_error("Empty value for " + key);
        if (key == "--input") opt.input = s;
        else if (key == "--out") opt.out = s;
        else if (key == "--start") opt.start = number(s, 0, 100000000);
        else if (key == "--frames") opt.frames = number(s, 1, 600);
        else if (key == "--color") {
            if (s != "red" && s != "blue") throw std::runtime_error("Use --color red or blue");
            opt.red = s == "red";
        } else if (key == "--yolo") opt.yolo = s;
        else if (key == "--size") { opt.size = number(s, 1, 4096); custom = true; }
        else if (key == "--class") { opt.classId = number(s, -1, 100000); custom = true; }
        else if (key == "--confidence") {
            custom = true;
            size_t used = 0;
            opt.confidence = std::stof(s, &used);
            if (used != s.size() || !(opt.confidence >= 0 && opt.confidence <= 1))
                throw std::runtime_error("Confidence must be between 0 and 1");
        } else throw std::runtime_error("Unknown option: " + key);
    }
    if (custom && opt.yolo.empty()) throw std::runtime_error("Model options require --yolo");
    if (opt.out.extension() != ".html") throw std::runtime_error("Use a .html output filename");
    if (fs::exists(opt.out)) throw std::runtime_error("Output already exists. Choose another --out");
    return opt;
}

void run(const Options &opt) {
    const bool synthetic = opt.input.empty();
    cv::VideoCapture capture;
    double fps = 24;
    if (!synthetic) {
        if (!fs::is_regular_file(opt.input) || !capture.open(fs::absolute(opt.input).string()))
            throw std::runtime_error("Cannot decode local video: " + opt.input.string());
        fps = capture.get(cv::CAP_PROP_FPS);
        if (!(fps > 0 && fps <= 1000)) throw std::runtime_error("Invalid video frame rate");
    }
    auto read = [&](int index, cv::Mat &img) {
        if (!synthetic) return capture.read(img);
        if (index >= 144) return false;
        img = demo::frame(index, opt.red);
        return true;
    };
    // Pre-roll the stateful 2020 detector so slices reproduce a continuous run.
    legacy::Detector legacy(opt.red);
    cv::Mat bgr;
    cv::Size original;
    for (int i = 0; i <= opt.start; ++i) {
        if (!read(i, bgr)) throw std::runtime_error("Cannot read first requested frame");
        if (i == 0) original = bgr.size();
        if (bgr.size() != original || bgr.type() != CV_8UC3)
            throw std::runtime_error("Expected a constant-size BGR video");
        if (i < opt.start) legacy.detect(bgr);
    }
    const bool builtin = opt.yolo.empty();
    std::unique_ptr<ai::Model> panel;
    std::unique_ptr<imported::Yolo> yolo;
    if (builtin)
        panel = std::make_unique<ai::Model>((fs::path(STUDIO_ASSETS) / "ai/panel.onnx").string());
    else
        yolo = std::make_unique<imported::Yolo>(opt.yolo.string(), opt.size, opt.classId, opt.confidence);
    auto predict = [&] { return builtin ? panel->detect(bgr, opt.red) : yolo->detect(bgr); };

    // Warm up separately so timing excludes lazy setup and the legacy crop starts fresh.
    legacy::Detector(opt.red).detect(bgr);
    predict();
    studio::Clip clip{synthetic ? "VT–03" : opt.input.filename().string(),
                      builtin ? "PanelNet" : opt.yolo.filename().string(),
                      synthetic, opt.red, builtin, opt.start, fps, bgr.size(),
                      opt.size, opt.classId, opt.confidence};
    const fs::path tmp = opt.out.string() + ".partial";
    if (fs::exists(tmp) || fs::is_symlink(tmp)) throw std::runtime_error("Temporary output exists");
    int count = 0, oldHits = 0, aiHits = 0, differences = 0;
    bool truncated = false;
    try {
        studio::Report report(tmp, clip);
        for (;;) {
            if (bgr.size() != clip.size || bgr.type() != CV_8UC3)
                throw std::runtime_error("Expected a constant-size BGR video");
            const auto start = Clock::now();
            const auto old = legacy.detect(bgr);
            const auto mid = Clock::now();
            const auto boxes = predict();
            const auto end = Clock::now();
            using Ms = std::chrono::duration<double, std::milli>;
            report.append(bgr, old, boxes, Ms(mid - start).count(), Ms(end - mid).count());
            oldHits += !old.points.empty();
            aiHits += !boxes.empty();
            differences += old.points.empty() != boxes.empty();
            ++count;
            if (count == opt.frames) {
                truncated = synthetic ? opt.start + count < 144 : capture.grab();
                break;
            }
            if (!read(opt.start + count, bgr)) break;
        }
        report.finish(truncated);
        fs::rename(tmp, opt.out);
    } catch (...) {
        std::error_code ignored;
        fs::remove(tmp, ignored);
        throw;
    }
    std::cout << "VT Robogrinder  /  roboBase 3.0\n"
              << count << " frames | 2020: " << oldHits << " | AI: " << aiHits
              << " | one-sided: " << differences << "\n";
    if (truncated) std::cout << "Next segment: --start " << opt.start + count << "\n";
    std::cout << "Open " << fs::absolute(opt.out).string() << "\n";
}
}

int main(int argc, char **argv) {
    try {
        cv::setNumThreads(2);
        run(parse(argc, argv));
    } catch (const std::exception &e) {
        std::cerr << "roboBase3: " << e.what() << "\n";
        return 1;
    }
    return 0;
}
