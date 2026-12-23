#pragma once

#include "ai/model.hpp"
#include "legacy/legacy.hpp"
#include <filesystem>
#include <fstream>
#include <string>

namespace studio {
struct Clip {
    std::string title, model;
    bool demo, red, builtin;
    int start;
    double fps;
    cv::Size size;
    int yoloSize, yoloClass;
    float yoloConfidence;
};

// Each HTML document contains one preview and both sets of results per frame.
class Report {
public:
    Report(const std::filesystem::path &path, const Clip &clip);
    void append(const cv::Mat &bgr, const legacy::Result &old,
                const std::vector<ai::Detection> &detections, double oldMs, double aiMs);
    void finish(bool truncated);
private:
    std::ofstream out_;
    bool first_ = true;
};
}
