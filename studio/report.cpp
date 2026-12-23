#include "report.hpp"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <stdexcept>

namespace studio {
namespace {
// JSON is inserted into a script element. A filename must not terminate it.
std::string quotedText(const std::string &value) {
    std::string result{"\""};
    static constexpr char hex[] = "0123456789abcdef";
    for (unsigned char c : value) {
        if (c < 32 || c == '"' || c == '\\' || c == '<' || c == '>' || c == '&') {
            result += "\\u00";
            result += hex[c >> 4];
            result += hex[c & 15];
        } else result += c;
    }
    return result + '"';
}

std::string jpeg64(const cv::Mat &bgr) {
    cv::Mat show = bgr;
    const double scale = std::min(960.0 / bgr.cols, 720.0 / bgr.rows);
    if (scale < 1) cv::resize(bgr, show, {}, scale, scale, cv::INTER_AREA);
    std::vector<uchar> buf;
    if (!cv::imencode(".jpg", show, buf, {cv::IMWRITE_JPEG_QUALITY, 90}))
        throw std::runtime_error("Cannot encode preview");
    constexpr char alphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string data;
    data.reserve(4 * ((buf.size() + 2) / 3));
    for (size_t i = 0; i < buf.size(); i += 3) {
        const unsigned bits = (buf[i] << 16) |
            (i + 1 < buf.size() ? buf[i+1] << 8 : 0) |
            (i + 2 < buf.size() ? buf[i+2] : 0);
        data += alphabet[bits >> 18];
        data += alphabet[(bits >> 12) & 63];
        data += i + 1 < buf.size() ? alphabet[(bits >> 6) & 63] : '=';
        data += i + 2 < buf.size() ? alphabet[bits & 63] : '=';
    }
    return data;
}

void copyAsset(std::ostream &out, const char *name) {
    std::ifstream input(std::filesystem::path(STUDIO_ASSETS) / "viewer" / name, std::ios::binary);
    if (!input) throw std::runtime_error(std::string("Missing viewer asset: ") + name);
    out << input.rdbuf();
}
}

Report::Report(const std::filesystem::path &path, const Clip &clip) {
    out_.exceptions(std::ios::failbit | std::ios::badbit);
    out_.open(path, std::ios::binary);
    copyAsset(out_, "header.html");
    out_ << "<style>\n";
    copyAsset(out_, "styles.css");
    out_ << "</style></head>\n";
    copyAsset(out_, "body.html");
    out_ << "\n<script type=\"application/json\" id=\"clip\">\n"
         << std::boolalpha << std::setprecision(9)
         << "{\"title\":" << quotedText(clip.title) << ",\"model\":" << quotedText(clip.model)
         << ",\"demo\":" << clip.demo << ",\"red\":" << clip.red << ",\"builtin\":" << clip.builtin
         << ",\"opencv\":" << quotedText(CV_VERSION) << ",\"start\":" << clip.start
         << ",\"fps\":" << clip.fps << ",\"width\":" << clip.size.width
         << ",\"height\":" << clip.size.height;
    if (!clip.builtin)
        out_ << ",\"yolo\":{\"size\":" << clip.yoloSize << ",\"classId\":" << clip.yoloClass
             << ",\"confidence\":" << clip.yoloConfidence << '}';
    out_ << ",\"frames\":[\n";
}

void Report::append(const cv::Mat &bgr, const legacy::Result &old,
                    const std::vector<ai::Detection> &detections, double oldMs, double aiMs) {
    if (!first_) out_ << ",\n";
    first_ = false;
    out_ << "{\"ms\":[" << oldMs << ',' << aiMs << "],\"roi\":[" << old.roi.x << ','
         << old.roi.y << ',' << old.roi.width << ',' << old.roi.height << "],\"points\":[";
    for (size_t i = 0; i < old.points.size(); ++i) {
        const auto &point = old.points[i];
        if (i) out_ << ',';
        out_ << '[' << point.x << ',' << point.y << ']';
    }
    out_ << "],\"ai\":[";
    for (size_t i = 0; i < detections.size(); ++i) {
        const auto &d = detections[i];
        if (i) out_ << ',';
        out_ << '[' << d.box.x << ',' << d.box.y << ',' << d.box.width << ',' << d.box.height
             << ',' << d.score << ']';
    }
    out_ << "],\"jpg\":\"" << jpeg64(bgr) << "\"}";
}

void Report::finish(bool truncated) {
    out_ << "],\"truncated\":" << truncated << "}\n</script>\n<script>\n";
    copyAsset(out_, "player.js");
    out_ << "\n</script></body></html>\n";
    out_.close();
}
}
