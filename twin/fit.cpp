#include "fit.hpp"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <utility>

namespace twin {
namespace {
using Point = cv::Point2d;

// This inverse only exists on the simulated lamp mid-plane. It is not a
// generic single-camera depth estimator.
Point onPlane(Point p) {
    const auto o = project(0, 0);
    return {(p.x-o.x)/(project(1, 0).x-o.x), (p.y-o.y)/(project(0, 1).y-o.y)};
}

struct Lamp {
    Point top, bottom, ground;
};

std::vector<Lamp> lamps(const cv::Mat& image, const std::vector<ai::Detection>& boxes) {
    cv::Mat channels[3], red, labels, stats, centers;
    cv::split(image, channels);
    cv::subtract(channels[2], cv::max(channels[0], channels[1]), red);
    double peak;
    cv::minMaxLoc(red, nullptr, &peak);
    // The model provides proposals, not correspondences. Adjacent boxes can
    // overlap two distinct faces. Segment once so every lamp has a single id.
    const int count = cv::connectedComponentsWithStats(red > std::max(12., peak*.5),
                                                       labels, stats, centers);
    std::vector<Lamp> found;
    const double length = project(0, 0, -halfHeight).y - project(0, 0, halfHeight).y;
    for (int i = 1; i < count; ++i) {
        const int* s = stats.ptr<int>(i);
        const int w = s[cv::CC_STAT_WIDTH], h = s[cv::CC_STAT_HEIGHT];
        if (w < 2 || w > 24 || std::abs(h-length) > 5 ||
            s[cv::CC_STAT_AREA] < w*h*.55) continue;
        const auto x = centers.at<double>(i, 0);
        const auto y = s[cv::CC_STAT_TOP] - .5;
        const Point midpoint(x, y+h*.5);
        const bool proposed = std::any_of(boxes.begin(), boxes.end(), [&](const auto& det) {
            const cv::Rect2d b(det.box);
            constexpr double pad = 8; // Half a PanelNet output cell horizontally.
            return b.width > 0 && b.height > 0 && midpoint.x >= b.x-pad &&
                   midpoint.x <= b.x+b.width+pad && midpoint.y >= b.y-pad &&
                   midpoint.y <= b.y+b.height+pad;
        });
        if (proposed) found.push_back({{x, y}, {x, y+h}, onPlane(midpoint)});
    }
    std::sort(found.begin(), found.end(), [](const auto& a, const auto& b) {
        return a.ground.x < b.ground.x;
    });
    return found;
}

struct Panel {
    size_t left, right;
    Point center;
    double yaw;
    Corners seen;
};

bool overlap(const Panel& a, const Panel& b) {
    return a.left == b.left || a.right == b.right || a.left == b.right || a.right == b.left;
}

// A front-facing plate has left-to-right tangent (cos yaw, -sin yaw).
// Its outward normal is thus determined up to the fourfold body symmetry.
std::vector<Panel> panels(const std::vector<Lamp>& lights) {
    std::vector<Panel> out;
    for (size_t i = 0; i < lights.size(); ++i) {
        for (size_t j = i+1; j < lights.size(); ++j) {
            const auto& a = lights[i];
            const auto& b = lights[j];
            const auto d = b.ground-a.ground;
            if (d.x > 2*halfSpan+1.6) break;
            if (d.x < 4 || std::abs(cv::norm(d)-2*halfSpan) > 1.6) continue;
            const auto yaw = std::atan2(-d.y, d.x);
            const auto c = (a.ground+b.ground)*.5 - normal(yaw)*radius;
            out.push_back({i,j,c,yaw,{a.top,b.top,b.bottom,a.bottom}});
        }
    }
    return out;
}

// Closed-form planar rigid least squares on all observed lamp midpoints.
// For a second face the known local offsets are rotated by +/- 90 degrees.
Fit solve(const std::vector<Lamp>& lights, const Panel& a, const Panel* b) {
    const int side = b && b->yaw < a.yaw ? -1 : 1;
    const int count = b ? 2 : 1;
    const Panel* observations[] = {&a,b};
    std::array<Point,4> local, measured;
    Point meanQ, meanP;
    for (int k = 0; k < count; ++k) {
        const auto n = normal(k*side*quarter);
        const auto t = Point(n.y,-n.x);
        for (int j = 0; j < 2; ++j) {
            const auto& obs = *observations[k];
            const int i = 2*k+j;
            local[i] = radius*n + (j ? halfSpan : -halfSpan)*t;
            measured[i] = lights[j ? obs.right : obs.left].ground;
            meanQ += local[i]*(.5/count);
            meanP += measured[i]*(.5/count);
        }
    }
    double cosine = 0, sine = 0;
    for (int j = 0; j < 2*count; ++j) {
        const Point q = local[j]-meanQ, p = measured[j]-meanP;
        cosine += p.dot(q);
        sine += p.cross(q);
    }
    const double yaw = std::atan2(sine, cosine);
    const auto n = normal(yaw);
    const auto c = meanP - Point(n.y,-n.x)*meanQ.x - n*meanQ.y;
    Fit fit{{c.x,c.y,yaw},{},0};
    for (int k = 0; k < count; ++k) {
        const auto expected = corners(fit.pose, k*side);
        fit.measured.push_back(observations[k]->seen);
        for (size_t j = 0; j < expected.size(); ++j) {
            const Point d = expected[j] - observations[k]->seen[j];
            fit.residual += d.dot(d);
        }
    }
    fit.residual = std::sqrt(fit.residual/(4*count));
    fit.pose.yaw = std::fmod(yaw + quarter, quarter);
    return fit;
}
} // namespace

std::vector<Fit> fit(const cv::Mat& bgr, const std::vector<ai::Detection>& boxes) {
    if (boxes.empty() || bgr.type() != CV_8UC3 || bgr.size() != cv::Size(width,height))
        return {};
    const auto lights = lamps(bgr,boxes);
    // Two convex rigs can expose at most eight bars. Leave room for
    // disconnected fragments, but bound the pair search on malformed frames.
    if (lights.size() < 2 || lights.size() > 32) return {};
    const auto candidates = panels(lights);
    struct Choice { Fit value; const Panel* a; const Panel* b; };
    std::vector<Choice> choices;
    for (size_t i = 0; i < candidates.size(); ++i) {
        const auto& a = candidates[i];
        choices.push_back({solve(lights,a,nullptr), &a, nullptr});
        for (size_t j = i+1; j < candidates.size(); ++j) {
            const auto& b = candidates[j];
            if (overlap(a,b) || cv::norm(a.center-b.center) > 4 ||
                std::abs(std::abs(a.yaw-b.yaw)-quarter) > .2) continue;
            choices.push_back({solve(lights,a,&b), &a, &b});
        }
    }
    // Prefer corroboration by a second face, then lower reprojection error.
    // Never reuse a single lamp for two different estimates.
    std::stable_sort(choices.begin(), choices.end(), [](const Choice& a, const Choice& b) {
        if (bool(a.b) != bool(b.b)) return bool(a.b);
        return a.value.residual < b.value.residual;
    });
    std::vector<Fit> result;
    std::vector<bool> used(lights.size());
    for (auto& choice : choices) {
        auto& value = choice.value;
        if (value.residual > 2.5 || used[choice.a->left] || used[choice.a->right] ||
            (choice.b && (used[choice.b->left] || used[choice.b->right]))) continue;
        const bool duplicate = std::any_of(result.begin(), result.end(), [&](const Fit& f) {
            return std::hypot(value.pose.x-f.pose.x, value.pose.y-f.pose.y) < 2*radius-4;
        });
        if (duplicate) continue;
        used[choice.a->left] = used[choice.a->right] = true;
        if (choice.b) used[choice.b->left] = used[choice.b->right] = true;
        result.push_back(std::move(value));
    }
    return result;
}
} // namespace twin
