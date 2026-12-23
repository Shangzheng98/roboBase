#include "scene.hpp"

#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <initializer_list>

namespace demo {
namespace {
using cv::Mat;
using cv::Point;
using cv::Scalar;

const Scalar black(12, 8, 6), steel(75, 53, 35), silver(181, 154, 130),
             aqua(251, 203, 62), white(255, 252, 209);

// All parts of the rover share the same local coordinates.
struct Canvas {
    Mat &image;
    Point origin;
    void panel(std::initializer_list<Point> points, Scalar color) const {
        const Point *polygon = points.begin();
        const int size = static_cast<int>(points.size());
        cv::fillPoly(image, &polygon, &size, 1, color, cv::LINE_AA, 0, origin);
    }
    void line(Point a, Point b, Scalar color, int width = 1) const {
        cv::line(image, a + origin, b + origin, color, width, cv::LINE_AA);
    }
    void oval(Point p, int rx, int ry, Scalar color, int width = -1) const {
        cv::ellipse(image, p + origin, {rx, ry}, 0, 0, 360, color, width, cv::LINE_AA);
    }
};

Mat arena() {
    Mat image(480, 640, CV_8UC3);
    Canvas c{image, {}};
    cv::RNG rng(2020);
    for (int y = 0; y < image.rows; ++y) {
        auto *row = image.ptr<cv::Vec3b>(y);
        for (int x = 0; x < image.cols; ++x) {
            double u = (x - 320) / 320., v = (y - 177) / 110.;
            double light = y < 246 ? 75 * std::exp(-.55*u*u - v*v)
                                   : 70 * std::exp(-.018*(y - 245)) +
                                       13 * std::exp(-.00036*(y - 300)*(y - 300)) * std::abs(u);
            row[x] = cv::Vec3b(11 + light, 7 + .57*light, 5 + .23*light);
        }
    }
    // Distant trusses, paired banks of stadium lights and scattered spectators.
    for (int side : {-1, 1}) {
        int x = 320 + side*215;
        c.line({x, 56}, {x, 224}, {48, 31, 20}, 16);
        for (int y = 60; y < 209; y += 18)
            c.line({x - 9, y}, {x + 8, y + 17}, {68, 48, 24}, 2);
        for (int i = -3; i <= 3; ++i) {
            Point p{x + i*12, 62 + side*i};
            c.oval(p, 6, 9, {158, 111, 47});
            c.oval(p, 5, 5, white);
        }
        c.panel({{x-34,71},{x+34,71},{x+55-side*105,220},{x-67-side*105,220}}, {52,35,15});
        c.line({320 + 320*side, 112}, {320, 151}, {179, 109, 37}, 3);
        c.line({320 + 320*side, 194}, {320, 215}, {95, 68, 41}, 2);
    }
    for (int i = 0; i < 240; ++i) {
        int x = rng.uniform(0, 640);
        int y = rng.uniform(140, 195) + (320 - std::abs(x-320))/18;
        c.oval({x,y}, 1, 1, Scalar(159,130,93)*rng.uniform(.2,1.));
    }
    c.line({0,224}, {639,224}, {44,32,18}, 27);
    for (int i = 0; i < 640; i += 42)
        c.line({i,231}, {i+36,231}, {205,152,74}, 3);
    cv::GaussianBlur(image, image, {}, 2.7);
    // Court seams converge towards a low vanishing point.
    for (int i = -5; i <= 5; ++i)
        c.line({320+25*i,247}, {320+147*i,480}, {19,15,11});
    for (int y : {266, 290, 328, 389, 466})
        c.line({0,y}, {639,y}, {19,15,11});
    for (int side : {-1, 1}) {
        c.line({320+side*120,248}, {320+side*397,480}, {95,72,40}, 3);
        c.line({320+side*140,248}, {320+side*422,480}, {46,35,25});
    }
    // Stadium glow diffuses across the stands.
    for (int y=0; y<240; ++y) {
        auto *row = image.ptr<cv::Vec3b>(y);
        for (int x=0; x<image.cols; ++x) {
            double dx = (std::abs(x-320)-215)/65., dy = (y-62)/29.;
            double light = 54*std::exp(-dx*dx-dy*dy);
            row[x] += cv::Vec3b(light, .69*light, 0);
        }
    }
    return image;
}

void ground(Canvas c, bool red) {
    // The wheels cast an elliptical shadow. Lamps reflect on the polished floor.
    for (int y = 270; y < c.image.rows; ++y) {
        auto *row = c.image.ptr<cv::Vec3b>(y);
        double v = (y - 325 - c.origin.y)/41.;
        double reflect = std::exp(-.00055*(y-389)*(y-389))*(.83+.17*std::sin(5.6*y));
        for (int x = 0; x < c.image.cols; ++x) {
            int local = x - c.origin.x;
            double u = (local - 308)/214.;
            double shadow = 1.-.94*std::min(1., std::exp(3.-3.*(u*u+v*v)));
            double lamp = (std::abs(local-354)-48)/19.;
            double light = 17*reflect*std::exp(-lamp*lamp);
            row[x] = row[x]*shadow + (red ? cv::Vec3b(0, 0, light) : cv::Vec3b(light, light*.58, 0));
        }
    }
    Mat floor = c.image.rowRange(250, c.image.rows);
    cv::GaussianBlur(floor, floor, {7,7}, 1.7);
    if (!red) {
        // In blue light the floor and its reflections share one cool tint.
        for (int y = 0; y < floor.rows; ++y) {
            auto *row = floor.ptr<cv::Vec3b>(y);
            for (int x = 0; x < floor.cols; ++x)
                row[x][2] = cvRound(row[x][0] * .35);
        }
    }
}

void wheel(Canvas c, int x, int y, double turn) {
    c.origin += Point(x,y);
    c.oval({17, 43}, 47, 6, {7,5,4});
    c.oval({30,0}, 26, 45, {50,34,21});
    c.panel({{0,-45},{30,-45},{30,45},{0,45}}, {50,34,21});
    for (int i = 0; i < 16; ++i) {
        double angle = turn + i*CV_PI/8;
        if (std::cos(angle) < 0) continue;
        int dx = cvRound(24*std::cos(angle)), dy = cvRound(42*std::sin(angle));
        c.line({dx,dy-3}, {dx+29,dy+4}, {41,25,19}, 8);
        c.line({dx-7,dy-6}, {dx+28,dy+1}, {66,49,36}, 2);
    }
    c.oval({}, 27, 46, steel);
    cv::ellipse(c.image, c.origin, {27,46}, 0, 185, 274, {154,115,73}, 1, cv::LINE_AA);
    c.oval({}, 25, 44, {40,29,23});
    c.oval({}, 21, 35, {70,52,40});
    c.oval({}, 19, 33, {24,18,12});
    for (int i = 0; i < 8; ++i) {
        double a = turn + i*CV_PI/4;
        int dx = cvRound(16*std::cos(a)), dy = cvRound(29*std::sin(a));
        c.line({}, {dx,dy}, steel, 5);
        c.oval({dx,dy}, 1, 2, silver);
    }
    c.oval({}, 10, 17, black);
    c.oval({}, 8, 14, {175,125,43}, 2);
    c.oval({}, 4, 7, silver);
    c.oval({-1,-2}, 2, 3, white);
}

void sensor(Canvas c) {
    c.line({254,144}, {231,73}, steel, 3);
    c.line({254,144}, {231,73}, black, 1);
    c.line({232,75}, {236,87}, aqua, 2);
    c.panel({{256,153},{361,153},{374,193},{239,193}}, black);
    for (int i=0; i<3; ++i)
        c.line({287,165+6*i}, {358,165+6*i}, steel, 2);
    c.panel({{226,117},{257,103},{359,103},{394,121},{387,154},{372,163},{265,163},{226,143}}, steel);
    c.panel({{226,117},{257,103},{359,103},{377,112},{271,115},{258,127}}, silver);
    c.panel({{226,117},{258,127},{265,163},{226,143}}, {52,38,27});
    for (int i=0; i<4; ++i)
        c.line({232+6*i,125+2*i}, {233+6*i,141+2*i}, black, 2);
    c.panel({{258,127},{270,114},{378,111},{394,121},{388,153},{372,164},{265,163}}, {84,61,47});
    c.panel({{267,129},{277,119},{376,116},{387,124},{381,148},{371,156},{273,156}}, black);
    c.line({257,103},{359,103}, white);
    c.line({226,117},{257,103}, aqua);
    c.line({270,114},{378,111}, white);
    c.line({277,119},{375,116}, aqua);
    c.line({267,129},{273,156}, steel);
    c.line({387,124},{381,148}, {132,98,48});
    for (int x : {296,361}) {
        c.oval({x,137}, 16, 16, steel);
        c.oval({x,137}, 14, 14, black);
        c.oval({x,137}, 11, 11, {105,65,18});
        c.oval({x,137}, 9, 9, aqua, 2);
        c.oval({x,137}, 6, 6, black);
        c.oval({x+3,140}, 1, 1, aqua);
        c.oval({x-3,134}, 2, 2, white);
    }
    for (int i = -1; i <= 1; ++i)
        c.line({326+6*i,134},{323+6*i,141}, steel, 2);
}

void chassis(Canvas c) {
    c.panel({{145,189},{174,168},{364,165},{476,207},{468,254},{235,286},{141,261}}, black);
    c.panel({{145,188},{174,168},{365,165},{479,204},{230,211}}, steel);
    c.panel({{149,187},{176,170},{219,170},{190,190}}, silver);
    c.panel({{216,188},{235,175},{366,172},{422,195},{260,199}}, {39,29,20});
    sensor(c);
    c.panel({{145,188},{212,193},{251,212},{240,279},{144,240}}, {40,29,22});
    c.panel({{144,188},{216,193},{245,210},{228,231},{154,211}}, {157,128,102});
    c.panel({{144,188},{188,191},{167,210},{151,207}}, aqua);
    for (int i=0; i<4; ++i)
        c.line({196+i*8,197+i*2}, {186+i*8,208+i*3}, black, 3);
    c.line({158,217},{222,235}, aqua, 2);
    c.line({158,223},{222,241}, {91,61,23});
    cv::putText(c.image, "VT", c.origin+Point(192,252), cv::FONT_HERSHEY_DUPLEX | cv::FONT_ITALIC,
                .45, silver, 1, cv::LINE_AA);
    c.panel({{218,190},{408,187},{480,204},{468,225},{254,231}}, {88,66,54});
    c.panel({{219,190},{411,187},{473,202},{247,206}}, silver);
    c.panel({{271,193},{397,190},{431,199},{297,201}}, steel);
    c.line({246,206},{473,202}, white);
    c.line({370,202},{409,201}, aqua);
    for (int i=0; i<3; ++i)
        c.line({252+6*i,198},{258+6*i,202}, steel, 2);
    c.panel({{250,208},{469,205},{459,220},{264,224}}, {36,26,19});
    for (int x=300; x<404; x+=8) c.line({x,211},{x+3,218}, black, 3);
    for (int side : {-1,1}) {
        Canvas f{c.image, c.origin+Point(354,0)};
        f.panel({{side*98,221},{side*126,203},{side*142,211},{side*137,242},
                 {side*78,259},{side*66,234}}, {94,73,59});
        f.panel({{side*78,241},{side*85,227},{side*140,212},
                 {side*135,236},{side*91,250}}, {37,28,22});
        f.line({side*98,221},{side*125,204}, silver);
        f.line({side*125,204},{side*142,211}, white);
        f.line({side*137,242},{side*78,259}, steel);
        f.line({side*87,231},{side*130,219}, {133,77,30}, 7);
        f.line({side*87,231},{side*130,219}, aqua, 3);
        f.line({side*87,231},{side*130,219}, white);
        f.line({side*90,237},{side*124,227}, steel, 2);
        f.oval({side*80,247}, 2, 2, silver);
    }
}

// A soft falloff around each capsule with a thin, hot core.
void lamp(Canvas c, bool red) {
    for (int y=-33; y<=33; ++y) {
        for (int x=-16; x<=16; ++x) {
            double d = std::hypot(x, std::max(0, std::abs(y)-17));
            double halo = 230*std::exp(-std::max(d-3.,0.)*.95) + 25*std::exp(-.016*d*d);
            double core = 150*std::exp(-.18*d*d);
            auto &pixel = c.image.at<cv::Vec3b>(c.origin+Point(x,y));
            pixel += red ? cv::Vec3d(core, core, halo) : cv::Vec3d(halo, core+.23*halo, core*.65);
        }
    }
}

void badge(Canvas c, bool red) {
    c.panel({{-75,-32},{-64,-42},{66,-42},{76,-33},{70,35},{55,44},{-55,44},{-70,35}}, {24,17,13});
    c.panel({{-68,-29},{-60,-37},{60,-37},{68,-29},{63,30},{54,38},{-54,38},{-63,30}}, black);
    c.line({-60,-41},{60,-41}, {89,63,42});
    for (int s : {-1,1}) {
        c.line({s*48,-22},{s*48,22},{19,12,10}, 13);
        c.oval({s*59,-29}, 2, 2, {27,18,16});
        c.oval({s*59,29}, 2, 2, {27,18,16});
        lamp({c.image,c.origin+Point(s*48,0)},red);
    }
    cv::putText(c.image, "03", c.origin+Point(-24,11), cv::FONT_HERSHEY_DUPLEX | cv::FONT_ITALIC,
                1.1, {75,66,64}, 2, cv::LINE_AA);
}

void interference(Canvas c, int index, bool red) {
    cv::RNG rng(48);
    for (int i=0; i<20; ++i) {
        int x = rng.uniform(-34,35);
        int y = (rng.uniform(0,64)+2*index)%64-32;
        c.oval({x,y}, 1, 1, red ? Scalar(35,54,255) : Scalar(255,144,31));
    }
}

void foreground(Canvas c) {
    c.panel({{-95,480},{-34,138},{25,134},{55,161},{15,480}}, black);
    c.panel({{-95,480},{-34,138},{-16,159},{-64,480}}, {38,29,23});
    c.line({-34,138},{24,134}, steel, 4);
    c.line({-34,138},{-95,480}, steel, 3);
    for (int y=175; y<235; y+=18)
        c.line({-8,y},{35,y-13}, {42,34,27}, 7);
}
} // namespace

Mat frame(int index, bool redLights) {
    static const Mat court = arena();
    Mat image = court.clone();
    index %= 144;
    const double phase = 2*CV_PI*index/144;
    Point drift{cvRound(62*std::sin(phase)), cvRound(8*std::sin(phase*2))};
    Canvas c{image, drift};
    ground(c, redLights);
    double turn = drift.x/44.;
    wheel(c, 442,306,turn);
    chassis(c);
    wheel(c, 147,284,turn);
    wheel(c, 231,310,turn);
    Canvas front{image, drift+Point(354,266)};
    badge(front, redLights);
    // Three equal takes: clear view, drifting speckles, passing arena barrier.
    if (index >= 48 && index < 96) interference(front, index, redLights);
    if (index >= 96) foreground({image, {810-(index-96)*20, 0}});
    return image;
}
} // namespace demo
