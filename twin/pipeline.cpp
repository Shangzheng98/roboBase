// One-way batch interface. The front ends see only rendered pixels.
// Simulation labels go directly to the report, never into either detector.
#include "scene.hpp"
#include "fit.hpp"
#include "legacy/legacy.hpp"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <iostream>
#include <iomanip>
#include <stdexcept>
#include <string>

namespace {
using namespace twin;

struct Shot {
    std::vector<Pose> bodies;
    int pillar = -1;
    double illumination = 1;
    int blur = 0;
};
constexpr int frames = 96;

Shot makeShot(const std::string& name, int frame, double rpm, double travel) {
    const double u = frame / double(frames-1);
    const double x = (u - .5)*travel;
    const double y = 12*(travel/104)*std::sin(CV_PI*2*u);
    const double w = rpm * 2*CV_PI / 60 / fps;
    const double yaw = .44 + w*frame;
    Shot shot;
    if (name == "cross") {
        // Separate lanes keep even the diagonals of the two chassis apart.
        shot.bodies = {{x,-38,yaw},{-x,38,-.26-.72*w*frame}};
        return shot;
    }
    Pose p{x,y,yaw};
    if (name == "spin") p = {0,0,yaw};
    else if (name == "reverse") p.yaw = .44 + w*std::min(frame, frames-frame);
    else if (name == "cover") {
        if (frame >= 18 && frame <= 39) shot.pillar = cvRound(320 + x*3 + (frame-28)*10);
        if (frame >= 57 && frame <= 75) shot.pillar = cvRound(320 + x*3 - (frame-66)*11);
    } else if (name == "light") {
        const double severity = .5-.5*std::cos(4*CV_PI*u);
        shot.illumination = 1-.75*severity;
        shot.blur = cvRound(19*severity) | 1;
    } else if (name != "travel") throw std::invalid_argument("Unknown scenario");
    shot.bodies.push_back(p);
    return shot;
}

std::string encode(const cv::Mat& image) {
    std::vector<uchar> bytes;
    if (!cv::imencode(".jpg",image,bytes,{cv::IMWRITE_JPEG_QUALITY,83}))
        throw std::runtime_error("Preview encoding failed");
    const char table[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string result;
    result.reserve(4*((bytes.size()+2)/3));
    for (std::size_t i=0;i<bytes.size();i+=3) {
        const unsigned v=(bytes[i]<<16) | (i+1<bytes.size()?bytes[i+1]<<8:0)
                                         | (i+2<bytes.size()?bytes[i+2]:0);
        result += table[v>>18];
        result += table[(v>>12)&63];
        result += i+1<bytes.size()?table[(v>>6)&63]:'=';
        result += i+2<bytes.size()?table[v&63]:'=';
    }
    return result;
}

template<class T,class F>
void array(const T& items, F emit) {
    bool first=true;
    std::cout << '[';
    for(const auto& item:items) {
        if(!first) std::cout << ',';
        first=false;
        emit(item);
    }
    std::cout << ']';
}
template<class T>
void points(const T& pts) {
    array(pts,[](const auto& p){ std::cout << '[' << p.x << ',' << p.y << ']'; });
}

void run(const std::string& scenario, int rpm, int travel) {
    legacy::Detector classic(true);
    ai::Model model(PANEL_PATH);
    std::cout << std::setprecision(9);
    for(int i=0;i<frames;++i) {
        const Shot shot=makeShot(scenario,i,rpm,travel);
        const Render sample=render(shot.bodies,shot.pillar,shot.illumination,shot.blur);
        const auto old=classic.detect(sample.bgr);
        const auto boxes=model.detect(sample.bgr,true);
        const auto vehicles=fit(sample.bgr,boxes);
        std::cout << "{\"old\":";
        points(old.points);
        const auto roi=old.roi;
        std::cout << ",\"roi\":[" << roi.x << ',' << roi.y << ',' << roi.width << ',' << roi.height << "],\"boxes\":";
        array(boxes,[](const ai::Detection& det) {
            const auto b=det.box;
            std::cout << '[' << b.x << ',' << b.y << ',' << b.width << ',' << b.height << ',' << det.score << ']';
        });
        std::cout << ",\"fits\":";
        array(vehicles,[](const Fit& v){
            std::cout << '[' << v.pose.x << ',' << v.pose.y << ',' << v.pose.yaw << ',' << v.residual << ',';
            array(v.measured,[](const Corners& c){points(c);});
            std::cout << ']';
        });
        std::cout << ",\"truth\":";
        std::size_t idx=0;
        array(shot.bodies,[&](const Pose& p){
            std::cout << '[' << p.x << ',' << p.y << ',' << p.yaw << ',' << sample.visible.at(idx++) << ']';
        });
        std::cout << ",\"light\":" << shot.illumination << ",\"blur\":" << shot.blur
                  << ",\"pillar\":" << shot.pillar << ",\"jpg\":\"" << encode(sample.bgr) << "\"}\n";
        if(!std::cout) throw std::runtime_error("Cannot write simulation stream");
    }
}

void check() {
    const Pose p{0,0,0};
    const auto pts=corners(p,0);
    if(pts[0].x!=284 || pts[1].x!=356 || std::abs((pts[0].y+pts[2].y)*.5-223.5)>1e-9)
        throw std::runtime_error("Projection failed");
    const cv::Mat dark=cv::Mat::zeros(height,width,CV_8UC3);
    ai::Model model(PANEL_PATH);
    if(!fit(dark,model.detect(dark,true)).empty()) throw std::runtime_error("Blank frame hallucination");
    const auto image=render({p},-1,1,0);
    if(image.bgr.size()!=cv::Size(width,height) || !(image.visible.at(0)&1))
        throw std::runtime_error("Missing front");
    const auto rotated=render({{0,0,quarter}},-1,1,0);
    if (rotated.visible.at(0)!=8 || cv::norm(rotated.bgr,image.bgr,cv::NORM_INF)!=0)
        throw std::runtime_error("Material IDs must not leak through rotational symmetry");
    const auto covered=render({p},320,1,0);
    if (covered.visible.at(0)) throw std::runtime_error("Hidden reference face");
    const auto matches=fit(image.bgr,model.detect(image.bgr,true));
    if(matches.empty() || std::hypot(matches[0].pose.x,matches[0].pose.y)>5)
        throw std::runtime_error("Front plate fit");
    std::cout << "OpenCV " << CV_VERSION << ", geometry and pixel pipeline OK\n";
}
int integer(const std::string& arg, int limit) {
    std::size_t used=0;
    const int n=std::stoi(arg,&used);
    if(used!=arg.size() || n<0 || n>limit) throw std::invalid_argument("Invalid motion range");
    return n;
}
}
int main(int argc,char** argv) {
    try {
        cv::setNumThreads(2);
        if(argc==2 && std::string(argv[1])=="--check") check();
        else if(argc==4) run(argv[1],integer(argv[2],90),integer(argv[3],108));
        else throw std::invalid_argument("Use python3 twin/lab.py --help to generate a report");
    } catch(const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
