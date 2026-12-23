#include "scene.hpp"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <numeric>

namespace twin {
namespace {
using P = cv::Point2d;
using Ink = cv::Scalar;
using cv::Mat;
const Ink obsidian(14,10,8), slate(51,37,27), steel(108,82,60),
          silver(192,165,137), ice(255,251,211), cyan(250,198,66);

Mat arena() {
    Mat image(height,width,CV_8UC3);
    for (int y=0; y<height; ++y) {
        auto row=image.ptr<cv::Vec3b>(y);
        for (int x=0; x<width; ++x) {
            const double u=(x-320)/360., v=(y-100)/195.;
            double light = 24*std::exp(-u*u-v*v)+6;
            if(y<89) light=42+30*std::exp(-u*u);
            row[x]=cv::Vec3b(8+light,6+.53*light,4+.26*light);
        }
    }
    for(int x=20; x<width; x+=60)
        cv::line(image,{x,86},{x,height},{22,14,9},1,cv::LINE_AA);
    for(int y=104; y<height; y+=30)
        cv::line(image,{0,y},{width,y},{24,15,10},1,cv::LINE_AA);
    const Ink paint(44,24,13);
    for (int side : {-1,1}) {
        int x=320+side*240;
        cv::line(image,{x,85},{x,height},paint,2,cv::LINE_AA);
        cv::line(image,{x+side*12,85},{x+side*12,height},paint,1,cv::LINE_AA);
    }
    cv::ellipse(image,{320,240},{161,80},0,0,360,paint,2,cv::LINE_AA);
    cv::ellipse(image,{320,240},{151,75},0,0,360,paint,1,cv::LINE_AA);
    cv::line(image,{320,86},{320,height},paint,2,cv::LINE_AA);
    cv::RNG rng(2020);
    for(int i=0; i<260; ++i) {
        const cv::Point point{rng.uniform(0,width),rng.uniform(18,66)};
        cv::circle(image,point,1,silver*rng.uniform(.15,.86),-1);
    }
    for (int side : {-1,1}) {
        int x=320+side*212;
        cv::line(image,{x,0},{x,69},slate,14);
        for(int i=-4; i<=4; ++i) {
            cv::Point p(x+i*11,25+side*i);
            cv::circle(image,p,7,cyan*.58,-1);
            cv::circle(image,p,4,ice,-1);
        }
        cv::line(image,{320+side*320,41},{320,68},{168,106,42},2);
    }
    cv::line(image,{0,73},{width,73},slate,24);
    for(int x=0; x<width; x+=76)
        cv::line(image,{x,81},{x+68,81},cyan*.8,2);
    cv::line(image,{0,87},{width,87},{79,50,32},2);
    Mat stands=image.rowRange(0,92);
    cv::GaussianBlur(stands,stands,{13,13},2.);
    // Lens bloom in the two banks of lights, with a fainter floor reflection.
    for(int y=0; y<height; ++y) {
        auto row=image.ptr<cv::Vec3b>(y);
        for(int x=0; x<width; ++x) {
            const double d=std::abs(x-320)-212.;
            const double v=(y-25)/22.;
            const double glow=62*std::exp(-d*d/3800-v*v);
            const double sheen=6*std::exp(-d*d/1320-.00035*(y-100)*(y-100))*
                               (.82+.18*std::sin(8.*y));
            row[x]+=cv::Vec3d(glow+sheen,.56*glow+.22*sheen,.1*glow);
        }
    }
    return image;
}

// All panels, bevels and tread assemblies use the same 3-D orthographic basis.
struct Plane {
    Mat& image;
    P center;
    double angle;
    P n=normal(angle);
    P operator()(double u,double v,double z) const {
        return center+P(3*(v*n.x+u*n.y),1.5*(v*n.y-u*n.x)-std::sqrt(6.75)*z);
    }
    static cv::Point sub(P p) { return cv::Point(p*16); }
    void fill(const std::vector<P>& points, Ink color) const {
        std::vector<cv::Point> vertices;
        for(P v:points) vertices.push_back(sub(v));
        cv::fillConvexPoly(image,vertices,color,cv::LINE_AA,4);
    }
    void line(P a,P b,Ink color,int thickness=1) const {
        cv::line(image,sub(a),sub(b),color,thickness,cv::LINE_AA,4);
    }
    void oval(P p,double r,Ink color) const {
        cv::ellipse(image,sub(p),cv::Size(cvRound(r*48),cvRound(r*24)),0,0,360,color,-1,cv::LINE_AA,4);
    }
};

void wheel(Plane p) {
    auto ring=[&](double a,double depth,double r=8.5) {
        return p(r*std::sin(a),depth,-13+r*std::cos(a));
    };
    const double step=CV_PI/12, front=29., back=21.;
    for (int j=0; j<24; ++j) {
        const double a=j*step,b=a+step;
        if (std::cos((a+b)/2)*.5-std::sin(p.angle)*std::sin((a+b)/2)*.866<0) continue;
        p.fill({ring(a,back),ring(a,front),ring(b,front),ring(b,back)},
               j%2 ? Ink(29,21,14) : Ink(20,15,11));
        if(j%2==0) p.line(ring(a,back),ring(b,front),Ink(34,22,14));
    }
    if(p.n.y<=0.) return;
    for (const auto& [r,c] : std::vector<std::pair<double,Ink>>{
            {8.5,Ink(32,22,14)},{7.,obsidian},{6.2,steel},
            {5.5,slate},{4.4,obsidian},{3.1,cyan*.75},{2.2,steel},{1.4,ice}}) {
        std::vector<P> points;
        for(int i=0; i<24; ++i) points.push_back(ring(i*step,front,r));
        p.fill(points,c);
    }
}

void face(Plane p) {
    auto f=[&](double x,double z){return p(x,radius,z);};
    p.fill({f(-18,-10),f(18,-10),f(18,10),f(-18,10)},obsidian);
    p.line(f(-18,9.8),f(18,9.8),silver);
    p.line(f(-18,9),f(18,9),steel);
    p.line(f(-18,-9.6),f(18,-9.6),Ink(34,23,13));
    for(int sign : {-1,1}) {
        p.line(f(sign*17,-7),f(sign*17,7),Ink(30,19,13));
        for(int z : {-7,7}) p.line(f(sign*16,z),f(sign*16.2,z),Ink(33,22,13));
    }
    // Repeat the VT badge on every side to preserve rotational symmetry.
    const Ink badge(33,22,16);
    p.line(f(-6,2.8),f(-3,-2.8),badge,2);
    p.line(f(-3,-2.8),f(0,2.8),badge,2);
    p.line(f(1,2.8),f(6,2.8),badge,2);
    p.line(f(3.5,2.8),f(3.5,-2.8),badge,2);
}

void bevel(Plane p) {
    auto f=[&](double x,double z){return p(x,43/std::sqrt(2.),z);};
    p.fill({f(-5,-10),f(5,-10),f(5,10),f(-5,10)},steel);
    p.fill({f(-4,-8),f(4,-8),f(4,7),f(-4,7)},slate);
    p.line(f(-4.5,8),f(4.5,8),ice);
    p.line(f(-4,5),f(4,5),cyan,2);
    for(int z:{-5,-2,1}) p.line(f(-3,z),f(3,z),obsidian,2);
}

// A capsule is sampled at sub-pixel precision inside the physical endpoints.
void lamp(Mat& image,P center,double facing) {
    const double r=2.5*(.48+.52*facing);
    const double half=std::sqrt(6.75)*halfHeight;
    for (int y=cvFloor(center.y)-23;y<=cvCeil(center.y)+23;++y) {
        auto *row=image.ptr<cv::Vec3b>(y);
        for(int x=cvFloor(center.x)-10;x<=cvCeil(center.x)+10;++x) {
            const double d=std::hypot(x-center.x,std::max(0.,std::abs(y-center.y)-half+r));
            const double edge=std::max(0.,d-r);
            const double glow=240*std::exp(-1.7*edge)+17*std::exp(-.042*d*d);
            const double core=116*std::exp(-1.2*d*d/(r*r));
            row[x]+=cv::Vec3d(core,core,glow)*std::min(1.,facing*6.);
        }
    }
}

void deck(Plane p) {
    auto octagon=[&](double a,double b,double h,Ink color) {
        p.fill({p(-a,-b,h),p(-b,-a,h),p(b,-a,h),p(a,-b,h),
                p(a,b,h),p(b,a,h),p(-b,a,h),p(-a,b,h)},color);
    };
    octagon(25,18,10,silver);
    octagon(23,17,10,slate);
    octagon(21,16,10,steel);
    for(int i=0;i<4;++i){
        Plane f{p.image,p.center,p.angle+i*quarter};
        f.fill({f(8,12,10),f(13,6,10),f(19,12,10),f(19,16,10),f(16,19,10),f(12,19,10)},slate);
        f.line(f(10,12,10),f(15,17,10),steel,2);
        f.line(f(15,10,10),f(18,13,10),silver);
        for(int j=-3;j<=3;++j)
            f.line(f(j*2,17,10),f(j*2+1,20,10),obsidian,2);
        for(int sign:{-1,1}) {
            f.line(f(sign*10,22,10),f(sign*16,22,10),cyan);
            f.oval(f(sign*9,19,10),1,slate);
            f.oval(f(sign*9,19,10),.5,silver);
        }
    }
    // Low-profile panoramic camera, with concentric machined rings.
    for(int z=10;z<=14;++z) p.oval(p(0,0,z),14,z==13?steel:obsidian);
    p.oval(p(0,0,14),14,silver);
    for(int z=14;z<=20;++z) p.oval(p(0,0,z),11,z==16?cyan:slate);
    for(int i=0;i<4;++i) {
        Plane f{p.image,p.center,p.angle+i*quarter};
        if(f.n.y<=1e-6) continue;
        f.line(f(-3,11,17),f(3,11,17),obsidian,8);
        f.line(f(-1,11,17),f(1,11,17),cyan,4);
        f.line(f(-.5,11,17),f(.5,11,17),ice);
    }
    p.oval(p(0,0,20),11,silver);
    p.oval(p(0,0,20),9,steel);
    p.oval(p(0,0,20),7,obsidian);
    p.oval(p(0,0,20),5.9,cyan);
    p.oval(p(0,0,20),5,slate);
    p.oval(p(0,0,20),3,obsidian);
    p.oval(p(0,0,20)+P(-3,-2),1,ice);
}

void robot(Plane base) {
    for(int i=0;i<4;++i) {
        Plane p{base.image,base.center,base.angle+(i+.5)*quarter};
        wheel(p);
    }
    for(int i=0;i<4;++i) {
        Plane p{base.image,base.center,base.angle+i*quarter};
        if(p.n.y>1e-6) face(p);
        Plane corner{base.image,base.center,p.angle+.5*quarter};
        if(corner.n.y>1e-6) bevel(corner);
    }
    deck(base);
    for(int i=0;i<4;++i) {
        Plane p{base.image,base.center,base.angle+i*quarter};
        if(p.n.y<=1e-6) continue;
        for(int sign:{-1,1}) lamp(base.image,p(sign*halfSpan,radius,0),p.n.y);
    }
}

void pillar(Mat out) {
    out.setTo(obsidian);
    for(int x:{5,96}) cv::rectangle(out,{x,0,7,height},slate,-1);
    for(int y=-40; y<height; y+=45)
        cv::line(out,{20,y+29},{86,y},Ink(30,22,16),16,cv::LINE_AA);
}
} // namespace

Render render(const std::vector<Pose>& bodies,int shutterX,double light,int blur) {
    static const Mat background=arena();
    Render frame{background.clone(),std::vector<unsigned>(bodies.size())};
    std::vector<size_t> order(bodies.size());
    std::iota(order.begin(),order.end(),0);
    std::stable_sort(order.begin(),order.end(),[&](size_t a,size_t b){return bodies[a].y<bodies[b].y;});
    // The owner map is used only to score occlusion, never in image inference.
    cv::Mat1i owner(height,width,-1);
    const cv::Rect bounds(0,0,width,height);
    for(size_t i:order) {
        const auto c=project(bodies[i].x,bodies[i].y,-21.5);
        for(int y=std::max(0,cvRound(c.y)-66); y<std::min(height,cvRound(c.y)+66); ++y) {
            auto row=frame.bgr.ptr<cv::Vec3b>(y);
            for(int x=std::max(0,cvRound(c.x)-122); x<std::min(width,cvRound(c.x)+122); ++x) {
                const double u=(x-c.x)/96,v=(y-c.y)/48;
                row[x]*=1-.82*std::min(1.,std::exp(3.-3.5*(u*u+v*v)));
            }
        }
    }
    for(size_t i:order) {
        const Pose& body=bodies[i];
        const auto c=project(body.x,body.y);
        cv::Rect area(cvRound(c.x)-112,cvRound(c.y)-112,224,224);
        auto dst=area & bounds;
        if(dst.empty()) continue;
        Mat layer=Mat::zeros(area.size(),CV_8UC3);
        // Use the same paint order every quarter turn. Otherwise one-pixel seams
        // between adjoining faces could leak an artificial absolute orientation.
        double angle=std::fmod(body.yaw,quarter);
        if(angle<0) angle+=quarter;
        angle=std::round(angle*1.e10)/1.e10;
        if(std::abs(angle-quarter)<1.e-9) angle=0;
        robot({layer,c-P(area.tl()),angle});
        const auto crop=layer(dst-area.tl());
        Mat mask;
        cv::extractChannel(crop,mask,0);
        crop.copyTo(frame.bgr(dst),mask);
        owner(dst).setTo(int(i),mask);
    }
    if(shutterX>=0) {
        Mat post(height,108,CV_8UC3);
        pillar(post);
        cv::Rect area(shutterX-54,0,108,height);
        auto dst=area & bounds;
        if(!dst.empty()) {
            post(dst-area.tl()).copyTo(frame.bgr(dst));
            owner(dst).setTo(-1);
        }
    }
    // Both vertical bars must be front-facing and visible at all four endpoints.
    for(size_t i:order) for(int side=0;side<4;++side) {
        if(std::cos(bodies[i].yaw+side*quarter)<=1e-6) continue;
        const auto pts=corners(bodies[i],side);
        bool seen=true;
        for(cv::Point p:pts) if(!bounds.contains(p)||owner(p)!=int(i)) seen=false;
        if(seen) frame.visible[i]|=1u<<side;
    }
    if(blur>1) cv::blur(frame.bgr,frame.bgr,{blur|1,1});
    if(light!=1) frame.bgr.convertTo(frame.bgr,-1,light);
    return frame;
}
} // namespace twin
