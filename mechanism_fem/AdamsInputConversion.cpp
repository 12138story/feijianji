#include "FourBarInput.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace mech {
namespace {
using Mat3 = std::array<std::array<double,3>,3>;
Mat3 multiply(const Mat3& a, const Mat3& b) {
    Mat3 c{};
    for (int i=0;i<3;++i) for (int j=0;j<3;++j)
        for (int k=0;k<3;++k) c[i][j] += a[i][k]*b[k][j];
    return c;
}
Mat3 rz(double t) {
    const double c=std::cos(t),s=std::sin(t);
    return {{{c,-s,0},{s,c,0},{0,0,1}}};
}
Mat3 rx(double t) {
    const double c=std::cos(t),s=std::sin(t);
    return {{{1,0,0},{0,c,-s},{0,s,c}}};
}
void finite(double value) {
    if (!std::isfinite(value)) throw std::invalid_argument("输入含 NaN 或无穷数");
}
} // namespace

// 第一层原始 Adams 属性 -> 第二层 SI 平面机构输入。
FourBarParameters convertAdamsInput(const AdamsFourBarInput& raw) {
    FourBarParameters p;
    const double radians = std::acos(-1.0)/180.0;
    const double plane = raw.jointsMm[0][2];
    for (const auto& point : raw.jointsMm) {
        for (double x : point) finite(x);
        if (std::abs(point[2]-plane)>1e-7)
            throw std::invalid_argument("目前只支持平行全局 XY 的平面四杆：铰点 Z 不一致");
    }
    p.ox=raw.jointsMm[0][0]*.001; p.oy=raw.jointsMm[0][1]*.001;
    p.px=raw.jointsMm[1][0]*.001; p.py=raw.jointsMm[1][1]*.001;
    p.qx=raw.jointsMm[2][0]*.001; p.qy=raw.jointsMm[2][1]*.001;
    p.rx=raw.jointsMm[3][0]*.001; p.ry=raw.jointsMm[3][1]*.001;
    const int first[]={0,1,3},second[]={1,2,2};
    for (int i=0;i<3;++i) {
        const auto& body=raw.bodies[i];
        finite(body.massKg);
        for (double x : body.cgGlobalMm) finite(x);
        for (double x : body.euler313Deg) finite(x);
        for (double x : body.principalKgMm2) {
            finite(x);
            if (x<0) throw std::invalid_argument("主惯量不能为负");
        }
        const auto& ip=body.principalKgMm2;
        const double sum=ip[0]+ip[1]+ip[2];
        if (2*std::max({ip[0],ip[1],ip[2]})>sum+1e-8*std::max(1.0,sum))
            throw std::invalid_argument("质心主惯量不满足三角不等式，请检查单位和惯量参考点");
        if (std::abs(body.cgGlobalMm[2]-plane)>1e-7)
            throw std::invalid_argument("质心必须位于当前 XY 运动平面内");
        const auto& a=raw.jointsMm[first[i]];
        const auto& b=raw.jointsMm[second[i]];
        const double dx=b[0]-a[0],dy=b[1]-a[1],length=std::hypot(dx,dy);
        if (length<=1e-9) throw std::invalid_argument("存在零杆长");
        const double gx=body.cgGlobalMm[0]-a[0],gy=body.cgGlobalMm[1]-a[1];
        p.cgLocal[i] = {(gx*dx+gy*dy)/length*.001,(-gx*dy+gy*dx)/length*.001};
        p.mass[i]=body.massKg;
        // Adams REULER 3-1-3：C=Rz(a) Rx(b) Rz(c)。
        // Jglobal=C diag(IP) C^T；只取 global zz，kg mm² -> kg m²。
        const auto& e=body.euler313Deg;
        const Mat3 c=multiply(multiply(rz(e[0]*radians),rx(e[1]*radians)),rz(e[2]*radians));
        for (int k=0;k<3;++k) p.inertia[i]+=c[2][k]*c[2][k]*ip[k]*1e-6;
    }
    for (double g : raw.gravityMmS2) finite(g);
    if (std::abs(raw.gravityMmS2[2])>1e-9)
        throw std::invalid_argument("平面模型不能表示 Z 向重力");
    p.gx=raw.gravityMmS2[0]*.001; p.gy=raw.gravityMmS2[1]*.001;
    p.startTime=raw.startTime; p.duration=raw.duration; p.intervals=raw.intervals;
    p.young=raw.youngPa; p.area=raw.areaM2; p.beamInertia=raw.beamInertiaM4;
    if (!raw.driveDeg) throw std::invalid_argument("未提供驱动角位移及其导数");
    p.drive=[law=raw.driveDeg,radians](double time) {
        const DriveMotion d=law(time);
        return DriveMotion{d.angle*radians,d.velocity*radians,d.acceleration*radians};
    };
    for (const auto& load : raw.loads) {
        if (!load.law) throw std::invalid_argument("外载缺少时间函数");
        FourBarAppliedLoad converted=load;
        for (double& x : converted.point) x*=.001;
        converted.law=[law=load.law](double time) {
            const auto f=law(time);
            return AppliedForce{f.x,f.y,f.torque*.001};
        };
        p.loads.push_back(converted);
    }
    p.sourceModel=raw.sourceModel; p.sourceSha256=raw.sourceSha256;
    p.driveDescription=raw.driveDescription; p.samplingSource=raw.samplingSource;
    p.hasAdamsRaw=true; p.adamsRaw=raw;
    validateFourBarParameters(p);
    return p;
}

void validateFourBarParameters(const FourBarParameters& p) {
    for (double x : {p.ox,p.oy,p.px,p.py,p.qx,p.qy,p.rx,p.ry,p.gx,p.gy,p.startTime,p.duration})
        finite(x);
    if (p.duration<=0 || p.intervals<1 || p.intervals>1000000 || !p.drive)
        throw std::invalid_argument("时间范围、输出间隔数或驱动无效");
    for (int i=0;i<3;++i) {
        for (double x : {p.mass[i],p.inertia[i],p.cgLocal[i][0],p.cgLocal[i][1],
                          p.young[i],p.area[i],p.beamInertia[i]}) finite(x);
        if (p.mass[i]<=0 || p.inertia[i]<0 || p.young[i]<=0 || p.area[i]<=0 || p.beamInertia[i]<=0)
            throw std::invalid_argument("质量、惯量或梁属性无效");
    }
    for (const auto& load : p.loads) {
        if (load.body<0 || load.body>2 || !load.law)
            throw std::invalid_argument("外载构件编号或函数无效");
        for (double x : load.point) finite(x);
    }
    const auto first=p.drive(p.startTime);
    for (double x : {first.angle,first.velocity,first.acceleration}) finite(x);
    if (std::abs(first.angle)>1e-10)
        throw std::invalid_argument("驱动初始角位移必须为零；请把初始角写入四铰点坐标");
    // 用同一运动学生成器验证初始几何及装配分支。
    (void)makeFourBarPose(p,0);
}
} // namespace mech
