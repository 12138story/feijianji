#include "AdamsProjectAdapter.h"
#include "AdamsMotionExpression.h"

#include <array>
#include <cmath>
#include <iomanip>
#include <map>
#include <sstream>
#include <stdexcept>

namespace mech {
namespace {
using Matrix=std::array<std::array<double,3>,3>;
using Vector=std::array<double,3>;
Matrix multiply(const Matrix& a,const Matrix& b){
    Matrix c{};for(int i=0;i<3;++i)for(int j=0;j<3;++j)for(int k=0;k<3;++k)c[i][j]+=a[i][k]*b[k][j];return c;
}
Matrix orientation(adams::Euler313 e){
    const double k=std::acos(-1.0)/180;
    auto z=[](double t)->Matrix{return {{{std::cos(t),-std::sin(t),0},{std::sin(t),std::cos(t),0},{0,0,1}}};};
    const double t=e.BETA*k;
    const Matrix x={{{1,0,0},{0,std::cos(t),-std::sin(t)},{0,std::sin(t),std::cos(t)}}};
    return multiply(multiply(z(e.ALPHA*k),x),z(e.GAMMA*k));
}
Vector location(const adams::Part& part,const adams::Marker& marker){
    const auto c=orientation(part.REULER);
    Vector v={part.QG.X,part.QG.Y,part.QG.Z},local={marker.QP.X,marker.QP.Y,marker.QP.Z};
    for(int i=0;i<3;++i)for(int j=0;j<3;++j)v[i]+=c[i][j]*local[j];return v;
}
std::array<double,3> euler(const Matrix& c){
    const double s=std::hypot(c[2][0],c[2][1]),deg=180/std::acos(-1.0);
    if(s<1e-12)return {std::atan2(c[1][0],c[0][0])*deg,c[2][2]<0?180.0:0.0,0};
    return {std::atan2(c[0][2],-c[1][2])*deg,std::atan2(s,c[2][2])*deg,std::atan2(c[2][0],c[2][1])*deg};
}
} // namespace

// 仅供求解器使用的内部接口。参数工程本身不换算、不替换用户的 Adams 属性。
AdamsFourBarInput prepareAdamsModel(const adams::Model& m,const adams::SimulationSettings& settings){
    if(m.UNITS.FORCE!="NEWTON" || m.UNITS.MASS!="KILOGRAM" || m.UNITS.LENGTH!="MILLIMETER" || m.UNITS.TIME!="SECOND")
        throw std::invalid_argument("当前四杆后端要求 Adams 单位为 NEWTON/KILOGRAM/MILLIMETER/SECOND");
    // 运动学能力边界：通用输入允许多连杆；当前运行器只接受单驱动四杆闭环。
    if(m.PARTS.size()!=4 || m.JOINTS.size()!=4 || m.MOTIONS.size()!=1)
        throw std::invalid_argument("输入已接收多连杆模型，但四杆解析校核仅适用于4构件4转动副1驱动");
    for(const auto& e:m.JOINTS) if(!m.MARKERS.count(e.second.I)||!m.MARKERS.count(e.second.J))
        throw std::invalid_argument("连接引用了不存在的标记");
    for(const auto& e:m.MARKERS) if(!m.PARTS.count(e.second.PART))
        throw std::invalid_argument("标记引用了不存在的构件");
    for(const auto& e:m.MOTIONS) if(!m.JOINTS.count(e.second.JOINT))
        throw std::invalid_argument("驱动引用了不存在的连接");
    const auto& motion=m.MOTIONS.begin()->second;
    const auto& driven=m.JOINTS.at(motion.JOINT);
    const auto& crank=m.PARTS.at(m.MARKERS.at(driven.I).PART);
    const auto& ground=m.PARTS.at(m.MARKERS.at(driven.J).PART);
    if(crank.GROUND || !ground.GROUND)throw std::invalid_argument("四杆驱动的I侧须为活动构件，J侧须为机架");
    auto otherJoint=[&](int part,int excluded)->const adams::Joint& {
        const adams::Joint* result=nullptr;
        for(const auto& entry:m.JOINTS){const auto& j=entry.second;
            if(j.ID==excluded)continue;
            if(m.MARKERS.at(j.I).PART==part || m.MARKERS.at(j.J).PART==part){
                if(result)throw std::invalid_argument("当前四杆后端不支持分支连接");result=&j;
            }
        }
        if(!result)throw std::invalid_argument("四杆连接不闭合");return *result;
    };
    auto otherPart=[&](const adams::Joint& j,int part)->const adams::Part& {
        const int i=m.MARKERS.at(j.I).PART,k=m.MARKERS.at(j.J).PART;
        return m.PARTS.at(i==part?k:i);
    };
    const auto& pj=otherJoint(crank.ID,driven.ID);
    const auto& rod=otherPart(pj,crank.ID);
    const auto& qj=otherJoint(rod.ID,pj.ID);
    const auto& rocker=otherPart(qj,rod.ID);
    const auto& rj=otherJoint(rocker.ID,qj.ID);
    if(otherPart(rj,rocker.ID).ID!=ground.ID || rod.ID==ground.ID || rocker.ID==crank.ID)
        throw std::invalid_argument("不是单闭环四杆拓扑");
    const adams::Part* parts[]={&ground,&crank,&rod,&rocker};
    std::map<int,const adams::Part*> bodies;
    for(const auto* p:parts)if(p->ID<=0 || !bodies.emplace(p->ID,p).second)
        throw std::invalid_argument("PART 编号重复或无效");
    if(!ground.GROUND || crank.GROUND || rod.GROUND || rocker.GROUND)
        throw std::invalid_argument("GROUND 定义不符合平面四杆拓扑");
    std::map<int,const adams::Marker*> marks;
    for(const auto& entry:m.MARKERS) {
        const auto* marker=&entry.second;
        if(marker->ID!=entry.first || !bodies.count(marker->PART)) throw std::invalid_argument("标记所属构件不存在或编号不一致");
        marks.emplace(entry.first,marker);
    }
    auto global=[&](const adams::Marker& marker){return location(*bodies.at(marker.PART),marker);};
    AdamsFourBarInput raw;
    const adams::Joint* joints[]={&driven,&pj,&qj,&rj};
    std::map<int,bool> jointIds;
    for(int n=0;n<4;++n){
        const auto& j=*joints[n];
        if(j.ID<=0 || !jointIds.emplace(j.ID,true).second || j.TYPE!="REVOLUTE" || !marks.count(j.I) || !marks.count(j.J))
            throw std::invalid_argument("JOINT 定义无效或不是转动副");
        const auto& i=*marks.at(j.I);const auto& k=*marks.at(j.J);
        const auto a=global(i),b=global(k);
        const auto ci=multiply(orientation(bodies.at(i.PART)->REULER),orientation(i.REULER));
        const auto cj=multiply(orientation(bodies.at(k.PART)->REULER),orientation(k.REULER));
        for(int axis=0;axis<3;++axis){
            if(std::abs(a[axis]-b[axis])>1e-6)throw std::invalid_argument("同一 JOINT 两侧 MARKER 初始位置不重合");
        }
        // 当前后端的转动轴必须沿全局 Z；两标记 Z 轴同向，保留 I/J 符号。
        if(std::hypot(ci[0][2],ci[1][2])>1e-8 || std::hypot(cj[0][2],cj[1][2])>1e-8 || ci[2][2]*cj[2][2]<0)
            throw std::invalid_argument("当前后端只支持沿全局 Z 的同向转动副标记轴");
        raw.jointsMm[n]=a;
    }
    for(int n=0;n<3;++n){
        const auto& body=*parts[n+1];
        for(double x : {body.QG.X,body.QG.Y,body.QG.Z,body.REULER.ALPHA,body.REULER.BETA,body.REULER.GAMMA})
            if(!std::isfinite(x))throw std::invalid_argument("PART 姿态含非有限值");
        if(!marks.count(body.CM) || marks.at(body.CM)->PART!=body.ID)throw std::invalid_argument("PART/CM 未引用自身的质心 MARKER");
        const auto& marker=*marks.at(body.CM);
        raw.youngPa[n]=body.youngPa;
        raw.areaM2[n]=body.areaM2;
        raw.beamInertiaM4[n]=body.beamInertiaM4;
        raw.bodies[n].massKg=body.MASS;
        raw.bodies[n].cgGlobalMm=global(marker);
        raw.bodies[n].principalKgMm2={body.IP.IXX,body.IP.IYY,body.IP.IZZ};
        raw.bodies[n].euler313Deg=euler(multiply(orientation(body.REULER),orientation(marker.REULER)));
    }
    if(motion.TYPE!="ROTATIONAL" || motion.JOINT!=driven.ID)
        throw std::invalid_argument("当前驱动必须是 JOINT_1 上的 ROTATIONAL MOTION");
    raw.gravityMmS2={m.ACCGRAV.IGRAV,m.ACCGRAV.JGRAV,m.ACCGRAV.KGRAV};
    raw.startTime=settings.START_TIME;raw.duration=settings.END_TIME-settings.START_TIME;raw.intervals=settings.NUMBER_OF_STEPS;
    // MOTION 正方向采用 I 相对于 J 的转动，方向沿 J 标记 Z 轴。
    const auto& reference=*marks.at(driven.J);
    const double sign=multiply(orientation(bodies.at(reference.PART)->REULER),orientation(reference.REULER))[2][2];
    raw.driveDescription=motion.FUNCTION;
    raw.driveDeg=[formula=motion.FUNCTION,sign](double t){
        auto d=evaluateAdamsMotion(formula,t);return DriveMotion{sign*d.angle,sign*d.velocity,sign*d.acceleration};
    };
    raw.sourceModel="AdamsParameters / ModelParameters.cpp (fourbar_01 初始配置)";
    // 可编辑配置不沿用原 bin 的哈希，避免修改输入后产生错误来源声明。
    raw.sourceSha256="";
    raw.samplingSource="AdamsParameters / SimulationSettings.cpp";
    raw.nativeModelText=serializeAdamsModel(m);
    return raw;
}

std::string serializeAdamsModel(const adams::Model& m){
    std::ostringstream s;s<<std::setprecision(17);
    s<<"! Current editable AdamsParameters model; original values and native units\nUNITS/\n, FORCE = "<<m.UNITS.FORCE
     <<"\n, MASS = "<<m.UNITS.MASS<<"\n, LENGTH = "<<m.UNITS.LENGTH<<"\n, TIME = "<<m.UNITS.TIME<<'\n';
    for(const auto& entry:m.PARTS){
        const auto* p=&entry.second;
        s<<"! "<<p->NAME<<"\nPART/"<<p->ID<<'\n';
        if(p->GROUND)s<<", GROUND\n";
        else s<<", MASS = "<<p->MASS<<"\n, CM = "<<p->CM<<"\n, IP = "<<p->IP.IXX<<", "<<p->IP.IYY<<", "<<p->IP.IZZ<<'\n';
        s<<", QG = "<<p->QG.X<<", "<<p->QG.Y<<", "<<p->QG.Z
         <<"\n, REULER = "<<p->REULER.ALPHA<<"D, "<<p->REULER.BETA<<"D, "<<p->REULER.GAMMA<<"D\n";
    }
    for(const auto& entry:m.MARKERS){const auto* k=&entry.second;
        s<<"MARKER/"<<k->ID<<"\n, PART = "<<k->PART<<"\n, QP = "<<k->QP.X<<", "<<k->QP.Y<<", "<<k->QP.Z
         <<"\n, REULER = "<<k->REULER.ALPHA<<"D, "<<k->REULER.BETA<<"D, "<<k->REULER.GAMMA<<"D\n";
    }
    int extraId=m.JOINTS.rbegin()->first;
    for(const auto& entry:m.JOINTS){const auto* j=&entry.second;
        s<<"! "<<m.jointName(j->ID)<<'\n';
        for(int k:j->extra)
            s<<"JOINT/"<<++extraId<<"\n, REVOLUTE\n, I = "<<j->I<<"\n, J = "<<k<<'\n';
        s<<"JOINT/"<<j->ID<<"\n, "<<j->TYPE<<"\n, I = "<<j->I<<"\n, J = "<<j->J<<'\n';
    }
    for(const auto& entry:m.MOTIONS){const auto& motion=entry.second;
        s<<"MOTION/"<<motion.ID<<"\n, "<<motion.TYPE<<"\n, JOINT = "<<motion.JOINT<<"\n, FUNCTION = "<<motion.FUNCTION<<'\n';
    }
    s<<"ACCGRAV/\n, IGRAV = "<<m.ACCGRAV.IGRAV<<"\n, JGRAV = "<<m.ACCGRAV.JGRAV<<"\n, KGRAV = "<<m.ACCGRAV.KGRAV<<"\nEND\n";
    return s.str();
}
} // namespace mech
