#include "FourBarInput.h"
#include "Analysis.h"
#include "AdamsProjectAdapter.h"
#include "AdamsMotionExpression.h"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace mech {
namespace {
void check(double actual,double expected,double tolerance,const char* label) {
    if (!std::isfinite(actual) || std::abs(actual-expected)>tolerance)
        throw std::runtime_error(std::string("输入转换校核失败：")+label);
}
template<class F> void rejected(F operation,const char* label) {
    try { operation(); }
    catch (const std::invalid_argument&) { return; }
    throw std::runtime_error(std::string("应拒绝无效输入：")+label);
}
FourBarPose atTime(const FourBarParameters& p,double t) {
    auto c=p;
    c.intervals=1;
    c.duration=t-c.startTime;
    return makeFourBarPose(c,1);
}

// 用独立牛顿-欧拉平衡核查新增偏心质量、非匀速驱动和外载后的反力。
void balance(const FourBarParameters& p,int sample) {
    const auto pose=makeFourBarPose(p,sample);
    const ElementRegistry registry;
    const auto result=analyze(pose.model,registry);
    const int connections[3][2]={{101,103},{103,104},{104,102}};
    const size_t ports[3][2]={{0,0},{1,0},{1,0}};
    const int nodes[3][2]={{1,2},{3,4},{5,6}};
    for (int i=0;i<3;++i) {
        const auto& body=pose.model.rigidBodyLoads[i];
        double fx=body.mass*p.gx,fy=body.mass*p.gy,moment=0;
        for (int j=0;j<2;++j) {
            const double x=reactionValue(result.reactions,connections[i][j],ports[i][j],Dof::Ux);
            const double y=reactionValue(result.reactions,connections[i][j],ports[i][j],Dof::Uy);
            const auto& node=pose.model.nodes.at(nodes[i][j]);
            fx+=x; fy+=y;
            moment+=(node.x-body.cgX)*y-(node.y-body.cgY)*x;
        }
        if (i==0) moment+=reactionValue(result.reactions,105,0,Dof::Rz);
        for (const auto& load : pose.model.loads) if (load.part==i+1) {
            const auto& node=pose.model.nodes.at(load.node);
            if (load.dof==Dof::Ux) {fx+=load.value; moment-=(node.y-body.cgY)*load.value;}
            if (load.dof==Dof::Uy) {fy+=load.value; moment+=(node.x-body.cgX)*load.value;}
            if (load.dof==Dof::Rz) moment+=load.value;
        }
        check(fx,body.mass*body.accelerationX,2e-8,"逐构件 X 平衡");
        check(fy,body.mass*body.accelerationY,2e-8,"逐构件 Y 平衡");
        check(moment,body.inertiaZ*body.angularAcceleration,2e-9,"逐构件质心矩平衡");
    }
}
} // namespace

void runFourBarInputChecks() {
    // 原生具名工程：保持 PART/CM/MARKER 归属，驱动只写一条函数。
    const auto model=adams::makeModel();
    const auto settings=adams::makeSimulationSettings();
    auto extended=model;
    extended.addPart("附加杆",false,.01,{0,0,0},{1,1,1},{0,0,0});
    check(static_cast<double>(extended.PARTS.size()),5,0,"新增构件无需改数据类型");
    rejected([&]{prepareAdamsModel(extended,settings);},"多连杆禁止误用四杆运动学");
    const auto native=prepareAdamsModel(model,settings);
    check(native.jointsMm[1][0],50,1e-13,"JOINT_2 标记位置");
    check(native.bodies[1].principalKgMm2[2],.5123578613,1e-15,"原始 IZZ 未替换");
    auto expression=evaluateAdamsMotion("60.0d * time",1.25);
    check(expression.angle,75,1e-12,"Adams d 后缀");
    check(expression.velocity,60,1e-12,"表达式一阶导数");
    expression=evaluateAdamsMotion("20d*time+5d*time**2",1.7);
    check(expression.angle,48.45,1e-12,"非匀速原生表达式");
    check(expression.velocity,37,1e-12,"非匀速表达式导数");
    check(expression.acceleration,10,1e-12,"非匀速表达式二阶导数");
    expression=evaluateAdamsMotion("10d*SIN(2*PI*time)",.25);
    check(expression.angle,10,1e-12,"SIN 表达式");
    check(expression.acceleration,-40*std::acos(-1.0)*std::acos(-1.0),1e-10,"SIN 二阶导数");
    rejected([&]{evaluateAdamsMotion("STEP(time,0,0,1,1)",0);},"未实现的 Adams 函数须显式拒绝");
    auto wrong=model;
    wrong.joint("P").J=999;
    rejected([&]{prepareAdamsModel(wrong,settings);},"不存在的关节标记");
    wrong=model;wrong.MARKERS.at(wrong.joint("P").J).QP.X+=1;
    rejected([&]{prepareAdamsModel(wrong,settings);},"关节两侧位置不重合");
    wrong=model;wrong.part("连杆").CM=wrong.part("曲柄").CM;
    rejected([&]{prepareAdamsModel(wrong,settings);},"CM 指向其他部件");
    // 同一物理机构的 PART 参考系旋转 90 度：局部标记随之重写。
    auto framed=model;
    framed.part("曲柄").QG={10,20,0};
    framed.part("曲柄").REULER={90,0,0};
    framed.MARKERS.at(framed.joint("O").I).QP={-20,10,0};
    framed.MARKERS.at(framed.joint("P").I).QP={-20,-40,0};
    framed.MARKERS.at(framed.part("曲柄").CM).QP={-20,-15,0};
    const auto frameInput=prepareAdamsModel(framed,settings);
    check(frameInput.jointsMm[0][0],0,1e-12,"PART 局部标记自动定位");
    check(frameInput.jointsMm[1][0],50,1e-12,"PART 参考系旋转");
    check(frameInput.bodies[0].cgGlobalMm[0],25,1e-12,"CM 局部坐标组合");
    check(convertAdamsInput(frameInput).inertia[0],6.462994495e-6,1e-16,"PART 与 CM 主轴组合");
    const auto raw=makeAdams01Input();
    const auto p=convertAdamsInput(raw);
    check(p.px,.05,1e-16,"mm->m");
    check(p.inertia[0],6.462994495e-6,1e-17,"曲柄主轴旋转");
    check(p.inertia[1],68.1999668e-6,1e-16,"连杆主轴旋转，不是局部 Izz");
    check(p.inertia[2],22.26931957e-6,1e-16,"摇杆主轴旋转");
    check(p.cgLocal[1][1],0,1e-15,"质心局部坐标");
    auto axes=raw;
    axes.bodies[0].principalKgMm2={2,3,4};
    axes.bodies[0].euler313Deg={0,0,0};
    check(convertAdamsInput(axes).inertia[0],4e-6,1e-17,"惯量单位转换及单位方向");
    axes.bodies[0].euler313Deg={0,90,0};
    check(convertAdamsInput(axes).inertia[0],3e-6,1e-17,"90 度主轴置换");
    axes.bodies[0].euler313Deg={17,45,30};
    // C 的第三行=(sin(beta)sin(gamma),sin(beta)cos(gamma),cos(beta))。
    check(convertAdamsInput(axes).inertia[0],3.375e-6,1e-17,"一般主轴混合");

    // 初始曲柄任意方向、倾斜机架和平移；全局方向同时旋转。
    auto moved=raw;
    const double angle=127*std::acos(-1.0)/180,c=std::cos(angle),s=std::sin(angle);
    for (auto& point : moved.jointsMm) {
        const double x=point[0],y=point[1];
        point[0]=c*x-s*y+350; point[1]=s*x+c*y-210; point[2]=25;
    }
    for (auto& body : moved.bodies) {
        const double x=body.cgGlobalMm[0],y=body.cgGlobalMm[1];
        body.cgGlobalMm={c*x-s*y+350,s*x+c*y-210,25};
        body.euler313Deg[0]+=127;
    }
    moved.gravityMmS2={9806.65*s,-9806.65*c,0};
    const auto transformed=convertAdamsInput(moved);
    for (int sample : {0,17,60,120}) {
        const auto a=makeFourBarPose(p,sample),b=makeFourBarPose(transformed,sample);
        for (int i=0;i<6;++i) {
            check(b.nodes[i].x,c*a.nodes[i].x-s*a.nodes[i].y+.35,1e-12,"旋转平移后的 X");
            check(b.nodes[i].y,s*a.nodes[i].x+c*a.nodes[i].y-.21,1e-12,"旋转平移后的 Y");
        }
        balance(transformed,sample);
    }
    auto timed=raw;
    timed.startTime=2;
    timed.driveDeg=[](double t){return DriveMotion{60*(t-2),60,0};};
    const auto shifted=convertAdamsInput(timed);
    check(makeFourBarPose(shifted,1).time,2.05,1e-14,"非零开始时间");
    check(makeFourBarPose(shifted,1).nodes[3].x,makeFourBarPose(p,1).nodes[3].x,1e-13,"时间原点");

    auto dynamic=raw;
    dynamic.bodies[0].cgGlobalMm={27,3,0};
    dynamic.bodies[1].cgGlobalMm={91,46,0};
    dynamic.bodies[2].cgGlobalMm={145,43,0};
    dynamic.driveDeg=[](double t){return DriveMotion{20*t+5*t*t,20+10*t,10};};
    dynamic.loads.push_back({1,{35,8},false,[](double t){return AppliedForce{1+t,-2,50};}});
    dynamic.loads.push_back({2,{20,-6},true,[](double){return AppliedForce{-.4,.7,-20};}});
    const auto d=convertAdamsInput(dynamic);
    check(d.loads[0].point[1],.008,1e-16,"外载作用点单位");
    check(d.loads[0].law(0).torque,.05,1e-16,"N mm->N m");
    const double t=1.7,h=1e-4;
    const auto minus=atTime(d,t-h),current=atTime(d,t),plus=atTime(d,t+h);
    for (int i=0;i<6;++i) {
        const auto& a=minus.nodes[i]; const auto& b=current.nodes[i]; const auto& e=plus.nodes[i];
        check((e.x-a.x)/(2*h),b.vx,3e-9,"非匀速节点速度");
        check((e.y-a.y)/(2*h),b.vy,3e-9,"非匀速节点速度 Y");
        check((e.x-2*b.x+a.x)/(h*h),b.ax,2e-8,"非匀速节点加速度");
        check((e.y-2*b.y+a.y)/(h*h),b.ay,2e-8,"非匀速节点加速度 Y");
        check((e.omega-a.omega)/(2*h),b.alpha,3e-8,"非匀速角加速度");
    }
    for (int i=0;i<3;++i) {
        const auto& a=minus.model.rigidBodyLoads[i];
        const auto& b=current.model.rigidBodyLoads[i];
        const auto& e=plus.model.rigidBodyLoads[i];
        check((e.cgX-2*b.cgX+a.cgX)/(h*h),b.accelerationX,3e-8,"偏心质心加速度 X");
        check((e.cgY-2*b.cgY+a.cgY)/(h*h),b.accelerationY,3e-8,"偏心质心加速度 Y");
    }
    for (int sample : {0,11,37,80,120}) balance(d,sample);
    auto bad=raw;
    bad.jointsMm[2][2]=1;
    rejected([&]{convertAdamsInput(bad);},"非平面铰点");
    bad=raw; bad.bodies[0].massKg=-1;
    rejected([&]{convertAdamsInput(bad);},"负质量");
    bad=raw; bad.bodies[1].euler313Deg[1]=std::numeric_limits<double>::quiet_NaN();
    rejected([&]{convertAdamsInput(bad);},"非有限角度");
    bad=raw; bad.driveDeg=[](double){return DriveMotion{1,0,0};};
    rejected([&]{convertAdamsInput(bad);},"非零驱动初始位移");
    bad=raw; bad.bodies[0].principalKgMm2={100,1,1};
    rejected([&]{convertAdamsInput(bad);},"不可能的质心惯量");
    bad=raw; bad.loads.push_back({3,{0,0},false,[](double){return AppliedForce{};}});
    rejected([&]{convertAdamsInput(bad);},"错误外载构件编号");
    {
        const auto value=makeFourBarParameters();
        balance(value,0); balance(value,value.intervals);
    }
    std::cout << u8"输入校核通过：单位及惯量主轴转换、倾斜平移机架、装配分支、非零起始时间、\n"
                 u8"偏心质心、非匀速运动微分、全局/随体外载、逐构件牛顿-欧拉平衡及无效输入拒绝。\n";
}
} // namespace mech
