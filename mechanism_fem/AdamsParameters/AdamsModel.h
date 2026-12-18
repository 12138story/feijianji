#pragma once
#include <string>
#include <vector>
#include <map>
#include <stdexcept>

namespace adams {
// 字段名沿用 Adams .adm；长度 mm、质量 kg、时间 s、角度 deg。
struct XYZ { double X=0, Y=0, Z=0; };
struct Euler313 { double ALPHA=0, BETA=0, GAMMA=0; };
struct PrincipalInertia { double IXX=0, IYY=0, IZZ=0; }; // kg mm²，PART/IP
struct Units {
    std::string FORCE="NEWTON", MASS="KILOGRAM", LENGTH="MILLIMETER", TIME="SECOND";
};
struct Part {
    int ID=0;
    std::string NAME;
    bool GROUND=false;
    double MASS=0;           // kg
    int CM=0;                // 质心 MARKER 编号
    PrincipalInertia IP;      // 绕 CM 主轴的惯量，保留原始三项
    XYZ QG;                  // 部件参考系初始位置，mm
    Euler313 REULER;          // 部件参考系初始方向，deg

    // 梁网格采用 SI 单位，截面惯性矩与刚体质量惯量 IP 分开输入。
    int segments=1;           // 分段数
    double youngPa=2e11;      // 杨氏模量，Pa
    double areaM2=1e-4;       // 截面积，m²
    double beamInertiaM4=1e-8; // 平面弯曲截面惯性矩，m⁴
};
struct Marker {
    int ID=0, PART=0;
    XYZ QP;                  // 相对于所属 PART 参考系的位置，mm
    Euler313 REULER;          // 相对于所属 PART 参考系的方向，deg
};
struct Joint {
    int ID=0;
    std::string TYPE="REVOLUTE";
    int I=0,J=0;             // I、J 侧 MARKER 编号
    std::vector<int> extra;  // 同一铰链其余构件的 MARKER 编号，按添加顺序保存
};
struct Motion {
    int ID=1;
    std::string TYPE="ROTATIONAL";
    int JOINT=1;
    std::string FUNCTION;    // Adams 形式，例如 60.0d * time
};
struct Gravity { double IGRAV=0,JGRAV=0,KGRAV=0; }; // mm/s²

// 任意数量对象的模型图；用户用名称引用，内部编号仅用于 Adams 导出。
struct LoadPoint { double time,fx,fy,torque; };
struct Load {
    std::string name,part;
    XYZ point;
    bool bodyFrame=false;
    std::vector<LoadPoint> history;
};
struct Model {
    std::vector<Load> loads;
    Units UNITS;
    std::map<int,Part> PARTS;
    std::map<int,Marker> MARKERS;
    std::map<int,Joint> JOINTS;
    std::map<int,Motion> MOTIONS;
    std::map<std::string,int> partNames, jointNames;
    Gravity ACCGRAV;

    Part& part(const std::string& name) { return PARTS.at(partNames.at(name)); }
    Joint& joint(const std::string& name) { return JOINTS.at(jointNames.at(name)); }
    Part& addPart(const std::string& name,bool fixed,double mass,
                  XYZ center,PrincipalInertia inertia,Euler313 principalAxes) {
        if(name.empty() || partNames.count(name)) throw std::invalid_argument("构件名称为空或重复："+name);
        const int id=static_cast<int>(PARTS.size())+1;
        Part value;value.ID=id;value.NAME=name;value.GROUND=fixed;value.MASS=mass;value.IP=inertia;
        if(!fixed){
            const int cm=static_cast<int>(MARKERS.size())+1;
            Marker marker;marker.ID=cm;marker.PART=id;marker.QP=center;marker.REULER=principalAxes;
            MARKERS.emplace(cm,marker);value.CM=cm;
        }
        partNames.emplace(name,id);
        return PARTS.emplace(id,value).first->second;
    }
    Joint& addRevolute(const std::string& name,const std::string& sideI,XYZ pointI,
                       const std::string& sideJ,XYZ pointJ) {
        if(name.empty() || jointNames.count(name)) throw std::invalid_argument("连接名称为空或重复："+name);
        const int iPart=partNames.at(sideI),jPart=partNames.at(sideJ);
        if(iPart==jPart) throw std::invalid_argument("连接两侧不能是同一构件");
        const int i=static_cast<int>(MARKERS.size())+1;
        Marker a;a.ID=i;a.PART=iPart;a.QP=pointI;
        Marker b;b.ID=i+1;b.PART=jPart;b.QP=pointJ;
        MARKERS.emplace(i,a);MARKERS.emplace(i+1,b);
        const int id=static_cast<int>(JOINTS.size())+1;
        Joint j;j.ID=id;j.I=i;j.J=i+1;jointNames.emplace(name,id);
        return JOINTS.emplace(id,j).first->second;
    }
    // 在已有铰链上增加一个构件端口，坐标相对该构件参考系，单位 mm。
    void addPort(const std::string& jointName,const std::string& partName,XYZ local) {
        Joint& j=joint(jointName);
        const int pid=partNames.at(partName);
        auto checkPort=[&](int markerId) {
            if(MARKERS.at(markerId).PART==pid)
                throw std::invalid_argument("铰链 "+jointName+" 已包含构件 "+partName);
        };
        checkPort(j.I);
        checkPort(j.J);
        for(int id : j.extra) checkPort(id);

        const int id=MARKERS.rbegin()->first+1;
        MARKERS.emplace(id,Marker{id,pid,local,{}});
        j.extra.push_back(id);
    }
    std::string jointName(int id) const {
        for(const auto& entry : jointNames)
            if(entry.second==id) return entry.first;
        throw std::out_of_range("未知连接编号："+std::to_string(id));
    }
    Motion& addMotion(const std::string& jointName,const std::string& function) {
        Motion m;m.ID=static_cast<int>(MOTIONS.size())+1;m.JOINT=jointNames.at(jointName);m.FUNCTION=function;
        return MOTIONS.emplace(m.ID,m).first->second;
    }
};
struct SimulationSettings {
    double START_TIME=0, END_TIME=6;
    int NUMBER_OF_STEPS=120; // 输出间隔，不是积分器内部步数
};
Model makeModel();
SimulationSettings makeSimulationSettings();
} // namespace adams
