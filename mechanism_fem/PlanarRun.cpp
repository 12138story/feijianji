#include "PlanarRun.h"
#include "PlotDataExport.h"
#include "PlanarLoads.h"
#include "MatrixDiagnostics.h"
#include "AdamsProjectAdapter.h"
#include "FourBarOutput.h"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>

namespace mech {
namespace {
namespace fs=std::filesystem;
std::ofstream table(const fs::path& file,const char* header) {
    std::ofstream out;
    out.exceptions(std::ios::badbit|std::ios::failbit);
    out.open(file,std::ios::binary);
    out<<"\xef\xbb\xbf"<<std::setprecision(17)<<header;
    return out;
}

using Force=std::array<double,3>;
struct Sample {
    MeshFrame mesh;
    AnalysisResult result;
    std::map<int,Force> forces;
};

// 计算刚体运动下的节点位置、速度与加速度。弹性位移由 RV 单独给出。
FourBarNodeMotion nodeMotion(const Node& n,const BodyPose& b) {
    const double x=n.x-b.x*.001,y=n.y-b.y*.001,w=b.omega;
    return {n.id,n.part,"",n.x,n.y,b.vx*.001-w*y,b.vy*.001+w*x,
            b.ax*.001-b.alpha*y-w*w*x,b.ay*.001+b.alpha*x-w*w*y,w,b.alpha};
}

// 仅原算例的命名和端口布局使用旧制图格式。计算仍走通用约束和实际网格。
bool originalLayout(const adams::Model& m) {
    if(m.PARTS.size()!=4 || m.JOINTS.size()!=4 || m.MOTIONS.size()!=1) return false;
    const char* names[]={"O","P","Q","R"};
    const char* left[]={"曲柄","曲柄","连杆","摇杆"};
    const char* right[]={"机架","连杆","摇杆","机架"};
    for(int i=0;i<4;++i) {
        if(!m.jointNames.count(names[i])) return false;
        auto& j=m.JOINTS.at(m.jointNames.at(names[i]));
        if(!j.extra.empty() || m.PARTS.at(m.MARKERS.at(j.I).PART).NAME!=left[i] ||
           m.PARTS.at(m.MARKERS.at(j.J).PART).NAME!=right[i]) return false;
    }
    return m.MOTIONS.begin()->second.JOINT==m.jointNames.at("O");
}

void plotView(const adams::Model& m,const MotionFrame& frame,const Sample& sample,
              FourBarPose& pose,AnalysisResult& result) {
    pose.time=frame.time;
    auto joint=[&](const char* name)->const adams::Joint& {return m.JOINTS.at(m.jointNames.at(name));};
    int markers[]={joint("O").I,joint("P").I,joint("P").J,joint("Q").I,joint("Q").J,joint("R").I};
    const char* labels[]={"O_曲柄侧","P_曲柄侧","P_连杆侧","Q_连杆侧","Q_摇杆侧","R_摇杆侧"};
    const int connections[]={101,103,103,104,104,102};
    for(int i=0;i<6;++i) {
        const auto& node=sample.mesh.model.nodes.at(sample.mesh.markerNode.at(markers[i]));
        auto& b=frame.bodies.at(node.part);
        auto& a=pose.nodes[i];
        a=nodeMotion(node,b);
        a.node=i+1; a.part=i/2+1; a.name=labels[i];
        auto f=sample.forces.at(node.id);
        result.reactions.push_back({connections[i],size_t(i==2||i==4),a.part,a.node,
                                    {{Dof::Ux,f[0]},{Dof::Uy,f[1]}}});
        if(i==0) result.reactions.push_back({105,0,1,1,{{Dof::Rz,f[2]}}});
    }
    const auto& b=frame.bodies.at(m.partNames.at("曲柄"));
    const auto& start=m.MARKERS.at(markers[0]).QP;
    const auto& end=m.MARKERS.at(markers[1]).QP;
    pose.theta=std::atan2(end.Y-start.Y,end.X-start.X)+b.theta;

}
}

void runPlanar(const adams::Model& m,const adams::SimulationSettings& settings,const fs::path& dir) {
    if(m.UNITS.FORCE!="NEWTON" || m.UNITS.MASS!="KILOGRAM") throw std::invalid_argument("要求 N、kg 单位");
    const auto frames=solveMotion(m,settings);
    fs::create_directories(dir);
    auto summary=table(dir/L"核实说明.txt","各时程表首列为时间 s，坐标为全局 XY，力矩绕 +Z 为正。\n");
    summary<<"构件数（含机架） "<<m.PARTS.size()<<"，机构自由度 "<<m.MOTIONS.size()
           <<"，时间范围 "<<settings.START_TIME<<" 至 "<<settings.END_TIME<<" s，采样点 "<<frames.size()
           <<"\n铰链反力时程按受力构件命名，端口反力明细保留 I/J 和附加侧。机架节点 0 为平衡反算。\n"
             "节点 X/Y 是刚体姿态，ux/uy 和 rz 是该姿态的弹性增量。载荷时程使用全局分量。\n"
             "构件平衡校核按质心汇总外力和惯性项，三列残差分别为 N、N、N·m。\n"
             "求解诊断是 RV 外部缩放矩阵倒条件数估计和方程残差。倒条件数越小，刚度矩阵越接近奇异。\n"
             "模型快照只记录机构属性，外载和网格见对应表。刚体惯性逐姿态加载，无柔性振动历史。\n";
    auto nodes=table(dir/L"节点运动与变形.csv","时间_s,构件,节点,X_m,Y_m,Vx_m_s,Vy_m_s,Ax_m_s2,Ay_m_s2,ux_m,uy_m,rz_rad\n");
    auto parts=table(dir/L"构件运动.csv","时间_s,构件,参考点X_mm,参考点Y_mm,转角_rad,角速度_rad_s,角加速度_rad_s2\n");
    auto ports=table(dir/L"端口反力.csv","时间_s,铰链,侧,构件,节点,Fx_N,Fy_N,合力_N,作用力矩_Nm\n");
    auto diag=table(dir/L"求解诊断.csv","时间_s,机构自由度,节点数,梁数,缩减阶数,缩放矩阵倒条件数,相对残差\n");
    auto input=table(dir/L"构件网格.csv","构件,每跨分段,E_Pa,A_m2,I_m4\n");
    for(const auto& [id,p]:m.PARTS) if(!p.GROUND)
        input<<std::quoted(p.NAME,'"','"')<<','<<p.segments<<','<<p.youngPa<<','<<p.areaM2<<','<<p.beamInertiaM4<<'\n';
    auto loads=table(dir/L"载荷输入.csv","载荷,构件,局部X_mm,局部Y_mm,随体,时间_s,Fx_N,Fy_N,力偶_Nmm\n");
    for(auto& l:m.loads) for(auto& k:l.history)
        loads<<std::quoted(l.name,'"','"')<<','<<std::quoted(l.part,'"','"')<<','<<l.point.X<<','<<l.point.Y<<','<<l.bodyFrame<<','<<k.time<<','<<k.fx<<','<<k.fy<<','<<k.torque<<'\n';
    auto wide=table(dir/L"铰链反力时程.csv","时间_s");
    auto xy=table(dir/L"铰链运动时程.csv","时间_s");
    for(auto& [id,j]:m.JOINTS) for(auto suffix:{"_X_m","_Y_m","_Vx_m_s","_Vy_m_s","_Ax_m_s2","_Ay_m_s2"})
        xy<<','<<std::quoted(m.jointName(id)+suffix,'"','"');
    auto rates=table(dir/L"构件运动时程.csv","时间_s");
    auto torque=table(dir/L"驱动力矩时程.csv","时间_s");
    auto actual=table(dir/L"实际外载时程.csv","时间_s,载荷,构件,全局X_m,全局Y_m,Fx_N,Fy_N,附加力偶_Nm\n");
    auto balance=table(dir/L"构件平衡校核.csv","时间_s,构件,质心X_m,质心Y_m,质心Ax_m_s2,质心Ay_m_s2,质量_kg,Jzz_kg_m2,X残差_N,Y残差_N,质心矩残差_Nm\n");
    auto topology=table(dir/L"单元连接.csv","单元,构件,起点节点,终点节点\n");
    auto column=[](std::ostream& os,const std::string& key) {os<<','<<std::quoted(key,'"','"');};
    for(auto& [id,j]:m.JOINTS) {
        std::vector<int> all{j.I,j.J};
        all.insert(all.end(),j.extra.begin(),j.extra.end());
        for(int mk:all) for(auto suffix:{"_Fx_N","_Fy_N","_合力_N"})
            column(wide,m.jointName(id)+"_"+m.PARTS.at(m.MARKERS.at(mk).PART).NAME+suffix);
    }
    for(auto& [id,p]:m.PARTS) for(auto suffix:{"_角度_rad","_角速度_rad_s","_角加速度_rad_s2"})
        column(rates,p.NAME+suffix);
    for(auto& [id,d]:m.MOTIONS) column(torque,m.jointName(d.JOINT)+"_活动侧_Nm");
    ElementRegistry registry;
    auto calculate=[&](int i,FourBarPose* pose,AnalysisResult* plot) {
        const auto& f=frames.at(i);
        Sample s;
        try {
            s.mesh=buildMesh(m,f);
            std::vector<AppliedSample> sampled;
            applyLoads(m,f,s.mesh,&sampled);
            for(size_t k=0;k<sampled.size();++k) {
                auto& v=sampled[k];
                actual<<f.time;
                column(actual,m.loads[k].name);
                column(actual,m.loads[k].part);
                actual<<','<<v.x<<','<<v.y<<','<<v.fx<<','<<v.fy<<','<<v.moment<<'\n';
            }
            s.result=analyze(s.mesh.model,registry);
        } catch(const std::exception& e) {
            throw std::runtime_error("t="+std::to_string(f.time)+" s, "+e.what());
        }
        const auto& model=s.mesh.model;
        const auto& r=s.result;
        const auto report=lastMatrixReport();
        diag<<f.time<<','<<m.MOTIONS.size()<<','<<model.nodes.size()<<','<<model.elements.size()<<','
            <<r.unknownCount<<','<<report.rcond<<','<<r.relativeEquationResidual<<'\n';
        for(auto& pr:r.reactions) for(auto& [d,v]:pr.components)
            s.forces[pr.node][d==Dof::Ux?0:d==Dof::Uy?1:2]=v;
        if(i==0) for(auto& [eid,e]:model.elements) {
            topology<<eid;
            column(topology,m.PARTS.at(e.part).NAME);
            topology<<','<<e.nodes[0]<<','<<e.nodes[1]<<'\n';
        }
        xy<<'\n'<<f.time;
        for(auto& [id,j]:m.JOINTS) {
            int mk=s.mesh.markerNode.count(j.I)?j.I:j.J;
            auto& n=model.nodes.at(s.mesh.markerNode.at(mk));
            auto a=nodeMotion(n,f.bodies.at(n.part));
            xy<<','<<a.x<<','<<a.y<<','<<a.vx<<','<<a.vy<<','<<a.ax<<','<<a.ay;
        }
        wide<<'\n'<<f.time;
        rates<<'\n'<<f.time;
        torque<<'\n'<<f.time;
        for(auto& [id,d]:m.MOTIONS)
            torque<<','<<reactionValue(r.reactions,-id,0,Dof::Rz);
        for(auto& [id,b]:f.bodies) rates<<','<<b.theta<<','<<b.omega<<','<<b.alpha;
        // 将端口力和外加载荷独立汇总到质心，复核每根杆的牛顿-欧拉平衡。
        auto totals=s.forces;
        for(auto& load:model.loads)
            totals[load.node][load.dof==Dof::Ux?0:load.dof==Dof::Uy?1:2]+=load.value;
        for(auto& b:model.rigidBodyLoads) {
            double x=b.mass*(model.gravityX-b.accelerationX);
            double y=b.mass*(model.gravityY-b.accelerationY);
            double moment=-b.inertiaZ*b.angularAcceleration;
            for(auto& [node,v]:totals) {
                auto& n=model.nodes.at(node);
                if(n.part!=b.part) continue;
                x+=v[0]; y+=v[1];
                moment+=v[2]+(n.x-b.cgX)*v[1]-(n.y-b.cgY)*v[0];
            }
            balance<<f.time;
            column(balance,m.PARTS.at(b.part).NAME);
            balance<<','<<b.cgX<<','<<b.cgY<<','<<b.accelerationX<<','<<b.accelerationY<<','<<b.mass<<','<<b.inertiaZ
                   <<','<<x<<','<<y<<','<<moment<<'\n';
        }
        for(auto& [id,b]:f.bodies)
            parts<<f.time<<','<<std::quoted(m.PARTS.at(id).NAME,'"','"')<<','<<b.x<<','<<b.y<<','<<b.theta<<','<<b.omega<<','<<b.alpha<<'\n';
        for(auto& [id,n]:model.nodes) {
            auto a=nodeMotion(n,f.bodies.at(n.part));
            nodes<<f.time<<','<<std::quoted(m.PARTS.at(n.part).NAME,'"','"')<<','<<id<<','<<n.x<<','<<n.y
                 <<','<<a.vx<<','<<a.vy<<','<<a.ax<<','<<a.ay;
            for(auto d:{Dof::Ux,Dof::Uy,Dof::Rz}) nodes<<','<<r.displacement.at({id,d});
            nodes<<'\n';
        }
        for(auto& [id,j]:m.JOINTS) {
            std::vector<int> markers{j.I,j.J};
            markers.insert(markers.end(),j.extra.begin(),j.extra.end());
            Force opposite{};
            for(int mk:markers) if(s.mesh.markerNode.count(mk)) {
                auto v=s.forces.at(s.mesh.markerNode.at(mk));
                for(int k=0;k<3;++k) opposite[k]-=v[k];
            }
            for(int mk:markers) {
                auto& part=m.PARTS.at(m.MARKERS.at(mk).PART);
                int n=part.GROUND?0:s.mesh.markerNode.at(mk);
                auto v=n?s.forces.at(n):opposite;
                wide<<','<<v[0]<<','<<v[1]<<','<<std::hypot(v[0],v[1]);
                ports<<f.time<<','<<std::quoted(m.jointName(id),'"','"')<<','<<(mk==j.I?"I":mk==j.J?"J":"附加")
                     <<','<<std::quoted(part.NAME,'"','"')<<','<<n<<','<<v[0]<<','<<v[1]<<','<<std::hypot(v[0],v[1])<<','<<v[2]<<'\n';
            }
        }
        if(pose) plotView(m,f,s,*pose,*plot);
    };
    if(originalLayout(m)) {
        auto raw=prepareAdamsModel(m,settings);
        raw.sourceModel="当前工况（见构件网格和载荷输入）";
        raw.samplingSource="当前工况采样设置";
        writeFourBarResults(convertAdamsInput(raw),dir,
            [&](int i,FourBarPose& p,AnalysisResult& r){calculate(i,&p,&r);});
    } else {
        std::ofstream snapshot(dir/"00_AdamsParameters.adm");
        snapshot.exceptions(std::ios::badbit|std::ios::failbit);
        snapshot<<serializeAdamsModel(m);
        for(int i=0;i<=settings.NUMBER_OF_STEPS;++i) calculate(i,nullptr,nullptr);
    }
    for(auto stream:{&nodes,&parts,&ports,&diag,&input,&loads,&actual,&balance,&summary,&xy,&topology,&wide,&rates,&torque}) stream->close();
    exportOrigin(dir);
    std::cout<<"构件数（含机架） "<<m.PARTS.size()<<"，铰链数 "<<m.JOINTS.size()
             <<"，机构自由度 "<<m.MOTIONS.size()<<"，采样点 "<<frames.size()<<'\n';
}
}
