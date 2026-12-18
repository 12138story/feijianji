#include "FourBarOutput.h"

#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <initializer_list>

namespace mech {
namespace {

// 写入 UTF-8 表头，便于 Excel 和其他仿真程序直接读取中文列名。
void bom(std::ofstream& output) { output.write("\xEF\xBB\xBF", 3); }

// 映射节点到连接端口，避免把 P/Q 两侧的作用力混淆。
std::array<double, 3> nodeReaction(const AnalysisResult& result, int node) {
    const int connection[] = {101, 103, 103, 104, 104, 102};
    const size_t port[] = {0, 0, 1, 0, 1, 0};
    const double fx = reactionValue(result.reactions, connection[node-1], port[node-1], Dof::Ux);
    const double fy = reactionValue(result.reactions, connection[node-1], port[node-1], Dof::Uy);
    const double moment = node == 1 ? reactionValue(result.reactions, 105, 0, Dof::Rz) : 0.0;
    return {fx, fy, moment};
}

// 输出一个节点的运动学量和其构件侧连接反力。
void writeNodeFields(std::ofstream& file, const FourBarNodeMotion& node,
                     const std::array<double, 3>& reaction) {
    file << ',' << node.x << ',' << node.y << ',' << node.vx << ',' << node.vy
         << ',' << node.ax << ',' << node.ay << ',' << node.omega << ',' << node.alpha
         << ',' << reaction[0] << ',' << reaction[1] << ',' << reaction[2];
}

struct HingeSpec {
    const char* name;
    int mainNode, otherNode;
    const char* mainPart;
    const char* otherPart;
};

// 每个铰链只写一行；P、Q 以连杆侧为主要反力，O、R 以运动构件侧为主要反力。
void writeHinge(std::ofstream& file, const FourBarPose& pose,
                const AnalysisResult& result, const HingeSpec& hinge) {
    const FourBarNodeMotion& node = pose.nodes[hinge.mainNode - 1];
    const auto force = nodeReaction(result, hinge.mainNode);
    const auto opposite = hinge.otherNode ? nodeReaction(result, hinge.otherNode) :
        std::array<double, 3>{-force[0], -force[1], 0.0};
    const double otherOmega = hinge.otherNode ? pose.nodes[hinge.otherNode - 1].omega : 0.0;
    const double otherAlpha = hinge.otherNode ? pose.nodes[hinge.otherNode - 1].alpha : 0.0;
    file << pose.time << ',' << pose.theta << ',' << hinge.name
         << ',' << node.x << ',' << node.y << ',' << node.vx << ',' << node.vy
         << ',' << node.ax << ',' << node.ay << ',' << hinge.mainPart
         << ',' << node.omega << ',' << node.alpha
         << ',' << force[0] << ',' << force[1] << ',' << std::hypot(force[0], force[1])
         << ',' << std::atan2(force[1], force[0]) << ',' << hinge.otherPart
         << ',' << otherOmega << ',' << otherAlpha << ',' << opposite[0]
         << ',' << opposite[1] << ',' << force[2] << '\n';
}

// 每个分类表只包含一个时刻一行的数值数据；文件名、列名和单位固定。
const wchar_t* plotNames[] = {
    L"01_铰链反力X.csv", L"02_铰链反力Y.csv", L"03_铰链合力.csv",
    L"04_驱动力矩.csv", L"05_构件角速度.csv", L"06_构件角加速度.csv",
    L"07_铰链位置X.csv", L"08_铰链位置Y.csv", L"09_铰链线速度.csv",
    L"10_铰链线加速度.csv", L"11_铰链合位置.csv"};
const char* plotHeaders[] = {
    u8"时间_s,O_Fx_N,P_Fx_N,Q_Fx_N,R_Fx_N",
    u8"时间_s,O_Fy_N,P_Fy_N,Q_Fy_N,R_Fy_N",
    u8"时间_s,O_F_N,P_F_N,Q_F_N,R_F_N",
    u8"时间_s,曲柄驱动力矩_Nm",
    u8"时间_s,曲柄_rad_s,连杆_rad_s,摇杆_rad_s",
    u8"时间_s,曲柄_rad_s2,连杆_rad_s2,摇杆_rad_s2",
    u8"时间_s,O_X_m,P_X_m,Q_X_m,R_X_m",
    u8"时间_s,O_Y_m,P_Y_m,Q_Y_m,R_Y_m",
    u8"时间_s,P_Vx_m_s,P_Vy_m_s,Q_Vx_m_s,Q_Vy_m_s",
    u8"时间_s,P_Ax_m_s2,P_Ay_m_s2,Q_Ax_m_s2,Q_Ay_m_s2",
    u8"时间_s,O_合位置_m,P_合位置_m,Q_合位置_m,R_合位置_m"};

// 写入单条连续时程记录，不在数值区混入节点名称等文本。
void writePlotRow(std::ofstream& file, double time, std::initializer_list<double> values) {
    file << time;
    for (double value : values) file << ',' << value;
    file << '\n';
}

// O、P、Q、R 使用固定构件侧，避免作用与反作用在不同文件中反号。
void writePlotResults(std::array<std::ofstream, 11>& files, const FourBarPose& pose,
                       const AnalysisResult& result) {
    const auto o = nodeReaction(result, 1), p = nodeReaction(result, 3),
               q = nodeReaction(result, 4), r = nodeReaction(result, 6);
    const auto& O = pose.nodes[0];
    const auto& P = pose.nodes[2];
    const auto& Q = pose.nodes[3];
    const auto& R = pose.nodes[5];
    writePlotRow(files[0], pose.time, {o[0],p[0],q[0],r[0]});
    writePlotRow(files[1], pose.time, {o[1],p[1],q[1],r[1]});
    writePlotRow(files[2], pose.time, {std::hypot(o[0],o[1]), std::hypot(p[0],p[1]),
                                      std::hypot(q[0],q[1]), std::hypot(r[0],r[1])});
    writePlotRow(files[3], pose.time, {o[2]});
    writePlotRow(files[4], pose.time, {O.omega,P.omega,R.omega});
    writePlotRow(files[5], pose.time, {O.alpha,P.alpha,R.alpha});
    writePlotRow(files[6], pose.time, {O.x,P.x,Q.x,R.x});
    writePlotRow(files[7], pose.time, {O.y,P.y,Q.y,R.y});
    writePlotRow(files[8], pose.time, {P.vx,P.vy,Q.vx,Q.vy});
    writePlotRow(files[9], pose.time, {P.ax,P.ay,Q.ax,Q.ay});
    // 合位置是相对全局原点的位置向量模长，不是相对初始时刻的位移。
    writePlotRow(files[10], pose.time, {std::hypot(O.x,O.y), std::hypot(P.x,P.y),
                                       std::hypot(Q.x,Q.y), std::hypot(R.x,R.y)});
}

// 为绘图者说明列含义、反力受力侧和采样设置；不影响 CSV 数值读取。
void writePlotGuide(const std::filesystem::path& directory, const FourBarParameters& parameters) {
    std::ofstream guide(directory / L"00_制图说明.txt", std::ios::binary);
    if (!guide) throw std::runtime_error(u8"无法创建制图说明文件");
    bom(guide);
    guide << std::setprecision(17)
          << u8"四杆机构制图数据\n\n每个 CSV 第一列为时间，每行一个时刻，其余各列直接作为曲线 Y 值。\n"
          << u8"绘图时选择时间列作为 X，再选择需要的曲线列。位置X/位置Y表也可按同一行配对绘制轨迹。\n"
          << u8"全部分类表时间轴完全一致；数据区没有文本标签、合并单元格、空行或重复表头。\n"
          << u8"模型：" << parameters.sourceModel << u8"；起始时间_s：" << parameters.startTime << '\n'
          << u8"采样数：" << parameters.intervals + 1 << u8"；总时长_s：" << parameters.duration
          << u8"；时间间隔_s：" << parameters.duration / parameters.intervals << "\n\n"
          << u8"坐标：全局 XY；角运动及驱动力矩逆时针为正。单位见列名。\n"
          << u8"反力侧：O 对曲柄，P 对连杆，Q 对连杆，R 对摇杆；另一侧反力为其相反数。\n"
          << u8"角速度和角加速度按构件定义，铰链两侧角运动可不同。\n"
          << u8"合力 F=sqrt(Fx²+Fy²)，无正负号；驱动力矩为施加在曲柄上的约束力矩。\n"
          << u8"合位置 r=sqrt(X²+Y²)，表示距全局原点的距离，单位 m，不是相对初始位置的位移。\n"
          << u8"O、R 为固定铰，位置表保留其坐标；线速度和线加速度表只列运动铰 P、Q。\n"
          << u8"若需要节点编号、反力方向或铰链两侧完整数据，请查看“校核明细”子目录。\n\n";
    for (int i = 0; i < 11; ++i)
        guide << std::filesystem::path(plotNames[i]).u8string() << '\n' << plotHeaders[i] << "\n\n";
    if (!guide) throw std::runtime_error(u8"制图说明写入失败");
}

void writeInputAudit(const std::filesystem::path& directory,const FourBarParameters& p) {
    std::ofstream audit(directory/L"00_输入核对.txt",std::ios::binary);
    if (!audit) throw std::runtime_error("无法创建输入核对表");
    bom(audit); audit << std::setprecision(17);
    audit << u8"模型：" << p.sourceModel << "\nSHA256: " << p.sourceSha256
          << u8"\n驱动：" << p.driveDescription
          << u8"\n输出采样依据：" << p.samplingSource
          << u8"\n开始时间_s：" << p.startTime << u8"；总时长_s：" << p.duration
          << u8"；输出间隔数：" << p.intervals
          << u8"\nSI 全局铰点 O/P/Q/R (m)：\n"
          << p.ox << ',' << p.oy << '\n' << p.px << ',' << p.py << '\n'
          << p.qx << ',' << p.qy << '\n' << p.rx << ',' << p.ry << '\n';
    if (p.hasAdamsRaw) {
        audit << u8"\nAdams 原始输入：mm、kg、s、deg、N；主轴 3-1-3 相对于全局系。\n";
        for (int i=0;i<4;++i) {
            audit << "OPQR"[i] << "_mm:";
            for (double x : p.adamsRaw.jointsMm[i]) audit << ' ' << x;
            audit << '\n';
        }
        for (int i=0;i<3;++i) {
            const auto& b=p.adamsRaw.bodies[i];
            audit << u8"构件 " << i+1 << u8"；质量_kg=" << b.massKg << u8"；全局质心_mm:";
            for (double x : b.cgGlobalMm) audit << ' ' << x;
            audit << u8"；质心主惯量_kg_mm2:";
            for (double x : b.principalKgMm2) audit << ' ' << x;
            audit << u8"；主轴欧拉角_deg:";
            for (double x : b.euler313Deg) audit << ' ' << x;
            audit << '\n';
        }
        audit << u8"惯量转换：C=Rz(a)Rx(b)Rz(c)，Jzz=sum(C[2,k]^2*IP[k])*1e-6。\n";
    } else audit << u8"\n本配置保留历史 SI 输入；未补造 Adams 原始主轴和主惯量。\n";
    audit << u8"\n求解器 SI 输入：各构件质量 kg、质心惯量 kg m²、局部质心 m。\n";
    for (int i=0;i<3;++i)
        audit << i+1 << ": mass=" << p.mass[i] << ", Jg=" << p.inertia[i]
              << ", cg_local=" << p.cgLocal[i][0] << ',' << p.cgLocal[i][1]
              << ", E_Pa=" << p.young[i] << ", A_m2=" << p.area[i]
              << ", I_m4=" << p.beamInertia[i] << '\n';
    audit << u8"局部 X：O->P、P->Q、R->Q；局部 Y：局部 X 逆时针转90度。\n"
          << "gravity_m_s2=" << p.gx << ',' << p.gy << u8"\n外载详见载荷输入和实际外载时程表" << '\n';
    for (const auto& load : p.loads) {
        audit << "load body=" << load.body << ", local_point_m=" << load.point[0] << ',' << load.point[1]
              << ", body_frame=" << load.bodyFrame << '\n';
        audit << "time_s,Fx_N,Fy_N,torque_Nm (components in selected force frame)\n";
        for (int i=0;i<=p.intervals;++i) {
            const double t=p.startTime+p.duration*i/p.intervals;
            const auto value=load.law(t);
            audit << t << ',' << value.x << ',' << value.y << ',' << value.torque << '\n';
        }
    }
    audit << u8"\n时间_s,相对初始角位移_rad,角速度_rad_s,角加速度_rad_s2\n";
    for (int i=0;i<=p.intervals;++i) {
        const double t=p.startTime+p.duration*i/p.intervals;
        const auto d=p.drive(t);
        audit << t << ',' << d.angle << ',' << d.velocity << ',' << d.acceleration << '\n';
    }
    audit << u8"\n梁 E/A/I 是独立有限元参数，梁密度为0；质量和惯量仅计入一次。\n"
             u8"平面模型仅比较全局 XY 反力和 Z 驱动力矩；逐姿态惯性平衡不含柔性振动历史。\n"
             u8"P、Q 的制图分量作用于连杆。按端口反力表核对实际 I/J 侧。\n";
    if (!audit) throw std::runtime_error("输入核对表写入失败");
}
}  // 内部命名空间结束

// 逐时刻调用通用求解器，写逐节点明细和每时刻一行的汇总表。
void writeFourBarResults(const FourBarParameters& parameters, 
                         const std::filesystem::path& outputDirectory,
                         const std::function<void(int, FourBarPose&, AnalysisResult&)>& sampleResult) {
    const std::filesystem::path directory(outputDirectory);
    validateFourBarParameters(parameters);
    std::filesystem::create_directories(directory);
    const auto detailDirectory = directory / L"校核明细";
    std::filesystem::create_directories(detailDirectory);
    std::array<std::ofstream, 11> plots;
    for (int i = 0; i < 11; ++i) {
        plots[i].open(directory / plotNames[i], std::ios::binary);
        if (!plots[i]) throw std::runtime_error(u8"无法创建制图 CSV，请关闭占用该文件的表格程序");
        plots[i] << std::setprecision(17);
        bom(plots[i]);
        plots[i] << plotHeaders[i] << '\n';
    }
    std::ofstream detailed(detailDirectory / L"节点对照结果.csv", std::ios::binary);
    std::ofstream summary(detailDirectory / L"逐时对照汇总.csv", std::ios::binary);
    std::ofstream hinges(detailDirectory / L"铰链点对照结果.csv", std::ios::binary);
    if (!detailed || !summary || !hinges) throw std::runtime_error("无法创建四杆结果表，请检查输出目录及文件占用情况");
    detailed << std::setprecision(17);
    summary << std::setprecision(17);
    hinges << std::setprecision(17);
    bom(detailed); bom(summary); bom(hinges);
    detailed << u8"时间_s,曲柄角_rad,节点ID,构件ID,节点名称,位置X_m,位置Y_m,速度X_m_s,速度Y_m_s,加速度X_m_s2,加速度Y_m_s2,角速度_rad_s,角加速度_rad_s2,反力X_N,反力Y_N,反力矩_Nm\n";
    hinges << u8"时间_s,曲柄角_rad,铰链点,位置X_m,位置Y_m,速度X_m_s,速度Y_m_s,加速度X_m_s2,加速度Y_m_s2,主要受力构件,该构件角速度_rad_s,该构件角加速度_rad_s2,反力X_N,反力Y_N,反力合力_N,反力方向_rad,另一侧构件,另一侧角速度_rad_s,另一侧角加速度_rad_s2,另一侧反力X_N,另一侧反力Y_N,驱动力矩_Nm\n";
    summary << u8"时间_s,曲柄角_rad";
    const char* fields[] = {u8"位置X_m", u8"位置Y_m", u8"速度X_m_s", u8"速度Y_m_s",
                            u8"加速度X_m_s2", u8"加速度Y_m_s2", u8"角速度_rad_s",
                            u8"角加速度_rad_s2", u8"反力X_N", u8"反力Y_N", u8"反力矩_Nm"};
    for (int node = 1; node <= 6; ++node)
        for (const char* field : fields) summary << ",节点" << node << '_' << field;
    summary << '\n';
    for (int sample = 0; sample <= parameters.intervals; ++sample) {
        FourBarPose pose;
        AnalysisResult result;
        sampleResult(sample, pose, result);
        writePlotResults(plots, pose, result);
        summary << pose.time << ',' << pose.theta;
        for (const FourBarNodeMotion& node : pose.nodes) {
            const auto reaction = nodeReaction(result, node.node);
            detailed << pose.time << ',' << pose.theta << ',' << node.node << ',' << node.part
                     << ',' << node.name;
            writeNodeFields(detailed, node, reaction);
            detailed << '\n';
            writeNodeFields(summary, node, reaction);
        }
        summary << '\n';
        const HingeSpec joints[] = {
            {"O", 1, 0, u8"曲柄", u8"地面"},
            {"P", 3, 2, u8"连杆", u8"曲柄"},
            {"Q", 4, 5, u8"连杆", u8"摇杆"},
            {"R", 6, 0, u8"摇杆", u8"地面"}};
        for (const HingeSpec& hinge : joints) writeHinge(hinges, pose, result, hinge);
    }
    if (!detailed || !summary || !hinges)
        throw std::runtime_error("四杆结果表写入失败，请检查磁盘空间及文件权限");
    for (auto& plot : plots) {
        plot.close();
        if (!plot) throw std::runtime_error(u8"制图 CSV 写入失败");
    }
    writePlotGuide(directory, parameters);
    writeInputAudit(directory, parameters);
    if (parameters.hasAdamsRaw && !parameters.adamsRaw.nativeModelText.empty()) {
        std::ofstream native(directory / "00_AdamsParameters.adm",std::ios::binary);
        native << parameters.adamsRaw.nativeModelText;
        if (!native) throw std::runtime_error("Adams 参数原值记录写入失败");
    }
    // 兼容上版目录：旧表移入明细目录，保留历史数据，根目录只展示制图表。
    for (const wchar_t* name : {L"节点对照结果.csv", L"逐时对照汇总.csv", L"铰链点对照结果.csv"}) {
        const auto old = directory / name;
        if (!std::filesystem::exists(old)) continue;
        auto backup = detailDirectory / (std::wstring(L"旧版_") + name);
        int suffix = 1;
        while (std::filesystem::exists(backup))
            backup = detailDirectory / (std::wstring(L"旧版_") + std::to_wstring(suffix++) + L"_" + name);
        std::filesystem::rename(old, backup);
    }
}
}  // 命名空间结束


