#include "Analysis.h"
#include "ModelIO.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#undef near
#endif

using namespace mech;

// 比较数值结果与已知解，并在超出容差时报告对应项目。
static void near(double actual, double expected, double tolerance, const char* label) {
    if (!std::isfinite(actual) || std::abs(actual - expected) > tolerance) {
        std::cerr << label << "：实际值 " << actual << "，期望值 " << expected << '\n';
        throw std::runtime_error("数值验证失败");
    }
}

// 构造悬臂梁基准模型，验证位移和固定端反力。
static Model cantilever() {
    Model model;
    model.nodes.emplace(1, Node{1, 1, 0, 0});
    model.nodes.emplace(2, Node{2, 1, 2, 0});
    model.elements.emplace(1, Element{1, 1, "frame2d", {1, 2}, 100, 10, 1});
    model.connections.emplace(1, Connection{1, ConnectionType::Support, {{1, 1}},
                                            {Dof::Ux, Dof::Uy, Dof::Rz}, 0});
    model.loads.push_back({1, 2, Dof::Uy, -10});
    return model;
}

// 构造四杆基准模型，可切换节点编号和连杆网格细分。
static Model fourbar(const std::vector<int>& ids, bool splitRod) {
    Model model;
    const double x[6] = {0, 1, 1, 2, 2, 3};
    const double y[6] = {0, 0, 0, 1, 1, 0};
    const int part[6] = {1, 1, 2, 2, 3, 3};
    for (int i = 0; i < 6; ++i)
        model.nodes.emplace(ids[i], Node{ids[i], part[i], x[i], y[i]});
    model.elements.emplace(11, Element{11, 1, "frame2d", {ids[0], ids[1]}, 2000, 5, 0.2});
    if (splitRod) {
        model.nodes.emplace(ids[6], Node{ids[6], 2, 1.5, 0.5});
        model.elements.emplace(12, Element{12, 2, "frame2d", {ids[2], ids[6]}, 2000, 5, 0.2});
        model.elements.emplace(14, Element{14, 2, "frame2d", {ids[6], ids[3]}, 2000, 5, 0.2});
    } else {
        model.elements.emplace(12, Element{12, 2, "frame2d", {ids[2], ids[3]}, 2000, 5, 0.2});
    }
    model.elements.emplace(13, Element{13, 3, "frame2d", {ids[4], ids[5]}, 2000, 5, 0.2});
    model.connections.emplace(101, Connection{101, ConnectionType::Support, {{1, ids[0]}}, {}, 0});
    model.connections.emplace(102, Connection{102, ConnectionType::Support, {{3, ids[5]}}, {}, 0});
    model.connections.emplace(103, Connection{103, ConnectionType::Pin2D,
                                              {{1, ids[1]}, {2, ids[2]}}, {}, 0});
    model.connections.emplace(104, Connection{104, ConnectionType::Pin2D,
                                              {{2, ids[3]}, {3, ids[4]}}, {}, 0});
    model.connections.emplace(105, Connection{105, ConnectionType::Prescribed,
                                              {{1, ids[0]}}, {Dof::Rz}, 0});
    model.loads.push_back({2, ids[3], Dof::Uy, -10});
    return model;
}

// 构造非四杆拓扑，检查通用连接处理能力。
static Model twoLink() {
    Model model;
    model.nodes.emplace(10, Node{10, 1, 0, 0});
    model.nodes.emplace(20, Node{20, 1, 1, 0});
    model.nodes.emplace(30, Node{30, 2, 1, 0});
    model.nodes.emplace(40, Node{40, 2, 2, 1});
    model.elements.emplace(1, Element{1, 1, "frame2d", {10, 20}, 1000, 2, 0.1});
    model.elements.emplace(2, Element{2, 2, "frame2d", {30, 40}, 1000, 2, 0.1});
    model.connections.emplace(1, Connection{1, ConnectionType::Support, {{1, 10}}, {}, 0});
    model.connections.emplace(2, Connection{2, ConnectionType::Support, {{2, 40}}, {}, 0});
    model.connections.emplace(3, Connection{3, ConnectionType::Pin2D,
                                            {{1, 20}, {2, 30}}, {}, 0});
    model.connections.emplace(4, Connection{4, ConnectionType::Prescribed,
                                            {{1, 10}}, {Dof::Rz}, 0});
    model.loads.push_back({2, 30, Dof::Uy, -5});
    return model;
}

// 三根单位长悬臂在原点共铰。EA/L = 3EI/L³，各梁分担三分之一的端载。
static void verifyMultiportPin(ElementRegistry& registry) {
    Model model;
    const double x[] = {-1, 1, 0}, y[] = {0, 0, -1};
    for (int part = 1; part <= 3; ++part) {
        const int tip = part + 3;
        model.nodes.emplace(part, Node{part, part, x[part - 1], y[part - 1]});
        model.nodes.emplace(tip, Node{tip, part, 0, 0});
        model.elements.emplace(part, Element{part, part, "frame2d", {part, tip}, 1000, 3, 1});
        model.connections.emplace(part, Connection{part, ConnectionType::Support,
            {{part, part}}, {Dof::Ux, Dof::Uy, Dof::Rz}, 0});
    }
    model.connections.emplace(4, Connection{4, ConnectionType::Pin2D,
        {{1, 4}, {2, 5}, {3, 6}}, {}, 0});
    model.loads.push_back({1, 4, Dof::Ux, 6});
    model.loads.push_back({1, 4, Dof::Uy, -9});
    const auto result = analyze(model, registry);
    near(result.unknownCount, 5, 0, "共铰两平移和三个独立转角");
    for (Dof dof : {Dof::Ux, Dof::Uy}) {
        const double share = dof == Dof::Ux ? 2.0 : -3.0;
        double sum = 0;
        for (size_t i = 0; i < 3; ++i) {
            const double force = reactionValue(result.reactions, 4, i, dof);
            near(force, i == 0 ? -2 * share : share, 1e-8, "共铰各侧反力");
            sum += force;
        }
        near(sum, 0, 1e-8, "共铰合力");
    }
    for (const auto& reaction : result.reactions)
        if (reaction.connectionId == 4 && reaction.components.count(Dof::Rz))
            throw std::runtime_error("共铰不应传递力偶");

    model.connections.at(4).ports.push_back({2, 5});
    try { model.validate(); }
    catch (const std::invalid_argument&) { return; }
    throw std::runtime_error("未拒绝共铰重复端口");
}

// 检查四杆自由度数量、方程残差和整体力平衡。
static void verifyFourbar(const AnalysisResult& result) {
    near(result.fullDofCount, 18, 0, "完整自由度数量");
    near(result.unknownCount, 9, 0, "独立未知量数量");
    if (result.relativeEquationResidual > 1e-9) throw std::runtime_error("方程残差超出容差");
    for (int connection : {103, 104})
        for (Dof dof : {Dof::Ux, Dof::Uy})
            near(reactionValue(result.reactions, connection, 0, dof) +
                 reactionValue(result.reactions, connection, 1, dof), 0, 1e-7,
                 "铰链两侧作用与反作用");
    near(reactionValue(result.reactions, 101, 0, Dof::Uy) +
         reactionValue(result.reactions, 102, 0, Dof::Uy), 10, 1e-7,
         "整体竖向力平衡");
}

// 运行单元验证，或按命令行参数求解单个模型及批量姿态。
int main(int argc, char** argv) {
#ifdef _WIN32
    // 测试程序从 Visual Studio 启动时也使用统一的中文字符编码。
    SetConsoleOutputCP(CP_UTF8);
    SetConsoleCP(CP_UTF8);
#endif
    try {
        ElementRegistry registry;
        std::cout << std::setprecision(16);
        if (argc == 3 && std::string(argv[1]) == "--batch") {
            const std::filesystem::path manifest = argv[2];
            std::ifstream input(manifest);
            if (!input) throw std::runtime_error("无法打开批处理模型清单");
            std::cout << "angle,connection,port,part,node,dof,reaction\n";
            std::string line;
            while (std::getline(input, line)) {
                if (line.empty() || line[0] == '#') continue;
                std::istringstream in(line);
                double angle;
                std::string modelPath;
                if (!(in >> angle >> modelPath)) throw std::invalid_argument("批处理清单行格式无效");
                const AnalysisResult result = analyze(
                    readModelFile((manifest.parent_path() / modelPath).string()), registry);
                for (const PortReaction& reaction : result.reactions)
                    for (const auto& [dof, value] : reaction.components)
                        std::cout << angle << ',' << reaction.connectionId << ','
                                  << reaction.portIndex << ',' << reaction.part << ','
                                  << reaction.node << ',' << dofName(dof) << ',' << value << '\n';
            }
            return 0;
        }
        if (argc == 2) {
            const AnalysisResult result = analyze(readModelFile(argv[1]), registry);
            std::cout << "完整自由度数 " << result.fullDofCount << "\n未知量数 "
                      << result.unknownCount << "\n相对残差 "
                      << result.relativeEquationResidual << '\n';
            for (const auto& [key, value] : result.displacement)
                std::cout << "位移 " << key.node << ' ' << dofName(key.dof)
                          << ' ' << value << '\n';
            for (const PortReaction& reaction : result.reactions)
                for (const auto& [dof, value] : reaction.components)
                    std::cout << "反力 " << reaction.connectionId << ' '
                              << reaction.portIndex << ' ' << reaction.part << ' '
                              << reaction.node << ' ' << dofName(dof) << ' '
                              << value << '\n';
            return 0;
        }
        if (argc != 1) throw std::invalid_argument("用法：mechanism_tests [模型文件路径]");
        // 独立核对原 RV 空间梁的平面子矩阵，覆盖水平、竖直、斜杆和反向编号。
        // 该检查同时约束刚度大小、转角符号及局部到全局坐标变换。
        for (const auto& point : {std::pair<double,double>{2,0}, {0,2}, {1.2,1.6},
                                  {-1.2,1.6}, {1.2,-1.6}, {-2,0}, {0,-2}}) {
            Model beamInput = cantilever();
            beamInput.nodes.at(2).x = point.first;
            beamInput.nodes.at(2).y = point.second;
            const ElementState native = registry.evaluate(beamInput, beamInput.elements.at(1));
            const ElementState reference = frame2D(beamInput, beamInput.elements.at(1));
            double scale = 1.0;
            for (double value : reference.stiffness) scale = std::max(scale, std::abs(value));
            for (size_t k = 0; k < reference.stiffness.size(); ++k) {
                if (std::abs(native.stiffness[k] - reference.stiffness[k]) > 1e-11 * scale)
                    std::cerr << "原生梁端点坐标=" << point.first << ',' << point.second
                              << "，矩阵条目=" << k << '\n';
                near(native.stiffness[k], reference.stiffness[k], 1e-11 * scale,
                     "原生梁刚度及全局坐标约定");
            }
        }
        const AnalysisResult beam = analyze(cantilever(), registry);
        near(beam.displacement.at({2, Dof::Uy}), -10.0 * 8.0 / 300.0, 1e-10,
             "悬臂梁端部位移");
        near(beam.displacement.at({2, Dof::Rz}), -0.2, 1e-10,
             "悬臂梁端部转角");
        near(reactionValue(beam.reactions, 1, 0, Dof::Uy), 10, 1e-10,
             "悬臂梁支座反力");
        near(reactionValue(beam.reactions, 1, 0, Dof::Rz), 20, 1e-10,
             "悬臂梁支座力矩");
        Model supportLoaded = cantilever();
        supportLoaded.loads.push_back({1, 1, Dof::Uy, -3});
        const AnalysisResult loaded = analyze(supportLoaded, registry);
        near(reactionValue(loaded.reactions, 1, 0, Dof::Uy), 13, 1e-10,
             "支座直接载荷扣除");

        Model imposed;
        imposed.nodes.emplace(1, Node{1, 1, 0, 0});
        imposed.nodes.emplace(2, Node{2, 1, 1, 0});
        imposed.elements.emplace(1, Element{1, 1, "frame2d", {1, 2}, 100, 10, 1});
        imposed.connections.emplace(1, Connection{1, ConnectionType::Support,
            {{1, 1}}, {Dof::Ux, Dof::Uy, Dof::Rz}, 0});
        imposed.connections.emplace(2, Connection{2, ConnectionType::Prescribed,
            {{1, 2}}, {Dof::Ux}, 0.1});
        const AnalysisResult imposedResult = analyze(imposed, registry);
        near(reactionValue(imposedResult.reactions, 1, 0, Dof::Ux), -100, 1e-10,
             "规定位移下的支座反力");
        near(reactionValue(imposedResult.reactions, 2, 0, Dof::Ux), 100, 1e-10,
             "规定位移下的端部反力");

        Model accelerated = cantilever();
        accelerated.loads.clear();
        accelerated.elements.at(1).density = 3;
        accelerated.knownAcceleration[{1, Dof::Uy}] = 2;
        accelerated.knownAcceleration[{2, Dof::Uy}] = 2;
        const AnalysisResult inertial = analyze(accelerated, registry);
        near(reactionValue(inertial.reactions, 1, 0, Dof::Uy), 120, 1e-8,
             "一致质量对应的惯性力");
        near(reactionValue(inertial.reactions, 1, 0, Dof::Rz), 120, 1e-8,
             "一致质量对应的惯性力矩");

        Model rigid = cantilever();
        rigid.loads.clear();
        rigid.gravityY = -10;
        rigid.rigidBodyLoads.push_back({1, 1, 2, 3, 1, 0.25, 5, 1, 2, 4});
        const AnalysisResult rigidResult = analyze(rigid, registry);
        near(reactionValue(rigidResult.reactions, 1, 0, Dof::Ux), 3, 1e-9,
             "偏心刚体的水平反力");
        near(reactionValue(rigidResult.reactions, 1, 0, Dof::Uy), 36, 1e-9,
             "偏心刚体的竖直反力");
        near(reactionValue(rigidResult.reactions, 1, 0, Dof::Rz), 55.25, 1e-9,
             "偏心刚体的支座力矩");
        rigid.elements.at(1).density = 1;
        bool rigidRejected = false;
        try { (void)analyze(rigid, registry); }
        catch (const std::invalid_argument&) { rigidRejected = true; }
        if (!rigidRejected) throw std::runtime_error("验证失败：程序未拒绝重复计入刚体质量的模型");

        Model extension;
        extension.nodes.emplace(1, Node{1, 1, 0, 0});
        extension.nodes.emplace(2, Node{2, 1, 1, 0});
        extension.elements.emplace(1, Element{1, 1, "springux", {1, 2}, 40, 0, 0});
        extension.connections.emplace(1, Connection{1, ConnectionType::Support,
                                                     {{1, 1}}, {Dof::Ux}, 0});
        extension.loads.push_back({1, 2, Dof::Ux, 10});
        registry.add("springux", [](const Model&, const Element& element) {
            if (element.nodes.size() != 2) throw std::invalid_argument("单向弹簧单元必须包含两个节点");
            ElementState state;
            state.elementId = element.id;
            state.part = element.part;
            state.dofs = {{element.nodes[0], Dof::Ux}, {element.nodes[1], Dof::Ux}};
            state.stiffness = {element.young, -element.young, -element.young, element.young};
            state.load = {0, 0};
            return state;
        });
        const AnalysisResult spring = analyze(extension, registry);
        near(spring.displacement.at({2, Dof::Ux}), 0.25, 1e-12,
             "自定义单元位移");
        near(reactionValue(spring.reactions, 1, 0, Dof::Ux), -10, 1e-12,
             "自定义单元反力");

        const std::vector<int> original{1, 2, 3, 4, 5, 6, 7};
        const AnalysisResult base = analyze(fourbar(original, false), registry);
        verifyFourbar(base);
        Model unloaded = fourbar(original, false);
        unloaded.loads.clear();
        const AnalysisResult noLoad = analyze(unloaded, registry);
        for (const PortReaction& reaction : noLoad.reactions)
            for (const auto& [dof, value] : reaction.components)
                near(value, 0, 1e-10, "无载四杆反力");
        near(base.displacement.at({original[1], Dof::Ux}),
             base.displacement.at({original[2], Dof::Ux}), 1e-12, "铰点 A 的水平位移耦合");
        near(base.displacement.at({original[3], Dof::Uy}),
             base.displacement.at({original[4], Dof::Uy}), 1e-12, "铰点 B 的竖直位移耦合");

        const std::vector<int> renamed{91, 78, 56, 44, 32, 19, 63};
        const AnalysisResult renumbered = analyze(fourbar(renamed, false), registry);
        verifyFourbar(renumbered);
        for (int connection : {101, 102, 103, 104})
            for (size_t port = 0; port < (connection >= 103 ? 2u : 1u); ++port)
                for (Dof dof : {Dof::Ux, Dof::Uy})
                    near(reactionValue(renumbered.reactions, connection, port, dof),
                         reactionValue(base.reactions, connection, port, dof), 1e-7,
                         "节点重编号后的反力");

        const AnalysisResult refined = analyze(fourbar(original, true), registry);
        near(refined.fullDofCount, 21, 0, "网格细分后的完整自由度数量");
        near(refined.unknownCount, 12, 0, "网格细分后的未知量数量");
        for (int connection : {101, 102, 103, 104})
            for (size_t port = 0; port < (connection >= 103 ? 2u : 1u); ++port)
                for (Dof dof : {Dof::Ux, Dof::Uy})
                    near(reactionValue(refined.reactions, connection, port, dof),
                         reactionValue(base.reactions, connection, port, dof), 1e-6,
                         "网格细分后的反力");

        verifyMultiportPin(registry);
        const AnalysisResult chain = analyze(twoLink(), registry);
        near(chain.fullDofCount, 12, 0, "两杆模型完整自由度数量");
        near(chain.unknownCount, 5, 0, "两杆模型未知量数量");
        for (Dof dof : {Dof::Ux, Dof::Uy})
            near(reactionValue(chain.reactions, 3, 0, dof) +
                 reactionValue(chain.reactions, 3, 1, dof), 0, 1e-8,
                 "两杆铰链的作用与反作用");

        Model conflict = fourbar(original, false);
        conflict.connections.emplace(106, Connection{106, ConnectionType::Prescribed,
            {{1, original[1]}}, {Dof::Ux}, 0.0});
        conflict.connections.emplace(107, Connection{107, ConnectionType::Prescribed,
            {{2, original[2]}}, {Dof::Ux}, 1.0});
        bool rejected = false;
        try { (void)analyze(conflict, registry); }
        catch (const std::invalid_argument&) { rejected = true; }
        if (!rejected) throw std::runtime_error("验证失败：程序未拒绝相互冲突的规定位移");

        Model unrestrained = fourbar(original, false);
        unrestrained.connections.erase(105);
        rejected = false;
        try { (void)analyze(unrestrained, registry); }
        catch (const std::runtime_error&) { rejected = true; }
        if (!rejected) throw std::runtime_error("验证失败：程序未拒绝未约束的机构模型");

        std::cout << "验证通过：原生梁七种方向、梁位移与规定位移、惯性载荷、偏心刚体、自定义单元、四杆、节点重编号、网格细分、多端口铰、两杆以及冲突与未约束机构拒绝检查\n";
        std::cout << "四杆模型：完整自由度数=" << base.fullDofCount
                  << "，未知量数=" << base.unknownCount
                  << "，相对残差=" << base.relativeEquationResidual << '\n';
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "验证失败：" << ex.what() << '\n';
        return 1;
    }
}

