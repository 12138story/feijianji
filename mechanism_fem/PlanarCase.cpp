#include "PlanarCase.h"
#include <cmath>
#include <fstream>
#include <locale>
#include <set>
#include <sstream>
#include <utility>

namespace mech {
namespace {
using namespace adams;

// 每行独立解析，数值必须占满一个字段，避免把单位后缀或小数误读为整数。
struct Row {
    std::istringstream input;
    explicit Row(const std::string& line) : input(line) {
        input.imbue(std::locale::classic());
    }
    std::string word() {
        std::string s;
        if (!(input >> s)) throw std::invalid_argument("缺少字段");
        return s;
    }
    template<class T = double> T number() {
        const auto s = word();
        std::istringstream field(s);
        field.imbue(std::locale::classic());
        T x{};
        if (!(field >> x) || !field.eof() || !std::isfinite(x))
            throw std::invalid_argument("无效数值 " + s);
        return x;
    }
    XYZ point() { return {number(), number(), number()}; }
    Euler313 angles() { return {number(), number(), number()}; }
    void finish() {
        std::string s;
        if (input >> s) throw std::invalid_argument("多余字段 " + s);
    }
};

struct Reader {
    Model model;
    SimulationSettings settings;
    std::set<std::string> meshes, poses, drives;
    std::map<std::string, std::size_t> loads;
    bool gravitySet=false, sampleSet=false;

    std::string partName(Row& row) const {
        auto name=row.word();
        if (!model.partNames.count(name)) throw std::invalid_argument("未定义构件 " + name);
        return name;
    }
    std::string jointName(Row& row) const {
        auto name=row.word();
        if (!model.jointNames.count(name)) throw std::invalid_argument("未定义铰链 " + name);
        return name;
    }
    void parse(const std::string& line) {
        Row row(line);
        std::string op;
        if (!(row.input >> op)) return;
        if (op=="ground") {
            model.addPart(row.word(),true,0,{},{},{});
        } else if (op=="part") {
            const auto name=row.word();
            const double mass=row.number();
            const auto cm=row.point();
            const PrincipalInertia ip{row.number(),row.number(),row.number()};
            if (mass<0 || ip.IXX<0 || ip.IYY<0 || ip.IZZ<0)
                throw std::invalid_argument("质量和主惯量不能为负");
            model.addPart(name,false,mass,cm,ip,row.angles());
        } else if (op=="pose") {
            const auto name=partName(row);
            if (!poses.insert(name).second) throw std::invalid_argument("重复初始位姿 " + name);
            auto& p=model.part(name);
            p.QG=row.point();
            p.REULER=row.angles();
        } else if (op=="mesh") {
            const auto name=partName(row);
            if (!meshes.insert(name).second) throw std::invalid_argument("重复网格 " + name);
            auto& p=model.part(name);
            p.segments=row.number<int>();
            p.youngPa=row.number();
            p.areaM2=row.number();
            p.beamInertiaM4=row.number();
            if (p.segments<1 || p.youngPa<=0 || p.areaM2<=0 ||
                p.beamInertiaM4<=0)
                throw std::invalid_argument("分段数、E、A、I 必须为正，边缘距离不能为负");
        } else if (op=="joint") {
            const auto name=row.word();
            const auto i=partName(row);
            const auto a=row.point();
            const auto j=partName(row);
            model.addRevolute(name,i,a,j,row.point());
        } else if (op=="port") {
            const auto joint=jointName(row);
            const auto part=partName(row);
            model.addPort(joint,part,row.point());
        } else if (op=="drive") {
            const auto name=jointName(row);
            if (!drives.insert(name).second) throw std::invalid_argument("重复驱动 " + name);
            // 保留表达式内部空格，语法由驱动模块解释。
            std::string expr;
            if (!std::getline(row.input >> std::ws,expr))
                throw std::invalid_argument("缺少驱动函数");
            expr.erase(expr.find_last_not_of(" \t\r\n")+1);
            model.addMotion(name,expr);
        } else if (op=="gravity") {
            if (gravitySet) throw std::invalid_argument("重复重力");
            gravitySet=true;
            model.ACCGRAV={row.number(),row.number(),row.number()};
        } else if (op=="sample") {
            if (sampleSet) throw std::invalid_argument("重复采样");
            sampleSet=true;
            settings.START_TIME=row.number();
            settings.END_TIME=row.number();
            settings.NUMBER_OF_STEPS=row.number<int>();
            if (settings.END_TIME<=settings.START_TIME || settings.NUMBER_OF_STEPS<1)
                throw std::invalid_argument("采样终点须晚于起点，间隔数须为正");
        } else if (op=="load") {
            Load load;
            load.name=row.word();
            load.part=partName(row);
            load.point=row.point(); // 作用点始终使用构件局部坐标，mm
            const auto frame=row.word();
            if (frame!="body" && frame!="global")
                throw std::invalid_argument("力的坐标系应为 global 或 body");
            load.bodyFrame=frame=="body";
            if (!loads.emplace(load.name,model.loads.size()).second)
                throw std::invalid_argument("重复载荷 " + load.name);
            model.loads.push_back(std::move(load));
        } else if (op=="point") {
            const auto name=row.word();
            const auto it=loads.find(name);
            if (it==loads.end()) throw std::invalid_argument("未定义载荷 " + name);
            auto& history=model.loads.at(it->second).history;
            const LoadPoint p{row.number(),row.number(),row.number(),row.number()};
            if (!history.empty() && p.time<=history.back().time)
                throw std::invalid_argument("载荷时间须严格递增 " + name);
            history.push_back(p);
        } else {
            throw std::invalid_argument("未知指令 " + op);
        }
        row.finish();
    }
};
} // namespace

void readCase(const std::filesystem::path& path, adams::Model& model,
              adams::SimulationSettings& settings) {
    std::ifstream file(path,std::ios::binary);
    const auto source=path.u8string();
    if (!file) throw std::runtime_error("无法打开工况文件 " + source);
    Reader reader;
    std::size_t n=0;
    std::string line;
    while (std::getline(file,line)) {
        ++n;
        if (n==1 && line.compare(0,3,"\xEF\xBB\xBF")==0) line.erase(0,3);
        const auto comment=line.find('#');
        if (comment!=std::string::npos) line.erase(comment);
        try {
            reader.parse(line);
        } catch (const std::logic_error& e) {
            throw std::runtime_error(source+":"+std::to_string(n)+": "+e.what());
        }
    }
    if (file.bad() || !file.eof()) throw std::runtime_error(source+": 读取失败");
    if (reader.model.PARTS.empty()) throw std::runtime_error(source+": 缺少构件");
    for (const auto& load : reader.model.loads)
        if (load.history.empty()) throw std::runtime_error(source+": 缺少载荷时程 " + load.name);

    // 全文件通过检查后再替换，避免把上一工况的载荷带入下一工况。
    model=std::move(reader.model);
    settings=reader.settings;
}
} // namespace mech
