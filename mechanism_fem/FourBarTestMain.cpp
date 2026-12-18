#include "PlanarRun.h"
#include "PlotDataExport.h"
#include "PlanarCase.h"
#include "CaseManager.h"
#include "FourBarInput.h"
#include <iostream>
#include <fstream>
#include <chrono>
#define NOMINMAX
#include <windows.h>

namespace fs=std::filesystem;
int wmain(int argc,wchar_t** argv) {
    SetConsoleOutputCP(CP_UTF8);
    try {
        if(argc==3 && std::wstring(argv[1])==L"--export-origin") {
            mech::exportOrigin(fs::path(argv[2]));
            std::cout<<"Origin制图表已生成\n";
            return 0;
        }
        fs::path output;
        std::vector<fs::path> cases;
        bool test=false,six=false;
        for(int i=1;i<argc;++i) {
            const std::wstring a=argv[i];
            if(a==L"--self-test") test=true;
            else if(a==L"--six") six=true;
            else if(a==L"--case" && i+1<argc) cases.emplace_back(argv[++i]);
            else if(output.empty() && a.front()!=L'-') output=a;
            else throw std::invalid_argument("FourBarTest.exe [输出目录] [--case 文件 ... | --six | --self-test]");
        }
        if(test) { mech::checkPlanar(); mech::runFourBarInputChecks(); return 0; }
        if(six && !cases.empty()) throw std::invalid_argument("请分别运行六杆示例和文件工况");
        const auto build=fs::absolute(argv[0]).parent_path().parent_path();
        // 无启动参数时使用集中案例管理，不再要求用户配置 VS 调试参数。
        if(argc==1) {
            const auto selected=mech::selectedCases(build.parent_path());
            output=selected.outputRoot;
            cases=selected.files;
            std::cout<<"当前案例选择来自 CaseManager.cpp\n";
        }
        if(output.empty()) output=build/(six?"sixbar":cases.empty()?"fourbar_cpp":"cases");
        if(cases.empty()) cases.emplace_back();
        for(const auto& file:cases) {
            std::cout<<"输入工况 "<<(file.empty()?"内置参数":file.u8string())<<'\n';
            adams::Model m;
            adams::SimulationSettings settings;
            if(!file.empty()) mech::readCase(file,m,settings);
            else if(six) m=mech::sixBarExample();
            else {m=adams::makeModel();settings=adams::makeSimulationSettings();}
            auto dest=file.empty()?output:output/file.stem();
            if(dest.filename().empty()) dest=dest.parent_path();
            auto parent=dest.parent_path();
            if(parent.empty()) parent=".";
            fs::create_directories(parent);
            if(fs::exists(dest)) {
                auto base=dest;
                int k=1;
                while(fs::exists(dest)) {dest=base;dest+="_"+std::to_string(k++);}
            }
            auto temp=dest;
            temp+=".partial-"+std::to_string(GetCurrentProcessId());
            if(!fs::create_directory(temp)) throw std::runtime_error("临时结果目录已存在");
            if(!file.empty()) fs::copy_file(file,temp/"input.case");
            mech::runPlanar(m,settings,temp);
            fs::rename(temp,dest);
            std::cout<<"结果目录 "<<fs::absolute(dest).u8string()<<'\n';
        }
        return 0;
    } catch(const std::exception& e) {
        std::cerr<<"计算失败 "<<e.what()<<'\n';
        return 1;
    }
}
