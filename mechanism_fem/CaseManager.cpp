#include "CaseManager.h"
#include <stdexcept>

namespace mech {
CaseSelection selectedCases(const std::filesystem::path& projectRoot) {
    // ================= 用户集中修改区 =================
    // 直接按 F5 或不带参数运行脚本，程序读取这里的选择。
    // true 表示本次计算，false 表示跳过。多个 true 将依次计算。
    // 修改案例参数时打开该行对应的 .case 文件。
    // 新增案例时复制一行，修改名称和文件路径即可，无需改 main 或调试参数。
    struct Entry {
        bool enabled;
        const wchar_t* name;
        const wchar_t* file;
    };
    const Entry cases[] = {
        {true, L"Adams 01 四杆", L"cases/fourbar_01.case"},
        {true, L"Adams 02 四杆", L"cases/fourbar_02.case"},
        {false, L"带剪切载荷四杆", L"cases/fourbar_loaded.case"},
        {false, L"双闭环六杆共铰", L"cases/sixbar.case"},
    };

    // 相对路径统一以 mechanism_fem 工程目录为基准，与 VS 当前工作目录无关。
    // 也可以填绝对路径。结果按输入文件名分子目录，重名时自动添加序号。
    const std::filesystem::path outputDirectory = L"build/工况计算结果";
    // ================= 修改区结束 =====================

    CaseSelection selected;
    selected.outputRoot = outputDirectory.is_absolute()
        ? outputDirectory : projectRoot / outputDirectory;
    for (const auto& entry : cases) {
        if (!entry.enabled) continue;
        std::filesystem::path file(entry.file);
        if (file.is_relative()) file = projectRoot / file;
        if (!std::filesystem::is_regular_file(file))
            throw std::runtime_error("选定工况文件不存在：" + file.u8string());
        selected.files.push_back(file);
    }
    if (selected.files.empty())
        throw std::invalid_argument("CaseManager.cpp 中没有启用工况，请至少将一行设为 true");
    return selected;
}
}
