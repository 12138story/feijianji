#pragma once
#include <filesystem>
#include <vector>

namespace mech {
struct CaseSelection {
    std::filesystem::path outputRoot;
    std::vector<std::filesystem::path> files;
};
CaseSelection selectedCases(const std::filesystem::path& projectRoot);
}
