#pragma once
#include <filesystem>
#include "AdamsParameters/AdamsModel.h"

namespace mech {
// 从 UTF-8 工况文件构建新模型。读取失败抛出异常，保留调用方原有数据。
void readCase(const std::filesystem::path& path, adams::Model& model,
              adams::SimulationSettings& settings);
}
