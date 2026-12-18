#pragma once
#include <filesystem>
namespace mech {
// Only reorganizes completed CSV output. No interpolation or force sign changes.
void exportOrigin(const std::filesystem::path& resultDirectory);
}
