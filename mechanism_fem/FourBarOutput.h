#pragma once

#include "FourBarInput.h"
#include "Analysis.h"

#include <string>
#include <functional>
#include <filesystem>

namespace mech {
void writeFourBarResults(const FourBarParameters& parameters, 
                         const std::filesystem::path& outputDirectory,
                         const std::function<void(int, FourBarPose&, AnalysisResult&)>& sampleResult);
}

