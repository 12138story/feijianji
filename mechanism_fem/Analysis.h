#pragma once

#include "LegacyBackend.h"
#include "Reactions.h"

namespace mech {

struct AnalysisResult {
    std::map<DofKey, double> displacement;
    std::vector<PortReaction> reactions;
    int fullDofCount = 0;
    int unknownCount = 0;
    double relativeEquationResidual = 0.0;
};

AnalysisResult analyze(const Model& model, const ElementRegistry& registry);

}  // 命名空间结束
