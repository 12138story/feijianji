#include "Analysis.h"

#include <stdexcept>

namespace mech {

// 串联 RV 原生单元计算、机构约束适配、RV 完整静态分析和节点反力恢复。
AnalysisResult analyze(const Model& model, const ElementRegistry& registry) {
    model.validate();
    const auto elements = evaluateElements(model, registry);
    const auto rules = makeConstraintRules(model);
    const auto reduction = reduceDofs(model, elements, rules);
    const auto system = assembleReduced(model, elements, reduction);
    const auto reduced = solveWithLegacyFem(system, elements, reduction);
    const auto full = reduction.expand(reduced);
    const auto residual = physicalResidual(model, elements, reduction, full);

    AnalysisResult out;
    out.fullDofCount = static_cast<int>(full.size());
    out.unknownCount = reduction.unknownCount;
    out.relativeEquationResidual = relativeResidual(system, reduced);
    for (size_t i = 0; i < full.size(); ++i)
        out.displacement[reduction.fullDofs[i]] = full[i];
    out.reactions = recoverReactions(model, reduction, residual);
    return out;
}

}  // 命名空间结束
