#include "Assembly.h"
#include "RigidBodyLoads.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace mech {

// 计算各单元刚度与质量，并根据已知加速度形成体载荷。
std::vector<ElementState> evaluateElements(const Model& model, const ElementRegistry& registry) {
    std::vector<ElementState> states;
    states.reserve(model.elements.size());
    for (const auto& [id, element] : model.elements) {
        ElementState state = registry.evaluate(model, element);
        const size_t n = state.dofs.size();
        for (size_t i = 0; i < n; ++i)
            for (size_t j = 0; j < n; ++j) {
                const auto acceleration = model.knownAcceleration.find(state.dofs[j]);
                const double a = acceleration == model.knownAcceleration.end() ? 0.0 : acceleration->second;
                const double g = state.dofs[j].dof == Dof::Ux ? model.gravityX :
                                 state.dofs[j].dof == Dof::Uy ? model.gravityY : 0.0;
                state.bodyLoad[i] += state.mass[n * i + j] * (g - a);
            }
        states.push_back(std::move(state));
    }
    return states;
}

// 按自由度映射直接组装缩减刚度方程和右端载荷。
ReducedSystem assembleReduced(const Model& model, const std::vector<ElementState>& elements,
                              const ReductionMap& reduction) {
    ReducedSystem out;
    out.stiffness.resize(reduction.unknownCount);
    out.rhs.resize(reduction.unknownCount, 0.0);
    for (const ElementState& element : elements) {
        const size_t n = element.dofs.size();
        for (size_t i = 0; i < n; ++i) {
            const int physicalRow = reduction.index(element.dofs[i]);
            const int row = reduction.reducedIndex[physicalRow];
            if (row < 0) continue;
            out.rhs[row] += element.load[i] + element.bodyLoad[i];
            for (size_t j = 0; j < n; ++j) {
                const int physicalCol = reduction.index(element.dofs[j]);
                const double stiffness = element.stiffness[n * i + j];
                const int col = reduction.reducedIndex[physicalCol];
                if (col >= 0) out.stiffness[row][col] += stiffness;
                out.rhs[row] -= stiffness * reduction.q0[physicalCol];
            }
        }
    }
    std::vector<NodalLoad> loads = model.loads;
    const auto bodyLoads = rigidBodyEquivalentLoads(model);
    loads.insert(loads.end(), bodyLoads.begin(), bodyLoads.end());
    for (const NodalLoad& load : loads) {
        const int row = reduction.reducedIndex[reduction.index({load.node, load.dof})];
        if (row >= 0) out.rhs[row] += load.value;
    }
    return out;
}

// 回到未合并的节点自由度，计算用于恢复连接反力的平衡残差。
std::vector<double> physicalResidual(const Model& model, const std::vector<ElementState>& elements,
                                     const ReductionMap& reduction, const std::vector<double>& full) {
    if (full.size() != reduction.fullDofs.size()) throw std::invalid_argument("完整位移向量长度不匹配");
    std::vector<double> residual(full.size(), 0.0);
    for (const ElementState& element : elements) {
        const size_t n = element.dofs.size();
        for (size_t i = 0; i < n; ++i) {
            const int row = reduction.index(element.dofs[i]);
            residual[row] -= element.load[i] + element.bodyLoad[i];
            for (size_t j = 0; j < n; ++j)
                residual[row] += element.stiffness[n * i + j] * full[reduction.index(element.dofs[j])];
        }
    }
    std::vector<NodalLoad> loads = model.loads;
    const auto bodyLoads = rigidBodyEquivalentLoads(model);
    loads.insert(loads.end(), bodyLoads.begin(), bodyLoads.end());
    for (const NodalLoad& load : loads)
        residual[reduction.index({load.node, load.dof})] -= load.value;
    return residual;
}

// 计算缩减方程的无量纲最大残差，用于检查数值求解质量。
double relativeResidual(const ReducedSystem& system, const std::vector<double>& reduced) {
    if (system.rhs.size() != reduced.size()) throw std::invalid_argument("缩减位移向量长度不匹配");
    double maxError = 0.0, scale = 1.0;
    for (size_t i = 0; i < reduced.size(); ++i) {
        double computed = 0.0, rowScale = 0.0;
        for (const auto& [j, value] : system.stiffness[i]) {
            computed += value * reduced[j];
            rowScale += std::abs(value) * std::abs(reduced[j]);
        }
        maxError = std::max(maxError, std::abs(computed - system.rhs[i]));
        scale = std::max(scale, std::abs(system.rhs[i]) + rowScale);
    }
    return maxError / scale;
}

}  // 命名空间结束
