#include "LegacyBackend.h"

#include "RvFullSolverAdapter.h"

#include "MatrixDiagnostics.h"
#include <cmath>
#include <stdexcept>

namespace mech {

// 校验机构缩减方程，再调用完整 RV 有限元静态分析入口。
std::vector<double> solveWithLegacyFem(const ReducedSystem& system,
                                       const std::vector<ElementState>& elements,
                                       const ReductionMap& reduction) {
    diagnoseReducedSystem(system);
    if (system.rhs.empty()) return {};

    std::vector<double> solution = runFullRvSolver(elements, reduction, system);
    for (double value : solution)
        if (!std::isfinite(value)) throw std::runtime_error("原求解器返回的位移包含非有限数");
    if (relativeResidual(system, solution) > 1e-8)
        throw std::runtime_error("原求解器返回的解未通过方程残差校验");
    return solution;
}

}  // 命名空间结束
