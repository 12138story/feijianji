#pragma once

#include "Constraints.h"

namespace mech {

struct ReducedSystem {
    std::vector<std::map<int, double>> stiffness;
    std::vector<double> rhs;
};

std::vector<ElementState> evaluateElements(const Model& model, const ElementRegistry& registry);
ReducedSystem assembleReduced(const Model& model, const std::vector<ElementState>& elements,
                              const ReductionMap& reduction);
std::vector<double> physicalResidual(const Model& model, const std::vector<ElementState>& elements,
                                     const ReductionMap& reduction, const std::vector<double>& full);
double relativeResidual(const ReducedSystem& system, const std::vector<double>& reduced);

}  // 命名空间结束
