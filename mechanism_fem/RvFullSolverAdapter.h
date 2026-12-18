#pragma once
#include "Assembly.h"

namespace mech {
std::vector<double> runFullRvSolver(const std::vector<ElementState>& elements,
                                   const ReductionMap& reduction, const ReducedSystem& system);
}
