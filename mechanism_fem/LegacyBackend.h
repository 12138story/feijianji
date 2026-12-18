#pragma once

#include "Assembly.h"

namespace mech {

// 通过新适配器调用完整 RV 有限元静态分析流程。
std::vector<double> solveWithLegacyFem(const ReducedSystem& system,
                                       const std::vector<ElementState>& elements,
                                       const ReductionMap& reduction);

}  // 命名空间结束
