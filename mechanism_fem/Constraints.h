#pragma once

#include "Elements.h"

namespace mech {

struct Equality {
    DofKey a;
    DofKey b;
};

struct PrescribedValue {
    DofKey key;
    double value = 0.0;
};

struct ConstraintRules {
    std::vector<Equality> equalities;
    std::vector<PrescribedValue> prescribed;
};

ConstraintRules makeConstraintRules(const Model& model);

struct ReductionMap {
    std::vector<DofKey> fullDofs;
    std::map<DofKey, int> fullIndex;
    std::vector<int> reducedIndex;  // 负一表示该自由度为已知规定值
    std::vector<double> q0;
    int unknownCount = 0;

    int index(const DofKey& key) const;
    std::vector<double> expand(const std::vector<double>& reduced) const;
};

ReductionMap reduceDofs(const Model& model, const std::vector<ElementState>& elements,
                        const ConstraintRules& rules);

}  // 命名空间结束
