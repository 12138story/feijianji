#include "Constraints.h"

#include <cmath>
#include <numeric>
#include <set>
#include <stdexcept>

namespace mech {

// 将模型连接转换成铰链自由度相等与规定值规则。
ConstraintRules makeConstraintRules(const Model& model)
{
    ConstraintRules rules;
    for (const auto& [id, connection] : model.connections)
    {
        if (connection.type == ConnectionType::Pin2D)
        {
            if (connection.ports.size() < 2 || !connection.dofs.empty())
                throw std::invalid_argument("平面铰至少需要两个端口，且不能指定自定义自由度列表");
            const Node& a = model.nodes.at(connection.ports[0].node);
            std::set<int> seen{a.id};
            for (size_t i = 1; i < connection.ports.size(); ++i) {
                const Node& b = model.nodes.at(connection.ports[i].node);
                const double scale = 1.0 + std::hypot(a.x, a.y) + std::hypot(b.x, b.y);
                if (!seen.insert(b.id).second || std::hypot(a.x - b.x, a.y - b.y) > 1e-10 * scale)
                    throw std::invalid_argument("平面铰各端口必须是编号不同且位置重合的节点");
                rules.equalities.push_back({{a.id, Dof::Ux}, {b.id, Dof::Ux}});
                rules.equalities.push_back({{a.id, Dof::Uy}, {b.id, Dof::Uy}});
            }
        } else if (connection.type == ConnectionType::Support) {
            if (connection.ports.size() != 1 || !std::isfinite(connection.value))
                throw std::invalid_argument("支座必须有一个端口，且规定值必须为有限数");
            const std::vector<Dof> defaults{Dof::Ux, Dof::Uy};
            const auto& dofs = connection.dofs.empty() ? defaults : connection.dofs;
            for (Dof dof : dofs)
                rules.prescribed.push_back({{connection.ports[0].node, dof}, connection.value});
        } else if (connection.type == ConnectionType::Prescribed) {
            if (connection.ports.size() != 1 || connection.dofs.size() != 1 ||
                !std::isfinite(connection.value))
                throw std::invalid_argument("规定位移连接必须有一个端口和一个自由度");
            rules.prescribed.push_back({{connection.ports[0].node, connection.dofs[0]},
                                        connection.value});
        } else {
            throw std::invalid_argument("不支持该连接类型");
        }
    }
    return rules;
}

// 查询物理自由度在完整向量中的位置。
int ReductionMap::index(const DofKey& key) const {
    const auto found = fullIndex.find(key);
    if (found == fullIndex.end()) throw std::invalid_argument("未找到指定的物理自由度");
    return found->second;
}

// 把求得的缩减位移恢复到每个原始节点自由度。
std::vector<double> ReductionMap::expand(const std::vector<double>& reduced) const {
    if (static_cast<int>(reduced.size()) != unknownCount)
        throw std::invalid_argument("缩减位移向量长度不匹配");
    std::vector<double> full(fullDofs.size());
    for (size_t i = 0; i < full.size(); ++i)
        full[i] = reducedIndex[i] < 0 ? q0[i] : reduced[reducedIndex[i]] + q0[i];
    return full;
}

// 合并理想铰两侧平移自由度并剔除规定自由度，生成求解索引。
ReductionMap reduceDofs(const Model& model, const std::vector<ElementState>& elements,
                        const ConstraintRules& rules) {
    ReductionMap out;
    for (const ElementState& element : elements)
        for (const DofKey& key : element.dofs) out.fullIndex.emplace(key, 0);
    for (const NodalLoad& load : model.loads)
        if (!out.fullIndex.count({load.node, load.dof}))
            throw std::invalid_argument("载荷引用的自由度未包含在单元中");
    for (const auto& [key, acceleration] : model.knownAcceleration)
        if (!out.fullIndex.count(key))
            throw std::invalid_argument("加速度引用的自由度未包含在单元中");
    int count = 0;
    for (auto& [key, index] : out.fullIndex) {
        index = count++;
        out.fullDofs.push_back(key);
    }
    std::vector<int> parent(count);
    std::iota(parent.begin(), parent.end(), 0);
    auto root = [&](int x) {
        while (parent[x] != x) {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        return x;
    };
    for (const Equality& eq : rules.equalities) {
        const int a = root(out.index(eq.a)), b = root(out.index(eq.b));
        if (a != b) parent[b] = a;
    }
    std::map<int, double> fixed;
    for (const PrescribedValue& prescription : rules.prescribed) {
        const int group = root(out.index(prescription.key));
        const auto found = fixed.find(group);
        if (found != fixed.end() && std::abs(found->second - prescription.value) >
            1e-10 * (1.0 + std::abs(found->second) + std::abs(prescription.value)))
            throw std::invalid_argument("同一合并自由度组的规定值相互冲突");
        fixed[group] = prescription.value;
    }
    std::map<int, int> freeGroups;
    out.reducedIndex.resize(count, -1);
    out.q0.resize(count, 0.0);
    for (int i = 0; i < count; ++i)
    {
        const int group = root(i);
        const auto prescribed = fixed.find(group);
        if (prescribed != fixed.end()) out.q0[i] = prescribed->second;
        else {
            const auto [found, inserted] = freeGroups.emplace(group, out.unknownCount);
            if (inserted) ++out.unknownCount;
            out.reducedIndex[i] = found->second;
        }
    }
    return out;
}

}  // 命名空间结束
