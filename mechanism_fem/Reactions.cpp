#include "Reactions.h"

#include <stdexcept>

namespace mech {

// 从原始节点平衡残差中提取各铰链端口及支座的反力。
std::vector<PortReaction> recoverReactions(const Model& model, const ReductionMap& reduction,
                                           const std::vector<double>& residual) {
    if (residual.size() != reduction.fullDofs.size())
        throw std::invalid_argument("物理节点残差向量长度不匹配");
    std::map<DofKey, int> owners;
    std::vector<PortReaction> out;
    const std::vector<Dof> translations{Dof::Ux, Dof::Uy};
    for (const auto& [id, connection] : model.connections) {
        const bool translationsOnly = connection.type == ConnectionType::Pin2D ||
            (connection.type == ConnectionType::Support && connection.dofs.empty());
        const auto& dofs = translationsOnly ? translations : connection.dofs;
        // 多端口铰逐侧读取原始残差，不假设任意两侧反力互为相反数。
        for (size_t portIndex = 0; portIndex < connection.ports.size(); ++portIndex) {
            const Port& port = connection.ports[portIndex];
            PortReaction reaction{id, portIndex, port.part, port.node, {}};
            for (Dof dof : dofs) {
                const DofKey key{port.node, dof};
                if (++owners[key] > 1)
                    throw std::runtime_error("多个连接共用同侧自由度，无法唯一分解各连接反力");
                reaction.components[dof] = residual[reduction.index(key)];
            }
            out.push_back(std::move(reaction));
        }
    }
    return out;
}

// 按连接编号、端口和自由度查询单个反力分量。
double reactionValue(const std::vector<PortReaction>& reactions, int connectionId,
                     size_t portIndex, Dof dof) {
    for (const PortReaction& reaction : reactions)
        if (reaction.connectionId == connectionId && reaction.portIndex == portIndex) {
            const auto found = reaction.components.find(dof);
            if (found != reaction.components.end()) return found->second;
        }
    throw std::invalid_argument("未找到指定的反力分量");
}

}  // 命名空间结束
