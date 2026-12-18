#include "Model.h"

#include <cmath>
#include <set>
#include <stdexcept>
#include <tuple>

namespace mech {

// 按节点编号和自由度排序，供映射表稳定编号。
bool DofKey::operator<(const DofKey& other) const {
    return std::tie(node, dof) < std::tie(other.node, other.dof);
}

// 判断两个物理自由度是否相同。
bool DofKey::operator==(const DofKey& other) const {
    return node == other.node && dof == other.dof;
}

// 将内部自由度枚举转换为模型文件使用的名称。
const char* dofName(Dof dof) {
    switch (dof) {
    case Dof::Ux: return "ux";
    case Dof::Uy: return "uy";
    case Dof::Rz: return "rz";
    }
    return "unknown";
}

// 检查节点、单元、连接和载荷输入，防止重复质量或非法几何进入求解。
void Model::validate() const {
    if (nodes.empty() || elements.empty()) throw std::invalid_argument("模型必须包含节点和单元");
    if (!std::isfinite(gravityX) || !std::isfinite(gravityY))
        throw std::invalid_argument("重力加速度输入无效");
    for (const auto& [id, node] : nodes) {
        if (id != node.id || node.part == 0 || !std::isfinite(node.x) || !std::isfinite(node.y))
            throw std::invalid_argument("节点记录无效");
    }
    for (const auto& [id, element] : elements) {
        if (id != element.id || element.part == 0 || element.type.empty() || element.nodes.empty())
            throw std::invalid_argument("单元记录无效");
        for (int nodeId : element.nodes) {
            const auto found = nodes.find(nodeId);
            if (found == nodes.end() || found->second.part != element.part)
                throw std::invalid_argument("单元节点不存在或属于其他构件");
        }
        if (!std::isfinite(element.density) || element.density < 0.0)
            throw std::invalid_argument("单元密度无效");
        for (const auto& [name, value] : element.parameters)
            if (name.empty() || !std::isfinite(value))
                throw std::invalid_argument("单元参数无效");
    }
    for (const auto& [id, connection] : connections) {
        if (id != connection.id || connection.ports.empty())
            throw std::invalid_argument("连接记录无效");
        const bool pin = connection.type == ConnectionType::Pin2D;
        if (pin && (connection.ports.size() < 2 || !connection.dofs.empty()))
            throw std::invalid_argument("平面铰至少需要两个端口，且不能指定自定义自由度列表");
        std::set<int> pinNodes;
        for (const Port& port : connection.ports) {
            if (pin && !pinNodes.insert(port.node).second)
                throw std::invalid_argument("平面铰端口节点重复");
            const auto found = nodes.find(port.node);
            if (found == nodes.end() || found->second.part != port.part)
                throw std::invalid_argument("连接端口不存在或属于其他构件");
        }
    }
    for (const NodalLoad& load : loads) {
        const auto found = nodes.find(load.node);
        if (found == nodes.end() || found->second.part != load.part || !std::isfinite(load.value))
            throw std::invalid_argument("节点载荷无效");
    }
    for (const RigidBodyLoad& body : rigidBodyLoads) {
        const auto a = nodes.find(body.nodeA), b = nodes.find(body.nodeB);
        if (a == nodes.end() || b == nodes.end() || a->second.part != body.part ||
            b->second.part != body.part || body.nodeA == body.nodeB ||
            !(body.mass > 0.0) || body.inertiaZ < 0.0 ||
            !std::isfinite(body.mass) || !std::isfinite(body.cgX) ||
            !std::isfinite(body.cgY) || !std::isfinite(body.inertiaZ) ||
            !std::isfinite(body.accelerationX) || !std::isfinite(body.accelerationY) ||
            !std::isfinite(body.angularAcceleration))
            throw std::invalid_argument("刚体惯性载荷输入无效");
        if (std::hypot(a->second.x - b->second.x, a->second.y - b->second.y) == 0.0)
            throw std::invalid_argument("刚体惯性载荷的两个参考节点位置重合");
        for (const auto& [id, element] : elements)
            if (element.part == body.part && element.density != 0.0)
                throw std::invalid_argument("刚体载荷与梁密度同时设置会重复计入质量");
    }
    for (const auto& [key, acceleration] : knownAcceleration)
        if (!nodes.count(key.node) || !std::isfinite(acceleration))
            throw std::invalid_argument("已知加速度输入无效");
}

}  // 命名空间结束
