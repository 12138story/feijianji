#include "RigidBodyLoads.h"

#include <stdexcept>

namespace mech {

// 将已知刚体的重力、质心惯性力和转动惯性矩等效到参考节点。
std::vector<NodalLoad> rigidBodyEquivalentLoads(const Model& model) {
    std::vector<NodalLoad> loads;
    loads.reserve(model.rigidBodyLoads.size() * 6);
    for (const RigidBodyLoad& body : model.rigidBodyLoads) {
        const Node& a = model.nodes.at(body.nodeA);
        const Node& b = model.nodes.at(body.nodeB);
        const double dx = b.x - a.x, dy = b.y - a.y;
        const double lengthSquared = dx * dx + dy * dy;
        const double fractionB = ((body.cgX - a.x) * dx + (body.cgY - a.y) * dy) / lengthSquared;
        const double fractionA = 1.0 - fractionB;
        const double offsetX = body.cgX - (a.x + fractionB * dx);
        const double offsetY = body.cgY - (a.y + fractionB * dy);
        const double forceX = body.mass * (model.gravityX - body.accelerationX);
        const double forceY = body.mass * (model.gravityY - body.accelerationY);
        const double moment = -body.inertiaZ * body.angularAcceleration;

        // 虚功等效：质心位移为两参考节点位移的加权和，再加上转角引起的偏心位移。
        // 质心转角取两参考节点转角按位置比例的加权和。
        for (const auto [node, weight] : {std::pair<int, double>{body.nodeA, fractionA},
                                          std::pair<int, double>{body.nodeB, fractionB}}) {
            loads.push_back({body.part, node, Dof::Ux, weight * forceX});
            loads.push_back({body.part, node, Dof::Uy, weight * forceY});
            loads.push_back({body.part, node, Dof::Rz,
                             weight * (-offsetY * forceX + offsetX * forceY + moment)});
        }
    }
    return loads;
}

}  // 命名空间结束
