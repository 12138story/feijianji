#include "Elements.h"
#include "RvNativeBeam.h"

#include <cmath>
#include <stdexcept>

namespace mech {

// 默认梁调用原 RV 空间梁，通过全局 ux、uy、rz 子矩阵用于平面分析。
ElementRegistry::ElementRegistry() { add("frame2d", rvNativeBeam); }

// 按类型名称保存新单元计算接口。
void ElementRegistry::add(const std::string& type, ElementFactory factory) {
    if (type.empty() || !factory) throw std::invalid_argument("单元注册名称或计算接口无效");
    factories_[type] = std::move(factory);
}

// 根据单元类型找到对应实现并计算该单元状态。
ElementState ElementRegistry::evaluate(const Model& model, const Element& element) const {
    const auto found = factories_.find(element.type);
    if (found == factories_.end()) throw std::invalid_argument("未知的单元类型：" + element.type);
    ElementState state = found->second(model, element);
    const size_t n = state.dofs.size();
    if (state.elementId != element.id || state.part != element.part || n == 0 ||
        state.stiffness.size() != n * n || state.load.size() != n ||
        (!state.mass.empty() && state.mass.size() != n * n))
        throw std::invalid_argument("单元适配器返回的矩阵或向量维数无效");
    if (state.mass.empty()) state.mass.assign(n * n, 0.0);
    state.bodyLoad.assign(n, 0.0);
    for (const DofKey& key : state.dofs) {
        const auto node = model.nodes.find(key.node);
        if (node == model.nodes.end() || node->second.part != element.part)
            throw std::invalid_argument("单元适配器返回的自由度无效");
    }
    for (double v : state.stiffness) if (!std::isfinite(v)) throw std::invalid_argument("单元刚度包含非有限数");
    for (double v : state.load) if (!std::isfinite(v)) throw std::invalid_argument("单元载荷包含非有限数");
    for (double v : state.mass) if (!std::isfinite(v)) throw std::invalid_argument("单元质量矩阵包含非有限数");
    return state;
}

// 解析平面梁参考实现：用于独立验证原 RV 梁；生产刚度由 rvNativeBeam 提供。
ElementState frame2D(const Model& model, const Element& element) {
    if (element.nodes.size() != 2 || element.nodes[0] == element.nodes[1] ||
        !(element.young > 0.0) || !(element.area > 0.0) || !(element.inertia > 0.0))
        throw std::invalid_argument("平面梁单元输入无效");
    const Node& a = model.nodes.at(element.nodes[0]);
    const Node& b = model.nodes.at(element.nodes[1]);
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double length = std::hypot(dx, dy);
    if (!(length > 0.0) || !std::isfinite(length)) throw std::invalid_argument("平面梁长度为零或无效");
    const double c = dx / length, s = dy / length;
    const double axial = element.young * element.area / length;
    const double bending = element.young * element.inertia;
    const double v = 12.0 * bending / (length * length * length);
    const double m = 6.0 * bending / (length * length);
    const double r = 4.0 * bending / length;
    const double h = 2.0 * bending / length;

    double local[6][6] = {};
    local[0][0] = axial; local[0][3] = -axial;
    local[3][0] = -axial; local[3][3] = axial;
    local[1][1] = v; local[1][2] = m; local[1][4] = -v; local[1][5] = m;
    local[2][1] = m; local[2][2] = r; local[2][4] = -m; local[2][5] = h;
    local[4][1] = -v; local[4][2] = -m; local[4][4] = v; local[4][5] = -m;
    local[5][1] = m; local[5][2] = h; local[5][4] = -m; local[5][5] = r;
    double transform[6][6] = {};
    for (int offset : {0, 3}) {
        transform[offset][offset] = c;
        transform[offset][offset + 1] = s;
        transform[offset + 1][offset] = -s;
        transform[offset + 1][offset + 1] = c;
        transform[offset + 2][offset + 2] = 1.0;
    }
    ElementState out;
    out.elementId = element.id;
    out.part = element.part;
    out.dofs = {{a.id, Dof::Ux}, {a.id, Dof::Uy}, {a.id, Dof::Rz},
                {b.id, Dof::Ux}, {b.id, Dof::Uy}, {b.id, Dof::Rz}};
    out.stiffness.assign(36, 0.0);
    out.load.assign(6, 0.0);
    out.mass.assign(36, 0.0);
    double localMass[6][6] = {};
    if (element.density > 0.0) {
        const double axialMass = element.density * element.area * length / 6.0;
        localMass[0][0] = 2 * axialMass; localMass[0][3] = axialMass;
        localMass[3][0] = axialMass; localMass[3][3] = 2 * axialMass;
        const double bmass = element.density * element.area * length / 420.0;
        const double l = length;
        const double block[4][4] = {
            {156, 22*l, 54, -13*l},
            {22*l, 4*l*l, 13*l, -3*l*l},
            {54, 13*l, 156, -22*l},
            {-13*l, -3*l*l, -22*l, 4*l*l}
        };
        const int indices[4] = {1, 2, 4, 5};
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j)
                localMass[indices[i]][indices[j]] = bmass * block[i][j];
    }
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 6; ++j)
            for (int p = 0; p < 6; ++p)
                for (int q = 0; q < 6; ++q)
                    out.stiffness[6 * i + j] += transform[p][i] * local[p][q] * transform[q][j];
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 6; ++j)
            for (int p = 0; p < 6; ++p)
                for (int q = 0; q < 6; ++q)
                    out.mass[6 * i + j] += transform[p][i] * localMass[p][q] * transform[q][j];
    return out;
}

}  // 命名空间结束
