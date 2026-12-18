#include "RvNativeBeam.h"
#include "CFEMPreprocessor.h"

#include <cmath>
#include <stdexcept>

namespace mech {

// 使用原 RV 的 12 自由度 Euler 梁；平面问题保留全局 ux、uy、rz。
// 单元局部轴定义、材料剪切模量、局部刚度和坐标变换全部由原代码完成。
ElementState rvNativeBeam(const Model& model, const Element& element) {
    if (element.nodes.size() != 2 || element.nodes[0] == element.nodes[1] ||
        !(element.young > 0) || !(element.area > 0) || !(element.inertia > 0))
        throw std::invalid_argument("原求解器梁单元输入无效");
    const Node& a = model.nodes.at(element.nodes[0]);
    const Node& b = model.nodes.at(element.nodes[1]);
    if (!(std::hypot(b.x - a.x, b.y - a.y) > 0))
        throw std::invalid_argument("原求解器梁单元两端节点位置重合");

    // 原 CTanVector::Sum 使用 cblas_dasum，混合正负方向的局部轴可能不正交。
    // 将平面杆反射到第一象限交给原梁，随后按极向量/轴向量规则变换回来。
    // 这是坐标基变换，不替换原梁的刚度公式或修改原求解器源码。
    const double sx = b.x < a.x ? -1.0 : 1.0;
    const double sy = b.y < a.y ? -1.0 : 1.0;

    CFEMPreprocessor prep;
    prep.InsertNode(a.id, 0.0, 0.0, 0.0);
    prep.InsertNode(b.id, std::abs(b.x-a.x), std::abs(b.y-a.y), 0.0);
    prep.InsertElemType(1, 1); // 原注册表索引 1：RV 自带 Euler 空间梁。
    prep.InsertMat(1, std::string("EX"), element.young);
    prep.InsertMat(1, std::string("PRXY"), 0.3);
    // 平面输入只给一个抗弯惯性矩，两个方向取相同值，绕梁轴扭转不参与平面解。
    double section[] = {element.inertia, element.inertia, 2 * element.inertia, element.area};
    prep.InsertRealConst(1, 4, section);
    int nodes[] = {a.id, b.id};
    prep.InsertElem(1, 1, 1, 1, 2, nodes);
    prep.ConstructPrepDataMap();

    CSparseMatrix nativeStiffness;
    prep.ElemList.at(1)->GenStiffMatrix(CFEMPreprocessor::InnerElemTypeList, nativeStiffness);
    if (!nativeStiffness.pCSR_FORMAT)
        throw std::runtime_error("原求解器梁单元未返回稀疏刚度矩阵");
    CDenseMatrix full;
    CSparseMatrix::ConvertCSRToDense(*nativeStiffness.pCSR_FORMAT, full);
    if (full.RowCount != 12 || full.ColumnCount != 12)
        throw std::runtime_error("原求解器梁单元返回的刚度矩阵维数不符合要求");

    ElementState state;
    state.elementId = element.id;
    state.part = element.part;
    state.dofs = {{a.id,Dof::Ux},{a.id,Dof::Uy},{a.id,Dof::Rz},
                  {b.id,Dof::Ux},{b.id,Dof::Uy},{b.id,Dof::Rz}};
    state.stiffness.resize(36);
    state.load.assign(6, 0.0);
    state.mass.assign(36, 0.0);
    const int planar[] = {0, 1, 5, 6, 7, 11};
    // 平移是极向量；绕 Z 的转角是轴向量，反射时符号为 sx*sy。
    const double signs[] = {sx, sy, sx*sy, sx, sy, sx*sy};
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 6; ++j)
            state.stiffness[6*i+j] = signs[i] * full.Values[12*planar[i]+planar[j]] * signs[j];
    full.DeleteDenseDataSpace();

    // 原 RV 静态梁未提供质量矩阵；仅旧均匀梁测试通过附加模块提供一致质量。
    // 四杆默认密度为零，使用指定质心惯量的已知运动载荷。
    if (element.density > 0) state.mass = frame2D(model, element).mass;
    return state;
}
}  // 命名空间结束
