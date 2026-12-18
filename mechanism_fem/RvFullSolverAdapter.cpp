#include "RvFullSolverAdapter.h"
#include "CFEMSolver.h"

#include <mutex>
#include <numeric>
#include <stdexcept>

namespace mech {
namespace {
// 在原有单元注册表中临时注册矩阵单元；不修改原始源码或原有单元类型。
void matrixElement(std::vector<CNode*>& nodes, CMaterials*&, CRealConstant*& constants,
                   CSparseMatrix& output) {
    const int n = static_cast<int>(nodes.size());
    if (!constants || constants->ParaList.size() != static_cast<size_t>(n * n))
        throw std::invalid_argument("原求解器矩阵适配单元维数不匹配");
    output.CreateDenseObj();
    output.pDENSE_FORMAT->CreateDenseDataSpace(n, n, constants->ParaList.data());
}

struct RegistryScope {
    size_t previousSize = CFEMPreprocessor::InnerElemTypeList.size();
    ~RegistryScope() { CFEMPreprocessor::InnerElemTypeList.resize(previousSize); }
};

// 每个原始单元独立投影到消元自由度，最终的全局刚度由 RV 自己装配。
void insertMatrixElement(CFEMPreprocessor& prep, int id, const std::vector<int>& nodes,
                         const std::vector<double>& stiffness) {
    tagInnerElemPara type;
    type.NodeCount = static_cast<int>(nodes.size());
    type.FreedomCount = type.NodeCount;
    type.FreedomNotationlist = {1};
    type.pGenStiffMatrix = matrixElement;
    const int innerType = static_cast<int>(CFEMPreprocessor::InnerElemTypeList.size());
    CFEMPreprocessor::InnerElemTypeList.push_back(type);
    prep.InsertElemType(id, innerType);
    prep.InsertRealConst(id, static_cast<int>(stiffness.size()), stiffness.data());
    prep.InsertElem(id, id, 0, id, static_cast<int>(nodes.size()), const_cast<int*>(nodes.data()));
}
}  // 内部命名空间结束

// 完整调用 RV 预处理、自由度编号、单元装配、边界消元、求解及位移恢复流程。
// 机构约束投影与惯性载荷准备在新模块完成；保留原始节点残差用于恢复铰链反力。
std::vector<double> runFullRvSolver(const std::vector<ElementState>& elements,
                                   const ReductionMap& reduction, const ReducedSystem& system) {
    static std::mutex registryMutex;
    const std::lock_guard<std::mutex> lock(registryMutex);
    RegistryScope registryScope;
    CFEMPreprocessor prep;
    const int n = reduction.unknownCount;
    for (int i = 0; i < n; ++i) {
        // 这是消元坐标节点，编号与物理节点不同；一个节点代表一个独立未知量。
        prep.InsertNode(i + 1, 0.0, 0.0, 0.0);
        prep.InsertBoundaryCondition(i + 1, 1001, system.rhs[i]);
    }
    int id = 0;
    for (const ElementState& element : elements) {
        std::map<int, int> local;
        for (const DofKey& key : element.dofs) {
            const int index = reduction.reducedIndex[reduction.index(key)];
            if (index >= 0) local.emplace(index, 0);
        }
        if (local.empty()) continue;
        std::vector<int> nodes;
        for (auto& [index, offset] : local) {
            offset = static_cast<int>(nodes.size());
            nodes.push_back(index + 1);
        }
        const size_t size = nodes.size(), originalSize = element.dofs.size();
        std::vector<double> stiffness(size * size, 0.0);
        for (size_t i = 0; i < originalSize; ++i) {
            const int row = reduction.reducedIndex[reduction.index(element.dofs[i])];
            if (row < 0) continue;
            for (size_t j = 0; j < originalSize; ++j) {
                const int col = reduction.reducedIndex[reduction.index(element.dofs[j])];
                if (col >= 0)
                    stiffness[size * local.at(row) + local.at(col)] += element.stiffness[originalSize * i + j];
            }
        }
        insertMatrixElement(prep, ++id, nodes, stiffness);
    }
    // 为原静态求解入口提供独立的零位移参考，避免空固定自由度矩阵。
    // 该参考与所有物理未知量没有耦合，不改变机构解。
    prep.InsertNode(n + 1, 0.0, 0.0, 0.0);
    prep.InsertBoundaryCondition(n + 1, 1, 0.0);
    insertMatrixElement(prep, ++id, {n + 1}, {1.0});

    CFEMSolver solver;
    solver.SolveFEMModel(0, prep);
    if (solver.TotalUValue.size() != static_cast<size_t>(n + 1))
        throw std::runtime_error("原求解器返回的结果向量维数不符合要求");
    return {solver.TotalUValue.begin(), solver.TotalUValue.begin() + n};
}
}  // 命名空间结束
