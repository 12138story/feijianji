#pragma once

#include "Model.h"

#include <functional>
#include <map>

namespace mech {

struct ElementState {
    int elementId = 0;
    int part = 0;
    std::vector<DofKey> dofs;
    std::vector<double> stiffness;  // 按行存储的方阵
    std::vector<double> load;       // 原始构件侧的一致节点载荷
    std::vector<double> mass;       // 按行存储的一致质量矩阵，可省略
    std::vector<double> bodyLoad;  // 质量矩阵乘以重力与已知刚体加速度之差
};

using ElementFactory = std::function<ElementState(const Model&, const Element&)>;

class ElementRegistry {
public:
    ElementRegistry();
    void add(const std::string& type, ElementFactory factory);
    ElementState evaluate(const Model& model, const Element& element) const;

private:
    std::map<std::string, ElementFactory> factories_;
};

ElementState frame2D(const Model& model, const Element& element);

}  // 命名空间结束
