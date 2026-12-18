#pragma once
#include "Elements.h"

namespace mech {
// 通过 RV 原生节点、材料、实常数、预处理和梁单元接口计算平面子矩阵。
ElementState rvNativeBeam(const Model& model, const Element& element);
}
