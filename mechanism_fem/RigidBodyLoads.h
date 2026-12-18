#pragma once

#include "Model.h"

namespace mech {

// 计算当前姿态下已知刚体运动对应的等效节点载荷。
// 两个参考节点不必与质心重合。
std::vector<NodalLoad> rigidBodyEquivalentLoads(const Model& model);

}  // 命名空间结束
