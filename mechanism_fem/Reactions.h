#pragma once

#include "Assembly.h"

namespace mech {

struct PortReaction {
    int connectionId = 0;
    size_t portIndex = 0;
    int part = 0;
    int node = 0;
    std::map<Dof, double> components;  // 连接作用在该端口构件上的反力分量
};

std::vector<PortReaction> recoverReactions(const Model& model, const ReductionMap& reduction,
                                           const std::vector<double>& physicalResidual);
double reactionValue(const std::vector<PortReaction>& reactions, int connectionId,
                     size_t portIndex, Dof dof);

}  // 命名空间结束
