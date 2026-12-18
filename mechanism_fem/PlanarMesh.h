#pragma once

#include "Model.h"
#include "AdamsParameters/AdamsModel.h"
#include "PlanarMotion.h"
#include <map>

namespace mech {

struct MeshFrame {
    Model model;
    std::map<int,int> markerNode; // Moving joint markers only.
};

// Joint IDs are positive. Additional ground supports use unused positive IDs.
// Drive -motion.ID reports the moment on the moving side, positive about +Z.
MeshFrame buildMesh(const adams::Model&, const MotionFrame&);

} // namespace mech
