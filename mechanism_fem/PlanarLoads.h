#pragma once
#include "PlanarMesh.h"

namespace mech {

// Append once per fresh mesh. Point is PART-local XY (mm, Z=0). Force (N)
// is global unless bodyFrame; positive torque (N mm) is about global +Z.
// Interpolate components linearly in their specified frame at time (s).
// Hold first/last values outside the history; one sample is constant.
// Include zero endpoints for a finite shear pulse. Each entry acts on
// one part only; specify the opposing blade's load separately if needed.
// Attach by rigid offset to the nearest point of the part's frame2d mesh,
// clamping beyond ends. Distinct equally near attachments are ambiguous.
// Invalid input throws std::invalid_argument without appending any loads.
struct AppliedSample { double x,y,fx,fy,moment; };
void applyLoads(const adams::Model&, const MotionFrame&, MeshFrame&,std::vector<AppliedSample>* actual=nullptr);
void checkLoads();

} // namespace mech
