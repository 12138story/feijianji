#pragma once
#include <map>
#include <vector>
#include "AdamsParameters/AdamsModel.h"

namespace mech {
// Absolute PART origin in global XY, mm, rad, s. Angles are unwrapped.
struct BodyPose {
    double x, y, theta, vx, vy, omega, ax, ay, alpha;
};
struct MotionFrame {
    double time;
    std::map<int, BodyPose> bodies; // PART ID, including ground
};

// The supplied assembly is the start pose. Drive increments must start at zero.
std::vector<MotionFrame> solveMotion(const adams::Model&, const adams::SimulationSettings&);
} // namespace mech
