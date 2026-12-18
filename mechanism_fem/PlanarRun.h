#pragma once
#include "PlanarMesh.h"
#include "Analysis.h"
#include <filesystem>

namespace mech {
void runPlanar(const adams::Model&, const adams::SimulationSettings&, const std::filesystem::path&);
void checkPlanar();
adams::Model sixBarExample();
}
