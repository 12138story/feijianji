#pragma once
#include "AdamsParameters/AdamsModel.h"
#include "FourBarInput.h"

namespace mech {
AdamsFourBarInput prepareAdamsModel(const adams::Model& model,
                                  const adams::SimulationSettings& settings);
std::string serializeAdamsModel(const adams::Model& model);
} // namespace mech
