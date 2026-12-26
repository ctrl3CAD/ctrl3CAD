#pragma once

// A structure's bars, supports, loads and their combinations as IFC4's structural analysis model
// (IfcStructuralAnalysisModel): what programs for the analysis of structures take in.

#include <string>

#include "ctrl3d/core/StructuralModel.h"

namespace ctrl3d::geom {

// 'created' as "2026-12-26T10:00:00"; empty: now. In metres and newtons, Z up.
bool exportStructuralIfc(const core::StructuralModel& model, const std::string& path, std::string& error, const std::string& created = {});

}  // namespace ctrl3d::geom
