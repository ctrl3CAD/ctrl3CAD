#pragma once

// Bodies that are only triangles (a robot's links out of STL files) in a drawing's view: their
// outline and sharp edges, hidden lines taken away, and what they cover of the exact bodies' edges.

#include <vector>

#include "ctrl3d/core/Drawing.h"
#include "ctrl3d/geom/Kernel.h"

namespace ctrl3d::geom {

// 'meshes' and 'solids' hold nine numbers a triangle, in model coordinates; 'view' has the edges of
// the solids already and gets those of the meshes.
void drawMeshes(ProjectedView& view, const std::vector<float>& meshes, const std::vector<float>& solids, const core::ViewOrientation& looks);

}  // namespace ctrl3d::geom
