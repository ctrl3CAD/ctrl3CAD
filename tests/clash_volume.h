// What two components of an assembly really share, by their exact solids: said when a collision is found.
#pragma once

#include "ctrl3d/core/Document.h"
#include "ctrl3d/geom/Collision.h"
#include "ctrl3d/geom/Kernel.h"
#include "ctrl3d/geom/Model.h"
#include "ctrl3d/io/DocumentFile.h"

#include <algorithm>
#include <sstream>
#include <string>

namespace ctrl3d::tests {

inline std::string sharedBy(geom::Kernel& kernel, const core::Document& assembly, const geom::CollisionPair& pair) {
    const auto solid = [&](core::ComponentId id) -> geom::Shape {
        const core::Component* c = assembly.findComponent(id);
        core::Document part;
        std::string error;
        if (c == nullptr || !io::load(c->path, part, error)) return {};
        return kernel.transformed(geom::buildModel(kernel, part).shape, c->placement);
    };
    const geom::Shape both = kernel.common(solid(pair.a), solid(pair.b));
    std::ostringstream out;
    out << assembly.findComponent(pair.a)->name << " in " << assembly.findComponent(pair.b)->name << ": ";
    const double volume = both.isNull() ? 0.0 : kernel.volume(both);
    out << volume << " mm3";
    if (volume <= 0.0) return out.str();
    const geom::Mesh mesh = kernel.tessellate(both);
    std::ostringstream where;
    for (std::size_t k = 0; k < 3 && !mesh.positions.empty(); ++k) {
        float low = mesh.positions[k], high = low;
        for (std::size_t i = k; i < mesh.positions.size(); i += 3) low = std::min(low, mesh.positions[i]), high = std::max(high, mesh.positions[i]);
        out << (k == 0 ? ", " : " x ") << high - low;
        where << (k == 0 ? " at " : ", ") << (high + low) / 2.0F;
    }
    out << where.str();
    return out.str();
}

}  // namespace ctrl3d::tests
