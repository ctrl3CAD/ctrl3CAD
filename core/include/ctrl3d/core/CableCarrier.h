#pragma once

// Cable carriers (energy chains): chosen by the cables and hoses in them, their length by the stroke, the bend and
// the room they take, and the carrier as links that roll with a sliding joint - of an assembly of its own or
// of a machine's axis.
//
// Lengths are millimetres, speeds m/s, masses kg/m.

#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/ChainDrive.h"

namespace ctrl3d::core::carrier {

struct Size {
    std::string name;           // "C25": by its inner height
    double inside = 0.0;        // height
    double outside = 0.0;
    double pitch = 0.0;
    double wall = 0.0;          // of its sides, both layers
    double span = 0.0, heavy = 0.0;  // how far it stands without sagging empty, mm; the filling, kg/m, that makes it less by a third
    double mass = 0.0;          // kg/m, and more for each 100 mm of width
    double massWide = 0.0;
    std::vector<double> widths, radii;
};
const std::vector<Size>& sizes();
const Size* findSize(const std::string& name);

struct Cable {
    double diameter = 10.0;
    double mass = 0.15;     // kg/m
    int count = 1;
    double bend = 0.0;      // the least bend it takes; 0: ten times its diameter
    bool operator==(const Cable&) const = default;
};
struct Need {
    double stroke = 1000.0;
    std::vector<Cable> cables;
    std::string size;       // empty: chosen
    double width = 0.0, radius = 0.0;  // inner width, bend; 0: chosen
    double offset = 0.0;    // how far the fixed end is from the middle of the stroke
    double speed = 1.0, acceleration = 2.0;
    bool operator==(const Need&) const = default;
};
struct Design {
    std::string size;
    double width = 0.0, radius = 0.0;
    int links = 0;
    double length = 0.0;
    double height = 0.0;     // over all, 2R + the link
    double clearance = 0.0;  // what to leave free
    double out = 0.0;        // how far the bend goes beyond the moving end at the stroke's far end
    double filling = 0.0;    // kg/m in it
    double free = 0.0, allowed = 0.0;  // the length without support, and the one it stands
    double mass = 0.0;       // of the empty carrier, kg
    std::vector<std::string> problems, warnings;
    bool ok() const { return problems.empty(); }
};
Design design(const Need& need);

Document linkPart(const Size& size, double width);
Document endPart(const Size& size, double width, bool moving);

struct Options {
    chain::BuildOptions base;
    bool under = false;      // the moving end below the fixed one
    // A joint of the assembly that slides already and is to carry it: the axes in the assembly's coordinates -
    // where the moving end is to stand now, and which way is up from the fixed end to the moving one.
    std::optional<Joint> joint;
    std::array<double, 3> at{0.0, 0.0, 0.0}, up{0.0, 1.0, 0.0};
};
chain::Built build(const Need& need, const Options& options = {});

}  // namespace ctrl3d::core::carrier
