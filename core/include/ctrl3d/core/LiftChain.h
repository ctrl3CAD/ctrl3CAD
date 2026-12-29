#pragma once

// Leaf chains (ISO 4347: the heavy LH, once BL, and the light LL) that lift over a sheave and Gall chains
// (DIN 8150) over a sprocket: chosen by the load,
// their links, the sheave, and the chain hanging on both sides of it in an assembly that turns.
//
// Lengths are millimetres, forces newtons.

#include <string>
#include <vector>

#include "ctrl3d/core/ChainDrive.h"

namespace ctrl3d::core::lift {

struct Leaf {
    std::string name;       // "LH1244", "LL1622"
    bool light = false;
    double pitch = 0.0, height = 0.0, thick = 0.0, pin = 0.0;
    int outer = 2, inner = 2;   // plates of an outer and of an inner link: the lacing
    double strength = 0.0;  // least breaking force, kN
    double width() const { return (outer + inner) * thick * 1.02 + 2.0 * 0.25 * pin; }  // over the pins, near enough
    double mass() const;    // kg/m, of its plates and pins
};
const std::vector<Leaf>& leaves();
const Leaf* findLeaf(const std::string& name);  // "LH1244", "BL644" too

struct Lift {
    std::string chain;          // empty: chosen by the load; "LH1244", "GK-50"
    bool light = false;
    bool gall = false;          // choose a Gall chain
    int teeth = 0;              // of a Gall chain's sprocket; 0: 12
    double load = 10000.0;      // on one chain, N
    double safety = 5.0;        // hoists; 10 where people ride
    double sheave = 0.0;        // the diameter its plates run on; 0: five pitches (the least)
    double left = 400.0, right = 800.0;  // how far the chain hangs on each side of the sheave's middle
    chain::WheelBody body;
    bool operator==(const Lift&) const = default;
};
struct Rating {
    std::string chain;
    double sheave = 0.0, safety = 0.0, pressure = 0.0, mass = 0.0, travel = 0.0;
    int links = 0, teeth = 0;  // teeth: of a Gall chain's sprocket, whose pitch diameter is 'sheave'
    std::vector<std::string> problems, warnings;
    bool ok() const { return problems.empty(); }
};
Rating rate(const Lift& lift);

Document innerLink(const Leaf& chain);
Document outerLink(const Leaf& chain);
Document sheavePart(const Leaf& chain, double diameter, const chain::WheelBody& body);
chain::Sprocket sprocketOf(const Lift& lift, const Rating& rating);  // of a Gall chain
chain::Built build(const Lift& lift, const chain::BuildOptions& options = {});

}  // namespace ctrl3d::core::lift
