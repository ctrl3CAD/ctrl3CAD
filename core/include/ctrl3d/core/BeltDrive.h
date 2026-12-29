#pragma once

// Timing belts with their toothed pulleys (T and AT of DIN 7721, MXL to XXH of ISO 5296, HTD and GT of
// ISO 13050) and V-belts with their grooved ones (classical Z to E of DIN 2215, narrow SPZ to SPC of
// DIN 7753, grooves by ISO 4183): the drive worked out - belt, width or number, pulleys, the exact centre
// distance, power, tension, life - and the belt led round any number of wheels in an assembly that turns.
//
// Lengths are millimetres, angles degrees, forces newtons, powers kilowatts, speeds rpm and m/s.

#include <map>
#include <string>
#include <utility>
#include <vector>

#include "ctrl3d/core/ChainDrive.h"

namespace ctrl3d::core::belt {

struct Timing {
    std::string name;    // "HTD 8M", "T10", "H"
    std::string family;  // "T", "AT", "HTD", "GT", "Imperial"
    double pitch = 0.0;
    double height = 0.0, tooth = 0.0;  // of the whole belt, of a tooth
    double root = 0.0;    // how wide a tooth is at its root; a round one: twice its radius
    double flank = 0.0;   // half the angle between a tooth's flanks, degrees; 0: a round tooth
    double line = 0.0;    // how far the pitch line is above the teeth's roots
    double grooveDepth = 0.0, grooveWidth = 0.0;  // of the pulley, at its outside
    // What a tooth carries for each centimetre of width at rest, N/cm, and how that falls with the
    // small pulley's speed: force x (1 - fall x log10(1 + n / from)).
    double force = 0.0, fall = 0.0, from = 1.0;
    double tension = 0.0;  // allowed in the belt, N for each centimetre of width
    double mass = 0.0;     // kg/m for each centimetre of width
    int least = 10;        // teeth of the smallest pulley
    int counted = 6;       // no more teeth than these are counted as carrying
    std::vector<double> widths;
    std::vector<int> lengths;  // teeth of the endless ones in stock; empty: any
    bool round() const { return flank <= 0.0; }
};
struct Vee {
    std::string name;    // "SPA", "B"
    bool narrow = false;
    double top = 0.0, datum = 0.0, height = 0.0;  // width at the top, at the datum line, height
    double above = 0.0, below = 0.0;  // the groove over and under the datum line
    double pitch = 0.0, edge = 0.0;   // from groove to groove, from the last one to the pulley's face
    double steep = 0.0;   // up to this datum diameter the groove has 34° (36°), over it 38°
    double steepAngle = 34.0;
    double least = 0.0;   // smallest datum diameter
    double fastest = 30.0;  // m/s
    double mass = 0.0;    // kg/m
    double bending = 0.0, durability = 0.0, exponent = 0.0;  // Kb N·m, K N, b: the belt's fatigue
    double shortest = 0.0, longest = 0.0;  // datum lengths in stock
};
const std::vector<Timing>& timings();
const std::vector<Vee>& vees();
const Timing* findTiming(const std::string& name);
const Vee* findVee(const std::string& name);
const std::vector<double>& datumDiameters();
std::vector<double> datumLengths(const Vee& belt);

struct Pulley {
    std::string belt = "HTD 5M";
    int teeth = 24;          // a timing pulley's
    double diameter = 0.0;   // a V-belt pulley's datum diameter
    double width = 15.0;     // of the timing belt
    int belts = 1;           // V-belts beside each other
    bool flanges = true;     // of a timing pulley
    chain::WheelBody body;
    bool operator==(const Pulley&) const = default;
};
struct PulleyGeometry {
    double pitchDiameter = 0.0;  // or the datum diameter
    double tip = 0.0;            // the outside
    double root = 0.0;           // the grooves' bottoms
    double toothed = 0.0;        // how wide the pulley's rim is, without flanges
    double flange = 0.0, flangeDiameter = 0.0;
    double angle = 0.0;          // of a V-belt's groove
    double all = 0.0;            // length with the hubs
    double hubDiameter = 0.0;
    std::string shaft;
    std::vector<std::string> problems;
};
PulleyGeometry geometry(const Pulley& pulley);
std::string designation(const Pulley& pulley);  // "Pulley HTD 5M-15 z24", "Pulley SPA-3 dd160"
std::vector<std::pair<std::string, std::string>> dataRows(const Pulley& pulley);
std::map<std::string, double> paramsOf(const Pulley& pulley);
Pulley pulleyOf(const std::map<std::string, double>& params);
Loop toothLoop(const Pulley& pulley);  // a timing pulley's outline, a space on +X
Document pulleyPart(const Pulley& pulley, const std::string& material = "aluminium");

struct Drive {
    bool timing = true;
    double power = 1.0;         // kW
    double speed = 1450.0;      // of the driving pulley
    double ratio = 2.0;
    std::string belt;           // empty: chosen, of 'family' (empty: any)
    std::string family;
    int teeth = 0, driven = 0;  // of a timing drive's pulleys; 0: chosen
    double diameter = 0.0, drivenDiameter = 0.0;  // of a V-belt drive's
    double width = 0.0;         // timing; 0: chosen
    int belts = 0;              // V; 0: chosen
    double centre = 0.0;        // wished; 0: the usual
    double length = 0.0;        // teeth, or the datum length in mm; 0: by the centre distance
    double application = 1.4;
    double hours = 15000.0;     // a V-belt's wanted life
    bool operator==(const Drive&) const = default;
};
struct Rating {
    std::string belt;
    int teeth = 0, driven = 0;
    double diameter1 = 0.0, diameter2 = 0.0;  // pitch or datum diameters
    double width = 0.0;
    int belts = 0;
    double length = 0.0;        // mm
    int lengthTeeth = 0;
    bool stock = false;         // one of the usual lengths
    double ratio = 0.0, centre = 0.0, wrap = 0.0, velocity = 0.0;
    double engaged = 0.0;       // teeth in mesh on the small pulley
    double pull = 0.0;          // the force carried, N
    double corrected = 0.0, power = 0.0, use = 0.0;  // asked with the application factor, carried, their ratio
    double tight = 0.0, slack = 0.0;  // in the two spans under load, N (all belts together)
    double preload = 0.0;       // in each span at rest, N
    double shaft = 0.0;         // on the shafts at rest, N
    double bendingRate = 0.0;   // how often a second the belt bends
    double life = 0.0;          // hours, a V-belt's
    double mass = 0.0;
    std::vector<std::string> problems, warnings;
    bool ok() const { return problems.empty(); }
};
Rating rate(const Drive& drive);
std::vector<Rating> choices(const Drive& drive);  // one for each belt that does it, the narrowest first

// A belt round its wheels: chain::Wheel with 'teeth' a timing pulley, with 'diameter' a V-belt pulley
// (its datum diameter) or, on a timing belt or outside, a plain roller.
struct Layout {
    std::string belt = "HTD 5M";
    double width = 15.0;
    int belts = 1;
    std::vector<chain::Wheel> wheels;
    double length = 0.0;  // teeth, or mm of datum length; 0: the nearest usual one
    int adjust = -1;
    double alongX = 0.0, alongY = 0.0;
    bool operator==(const Layout&) const = default;
};
struct Fitted {
    Layout layout;
    Runner runner;
    double length = 0.0;
    std::vector<double> turns, ratios, wraps;
    std::vector<int> engaged;
    std::vector<std::string> problems, warnings;
};
Fitted fit(const Layout& layout);
Layout layoutOf(const Rating& rating, const chain::WheelBody& small = {}, const chain::WheelBody& large = {});
std::string wheelName(const Layout& layout, std::size_t index);
std::string designation(const Layout& layout, double length);  // "HTD 5M-15 x 600", "SPA 1600"

// The belt itself: with its teeth in one piece, or only its smooth back.
Document beltPart(const Fitted& fitted, bool teeth = true);
Document toothPart(const Timing& belt, double width);
chain::Built build(const Fitted& fitted, const chain::BuildOptions& options = {});  // links: the teeth run

struct Found {
    Layout layout;
    std::vector<std::size_t> order;
    Transform frame;
    std::string error;
};
Found layoutOf(const std::vector<chain::Standing>& wheels);

}  // namespace ctrl3d::core::belt
