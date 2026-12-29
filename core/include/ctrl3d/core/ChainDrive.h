#pragma once

// Roller chains and their sprockets: the chains of ISO 606 (series B, DIN 8187, and A, DIN 8188) with one
// to three strands; a sprocket's tooth form by ISO 606 with its body, as a part and as an outline for
// cutting; a drive worked out - chain, teeth, number of links, the exact centre distance, power by link
// plate fatigue, roller impact and galling, joint pressure, safety, life, lubrication; and the chain led
// round any number of wheels, link by link or as one simple band, in an assembly that turns.
//
// Lengths are millimetres, angles degrees, forces newtons, powers kilowatts, speeds rpm and m/s.

#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "ctrl3d/core/Assembly.h"
#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/Gear.h"
#include "ctrl3d/core/Sketch.h"

namespace ctrl3d::core::chain {

struct Size {
    std::string name;       // "08B", "10A"
    double pitch = 0.0;     // p
    double inner = 0.0;     // b1, least width between the inner plates
    double over = 0.0;      // b2, over the inner link
    double roller = 0.0;    // d1
    double pin = 0.0;       // d2
    double plate = 0.0;     // h2, height of the inner plates
    double innerThick = 0.0, outerThick = 0.0;
    double transverse = 0.0;  // pt, from strand to strand
    double width[3] = {0, 0, 0};     // b4, over the pins, by the number of strands
    double strength[3] = {0, 0, 0};  // FU, least breaking force, kN
    double mass[3] = {0, 0, 0};      // kg/m
    // A conveyor chain (ISO 1977) besides: its breaking force as it is named, kN, its rollers, the bush, a
    // flanged roller's rim, and the K attachments: how far apart the rows of their holes are across the
    // chain, how high they stand over the pins, the holes.
    int conveyor = 0;
    char rollers = 0;         // B the bush alone, S a small roller, P a plain one, F a flanged one
    double bush = 0.0, flange = 0.0, flangeThick = 0.0;
    double attachAcross = 0.0, attachHeight = 0.0, attachHole = 0.0;
    // A Gall chain (DIN 8150) besides: its plates in one link. 'roller' is then the pin between the plates, which
    // the teeth take, 'pin' its journals, where the plates turn.
    int gall = 0;
    const char* standard() const { return conveyor ? "ISO 1977" : gall ? "DIN 8150" : "ISO 606"; }
    bool american() const { return !name.empty() && (name.back() == 'A' || name.back() == 'C'); }
    double bearing(int strands) const { return over * pin * strands; }  // mm2
};
const std::vector<Size>& sizes();
const Size* findSize(const std::string& name);  // "08B", "08B-2" too; "M56-P-100", "GK-50"
const std::vector<Size>& gallSizes();         // DIN 8150, pitches 15 to 120
// Conveyor chains of ISO 1977 with solid pins: the breaking force, B S P or F, the pitch.
std::string conveyorName(int force, char rollers, double pitch);
const std::vector<int>& conveyorForces();
std::vector<double> conveyorPitches(int force);
std::string designation(const Size& size, int strands);  // "08B-2"

// What a wheel's body is like beside its teeth: sprockets, belt pulleys.
struct WheelBody {
    double bore = 0.0;                    // 0: none; with a taper bush the shaft in it; a square, a hexagon, a spline as gear::Spec
    gear::Shaft shaft = gear::Shaft::Bore;
    gear::Hub hub = gear::Hub::Front;
    double hubDiameter = 0.0;             // 0: the usual: 1.6 x the bore, as large as the chain leaves
    double hubLength = 0.0;               // beyond the teeth; 0: the usual
    std::string bush;                     // a taper bush instead of the bore: "1210", "2517"
    double setScrew = 0.0;                // M, over the keyway in the hub
    int holes = 0;                        // lightening holes in the plate
    double holeDiameter = 0.0;            // 0: as large as fits
    bool operator==(const WheelBody&) const = default;
};
// Taper bushes: the largest bore with a keyway, the diameter at the large end, the length.
struct TaperBush {
    std::string name;
    double bore = 0.0, diameter = 0.0, length = 0.0;
    double screw = 0.0;  // of its screws, half in the bush and half in the wheel
    int screws = 2;
};
const std::vector<TaperBush>& taperBushes();
const TaperBush* findBush(const std::string& name);

struct Sprocket {
    std::string chain = "08B";
    int strands = 1;
    int teeth = 19;
    WheelBody body;
    bool operator==(const Sprocket&) const = default;
};
// The teeth by ISO 606. The seat, the angle and the flank lie in the middle between their limits.
struct SprocketGeometry {
    double pitchDiameter = 0.0;  // d
    double tip = 0.0, tipLow = 0.0, tipHigh = 0.0;  // da and its limits
    double root = 0.0;           // df
    double seat = 0.0, seatLow = 0.0, seatHigh = 0.0;     // ri
    double flank = 0.0, flankLow = 0.0, flankHigh = 0.0;  // re
    double angle = 0.0, angleLow = 0.0, angleHigh = 0.0;  // α, degrees
    double tooth = 0.0;          // bf1, width of a row of teeth
    double all = 0.0;            // bfN, over all rows
    double relief = 0.0, side = 0.0;  // ba, rx
    double shroud = 0.0;         // dg, the largest hub beside the chain
    double measuringPin = 0.0, overPins = 0.0;  // dR, MR
    double hubDiameter = 0.0, frontHub = 0.0, backHub = 0.0;
    std::string shaft;
    std::vector<std::string> problems;
};
SprocketGeometry geometry(const Sprocket& sprocket);
// Across the axis, counter-clockwise, a tooth space on +X.
Loop toothLoop(const Sprocket& sprocket);
std::string problem(const Sprocket& sprocket);
std::string designation(const Sprocket& sprocket);  // "Sprocket 08B-1 z19"
// Its teeth from z = 0 up; a hub on the front beyond them. The part has the rows of the drawing's table.
Document sprocketPart(const Sprocket& sprocket, const std::string& material = "steel");
std::vector<std::pair<std::string, std::string>> dataRows(const Sprocket& sprocket);

// A drive of two sprockets.
struct Drive {
    double power = 1.0;        // on the small sprocket's shaft, kW
    double speed = 500.0;      // of the driving sprocket, rpm
    double ratio = 2.0;        // driving over driven speed; below 1 it turns faster
    int teeth = 0, driven = 0; // 0: chosen (19 and by the ratio)
    std::string chain;         // empty: chosen
    int strands = 0;           // 0: chosen, 1 to 3
    bool american = false;     // choose from series A
    double centre = 0.0;       // wished; 0: 40 pitches
    int links = 0;             // 0: by the centre distance, an even number
    double application = 1.3;  // f1: 1 smooth ... 2.1 heavy shocks
    double hours = 15000.0;    // wanted life
    bool operator==(const Drive&) const = default;
};
struct Rating {
    std::string chain;
    int strands = 1, teeth = 0, driven = 0, links = 0;
    double ratio = 0.0;
    double centre = 0.0;           // exact, for the chain without slack
    double slack = 0.0;            // sag for the slack side, 1 ... 2 % of the free span
    double wrap = 0.0;             // on the small sprocket, degrees
    double velocity = 0.0;         // m/s
    double ripple = 0.0;           // of the speed, by the polygon, %
    double pull = 0.0, centrifugal = 0.0, total = 0.0;  // N
    double toothFactor = 1.0, lengthFactor = 1.0, strandFactor = 1.0, corrected = 0.0;  // f2, f5, f3; the power to choose by, kW
    double plates = 0.0, rollers = 0.0;  // what one strand of this chain with this many teeth carries by its plates and by its rollers, kW
    double power = 0.0;            // the least of them, for the life wanted
    double use = 0.0;              // corrected / power
    double staticSafety = 0.0, dynamicSafety = 0.0;  // breaking force over the pull, over the pull with f1 and the centrifugal force
    double pressure = 0.0;         // in the joints, N/mm2
    double life = 0.0;             // hours, by the rollers' and bushes' impact (an estimate)
    int lubrication = 1;           // 1 by hand, 2 drip, 3 oil bath or disc, 4 pressure
    double mass = 0.0;             // of the chain, kg
    std::vector<std::string> problems, warnings;
    bool ok() const { return problems.empty(); }
};
const char* lubricationName(int kind);  // "manual", "drip", "oil bath or disc", "forced"
Rating rate(const Drive& drive);  // chain and teeth given, or chosen: the smallest that carries it
std::vector<Rating> choices(const Drive& drive);  // the chains that carry it, lightest first

// A chain round its wheels in the XY plane. The first one drives, turning counter-clockwise.
struct Wheel {
    int teeth = 0;            // 0: a plain idler of 'diameter'
    double diameter = 0.0;
    double x = 0.0, y = 0.0;
    bool outside = false;     // on the chain's back: turns the other way
    WheelBody body;
    bool operator==(const Wheel&) const = default;
};
struct Layout {
    std::string chain = "08B";
    int strands = 1;
    std::vector<Wheel> wheels;
    int links = 0;            // 0: the even number nearest to the layout
    // Attachments on a conveyor chain: K1, K2 with one or two holes on each side, on every so many links.
    int attachment = 0;
    int every = 2;
    int adjust = -1;          // the wheel moved until the chain closes (-1: the last); none is moved when it cannot
    double alongX = 1.0, alongY = 0.0;  // which way it moves; both 0: away from the middle of the others
    bool operator==(const Layout&) const = default;
};
struct Fitted {
    Layout layout;            // with the wheel moved and the links counted
    Runner runner;            // the path, without components
    double length = 0.0;      // links x pitch
    std::vector<double> turns;   // how each wheel stands so that its tooth spaces take the rollers, degrees
    std::vector<double> ratios;  // degrees of each per degree of the first
    std::vector<double> wraps;   // degrees of chain on each
    std::vector<int> engaged;    // teeth in the chain
    std::vector<std::string> problems, warnings;
};
Fitted fit(const Layout& layout);
// A conveyor: how hard its chains are pulled and what drives them.
struct Conveyor {
    double length = 5000.0;    // between the shafts, along the run, mm
    double rise = 0.0;         // how much higher the end is, mm
    double load = 50.0;        // on the run, kg/m
    double carried = 0.0;      // slats, trays: moving with the chain all round, kg/m
    int chains = 2;            // side by side
    double speed = 0.3;        // m/s
    double friction = 0.0;     // of the chain on its track; 0: by its rollers
    int teeth = 8;
    int force = 0;             // the chain; 0: chosen
    char rollers = 'P';
    double pitch = 100.0;
    double safety = 8.0;       // breaking force over the pull
    double application = 1.2;
    bool operator==(const Conveyor&) const = default;
};
struct ConveyorRating {
    std::string chain;
    double friction = 0.0, pull = 0.0, each = 0.0, safety = 0.0;  // N: all chains, one of them with the application factor
    double power = 0.0, torque = 0.0, speed = 0.0;  // at the shaft: kW, N·m, rpm
    double pressure = 0.0, mass = 0.0;  // in the joints N/mm2; one chain, kg/m
    std::vector<std::string> problems, warnings;
    bool ok() const { return problems.empty(); }
};
ConveyorRating rate(const Conveyor& conveyor);
Layout layoutOf(const Rating& rating, const WheelBody& small = {}, const WheelBody& large = {});

// The links: pin to pin along +X, their middle at z = 0. A connecting link is an outer one with a clip.
Document innerLink(const Size& size, int strands, int attachment = 0);
Document outerLink(const Size& size, int strands, bool connecting = false, int attachment = 0);
// A link that is an inner one at its beginning and an outer one at its end: what an odd number needs.
Document crankedLink(const Size& size, int strands);
// A taper bush, its large end at z = 0, for a shaft with a keyway.
Document bushPart(const std::string& bush, double shaft);
Document idlerPart(const Layout& layout, const Wheel& wheel);
// The chain as one band along its path: light, for large assemblies.
Document bandPart(const Fitted& fitted);
std::string wheelName(const Layout& layout, std::size_t index);

// The whole drive as an assembly: its parts and which one each component is, joints that turn every wheel
// with the first and carry the chain, two poses to play. Added to an assembly, the numbers of the components
// and joints begin after 'components' and 'joints'.
struct Built {
    struct File {
        std::string name;  // without a folder and an ending
        Document part;
    };
    std::vector<File> files;
    std::vector<Component> components;
    std::vector<int> fileOf;  // for each component: which of the files
    std::vector<Joint> joints;
    std::vector<Pose> poses;
    std::vector<Component> stood;  // the wheels that stood there: moved so that the chain closes, turned into it
    std::vector<Joint> changed;    // joints that were there and now turn together
    std::string error;
};
struct BuildOptions {
    bool links = true;     // every link; false: one band that stands still
    bool frame = true;     // a plate with the shafts; without it 'base' carries the joints
    Transform at;          // where the first wheel stands, its axis along Z
    std::optional<Component> base;
    ComponentId components = 0;
    JointId joints = 0;
    // Wheels that are in the assembly already, in the layout's order, instead of new ones, and all the
    // assembly's joints: a wheel that turns on one keeps it.
    std::vector<Component> standing;
    std::vector<Joint> existing;
    std::vector<Component> others;  // the assembly's components, to find the bases of those joints
};
Built build(const Fitted& fitted, const BuildOptions& options = {});
// The drive put among an assembly's components and joints.
void merge(const Built& built, std::vector<Component>& components, std::vector<Joint>& joints);

// Wheels that stand in an assembly already, as a layout: each a component and its part's properties, the
// first one driving. Their order round the chain is found; 'frame' is where the layout's plane lies.
struct Standing {
    Component component;
    std::map<std::string, std::string> properties;
};
struct Found {
    Layout layout;
    std::vector<std::size_t> order;  // which of the standing wheels each wheel of the layout is
    Transform frame;
    std::string error;
};
Found layoutOf(const std::vector<Standing>& wheels);
// Wheels in any order put round counter-clockwise after the first, one inside the others' hull on the
// outside. The reason in words when they cannot be.
std::string putInOrder(std::vector<Wheel>& wheels);

// The outline of a band between two offsets from a runner's path (outwards positive), as two loops of
// straight lines and arcs: outer first, both counter-clockwise.
std::vector<Loop> bandLoops(const Runner& runner, double inside, double outside);

// A wheel's body beside its teeth, which stand from z = 0 to 'width': hubs up to 'room' in diameter, the
// bore or taper bush, set screw, lightening holes inside 'rim'. Problems are added.
struct BodySizes {
    double hubDiameter = 0.0, front = 0.0, back = 0.0;
    double holes = 0.0, holeCircle = 0.0;
    double tap = 0.0, tapAt = 0.0;  // the set screw's hole and its height
    std::string shaft;
};
BodySizes bodySizes(const WheelBody& body, double width, double room, double rim, std::vector<std::string>& problems);

// What the kernel makes a wheel of. It is one feature of a part (FeatureType::Gear with the parameter
// "wheel"), its numbers open to be changed.
struct WheelForm {
    int teeth = 0;             // 0: turned only
    Loop slice;                // one tooth down to the axis, from the angle 0 to 360/teeth, all the width
    double width = 0.0;
    std::vector<Loop> turned;  // (radius, height): the first trims the teeth or is the body, the rest are added
    double flange = 0.0;       // how thick the ones on both sides are; the hubs begin beyond them
    BodySizes body;
    Loop hole;                 // of the bore; without points: none
    Loop cone;                 // of the taper bush (radius, height), to cut out
    int holes = 0;
    struct Drill {
        double x = 0.0, y = 0.0, diameter = 0.0, low = 0.0, high = 0.0;
    };
    std::vector<Drill> drills;
    double slit = 0.0;         // a cut from the bore to the outside on -X, this wide
    std::string error;
};
bool isWheel(const std::map<std::string, double>& params);
WheelForm wheelForm(const std::map<std::string, double>& params);
std::map<std::string, double> paramsOf(const Sprocket& sprocket);
Sprocket sprocketOf(const std::map<std::string, double>& params);
double pitchDiameter(const std::map<std::string, double>& params);  // 0: it has none
std::map<std::string, double> idlerParams(const Layout& layout, const Wheel& wheel);
// What the part's own properties say about the wheel its parameters make: the drawing's table and more.
std::map<std::string, std::string> wheelProperties(const std::map<std::string, double>& params);
Document wheelPart(const std::map<std::string, double>& params, const std::string& material = {});
// A loop's edges put into a sketch.
void drawLoop(Sketch& sketch, const Loop& loop);

}  // namespace ctrl3d::core::chain
