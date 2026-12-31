#pragma once

#include <array>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "ctrl3d/core/Document.h"

// Choosing a drive for a load: what the load asks of its shaft, and which
// motors of the library, alone or with a gearbox, can give it. A first
// estimate from rated values, not a substitute for the maker's sizing.
namespace ctrl3d::core {

// What is to be moved and how fast it must get going.
struct DriveLoad {
    enum class Kind { Rotary, Screw, Belt };
    Kind kind = Kind::Rotary;
    // Rotary: the load turns on the drive's shaft.
    double torque = 0.0;    // N·m, to keep it turning (friction, process)
    double inertia = 0.0;   // kg·m2
    double speed = 0.0;     // rpm
    // Screw or belt: a mass moved in a line.
    double mass = 0.0;      // kg
    double velocity = 0.0;  // mm/s
    double force = 0.0;     // N, against the motion besides friction (process)
    double friction = 0.1;  // coefficient of the guide
    bool vertical = false;  // lifted against gravity
    double lead = 5.0;      // Screw: mm per turn
    double diameter = 30.0; // Belt: pulley or pinion, mm
    // Both: the time to reach the speed.
    double rampSeconds = 0.2;
};

// What the load asks of the shaft that drives it.
struct DriveNeed {
    double steadyTorque = 0.0;  // N·m at constant speed
    double inertia = 0.0;       // kg·m2, the load as the shaft feels it
    double speed = 0.0;         // rpm
    double acceleration = 0.0;  // rad/s2
    double peakTorque = 0.0;    // N·m while speeding up
};
DriveNeed driveNeed(const DriveLoad& load);

// A motor of the library, with or without a gearbox, that can drive the load.
struct DriveChoice {
    std::string motor;          // "Servo 60 - 400 W", "NEMA 23 x 76"
    std::string gearbox;        // "Gearbox 60 - i 5", or empty: direct
    double ratio = 1.0;
    double motorTorque = 0.0;   // N·m the motor must give while speeding up
    double available = 0.0;     // N·m it may give
    double motorSpeed = 0.0;    // rpm
    double inertiaRatio = 0.0;  // load inertia at the motor : rotor inertia
    double used = 0.0;          // motorTorque : available, 0..1
    std::string maker;          // of a motor out of a catalogue
    bool geared = false;           // the gears are the motor's own: 'ratio' is theirs, the rest is at its output
};

// What a motor or a gearbox looks like, as its maker's dimension sheet gives it: mm, 0 for what it does
// not have or say. The shaft runs along +Z; its mounting face lies at 0, the body behind it.
struct DriveShape {
    double square = 0.0;                            // across the flats of a square flange
    double corners = 0.0;                           // the circle its corners are turned to
    double plate = 0.0;                             // the flange's thickness
    double pilot = 0.0, pilotHeight = 0.0;          // the centring
    double circle = 0.0;                            // of the holes
    double holeCount = 0.0;                         // on it; 0: four
    double holeAngle = 0.0, holeStep = 0.0;         // where the first stands and how far the next one is, degrees; 0: spread evenly, none on the axes
    double hole = 0.0;                              // through the flange, or
    double thread = 0.0, threadDepth = 0.0;         // tapped into the face
    double shaft = 0.0, shaftLength = 0.0;          // from the mounting face to its end
    double collar = 0.0, collarLength = 0.0;        // the thicker part of the shaft by the face
    double shaftThread = 0.0, shaftThreadDepth = 0.0;  // in the shaft's end
    double keyWidth = 0.0, keyHeight = 0.0, keyLength = 0.0;
    double keyEnd = 0.0;                            // from the key to the shaft's end
    double keyOver = 0.0;                           // over the key and the shaft
    double round = 0.0, housingLength = 0.0;        // a round housing and how long it is
    double body = 0.0;                              // all behind the mounting face
    double frame = 0.0;                             // the body itself: the side of a square one narrower than its flange, a round one's diameter
    // An IEC motor's: a round flange, or feet (the mounting face is then the shoulder of its shaft), and
    // its terminal box on top.
    double disc = 0.0;
    double height = 0.0;                            // from the axis to the floor
    double footAcross = 0.0, footAlong = 0.0, footFrom = 0.0;  // the feet's holes: across, along, from the shaft's shoulder
    double footHole = 0.0;
    double footEnd = 0.0;                           // from the foot's front edge to its first holes; 0: the same at both ends
    double footWidth = 0.0, footLength = 0.0, footPad = 0.0, footThickness = 0.0;
    double boxHeight = 0.0, boxWidth = 0.0, boxLength = 0.0;   // from the axis to its top; its sides
    // The maker's own model of it, in the package: a STEP file (*.step, or packed by gzip *.stpz) and how it
    // is put so that the shaft runs along +Z from the mounting face: turned about X, Y and Z (degrees, one
    // after another), then shifted (mm).
    std::string model;
    int holes() const { return !holeAngles.empty() ? static_cast<int>(holeAngles.size()) : holeCount >= 1.0 && holeCount <= 24.0 ? static_cast<int>(holeCount) : 4; }
    std::vector<double> holeAngles;                 // or where each of them stands, degrees
    double holeAt(int i) const {  // rad
        if (!holeAngles.empty()) return holeAngles[static_cast<std::size_t>(i) % holeAngles.size()] / 57.29577951308232;
        const double turn = 6.28318530717958647693, step = holeStep > 0.0 ? holeStep / 360.0 * turn : turn / holes();
        return (holeAngle > 0.0 ? holeAngle / 360.0 * turn : step / 2.0) + i * step;
    }
    bool original() const { return !model.empty(); }  // else the program makes it by the dimensions
    std::array<double, 3> modelTurn{0.0, 0.0, 0.0}, modelShift{0.0, 0.0, 0.0};
    // A geared motor's: the housing of its gears behind the mounting face, with the motor of 'frame' behind
    // that, its axis lower by 'motorDrop'; the terminal box then stands at the side ('boxHeight' from the
    // axis to it), 'boxFrom' behind the housing; of others behind the mounting face.
    double gearLength = 0.0, gearWidth = 0.0;
    double gearTop = 0.0, gearBottom = 0.0;         // from the axis; with feet it stands on the floor
    double motorDrop = 0.0, boxFrom = 0.0;
    // A geared motor whose output does not lie before its motor. The motor stands higher by 'motorRise'
    // (parallel shafts), or square to the output, along +X ('gearFront' is set: the housing from the output's
    // axis away from the motor, 'gearBack' as far as to the motor, 'motorLength', and its axis 'motorDepth'
    // behind the mounting face). The housing begins 'gearFrom' behind the mounting face and is 'gearDepth'
    // deep; what lies between is its bearing, or the neck of the flange with the shaft's shoulder 'recess' in it. 'gearLength' is then from the output's axis to the motor, if a further
    // housing stands between.
    double motorRise = 0.0, recess = 0.0, gearFrom = 0.0, gearDepth = 0.0;
    double gearFront = 0.0, gearBack = 0.0, motorLength = 0.0, motorDepth = 0.0;
    double footMiddle = 0.0;                        // a third pair of holes between them: from the first
    double footFront = 0.0;                         // the feet's holes away from the motor: from the output's axis; 0: in its middle
    // A hollow shaft: 'shaft' is then its outside, 'bore' goes through all its length with a keyway of
    // 'keyWidth', 'keyOver' over it; its end lies 'recess' behind the mounting face, or 'collarLength' before it.
    double bore = 0.0, boreLength = 0.0;
    double armHole = 0.0, armHeight = 0.0, armFrom = 0.0, armWidth = 0.0;  // the eye against turning: over the axis, behind the mounting face, the eye's width
    // A shrink disc on the hollow shaft behind the housing, under a cover; the bore then ends under it.
    double cover = 0.0, coverLength = 0.0;
    // A flange with straight sides and slots over its corners; the centring let into it.
    double flangeSide = 0.0, socket = 0.0, socketDepth = 0.0;
    // Feet at both sides of a housing with parallel shafts, for a wall: the holes run across. Along the output
    // and up, the front ones 'sideAhead' before the mounting face, the lower ones 'sideLow' under the axis; over
    // both sides, how thick, how long and how tall.
    double sideAlong = 0.0, sideUp = 0.0, sideHole = 0.0, sideAhead = 0.0, sideLow = 0.0;
    double sideWidth = 0.0, sideThick = 0.0, sideLength = 0.0, sideTall = 0.0;
    bool sideFeet() const { return sideAlong > 0.0 && sideUp > 0.0 && sideHole > 0.0 && sideWidth > 0.0 && sideThick > 0.0 && sideLength > sideAlong && sideTall > 0.0; }
    // Further gears before the motor: how long they are from the housing to the motor, below and above the
    // axis they turn, their width; how much lower the motor then stands. Worm gears turn it instead: the
    // motor lies along the output, 'foreSide' from the housing, 'foreRise' higher, its gears from 'foreFront'
    // before their middle to 'foreDepth' behind it and the motor from 'foreLength' on.
    double foreLength = 0.0, foreBelow = 0.0, foreAbove = 0.0, foreWidth = 0.0, foreDrop = 0.0;
    double foreSide = 0.0, foreRise = 0.0, foreFront = 0.0, foreDepth = 0.0;
    bool fore() const { return foreLength > 0.0 && foreBelow > 0.0 && foreAbove > 0.0 && foreWidth > 0.0; }
    bool turned() const { return fore() && foreSide > foreWidth / 2.0 && foreFront > 0.0 && foreDepth > 0.0; }
    double rear() const {  // of all but the motor, behind the mounting face
        const double housing = gearFrom + gearDepth + coverLength, tube = hollow() ? recess - collarLength + boreLength : 0.0;
        return housing > tube ? housing : tube;
    }
    bool hollow() const { return bore > 0.0 && boreLength > 0.0 && shaft > bore; }
    bool angled() const { return gearFront > 0.0 && gearBack > 0.0 && motorLength > 0.0 && motorDepth > 0.0; }
    bool unit() const { return iec() && gearDepth > 0.0 && gearWidth > 0.0 && gearTop > 0.0 && (feet() ? height : gearBottom) > 0.0 && (angled() || (motorRise > 0.0 && gearLength > gearFrom && gearLength < body)); }
    double shoulder() const { return hollow() ? collarLength : shaftLength; }  // how far the shaft reaches before the mounting face
    double motorStart() const { return angled() && gearLength > gearBack ? gearLength : angled() ? gearBack : gearLength; }
    bool footPlate() const { return gearDepth > 0.0 && footWidth > gearDepth && footLength > 0.0; }  // feet wider than the housing
    double footStart() const { return footPlate() ? gearFrom + (gearDepth - footAlong) / 2.0 : footFrom; }  // of their holes; they can stand before the mounting face
    bool geared() const { return !unit() && iec() && gearLength > 0.0 && gearWidth > 0.0 && gearTop > 0.0 && gearLength < body; }
    bool feet() const { return height > 0.0 && footAcross > 0.0 && footAlong > 0.0 && (footFrom > 0.0 || footPlate()) && footHole > 0.0; }
    bool iec() const { return square <= 0.0 && frame > 0.0; }
    bool known() const { return unit() ? hollow() || (shaft > 0.0 && shaftLength > 0.0) : shaft > 0.0 && shaftLength > 0.0 && body > 0.0 && ((pilot > 0.0 && across() > 0.0) || (iec() && feet())); }
    double across() const {
        double out = square > round ? square : round;
        for (const double each : {disc, iec() ? frame : 0.0, footWidth, gearWidth}) out = each > out ? each : out;
        return out;
    }
    // How wide it is drawn at its back: a gearbox's motor side, which depends on the motor, a little less;
    // the body of a motor with a wider flange.
    bool motorSide() const { return square <= 0.0 && housingLength > 0.0 && body - housingLength > 0.1; }
    double back() const { return motorSide() ? round * 0.96 : square > 0.0 && frame > 0.0 && frame < square ? frame : across(); }
};

// Motors and gearboxes with their makers' own values.
// What the maker offers it with, name and value: "Feedback", "Resolver".
using ProductOptions = std::vector<std::pair<std::string, std::string>>;

struct CatalogueMotor {
    std::string name, maker, source;
    bool stepper = false;       // then 'rated' is its holding torque
    bool geared = false;        // with its own gears: its values are those of the output shaft
    double rated = 0.0, stall = 0.0, peak = 0.0;     // N·m; 0: not said
    double speed = 0.0, fastest = 0.0;               // rpm, rated and the most
    double inertia = 0.0;       // kg·m2
    double mass = 0.0, current = 0.0;                // kg, A at standstill
    double power = 0.0, ratedCurrent = 0.0;          // kW, A at the rated torque
    double ratio = 0.0;         // of its own gears
    double brake = 0.0;         // N·m its own brake holds; 0: none
    DriveShape shape;
    // The same motor with other mountings, by what its name gets for each ("B3", "B5"); 'shape' is the first.
    std::vector<std::pair<std::string, DriveShape>> forms;
    ProductOptions options;
};
struct CatalogueGearbox {
    std::string name, maker, source;
    double ratio = 1.0;
    double torque = 0.0, peak = 0.0;                 // N·m at its output, always and while speeding up
    double efficiency = 1.0;
    double inertia = 0.0;       // kg·m2 at its input
    double speed = 0.0, fastest = 0.0;               // rpm at its input, always and at most
    double mass = 0.0;
    DriveShape shape;
    ProductOptions options;
};
struct DriveCatalogue {
    std::vector<CatalogueMotor> motors;
    std::vector<CatalogueGearbox> gearboxes;
};
// What of it can be put into a machine: each motor in each of its mountings, each gearbox.
struct DriveProduct {
    std::string name, maker;
    double mass = 0.0;
    DriveShape shape;
    std::size_t motor = 0, gearbox = 0;  // 1 + its place in the catalogue; 0: it is none
};
std::vector<DriveProduct> driveProducts(const DriveCatalogue& catalogue);
// The one of that name, without the others: a library has tens of thousands.
std::optional<DriveProduct> driveProduct(const DriveCatalogue& catalogue, const std::string& name);

// The choices that carry the load with 'safety' to spare (1.5: half as much
// again), the least loaded motor size first within the smallest that does.
// A servo motor is held to its rated torque and speed; a stepper motor to
// half its holding torque and to 600 rpm, where its torque has fallen off.
std::vector<DriveChoice> driveChoices(const DriveNeed& need, double safety = 1.5);
// The same out of a catalogue: a servo motor gives its rated torque all the time and its peak torque
// while speeding up, at its rated speed at most; a gearbox by its two torques and its speed.
std::vector<DriveChoice> driveChoices(const DriveNeed& need, const DriveCatalogue& catalogue, double safety = 1.5);

// It as a part made of ordinary features. Nothing when the shape lacks what a part needs.
std::optional<Document> drivePart(const DriveShape& shape, const std::string& name);

}  // namespace ctrl3d::core
