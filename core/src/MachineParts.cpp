// Parts of machines in the toolbox: rolling bearings of every usual kind, what sits on a shaft, seals,
// springs, pneumatic cylinders with their mountings, clamping and operating elements, feet and castors.
// Their axis is the model's Y axis unless said otherwise.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <sstream>

#include "BearingTable.h"
#include "StudyMachine.h"
#include "ToolboxParts.h"

namespace ctrl3d::core::toolbox {
namespace {

constexpr double kPi = 3.14159265358979323846;
using K = ToolboxKind;
using G = ToolboxGroup;

std::string num(double value) {
    char text[32];
    std::snprintf(text, sizeof text, "%.6g", value);
    return text;
}

std::vector<BearingRow> parsed(const char* table) {
    std::vector<BearingRow> rows;
    std::istringstream lines(table);
    for (std::string line; std::getline(lines, line);) {
        std::istringstream in(line);
        BearingRow row;
        in >> row.name >> row.d >> row.D >> row.B >> row.C >> row.C0;
        for (double value = 0.0; in >> value;) row.more.push_back(value);
        rows.push_back(std::move(row));
    }
    return rows;
}

// --- strokes ---------------------------------------------------------------------------------

void look(Document& part, const std::string& material, std::uint32_t color = 0) {
    Appearance appearance;
    appearance.material = material;
    appearance.color = color;
    part.setAppearance(appearance);
}

// Copies of a feature round the Y axis (or an axis along Z through the origin).
void around(Document& part, FeatureId what, int count, bool alongZ = false) {
    Feature all;
    all.type = FeatureType::CircularPattern;
    all.sources = {what};
    all.params = {{"count", static_cast<double>(count)}, {"angle", 360.0}, {"dirX", 0.0}, {"dirY", alongZ ? 0.0 : 1.0},
                  {"dirZ", alongZ ? 1.0 : 0.0}, {"pointX", 0.0}, {"pointY", 0.0}, {"pointZ", 0.0}};
    part.addFeature(std::move(all));
}

// A half section on the Front plane turned about a line of that plane.
FeatureId turnAbout(Document& part, Sketch sketch, Point2 through, Point2 along, bool removes = false) {
    std::map<std::string, double> params = {{"angle", 360.0}, {"axisX", through.x}, {"axisY", through.y},
                                            {"axisDirX", along.x}, {"axisDirY", along.y}};
    if (removes) params["cut"] = 1.0;
    return addFeature(part, FeatureType::Revolve, addSketch(part, std::move(sketch)), std::move(params));
}

// The shorter arc about c from a to b, either way.
void arc(Sketch& sketch, Point2 c, Point2 a, Point2 b) {
    const double turn = (a.x - c.x) * (b.y - c.y) - (a.y - c.y) * (b.x - c.x);
    if (turn > 0.0) {
        sketch.arcs.push_back({c, a, b});
    } else {
        sketch.arcs.push_back({c, b, a});
    }
}
void path(Sketch& sketch, const std::vector<Point2>& points) {
    for (std::size_t i = 0; i + 1 < points.size(); ++i) sketch.lines.push_back({points[i], points[i + 1]});
}

// A box between two corners; a Top sketch runs its second axis against Z.
FeatureId box(Document& part, double x0, double y0, double z0, double x1, double y1, double z1, double corner = 0.0) {
    Sketch sketch = on(SketchPlane::Top, y0);
    rounded(sketch, {{x0, -z1}, {x1, -z1}, {x1, -z0}, {x0, -z0}}, {corner, corner, corner, corner});
    return extrude(part, std::move(sketch), y1 - y0);
}
// Round bars along the axes, and holes.
FeatureId barY(Document& part, double x, double z, double radius, double y0, double y1) {
    Sketch sketch = on(SketchPlane::Top, y0);
    sketch.circles.push_back({{x, -z}, radius});
    return extrude(part, std::move(sketch), y1 - y0);
}
FeatureId barZ(Document& part, double x, double y, double radius, double z0, double z1) {
    Sketch sketch = on(SketchPlane::Front, z0);
    sketch.circles.push_back({{x, y}, radius});
    return extrude(part, std::move(sketch), z1 - z0);
}
FeatureId barX(Document& part, double y, double z, double radius, double x0, double x1) {
    Sketch sketch = on(SketchPlane::Right, x0);
    sketch.circles.push_back({{-z, y}, radius});
    return extrude(part, std::move(sketch), x1 - x0);
}
// Cuts go against the normal of their plane: from the far end back.
void holesY(Document& part, const std::vector<Point2>& xz, double radius, double y0, double y1) {
    Sketch sketch = on(SketchPlane::Top, y1);
    for (const Point2& p : xz) sketch.circles.push_back({{p.x, -p.y}, radius});
    addFeature(part, FeatureType::Cut, addSketch(part, std::move(sketch)), {{"depth", y1 - y0}});
}
void holeZ(Document& part, double x, double y, double radius, double z0, double z1) {
    Sketch sketch = on(SketchPlane::Front, z1);
    sketch.circles.push_back({{x, y}, radius});
    addFeature(part, FeatureType::Cut, addSketch(part, std::move(sketch)), {{"depth", z1 - z0}});
}
void cutBox(Document& part, double x0, double y0, double z0, double x1, double y1, double z1) {
    Sketch sketch = on(SketchPlane::Top, y1);
    polygon(sketch, {{x0, -z1}, {x1, -z1}, {x1, -z0}, {x0, -z0}});
    addFeature(part, FeatureType::Cut, addSketch(part, std::move(sketch)), {{"depth", y1 - y0}});
}
// A thread on a bar of the axis from y0 up to y1.
void threadUp(Document& part, double diameter, double pitch, double y0, double y1) { thread(part, diameter, pitch, y0, y1 - y0, false); }
// A tapped hole on the axis: open at y = top, 'depth' deep, the drill gone on by a turn or two.
void tapped(Document& part, double diameter, double pitch, double top, double depth) {
    Sketch sketch = on(SketchPlane::Top, top);
    sketch.circles.push_back({{0.0, 0.0}, diameter / 2.0});
    addFeature(part, FeatureType::Hole, addSketch(part, std::move(sketch)), {{"diameter", diameter}, {"pitch", pitch}, {"depth", depth}});
}
// A ball or a knob: a circle turned about its own upright diameter.
void ball(Document& part, double y, double radius) {
    Sketch sketch = on(SketchPlane::Front);
    sketch.arcs.push_back({{0.0, y}, {0.0, y - radius}, {0.0, y + radius}});
    sketch.lines.push_back({{0.0, y + radius}, {0.0, y - radius}});
    turn(part, std::move(sketch));
}
// A ring of round wire standing up: its own axis runs along Z through (0, y).
void standingRing(Document& part, double y, double middle, double wire) {
    Sketch sketch = on(SketchPlane::Right);
    sketch.circles.push_back({{0.0, y + middle}, wire});
    addFeature(part, FeatureType::Revolve, addSketch(part, std::move(sketch)),
               {{"angle", 360.0}, {"axisX", 0.0}, {"axisY", y}, {"axisDirX", 1.0}, {"axisDirY", 0.0}});
}

int fitting(double circle, double each, double apart) { return std::max(3, static_cast<int>(std::floor(kPi * circle / (each * apart)))); }

// --- rolling bearings ------------------------------------------------------------------------

// Balls between rings whose shoulders differ from side to side: the outer ring open at the top
// ('contact' 40 degrees), which is where the axial load comes from.
void angularBearing(Document& part, const BearingRow& row) {
    const double pitch = (row.d + row.D) / 4.0, b = 0.29 * (row.D - row.d), half = row.B / 2.0;
    const double groove = 0.52 * b, g2 = groove * groove;
    const double lowIn = 0.42 * b, highIn = 0.18 * b, lowOut = 0.42 * b, highOut = 0.18 * b;
    const auto up = [&](double off) { return std::sqrt(g2 - off * off); };
    // Inner ring: its high shoulder at the bottom.
    Sketch inner = on(SketchPlane::Front);
    const Point2 a{pitch - highIn, -up(highIn)}, c{pitch - lowIn, up(lowIn)};
    path(inner, {a, {a.x, -half}, {row.d / 2.0, -half}, {row.d / 2.0, half}, {c.x, half}, c});
    inner.arcs.push_back({{pitch, 0.0}, c, a});
    turn(part, std::move(inner));
    // Outer ring: its high shoulder at the top.
    Sketch outer = on(SketchPlane::Front);
    const Point2 e{pitch + lowOut, -up(lowOut)}, f{pitch + highOut, up(highOut)};
    path(outer, {f, {f.x, half}, {row.D / 2.0, half}, {row.D / 2.0, -half}, {e.x, -half}, e});
    outer.arcs.push_back({{pitch, 0.0}, e, f});
    turn(part, std::move(outer));
    Sketch round = on(SketchPlane::Front);
    round.arcs.push_back({{pitch, 0.0}, {pitch, -b / 2.0}, {pitch, b / 2.0}});
    round.lines.push_back({{pitch, b / 2.0}, {pitch, -b / 2.0}});
    around(part, turnAbout(part, std::move(round), {pitch, 0.0}, {0.0, 1.0}), fitting(2.0 * pitch, b, 1.22));
}

// Two rows of balls or barrels in an outer ring hollow as a ball about the middle.
void swivelBearing(Document& part, const BearingRow& row, bool rollers) {
    const double half = row.B / 2.0, sphere = (rollers ? 0.436 : 0.425) * row.D;
    const double angle = std::atan(std::max(row.more.empty() ? 0.3 : row.more[0], 0.2) / 1.5);
    const double wide = (rollers ? 0.5 : 0.42) * (row.D - row.d) / 2.0, gap = 0.01 * wide;
    const double cs = std::cos(angle), sn = std::sin(angle);
    const Point2 n{cs, sn}, u{-sn, cs};
    const double centre = sphere - gap - wide / 2.0;
    double r = wide / 2.0, along = 0.4 * row.B;  // the barrel's length
    // Room to the middle and to the side.
    along = std::min({along, 2.0 * (centre * sn - 0.03 * row.B) / cs, 2.0 * (half - centre * sn) / cs});
    if (!rollers) r = std::min({r, centre * sn - 0.02 * row.B, half - centre * sn});
    // Outer ring.
    Sketch outer = on(SketchPlane::Front);
    const double edge = std::sqrt(sphere * sphere - half * half);
    path(outer, {{edge, half}, {row.D / 2.0, half}, {row.D / 2.0, -half}, {edge, -half}});
    outer.arcs.push_back({{0.0, 0.0}, {edge, -half}, {edge, half}});
    turn(part, std::move(outer));
    // Inner ring, a hollow for each row.
    const Point2 c{centre * cs, centre * sn};
    Sketch inner = on(SketchPlane::Front);
    const auto at = [&](double across, double lengthwise, double side) {
        return Point2{c.x + n.x * across + u.x * lengthwise, side * (c.y + n.y * across + u.y * lengthwise)};
    };
    if (rollers) {
        const double big = sphere, floor = -r - gap, sag = big - std::sqrt(big * big - along * along * 0.27);
        for (const double side : {1.0, -1.0}) arc(inner, at(floor + big, 0.0, side), at(floor + sag, -along * 0.52, side), at(floor + sag, along * 0.52, side));
        const Point2 i1 = at(floor + sag, -along * 0.52, 1.0), o1 = at(floor + sag, along * 0.52, 1.0);
        const double rib = o1.x + 0.12 * wide;
        path(inner, {{i1.x, i1.y}, {i1.x, -i1.y}});
        path(inner, {{o1.x, o1.y}, {rib, std::min(o1.y + 0.02 * wide, half - 0.01)}, {rib, half}, {row.d / 2.0, half}, {row.d / 2.0, -half}, {rib, -half},
                     {rib, -std::min(o1.y + 0.02 * wide, half - 0.01)}, {o1.x, -o1.y}});
        turn(part, std::move(inner));
        for (const double side : {1.0, -1.0}) {
            // The barrel turned about its own axis; its flank is the sphere's.
            Sketch barrel = on(SketchPlane::Front);
            const double end = std::sqrt((sphere - gap) * (sphere - gap) - along * along / 4.0) - centre;
            const Point2 a0 = at(0.0, -along / 2.0, side), a1 = at(0.0, along / 2.0, side), e0 = at(end, -along / 2.0, side), e1 = at(end, along / 2.0, side);
            path(barrel, {e1, a1, a0, e0});
            arc(barrel, {0.0, 0.0}, e0, e1);
            const FeatureId one = turnAbout(part, std::move(barrel), a0, {u.x, side * u.y});
            around(part, one, fitting(2.0 * c.x, wide, 1.14));
        }
    } else {
        const double groove = 1.04 * r, sh = 0.62 * r, rise = std::sqrt(groove * groove - sh * sh), x = c.x - sh;
        for (const double side : {1.0, -1.0}) arc(inner, {c.x, side * c.y}, {x, side * (c.y - rise)}, {x, side * (c.y + rise)});
        const double top = std::max(half, c.y + rise + 0.2);
        path(inner, {{x, c.y - rise}, {x, -(c.y - rise)}});
        path(inner, {{x, c.y + rise}, {x, top}, {row.d / 2.0, top}, {row.d / 2.0, -top}, {x, -top}, {x, -(c.y + rise)}});
        turn(part, std::move(inner));
        for (const double side : {1.0, -1.0}) {
            Sketch round = on(SketchPlane::Front);
            round.arcs.push_back({{c.x, side * c.y}, {c.x, side * c.y - r}, {c.x, side * c.y + r}});
            round.lines.push_back({{c.x, side * c.y + r}, {c.x, side * c.y - r}});
            around(part, turnAbout(part, std::move(round), {c.x, side * c.y}, {0.0, 1.0}), fitting(2.0 * c.x, 2.0 * r, 1.25));
        }
    }
}

// Cylindrical rollers between the lips of the outer ring; the inner ring is plain (NU).
void cylindricalBearing(Document& part, const BearingRow& row) {
    const double half = row.B / 2.0, race = row.more[0] / 2.0, wide = 0.725 * (row.D / 2.0 - race), gap = 0.01 * wide;
    const double along = 0.62 * row.B, outerRace = race + wide + 2.0 * gap, lip = outerRace - 0.24 * wide, in = along / 2.0 + 0.02 * row.B;
    turn(part, {{row.d / 2.0, -half}, {race, -half}, {race, half}, {row.d / 2.0, half}});
    turn(part, {{lip, -half}, {row.D / 2.0, -half}, {row.D / 2.0, half}, {lip, half}, {lip, in}, {outerRace, in}, {outerRace, -in}, {lip, -in}});
    around(part, barY(part, race + gap + wide / 2.0, 0.0, wide / 2.0, -along / 2.0, along / 2.0), fitting(2.0 * race + wide, wide, 1.2));
}

// The cone's back face at y = 0, its wide end; the cup's back face at y = T.
void taperedBearing(Document& part, const BearingRow& row) {
    const double T = row.B, cone = row.more[0], cup = row.more[1], angle = std::atan(std::max(row.more[3], 0.1) / 1.5);
    const double wide = 0.42 * (row.D - row.d) / 2.0, gap = 0.015 * wide, along = 0.66 * std::min(cone, cup / 0.9) / std::cos(angle);
    const Point2 u{std::sin(angle), -std::cos(angle)}, n{std::cos(angle), std::sin(angle)};  // to the wide end; outwards
    const Point2 c{(row.d + row.D) / 4.0 + 0.02 * (row.D - row.d), 0.5 * (T - cup + cone)};
    const auto at = [&](double across, double lengthwise) { return Point2{c.x + n.x * across + u.x * lengthwise, c.y + n.y * across + u.y * lengthwise}; };
    const double in = wide / 2.0 + gap, reach = along / 2.0 + gap;
    const Point2 bigRace = at(-in, reach), bigRib = at(-in + 0.32 * wide, reach), smallRace = at(-in, -reach), smallRib = at(-in + 0.14 * wide, -reach);
    turn(part, {{row.d / 2.0, 0.0}, {bigRib.x, 0.0}, bigRib, bigRace, smallRace, smallRib, {smallRib.x, cone}, {row.d / 2.0, cone}});
    // The cup's raceway, a cone met at both its faces.
    const Point2 o = at(in, 0.0);
    const auto raceAt = [&](double y) { return o.x + (y - o.y) / u.y * u.x; };
    turn(part, {{raceAt(T - cup), T - cup}, {row.D / 2.0, T - cup}, {row.D / 2.0, T}, {raceAt(T), T}});
    Sketch roller = on(SketchPlane::Front);
    polygon(roller, {at(0.0, -along / 2.0), at(0.0, along / 2.0), at(wide / 2.0, along / 2.0), at(wide / 2.0, -along / 2.0)});
    around(part, turnAbout(part, std::move(roller), c, u), fitting(2.0 * c.x, wide, 1.16));
}

// A shaft washer on top of a housing washer (bored a little wider), balls between.
void thrustBearing(Document& part, const BearingRow& row) {
    const double H = row.B, pitch = (row.d + row.D) / 4.0, b = std::min(0.56 * H, 0.36 * (row.D - row.d)), groove = 0.53 * b, y = H / 2.0;
    const double gapHalf = 0.17 * b, reach = std::sqrt(groove * groove - gapHalf * gapHalf), more = row.d < 60.0 ? 1.0 : 1.5;
    Sketch lower = on(SketchPlane::Front);
    path(lower, {{pitch - reach, y - gapHalf}, {row.d / 2.0 + more, y - gapHalf}, {row.d / 2.0 + more, 0.0}, {row.D / 2.0, 0.0}, {row.D / 2.0, y - gapHalf}, {pitch + reach, y - gapHalf}});
    lower.arcs.push_back({{pitch, y}, {pitch - reach, y - gapHalf}, {pitch + reach, y - gapHalf}});
    turn(part, std::move(lower));
    Sketch upper = on(SketchPlane::Front);
    path(upper, {{pitch - reach, y + gapHalf}, {row.d / 2.0, y + gapHalf}, {row.d / 2.0, H}, {row.D / 2.0 - more, H}, {row.D / 2.0 - more, y + gapHalf}, {pitch + reach, y + gapHalf}});
    upper.arcs.push_back({{pitch, y}, {pitch + reach, y + gapHalf}, {pitch - reach, y + gapHalf}});
    turn(part, std::move(upper));
    Sketch round = on(SketchPlane::Front);
    round.arcs.push_back({{pitch, y}, {pitch, y - b / 2.0}, {pitch, y + b / 2.0}});
    round.lines.push_back({{pitch, y + b / 2.0}, {pitch, y - b / 2.0}});
    around(part, turnAbout(part, std::move(round), {pitch, y}, {0.0, 1.0}), fitting(2.0 * pitch, b, 1.25));
}

// A thin drawn cup turned in at both ends, needles round the shaft.
void needleBearing(Document& part, const BearingRow& row) {
    const double half = row.B / 2.0, room = (row.D - row.d) / 2.0, needle = 0.68 * room, wall = room - needle - 0.02;
    const double lip = row.d / 2.0 + 0.25 * needle;
    turn(part, {{lip, -half}, {row.D / 2.0, -half}, {row.D / 2.0, half}, {lip, half}, {lip, half - wall}, {row.D / 2.0 - wall, half - wall},
                {row.D / 2.0 - wall, -half + wall}, {lip, -half + wall}});
    const double in = half - wall - 0.04 * row.B;
    around(part, barY(part, row.d / 2.0 + needle / 2.0, 0.0, needle / 2.0, -in, in), fitting(row.d + needle, needle, 1.45));
}

std::vector<std::string> bearingNames(K kind) {
    std::vector<std::string> names;
    for (const BearingRow& row : bearingRows(kind)) names.push_back(row.name);
    return names;
}

// --- tables ----------------------------------------------------------------------------------

template <typename Row>
const Row& rowOf(const std::vector<Row>& table, const std::string& name) {
    for (const Row& row : table) {
        if (row.name == name) return row;
    }
    return table.front();
}
template <typename Row>
std::vector<std::string> namesOf(const std::vector<Row>& table) {
    std::vector<std::string> names;
    for (const Row& row : table) names.push_back(row.name);
    return names;
}

struct ShaftNut { std::string name; double d, pitch, outer, width, slot, deep, washer, tab; };  // DIN 981 KM and DIN 5406 MB
const std::vector<ShaftNut>& shaftNuts() {
    static const std::vector<ShaftNut> table = {
        {"0", 10, 0.75, 18, 4, 3, 2, 21, 3},    {"1", 12, 1, 22, 4, 3, 2, 25, 3},       {"2", 15, 1, 25, 5, 4, 2, 28, 4},       {"3", 17, 1, 28, 5, 4, 2, 32, 4},
        {"4", 20, 1, 32, 6, 4, 2, 36, 4},       {"5", 25, 1.5, 38, 7, 5, 2, 42, 5},     {"6", 30, 1.5, 45, 7, 5, 2, 49, 5},     {"7", 35, 1.5, 52, 8, 5, 2, 57, 6},
        {"8", 40, 1.5, 58, 9, 6, 2.5, 62, 6},   {"9", 45, 1.5, 65, 10, 6, 2.5, 69, 6},  {"10", 50, 1.5, 70, 11, 6, 2.5, 74, 6}, {"11", 55, 2, 75, 11, 7, 3, 81, 8},
        {"12", 60, 2, 80, 11, 7, 3, 86, 8},     {"13", 65, 2, 85, 12, 7, 3, 92, 8},     {"14", 70, 2, 92, 12, 8, 3.5, 98, 8},   {"15", 75, 2, 98, 13, 8, 3.5, 104, 8},
        {"16", 80, 2, 105, 15, 8, 3.5, 112, 10}, {"17", 85, 2, 110, 16, 8, 3.5, 119, 10}, {"18", 90, 2, 120, 16, 10, 4, 126, 10}, {"19", 95, 2, 125, 17, 10, 4, 133, 10},
        {"20", 100, 2, 130, 18, 10, 4, 142, 12}};
    return table;
}

struct Collar { std::string name; double d, D, b, screw; };  // DIN 705 A
const std::vector<Collar>& collars() {
    static const std::vector<Collar> table = {{"6", 6, 12, 8, 4},    {"8", 8, 16, 8, 4},    {"10", 10, 20, 10, 5}, {"12", 12, 22, 12, 6}, {"15", 15, 25, 12, 6}, {"16", 16, 28, 12, 6},
                                              {"20", 20, 32, 14, 6}, {"25", 25, 40, 16, 8}, {"30", 30, 45, 16, 8}, {"35", 35, 56, 16, 8}, {"40", 40, 63, 18, 10}, {"45", 45, 70, 18, 10},
                                              {"50", 50, 80, 18, 10}, {"60", 60, 90, 20, 10}, {"70", 70, 100, 20, 10}, {"80", 80, 110, 22, 12}};
    return table;
}

// Clamping elements with two cones: shaft, bore, width over the rings and the screws, their size and number.
struct Locking { std::string name; double d, D, width, screw; int count; };
const std::vector<Locking>& lockings() {
    static const std::vector<Locking> table = [] {
        std::vector<Locking> rows;
        const double sizes[][5] = {{20, 47, 20, 6, 8},   {22, 47, 20, 6, 8},   {24, 50, 20, 6, 9},   {25, 50, 20, 6, 9},   {28, 55, 20, 6, 10},  {30, 55, 20, 6, 10},
                                   {32, 60, 20, 6, 12},  {35, 60, 20, 6, 12},  {38, 65, 20, 6, 14},  {40, 65, 20, 6, 14},  {45, 75, 24, 8, 12},  {50, 80, 24, 8, 12},
                                   {55, 85, 24, 8, 14},  {60, 90, 24, 8, 14},  {65, 95, 24, 8, 16},  {70, 110, 28, 10, 14}, {75, 115, 28, 10, 14}, {80, 120, 28, 10, 14},
                                   {90, 130, 28, 10, 16}, {100, 145, 33, 12, 14}};
        for (const auto& s : sizes) rows.push_back({num(s[0]) + " x " + num(s[1]), s[0], s[1], s[2], s[3], static_cast<int>(s[4])});
        return rows;
    }();
    return table;
}

// Steel couplings with two packs of thin discs and a spacer between them, as their makers list them: torque,
// hub, outside over the discs, hub length, pack, whole length, thickest shaft.
struct Discs { std::string name; double torque, hub, D, l, pack, L, bore, most; };
const std::vector<Discs>& discCouplings() {
    static const std::vector<Discs> table = [] {
        std::vector<Discs> rows;
        const double sizes[][7] = {{15, 32, 56, 20, 5, 100, 20},   {30, 40, 68, 25, 6, 110, 25},   {60, 54, 82, 40, 6, 150, 35},  {120, 58, 94, 45, 8, 170, 38},
                                   {180, 68, 104, 45, 10, 170, 42}, {330, 78, 126, 55, 11, 206, 50}, {690, 88, 138, 55, 11, 206, 60}};
        const double shafts[] = {10, 11, 12, 14, 15, 16, 18, 19, 20, 22, 24, 25, 28, 30, 32, 35, 38, 40, 42, 45, 48, 50, 55, 60};
        for (const auto& s : sizes) {
            for (const double d : shafts) {
                if (d >= 0.45 * s[6] && d <= s[6]) rows.push_back({num(s[0]) + " Nm - " + num(d), s[0], s[1], s[2], s[3], s[4], s[5], d, s[6]});
            }
        }
        return rows;
    }();
    return table;
}
struct Bellows { std::string name; double torque, D, L, bore, most, least, clamp; };  // least and largest bore, clamp length
const std::vector<Bellows>& bellows() {
    static const std::vector<Bellows> table = [] {
        std::vector<Bellows> rows;
        const double sizes[][6] = {{4.5, 32, 40, 6, 16, 13}, {10, 40, 44, 6, 20, 13},  {15, 49, 59, 8, 28, 22},  {30, 55, 69, 10, 30, 27},
                                   {60, 66, 83, 12, 35, 31}, {150, 81, 95, 19, 42, 36}, {200, 90, 105, 22, 45, 41}, {300, 110, 111, 24, 60, 43}, {500, 124, 133, 35, 60, 51}};
        const double shafts[] = {6, 8, 9, 10, 11, 12, 14, 16, 19, 20, 22, 24, 25, 28, 30, 32, 35, 38, 40, 42, 45, 48, 50, 55, 60};
        for (const auto& s : sizes) {
            for (const double d : shafts) {
                if (d >= s[3] && d <= s[4]) rows.push_back({num(s[0]) + " Nm - " + num(d), s[0], s[1], s[2], d, s[4], s[3], s[5]});
            }
        }
        return rows;
    }();
    return table;
}

struct Triple { std::string name; double a, b, c; };
std::vector<Triple> triples(const std::vector<std::array<double, 3>>& rows) {
    std::vector<Triple> table;
    for (const auto& r : rows) table.push_back({num(r[0]) + " x " + num(r[1]) + " x " + num(r[2]), r[0], r[1], r[2]});
    return table;
}
const std::vector<Triple>& shaftSeals() {  // DIN 3760, ISO 6194: shaft, housing bore, width
    static const std::vector<Triple> table = triples({{8, 22, 7},   {10, 22, 7},  {10, 26, 7},  {12, 22, 7},  {12, 28, 7},  {15, 26, 7},  {15, 30, 7},  {15, 35, 7},   {16, 30, 7},
                                                      {17, 30, 7},  {17, 35, 7},  {18, 30, 7},  {20, 30, 7},  {20, 35, 7},  {20, 40, 7},  {20, 47, 7},  {22, 35, 7},   {22, 40, 7},
                                                      {25, 35, 7},  {25, 40, 7},  {25, 47, 7},  {25, 52, 7},  {28, 40, 7},  {28, 47, 7},  {30, 42, 7},  {30, 47, 7},   {30, 52, 7},
                                                      {30, 62, 7},  {32, 47, 8},  {35, 50, 8},  {35, 52, 8},  {35, 62, 8},  {38, 55, 8},  {40, 55, 8},  {40, 62, 8},   {40, 68, 8},
                                                      {42, 62, 8},  {45, 62, 8},  {45, 65, 8},  {50, 65, 8},  {50, 72, 8},  {50, 80, 8},  {55, 72, 8},  {55, 80, 8},   {60, 80, 8},
                                                      {60, 85, 8},  {65, 85, 10}, {65, 90, 10}, {70, 90, 10}, {70, 100, 10}, {75, 95, 10}, {75, 100, 10}, {80, 100, 10}, {80, 110, 10},
                                                      {85, 110, 12}, {90, 110, 12}, {90, 120, 12}, {95, 120, 12}, {100, 120, 12}, {100, 130, 12}, {110, 130, 12}, {110, 140, 12}, {120, 150, 12}});
    return table;
}
struct Pair { std::string name; double a, b; };
const std::vector<Pair>& oRings() {  // inside diameter x cord, the usual metric ones
    static const std::vector<Pair> table = [] {
        std::vector<Pair> rows;
        const auto series = [&](double cord, std::initializer_list<double> inside) {
            for (const double d : inside) rows.push_back({num(d) + " x " + num(cord), d, cord});
        };
        series(1.5, {3, 4, 5, 6, 7, 8, 9, 10, 12, 14, 15, 16, 18, 20});
        series(2, {5, 6, 8, 10, 12, 14, 15, 16, 18, 20, 22, 24, 25, 28, 30, 32, 35, 36, 38, 40, 42, 45, 48, 50});
        series(2.5, {10, 12, 15, 16, 18, 20, 22, 25, 28, 30, 32, 35, 38, 40, 45, 50, 55, 60});
        series(3, {15, 20, 22, 25, 28, 30, 32, 35, 38, 40, 42, 45, 48, 50, 52, 55, 60, 65, 70, 75, 80, 85, 90, 95, 100, 110, 120});
        series(4, {30, 35, 40, 45, 50, 55, 60, 65, 70, 75, 80, 90, 100, 110, 120, 130, 140, 150, 160, 180, 200});
        series(5, {50, 60, 70, 80, 90, 100, 110, 120, 130, 140, 150, 160, 180, 200, 220, 250});
        return rows;
    }();
    return table;
}

// Compression springs of round wire (EN 10270-1 SM, G = 81500), closed and ground ends: wire, mean
// diameter, active coils; free as long as 56 % of the wire's strength at solid length lets them be.
struct Coil { std::string name; double wire, mean, turns, free; };
double freeLength(double d, double D, double n) {
    const double strength = 1980.0 - 740.0 * std::log10(d), w = D / d, k = (w + 0.5) / (w - 0.75);
    const double travel = 0.56 * strength / k * kPi * D * D * n / (81500.0 * d);
    return std::floor((n + 2.0) * d + travel);
}
const std::vector<Coil>& coils() {
    static const std::vector<Coil> table = [] {
        std::vector<Coil> rows;
        const double wires[][4] = {{0.5, 4, 5, 6.3},   {0.63, 5, 6.3, 8},  {0.8, 6.3, 8, 10},  {1, 6.3, 8, 10},    {1.25, 8, 10, 12.5}, {1.6, 10, 12.5, 16}, {2, 12.5, 16, 20},
                                   {2.5, 16, 20, 25},  {3.2, 20, 25, 32},  {4, 25, 32, 40},    {5, 32, 40, 50},    {6.3, 40, 50, 63},   {8, 50, 63, 80},     {10, 63, 80, 100}};
        for (const auto& w : wires) {
            for (int i = 1; i < 4; ++i) {
                for (const double n : {3.5, 5.5, 8.5, 12.5}) rows.push_back({num(w[0]) + " x " + num(w[i]) + " x " + num(n), w[0], w[i], n, freeLength(w[0], w[i], n)});
            }
        }
        return rows;
    }();
    return table;
}

struct Disc { std::string name; double De, Di, t, h; };  // DIN 2093 series A; h: the cone's height
const std::vector<Disc>& discs() {
    static const std::vector<Disc> table = [] {
        std::vector<Disc> rows;
        const double sizes[][4] = {{8, 4.2, 0.4, 0.2},    {10, 5.2, 0.5, 0.25},  {12.5, 6.2, 0.7, 0.3}, {14, 7.2, 0.8, 0.3},   {16, 8.2, 0.9, 0.35},   {18, 9.2, 1, 0.4},
                                   {20, 10.2, 1.1, 0.45}, {22.5, 11.2, 1.25, 0.5}, {25, 12.2, 1.5, 0.55}, {28, 14.2, 1.5, 0.65}, {31.5, 16.3, 1.75, 0.7}, {35.5, 18.3, 2, 0.8},
                                   {40, 20.4, 2.25, 0.9}, {45, 22.4, 2.5, 1.0},  {50, 25.4, 3, 1.1},    {56, 28.5, 3, 1.3},    {63, 31, 3.5, 1.4},     {71, 36, 4, 1.6},
                                   {80, 41, 5, 1.7},      {90, 46, 5, 2.0},      {100, 51, 6, 2.2}};
        for (const auto& s : sizes) rows.push_back({num(s[0]) + " x " + num(s[1]) + " x " + num(s[2]), s[0], s[1], s[2], s[3]});
        return rows;
    }();
    return table;
}

struct Shock { std::string name; double d, pitch, stroke, body, rod; };
const std::vector<Shock>& shocks() {
    static const std::vector<Shock> table = {{"M8 x 1", 8, 1, 6, 41, 2.5},      {"M10 x 1", 10, 1, 7, 43, 3},      {"M12 x 1", 12, 1, 10, 52, 3.3},    {"M14 x 1.5", 14, 1.5, 12, 67, 5},
                                             {"M20 x 1.5", 20, 1.5, 12, 80, 5}, {"M25 x 1.5", 25, 1.5, 25, 104, 8}, {"M33 x 1.5", 33, 1.5, 25, 119, 9.5}, {"M36 x 1.5", 36, 1.5, 25, 125, 10}};
    return table;
}

// ISO 15552: rod thread and its pitch, square, screws' square, their thread, the rod's end past the front,
// the body without its stroke, the thread's length, rod, the centring's diameter.
struct Cyl { std::string name; double bore, kk, kp, e, tg, rt, wh, l8, am, rod, spigot; };
const std::vector<Cyl>& cylinders() {
    static const std::vector<Cyl> table = {{"32", 32, 10, 1.25, 47, 32.5, 6, 26, 94, 22, 12, 30},  {"40", 40, 12, 1.25, 53, 38, 6, 30, 105, 24, 16, 35},  {"50", 50, 16, 1.5, 65, 46.5, 8, 37, 106, 32, 20, 40},
                                           {"63", 63, 16, 1.5, 75, 56.5, 8, 37, 121, 32, 20, 45}, {"80", 80, 20, 1.5, 95, 72, 10, 46, 128, 40, 25, 45},   {"100", 100, 20, 1.5, 115, 89, 10, 51, 138, 40, 25, 55},
                                           {"125", 125, 27, 2, 140, 110, 12, 65, 160, 54, 32, 60}};
    return table;
}
struct Compact { std::string name; double bore, rod, kf, e, tg, rt, body, wh; };  // ISO 21287
const std::vector<Compact>& compacts() {
    static const std::vector<Compact> table = {{"20", 20, 10, 6, 35, 22, 5, 37, 6}, {"25", 25, 10, 6, 39.5, 26, 5, 39, 6}, {"32", 32, 12, 8, 47, 32.5, 6, 44, 7}, {"40", 40, 12, 8, 54, 38, 6, 45, 7},
                                               {"50", 50, 16, 10, 65, 46.5, 8, 45, 8}, {"63", 63, 16, 10, 75, 56.5, 8, 49, 8}, {"80", 80, 20, 12, 95, 72, 10, 54, 9}, {"100", 100, 25, 12, 115, 89, 10, 67, 10}};
    return table;
}
struct Mini { std::string name; double bore, rod, kk, kp, be, bp, wf, xc, ew, cd; };  // ISO 6432
const std::vector<Mini>& minis() {
    static const std::vector<Mini> table = {{"8", 8, 4, 4, 0.7, 12, 1.25, 16, 64, 8, 4},   {"10", 10, 4, 4, 0.7, 12, 1.25, 16, 64, 8, 4},   {"12", 12, 6, 6, 1, 16, 1.5, 22, 75, 12, 6},
                                            {"16", 16, 6, 6, 1, 16, 1.5, 22, 82, 12, 6},   {"20", 20, 8, 8, 1.25, 22, 1.5, 24, 95, 16, 8}, {"25", 25, 10, 10, 1.25, 22, 1.5, 28, 104, 16, 8}};
    return table;
}
std::vector<double> strokes(double most) {
    std::vector<double> all;
    for (const double s : {5, 10, 15, 20, 25, 30, 40, 50, 60, 80, 100, 125, 160, 200, 250, 320, 400, 500, 600, 700, 800, 1000}) {
        if (s <= most) all.push_back(s);
    }
    return all;
}

struct RodEnd { std::string name; double d, pitch, hole, width, reach, outer, ball; };  // ISO 8140 clevis: slot = hole, 'width' its outside; ISO 8139 eye
const std::vector<RodEnd>& rodClevises() {
    static const std::vector<RodEnd> table = {{"M4", 4, 0.7, 4, 8, 16, 8, 0},   {"M6", 6, 1, 6, 12, 24, 12, 0},   {"M8", 8, 1.25, 8, 16, 32, 16, 0},   {"M10 x 1.25", 10, 1.25, 10, 20, 40, 20, 0},
                                              {"M12 x 1.25", 12, 1.25, 12, 24, 48, 24, 0}, {"M16 x 1.5", 16, 1.5, 16, 32, 64, 32, 0}, {"M20 x 1.5", 20, 1.5, 20, 40, 80, 40, 0}, {"M27 x 2", 27, 2, 30, 55, 110, 55, 0}};
    return table;
}
const std::vector<RodEnd>& rodEyes() {
    static const std::vector<RodEnd> table = {{"M6", 6, 1, 6, 9, 30, 20, 12.7},  {"M8", 8, 1.25, 8, 12, 36, 24, 15.9}, {"M10 x 1.25", 10, 1.25, 10, 14, 43, 28, 19}, {"M12 x 1.25", 12, 1.25, 12, 16, 50, 32, 22.2},
                                              {"M16 x 1.5", 16, 1.5, 16, 21, 64, 42, 28.6}, {"M20 x 1.5", 20, 1.5, 20, 25, 77, 50, 34.9}, {"M27 x 2", 27, 2, 30, 37, 110, 70, 50.8}};
    return table;
}

struct Eye { std::string name; double d, pitch, outer, inner, wire, height, thread, foot; };  // DIN 580, DIN 582
const std::vector<Eye>& eyes() {
    static const std::vector<Eye> table = {{"M8", 8, 1.25, 36, 20, 8, 36, 13, 20},     {"M10", 10, 1.5, 45, 25, 10, 45, 17, 25},   {"M12", 12, 1.75, 54, 30, 12, 53, 20.5, 30},
                                           {"M16", 16, 2, 63, 35, 14, 62, 27, 35},      {"M20", 20, 2.5, 72, 40, 16, 71, 30, 40},   {"M24", 24, 3, 90, 50, 20, 90, 36, 50},
                                           {"M30", 30, 3.5, 108, 60, 24, 109, 45, 65}, {"M36", 36, 4, 126, 70, 28, 128, 54, 75}};
    return table;
}

struct Foot { std::string name; double D, d, pitch, plate; };
const std::vector<Foot>& feet() {
    static const std::vector<Foot> table = {{"40 - M8", 40, 8, 1.25, 12},   {"40 - M10", 40, 10, 1.5, 12},  {"50 - M10", 50, 10, 1.5, 14}, {"60 - M12", 60, 12, 1.75, 16},
                                            {"80 - M12", 80, 12, 1.75, 19}, {"80 - M16", 80, 16, 2, 19},    {"100 - M16", 100, 16, 2, 22}, {"100 - M20", 100, 20, 2.5, 22},
                                            {"120 - M20", 120, 20, 2.5, 26}, {"120 - M24", 120, 24, 3, 26}};
    return table;
}
struct Wheel { std::string name; double D, width, height, plateX, plateZ, holeX, holeZ, hole; };
const std::vector<Wheel>& wheels() {
    static const std::vector<Wheel> table = {{"50", 50, 20, 72, 60, 60, 38, 38, 6.2},      {"75", 75, 25, 104, 77, 67, 61, 51, 6.2},    {"100", 100, 32, 130, 100, 85, 80, 60, 9},
                                             {"125", 125, 38, 160, 100, 85, 80, 60, 9},    {"160", 160, 46, 200, 140, 110, 105, 80, 11}, {"200", 200, 50, 240, 140, 110, 105, 80, 11}};
    return table;
}

// A cylinder as one part, or its body and its rod with the piston apart, to be moved.
enum class Piece { Whole, Body, Rod };
void hollow(Document& part, double bore, double rod, double low, double high, double top) {
    holesY(part, {{0.0, 0.0}}, bore / 2.0, low, high);
    holesY(part, {{0.0, 0.0}}, rod / 2.0, high - 1.0, top);
}
void pistonRod(Document& part, double bore, double rod, double low, double high, double stroke, double end) {
    const double piston = 0.9 * (high - low - stroke), from = low + 0.05 * (high - low - stroke);
    barY(part, 0.0, 0.0, bore / 2.0, from, from + piston);
    barY(part, 0.0, 0.0, rod / 2.0, from + piston - 0.5, end);
}
void isoCylinder(Document& part, const std::string& size, double stroke, Piece piece) {
    const Cyl& c = rowOf(cylinders(), size);
    look(part, "aluminium");
    if (piece == Piece::Rod) {
        look(part, "stainless");
        pistonRod(part, c.bore, c.rod, -c.l8 - stroke + 0.3 * c.l8, -0.3 * c.l8, stroke, c.wh);
        barY(part, 0.0, 0.0, c.kk / 2.0, c.wh - 0.5, c.wh + c.am);
        threadUp(part, c.kk, c.kp, c.wh + 0.12 * c.am, c.wh + c.am);
        return;
    }
    const double back = -c.l8 - stroke, cover = 0.3 * c.l8, h = c.e / 2.0, corner = 0.09 * c.e, tube = h * 0.94, t = c.tg / 2.0;
    box(part, -tube, back + cover - 0.5, -tube, tube, -cover + 0.5, tube, corner);
    box(part, -h, back, -h, h, back + cover, h, corner);
    box(part, -h, -cover, -h, h, 0.0, h, corner);
    barY(part, 0.0, 0.0, c.spigot / 2.0, -0.5, 4.0);
    barY(part, 0.0, 0.0, c.spigot / 2.0, back - 4.0, back + 0.5);
    if (piece == Piece::Whole) {
        barY(part, 0.0, 0.0, c.rod / 2.0, 3.0, c.wh);
        barY(part, 0.0, 0.0, c.kk / 2.0, c.wh - 0.5, c.wh + c.am);
    }
    // The four threads of each cover, and the ports.
    const std::vector<Point2> four = {{t, t}, {t, -t}, {-t, t}, {-t, -t}};
    holesY(part, four, c.rt / 2.0, -2.6 * c.rt, 0.0);
    holesY(part, four, c.rt / 2.0, back, back + 2.6 * c.rt);
    const double port = c.bore < 35 ? 5.8 : c.bore < 55 ? 7.2 : c.bore < 70 ? 9.0 : 10.5;
    holeZ(part, 0.0, back + 0.5 * cover, port, h - 9.0, h);
    holeZ(part, 0.0, -0.5 * cover, port, h - 9.0, h);
    // The grooves for the sensors along two sides.
    for (const double side : {-1.0, 1.0}) cutBox(part, std::min(side * tube, side * (tube - 5.0)), back + cover + 1.0, 0.45 * tube - 2.6, std::max(side * tube, side * (tube - 5.0)), -cover - 1.0, 0.45 * tube + 2.6);
    if (piece == Piece::Body) hollow(part, c.bore, c.rod, back + cover, -cover, 5.0);
    else threadUp(part, c.kk, c.kp, c.wh + 0.12 * c.am, c.wh + c.am);
}
void compactCylinder(Document& part, const std::string& size, double stroke, Piece piece) {
    const Compact& c = rowOf(compacts(), size);
    look(part, "aluminium");
    if (piece == Piece::Rod) {
        look(part, "stainless");
        pistonRod(part, c.bore, c.rod, -0.8 * c.body - stroke, -0.35 * c.body, stroke, c.wh);
        tapped(part, c.kf, coarsePitch(c.kf), c.wh, 2.0 * c.kf);
        return;
    }
    const double back = -c.body - stroke, h = c.e / 2.0, t = c.tg / 2.0;
    box(part, -h, back, -h, h, 0.0, h, 0.1 * c.e);
    if (piece == Piece::Whole) {
        barY(part, 0.0, 0.0, c.rod / 2.0, -1.0, c.wh);
        tapped(part, c.kf, coarsePitch(c.kf), c.wh, 2.0 * c.kf);
    }
    const std::vector<Point2> four = {{t, t}, {t, -t}, {-t, t}, {-t, -t}};
    holesY(part, four, c.rt / 2.0, -2.4 * c.rt, 0.0);
    holesY(part, four, c.rt / 2.0, back, back + 2.4 * c.rt);
    const double port = c.bore < 30 ? 2.5 : c.bore < 70 ? 4.8 : 5.8;
    holeZ(part, 0.0, back + 2.4 * port, port, h - 8.0, h);
    holeZ(part, 0.0, -2.4 * port, port, h - 8.0, h);
    for (const double side : {-1.0, 1.0}) cutBox(part, std::min(side * h, side * (h - 4.5)), back - 1.0, -2.6, std::max(side * h, side * (h - 4.5)), 1.0, 2.6);
    if (piece == Piece::Body) hollow(part, c.bore, c.rod, -0.8 * c.body - stroke, -0.35 * c.body, 1.0);
}
void roundCylinder(Document& part, const std::string& size, double stroke, Piece piece) {
    const Mini& c = rowOf(minis(), size);
    look(part, "stainless");
    // From the shoulder behind the front thread (y = 0) to the pin of the rear clevis: XC less WF.
    const double pin = -(c.xc - c.wf) - stroke, tube = c.bore * 0.5 + 0.9, big = c.bore * 0.5 + 2.2, neck = 0.75 * c.wf, cover = 0.95 * c.bore + 3.0;
    const double back = pin + 0.9 * c.ew;
    if (piece == Piece::Rod) {
        pistonRod(part, c.bore, c.rod, back + cover, -cover, stroke, c.wf);
        barY(part, 0.0, 0.0, c.kk / 2.0, c.wf - 0.5, c.wf + 2.2 * c.kk);
        threadUp(part, c.kk, c.kp, c.wf + 0.5, c.wf + 2.2 * c.kk);
        return;
    }
    barY(part, 0.0, 0.0, tube, back + 1.0, -1.0);
    barY(part, 0.0, 0.0, big, -cover, 0.0);
    barY(part, 0.0, 0.0, c.be / 2.0, -0.5, neck);
    barY(part, 0.0, 0.0, big, back, back + cover);
    barY(part, 0.0, 0.0, c.be / 2.0, back - 0.45 * neck, back + 0.5);
    box(part, -c.ew / 2.0, pin - 0.9 * c.cd, -c.ew / 2.0, c.ew / 2.0, back + 0.5, c.ew / 2.0);
    holeZ(part, 0.0, pin, c.cd / 2.0, -c.ew, c.ew);
    if (piece == Piece::Whole) {
        barY(part, 0.0, 0.0, c.rod / 2.0, neck - 0.5, c.wf);
        barY(part, 0.0, 0.0, c.kk / 2.0, c.wf - 0.5, c.wf + 2.2 * c.kk);
    }
    threadUp(part, c.be, c.bp, 0.12 * neck, neck);
    if (piece == Piece::Body) hollow(part, c.bore, c.rod, back + cover, -cover, neck + 1.0);
    else threadUp(part, c.kk, c.kp, c.wf + 0.5, c.wf + 2.2 * c.kk);
}

// --- parts -----------------------------------------------------------------------------------

std::vector<double> bolts(double low, double high) {
    std::vector<double> all;
    for (const double s : {10, 12, 16, 20, 25, 30, 35, 40, 45, 50, 60, 70, 80, 90, 100, 120, 140, 160, 180, 200}) {
        if (s >= low && s <= high) all.push_back(s);
    }
    return all;
}

void steel(Document& part) { look(part, "steel"); }


std::string withLength(const std::string& text, double length) { return text + " x " + num(length); }

}  // namespace

const std::vector<BearingRow>& bearingRows(ToolboxKind kind) {
    static const std::map<K, std::vector<BearingRow>> all = {
        {K::BallBearing, parsed(tables::kDeep)},          {K::AngularBearing, parsed(tables::kAngular)},
        {K::SelfAligningBearing, parsed(tables::kAligning)}, {K::CylindricalBearing, parsed(tables::kCylindrical)},
        {K::TaperedBearing, parsed(tables::kTapered)},    {K::SphericalBearing, parsed(tables::kSpherical)},
        {K::ThrustBearing, parsed(tables::kThrust)},      {K::NeedleBearing, parsed(tables::kNeedle)}};
    static const std::vector<BearingRow> none;
    const auto found = all.find(kind);
    return found == all.end() ? none : found->second;
}

const BearingRow* bearingRow(ToolboxKind kind, const std::string& size) {
    for (const BearingRow& row : bearingRows(kind)) {
        if (row.name == size) return &row;
    }
    return nullptr;
}

const std::vector<MachineKind>& machineKinds() {
    using S = const std::string&;
    static const std::vector<MachineKind> kinds = [] {
        std::vector<MachineKind> all;
        const auto add = [&](K kind, const char* id, const char* name, G group, std::function<std::vector<std::string>()> sizes,
                             std::function<std::vector<double>(S)> lengths, std::function<std::string(bool, S, double)> designation,
                             std::function<void(Document&, S, double)> build) {
            all.push_back({kind, id, name, group, std::move(sizes), std::move(lengths), std::move(designation), std::move(build)});
        };
        const auto bearing = [&](K kind, const char* id, const char* name, const char* norm, void (*build)(Document&, const BearingRow&)) {
            add(kind, id, name, G::Bearings, [kind] { return bearingNames(kind); }, nullptr,
                [norm](bool, S size, double) { return std::string(norm) + " - " + size; },
                [kind, build](Document& part, S size, double) { build(part, *bearingRow(kind, size)); });
        };
        bearing(K::AngularBearing, "angular_bearing", "Angular contact ball bearing", "DIN 628", angularBearing);
        bearing(K::SelfAligningBearing, "self_aligning_bearing", "Self-aligning ball bearing", "DIN 630", [](Document& p, const BearingRow& r) { swivelBearing(p, r, false); });
        bearing(K::CylindricalBearing, "cylindrical_bearing", "Cylindrical roller bearing NU", "DIN 5412", cylindricalBearing);
        bearing(K::TaperedBearing, "tapered_bearing", "Tapered roller bearing", "ISO 355", taperedBearing);
        bearing(K::SphericalBearing, "spherical_bearing", "Spherical roller bearing", "DIN 635", [](Document& p, const BearingRow& r) { swivelBearing(p, r, true); });
        bearing(K::ThrustBearing, "thrust_bearing", "Thrust ball bearing", "ISO 104", thrustBearing);
        bearing(K::NeedleBearing, "needle_bearing", "Needle roller bearing HK", "ISO 3245", needleBearing);

        // --- on the shaft ---
        add(K::ShaftNut, "shaft_nut", "Shaft nut KM", G::ShaftParts, [] { return namesOf(shaftNuts()); }, nullptr,
            [](bool, S size, double) { return "DIN 981 - KM " + size; },
            [](Document& part, S size, double) {
                const ShaftNut& n = rowOf(shaftNuts(), size);
                const double r = n.outer / 2.0, bevel = 0.06 * n.outer;
                turn(part, {{n.d / 2.0 - 0.5413 * n.pitch, 0.0}, {r - bevel, 0.0}, {r, bevel * 0.4}, {r, n.width}, {n.d / 2.0 - 0.5413 * n.pitch, n.width}});
                Sketch slots = on(SketchPlane::Top);
                polygon(slots, {{r - n.deep, -n.slot / 2.0}, {r + 1.0, -n.slot / 2.0}, {r + 1.0, n.slot / 2.0}, {r - n.deep, n.slot / 2.0}});
                const FeatureId one = addFeature(part, FeatureType::Cut, addSketch(part, std::move(slots)), {{"depth", n.width}, {"through", 1.0}});
                around(part, one, 4);
                thread(part, n.d, n.pitch, 0.0, n.width + n.pitch, true);
            });
        add(K::TabWasher, "tab_washer", "Tab washer MB", G::ShaftParts, [] { return namesOf(shaftNuts()); }, nullptr,
            [](bool, S size, double) { return "DIN 5406 - MB " + size; },
            [](Document& part, S size, double) {
                const ShaftNut& n = rowOf(shaftNuts(), size);
                const double t = n.d <= 20.0 ? 1.0 : n.d <= 50.0 ? 1.25 : 1.5, body = n.outer / 2.0 - 0.4 * n.deep;
                Sketch disc = on(SketchPlane::Top);
                disc.circles.push_back({{0.0, 0.0}, body});
                disc.circles.push_back({{0.0, 0.0}, n.d / 2.0});
                extrude(part, std::move(disc), t);
                // The tabs outside, one of them to be bent into a slot of the nut, and the one inside.
                const double w = n.slot * 0.45;
                Sketch tab = on(SketchPlane::Top);
                polygon(tab, {{body - 1.0, -w}, {n.washer / 2.0, -w}, {n.washer / 2.0, w}, {body - 1.0, w}});
                around(part, extrude(part, std::move(tab), t), n.d <= 17.0 ? 9 : n.d <= 40 ? 11 : 13);
                const double deep = n.d / 2.0 - std::max(1.4, 0.055 * n.d);
                box(part, -n.d / 2.0 - 0.5, 0.0, -n.tab / 2.0, -deep, t, n.tab / 2.0);
            });
        add(K::ShaftCollar, "shaft_collar", "Set collar", G::ShaftParts, [] { return namesOf(collars()); }, nullptr,
            [](bool, S size, double) { return "DIN 705 A - " + size; },
            [](Document& part, S size, double) {
                const Collar& c = rowOf(collars(), size);
                ring(part, c.d, c.D, c.b);
                // The set screw's thread, from the outside to the bore.
                Sketch hole = on(SketchPlane::Right, c.D / 2.0);
                hole.circles.push_back({{0.0, c.b / 2.0}, c.screw / 2.0});
                addFeature(part, FeatureType::Hole, addSketch(part, std::move(hole)), {{"diameter", c.screw}, {"pitch", coarsePitch(c.screw)}, {"depth", (c.D - c.d) / 2.0 + 0.6}});
            });
        add(K::LockingAssembly, "locking_assembly", "Clamping element", G::ShaftParts, [] { return namesOf(lockings()); }, nullptr,
            [](bool, S size, double) { return "Clamping element " + size; },
            [](Document& part, S size, double) {
                const Locking& c = rowOf(lockings(), size);
                const double ri = c.d / 2.0, ro = c.D / 2.0, m = (ri + ro) / 2.0, w = c.width, lean = std::tan(14.0 * kPi / 180.0) * w * 0.42;
                const double wall = 0.16 * (ro - ri);
                // An inner and an outer ring slit once, two cones drawn together between them.
                turn(part, {{ri, 0.0}, {ri + wall, 0.0}, {ri + wall + lean, w / 2.0}, {ri + wall, w}, {ri, w}});
                turn(part, {{ro, 0.0}, {ro, w}, {ro - wall, w}, {ro - wall - lean, w / 2.0}, {ro - wall, 0.0}});
                const double g = 0.05, k = std::tan(14.0 * kPi / 180.0) * 0.84;
                const double h = 0.44 * w, e = 0.02 * w;
                turn(part, {{ri + wall + g + k * e, e}, {ro - wall - g - k * e, e}, {ro - wall - g - k * h, h}, {ri + wall + g + k * h, h}});
                turn(part, {{ri + wall + g + k * h, w - h}, {ro - wall - g - k * h, w - h}, {ro - wall - g - k * e, w - e}, {ri + wall + g + k * e, w - e}});
                // The screws, their heads on the front.
                const double head = 0.75 * c.screw;
                Sketch screw = on(SketchPlane::Front);
                polygon(screw, {{m, e + 0.5}, {m + c.screw / 2.0, e + 0.5}, {m + c.screw / 2.0, w - e}, {m + head, w - e}, {m + head, w - e + c.screw}, {m, w - e + c.screw}});
                const FeatureId one = turnAbout(part, std::move(screw), {m, 0.0}, {0.0, 1.0});
                around(part, one, c.count);
            });
        add(K::BellowsCoupling, "bellows_coupling", "Bellows coupling", G::ShaftParts, [] { return namesOf(bellows()); }, nullptr,
            [](bool, S size, double) { return "Bellows coupling " + size; },
            [](Document& part, S size, double) {
                const Bellows& c = rowOf(bellows(), size);
                look(part, "aluminium");
                const double r = c.D / 2.0, half = c.L / 2.0, hub = std::min(c.clamp, 0.36 * c.L), waves = half - hub;
                // One turned body: hub, waves of the bellows, hub.
                const double top = 0.92 * r, low = std::max(0.72 * r, c.bore / 2.0 + 1.0), t = std::max(0.3, 0.008 * c.D);
                std::vector<Point2> outside = {{r, -half}, {r, -waves}}, inside = {{low - t, -waves}};
                constexpr int kWaves = 4;
                for (int i = 0; i < kWaves; ++i) {
                    const double p = 2.0 * waves / kWaves, y = -waves + p * i;
                    outside.push_back({low, y + 0.15 * p}), outside.push_back({top, y + 0.35 * p}), outside.push_back({top, y + 0.65 * p}), outside.push_back({low, y + 0.85 * p});
                    inside.push_back({low - t, y + 0.15 * p + t}), inside.push_back({top - t, y + 0.35 * p + t}), inside.push_back({top - t, y + 0.65 * p - t}), inside.push_back({low - t, y + 0.85 * p - t});
                }
                outside.push_back({r, waves}), outside.push_back({r, half});
                inside.push_back({low - t, waves});
                std::vector<Point2> section = {{c.bore / 2.0, -half}};
                section.insert(section.end(), outside.begin(), outside.end());
                section.push_back({c.bore / 2.0, half});
                section.push_back({c.bore / 2.0, waves});
                section.insert(section.end(), inside.rbegin(), inside.rend());
                section.push_back({c.bore / 2.0, -waves});
                turn(part, section);
                // Each hub is slit on one side and drawn together by a screw.
                const double screw = c.D < 45 ? 4 : c.D < 60 ? 5 : c.D < 85 ? 6 : c.D < 100 ? 8 : 10;
                for (const double side : {-1.0, 1.0}) {
                    const double y0 = side < 0 ? -half : waves + 2.0, y1 = side < 0 ? -waves - 2.0 : half, y = (y0 + y1) / 2.0, x = (c.bore / 2.0 + r) / 2.0 + 0.1 * r;
                    cutBox(part, 0.0, y0 - (side < 0 ? 1.0 : 0.0), -0.75, r + 1.0, y1 + (side > 0 ? 1.0 : 0.0), 0.75);
                    holeZ(part, x, y, screw * 0.55, -r, r);
                    holeZ(part, x, y, screw * 0.92, 0.35 * r, r);
                }
            });

        add(K::DiscCoupling, "disc_coupling", "Disc coupling", G::ShaftParts, [] { return namesOf(discCouplings()); }, nullptr,
            [](bool, S size, double) { return "Disc coupling " + size; },
            [](Document& part, S size, double) {
                const Discs& c = rowOf(discCouplings(), size);
                look(part, "steel");
                const double r = c.D / 2.0, h = c.hub / 2.0, half = c.L / 2.0, in = half - c.l, flange = std::max(5.0, 0.18 * c.l), sheet = std::min(0.55 * r, h - 3.0);
                const double bolt = c.D < 60 ? 5 : c.D < 90 ? 6 : c.D < 110 ? 8 : 10, circle = (h + r) / 2.0, pack = in - c.pack;  // where a pack ends
                // One turned body: hub with its flange, the pack, the spacer with a flange at each end.
                std::vector<Point2> section = {{c.bore / 2.0, -half}, {h - 1.0, -half}, {h, -half + 1.0}, {h, -in - flange}, {r, -in - flange}, {r, -in}, {0.96 * r, -in}, {0.96 * r, -pack}, {r, -pack}, {r, -pack + flange}, {h, -pack + flange},
                                               {h, pack - flange},   {r, pack - flange},   {r, pack},          {0.96 * r, pack},     {0.96 * r, in},    {r, in}, {r, in + flange}, {h, in + flange},    {h, half - 1.0}, {h - 1.0, half}, {c.bore / 2.0, half}};
                section.push_back({c.bore / 2.0, in}), section.push_back({sheet, in}), section.push_back({sheet, -in}), section.push_back({c.bore / 2.0, -in});
                turn(part, section);
                // The keyways of both hubs (DIN 6885), one bolt between them.
                if (const machine::KeySeat* key = machine::keySeat(c.bore)) {
                    cutBox(part, 0.0, -half - 1.0, -key->b / 2.0, c.bore / 2.0 + key->t2, -in, key->b / 2.0);
                    cutBox(part, 0.0, in, -key->b / 2.0, c.bore / 2.0 + key->t2, half + 1.0, key->b / 2.0);
                }
                // Four screws through each pack, by turns from the hub and from the spacer.
                for (const double at : {-in - flange - 0.6 * bolt, -pack + flange, pack - flange - 0.6 * bolt, in + flange}) {
                    Sketch heads = on(SketchPlane::Top, at);
                    for (int i = 0; i < 4; ++i) {
                        const double angle = kPi / 4.0 + i * kPi / 2.0;
                        Sketch one = on(SketchPlane::Top, at);
                        hexagon(one, bolt < 5.5 ? 8 : bolt < 7 ? 10 : bolt < 9 ? 13 : 16);
                        for (const SketchLine& l : one.lines) heads.lines.push_back({{l.a.x + circle * std::cos(angle), l.a.y + circle * std::sin(angle)}, {l.b.x + circle * std::cos(angle), l.b.y + circle * std::sin(angle)}});
                    }
                    extrude(part, std::move(heads), 0.6 * bolt);
                }
            });

        // --- seals ---
        add(K::ShaftSeal, "shaft_seal", "Rotary shaft seal", G::Seals, [] { return namesOf(shaftSeals()); }, nullptr,
            [](bool iso, S size, double) { return (iso ? "ISO 6194 - " : "DIN 3760 A - ") + size; },
            [](Document& part, S size, double) {
                const Triple& s = rowOf(shaftSeals(), size);
                look(part, "rubber");
                const double r = s.a / 2.0, R = s.b / 2.0, b = s.c, w = std::min(1.2, 0.12 * (R - r) + 0.4), room = R - r;
                // The shell outside, its back plate, the lip with its garter spring and the dust lip.
                turn(part, {{R, 0.0}, {R, b}, {R - w, b}, {R - w, 1.6}, {r + 0.42 * room, 1.6}, {r + 0.36 * room, 0.55 * b}, {r + 0.42 * room, 0.95 * b}, {r + 0.14 * room, 0.95 * b},
                            {r, 0.72 * b}, {r + 0.12 * room, 0.5 * b}, {r + 0.14 * room, 0.22 * b}, {r + 0.02 * room, 0.08 * b}, {r + 0.06 * room, 0.0}});
                Sketch spring = on(SketchPlane::Front);
                spring.circles.push_back({{r + 0.48 * room, 0.74 * b}, 0.055 * room + 0.2});
                turnAbout(part, std::move(spring), {0.0, 0.0}, {0.0, 1.0});
            });
        add(K::ORing, "o_ring", "O-ring", G::Seals, [] { return namesOf(oRings()); }, nullptr,
            [](bool, S size, double) { return "ISO 3601 - " + size; },
            [](Document& part, S size, double) {
                const Pair& o = rowOf(oRings(), size);
                look(part, "rubber");
                Sketch cord = on(SketchPlane::Front);
                cord.circles.push_back({{(o.a + o.b) / 2.0, 0.0}, o.b / 2.0});
                turnAbout(part, std::move(cord), {0.0, 0.0}, {0.0, 1.0});
            });

        // --- springs ---
        const auto coil = [](Document& part, double wire, double mean, double turns, double closed, double y0, double y1) {
            Sketch axis = on(SketchPlane::Top, y0);
            axis.circles.push_back({{0.0, 0.0}, mean / 2.0});
            addFeature(part, FeatureType::Thread, addSketch(part, std::move(axis)), {{"wire", wire}, {"diameter", mean}, {"pitch", (y1 - y0) / turns}, {"depth", y1 - y0}, {"turns", turns}, {"closed", closed}, {"flip", 1.0}});
        };
        add(K::CompressionSpring, "compression_spring", "Compression spring", G::Springs, [] { return namesOf(coils()); }, nullptr,
            [](bool, S size, double) { return "EN 13906-1 - " + size + ", L0 = " + num(rowOf(coils(), size).free); },
            [coil](Document& part, S size, double) {
                const Coil& c = rowOf(coils(), size);
                coil(part, c.wire, c.mean, c.turns + 2.0, 1.0, c.wire / 2.0, c.free - c.wire / 2.0);
                // Ground flat at both ends.
                const double far = c.mean + 4.0 * c.wire;
                cutBox(part, -far, -c.wire, -far, far, c.wire * 0.28, far);
                cutBox(part, -far, c.free - c.wire * 0.28, -far, far, c.free + c.wire, far);
            });
        add(K::TensionSpring, "tension_spring", "Tension spring", G::Springs,
            [] {
                std::vector<std::string> names;
                for (const auto& [d, D] : std::vector<std::pair<double, double>>{{0.5, 4}, {0.8, 6.3}, {1, 8}, {1.25, 10}, {1.6, 12.5}, {2, 16}, {2.5, 20}, {3.2, 25}, {4, 32}, {5, 40}}) {
                    for (const int n : {10, 20, 40}) names.push_back(num(d) + " x " + num(D) + " x " + std::to_string(n));
                }
                return names;
            }, nullptr,
            [](bool, S size, double) { return "EN 13906-2 - " + size; },
            [coil](Document& part, S size, double) {
                double d = 1, D = 8, n = 10;
                std::sscanf(size.c_str(), "%lf x %lf x %lf", &d, &D, &n);
                const double body = n * d * 1.02;
                coil(part, d, D, n, 0.0, 0.0, body);
                // A German loop at each end: a ring standing in the axis.
                standingRing(part, -D / 2.0, D / 2.0, d / 2.0);
                standingRing(part, body + D / 2.0, D / 2.0, d / 2.0);
            });
        add(K::DiscSpring, "disc_spring", "Disc spring", G::Springs, [] { return namesOf(discs()); }, nullptr,
            [](bool iso, S size, double) { return (iso ? "EN 16983 - " : "DIN 2093 - ") + size; },
            [](Document& part, S size, double) {
                const Disc& s = rowOf(discs(), size);
                turn(part, {{s.De / 2.0, 0.0}, {s.De / 2.0, s.t}, {s.Di / 2.0, s.t + s.h}, {s.Di / 2.0, s.h}});
            });
        add(K::GasSpring, "gas_spring", "Gas spring", G::Springs, [] { return std::vector<std::string>{"6 - 15", "8 - 18", "8 - 22", "10 - 22", "14 - 28"}; },
            [](S size) { return size[0] == '6' ? strokes(200) : size[0] == '8' ? strokes(320) : strokes(500); },
            [](bool, S size, double length) { return "Gas spring " + size + ", stroke " + num(length); },
            [](Document& part, S size, double stroke) {
                double rod = 8, tube = 18;
                std::sscanf(size.c_str(), "%lf - %lf", &rod, &tube);
                look(part, "steel", 0xFF26282B);
                const double body = stroke + 2.2 * tube + 15.0, eye = 0.75 * tube, end = body + stroke + 12.0;
                barY(part, 0.0, 0.0, tube / 2.0, 0.0, body);
                barY(part, 0.0, 0.0, rod / 2.0, body - 1.0, end);
                for (const auto& [y, up] : {std::pair{-0.6 * eye, 1.0}, std::pair{end + 0.6 * eye, -1.0}}) {
                    barZ(part, 0.0, y, eye / 2.0 + 1.5, -rod * 0.6, rod * 0.6);
                    barY(part, 0.0, 0.0, rod * 0.55, std::min(y, y + up * eye * 0.65), std::max(y, y + up * eye * 0.65));
                    holeZ(part, 0.0, y, rod * 0.5 + 0.1, -rod, rod);
                }
            });
        add(K::ShockAbsorber, "shock_absorber", "Shock absorber", G::Springs, [] { return namesOf(shocks()); }, nullptr,
            [](bool, S size, double) { return "Shock absorber " + size + ", stroke " + num(rowOf(shocks(), size).stroke); },
            [](Document& part, S size, double) {
                const Shock& s = rowOf(shocks(), size);
                look(part, "steel", 0xFF33363A);
                barY(part, 0.0, 0.0, s.d / 2.0, -s.body, 0.0);
                barY(part, 0.0, 0.0, s.rod / 2.0, -1.0, s.stroke + 1.0);
                barY(part, 0.0, 0.0, s.d * 0.36, s.stroke, s.stroke + 0.35 * s.d);
                Sketch nut = on(SketchPlane::Top, -0.45 * s.body);
                hexagon(nut, s.d < 11 ? s.d + 3 : s.d * 1.3);
                extrude(part, std::move(nut), 0.35 * s.d);
                threadUp(part, s.d, s.pitch, -s.body, -0.45 * s.body);
                threadUp(part, s.d, s.pitch, -0.45 * s.body + 0.35 * s.d + 1.5 * s.pitch, -s.pitch);
            });

        // --- pneumatics: the rod comes out at the top, the front cover's face at y = 0 ---
        add(K::Cylinder, "cylinder", "Pneumatic cylinder ISO 15552", G::Cylinders, [] { return namesOf(cylinders()); }, [](S) { return strokes(1000); },
            [](bool, S size, double stroke) { return "ISO 15552 - " + size + " x " + num(stroke); },
            [](Document& part, S size, double stroke) { isoCylinder(part, size, stroke, Piece::Whole); });
        add(K::CompactCylinder, "compact_cylinder", "Compact cylinder ISO 21287", G::Cylinders, [] { return namesOf(compacts()); }, [](S) { return strokes(300); },
            [](bool, S size, double stroke) { return "ISO 21287 - " + size + " x " + num(stroke); },
            [](Document& part, S size, double stroke) { compactCylinder(part, size, stroke, Piece::Whole); });
        add(K::MiniCylinder, "mini_cylinder", "Round cylinder ISO 6432", G::Cylinders, [] { return namesOf(minis()); }, [](S size) { return strokes(size == "8" || size == "10" ? 100 : size == "12" ? 200 : 500); },
            [](bool, S size, double stroke) { return "ISO 6432 - " + size + " x " + num(stroke); },
            [](Document& part, S size, double stroke) { roundCylinder(part, size, stroke, Piece::Whole); });
        add(K::GuidedCylinder, "guided_cylinder", "Guided cylinder", G::Cylinders, [] { return std::vector<std::string>{"16", "20", "25", "32", "40", "50", "63"}; }, [](S) { return strokes(200); },
            [](bool, S size, double stroke) { return "Guided cylinder " + size + " x " + num(stroke); },
            [](Document& part, S size, double stroke) {
                look(part, "aluminium");
                const double bore = std::atof(size.c_str()), wide = 2.1 * bore + 32.0, deep = 1.1 * bore + 14.0, body = stroke + 0.6 * bore + 30.0, rod = 0.4 * bore, guide = 0.35 * bore + 4.0, t = 0.2 * bore + 7.0;
                box(part, -wide / 2.0, -body, -deep / 2.0, wide / 2.0, 0.0, deep / 2.0, 3.0);
                for (const double side : {-1.0, 1.0}) barY(part, side * (wide / 2.0 - guide), 0.0, guide / 2.0, -body * 0.5, 6.5);
                barY(part, 0.0, 0.0, rod / 2.0, -1.0, 6.5);
                box(part, -wide / 2.0 + 1.0, 6.0, -deep / 2.0 + 1.0, wide / 2.0 - 1.0, 6.0 + t, deep / 2.0 - 1.0, 2.0);
                const double screw = bore < 22 ? 5 : bore < 35 ? 6 : 8, x = wide / 2.0 - guide, z = deep / 2.0 - screw * 1.2;
                holesY(part, {{x * 0.55, z}, {x * 0.55, -z}, {-x * 0.55, z}, {-x * 0.55, -z}}, screw / 2.0, 6.0, 6.0 + t);
                for (const double side : {-1.0, 1.0}) {
                    holeZ(part, side * x * 0.5, -0.25 * body, screw * 0.55, -deep / 2.0, deep / 2.0);
                    holeZ(part, side * x * 0.5, -0.75 * body, screw * 0.55, -deep / 2.0, deep / 2.0);
                }
            });
        // Its face against the cover at y = 0, the foot reaching away from the cylinder.
        add(K::CylinderFoot, "cylinder_foot", "Foot mounting MS1", G::Cylinders, [] { return namesOf(cylinders()); }, nullptr,
            [](bool, S size, double) { return "ISO 15552 MS1 - " + size; },
            [](Document& part, S size, double) {
                const Cyl& c = rowOf(cylinders(), size);
                static const std::map<std::string, std::array<double, 5>> more = {  // AH, AB, TR, AO + reach, plate
                    {"32", {32, 7, 32, 35, 4}}, {"40", {36, 9, 36, 36, 4}}, {"50", {45, 9, 45, 47, 5}}, {"63", {50, 9, 50, 45, 5}}, {"80", {63, 12, 63, 55, 6}}, {"100", {71, 14, 75, 57, 6}}, {"125", {90, 16, 90, 70, 8}}};
                const auto [ah, ab, tr, reach, t] = more.at(size);
                const double h = c.e / 2.0, s = c.tg / 2.0;
                box(part, -ah, 0.0, -h, c.tg / 2.0 + 1.2 * c.rt, t, h, 0.0);
                box(part, -ah, 0.0, -h, -ah + t, reach, h, 0.0);
                holesY(part, {{s, s}, {s, -s}, {-s, s}, {-s, -s}}, c.rt * 0.55, 0.0, t);
                holesY(part, {{0.0, 0.0}}, c.spigot / 2.0 + 0.1, 0.0, t);
                Sketch holes = on(SketchPlane::Right, -ah + t);
                for (const double side : {-1.0, 1.0}) holes.circles.push_back({{side * tr / 2.0, reach - 1.3 * ab}, ab / 2.0});
                addFeature(part, FeatureType::Cut, addSketch(part, std::move(holes)), {{"depth", t}});
            });
        add(K::CylinderClevis, "cylinder_clevis", "Rear clevis MP2", G::Cylinders, [] { return namesOf(cylinders()); }, nullptr,
            [](bool, S size, double) { return "ISO 15552 MP2 - " + size; },
            [](Document& part, S size, double) {
                const Cyl& c = rowOf(cylinders(), size);
                static const std::map<std::string, std::array<double, 5>> more = {  // pin, FL, CB inside, UB outside, plate
                    {"32", {10, 22, 26, 45, 9}}, {"40", {12, 25, 28, 52, 9}}, {"50", {12, 27, 32, 60, 11}}, {"63", {16, 32, 40, 70, 11}}, {"80", {16, 36, 50, 90, 14}}, {"100", {20, 41, 60, 110, 14}}, {"125", {25, 50, 70, 130, 20}}};
                const auto [pin, fl, cb, ub, t] = more.at(size);
                look(part, "aluminium");
                const double h = c.e / 2.0, s = c.tg / 2.0;
                box(part, -h, 0.0, -h, h, t, h, 0.09 * c.e);
                for (const double side : {-1.0, 1.0}) {
                    const double z0 = side < 0 ? -ub / 2.0 : cb / 2.0, z1 = side < 0 ? -cb / 2.0 : ub / 2.0;
                    box(part, -pin, t - 0.5, z0, pin, fl, z1);
                    barZ(part, 0.0, fl, pin, z0, z1);
                }
                holeZ(part, 0.0, fl, pin / 2.0, -ub, ub);
                holesY(part, {{s, s}, {s, -s}, {-s, s}, {-s, -s}}, c.rt * 0.55, 0.0, t);
                holesY(part, {{0.0, 0.0}}, c.spigot / 2.0 + 0.1, 0.0, 4.5);
            });
        add(K::RodClevis, "rod_clevis", "Rod clevis", G::Cylinders, [] { return namesOf(rodClevises()); }, nullptr,
            [](bool, S size, double) { return "ISO 8140 - " + size; },
            [](Document& part, S size, double) {
                const RodEnd& c = rowOf(rodClevises(), size);
                // The pin at y = 0, the thread's mouth below.
                const double h = c.width / 2.0, top = 0.6 * c.width + 0.5 * c.hole;
                box(part, -h, -c.reach + 0.55 * c.width, -h, h, top, h, 0.08 * c.width);
                barY(part, 0.0, 0.0, 0.9 * h, -c.reach, -c.reach + 0.55 * c.width + 0.5);
                cutBox(part, -h - 1.0, -1.0 * c.hole - 0.1 * c.reach, -c.hole / 2.0, h + 1.0, top + 1.0, c.hole / 2.0);
                holeZ(part, 0.0, 0.0, c.hole / 2.0, -h, h);
                Sketch bore = on(SketchPlane::Top, -c.reach);
                bore.circles.push_back({{0.0, 0.0}, c.d / 2.0});
                addFeature(part, FeatureType::Hole, addSketch(part, std::move(bore)), {{"diameter", c.d}, {"pitch", c.pitch}, {"depth", 0.9 * c.reach - c.hole + 0.5}, {"flip", 1.0}});
            });
        add(K::RodEye, "rod_eye", "Rod eye", G::Cylinders, [] { return namesOf(rodEyes()); }, nullptr,
            [](bool, S size, double) { return "ISO 8139 - " + size; },
            [](Document& part, S size, double) {
                const RodEnd& c = rowOf(rodEyes(), size);
                const double neck = 0.75 * c.width;
                barZ(part, 0.0, 0.0, c.outer / 2.0, -neck / 2.0, neck / 2.0);
                Sketch shank = on(SketchPlane::Front);
                polygon(shank, {{0.0, -c.reach}, {0.75 * c.d, -c.reach}, {0.75 * c.d, -c.reach * 0.62}, {0.62 * c.d, -c.outer * 0.3}, {0.0, -c.outer * 0.3}});
                turn(part, std::move(shank));
                Sketch flats = on(SketchPlane::Top, -c.reach + 1.0);
                hexagon(flats, 1.65 * c.d);
                extrude(part, std::move(flats), 0.45 * c.d + 2.0);
                Sketch bore = on(SketchPlane::Top, -c.reach);
                bore.circles.push_back({{0.0, 0.0}, c.d / 2.0});
                addFeature(part, FeatureType::Hole, addSketch(part, std::move(bore)), {{"diameter", c.d}, {"pitch", c.pitch}, {"depth", c.reach - c.outer * 0.62}, {"flip", 1.0}});
                // The seat of the ball and the ball with its bore.
                Sketch seat = on(SketchPlane::Right);
                const double s = c.ball / 2.0 + 0.05, w = neck / 2.0 + 0.5, e = std::sqrt(std::max(1.0, s * s - w * w));
                path(seat, {{-w, e}, {-w, 0.0}, {w, 0.0}, {w, e}});
                seat.arcs.push_back({{0.0, 0.0}, {w, e}, {-w, e}});
                addFeature(part, FeatureType::Revolve, addSketch(part, std::move(seat)), {{"angle", 360.0}, {"axisX", 0.0}, {"axisY", 0.0}, {"axisDirX", 1.0}, {"axisDirY", 0.0}, {"cut", 1.0}});
                Sketch joint = on(SketchPlane::Right);
                const double b = c.width / 2.0, r = c.ball / 2.0, f = std::sqrt(std::max(1.0, r * r - b * b)), hole = c.hole / 2.0;
                path(joint, {{-b, f}, {-b, hole}, {b, hole}, {b, f}});
                joint.arcs.push_back({{0.0, 0.0}, {b, f}, {-b, f}});
                addFeature(part, FeatureType::Revolve, addSketch(part, std::move(joint)), {{"angle", 360.0}, {"axisX", 0.0}, {"axisY", 0.0}, {"axisDirX", 1.0}, {"axisDirY", 0.0}});
            });

        // --- handling ---
        add(K::ParallelGripper, "parallel_gripper", "Parallel gripper", G::Handling, [] { return std::vector<std::string>{"10", "16", "20", "25", "32", "40"}; }, nullptr,
            [](bool, S size, double) { return "Parallel gripper " + size; },
            [](Document& part, S size, double) {
                look(part, "aluminium");
                const double b = std::atof(size.c_str()), wide = 2.6 * b + 8.0, deep = 1.4 * b + 4.0, high = 2.2 * b + 14.0, jaw = 0.75 * b + 2.0, rail = 0.9 * b + 3.0;
                box(part, -wide / 2.0, -high, -deep / 2.0, wide / 2.0, 0.0, deep / 2.0, 2.0);
                // The guide across the top and the two jaws on it.
                box(part, -wide / 2.0, -0.5, -rail / 2.0, wide / 2.0, 0.45 * b, rail / 2.0);
                for (const double side : {-1.0, 1.0}) {
                    const double x0 = side * 0.12 * b, x1 = side * (0.12 * b + jaw);
                    box(part, std::min(x0, x1), 0.45 * b + 0.2, -deep * 0.42, std::max(x0, x1), 0.45 * b + 0.2 + 0.9 * b, deep * 0.42);
                    Sketch holes = on(SketchPlane::Front, deep * 0.42);
                    for (const double y : {0.75, 1.1}) holes.circles.push_back({{(x0 + x1) / 2.0, (y + 0.02) * b + 0.2}, 0.07 * b + 0.8});
                    addFeature(part, FeatureType::Cut, addSketch(part, std::move(holes)), {{"depth", deep}});
                }
                const double t = 0.36 * deep;
                holesY(part, {{t * 1.4, t}, {-t * 1.4, t}, {t * 1.4, -t}, {-t * 1.4, -t}}, 0.05 * b + 1.2, -high, -high + 0.6 * b);
                holeZ(part, 0.0, -0.35 * high, 2.2 + 0.05 * b, deep / 2.0 - 6.0, deep / 2.0);
                holeZ(part, 0.0, -0.8 * high, 2.2 + 0.05 * b, deep / 2.0 - 6.0, deep / 2.0);
            });
        add(K::SuctionCup, "suction_cup", "Suction cup", G::Handling, [] { return std::vector<std::string>{"10", "15", "20", "30", "40", "50", "60", "80", "100"}; }, nullptr,
            [](bool, S size, double) { return "Suction cup " + size; },
            [](Document& part, S size, double) {
                look(part, "rubber", 0xFF2D4A7A);
                const double D = std::atof(size.c_str()), r = D / 2.0, h = 0.28 * D + 6.0, stem = D < 25 ? 5.0 : D < 55 ? 8.0 : 11.0, t = 0.045 * D + 0.8;
                // The lip down at y = 0, the nipple with its thread above.
                turn(part, {{r, 0.0}, {r - 0.4 * t, 0.0}, {stem * 0.7, 0.52 * h}, {stem * 0.35, 0.52 * h}, {stem * 0.35, h}, {stem * 1.25, h}, {stem * 1.25, 0.52 * h + t}, {r, 0.3 * t}});
                Sketch nut = on(SketchPlane::Top, h);
                hexagon(nut, stem * 2.6);
                nut.circles.push_back({{0.0, 0.0}, stem * 0.35});
                extrude(part, std::move(nut), stem * 0.8);
                const double thread = D < 25 ? 5.0 : D < 55 ? 9.73 : 13.16;
                Sketch pipe = on(SketchPlane::Top, h + stem * 0.8 - 0.2);
                pipe.circles.push_back({{0.0, 0.0}, thread / 2.0});
                pipe.circles.push_back({{0.0, 0.0}, stem * 0.35});
                extrude(part, std::move(pipe), 8.2);
            });

        // --- pins ---
        add(K::SpringPin, "spring_pin", "Spring pin", G::Pins, [] { return std::vector<std::string>{"2", "3", "4", "5", "6", "8", "10", "12"}; }, [](S size) { return bolts(1.9 * std::atof(size.c_str()), 10.0 * std::atof(size.c_str())); },
            [](bool iso, S size, double length) { return withLength((iso ? "ISO 8752 - " : "DIN 1481 - ") + size, length); },
            [](Document& part, S size, double length) {
                static const std::map<std::string, double> walls = {{"2", 0.4}, {"3", 0.6}, {"4", 0.8}, {"5", 1.0}, {"6", 1.2}, {"8", 1.5}, {"10", 2.0}, {"12", 2.5}};
                const double d = std::atof(size.c_str()) * 1.05, t = walls.at(size);
                ring(part, d - 2.0 * t, d, length);
                cutBox(part, 0.0, -1.0, -0.6 * t, d, length + 1.0, 0.6 * t);
            });
        add(K::TaperPin, "taper_pin", "Taper pin", G::Pins, [] { return std::vector<std::string>{"3", "4", "5", "6", "8", "10", "12", "16"}; }, [](S size) { return bolts(4.0 * std::atof(size.c_str()), 15.0 * std::atof(size.c_str())); },
            [](bool iso, S size, double length) { return withLength((iso ? "ISO 2339 - " : "DIN 1 - ") + size, length); },
            [](Document& part, S size, double length) {
                const double r = std::atof(size.c_str()) / 2.0;
                turn(part, {{0.0, 0.0}, {r, 0.0}, {r + length / 100.0, length}, {0.0, length}});
            });
        add(K::SplitPin, "split_pin", "Split pin", G::Pins, [] { return std::vector<std::string>{"1.6", "2", "2.5", "3.2", "4", "5", "6.3", "8"}; }, [](S size) { return bolts(6.0 * std::atof(size.c_str()), 25.0 * std::atof(size.c_str())); },
            [](bool iso, S size, double length) { return withLength((iso ? "ISO 1234 - " : "DIN 94 - ") + size, length); },
            [](Document& part, S size, double length) {
                const double d = 0.9 * std::atof(size.c_str()), eye = 0.95 * d;
                // Two half round legs, one a little longer, and the eye.
                for (const double side : {-1.0, 1.0}) {
                    Sketch leg = on(SketchPlane::Top, side < 0 ? -length : -length - 1.2 * d);
                    const double x = 0.04 * d * side;
                    leg.arcs.push_back(side > 0 ? SketchArc{{x, 0.0}, {x, -d / 2.0}, {x, d / 2.0}} : SketchArc{{x, 0.0}, {x, d / 2.0}, {x, -d / 2.0}});
                    leg.lines.push_back({{x, d / 2.0}, {x, -d / 2.0}});
                    extrude(part, std::move(leg), (side < 0 ? length : length + 1.2 * d) + 0.3 * d);
                }
                standingRing(part, eye * 0.95, eye * 0.75, 0.26 * d);
            });

        // --- fixtures ---
        add(K::IndexPlunger, "index_plunger", "Index plunger", G::Fixtures, [] { return std::vector<std::string>{"4 - M8 x 1", "5 - M10 x 1", "6 - M12 x 1.5", "8 - M16 x 1.5", "10 - M20 x 1.5"}; }, nullptr,
            [](bool, S size, double) { return "Index plunger " + size; },
            [](Document& part, S size, double) {
                double pin = 6, d = 12, pitch = 1.5;
                std::sscanf(size.c_str(), "%lf - M%lf x %lf", &pin, &d, &pitch);
                look(part, "steel", 0xFF2A2C2F);
                const double threaded = 1.7 * d, hex = 1.25 * d;
                barY(part, 0.0, 0.0, d / 2.0, -threaded, 0.5);
                barY(part, 0.0, 0.0, pin / 2.0, -threaded - pin, -threaded + 0.5);
                Sketch flats = on(SketchPlane::Top);
                hexagon(flats, hex);
                extrude(part, std::move(flats), 0.55 * d);
                turn(part, {{0.0, 0.5 * d}, {0.7 * d, 0.55 * d + 0.3}, {0.78 * d, 0.95 * d}, {0.95 * d, 1.9 * d}, {0.85 * d, 2.15 * d}, {0.0, 2.2 * d}});
                threadUp(part, d, pitch, -threaded, -0.2);
            });
        add(K::ToggleClamp, "toggle_clamp", "Toggle clamp", G::Fixtures, [] { return std::vector<std::string>{"500 N", "1000 N", "2000 N", "3000 N"}; }, nullptr,
            [](bool, S size, double) { return "Toggle clamp " + size; },
            [](Document& part, S size, double) {
                const double f = std::atof(size.c_str()), s = f < 700 ? 0.7 : f < 1500 ? 1.0 : f < 2500 ? 1.35 : 1.7, t = 2.5 * s;
                // The base, its two cheeks, the arm held level with its spindle, the handle lying back.
                box(part, -28 * s, 0.0, -17 * s, 22 * s, t, 17 * s);
                holesY(part, {{-20 * s, 11 * s}, {-20 * s, -11 * s}, {12 * s, 11 * s}, {12 * s, -11 * s}}, 2.8 * s, 0.0, t);
                for (const double side : {-1.0, 1.0}) {
                    Sketch cheek = on(SketchPlane::Front, side < 0 ? -5.0 * s - t : 5.0 * s);
                    polygon(cheek, {{-14 * s, 0.0}, {14 * s, 0.0}, {16 * s, 30 * s}, {4 * s, 36 * s}, {-10 * s, 26 * s}});
                    extrude(part, std::move(cheek), t);
                    box(part, -14 * s, 0.0, std::min(side * 5 * s, side * 15 * s), 14 * s, t, std::max(side * 5 * s, side * 15 * s));
                }
                Sketch arm = on(SketchPlane::Front, -4.0 * s);
                rounded(arm, {{0.0, 20 * s}, {60 * s, 24 * s}, {60 * s, 34 * s}, {0.0, 32 * s}}, {5 * s, 3 * s, 3 * s, 5 * s});
                extrude(part, std::move(arm), 8.0 * s);
                Sketch lever = on(SketchPlane::Front, -3.0 * s);
                rounded(lever, {{14 * s, 24 * s}, {16 * s, 36 * s}, {-70 * s, 56 * s}, {-72 * s, 46 * s}}, {3 * s, 4 * s, 4 * s, 4 * s});
                extrude(part, std::move(lever), 6.0 * s);
                barZ(part, 10 * s, 27 * s, 3.0 * s, -10 * s, 10 * s);
                barY(part, 52 * s, 0.0, 3.0 * s, 6 * s, 44 * s);
                barY(part, 52 * s, 0.0, 6.0 * s, 2 * s, 8 * s);
                barY(part, 52 * s, 0.0, 5.5 * s, 34 * s, 38 * s);
            });
        add(K::ClampingLever, "clamping_lever", "Clamping lever", G::Fixtures, [] { return std::vector<std::string>{"M5", "M6", "M8", "M10", "M12", "M16"}; }, [](S size) { return bolts(1.9 * std::atof(size.c_str() + 1), 6.5 * std::atof(size.c_str() + 1)); },
            [](bool, S size, double length) { return "Clamping lever " + withLength(size, length); },
            [](Document& part, S size, double length) {
                const double d = std::atof(size.c_str() + 1), hub = 0.95 * d + 3.0, reach = 7.0 * d + 10.0;
                look(part, "steel", 0xFF2A2C2F);
                turn(part, {{0.0, 0.0}, {hub * 0.8, 0.0}, {hub, 0.3 * d}, {hub * 0.95, 2.4 * d}, {hub * 0.6, 2.9 * d}, {0.0, 2.9 * d}});
                Sketch arm = on(SketchPlane::Front, -0.45 * d);
                rounded(arm, {{0.0, 1.0 * d}, {reach * 0.45, 2.3 * d}, {reach, 3.6 * d}, {reach * 0.98, 5.0 * d}, {reach * 0.4, 3.6 * d}, {0.0, 2.4 * d}}, {0, 3 * d, 0.6 * d, 0.6 * d, 3 * d, 0});
                extrude(part, std::move(arm), 0.9 * d);
                barY(part, 0.0, 0.0, d / 2.0, -length, 0.5);
                threadUp(part, d, coarsePitch(d), -length, -0.2);
            });
        const auto lifting = [](Document& part, const Eye& e, bool nut) {
            const double middle = (e.outer + e.inner) / 4.0, wire = (e.outer - e.inner) / 4.0, up = e.height - e.outer / 2.0;
            standingRing(part, up, middle, wire);
            if (nut) {
                barY(part, 0.0, 0.0, e.foot / 2.0, 0.0, std::max(1.05 * e.d, up - middle + 0.5 * wire));
                Sketch hole = on(SketchPlane::Top);
                hole.circles.push_back({{0.0, 0.0}, e.d / 2.0});
                addFeature(part, FeatureType::Hole, addSketch(part, std::move(hole)), {{"diameter", e.d}, {"pitch", e.pitch}, {"depth", 0.95 * e.d}, {"flip", 1.0}});
            } else {
                barY(part, 0.0, 0.0, e.foot / 2.0, 0.0, std::max(2.0, up - middle - 0.4 * wire));
                barY(part, 0.0, 0.0, e.d / 2.0, -e.thread, 0.5);
                threadUp(part, e.d, e.pitch, -e.thread, -e.pitch);
            }
        };
        add(K::EyeBolt, "eye_bolt", "Eye bolt", G::Fixtures, [] { return namesOf(eyes()); }, nullptr, [](bool iso, S size, double) { return (iso ? "ISO 3266 - " : "DIN 580 - ") + size; },
            [lifting](Document& part, S size, double) { lifting(part, rowOf(eyes(), size), false); });
        add(K::EyeNut, "eye_nut", "Eye nut", G::Fixtures, [] { return namesOf(eyes()); }, nullptr, [](bool, S size, double) { return "DIN 582 - " + size; },
            [lifting](Document& part, S size, double) { lifting(part, rowOf(eyes(), size), true); });
        add(K::GreaseNipple, "grease_nipple", "Grease nipple", G::Fixtures, [] { return std::vector<std::string>{"M6 x 1", "M8 x 1", "M10 x 1"}; }, nullptr,
            [](bool, S size, double) { return "DIN 71412 A - " + size; },
            [](Document& part, S size, double) {
                const double d = std::atof(size.c_str() + 1), hex = d + 1.0;
                Sketch flats = on(SketchPlane::Top);
                hexagon(flats, hex);
                extrude(part, std::move(flats), 3.5);
                turn(part, {{0.0, 3.0}, {3.0, 3.0}, {3.0, 5.5}, {2.25, 6.5}, {2.25, 7.5}, {3.25, 8.7}, {2.4, 10.3}, {0.75, 10.8}, {0.0, 10.8}});
                barY(part, 0.0, 0.0, d / 2.0, -5.5, 0.2);
                threadUp(part, d, 1.0, -5.5, -0.5);
                holesY(part, {{0.0, 0.0}}, 0.75, -5.5, 10.8);
            });

        // --- handles ---
        add(K::PullHandle, "pull_handle", "Pull handle", G::Handles, [] { return std::vector<std::string>{"96", "112", "120", "128", "160", "180", "200", "250", "300"}; }, nullptr,
            [](bool, S size, double) { return "Pull handle " + size; },
            [](Document& part, S size, double) {
                look(part, "aluminium", 0xFF2A2C2F);
                const double l = std::atof(size.c_str()), h = 0.12 * l + 32.0, w = l > 190 ? 14.0 : 12.0, t = l > 190 ? 20.0 : 18.0;
                Sketch bow = on(SketchPlane::Front, -t / 2.0);
                const double a = l / 2.0 + w / 2.0, b = l / 2.0 - w / 2.0;
                rounded(bow, {{-a, 0.0}, {-b, 0.0}, {-b, h - w}, {b, h - w}, {b, 0.0}, {a, 0.0}, {a, h}, {-a, h}}, {0, 0, 8, 8, 0, 0, 8 + w, 8 + w});
                extrude(part, std::move(bow), t);
                const double screw = l > 190 ? 8.0 : 6.0;
                for (const double side : {-1.0, 1.0}) {
                    Sketch hole = on(SketchPlane::Top);
                    hole.circles.push_back({{side * l / 2.0, 0.0}, screw / 2.0});
                    addFeature(part, FeatureType::Hole, addSketch(part, std::move(hole)), {{"diameter", screw}, {"pitch", coarsePitch(screw)}, {"depth", 2.0 * screw}, {"flip", 1.0}});
                }
            });
        add(K::StarKnob, "star_knob", "Star knob", G::Handles, [] { return std::vector<std::string>{"32 - M6", "40 - M8", "50 - M10", "63 - M12", "80 - M16"}; }, nullptr,
            [](bool, S size, double) { return "DIN 6336 - " + size; },
            [](Document& part, S size, double) {
                double D = 50, d = 10;
                std::sscanf(size.c_str(), "%lf - M%lf", &D, &d);
                look(part, "steel", 0xFF2A2C2F);
                const double h = 0.66 * D, r = D / 2.0, hub = 0.18 * D + 0.5;
                turn(part, {{0.0, 0.0}, {hub, 0.0}, {hub, 0.36 * h}, {0.88 * r, 0.42 * h}, {r, 0.55 * h}, {r, 0.85 * h}, {0.85 * r, h}, {0.0, h}});
                Sketch dent = on(SketchPlane::Top, 0.38 * h);
                dent.circles.push_back({{1.13 * r, 0.0}, 0.3 * r});
                around(part, addFeature(part, FeatureType::Cut, addSketch(part, std::move(dent)), {{"depth", h}, {"flip", 1.0}}), 7);
                Sketch hole = on(SketchPlane::Top);
                hole.circles.push_back({{0.0, 0.0}, d / 2.0});
                addFeature(part, FeatureType::Hole, addSketch(part, std::move(hole)), {{"diameter", d}, {"pitch", coarsePitch(d)}, {"depth", 0.62 * h}, {"flip", 1.0}});
            });
        add(K::Handwheel, "handwheel", "Handwheel", G::Handles, [] { return std::vector<std::string>{"80", "100", "125", "140", "160", "200", "250", "315"}; }, nullptr,
            [](bool, S size, double) { return "DIN 950 - " + size; },
            [](Document& part, S size, double) {
                static const std::map<std::string, std::array<double, 3>> more = {{"80", {10, 26, 16}},  {"100", {10, 28, 17}}, {"125", {12, 31, 18}}, {"140", {14, 36, 19}},
                                                                                  {"160", {14, 36, 20}}, {"200", {18, 42, 24}}, {"250", {22, 48, 28}}, {"315", {26, 53, 33}}};
                const auto [bore, hub, hubLong] = more.at(size);
                const double D = std::atof(size.c_str()), rim = 0.05 * D + 5.0, middle = D / 2.0 - rim / 2.0, dish = 0.12 * D;
                look(part, "aluminium");
                Sketch ringSketch = on(SketchPlane::Front);
                ringSketch.circles.push_back({{middle, dish}, rim / 2.0});
                turnAbout(part, std::move(ringSketch), {0.0, 0.0}, {0.0, 1.0});
                barY(part, 0.0, 0.0, hub / 2.0, -hubLong / 2.0, hubLong / 2.0);
                // Three spokes up to the rim.
                Sketch spoke = on(SketchPlane::Front, -0.045 * D);
                const double t = 0.035 * D + 2.0;
                polygon(spoke, {{0.3 * hub, -t / 2.0}, {middle, dish - t / 2.0}, {middle, dish + t / 2.0}, {0.3 * hub, t / 2.0}});
                around(part, extrude(part, std::move(spoke), 0.09 * D), 3);
                holesY(part, {{0.0, 0.0}}, bore / 2.0, -hubLong, hubLong);
                const double grip = 0.09 * D + 4.0;
                Sketch handle = on(SketchPlane::Front);
                const double y = dish + rim / 2.0 - 1.5;
                polygon(handle, {{middle, y}, {middle + 0.3 * grip, y}, {middle + 0.3 * grip, y + 3.0}, {middle + 0.5 * grip, y + 0.35 * D}, {middle + 0.35 * grip, y + 0.4 * D}, {middle, y + 0.4 * D}});
                turnAbout(part, std::move(handle), {middle, 0.0}, {0.0, 1.0});
            });
        // Lies flat on the Top plane, open to 180 degrees; the pin along Z.
        add(K::Hinge, "hinge", "Hinge", G::Handles, [] { return std::vector<std::string>{"40 x 40", "50 x 50", "60 x 60", "76 x 76", "100 x 100"}; }, nullptr,
            [](bool, S size, double) { return "Hinge " + size; },
            [](Document& part, S size, double) {
                const double s = std::atof(size.c_str()), t = 0.06 * s + 1.6, r = 0.07 * s + 2.2, pin = 0.5 * r, y = r, hole = s < 55 ? 2.8 : s < 80 ? 3.3 : 4.5;
                look(part, "stainless");
                const double cuts[] = {-0.5, -0.17, 0.17, 0.5};
                for (int i = 0; i < 3; ++i) {
                    const double z0 = cuts[i] * s + (i > 0 ? 0.25 : 0.0), z1 = cuts[i + 1] * s - (i < 2 ? 0.25 : 0.0), side = i == 1 ? -1.0 : 1.0;
                    Sketch knuckle = on(SketchPlane::Front, z0);
                    knuckle.circles.push_back({{0.0, y}, r});
                    knuckle.circles.push_back({{0.0, y}, pin + 0.05});
                    extrude(part, std::move(knuckle), z1 - z0);
                    box(part, std::min(side * 0.8 * r, side * (r + 1.0)), 0.0, z0, std::max(side * 0.8 * r, side * (r + 1.0)), t, z1);
                }
                for (const double side : {-1.0, 1.0}) {
                    const double x0 = side * (r + 0.4), x1 = side * s / 2.0;
                    box(part, std::min(x0, x1), 0.0, -s / 2.0, std::max(x0, x1), t, s / 2.0, 0.0);
                    holesY(part, {{side * 0.34 * s, 0.3 * s}, {side * 0.34 * s, -0.3 * s}}, hole, 0.0, t);
                }
                barZ(part, 0.0, y, pin, -s / 2.0 - 1.0, s / 2.0 + 1.0);
            });

        // --- feet ---
        add(K::LevellingFoot, "levelling_foot", "Levelling foot", G::Feet, [] { return namesOf(feet()); }, [](S size) { return bolts(4.5 * rowOf(feet(), size).d, 16.0 * rowOf(feet(), size).d); },
            [](bool, S size, double length) { return "Levelling foot " + withLength(size, length); },
            [](Document& part, S size, double length) {
                const Foot& f = rowOf(feet(), size);
                look(part, "stainless");
                const double r = f.D / 2.0, h = f.plate;
                // The plate with its pad, the ball in it, the spindle with hexagon and nut.
                barY(part, 0.0, 0.0, f.d / 2.0, h, h + length);
                threadUp(part, f.d, f.pitch, h + 0.5 * f.d, h + length);
                turn(part, {{0.0, 0.0}, {r - 1.0, 0.0}, {r, 1.5}, {r, 0.35 * h}, {0.95 * f.d, h}, {0.7 * f.d, h}, {0.7 * f.d, 0.45 * h}, {0.0, 0.45 * h}});
                turn(part, {{0.0, 0.45 * h + 0.1}, {0.6 * f.d, 0.45 * h + 0.1}, {0.6 * f.d, 0.8 * h}, {0.45 * f.d, 1.1 * h}, {0.0, 1.1 * h}});
                Sketch flats = on(SketchPlane::Top, 1.12 * h);
                hexagon(flats, 0.98 * f.d + 1.0);
                extrude(part, std::move(flats), 0.45 * f.d);
                Sketch nut = on(SketchPlane::Top, h + 0.62 * length);
                hexagon(nut, 1.6 * f.d);
                extrude(part, std::move(nut), 0.8 * f.d);
            });
        add(K::Castor, "castor", "Swivel castor", G::Feet, [] { return namesOf(wheels()); }, nullptr,
            [](bool, S size, double) { return "Swivel castor " + size; },
            [](Document& part, S size, double) {
                const Wheel& w = rowOf(wheels(), size);
                // The plate's top at y = 0; the wheel trails behind the swivel's axis.
                const double r = w.D / 2.0, trail = 0.3 * r + 8.0, t = 2.5 + 0.01 * w.D, axle = -w.height + r, fork = w.width / 2.0 + 3.0, sheet = 2.5 + 0.006 * w.D, race = 0.36 * w.plateZ;
                box(part, -w.plateX / 2.0, -t, -w.plateZ / 2.0, w.plateX / 2.0, 0.0, w.plateZ / 2.0, 4.0);
                holesY(part, {{w.holeX / 2.0, w.holeZ / 2.0}, {w.holeX / 2.0, -w.holeZ / 2.0}, {-w.holeX / 2.0, w.holeZ / 2.0}, {-w.holeX / 2.0, -w.holeZ / 2.0}}, w.hole / 2.0, -t, 0.0);
                barY(part, 0.0, 0.0, race, -t - 0.055 * w.D - 5.0, -t + 0.2);
                const double top = -t - 0.055 * w.D - 4.0;
                box(part, -race, top - sheet, -fork - sheet, race, top + 0.2, fork + sheet);
                for (const double side : {-1.0, 1.0}) {
                    Sketch leg = on(SketchPlane::Front, side < 0 ? -fork - sheet : fork);
                    polygon(leg, {{-race, top}, {race, top}, {trail + 0.16 * r + 3.0, axle - 2.0}, {trail + 3.0, axle - 0.16 * r - 5.0}, {trail - 0.16 * r - 5.0, axle - 2.0}});
                    extrude(part, std::move(leg), sheet);
                }
                Sketch tyre = on(SketchPlane::Front, -w.width / 2.0);
                tyre.circles.push_back({{trail, axle}, r});
                extrude(part, std::move(tyre), w.width);
                barZ(part, trail, axle, 0.09 * r + 2.0, -fork - sheet - 3.0, fork + sheet + 3.0);
            });
        add(K::RubberBuffer, "rubber_buffer", "Rubber buffer", G::Feet, [] { return std::vector<std::string>{"15 x 15 - M4", "20 x 15 - M6", "25 x 20 - M6", "30 x 20 - M8", "40 x 30 - M8", "50 x 40 - M10", "75 x 50 - M12", "100 x 50 - M16"}; }, nullptr,
            [](bool, S size, double) { return "Rubber buffer A " + size; },
            [](Document& part, S size, double) {
                double D = 30, h = 20, d = 8;
                std::sscanf(size.c_str(), "%lf x %lf - M%lf", &D, &h, &d);
                look(part, "rubber");
                const double r = D / 2.0, t = 2.0 + 0.01 * D, stud = 1.2 * d + 9.0;
                // The studs with their threads first, the rubber and its plates over them.
                for (const double end : {h - 0.4 * t, -stud}) {
                    barY(part, 0.0, 0.0, d / 2.0, end, end + stud + 0.4 * t);
                    threadUp(part, d, coarsePitch(d), end, end + stud + 0.4 * t);
                }
                turn(part, {{0.0, 0.0}, {r, 0.0}, {r, t}, {r - 0.04 * D, t + 1.0}, {r - 0.04 * D, h - t - 1.0}, {r, h - t}, {r, h}, {0.0, h}});
            });
        return all;
    }();
    return kinds;
}

std::optional<Document> cylinderPiece(ToolboxKind kind, const std::string& size, double stroke, bool rod) {
    if (machineRow(kind, size).empty()) return std::nullopt;
    Document part(DocumentType::Part, toolboxDesignation(Standard::Iso, kind, size, stroke));
    look(part, "steel");
    const Piece piece = rod ? Piece::Rod : Piece::Body;
    if (kind == K::Cylinder) isoCylinder(part, size, stroke, piece);
    else if (kind == K::CompactCylinder) compactCylinder(part, size, stroke, piece);
    else if (kind == K::MiniCylinder) roundCylinder(part, size, stroke, piece);
    else return std::nullopt;
    return part;
}
double cylinderBody(const std::string& size) { return rowOf(cylinders(), size).l8; }

std::vector<double> machineRow(ToolboxKind kind, const std::string& size) {
    const auto find = [&](const auto& table, const auto& give) -> std::vector<double> {
        for (const auto& row : table) {
            if (row.name == size) return give(row);
        }
        return {};
    };
    using Row = std::vector<double>;
    switch (kind) {
        case K::LockingAssembly:   return find(lockings(), [](const Locking& r) { return Row{r.d, r.D, r.width, r.screw, static_cast<double>(r.count)}; });
        case K::BellowsCoupling:   return find(bellows(), [](const Bellows& r) { return Row{r.torque, r.D, r.L, r.bore, r.clamp}; });
        case K::DiscCoupling:      return find(discCouplings(), [](const Discs& r) { return Row{r.torque, r.D, r.L, r.bore, r.l}; });
        case K::CompressionSpring: return find(coils(), [](const Coil& r) { return Row{r.wire, r.mean, r.turns, r.free}; });
        case K::ORing:             return find(oRings(), [](const Pair& r) { return Row{r.a, r.b}; });
        case K::ShockAbsorber:     return find(shocks(), [](const Shock& r) { return Row{r.d, r.stroke, r.body, r.rod}; });
        case K::Cylinder:          return find(cylinders(), [](const Cyl& r) { return Row{r.bore, r.rod}; });
        case K::CompactCylinder:   return find(compacts(), [](const Compact& r) { return Row{r.bore, r.rod}; });
        case K::MiniCylinder:      return find(minis(), [](const Mini& r) { return Row{r.bore, r.rod}; });
        default:                   return {};
    }
}

const MachineKind* machineKind(ToolboxKind kind) {
    static const std::map<K, const MachineKind*> known = [] {
        std::map<K, const MachineKind*> map;
        for (const MachineKind& each : machineKinds()) map[each.kind] = &each;
        return map;
    }();
    const auto found = known.find(kind);
    return found == known.end() ? nullptr : found->second;
}

}  // namespace ctrl3d::core::toolbox

namespace ctrl3d::core {

std::optional<BearingData> toolboxBearing(ToolboxKind kind, const std::string& size) {
    using K = ToolboxKind;
    const toolbox::BearingRow* row = toolbox::bearingRow(kind, size);
    if (row == nullptr) return std::nullopt;
    BearingData b;
    b.name = row->name, b.d = row->d, b.D = row->D, b.width = row->B, b.C = row->C, b.C0 = row->C0;
    const auto& m = row->more;
    switch (kind) {
        case K::BallBearing: b.f0 = m[0], b.speed = m[1], b.mass = m[2]; break;
        case K::AngularBearing: b.a = m[0], b.speed = m[1], b.mass = m[2], b.e = 1.14, b.Y1 = 0.0, b.Y2 = 0.57, b.Y0 = 0.26; break;  // 40 degrees
        case K::SelfAligningBearing: b.e = m[0], b.Y1 = m[1], b.Y2 = m[2], b.Y0 = m[3], b.speed = m[4], b.mass = m[5]; break;
        case K::CylindricalBearing: b.speed = m[1], b.mass = m[2], b.roller = true; break;
        case K::TaperedBearing: b.a = m[2], b.e = m[3], b.Y2 = m[4], b.Y0 = m[5], b.mass = m[6], b.roller = true; break;
        case K::SphericalBearing: b.e = m[0], b.Y1 = m[1], b.Y2 = m[2], b.Y0 = m[3], b.speed = m[4], b.mass = m[5], b.roller = true; break;
        case K::ThrustBearing: b.speed = m[0], b.thrust = true; break;
        case K::NeedleBearing: b.roller = true; break;
        default: break;
    }
    return b;
}

}  // namespace ctrl3d::core
