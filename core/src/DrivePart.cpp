#include <algorithm>
#include <cmath>
#include <map>
#include <numbers>

#include "ctrl3d/core/DriveSizing.h"

namespace ctrl3d::core {

namespace {

Sketch on(double z) {
    Sketch out;
    out.plane = SketchPlane::Front;
    out.offset = z;
    return out;
}

FeatureId sketched(Document& part, Sketch sketch) {
    Feature feature;
    feature.type = FeatureType::Sketch;
    feature.sketch = std::move(sketch);
    return part.addFeature(std::move(feature));
}

FeatureId made(Document& part, FeatureType type, Sketch sketch, std::map<std::string, double> params, const char* name) {
    Feature feature;
    feature.type = type;
    feature.sketches = {sketched(part, std::move(sketch))};
    feature.params = std::move(params);
    feature.name = name;
    return part.addFeature(std::move(feature));
}

void round(Document& part, double from, double length, double diameter, const char* name) {
    Sketch sketch = on(from);
    sketch.circles.push_back({{0.0, 0.0}, diameter / 2.0});
    made(part, FeatureType::Extrude, std::move(sketch), {{"depth", length}}, name);
}

// A square with its corners on a circle about its middle (0, or a circle beyond them: plain ones).
void square(Sketch& sketch, double side, double corners) {
    const double a = side / 2.0, r = corners / 2.0;
    if (r <= a || r >= a * std::sqrt(2.0) - 1e-6) {
        const Point2 p[4] = {{-a, -a}, {a, -a}, {a, a}, {-a, a}};
        for (int i = 0; i < 4; ++i) sketch.lines.push_back({p[i], p[(i + 1) % 4]});
        return;
    }
    const double b = std::sqrt(r * r - a * a);  // where the circle leaves each side
    sketch.lines.push_back({{-b, -a}, {b, -a}});
    sketch.lines.push_back({{a, -b}, {a, b}});
    sketch.lines.push_back({{b, a}, {-b, a}});
    sketch.lines.push_back({{-a, b}, {-a, -b}});
    sketch.arcs.push_back({{0.0, 0.0}, {b, -a}, {a, -b}});
    sketch.arcs.push_back({{0.0, 0.0}, {a, b}, {b, a}});
    sketch.arcs.push_back({{0.0, 0.0}, {-b, a}, {-a, b}});
    sketch.arcs.push_back({{0.0, 0.0}, {-a, -b}, {-b, -a}});
}

// An IEC motor: its ribbed housing between the end shield and the fan cover, a round flange or feet,
// the terminal box on top. What its maker does not say is drawn as such motors are made.
void iecBody(Document& part, const DriveShape& s) {
    const double r = s.frame / 2.0, core = r * 0.9, plate = s.disc > 0.0 ? (s.plate > 0.0 ? s.plate : s.disc * 0.06) : 0.0;
    const double cover = std::min(s.body * 0.22, s.frame * 0.5), shield = std::min(s.body * 0.1, s.frame * 0.16);
    if (s.disc > 0.0) round(part, -plate, plate, s.disc, "Flange");
    round(part, -plate - shield, shield, 2.0 * core, "End shield");
    round(part, -s.body, cover, s.frame, "Fan cover");
    // The ribs: one outline, a tooth to each.
    Sketch ribs = on(-s.body + cover);
    constexpr int count = 28;
    std::vector<Point2> line;
    for (int i = 0; i < count; ++i) {
        const double step = 2.0 * std::numbers::pi / count, middle = std::numbers::pi / 2.0 + i * step;
        const std::pair<double, double> corners[4] = {{-0.30, core}, {-0.16, r * 0.985}, {0.16, r * 0.985}, {0.30, core}};
        for (const auto& [turn, radius] : corners) line.push_back({radius * std::cos(middle + turn * step), radius * std::sin(middle + turn * step)});
    }
    for (std::size_t i = 0; i < line.size(); ++i) ribs.lines.push_back({line[i], line[(i + 1) % line.size()]});
    made(part, FeatureType::Extrude, std::move(ribs), {{"depth", s.body - cover - plate - shield}}, "Housing");
    // Wide ones are flat below: nothing reaches under the feet.
    if (s.feet() && r > s.height) {
        Sketch under = on(0.0);
        const Point2 p[4] = {{-s.frame, -s.frame}, {s.frame, -s.frame}, {s.frame, -s.height}, {-s.frame, -s.height}};
        for (int i = 0; i < 4; ++i) under.lines.push_back({p[i], p[(i + 1) % 4]});
        made(part, FeatureType::Cut, std::move(under), {{"depth", s.body}}, "Flat below");
    }
    if (s.boxHeight > r) {
        const double w = s.boxWidth > 0.0 ? s.boxWidth : s.frame * 0.62, l = std::min(s.boxLength > 0.0 ? s.boxLength : s.frame * 0.62, s.body - cover - plate), low = r * 0.6;
        Sketch box;
        box.plane = SketchPlane::Top;  // x along X, y along -Z
        box.offset = low;
        const double from = s.boxFrom > 0.0 ? std::min(s.boxFrom, std::max(0.0, s.body - l)) : plate + std::min(shield, std::max(0.0, s.body - cover - plate - l)), half = std::min(w / 2.0, std::sqrt(std::max(0.0, core * core - low * low)) * 1.6);
        const Point2 p[4] = {{-half, from}, {half, from}, {half, from + l}, {-half, from + l}};
        for (int i = 0; i < 4; ++i) box.lines.push_back({p[i], p[(i + 1) % 4]});
        made(part, FeatureType::Extrude, std::move(box), {{"depth", s.boxHeight - low}}, "Terminal box");
    }
    if (s.feet()) {
        const double h = s.height, half = (s.footWidth > 0.0 ? s.footWidth : s.footAcross + 3.0 * s.footHole) / 2.0;
        const double pad = s.footPad > 0.0 ? s.footPad : (half - s.footAcross / 2.0) * 2.2, thick = s.footThickness > 0.0 ? s.footThickness : h * 0.11;
        const double length = s.footLength > s.footAlong ? s.footLength : s.footAlong + 2.6 * s.footHole, from = s.footFrom - (length - s.footAlong) / 2.0;
        Sketch feet = on(-from - length);
        for (const double side : {-1.0, 1.0}) {
            const Point2 p[6] = {{side * half, -h}, {side * (half - pad), -h}, {side * r * 0.52, -r * 0.68}, {side * r * 0.72, -r * 0.44}, {side * (half - pad * 0.62), -h + thick}, {side * half, -h + thick}};
            for (int i = 0; i < 6; ++i) feet.lines.push_back({p[i], p[(i + 1) % 6]});
        }
        made(part, FeatureType::Extrude, std::move(feet), {{"depth", length}}, "Feet");
        Sketch holes;
        holes.plane = SketchPlane::Top;
        holes.offset = -h + thick;
        for (const double x : {-s.footAcross / 2.0, s.footAcross / 2.0})
            for (const double y : {s.footFrom, s.footFrom + s.footAlong}) holes.circles.push_back({{x, y}, s.footHole / 2.0});
        made(part, FeatureType::Cut, std::move(holes), {{"depth", thick}}, "Foot holes");
    }
}

// Where a motor stands: across the plane, its axis at (u, v), from 'start' on along the normal or against
// it; its terminal box lies to 'box' of the axis.
struct MotorPlace {
    SketchPlane plane;
    double u, v, start, along, box;
    Sketch at(double from, double depth) const {
        Sketch out;
        out.plane = plane;
        out.offset = along > 0.0 ? start + from : start - from - depth;
        return out;
    }
};

// The motor of a geared one on its own axis: what lies behind the gears.
void motorBehind(Document& part, const DriveShape& s, const MotorPlace& place, double length) {
    const double r = s.frame / 2.0, core = r * 0.9;
    const double cover = std::min(length * 0.24, s.frame * 0.5), shield = std::min(length * 0.12, s.frame * 0.18);
    const auto disc = [&](double from, double depth, double radius, const char* name) {
        Sketch sketch = place.at(from, depth);
        sketch.circles.push_back({{place.u, place.v}, radius});
        made(part, FeatureType::Extrude, std::move(sketch), {{"depth", depth}}, name);
    };
    disc(0.0, shield, core, "End shield");
    disc(length - cover, cover, r, "Fan cover");
    Sketch ribs = place.at(shield, length - cover - shield);
    constexpr int count = 28;
    std::vector<Point2> line;
    for (int i = 0; i < count; ++i) {
        const double step = 2.0 * std::numbers::pi / count, middle = std::numbers::pi / 2.0 + i * step;
        const std::pair<double, double> corners[4] = {{-0.30, core}, {-0.16, r * 0.985}, {0.16, r * 0.985}, {0.30, core}};
        for (const auto& [turn, radius] : corners) line.push_back({place.u + radius * std::cos(middle + turn * step), place.v + radius * std::sin(middle + turn * step)});
    }
    for (std::size_t i = 0; i < line.size(); ++i) ribs.lines.push_back({line[i], line[(i + 1) % line.size()]});
    made(part, FeatureType::Extrude, std::move(ribs), {{"depth", length - cover - shield}}, "Housing");
    if (s.boxHeight > r) {
        const double h = (s.boxWidth > 0.0 ? s.boxWidth : s.frame * 0.62) / 2.0, l = std::min(s.boxLength > 0.0 ? s.boxLength : s.frame * 0.62, length - s.boxFrom);
        Sketch box = place.at(s.boxFrom, l);
        const double in = place.u + place.box * r * 0.55, out = place.u + place.box * s.boxHeight;
        const Point2 p[4] = {{in, place.v - h}, {out, place.v - h}, {out, place.v + h}, {in, place.v + h}};
        for (int i = 0; i < 4; ++i) box.lines.push_back({p[i], p[(i + 1) % 4]});
        made(part, FeatureType::Extrude, std::move(box), {{"depth", l}}, "Terminal box");
    }
}

// The outline of a housing, its corners broken.
void outline(Sketch& sketch, const std::vector<Point2>& corners, double broken);

// Further gears before the motor, in line with it; the motor then stands behind them.
void foreGears(Document& part, const DriveShape& s, MotorPlace& place) {
    if (!s.fore() || s.turned()) return;
    const double neck = s.foreLength * 0.38, half = s.foreWidth / 2.0;
    Sketch round_ = place.at(0.0, neck);
    round_.circles.push_back({{place.u, place.v}, std::min({s.foreBelow, s.foreAbove, half}) * 0.62});
    made(part, FeatureType::Extrude, std::move(round_), {{"depth", neck}}, "Fore gears' neck");
    Sketch housing = place.at(neck, s.foreLength - neck);
    outline(housing, {{place.u - half, place.v - s.foreBelow}, {place.u + half, place.v - s.foreBelow}, {place.u + half, place.v + s.foreAbove}, {place.u - half, place.v + s.foreAbove}}, half * 0.45);
    made(part, FeatureType::Extrude, std::move(housing), {{"depth", s.foreLength - neck}}, "Fore gears");
    place.start += place.along * s.foreLength, place.v -= s.foreDrop;
}

// A geared motor: the housing of the gears with its bearing in front, on feet or behind a round flange,
// and the motor behind it.
void gearedBody(Document& part, const DriveShape& s) {
    const bool feet = s.feet();
    const double plate = s.disc > 0.0 ? (s.plate > 0.0 ? s.plate : s.disc * 0.06) : 0.0, thick = feet ? (s.footThickness > 0.0 ? s.footThickness : s.height * 0.1) : 0.0;
    const double low = feet ? s.height - thick * 0.5 : s.gearBottom > 0.0 ? s.gearBottom : s.gearTop, half = s.gearWidth / 2.0;
    if (s.disc > 0.0) round(part, -plate, plate, s.disc, "Flange");
    // The housing: round above where its width allows, slanted in to the bearing in front.
    const double nose = std::min(s.gearLength * 0.22, 60.0), bearing = std::max(std::min({s.gearTop, low, half}) * 1.25, s.shaft * 1.6);
    round(part, -nose, nose - plate, bearing, "Bearing");
    const double upper = feet ? std::min(half, std::max(s.footWidth > 0.0 ? s.footWidth / 2.0 * 0.94 : half, half * 0.8)) : half;
    const double corner = std::min(upper * 0.98, s.gearTop * 0.8);
    Sketch housing = on(-s.gearLength);
    const double cut = std::min(half, low) * (feet ? 0.08 : 0.35);
    housing.lines.push_back({{-upper + cut, -low}, {upper - cut, -low}});
    housing.lines.push_back({{upper - cut, -low}, {upper, -low + cut}});
    housing.lines.push_back({{upper, -low + cut}, {upper, s.gearTop - corner}});
    housing.arcs.push_back({{upper - corner, s.gearTop - corner}, {upper, s.gearTop - corner}, {upper - corner, s.gearTop}});
    housing.lines.push_back({{upper - corner, s.gearTop}, {-upper + corner, s.gearTop}});
    housing.arcs.push_back({{-upper + corner, s.gearTop - corner}, {-upper + corner, s.gearTop}, {-upper, s.gearTop - corner}});
    housing.lines.push_back({{-upper, s.gearTop - corner}, {-upper, -low + cut}});
    housing.lines.push_back({{-upper, -low + cut}, {-upper + cut, -low}});
    made(part, FeatureType::Extrude, std::move(housing), {{"depth", s.gearLength - nose}}, "Gear housing");
    if (feet) {
        const double wide = (s.footWidth > 0.0 ? s.footWidth : s.footAcross + 3.0 * s.footHole) / 2.0, pad = s.footPad > 0.0 ? s.footPad : wide * 0.4;
        const double length = s.footLength > s.footAlong ? s.footLength : s.footAlong + 2.6 * s.footHole, from = s.footEnd > 0.0 || s.footLength <= 0.0 ? s.footFrom - s.footEnd : s.footFrom - (length - s.footAlong) / 2.0;
        Sketch rails = on(-from - length);
        for (const double side : {-1.0, 1.0}) {
            const Point2 p[4] = {{side * wide, -s.height}, {side * (wide - pad), -s.height}, {side * (wide - pad), -s.height + thick}, {side * wide, -s.height + thick}};
            for (int i = 0; i < 4; ++i) rails.lines.push_back({p[i], p[(i + 1) % 4]});
        }
        made(part, FeatureType::Extrude, std::move(rails), {{"depth", length}}, "Feet");
        Sketch holes;
        holes.plane = SketchPlane::Top;
        holes.offset = -s.height + thick;
        for (const double x : {-s.footAcross / 2.0, s.footAcross / 2.0})
            for (const double y : {s.footFrom, s.footFrom + s.footAlong}) holes.circles.push_back({{x, y}, s.footHole / 2.0});
        made(part, FeatureType::Cut, std::move(holes), {{"depth", thick}}, "Foot holes");
    }
    MotorPlace place{SketchPlane::Front, 0.0, s.motorRise - s.motorDrop, -s.gearLength, -1.0, 1.0};
    foreGears(part, s, place);
    motorBehind(part, s, place, s.body + place.start);
}

void outline(Sketch& sketch, const std::vector<Point2>& corners, double broken) {
    const std::size_t count = corners.size();
    std::vector<Point2> line;
    for (std::size_t i = 0; i < count; ++i) {
        const Point2 &before = corners[(i + count - 1) % count], &at = corners[i], &after = corners[(i + 1) % count];
        for (const Point2* to : {&before, &after}) {
            const double far = std::hypot(to->x - at.x, to->y - at.y), part = std::min(broken, far * 0.45) / far;
            line.push_back({at.x + (to->x - at.x) * part, at.y + (to->y - at.y) * part});
        }
    }
    for (std::size_t i = 0; i < line.size(); ++i) sketch.lines.push_back({line[i], line[(i + 1) % line.size()]});
}

// A geared motor with its output beside its motor or square to it: a housing with a solid or a hollow
// shaft, a round flange, feet or an eye against turning.
void unitBody(Document& part, const DriveShape& s) {
    const bool feet = s.feet();
    const double half = s.gearWidth / 2.0, low = feet ? s.height : s.gearBottom, back = s.gearFrom + s.gearDepth, r = s.frame / 2.0;
    const double axis = s.motorRise - s.motorDrop;
    const double left = s.angled() ? s.gearFront : half, right = s.angled() ? s.gearBack : half, broken = std::min(left, low) * 0.14;
    const auto block = [&](std::vector<Point2> corners, double from, double to, const char* name) {
        Sketch sketch = on(-to);
        outline(sketch, corners, broken);
        made(part, FeatureType::Extrude, std::move(sketch), {{"depth", to - from}}, name);
    };
    if (s.angled()) {
        // Lower towards the motor where that leaves its shield room.
        const double end = std::min(s.gearTop, std::max(axis + r * 0.92, s.gearTop * 0.55)), step = std::min(right * 0.45, left);
        if (end < s.gearTop - 2.0) block({{-left, -low}, {right, -low}, {right, end}, {right - step * 0.4, end}, {step * 0.9, s.gearTop}, {-left, s.gearTop}}, s.gearFrom, back, "Gear housing");
        else block({{-left, -low}, {right, -low}, {right, s.gearTop}, {-left, s.gearTop}}, s.gearFrom, back, "Gear housing");
    } else {
        // It narrows above the output; where the motor begins before its back, only what lies under the motor goes on.
        const double turn = std::min(s.gearTop * 0.45, axis), upper = half * 0.8, to = std::min(back, s.gearLength);
        block({{-half, -low}, {half, -low}, {half, turn * 0.6}, {upper, axis}, {upper * 0.94, s.gearTop}, {-upper * 0.94, s.gearTop}, {-upper, axis}, {-half, turn * 0.6}}, s.gearFrom, to, "Gear housing");
        const double under = axis - r * 1.04;
        if (back > to + 0.05 && under > -low * 0.5) block({{-half * 0.96, -low * 0.97}, {half * 0.96, -low * 0.97}, {half * 0.96, under}, {-half * 0.96, under}}, to, back, "Gear housing behind");
        if (s.gearLength > back + 0.05) {
            Sketch between = on(-s.gearLength);
            between.circles.push_back({{0.0, axis}, r * 0.86});
            made(part, FeatureType::Extrude, std::move(between), {{"depth", s.gearLength - back}}, "Motor side");
        }
    }
    if (s.angled()) {
        const double start = s.motorStart();
        if (start > s.gearBack + 0.05) {
            Sketch between;
            between.plane = SketchPlane::Right, between.offset = s.gearBack;
            between.circles.push_back({{s.motorDepth, axis}, std::min(r * 0.92, s.gearDepth * 0.5)});
            made(part, FeatureType::Extrude, std::move(between), {{"depth", start - s.gearBack}}, "Motor side");
        }
        MotorPlace place{SketchPlane::Right, s.motorDepth, axis, start, 1.0, -1.0};
        if (s.turned()) {
            // A worm gear before the worm gear: the motor lies along the output, behind.
            const double x = start + s.foreSide, half_ = s.foreWidth / 2.0;
            Sketch neck = place.at(0.0, s.foreSide - half_);
            neck.circles.push_back({{s.motorDepth, axis}, std::min({s.foreBelow, s.foreAbove, s.foreDepth, s.foreFront}) * 0.86});
            made(part, FeatureType::Extrude, std::move(neck), {{"depth", s.foreSide - half_}}, "Fore gears' neck");
            block({{x - half_, axis - s.foreBelow}, {x + half_, axis - s.foreBelow}, {x + half_, axis + s.foreAbove}, {x - half_, axis + s.foreAbove}}, s.motorDepth - s.foreFront, s.motorDepth + s.foreDepth, "Fore gears");
            place = {SketchPlane::Front, x, axis + s.foreRise, -s.motorDepth - s.foreDepth, -1.0, 1.0};
            if (s.foreLength > s.foreDepth + 0.05) {
                Sketch between = place.at(0.0, s.foreLength - s.foreDepth);
                between.circles.push_back({{place.u, place.v}, r * 0.86});
                made(part, FeatureType::Extrude, std::move(between), {{"depth", s.foreLength - s.foreDepth}}, "Motor side");
                place.start -= s.foreLength - s.foreDepth;
            }
        }
        foreGears(part, s, place);
        motorBehind(part, s, place, s.motorLength);
    } else {
        MotorPlace place{SketchPlane::Front, 0.0, axis, -s.gearLength, -1.0, 1.0};
        foreGears(part, s, place);
        motorBehind(part, s, place, s.body + place.start);
    }
    if (s.cover > s.shaft && s.coverLength > 0.0) round(part, -back - s.coverLength, s.coverLength, s.cover, "Cover of the shrink disc");
    // The flange and its neck, or the bearing before the housing.
    if (s.disc > 0.0) {
        const double plate = s.plate > 0.0 ? s.plate : s.disc * 0.06, neck = std::min(s.circle > 0.0 ? s.circle - 2.6 * s.hole : s.disc * 0.7, 2.0 * std::min({half, low, left}) * 0.98);
        if (s.flangeSide > 0.0) {
            // Straight sides, the corners cut where the slots leave them.
            const double a = s.flangeSide / 2.0, c = std::max(a * 0.5, (s.circle / 2.0 + s.hole * 0.4) * std::sqrt(2.0) - a);
            Sketch flange = on(-plate);
            const Point2 p[8] = {{-c, -a}, {c, -a}, {a, -c}, {a, c}, {c, a}, {-c, a}, {-a, c}, {-a, -c}};
            for (int i = 0; i < 8; ++i) flange.lines.push_back({p[i], p[(i + 1) % 8]});
            made(part, FeatureType::Extrude, std::move(flange), {{"depth", plate}}, "Flange");
        } else {
            round(part, -plate, plate, s.disc, "Flange");
        }
        if (s.gearFrom > plate) round(part, -s.gearFrom, s.gearFrom - plate, neck, "Neck");
    } else if (s.gearFrom > 0.0) {
        round(part, -s.gearFrom, s.gearFrom, s.collar > s.shaft ? s.collar : std::max(s.pilot, s.shaft * 1.35), "Bearing");
    }
    if (s.pilotHeight > 0.0) round(part, 0.0, s.pilotHeight, s.pilot, "Centring");
    if (s.socket > 0.0 && s.socketDepth > 0.0) {
        Sketch let = on(0.0);
        let.circles.push_back({{0.0, 0.0}, s.socket / 2.0});
        made(part, FeatureType::Cut, std::move(let), {{"depth", s.socketDepth}}, "Centring");
    }
    if (s.recess > 0.0) {
        Sketch open = on(s.pilotHeight);
        open.circles.push_back({{0.0, 0.0}, std::max(s.shaft * 0.62, std::max(s.pilot, s.socket) * 0.33)});
        made(part, FeatureType::Cut, std::move(open), {{"depth", s.recess + s.pilotHeight}}, "Recess");
    }
    if (s.hollow()) {
        const double end = s.collarLength - s.recess;
        round(part, end - s.boreLength, s.boreLength, s.shaft, "Hollow shaft");
        const double front = std::max(end, s.recess > 0.0 ? 0.0 : s.pilotHeight), all = s.cover > 0.0 ? s.boreLength - end : std::max(s.boreLength - end, back) + 1.0;
        Sketch bore = on(front);
        bore.circles.push_back({{0.0, 0.0}, s.bore / 2.0});
        made(part, FeatureType::Cut, std::move(bore), {{"depth", all + front}}, "Bore");
        if (s.keyWidth > 0.0 && s.keyOver > s.bore) {
            Sketch way = on(front);
            const double w = s.keyWidth / 2.0, top = s.keyOver - s.bore / 2.0;
            const Point2 p[4] = {{-w, 0.0}, {w, 0.0}, {w, top}, {-w, top}};
            for (int i = 0; i < 4; ++i) way.lines.push_back({p[i], p[(i + 1) % 4]});
            made(part, FeatureType::Cut, std::move(way), {{"depth", all + front}}, "Keyway");
        }
    }
    if (feet) {
        // Bolted from below into the housing's floor, or through its feet.
        const double thick = s.footThickness > 0.0 ? s.footThickness : s.height * 0.12, first = s.footFront > 0.0 ? s.footFront : s.footAcross / 2.0;
        const double side = std::max(s.footHole * 1.5, broken);
        if (s.footPlate()) {
            const double half_ = s.footLength / 2.0, middle = s.footAcross / 2.0 - first, deep = s.gearFrom + s.gearDepth / 2.0 + s.footWidth / 2.0;
            Sketch plate = on(-deep);
            const Point2 p[4] = {{middle - half_, -s.height}, {middle + half_, -s.height}, {middle + half_, -s.height + thick}, {middle - half_, -s.height + thick}};
            for (int i = 0; i < 4; ++i) plate.lines.push_back({p[i], p[(i + 1) % 4]});
            made(part, FeatureType::Extrude, std::move(plate), {{"depth", s.footWidth}}, "Foot plate");
        }
        Sketch holes, pockets;
        holes.plane = SketchPlane::Top, holes.offset = -s.height + thick;
        pockets.plane = SketchPlane::Top, pockets.offset = -s.height + thick + s.footHole * 1.6;
        std::vector<double> rows{-first, s.footAcross - first};
        if (s.footMiddle > 0.0) rows.push_back(s.footMiddle - first);
        for (const double x : rows)
            for (const double y : {s.footStart(), s.footStart() + s.footAlong}) {
                holes.circles.push_back({{x, y}, s.footHole / 2.0});
                // Room for the screw's head, open to the side.
                const double to = y < s.footStart() + 1e-6 ? s.gearFrom - 1.0 : back + 1.0, in = y + (y < s.footStart() + 1e-6 ? side : -side);
                const Point2 p[4] = {{x - side, in}, {x + side, in}, {x + side, to}, {x - side, to}};
                for (int i = 0; i < 4; ++i) pockets.lines.push_back({p[i], p[(i + 1) % 4]});
            }
        if (!s.footPlate()) made(part, FeatureType::Cut, std::move(pockets), {{"depth", s.footHole * 1.6}}, "Room for the screws");
        made(part, FeatureType::Cut, std::move(holes), {{"depth", thick}}, "Foot holes");
    }
    if (s.sideFeet()) {
        const double half_ = s.sideWidth / 2.0, front = s.sideAhead + (s.sideLength - s.sideAlong) / 2.0;
        Sketch bars = on(front - s.sideLength);
        for (const double y : {-s.sideLow, s.sideUp - s.sideLow})
            for (const double side : {-1.0, 1.0}) {
                const Point2 p[4] = {{side * half_, y - s.sideTall / 2.0}, {side * (half_ - s.sideThick), y - s.sideTall / 2.0}, {side * (half_ - s.sideThick), y + s.sideTall / 2.0}, {side * half_, y + s.sideTall / 2.0}};
                for (int i = 0; i < 4; ++i) bars.lines.push_back({p[i], p[(i + 1) % 4]});
            }
        made(part, FeatureType::Extrude, std::move(bars), {{"depth", s.sideLength}}, "Side feet");
        for (const double side : {-1.0, 1.0}) {
            Sketch across;
            across.plane = SketchPlane::Right, across.offset = side > 0.0 ? half_ : -half_ + s.sideThick;  // x along -Z
            for (const double z : {-s.sideAhead, s.sideAlong - s.sideAhead})
                for (const double y : {-s.sideLow, s.sideUp - s.sideLow}) across.circles.push_back({{z, y}, s.sideHole / 2.0});
            made(part, FeatureType::Cut, std::move(across), {{"depth", s.sideThick}}, "Side foot holes");
        }
    }
    if (s.armHole > 0.0 && s.armHeight > 0.0 && s.armFrom > 0.0) {
        const double eye = s.armWidth > 0.0 ? s.armWidth / 2.0 : s.armHole / 2.0, free = s.armHole * 1.3, from = s.gearFrom - 1.0, to = s.armFrom + free, over = std::max(s.gearTop, axis + r) + 1.0;
        Sketch beside = on(-from);
        for (const double side : {-1.0, 1.0}) {
            const Point2 p[4] = {{side * eye, s.armHeight - free}, {side * half * 1.05, s.armHeight - free}, {side * half * 1.05, over}, {side * eye, over}};
            for (int i = 0; i < 4; ++i) beside.lines.push_back({p[i], p[(i + 1) % 4]});
        }
        made(part, FeatureType::Cut, std::move(beside), {{"depth", to - from}}, "Beside the eye");
        Sketch hole;
        hole.plane = SketchPlane::Right, hole.offset = eye;  // x along -Z
        hole.circles.push_back({{s.armFrom, s.armHeight}, s.armHole / 2.0});
        made(part, FeatureType::Cut, std::move(hole), {{"depth", 2.0 * eye}}, "Eye");
    }
}

}  // namespace

std::vector<DriveProduct> driveProducts(const DriveCatalogue& catalogue) {
    std::vector<DriveProduct> out;
    for (std::size_t i = 0; i < catalogue.motors.size(); ++i) {
        const CatalogueMotor& m = catalogue.motors[i];
        if (m.forms.empty()) out.push_back({m.name, m.maker, m.mass, m.shape, i + 1, 0});
        for (const auto& [form, shape] : m.forms) out.push_back({m.name + " " + form, m.maker, m.mass, shape, i + 1, 0});
    }
    for (std::size_t i = 0; i < catalogue.gearboxes.size(); ++i) {
        const CatalogueGearbox& g = catalogue.gearboxes[i];
        out.push_back({g.name, g.maker, g.mass, g.shape, 0, i + 1});
    }
    return out;
}

std::optional<DriveProduct> driveProduct(const DriveCatalogue& catalogue, const std::string& name) {
    for (std::size_t i = 0; i < catalogue.motors.size(); ++i) {
        const CatalogueMotor& m = catalogue.motors[i];
        if (name.compare(0, m.name.size(), m.name) != 0) continue;
        if (m.forms.empty() && name.size() == m.name.size()) return DriveProduct{m.name, m.maker, m.mass, m.shape, i + 1, 0};
        for (const auto& [form, shape] : m.forms)
            if (name.size() == m.name.size() + 1 + form.size() && name[m.name.size()] == ' ' && name.compare(m.name.size() + 1, form.size(), form) == 0) return DriveProduct{name, m.maker, m.mass, shape, i + 1, 0};
    }
    for (std::size_t i = 0; i < catalogue.gearboxes.size(); ++i)
        if (const CatalogueGearbox& g = catalogue.gearboxes[i]; g.name == name) return DriveProduct{g.name, g.maker, g.mass, g.shape, 0, i + 1};
    return std::nullopt;
}

std::optional<Document> drivePart(const DriveShape& s, const std::string& name) {
    if (!s.known()) return std::nullopt;
    Document part(DocumentType::Part, name);
    Appearance look;
    // No material: its mass is its maker's word, not that of a full block of its outline.
    look.color = s.iec() ? 0xFF4F6B85 : s.square > 0.0 ? 0xFF43484F : 0xFF8E959C;
    part.setAppearance(look);
    if (s.unit()) {
        unitBody(part, s);
    } else if (s.geared()) {
        gearedBody(part, s);
    } else if (s.iec()) {
        iecBody(part, s);
    } else if (s.square > 0.0) {
        const double plate = s.plate > 0.0 ? s.plate : s.square * 0.1;
        Sketch flange = on(-plate);
        square(flange, s.square, s.corners);
        made(part, FeatureType::Extrude, std::move(flange), {{"depth", plate}}, "Flange");
        // The body behind it leaves the heads of the screws free.
        const double at = s.circle / 2.0 * std::sqrt(0.5), free = std::max(s.hole * 1.15, s.square * 0.04);
        const double a = (s.frame > 0.0 ? std::min(s.frame, s.square) : s.square) / 2.0, c = s.circle > 0.0 ? std::clamp(at - free, a * 0.5, a) : a * 0.8;
        Sketch body = on(-s.body);
        const Point2 p[12] = {{-c, -a}, {c, -a}, {c, -c}, {a, -c}, {a, c}, {c, c}, {c, a}, {-c, a}, {-c, c}, {-a, c}, {-a, -c}, {-c, -c}};
        for (int i = 0; i < 12; ++i) body.lines.push_back({p[i], p[(i + 1) % 12]});
        made(part, FeatureType::Extrude, std::move(body), {{"depth", s.body - plate}}, "Body");
    } else {
        const double housing = s.housingLength > 0.0 ? std::min(s.housingLength, s.body) : s.body;
        round(part, -housing, housing, s.round, "Housing");
        // The motor's side: how it is made depends on the motor, so it is only as long as it is.
        if (s.motorSide()) round(part, -s.body, s.body - housing, s.back(), "Motor side");
    }
    if (!s.unit() && s.pilotHeight > 0.0) round(part, 0.0, s.pilotHeight, s.pilot, "Centring");
    // One wider than the centring is the machined face, behind it.
    if (s.collar > s.shaft && s.collarLength > 0.0 && !(s.unit() && s.pilotHeight > 0.0 && s.collar > s.pilot)) round(part, 0.0, s.collarLength, s.collar, "Collar");
    if (const double behind = std::max(s.recess, s.socketDepth); !s.hollow()) round(part, -behind, s.shaftLength + behind, s.shaft, "Shaft");
    // A key whose length is not said takes most of the shaft.
    const double keyLength = s.keyLength > 0.0 ? s.keyLength : s.shaftLength * 0.8, keyEnd = s.keyLength > 0.0 ? (s.keyEnd > 0.0 ? s.keyEnd : std::max(0.0, s.shaftLength - s.keyLength) / 2.0) : s.shaftLength * 0.1;
    if (!s.hollow() && s.keyWidth > 0.0 && keyLength > s.keyWidth && s.keyHeight > 0.0) {
        // A round ended key, up from the shaft.
        const double over = s.keyOver > 0.0 ? s.keyOver - s.shaft / 2.0 : s.shaft / 2.0 + s.keyHeight * 0.4;
        const double end = s.shaftLength - keyEnd, r = s.keyWidth / 2.0, from = end - keyLength + r, to = end - r;
        Sketch key;
        key.plane = SketchPlane::Top;  // x along X, y along -Z
        key.offset = over - s.keyHeight;
        key.lines.push_back({{-r, -to}, {-r, -from}});
        key.lines.push_back({{r, -from}, {r, -to}});
        key.arcs.push_back({{0.0, -to}, {-r, -to}, {r, -to}});
        key.arcs.push_back({{0.0, -from}, {r, -from}, {-r, -from}});
        made(part, FeatureType::Extrude, std::move(key), {{"depth", s.keyHeight}}, "Key");
    }
    if (s.circle > 0.0 && (s.hole > 0.0 || s.thread > 0.0)) {
        Sketch holes = on(0.0);
        const int count = s.holes();
        for (int i = 0; i < count; ++i) {
            const double angle = s.holeAt(i);
            holes.circles.push_back({{s.circle / 2.0 * std::cos(angle), s.circle / 2.0 * std::sin(angle)}, (s.hole > 0.0 ? s.hole : s.thread) / 2.0});
        }
        const double plate = s.plate > 0.0 ? s.plate : s.iec() ? s.disc * 0.06 : s.square * 0.1;
        if (s.flangeSide > 0.0) {
            // Slots, open outwards.
            Sketch slots = on(0.0);
            for (int i = 0; i < count; ++i) {
                const double c = std::cos(s.holeAt(i)), t = std::sin(s.holeAt(i)), from = s.circle / 2.0, to = s.flangeSide, w = s.hole / 2.0;
                const Point2 p[4] = {{from * c + w * t, from * t - w * c}, {to * c + w * t, to * t - w * c}, {to * c - w * t, to * t + w * c}, {from * c - w * t, from * t + w * c}};
                for (int k = 0; k < 4; ++k) slots.lines.push_back({p[k], p[(k + 1) % 4]});
            }
            made(part, FeatureType::Cut, std::move(slots), {{"depth", plate}}, "Slots");
        }
        made(part, FeatureType::Cut, std::move(holes), {{"depth", s.hole > 0.0 ? plate : std::max(s.threadDepth, s.thread)}}, "Mounting holes");
    }
    if (!s.hollow() && s.shaftThread > 0.0 && s.shaftThread < s.shaft) {
        Sketch centre = on(s.shaftLength);
        centre.circles.push_back({{0.0, 0.0}, s.shaftThread / 2.0});
        made(part, FeatureType::Cut, std::move(centre), {{"depth", s.shaftThreadDepth > 0.0 ? s.shaftThreadDepth : 2.0 * s.shaftThread}}, "Centre thread");
    }
    return part;
}

}  // namespace ctrl3d::core
