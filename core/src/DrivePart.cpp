#include <algorithm>
#include <cmath>
#include <map>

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

}  // namespace

std::optional<Document> drivePart(const DriveShape& s, const std::string& name) {
    if (!s.known()) return std::nullopt;
    Document part(DocumentType::Part, name);
    Appearance look;
    // No material: its mass is its maker's word, not that of a full block of its outline.
    look.color = s.square > 0.0 ? 0xFF43484F : 0xFF8E959C;
    part.setAppearance(look);
    if (s.square > 0.0) {
        const double plate = s.plate > 0.0 ? s.plate : s.square * 0.1;
        Sketch flange = on(-plate);
        square(flange, s.square, s.corners);
        made(part, FeatureType::Extrude, std::move(flange), {{"depth", plate}}, "Flange");
        // The body behind it leaves the heads of the screws free.
        const double at = s.circle / 2.0 * std::sqrt(0.5), free = std::max(s.hole * 1.15, s.square * 0.04);
        const double a = s.square / 2.0, c = s.circle > 0.0 ? std::clamp(at - free, a * 0.5, a) : a * 0.8;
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
    if (s.pilotHeight > 0.0) round(part, 0.0, s.pilotHeight, s.pilot, "Centring");
    if (s.collar > s.shaft && s.collarLength > 0.0) round(part, 0.0, s.collarLength, s.collar, "Collar");
    round(part, 0.0, s.shaftLength, s.shaft, "Shaft");
    if (s.keyWidth > 0.0 && s.keyLength > s.keyWidth && s.keyHeight > 0.0) {
        // A round ended key, up from the shaft.
        const double over = s.keyOver > 0.0 ? s.keyOver - s.shaft / 2.0 : s.shaft / 2.0 + s.keyHeight * 0.4;
        const double end = s.shaftLength - s.keyEnd, r = s.keyWidth / 2.0, from = end - s.keyLength + r, to = end - r;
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
        const double at = s.circle / 2.0 * std::sqrt(0.5);
        Sketch holes = on(0.0);
        for (const double x : {-at, at})
            for (const double y : {-at, at}) holes.circles.push_back({{x, y}, (s.hole > 0.0 ? s.hole : s.thread) / 2.0});
        const double plate = s.plate > 0.0 ? s.plate : s.square * 0.1;
        made(part, FeatureType::Cut, std::move(holes), {{"depth", s.hole > 0.0 ? plate : std::max(s.threadDepth, s.thread)}}, "Mounting holes");
    }
    if (s.shaftThread > 0.0 && s.shaftThread < s.shaft) {
        Sketch centre = on(s.shaftLength);
        centre.circles.push_back({{0.0, 0.0}, s.shaftThread / 2.0});
        made(part, FeatureType::Cut, std::move(centre), {{"depth", s.shaftThreadDepth > 0.0 ? s.shaftThreadDepth : 2.0 * s.shaftThread}}, "Centre thread");
    }
    return part;
}

}  // namespace ctrl3d::core
