#include "ctrl3d/core/CableCarrier.h"

#include <algorithm>
#include <cmath>

#include "WheelDetail.h"

namespace ctrl3d::core::carrier {

using namespace chain::detail;

const std::vector<Size>& sizes() {
    // Common sizes of plastic carriers; the spans are guiding values.
    static const std::vector<Size> all = {
        {"C10", 10, 14.5, 20, 3.5, 900, 0.8, 0.10, 0.10, {10, 15, 20, 30, 40}, {18, 28, 38, 48}},
        {"C15", 15, 20, 26, 4.5, 1200, 1.0, 0.18, 0.18, {15, 20, 30, 40, 50}, {28, 38, 48, 75}},
        {"C18", 18, 24, 33, 5.5, 1500, 1.5, 0.27, 0.27, {18, 25, 37, 50, 75}, {28, 37, 50, 75, 100}},
        {"C25", 25, 35, 45, 7.5, 2000, 2.5, 0.5, 0.45, {25, 38, 57, 77, 100, 125}, {55, 75, 100, 125, 150, 200}},
        {"C32", 32, 44, 56, 8.5, 2500, 4.0, 0.75, 0.55, {50, 75, 100, 125, 150, 175}, {63, 75, 100, 125, 150, 200}},
        {"C45", 45, 62, 67, 10.5, 3000, 6.0, 1.2, 0.75, {50, 75, 100, 125, 150, 200, 250}, {75, 100, 125, 150, 200, 250, 300}},
        {"C56", 56, 80, 91, 13, 3600, 9.0, 1.9, 1.0, {75, 100, 125, 150, 200, 250, 300}, {135, 150, 200, 250, 300, 350}},
        {"C80", 80, 108, 111, 16, 4500, 15.0, 3.0, 1.4, {100, 150, 200, 250, 300, 400}, {150, 200, 250, 300, 350, 400, 500}},
    };
    return all;
}

const Size* findSize(const std::string& name) {
    for (const Size& each : sizes())
        if (each.name == name) return &each;
    return nullptr;
}

Design design(const Need& need) {
    Design out;
    std::vector<Cable> cables = need.cables;
    if (need.stroke <= 0.0) {
        out.problems.push_back("The stroke is more than 0");
        return out;
    }
    double tallest = 0.0, bend = 0.0, side = 0.0;
    int count = 0;
    for (const Cable& c : cables) {
        if (c.diameter <= 0.0 || c.count < 1) continue;
        // A tenth of air round a cable, a millimetre at least, and a divider between two.
        const double room = c.diameter + std::max(1.0, 0.1 * c.diameter);
        tallest = std::max(tallest, room), side += c.count * room, count += c.count;
        bend = std::max(bend, c.bend > 0.0 ? c.bend : 10.0 * c.diameter), out.filling += c.count * c.mass;
    }
    const auto with = [&](const Size& size) {
        Design d;
        d.size = size.name, d.filling = out.filling;
        const double wide = side + std::max(0, count - 1) * std::max(1.5, size.wall * 0.35);
        d.width = need.width, d.radius = need.radius;
        if (d.width <= 0.0) {
            for (const double each : size.widths)
                if (each >= wide && d.width <= 0.0) d.width = each;
            if (d.width <= 0.0) d.width = size.widths.back(), d.problems.push_back("The cables beside each other need " + number(wide, 0) + " mm, " + size.name + " is made up to " + number(size.widths.back()) + " mm");
        } else if (wide > d.width + 0.01) d.problems.push_back("The cables beside each other need " + number(wide, 0) + " mm");
        if (d.radius <= 0.0) {
            for (const double each : size.radii)
                if (each >= bend && d.radius <= 0.0) d.radius = each;
            if (d.radius <= 0.0) d.radius = size.radii.back(), d.problems.push_back("The cables bend to " + number(bend, 0) + " mm at least, " + size.name + " to " + number(size.radii.back()) + " mm at most");
        } else if (bend > d.radius + 0.01) d.problems.push_back("The cables bend to " + number(bend, 0) + " mm at least");
        if (tallest > size.inside + 0.01) d.problems.push_back("The thickest cable needs " + number(tallest, 1) + " mm of height, " + size.name + " has " + number(size.inside) + " mm");
        // Half the stroke, the fixed end's offset, the bend and two links to spare.
        const double least = need.stroke / 2.0 + std::abs(need.offset) + kPi * d.radius + 2.0 * size.pitch;
        d.links = static_cast<int>(std::ceil(least / size.pitch - 1e-9));
        d.length = d.links * size.pitch;
        d.height = 2.0 * d.radius + size.outside, d.clearance = d.height + std::max(10.0, 0.3 * size.outside);
        const double half = need.stroke / 2.0 + need.offset;
        d.out = (d.length - kPi * d.radius + half) / 2.0 + d.radius + size.outside / 2.0 - half;
        d.free = need.stroke / 2.0 + std::abs(need.offset);
        d.allowed = size.span / std::sqrt(1.0 + d.filling / size.heavy);
        d.mass = (size.mass + size.massWide * d.width / 100.0) * d.length / 1000.0;
        if (d.free > d.allowed) d.warnings.push_back("It would stand free over " + number(d.free / 1000.0, 2) + " m, about " + number(d.allowed / 1000.0, 2) + " m are allowed: support it or let it glide in a trough");
        if (need.speed > 10.0 || need.acceleration > 50.0) d.warnings.push_back("So fast ask the carrier's maker");
        if (std::abs(need.offset) > need.stroke / 2.0) d.warnings.push_back("The fixed end lies outside the stroke");
        return d;
    };
    if (!need.size.empty()) {
        if (const Size* size = findSize(need.size)) return with(*size);
        out.problems.push_back("There is no carrier " + need.size);
        return out;
    }
    std::optional<Design> best, sagging;
    for (const Size& size : sizes()) {
        const Design d = with(size);
        if (!d.ok()) {
            if (!best && !sagging) out = d;
            continue;
        }
        if (d.free <= d.allowed) {
            best = d;
            break;
        }
        if (!sagging) sagging = d;
    }
    return best ? *best : sagging ? *sagging : out;
}

Document linkPart(const Size& s, double width) {
    const std::string name = "Carrier link " + s.name + "-" + number(width);
    Document part(DocumentType::Part, name);
    const double r = s.outside / 2.0, layer = s.wall / 2.0, half = width / 2.0, p = s.pitch, middle = p * 0.5, waist = p * 0.2;
    const auto plate = [&](double from, double depth, double x0, double x1, bool begin) {
        // Round about its pivot, square where it goes over into the other layer.
        Sketch sketch = on(from);
        if (begin) {
            sketch.arcs.push_back({{x0, 0.0}, {x0, r}, {x0, -r}});
            sketch.lines.push_back({{x0, -r}, {x1, -r}}), sketch.lines.push_back({{x1, -r}, {x1, r}}), sketch.lines.push_back({{x1, r}, {x0, r}});
        } else {
            sketch.arcs.push_back({{x1, 0.0}, {x1, -r}, {x1, r}});
            sketch.lines.push_back({{x1, r}, {x0, r}}), sketch.lines.push_back({{x0, r}, {x0, -r}}), sketch.lines.push_back({{x0, -r}, {x1, -r}});
        }
        made(part, FeatureType::Extrude, std::move(sketch), {{"depth", depth}}, "Side");
    };
    // Its beginning outside, its end inside the next one's.
    const double ease = 0.04 * layer;
    for (const double way : {1.0, -1.0}) {
        const auto lay = [&](double near, double far, double x0, double x1, bool begin) { plate(way > 0 ? half + near : -half - far, far - near, x0, x1, begin); };
        lay(layer + ease, 2.0 * layer, 0.0, middle + waist / 2.0, true);
        lay(0.0, layer, middle - waist / 2.0, p, false);
    }
    const double bar = (s.outside - s.inside) / 2.0;
    for (const double way : {1.0, -1.0}) {
        Sketch cross = on(-half - layer * 0.5);
        const double y0 = way > 0 ? s.inside / 2.0 : -r, y1 = y0 + bar;
        closed(cross, {{middle - waist, y0}, {middle + waist, y0}, {middle + waist, y1}, {middle - waist, y1}});
        made(part, FeatureType::Extrude, std::move(cross), {{"depth", width + layer}}, "Cross bar");
    }
    finish(part, "nylon", {{"Description", name}});
    return part;
}

Document endPart(const Size& s, double width, bool moving) {
    const std::string name = (moving ? "Moving bracket " : "Fixed bracket ") + s.name + "-" + number(width);
    Document part(DocumentType::Part, name);
    const double r = s.outside / 2.0, layer = s.wall / 2.0, half = width / 2.0, t = std::max(2.0, s.wall * 0.4), long_ = std::max(25.0, s.pitch * 1.2);
    // Its pivot at the origin, the plate for the screws on the side away from the other end.
    const double y0 = -r - t;
    for (const double way : {1.0, -1.0}) {
        const double from = half + (moving ? layer * 1.04 : 0.0), depth = moving ? layer : layer * 0.96;
        Sketch side = on(way > 0 ? from : -from - depth);
        side.arcs.push_back({{0.0, 0.0}, {0.0, -r}, {0.0, r}});
        side.lines.push_back({{0.0, r}, {-long_, r * 0.2}}), side.lines.push_back({{-long_, r * 0.2}, {-long_, y0}}), side.lines.push_back({{-long_, y0}, {0.0, y0}}), side.lines.push_back({{0.0, y0}, {0.0, -r}});
        made(part, FeatureType::Extrude, std::move(side), {{"depth", depth}}, "Side");
    }
    const double wide = width + 2.0 * s.wall;
    Sketch floor = on(-wide / 2.0);
    closed(floor, {{-long_, y0}, {0.0, y0}, {0.0, y0 + t}, {-long_, y0 + t}});
    made(part, FeatureType::Extrude, std::move(floor), {{"depth", wide}}, "Floor");
    const double hole = s.inside < 16 ? 3.4 : s.inside < 26 ? 4.5 : s.inside < 50 ? 6.6 : 9.0;
    Sketch holes;
    holes.plane = SketchPlane::Top, holes.offset = y0 + t + 0.5;
    for (const double z : width >= 4.0 * hole ? std::vector<double>{-width / 4.0, width / 4.0} : std::vector<double>{0.0}) holes.circles.push_back({{-long_ * 0.55, z}, hole / 2.0});
    made(part, FeatureType::Cut, std::move(holes), {{"depth", t + 1.0}}, "Screw holes");
    finish(part, "steel", {{"Description", name}});
    return part;
}

chain::Built build(const Need& need, const Options& o) {
    chain::Built out;
    const Design d = design(need);
    const Size* size = findSize(d.size);
    if (size == nullptr || d.links < 2) {
        out.error = d.problems.empty() ? "There is no carrier" : d.problems.front();
        return out;
    }
    const auto add = [&](const std::string& name, int which, const Transform& place, std::uint32_t color, bool fixed = false) -> Component& {
        Component c;
        c.id = o.base.components + out.components.size() + 1;
        c.name = name, c.placement = place, c.color = color, c.fixed = fixed;
        out.components.push_back(std::move(c)), out.fileOf.push_back(which);
        return out.components.back();
    };
    const auto file = [&](Document part) {
        std::string name = part.name();
        std::replace(name.begin(), name.end(), ' ', '_');
        out.files.push_back({name, std::move(part)});
        return static_cast<int>(out.files.size()) - 1;
    };
    Runner runner;
    runner.kind = Runner::Kind::Carrier;
    runner.name = "Cable carrier " + d.size + "-" + number(d.width) + " R" + number(d.radius);
    runner.pitch = size->pitch, runner.radius = d.radius, runner.length = d.length, runner.under = o.under;
    const double side = o.under ? -1.0 : 1.0, middle = need.stroke / 2.0;
    double value = 0.0, low = 0.0, high = need.stroke;
    Transform frame = o.base.at;
    Component base, moving;
    if (o.joint) {
        // Along the joint's axis, up as said; the moving end where it is wanted now.
        const Joint& j = *o.joint;
        const auto find = [&](ComponentId id) -> const Component* {
            for (const Component& c : o.base.others)
                if (c.id == id) return &c;
            return nullptr;
        };
        const Component *under = find(j.base), *carries = find(j.moving);
        if (j.type != Joint::Type::Prismatic || !under || !carries) {
            out.error = "The carrier needs a joint that slides";
            return out;
        }
        base = *under, moving = *carries;
        const Transform& t = base.placement;
        const std::array<double, 3> x{t.m[0] * j.direction[0] + t.m[1] * j.direction[1] + t.m[2] * j.direction[2], t.m[4] * j.direction[0] + t.m[5] * j.direction[1] + t.m[6] * j.direction[2],
                                      t.m[8] * j.direction[0] + t.m[9] * j.direction[1] + t.m[10] * j.direction[2]};
        const double along = o.up[0] * x[0] + o.up[1] * x[1] + o.up[2] * x[2];
        std::array<double, 3> y{o.up[0] - along * x[0], o.up[1] - along * x[1], o.up[2] - along * x[2]};
        const double far = std::sqrt(y[0] * y[0] + y[1] * y[1] + y[2] * y[2]);
        if (far < 1e-6) {
            out.error = "'Up' lies along the axis: choose a direction across it";
            return out;
        }
        for (double& each : y) each /= far;
        const std::array<double, 3> z{x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]};
        value = j.value, low = j.low, high = j.high;
        const double now = value - (low + high) / 2.0 + need.offset;  // the moving end from the fixed one
        for (std::size_t i = 0; i < 3; ++i) {
            frame.m[4 * i] = x[i], frame.m[4 * i + 1] = y[i], frame.m[4 * i + 2] = z[i];
            frame.m[4 * i + 3] = o.at[i] - now * x[i] - side * 2.0 * d.radius * y[i];
        }
        runner.reach = need.offset - (low + high) / 2.0;
    } else {
        runner.reach = need.offset - middle;
    }
    const double end = runner.reach + value;
    const int fixedFile = file(endPart(*size, d.width, false)), movingFile = file(endPart(*size, d.width, true)), linkFile = file(linkPart(*size, d.width));
    // The brackets point back along the run, their floors away from the bend.
    const auto turned = [](bool over) { return Transform::rotation(1.0, 0.0, 0.0, over ? kPi : 0.0); };
    const Transform fixedAt = frame * turned(o.under), topAt = frame * Transform::translation(end, side * 2.0 * d.radius, 0.0) * turned(!o.under);
    const Component fixed = add("Fixed bracket", fixedFile, fixedAt, 0xFFB9C3CC, !o.joint);
    const Component moved = add("Moving bracket", movingFile, topAt, 0xFFB9C3CC);
    for (int i = 0; i < d.links; ++i) {
        const double at = i * size->pitch;
        const Component& link = add("Carrier link " + std::to_string(i + 1), linkFile, frame * runnerPlace(runner, at, value), i % 2 ? 0xFF34373B : 0xFF2A2C2F);
        runner.marks.push_back({link.id, at});
    }
    const std::array<double, 3> run{frame.m[0], frame.m[4], frame.m[8]}, point{topAt.m[3], topAt.m[7], topAt.m[11]};
    if (o.joint) {
        runner.frame = base.placement.inverse() * frame;
        Joint j = *o.joint;
        j.runners.push_back(runner);
        out.changed.push_back(j);
        // The brackets are screwed on: joints that do not move.
        JointId next = o.base.joints;
        for (const auto& [on_, held, name] : {std::tuple{base, fixed, "Fixed bracket"}, std::tuple{moving, moved, "Moving bracket"}}) {
            Joint still = makeJoint(Joint::Type::Prismatic, on_, held, {held.placement.m[3], held.placement.m[7], held.placement.m[11]}, run);
            still.id = ++next, still.name = std::string(name) + " " + std::to_string(next), still.low = still.high = 0.0;
            out.joints.push_back(std::move(still));
        }
        return out;
    }
    runner.frame = fixed.placement.inverse() * frame;
    Joint j = makeJoint(Joint::Type::Prismatic, fixed, moved, point, run);
    j.id = o.base.joints + 1, j.name = "Stroke", j.low = low, j.high = high;
    j.runners.push_back(runner);
    out.joints.push_back(j);
    Pose first, last;
    first.name = "Start", first.seconds = 0.0, first.values = {{j.id, 0.0}};
    last.name = "End of the stroke", last.seconds = std::max(1.0, need.stroke / 1000.0 / std::max(0.05, need.speed)), last.values = {{j.id, need.stroke}};
    out.poses = {first, last};
    return out;
}

}  // namespace ctrl3d::core::carrier
