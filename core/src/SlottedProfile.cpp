#include "ctrl3d/core/SlottedProfile.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iterator>

#include "ctrl3d/core/Toolbox.h"

namespace ctrl3d::core {

namespace {

constexpr double kPi = 3.14159265358979323846;

std::string number(double value) {
    char text[32];
    std::snprintf(text, sizeof text, "%.6g", std::round(value * 100.0) / 100.0);
    return text;
}

Loop hole(std::vector<Point2> points) {
    Loop out;
    double twice = 0.0;
    for (std::size_t i = 0; i < points.size(); ++i) {
        const Point2 &a = points[i], &b = points[(i + 1) % points.size()];
        twice += a.x * b.y - a.y * b.x;
    }
    if (twice > 0.0) std::reverse(points.begin(), points.end());
    out.points = std::move(points);
    return out;
}

// What the numbers are kept under, and where they are.
const std::pair<const char*, double SlottedProfile::*> kNumbers[] = {
    {"width", &SlottedProfile::width},   {"height", &SlottedProfile::height}, {"module", &SlottedProfile::module},   {"slot", &SlottedProfile::slot},
    {"mouth", &SlottedProfile::mouth},   {"lip", &SlottedProfile::lip},       {"inner", &SlottedProfile::inner},     {"shoulder", &SlottedProfile::shoulder},
    {"slotDepth", &SlottedProfile::depth}, {"core", &SlottedProfile::core},   {"corner", &SlottedProfile::corner},   {"wall", &SlottedProfile::wall},
    {"chamber", &SlottedProfile::chamber}, {"room", &SlottedProfile::room},   {"roomWidth", &SlottedProfile::roomWidth}, {"centre", &SlottedProfile::centre},
    {"area", &SlottedProfile::area},     {"ix", &SlottedProfile::ix},         {"iy", &SlottedProfile::iy},           {"it", &SlottedProfile::it},
    {"massPerMetre", &SlottedProfile::mass}};
std::string SlottedProfile::* const kWords[] = {&SlottedProfile::maker, &SlottedProfile::name, &SlottedProfile::number, &SlottedProfile::line, &SlottedProfile::screw, &SlottedProfile::material};

}  // namespace

std::string fullName(const SlottedProfile& p) { return p.maker.empty() ? p.name : p.name.empty() ? p.maker : p.maker + " " + p.name; }

std::optional<Profile> slottedSection(const SlottedProfile& p, std::string* error) {
    const auto refuse = [&](const char* why) -> std::optional<Profile> {
        if (error != nullptr) *error = why;
        return std::nullopt;
    };
    const double m = p.module, W = p.width, H = p.height;
    if (!(m > 1.0) || !(W >= m - 1e-6) || !(H >= m - 1e-6) || W > 1000.0 || H > 1000.0) return refuse("the profile is smaller than the module of its slots");
    const int nx = static_cast<int>(std::lround(W / m)), ny = static_cast<int>(std::lround(H / m));
    if (std::abs(nx * m - W) > 0.01 || std::abs(ny * m - H) > 0.01) return refuse("the sides of the profile are no whole number of modules");
    if (!(p.slot > 0.0) || !(p.lip > 0.0) || !(p.inner > p.slot) || p.inner >= m || !(p.shoulder > 0.0) || p.lip + p.shoulder > p.depth || p.depth >= m / 2.0 - p.core / 2.0 || p.corner * 2.0 > m - p.slot)
        return refuse("the slots do not fit into the profile");
    const double s = p.slot / 2.0, w = p.inner / 2.0, knee = p.lip + p.shoulder, b = std::max(p.slot * 0.3, w - (p.depth - knee));
    // A slot from the face inwards, left to right; without the way in it is a closed room.
    std::vector<Point2> open, shut = {{-w, p.lip}, {-w, knee}, {-b, p.depth}, {b, p.depth}, {w, knee}, {w, p.lip}};
    if (p.mouth > p.slot) open.push_back({-p.mouth / 2.0, 0.0}), open.push_back({-s, std::min(p.lip, p.mouth / 2.0 - s)});
    else open.push_back({-s, 0.0});
    open.push_back({-s, p.lip});
    open.insert(open.end(), shut.begin(), shut.end());
    open.push_back({s, p.lip});
    if (p.mouth > p.slot) open.push_back({s, std::min(p.lip, p.mouth / 2.0 - s)}), open.push_back({p.mouth / 2.0, 0.0});
    else open.push_back({s, 0.0});

    Profile out;
    Loop& edge = out.outer;
    const auto corner = [&](double x, double y) {
        // Counter-clockwise round the corner.
        const double r = std::max(p.corner, 0.05), cx = x > 0 ? x - r : x + r, cy = y > 0 ? y - r : y + r;
        const Point2 beside{x, cy}, over{cx, y};
        const bool first = x * y > 0.0;      // right bottom and left top begin on the level side
        LoopEdge arc;
        arc.isArc = true, arc.center = {cx, cy}, arc.counterClockwise = true;
        edge.points.push_back(first ? beside : over);
        edge.edges.push_back(arc);
        edge.points.push_back(first ? over : beside);
        edge.edges.push_back({});
    };
    // The sides in their order, each run along with the metal on the left.
    struct Side {
        unsigned bit;
        int count;
        Point2 from, along, in;
    };
    const Side sides[] = {{SlottedProfile::Bottom, nx, {-W / 2, -H / 2}, {1, 0}, {0, 1}}, {SlottedProfile::Right, ny, {W / 2, -H / 2}, {0, 1}, {-1, 0}},
                          {SlottedProfile::Top, nx, {W / 2, H / 2}, {-1, 0}, {0, -1}}, {SlottedProfile::Left, ny, {-W / 2, H / 2}, {0, -1}, {1, 0}}};
    for (const Side& side : sides) {
        corner(side.from.x, side.from.y);
        for (int i = 0; i < side.count; ++i) {
            const double at = m * (i + 0.5);
            const auto placed = [&](const std::vector<Point2>& shape) {
                std::vector<Point2> points;
                for (const Point2& q : shape) points.push_back({side.from.x + side.along.x * (at + q.x) + side.in.x * q.y, side.from.y + side.along.y * (at + q.x) + side.in.y * q.y});
                return points;
            };
            if ((p.closed & side.bit) != 0) out.holes.push_back(hole(placed(shut)));
            else
                for (const Point2& q : placed(open)) edge.points.push_back(q), edge.edges.push_back({});
        }
    }
    const auto cx = [&](int i) { return -W / 2.0 + m * (i + 0.5); };
    const auto cy = [&](int j) { return -H / 2.0 + m * (j + 0.5); };
    for (int i = 0; i < nx; ++i)
        for (int j = 0; j < ny; ++j) {
            if (p.core <= 0.0) continue;
            Loop round;
            round.isCircle = true, round.center = {cx(i), cy(j)}, round.radius = p.core / 2.0;
            out.holes.push_back(round);
        }
    // Between two modules: a room from core to core.
    const double g = p.room > 0.0 ? p.room : p.depth, rw = (p.roomWidth > 0.0 ? p.roomWidth : p.inner) / 2.0;
    if (g >= m / 2.0 - p.core / 2.0 || rw >= m / 2.0) return refuse("the rooms inside do not fit into the profile");
    const double k = std::min(g, knee), narrow = p.room > 0.0 ? std::max(p.core / 2.0 + 1.0, rw - (g - k)) : b;
    const auto between = [&](double x, double y, bool level) {
        std::vector<Point2> points;
        for (const Point2& q : {Point2{-rw, k}, Point2{-narrow, g}, Point2{narrow, g}, Point2{rw, k}, Point2{rw, -k}, Point2{narrow, -g}, Point2{-narrow, -g}, Point2{-rw, -k}})
            points.push_back(level ? Point2{x + q.y, y + q.x} : Point2{x + q.x, y + q.y});
        out.holes.push_back(hole(std::move(points)));
    };
    for (int i = 1; i < nx; ++i)
        for (int j = 0; j < ny; ++j) between(-W / 2.0 + m * i, cy(j), true);
    for (int j = 1; j < ny; ++j)
        for (int i = 0; i < nx; ++i) between(cx(i), -H / 2.0 + m * j, false);
    // In the corners of the modules: at the outside under a wall, inside one room for all that meet.
    const double t = p.wall, c = p.chamber, whole = p.centre;
    for (int i = 0; i <= nx; ++i)
        for (int j = 0; j <= ny; ++j) {
            const double x = -W / 2.0 + m * i, y = -H / 2.0 + m * j;
            const bool inX = i > 0 && i < nx, inY = j > 0 && j < ny;
            const double x0 = i == 0 ? x + t : i == nx ? x - t - c : inY ? x - whole : x - c, x1 = i == 0 ? x + t + c : i == nx ? x - t : inY ? x + whole : x + c;
            const double y0 = j == 0 ? y + t : j == ny ? y - t - c : inX ? y - whole : y - c, y1 = j == 0 ? y + t + c : j == ny ? y - t : inX ? y + whole : y + c;
            if (std::min(x1 - x0, y1 - y0) > 0.5) out.holes.push_back(hole({{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}}));
        }
    return out;
}

SlottedValues valuesOf(const SlottedProfile& p) {
    SlottedValues out{p.area, p.ix, p.iy, p.it, p.mass};
    if (out.area > 0.0 && out.ix > 0.0 && out.iy > 0.0 && out.mass > 0.0) return out;
    if (const auto section = slottedSection(p)) {
        const SectionValues drawn = sectionValues(*section);
        if (out.area <= 0.0) out.area = out.mass > 0.0 ? out.mass / 2.7e-3 : drawn.area;
        if (out.ix <= 0.0) out.ix = drawn.Iy;
        if (out.iy <= 0.0) out.iy = drawn.Iz;
    }
    if (out.mass <= 0.0) out.mass = out.area * 2.7e-3;
    return out;
}

const SlottedProfile* findSlotted(const std::vector<SlottedProfile>& all, const std::string& name) {
    for (const SlottedProfile& each : all)
        if (fullName(each) == name) return &each;
    for (const SlottedProfile& each : all)
        if (each.name == name || (!each.number.empty() && each.number == name)) return &each;
    return nullptr;
}

std::map<std::string, double> slottedParams(const SlottedProfile& p) {
    std::map<std::string, double> out;
    for (const auto& [name, member] : kNumbers)
        if (p.*member != 0.0) out[name] = p.*member;
    if (p.closed != 0) out["closed"] = p.closed;
    return out;
}
std::string slottedWords(const SlottedProfile& p) {
    std::string out;
    for (const auto member : kWords) out += (out.empty() && member == kWords[0] ? "" : "|") + p.*member;
    return out;
}
SlottedProfile slottedOf(const std::map<std::string, double>& params, const std::string& words) {
    SlottedProfile p;
    for (const auto& [name, member] : kNumbers) {
        const auto found = params.find(name);
        p.*member = found == params.end() ? 0.0 : found->second;
    }
    if (const auto found = params.find("closed"); found != params.end()) p.closed = static_cast<unsigned>(std::clamp(std::lround(found->second), 0L, 15L));
    std::size_t from = 0;
    for (const auto member : kWords) {
        const std::size_t to = from <= words.size() ? words.find('|', from) : std::string::npos;
        p.*member = from <= words.size() ? words.substr(from, to == std::string::npos ? std::string::npos : to - from) : std::string();
        from = to == std::string::npos ? words.size() + 1 : to + 1;
    }
    return p;
}

namespace {

FeatureId sketched(Document& part, Sketch sketch) {
    Feature feature;
    feature.type = FeatureType::Sketch;
    feature.sketch = std::move(sketch);
    return part.addFeature(std::move(feature));
}
void made(Document& part, FeatureType type, Sketch sketch, std::map<std::string, double> params, const char* name) {
    Feature feature;
    feature.type = type;
    feature.sketches = {sketched(part, std::move(sketch))};
    feature.params = std::move(params);
    feature.name = name;
    part.addFeature(std::move(feature));
}
void addLoop(Sketch& sketch, const Loop& loop) {
    if (loop.isCircle) {
        sketch.circles.push_back({loop.center, loop.radius});
        return;
    }
    for (std::size_t i = 0; i < loop.points.size(); ++i) {
        const Point2 &a = loop.points[i], &b = loop.points[(i + 1) % loop.points.size()];
        if (i < loop.edges.size() && loop.edges[i].isArc) {
            if (loop.edges[i].counterClockwise) sketch.arcs.push_back({loop.edges[i].center, a, b});
            else sketch.arcs.push_back({loop.edges[i].center, b, a});
        } else sketch.lines.push_back({a, b});
    }
}
void polygon(Sketch& sketch, const std::vector<Point2>& points) {
    Loop loop;
    loop.points = points;
    addLoop(sketch, loop);
}
Sketch front(double z) {
    Sketch out;
    out.plane = SketchPlane::Front;
    out.offset = z;
    return out;
}
Document looking(const std::string& name, const char* material) {
    Document part(DocumentType::Part, name);
    Appearance look;
    look.material = material;
    if (const Material* found = findMaterial(material)) look.color = found->color;
    part.setAppearance(look);
    return part;
}
double nominal(const std::string& screw) { return screw.size() > 1 ? std::atof(screw.c_str() + 1) : 8.0; }

}  // namespace

std::optional<Document> slottedPart(const SlottedProfile& p, double length) {
    const auto section = slottedSection(p);
    if (!section || !(length > 0.0)) return std::nullopt;
    Document part = looking(fullName(p) + " - " + number(length), "aluminium");
    Sketch sketch = front(0.0);
    addLoop(sketch, section->outer);
    for (const Loop& each : section->holes) addLoop(sketch, each);
    made(part, FeatureType::Extrude, std::move(sketch), {{"depth", length}}, "Profile");
    std::map<std::string, std::string> words = {{"Description", fullName(p)}, {"Length", number(length) + " mm"}, {"Mass", number(valuesOf(p).mass * length / 1000.0) + " kg"}};
    if (!p.maker.empty()) words["Supplier"] = p.maker;
    if (!p.number.empty()) words["Part number"] = p.number;
    part.setProperties(std::move(words));
    return part;
}

namespace {

// The transform whose own axes point along x and y, its origin at 'at'.
Transform placed(const std::array<double, 3>& x, const std::array<double, 3>& y, const std::array<double, 3>& at) {
    Transform t;
    const std::array<double, 3> z = {x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]};
    for (std::size_t i = 0; i < 3; ++i) t.m[4 * i] = x[i], t.m[4 * i + 1] = y[i], t.m[4 * i + 2] = z[i], t.m[4 * i + 3] = at[i];
    return t;
}

// The small parts of a frame, made to the profile's slots.
struct SlotJoint {
    double leg = 0.0, plate = 0.0, wide = 0.0, at = 0.0;     // the bracket: its legs, their thickness, its width, the screw from its corner
    double screw = 8.0, length = 16.0, nut = 4.0, nutLength = 18.0;
};
std::optional<SlotJoint> jointOf(const SlottedProfile& p) {
    SlotJoint j;
    j.leg = p.module, j.plate = std::max(3.0, p.module * 0.1), j.wide = p.module * 0.9, j.at = p.module * 0.56;
    j.screw = nominal(p.screw);
    j.nut = std::clamp(p.depth - p.lip - 1.0, 2.0, j.screw);
    j.nutLength = std::max(p.inner * 0.9, j.screw * 2.0);
    // The longest one that does not reach the bottom of the slot.
    j.length = 0.0;
    for (const double each : toolboxLengths(ToolboxKind::ButtonHeadScrew, p.screw))
        if (each <= j.plate + p.depth - 0.5 && each > j.length) j.length = each;
    if (j.length < j.plate + p.lip + j.nut * 0.5) return std::nullopt;
    return j;
}
Document bracketPart(const SlotJoint& j, const std::string& name) {
    Document part = looking(name, "aluminium");
    const double L = j.leg, t = j.plate, w = j.wide, rib = std::max(2.0, w * 0.09);
    Sketch angle = front(-w / 2.0);
    polygon(angle, {{0, 0}, {L, 0}, {L, t}, {t, t}, {t, L}, {0, L}});
    made(part, FeatureType::Extrude, std::move(angle), {{"depth", w}}, "Legs");
    for (const double z : {-w / 2.0, w / 2.0 - rib}) {
        Sketch side = front(z);
        polygon(side, {{t, t}, {L - 1.0, t}, {t, L - 1.0}});
        made(part, FeatureType::Extrude, std::move(side), {{"depth", rib}}, "Rib");
    }
    const double r = j.screw / 2.0 + (j.screw < 7.0 ? 0.25 : 0.5);
    Sketch down;
    down.plane = SketchPlane::Top, down.offset = t;                    // x along X, y along -Z
    down.circles.push_back({{j.at, 0.0}, r});
    made(part, FeatureType::Cut, std::move(down), {{"depth", t}}, "Screw hole");
    Sketch across;
    across.plane = SketchPlane::Right, across.offset = t;              // x along -Z, y along Y
    across.circles.push_back({{0.0, j.at}, r});
    made(part, FeatureType::Cut, std::move(across), {{"depth", t}}, "Screw hole");
    return part;
}
// Its slot runs along X, its face is y = 0: the nut lies under the lips.
Document nutPart(const SlottedProfile& p, const SlotJoint& j, const std::string& name) {
    Document part = looking(name, "steel");
    const double w = p.inner / 2.0 - 0.4, top = -p.lip, knee = -std::min(p.lip + p.shoulder - 0.3, p.lip + j.nut), low = -(p.lip + j.nut), narrow = std::max(j.screw * 0.6, w - (knee - low));
    Sketch across;
    across.plane = SketchPlane::Right, across.offset = -j.nutLength / 2.0;
    std::vector<Point2> points = {{-w, top}, {-w, knee}};
    if (knee - low > 0.05) points.push_back({-narrow, low}), points.push_back({narrow, low});
    points.push_back({w, knee}), points.push_back({w, top});
    std::reverse(points.begin(), points.end());
    polygon(across, points);
    made(part, FeatureType::Extrude, std::move(across), {{"depth", j.nutLength}}, "Nut");
    Sketch down;
    down.plane = SketchPlane::Top, down.offset = top;
    down.circles.push_back({{0.0, 0.0}, j.screw / 2.0});
    made(part, FeatureType::Cut, std::move(down), {{"depth", j.nut + 1.0}}, "Thread");
    return part;
}
Document capPart(const SlottedProfile& p, double thickness, const std::string& name) {
    Document part = looking(name, "abs");
    Sketch plate = front(0.0);
    SlottedProfile outline = p;
    Loop loop;
    const double x = p.width / 2.0, y = p.height / 2.0, r = std::max(p.corner, 0.05);
    const auto arc = [&](Point2 c, Point2 a, Point2 b) {
        LoopEdge e;
        e.isArc = true, e.center = c, e.counterClockwise = true;
        loop.points.push_back(a), loop.edges.push_back(e), loop.points.push_back(b), loop.edges.push_back({});
    };
    arc({-x + r, -y + r}, {-x, -y + r}, {-x + r, -y});
    arc({x - r, -y + r}, {x - r, -y}, {x, -y + r});
    arc({x - r, y - r}, {x, y - r}, {x - r, y});
    arc({-x + r, y - r}, {-x + r, y}, {-x, y - r});
    addLoop(plate, loop);
    made(part, FeatureType::Extrude, std::move(plate), {{"depth", thickness}}, "Cap");
    return part;
}
// Along Y: it stands on y = 0, its thread goes up into the core of the post.
Document footPart(const SlottedProfile& p, double height, const std::string& name) {
    Document part = looking(name, "steel");
    const double thread = p.core > 0.0 ? p.core : p.module * 0.2, wide = p.module * 1.1;
    const auto round = [&](double from, double depth, double diameter, const char* what) {
        Sketch sketch;
        sketch.plane = SketchPlane::Top, sketch.offset = from;
        sketch.circles.push_back({{0.0, 0.0}, diameter / 2.0});
        made(part, FeatureType::Extrude, std::move(sketch), {{"depth", depth}}, what);
    };
    round(0.0, height * 0.22, wide, "Pad");
    round(height * 0.22, height * 0.2, wide * 0.45, "Neck");
    round(height * 0.42, height * 0.58 + thread * 2.5, thread, "Thread");
    return part;
}

}  // namespace

ProfileFramePlan planProfileFrame(const ProfileFrameSpec& spec) {
    ProfileFramePlan plan;
    const SlottedProfile &beam = spec.beam, &post = spec.post ? *spec.post : spec.beam;
    const auto problem = [&](const std::string& what) { plan.problems.push_back(what); };
    std::string error;
    for (const SlottedProfile* each : {&beam, &post})
        if (!slottedSection(*each, &error)) return problem(error), plan;
    if (beam.closed != 0 || post.closed != 0) return problem("brackets need profiles with open slots on every side"), plan;
    if (std::abs(beam.module - post.module) > 0.01 || std::abs(beam.slot - post.slot) > 0.3 || beam.screw != post.screw) return problem("the beams and the posts are of different lines: their slots do not go together"), plan;
    const auto joint = jointOf(beam), other = jointOf(post);
    if (!joint || !other) return problem("there is no screw for the slots of this profile"), plan;
    const SlotJoint j = joint->length <= other->length ? *joint : *other;
    const bool upright = !spec.flat, turned = upright ? beam.width > beam.height : beam.width < beam.height;
    const double m = beam.module, bw = turned ? beam.height : beam.width, bh = turned ? beam.width : beam.height, pw = post.width, pd = post.height;
    const double W = spec.width, D = spec.depth, H = spec.height, foot = spec.feet ? m : 0.0, cap = spec.caps ? std::max(2.0, std::round(m * 0.08)) : 0.0;
    if (W < 2.0 * pw + 2.5 * m || D < 2.0 * pd + 2.5 * m || H < foot + cap + 2.0 * bh + 2.5 * m) return problem("the frame is too small for its profiles"), plan;
    if (bw > pw + 0.01 || bw > pd + 0.01) return problem("the beams are wider than the posts: take wider posts or stand the beams on edge"), plan;
    const double top = H - cap;

    // The heights of the beams' tops, from below.
    std::vector<double> levels;
    const double lowest = spec.lowest < 0.0 ? std::ceil((foot + j.leg + bh) / 10.0) * 10.0 : spec.lowest;
    if (lowest > 0.0) {
        if (lowest - bh < foot) return problem("the lowest beams would lie under the posts"), plan;
        levels.push_back(lowest);
    }
    for (const double each : spec.levels) levels.push_back(each);
    levels.push_back(top);
    std::sort(levels.begin(), levels.end());
    if (levels.front() - bh < foot - 1e-6 || levels.back() > top + 1e-6) return problem("a level lies outside the frame"), plan;
    for (std::size_t i = 1; i < levels.size(); ++i)
        if (levels[i] - levels[i - 1] < bh + 2.0 * j.leg) return problem("two levels are too near for their brackets"), plan;
    const double spanX = W - 2.0 * pw, spanZ = D - 2.0 * pd;
    if (spec.across < 0 || spec.across > 50 || (spec.across > 0 && spanX / (spec.across + 1) < bw + 2.0 * j.leg)) return problem("the bars from front to back are too near for their brackets"), plan;

    const auto part = [&](const std::string& name, double mass, const auto& make) {
        for (std::size_t i = 0; i < plan.parts.size(); ++i)
            if (plan.parts[i].name == name) return i;
        plan.parts.push_back({name, make(), 0, mass});
        return plan.parts.size() - 1;
    };
    const auto put = [&](std::size_t which, const Transform& at, const std::string& name) {
        ++plan.parts[which].count;
        plan.mass += plan.parts[which].mass;
        plan.places.push_back({which, at, name});
    };
    const auto bar = [&](const SlottedProfile& of, double length, const Transform& at, const std::string& name) {
        put(part(fullName(of) + " - " + number(length), valuesOf(of).mass * length / 1000.0, [&] { return *slottedPart(of, length); }), at, name);
        for (ProfileFramePlan::Bar& each : plan.bars)
            if (each.profile == fullName(of) && std::abs(each.length - length) < 0.01) return void(++each.count);
        plan.bars.push_back({fullName(of), std::round(length * 100.0) / 100.0, 1});
    };
    const std::string size = number(m), tag = fullName(beam);
    const double bracketMass = (2.0 * j.leg * j.plate * j.wide + 0.09 * j.wide * j.leg * j.leg) * 2.7e-6;
    const std::size_t bracket = part("Bracket " + size + " - " + post.screw, bracketMass, [&] { return bracketPart(j, "Bracket " + size + " - " + post.screw); });
    const std::string nutName = "T-nut " + beam.screw + " - slot " + number(beam.slot) + " " + tag;
    const std::size_t nut = part(nutName, (beam.inner - 2.0) * j.nut * j.nutLength * 0.8 * 7.85e-6, [&] { return nutPart(beam, j, nutName); });
    const std::string postNutName = "T-nut " + post.screw + " - slot " + number(post.slot) + " " + fullName(post);
    const std::size_t postNut = fullName(post) == tag ? nut : part(postNutName, (post.inner - 2.0) * j.nut * j.nutLength * 0.8 * 7.85e-6, [&] { return nutPart(post, j, postNutName); });
    const auto screwPart = toolboxPart(Standard::Iso, ToolboxKind::ButtonHeadScrew, beam.screw, j.length);
    if (!screwPart) return problem("there is no screw for the slots of this profile"), plan;
    const std::string screwName = toolboxDesignation(Standard::Iso, ToolboxKind::ButtonHeadScrew, beam.screw, j.length);
    const std::size_t screw = part(screwName, kPi / 4.0 * j.screw * j.screw * (j.length + 0.9 * j.screw) * 7.85e-6, [&] { return *screwPart; });

    // A bracket in the corner 'at' with its legs along the beam and along what it stands on.
    using V = std::array<double, 3>;
    int joints = 0;
    const auto join = [&](const V& at, const V& along, const V& up, bool onPost) {
        const std::string n = std::to_string(++joints);
        const Transform base = placed(along, up, at);
        // The same seen from its other leg.
        const Transform turned = base * placed({0, 1, 0}, {1, 0, 0}, {0, 0, 0});
        put(bracket, base, "Bracket " + n);
        put(screw, base * Transform::translation(j.at, j.plate, 0.0), "Screw " + n + ".1");
        put(nut, base * Transform::translation(j.at, 0.0, 0.0), "T-nut " + n + ".1");
        put(screw, turned * Transform::translation(j.at, j.plate, 0.0), "Screw " + n + ".2");
        put(onPost ? postNut : nut, turned * Transform::translation(j.at, 0.0, 0.0), "T-nut " + n + ".2");
    };

    int count = 0;
    for (const double sx : {-1.0, 1.0})
        for (const double sz : {-1.0, 1.0}) {
            const std::string n = std::to_string(++count);
            const V at = {sx * (W - pw) / 2.0, foot, sz * (D - pd) / 2.0};
            bar(post, top - foot, placed({1, 0, 0}, {0, 0, -1}, at), "Post " + n);
            if (spec.caps) put(part("End cap " + fullName(post), pw * pd * cap * 1.05e-6, [&] { return capPart(post, cap, "End cap " + fullName(post)); }), placed({1, 0, 0}, {0, 0, -1}, {at[0], top, at[2]}), "Cap " + n);
            if (spec.feet) put(part("Levelling foot " + size, 0.25 * kPi * 1.21 * m * m * foot * 0.25 * 7.85e-6, [&] { return footPart(post, foot, "Levelling foot " + size); }),
                               Transform::translation(sx * (W / 2.0 - m / 2.0), 0.0, sz * (D / 2.0 - m / 2.0)), "Foot " + n);
        }
    const int lanes = std::max(1, static_cast<int>(std::lround(std::min(bw, pd) / m))), lanesZ = std::max(1, static_cast<int>(std::lround(std::min(bw, pw) / m)));
    int beams = 0;
    const auto alongX = [&](const V& at) { return turned ? placed({0, 1, 0}, {0, 0, 1}, at) : placed({0, 0, -1}, {0, 1, 0}, at); };
    const auto alongZ = [&](const V& at) { return turned ? placed({0, 1, 0}, {-1, 0, 0}, at) : placed({1, 0, 0}, {0, 1, 0}, at); };
    for (std::size_t l = 0; l < levels.size(); ++l) {
        const double y = levels[l] - bh / 2.0, under = levels[l] - bh, over = levels[l];
        const bool above = over + j.leg <= top + 1e-6, below = under - j.leg >= foot - 1e-6;
        const auto ends = [&](const V& corner, const V& along) {
            if (above) join({corner[0], over, corner[2]}, along, {0, 1, 0}, true);
            if (below) join({corner[0], under, corner[2]}, along, {0, -1, 0}, true);
        };
        for (const double s : {-1.0, 1.0}) {
            bar(beam, spanX, alongX({-spanX / 2.0, y, s * (D - bw) / 2.0}), "Beam " + std::to_string(++beams));
            bar(beam, spanZ, alongZ({s * (W - bw) / 2.0, y, -spanZ / 2.0}), "Beam " + std::to_string(++beams));
            for (const double e : {-1.0, 1.0}) {
                for (int i = 0; i < lanes; ++i) ends({e * spanX / 2.0, 0.0, s * (D / 2.0 - m * (i + 0.5))}, {-e, 0, 0});
                for (int i = 0; i < lanesZ; ++i) ends({s * (W / 2.0 - m * (i + 0.5)), 0.0, e * spanZ / 2.0}, {0, 0, -e});
            }
        }
        if (l == 0 && lowest > 0.0) continue;
        const double inside = D - 2.0 * bw;
        for (int i = 1; i <= spec.across; ++i) {
            const double x = -spanX / 2.0 + spanX * i / (spec.across + 1);
            bar(beam, inside, alongZ({x, y, -inside / 2.0}), "Cross bar " + std::to_string(++beams));
            for (const double e : {-1.0, 1.0})
                for (const double s : {-1.0, 1.0}) join({x + s * bw / 2.0, levels[l] - m / 2.0, e * inside / 2.0}, {0, 0, -e}, {s, 0, 0}, false);
        }
    }

    std::sort(plan.bars.begin(), plan.bars.end(), [](const auto& a, const auto& b) { return a.profile != b.profile ? a.profile < b.profile : a.length > b.length; });
    for (const auto& each : plan.bars) {
        if (plan.cutting.empty() || plan.cutting.back().first != each.profile) plan.cutting.push_back({each.profile, {}});
    }
    for (auto& [profile, stock] : plan.cutting) {
        std::vector<BarNeed> needs;
        for (const auto& each : plan.bars)
            if (each.profile == profile) needs.push_back({number(each.length), each.length, each.count});
        stock = cutBars(needs, std::max(spec.stock, 100.0), 4.0);
    }

    // The sag: the load of a level lies on its two longer beams, or on the bars across and by them on the beams.
    const SlottedValues v = valuesOf(beam);
    const double E = 70000.0, inertia = turned ? v.iy : v.ix;
    const auto bend = [&](double span, double load) {
        const double all = load + v.mass * span / 1000.0 * 9.81, sag = 5.0 * all * span * span * span / (384.0 * E * inertia), stress = all * span / 8.0 / (inertia / (bh / 2.0));
        if (sag > plan.sag) plan.sag = sag, plan.stress = stress, plan.span = span;
    };
    if (spec.across > 0) bend(spanX, spec.load / 2.0), bend(D - 2.0 * bw, spec.load / (spec.across + 1));
    else bend(std::max(spanX, spanZ), spec.load / 2.0);
    if (plan.sag > plan.span / 300.0) plan.warnings.push_back("a beam sags more than 1/300 of its length: take a higher profile");
    return plan;
}

}  // namespace ctrl3d::core
