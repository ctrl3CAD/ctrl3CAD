#include "ctrl3d/core/ChainDrive.h"

#include "WheelDetail.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <mutex>

namespace ctrl3d::core::chain {

using namespace detail;

namespace detail {

std::string number(double v) {
    char text[32];
    std::snprintf(text, sizeof text, "%.6g", v);
    return text;
}
std::string number(double v, int digits) {
    char text[40];
    std::snprintf(text, sizeof text, "%.*f", digits, v);
    return text;
}

Sketch on(double z) {
    Sketch out;
    out.plane = SketchPlane::Front;
    out.offset = z;
    return out;
}

FeatureId made(Document& part, FeatureType type, Sketch sketch, std::map<std::string, double> params, const char* name) {
    Feature drawn;
    drawn.type = FeatureType::Sketch;
    drawn.sketch = std::move(sketch);
    Feature feature;
    feature.type = type;
    feature.sketches = {part.addFeature(std::move(drawn))};
    feature.params = std::move(params);
    feature.name = name;
    return part.addFeature(std::move(feature));
}

void closed(Sketch& sketch, const std::vector<Point2>& points) {
    for (std::size_t i = 0; i < points.size(); ++i) sketch.lines.push_back({points[i], points[(i + 1) % points.size()]});
}

void finish(Document& part, const std::string& material, std::map<std::string, std::string> properties) {
    Appearance look;
    look.material = material;
    part.setAppearance(look);
    part.setProperties(std::move(properties));
    part.markSaved();
}

Loop polygon(std::vector<Point2> points) {
    Loop loop;
    loop.edges.assign(points.size(), LoopEdge{});
    loop.points = std::move(points);
    return loop;
}

}  // namespace detail

namespace {

int strandsOf(int strands) { return std::clamp(strands, 1, 3); }

}  // namespace

const std::vector<Size>& sizes() {
    // p, b1, b2, d1, d2, h2, inner and outer plates, pt; b4, FU and q for one, two and three strands.
    static const std::vector<Size> all = {
        {"05B", 8, 3, 4.77, 5, 2.31, 7.11, 0.8, 0.8, 5.64, {8.6, 14.3, 19.9}, {4.4, 7.8, 11.1}, {0.2, 0.33, 0.48}},
        {"06B", 9.525, 5.72, 8.53, 6.35, 3.28, 8.26, 1.3, 1.3, 10.24, {13.5, 23.8, 34}, {8.9, 16.9, 24.9}, {0.41, 0.77, 1.16}},
        {"08B", 12.7, 7.75, 11.3, 8.51, 4.45, 11.81, 1.6, 1.6, 13.92, {17, 31, 44.9}, {17.8, 31.1, 44.5}, {0.69, 1.34, 2.03}},
        {"10B", 15.875, 9.65, 13.28, 10.16, 5.08, 14.73, 1.7, 1.7, 16.59, {19.6, 36.2, 52.8}, {22.2, 44.5, 66.7}, {0.93, 1.84, 2.77}},
        {"12B", 19.05, 11.68, 15.62, 12.07, 5.72, 16.13, 1.85, 1.85, 19.46, {22.7, 42.2, 61.7}, {28.9, 57.8, 86.7}, {1.15, 2.31, 3.46}},
        {"16B", 25.4, 17.02, 25.45, 15.88, 8.28, 21.08, 4.15, 3.1, 31.88, {36.1, 68, 99.9}, {60, 106, 160}, {2.71, 5.42, 8.13}},
        {"20B", 31.75, 19.56, 29.01, 19.05, 10.19, 26.42, 4.5, 3.5, 36.45, {43.2, 79.7, 116.1}, {95, 170, 250}, {3.7, 7.2, 10.82}},
        {"24B", 38.1, 25.4, 37.92, 25.4, 14.63, 33.4, 6, 4.8, 48.36, {53.4, 101.8, 150.2}, {160, 280, 425}, {7.1, 13.4, 20.1}},
        {"28B", 44.45, 30.99, 46.58, 27.94, 15.9, 37.08, 7.5, 6, 59.56, {65.1, 124.7, 184.3}, {200, 360, 530}, {8.5, 16.6, 24.92}},
        {"32B", 50.8, 30.99, 45.57, 29.21, 17.81, 42.29, 7, 6, 58.55, {67.4, 126, 184.5}, {250, 450, 670}, {10.25, 21, 31.56}},
        {"40B", 63.5, 38.1, 55.75, 39.37, 22.89, 52.96, 8.5, 8, 72.29, {82.6, 154.9, 227.2}, {355, 630, 950}, {16.35, 32, 48.1}},
        {"48B", 76.2, 45.72, 70.56, 48.26, 29.24, 63.88, 12, 10, 91.21, {99.1, 190.4, 281.6}, {560, 1000, 1500}, {25, 50, 75}},
        {"56B", 88.9, 53.34, 81.33, 53.98, 34.32, 77.85, 13.5, 12, 106.6, {114.6, 221.2, 327.8}, {850, 1600, 2240}, {35.78, 71.48, 107.18}},
        {"64B", 101.6, 60.96, 92.02, 63.5, 39.4, 90.17, 15, 13, 119.89, {130.9, 250.8, 370.7}, {1120, 2000, 3000}, {46, 91, 136}},
        {"72B", 114.3, 68.58, 103.81, 72.39, 44.48, 103.63, 17, 15, 136.27, {147.4, 283.7, 420}, {1400, 2500, 3750}, {60.8, 120.4, 180}},
        {"04C", 6.35, 3.1, 4.8, 3.3, 2.31, 6.02, 0.8, 0.8, 6.4, {9.1, 15.5, 21.8}, {3.5, 7, 10.5}, {0.15, 0.28, 0.44}},
        {"06C", 9.525, 4.68, 7.46, 5.08, 3.6, 9.05, 1.3, 1.3, 10.13, {13.2, 23.4, 33.5}, {7.9, 15.8, 23.7}, {0.33, 0.63, 1.05}},
        {"08A", 12.7, 7.85, 11.17, 7.92, 3.98, 12.07, 1.5, 1.5, 14.38, {17.8, 32.3, 46.7}, {13.9, 27.8, 41.7}, {0.62, 1.12, 1.9}},
        {"10A", 15.875, 9.4, 13.84, 10.16, 5.09, 15.09, 2.03, 2.03, 18.11, {21.8, 39.9, 57.9}, {21.8, 43.6, 65.4}, {1.02, 2, 3.09}},
        {"12A", 19.05, 12.57, 17.75, 11.91, 5.96, 18.1, 2.42, 2.42, 22.78, {26.9, 49.8, 72.6}, {31.3, 62.6, 93.9}, {1.5, 2.92, 4.54}},
        {"16A", 25.4, 15.75, 22.6, 15.88, 7.94, 24.13, 3.25, 3.25, 29.29, {33.5, 62.7, 91.9}, {55.6, 111.2, 166.8}, {2.6, 5.15, 7.89}},
        {"20A", 31.75, 18.9, 27.45, 19.05, 9.54, 30.17, 4, 4, 35.76, {41.1, 77, 113}, {87, 174, 261}, {3.91, 7.8, 11.77}},
        {"24A", 38.1, 25.22, 35.45, 22.23, 11.11, 36.2, 4.8, 4.8, 45.44, {50.8, 96.3, 141.7}, {125, 250, 375}, {5.62, 11.7, 17.53}},
        {"28A", 44.45, 25.22, 37.18, 25.4, 12.71, 42.23, 5.6, 5.6, 48.87, {54.9, 103.6, 152.4}, {170, 340, 510}, {7.5, 15.14, 22.2}},
        {"32A", 50.8, 31.55, 45.21, 28.58, 14.29, 48.26, 6.4, 6.4, 58.55, {65.5, 124.2, 182.9}, {223, 446, 669}, {10.1, 20.14, 30.02}},
        {"40A", 63.5, 37.85, 54.88, 39.68, 19.85, 60.33, 8, 8, 71.55, {80.3, 151.9, 223.5}, {347, 694, 1041}, {16.15, 32.24, 49.03}},
        {"48A", 76.2, 47.35, 67.81, 47.63, 23.81, 72.39, 9.5, 9.5, 87.83, {95.5, 183.4, 271.3}, {500, 1000, 1500}, {23.2, 45.23, 71.6}},
    };
    return all;
}

namespace {

struct ConveyorRow {
    int force;
    double roller, pin, bush, small, height, inner, over, width, thick, flange, flangeThick, across, hole, rise, shortest, longest;
};
const std::vector<ConveyorRow>& conveyorRows() {
    static const std::vector<ConveyorRow> all = {
        {20, 25, 6, 9, 12.5, 18, 16, 22, 35, 2.5, 35, 2.5, 54, 6.6, 16, 40, 160},
        {28, 30, 7, 10, 15, 20, 18, 25, 40, 3, 40, 3, 64, 9, 20, 50, 200},
        {40, 36, 8.5, 12.5, 18, 25, 20, 28, 45, 3.5, 45, 3.5, 70, 9, 25, 63, 250},
        {56, 42, 10, 15, 21, 30, 24, 33, 52, 4, 55, 4, 88, 11, 30, 63, 250},
        {80, 50, 12, 18, 25, 35, 28, 39, 62, 5, 65, 5, 96, 11, 35, 80, 315},
        {112, 60, 15, 21, 30, 40, 32, 45, 73, 6, 75, 6, 110, 14, 40, 80, 400},
        {160, 70, 18, 25, 36, 50, 37, 52, 85, 7, 90, 7, 124, 14, 45, 100, 500},
        {224, 85, 21, 30, 42, 60, 43, 60, 98, 8, 105, 8, 140, 18, 55, 125, 630},
        {315, 100, 25, 36, 50, 70, 48, 70, 112, 10, 125, 10, 160, 18, 65, 160, 630},
        {450, 120, 30, 42, 60, 80, 56, 82, 135, 12, 150, 12, 180, 18, 75, 200, 800},
        {630, 140, 36, 50, 70, 100, 66, 96, 154, 14, 175, 14, 230, 24, 90, 250, 1000},
        {900, 170, 44, 60, 85, 120, 78, 112, 180, 16, 210, 16, 280, 30, 110, 250, 1000},
    };
    return all;
}

}  // namespace

const std::vector<int>& conveyorForces() {
    static const std::vector<int> all = [] {
        std::vector<int> out;
        for (const ConveyorRow& row : conveyorRows()) out.push_back(row.force);
        return out;
    }();
    return all;
}

std::vector<double> conveyorPitches(int force) {
    std::vector<double> out;
    for (const ConveyorRow& row : conveyorRows())
        for (const double each : {40, 50, 63, 80, 100, 125, 160, 200, 250, 315, 400, 500, 630, 800, 1000})
            if (row.force == force && each >= row.shortest && each <= row.longest) out.push_back(each);
    return out;
}

std::string conveyorName(int force, char rollers, double pitch) { return "M" + std::to_string(force) + "-" + rollers + "-" + number(pitch); }

const std::vector<Size>& gallSizes() {
    static const std::vector<Size> all = [] {
        // Pitch, width between the plates, pin, its journals, height and thickness of a plate, plates in a link,
        // length of the pins, breaking force kN, kg/m.
        static const double rows[][10] = {
            {15, 12, 5, 4, 12, 2, 2, 25, 5, 0.7},
            {20, 15, 8, 6, 15, 2, 2, 28, 12.5, 1.1},
            {25, 18, 10, 8, 18, 3, 2, 36, 25, 1.75},
            {30, 20, 11, 9, 20, 3, 4, 51, 40, 3.1},
            {35, 22, 12, 10, 26, 3, 4, 53, 60, 4.2},
            {40, 25, 14, 12, 30, 3, 4, 58, 80, 5.0},
            {45, 30, 17, 14, 35, 3, 4, 63, 100, 6.4},
            {50, 35, 22, 18, 38, 4.5, 4, 90, 150, 10.9},
            {55, 40, 24, 21, 40, 6, 4, 108, 200, 14.5},
            {60, 45, 26, 23, 45, 6, 4, 114, 250, 17.2},
            {70, 50, 32, 28, 55, 6, 6, 148, 375, 33.5},
            {80, 60, 36, 32, 60, 6, 6, 159, 500, 38.2},
            {90, 70, 40, 36, 70, 7, 6, 184, 750, 53},
            {100, 80, 45, 40, 80, 7, 8, 224, 1000, 76.6},
            {110, 90, 50, 45, 90, 7, 8, 236, 1250, 90},
            {120, 100, 55, 50, 100, 8, 8, 262, 1500, 112},
        };
        std::vector<Size> out;
        for (const auto& r : rows) {
            Size s;
            s.name = "GK-" + number(r[0]), s.pitch = r[0], s.inner = r[1], s.roller = r[2], s.pin = r[3], s.plate = r[4];
            s.innerThick = s.outerThick = r[5], s.gall = static_cast<int>(r[6]), s.over = s.gall * r[5], s.transverse = r[7] * 1.2;
            for (int i = 0; i < 3; ++i) s.width[i] = r[7] + i * s.transverse, s.strength[i] = r[8] * (i + 1), s.mass[i] = r[9] * (i + 1);
            out.push_back(std::move(s));
        }
        return out;
    }();
    return all;
}

const Size* findSize(const std::string& name) {
    if (!name.empty() && name[0] == 'G') {
        const std::size_t digits = name.find_first_of("0123456789");
        for (const Size& each : gallSizes())
            if (digits != std::string::npos && each.name.substr(3) == name.substr(digits)) return &each;
        return nullptr;
    }
    if (!name.empty() && name[0] == 'M') {
        // Put together from the standard's row and the pitch, once.
        static std::map<std::string, Size> known;
        static std::mutex guard;
        const std::lock_guard<std::mutex> lock(guard);
        if (const auto it = known.find(name); it != known.end()) return &it->second;
        int force = 0;
        char rollers = 0;
        double pitch = 0.0;
        if (std::sscanf(name.c_str(), "M%d-%c-%lf", &force, &rollers, &pitch) != 3 || std::string("BSPF").find(rollers) == std::string::npos) return nullptr;
        for (const ConveyorRow& row : conveyorRows()) {
            if (row.force != force || pitch < row.shortest || pitch > row.longest) continue;
            Size s;
            s.name = conveyorName(force, rollers, pitch), s.pitch = pitch, s.inner = row.inner, s.over = row.over, s.pin = row.pin, s.plate = row.height;
            s.roller = rollers == 'B' ? row.bush : rollers == 'S' ? row.small : row.roller;
            s.innerThick = s.outerThick = row.thick;
            s.conveyor = force, s.rollers = rollers, s.bush = row.bush, s.flange = row.flange, s.flangeThick = row.flangeThick;
            s.attachAcross = row.across, s.attachHeight = row.rise, s.attachHole = row.hole;
            s.transverse = row.width * 1.2;
            // Its mass by its own parts, one metre of it.
            const double plate = (pitch * row.height + kPi / 4.0 * row.height * row.height) * row.thick;
            const double round = kPi / 4.0 * (s.roller * s.roller - row.pin * row.pin) * row.inner + kPi / 4.0 * row.pin * row.pin * row.width;
            for (int i = 0; i < 3; ++i) {
                s.width[i] = row.width + i * s.transverse, s.strength[i] = force * (i + 1);
                s.mass[i] = (2.0 * plate + round) * 7.85e-6 * 1000.0 / pitch * (i + 1);
            }
            return &known.emplace(name, s).first->second;
        }
        return nullptr;
    }
    const std::string bare = name.substr(0, name.find('-'));
    for (const Size& each : sizes())
        if (each.name == bare) return &each;
    return nullptr;
}

std::string designation(const Size& size, int strands) { return size.conveyor || size.gall ? size.name : size.name + "-" + std::to_string(strandsOf(strands)); }

const std::vector<TaperBush>& taperBushes() {
    static const std::vector<TaperBush> all = {
        {"1008", 24, 35.2, 22.3, 6.35, 2},
        {"1108", 28, 38.4, 22.3, 6.35, 2},
        {"1210", 32, 47.6, 25.4, 9.525, 2},
        {"1610", 42, 57.2, 25.4, 9.525, 2},
        {"1615", 42, 57.2, 38.1, 9.525, 2},
        {"2012", 50, 69.9, 31.8, 11.11, 2},
        {"2517", 60, 85.7, 44.5, 12.7, 2},
        {"3020", 75, 108, 50.8, 15.88, 2},
        {"3030", 75, 108, 76.2, 15.88, 2},
        {"3535", 90, 127, 88.9, 12.7, 3},
        {"4040", 100, 146.1, 101.6, 15.88, 3},
        {"4545", 110, 161.9, 114.3, 19.05, 3},
        {"5050", 125, 177.8, 127, 22.23, 3},
    };
    return all;
}
const TaperBush* findBush(const std::string& name) {
    for (const TaperBush& each : taperBushes())
        if (each.name == name) return &each;
    return nullptr;
}

// ---- A wheel's body ---------------------------------------------------------------------------

namespace {

// The hole as the gears make it: only its size and its shape are read.
gear::Spec holeOf(const WheelBody& body, double width) {
    gear::Spec g;
    g.module = std::max(1.0, body.bore / 10.0);
    g.teeth = 60;
    g.width = width;
    g.bore = body.bore;
    g.shaft = body.shaft;
    return g;
}

}  // namespace

BodySizes bodySizes(const WheelBody& body, double width, double room, double rim, std::vector<std::string>& problems) {
    BodySizes out;
    const TaperBush* bush = findBush(body.bush);
    if (!body.bush.empty() && bush == nullptr) problems.push_back("There is no taper bush " + body.bush);
    double reach = 0.0;  // how far the hole goes from the axis
    if (bush) {
        reach = bush->diameter / 2.0;
        out.shaft = "Taper bush " + bush->name + (body.bore > 0.0 ? ", shaft Ø" + number(body.bore) : ", bore up to " + number(bush->bore));
        if (body.bore > bush->bore + 0.01) problems.push_back("The bush " + bush->name + " takes shafts up to " + number(bush->bore) + " mm");
    } else if (body.bore > 0.0) {
        const Loop hole = gear::shaftLoop(holeOf(body, width));
        reach = hole.isCircle ? hole.radius : 0.0;
        for (const Point2& p : hole.points) reach = std::max(reach, std::hypot(p.x, p.y));
        out.shaft = gear::body(holeOf(body, width)).shaft;
    }
    const double wall = std::max(3.0, reach * (bush ? 0.18 : 0.25));
    const bool hub = body.hub != gear::Hub::None;
    if (hub) {
        out.hubDiameter = body.hubDiameter > 0.0 ? body.hubDiameter : std::min(std::floor(room), std::ceil(reach > 0.0 ? std::max(2.0 * (reach + wall), body.bore * 1.6) : room * 0.6));
        const double usual = bush ? std::max(0.0, bush->length - width) : std::ceil(width + (body.bore > 0.0 ? std::max(body.bore * 1.1 - width, body.bore * 0.4) : std::max(width, room * 0.3))) - width;
        const double length = body.hubLength > 0.0 ? body.hubLength : usual;
        const bool both = body.hub == gear::Hub::Both;
        if (both || body.hub == gear::Hub::Front) out.front = both && body.hubLength <= 0.0 ? length / 2.0 : length;
        if (both || body.hub == gear::Hub::Back) out.back = both && body.hubLength <= 0.0 ? length / 2.0 : length;
        if (out.hubDiameter > room + 0.01) problems.push_back("The hub of " + number(out.hubDiameter, 1) + " mm is larger than the " + number(room, 1) + " mm there is room for");
        if (out.front + out.back <= 0.0) out.hubDiameter = 0.0;
    }
    const double outer = out.hubDiameter > 0.0 ? out.hubDiameter : rim;
    if (reach > 0.0 && 2.0 * reach + 2.0 > outer) problems.push_back(out.shaft + " leaves no wall");
    if (bush && width + out.front + out.back + 0.01 < bush->length) problems.push_back("The wheel is shorter than its taper bush, " + number(bush->length) + " mm");
    if (const auto screw = body.setScrew > 0.0 && !bush && body.bore > 0.0 ? gear::screwFor(body.setScrew) : std::nullopt) {
        const bool onHub = out.hubDiameter > 0.0 && std::max(out.front, out.back) > body.setScrew;
        out.tap = screw->tapDrill;
        out.tapAt = !onHub ? width / 2.0 : out.front > 0.0 ? width + out.front / 2.0 : -out.back / 2.0;
    } else if (body.setScrew > 0.0 && !bush) {
        problems.push_back(body.bore > 0.0 ? "There is no set screw M" + number(body.setScrew) : "A set screw needs a bore");
    }
    if (body.holes > 0) {
        const double inside = std::max(out.hubDiameter, 2.0 * (reach + wall)), free = (rim - inside) / 2.0;
        out.holeCircle = std::round((rim + inside) / 2.0);
        const double between = 2.0 * (out.holeCircle / 2.0) * std::sin(kPi / std::max(2, body.holes));
        out.holes = body.holeDiameter > 0.0 ? body.holeDiameter : std::max(1.0, std::floor(std::min(free * 0.7, between * 0.75)));
        if (out.holes < 1.0 || out.holes > free - 1.0 || (body.holes > 1 && out.holes > between - 1.0)) problems.push_back("The lightening holes do not fit between the hub and the rim");
    }
    return out;
}

void drawLoop(Sketch& sketch, const Loop& loop) {
    if (loop.isCircle) {
        sketch.circles.push_back({loop.center, loop.radius});
        return;
    }
    for (std::size_t i = 0; i < loop.points.size(); ++i) {
        const Point2 &a = loop.points[i], &b = loop.points[(i + 1) % loop.points.size()];
        const LoopEdge edge = i < loop.edges.size() ? loop.edges[i] : LoopEdge{};
        if (!edge.isArc) sketch.lines.push_back({a, b});
        else if (edge.counterClockwise) sketch.arcs.push_back({edge.center, a, b});
        else sketch.arcs.push_back({edge.center, b, a});
    }
}

namespace detail {

// The holes for the bush's screws lie on the joint, half in each.
void bushScrews(WheelForm& form, const TaperBush& bush, double front) {
    for (int i = 0; i < bush.screws; ++i) {
        const double a = kPi / 6.0 + 2.0 * kPi * i / bush.screws, r = bush.diameter / 2.0 - bush.screw * 0.15;
        form.drills.push_back({r * std::cos(a), r * std::sin(a), bush.screw * 1.1, front - bush.length * 0.6, front + 1.0});
    }
}

void bodyForm(WheelForm& form, const WheelBody& body, double room, double rim) {
    std::vector<std::string> problems;
    form.body = bodySizes(body, form.width + 2.0 * form.flange, room, rim, problems);
    form.body.tapAt -= form.flange;
    if (!problems.empty() && form.error.empty()) form.error = problems.front();
    form.holes = body.holes;
    const double low = -form.flange - form.body.back, high = form.width + form.flange + form.body.front;
    if (const TaperBush* bush = findBush(body.bush)) {
        // Four degrees each side, its large end on the front.
        const double lean = std::tan(4.0 * kPi / 180.0), r = bush->diameter / 2.0;
        form.cone.points = {{0.0, low - 1.0}, {r - (high - low + 1.0) * lean, low - 1.0}, {r + lean, high + 1.0}, {0.0, high + 1.0}};
        form.cone.edges.assign(4, LoopEdge{});
        bushScrews(form, *bush, high);
    } else if (body.bore > 0.0) {
        form.hole = gear::shaftLoop(holeOf(body, form.width));
    }
}

void sizeParams(std::map<std::string, double>& p, const Size* size) {
    p["pitch"] = size ? size->pitch : 0.0, p["american"] = size && size->american() ? 1.0 : 0.0;
    if (size && size->conveyor) p["conveyor"] = size->conveyor, p["rollers"] = static_cast<double>(std::string("BSPF").find(size->rollers));
    if (size && size->gall) p["gall"] = 1.0;
}

void bodyParams(std::map<std::string, double>& p, const WheelBody& b) {
    p["bore"] = b.bore, p["shaft"] = static_cast<int>(b.shaft), p["hub"] = static_cast<int>(b.hub);
    p["hubDiameter"] = b.hubDiameter, p["hubLength"] = b.hubLength, p["bush"] = std::atof(b.bush.c_str());
    p["setScrew"] = b.setScrew, p["holes"] = b.holes, p["holeDiameter"] = b.holeDiameter;
}

double valueOf(const std::map<std::string, double>& p, const char* key, double fallback) {
    const auto it = p.find(key);
    return it == p.end() ? fallback : it->second;
}
int countOf(const std::map<std::string, double>& p, const char* key, int fallback) { return static_cast<int>(std::lround(valueOf(p, key, fallback))); }

WheelBody bodyOf(const std::map<std::string, double>& p) {
    WheelBody b;
    b.bore = std::max(0.0, valueOf(p, "bore"));
    b.shaft = static_cast<gear::Shaft>(std::clamp(countOf(p, "shaft"), 0, 8));
    b.hub = static_cast<gear::Hub>(std::clamp(countOf(p, "hub"), 0, 3));
    b.hubDiameter = valueOf(p, "hubDiameter"), b.hubLength = valueOf(p, "hubLength");
    if (const int bush = countOf(p, "bush"); bush > 0) b.bush = std::to_string(bush);
    b.setScrew = valueOf(p, "setScrew"), b.holes = std::clamp(countOf(p, "holes"), 0, 60), b.holeDiameter = valueOf(p, "holeDiameter");
    return b;
}

// A chain is told by its pitch and its series.
const Size* sizeOf(const std::map<std::string, double>& p) {
    const double pitch = valueOf(p, "pitch", 12.7);
    if (const int force = countOf(p, "conveyor"); force > 0) return findSize(conveyorName(force, "BSPF"[std::clamp(countOf(p, "rollers"), 0, 3)], pitch));
    if (countOf(p, "gall") > 0) return findSize("GK-" + number(pitch));
    const bool american = valueOf(p, "american") != 0.0;
    for (const Size& each : sizes())
        if (std::abs(each.pitch - pitch) < 1e-6 && each.american() == american) return &each;
    return nullptr;
}

Document wheelPart(const std::string& name, const std::string& material, const std::map<std::string, double>& params) {
    Document part(DocumentType::Part, name);
    Feature wheel;
    wheel.type = FeatureType::Gear;
    wheel.params = params;
    wheel.name = name;
    part.addFeature(std::move(wheel));
    finish(part, material, wheelProperties(params));
    return part;
}

}  // namespace detail

bool isWheel(const std::map<std::string, double>& params) { return params.count("wheel") > 0; }

// ---- Sprockets --------------------------------------------------------------------------------

namespace {

// Half a tooth space: the end of the seat, the flank's middle, where it meets the tip.
struct Flank {
    Point2 seat;    // middle of the seat's arc
    Point2 end;     // of the seat
    Point2 middle;  // of the flank's arc
    Point2 tip;
    double radius = 0.0;  // of the tip, less when the tooth would be pointed before it
};

Flank flankOf(const SprocketGeometry& g, int teeth, double tipRadius) {
    Flank out;
    const double half = g.angle * kPi / 360.0, ux = -std::cos(half), uy = std::sin(half);
    out.seat = {g.root / 2.0 + g.seat, 0.0};
    out.end = {out.seat.x + g.seat * ux, g.seat * uy};
    out.middle = {out.seat.x + (g.seat + g.flank) * ux, (g.seat + g.flank) * uy};
    const auto at = [&](double b) { return Point2{out.middle.x + g.flank * std::cos(b), out.middle.y + g.flank * std::sin(b)}; };
    const double limit = kPi / teeth;
    // Outwards along the flank to the tip circle, or to the middle of the tooth.
    double low = -half, high = kPi / 2.0;
    const auto over = [&](double b) { const Point2 p = at(b); return std::hypot(p.x, p.y) >= tipRadius || std::atan2(p.y, p.x) >= limit * 0.985; };
    for (int i = 0; i < 80; ++i) {
        const double b = (low + high) / 2.0;
        (over(b) ? high : low) = b;
    }
    out.tip = at(low);
    out.radius = std::hypot(out.tip.x, out.tip.y);
    return out;
}

}  // namespace

SprocketGeometry geometry(const Sprocket& s) {
    SprocketGeometry g;
    const Size* size = findSize(s.chain);
    if (size == nullptr) {
        g.problems.push_back("There is no chain " + s.chain);
        return g;
    }
    const int z = s.teeth, strands = size->gall ? 1 : strandsOf(s.strands);
    if (z < 6 || z > 300) {
        g.problems.push_back("A sprocket has 6 to 300 teeth");
        return g;
    }
    const double p = size->pitch, d1 = size->roller, half = kPi / z;
    g.pitchDiameter = p / std::sin(half);
    g.root = g.pitchDiameter - d1;
    g.tipHigh = g.pitchDiameter + 1.25 * p - d1;
    g.tipLow = g.pitchDiameter + p * (1.0 - 1.6 / z) - d1;
    if (size->conveyor) g.tipLow = g.pitchDiameter + 0.6 * d1, g.tipHigh = g.pitchDiameter + d1;
    if (size->gall) g.tipLow = g.pitchDiameter + 0.5 * d1, g.tipHigh = g.pitchDiameter + 0.8 * d1;
    g.seatLow = 0.505 * d1, g.seatHigh = 0.505 * d1 + 0.069 * std::cbrt(d1);
    g.flankLow = 0.12 * d1 * (z + 2), g.flankHigh = 0.008 * d1 * (z * z + 180.0);
    if (g.flankLow > g.flankHigh) std::swap(g.flankLow, g.flankHigh);
    g.angleLow = 120.0 - 90.0 / z, g.angleHigh = 140.0 - 90.0 / z;
    g.seat = (g.seatLow + g.seatHigh) / 2.0;
    g.flank = std::sqrt(g.flankLow * g.flankHigh);
    g.angle = (g.angleLow + g.angleHigh) / 2.0;
    g.tip = 2.0 * flankOf(g, z, std::round((g.tipLow + g.tipHigh) * 5.0) / 20.0).radius;
    g.tooth = (strands == 1 ? (p <= 12.7 ? 0.93 : 0.95) : (p <= 12.7 ? 0.91 : 0.93)) * size->inner;
    if (size->conveyor) g.tooth = 0.9 * size->inner - 1.0;
    if (size->gall) g.tooth = 0.9 * size->inner;
    g.all = (strands - 1) * size->transverse + g.tooth;
    const double fine = size->conveyor || size->gall ? std::min(p, 4.0 * d1) : p;
    g.relief = 0.13 * fine, g.side = fine;
    if (g.relief > g.tooth * 0.42) g.relief = g.tooth * 0.42;
    g.shroud = p / std::tan(half) - 1.04 * size->plate - 0.76;
    if (size->conveyor && size->rollers == 'F') g.tooth = std::min(g.tooth, size->inner - size->flangeThick - 1.0), g.all = g.tooth;
    g.measuringPin = d1;
    g.overPins = (z % 2 == 0 ? g.pitchDiameter : g.pitchDiameter * std::cos(half / 2.0)) + d1;
    const BodySizes b = bodySizes(s.body, g.all, g.shroud, g.root - 0.6 * d1, g.problems);
    g.hubDiameter = b.hubDiameter, g.frontHub = b.front, g.backHub = b.back, g.shaft = b.shaft;
    return g;
}

std::string problem(const Sprocket& sprocket) {
    const SprocketGeometry g = geometry(sprocket);
    return g.problems.empty() ? std::string() : g.problems.front();
}

Loop toothLoop(const Sprocket& s) {
    Loop loop;
    const SprocketGeometry g = geometry(s);
    if (g.pitchDiameter <= 0.0) return loop;
    const Flank f = flankOf(g, s.teeth, g.tip / 2.0);
    for (int i = 0; i < s.teeth; ++i) {
        const double a = 2.0 * kPi * i / s.teeth, c = std::cos(a), n = std::sin(a);
        const auto put = [&](Point2 p, double side) { return Point2{p.x * c - side * p.y * n, p.x * n + side * p.y * c}; };
        const auto arc = [&](Point2 centre, bool ccw) {
            LoopEdge edge;
            edge.isArc = true, edge.center = centre, edge.counterClockwise = ccw;
            loop.edges.push_back(edge);
        };
        loop.points.push_back(put(f.tip, -1.0)), arc(put(f.middle, -1.0), true);
        loop.points.push_back(put(f.end, -1.0)), arc(put(f.seat, 1.0), false);
        loop.points.push_back(put(f.end, 1.0)), arc(put(f.middle, 1.0), true);
        loop.points.push_back(put(f.tip, 1.0)), arc({0.0, 0.0}, true);
    }
    return loop;
}

std::string designation(const Sprocket& s) {
    const Size* size = findSize(s.chain);
    return "Sprocket " + (size ? designation(*size, s.strands) : s.chain) + " z" + std::to_string(s.teeth);
}

std::vector<std::pair<std::string, std::string>> dataRows(const Sprocket& s) {
    const SprocketGeometry g = geometry(s);
    const Size* size = findSize(s.chain);
    if (size == nullptr || g.pitchDiameter <= 0.0) return {};
    return {{std::string("Chain ") + size->standard(), designation(*size, s.strands)},
            {"Teeth z", std::to_string(s.teeth)},
            {"Pitch p", number(size->pitch)},
            {size->gall ? "Pin diameter d1" : "Roller diameter d1", number(size->roller)},
            {"Pitch diameter d", number(g.pitchDiameter, 3)},
            {"Tip diameter da", number(g.tip, 2)},
            {"da between", number(g.tipLow, 2) + " and " + number(g.tipHigh, 2)},
            {"Root diameter df", number(g.root, 2) + " h11"},
            {"Seat radius ri", number(g.seatLow, 3) + " to " + number(g.seatHigh, 3)},
            {"Flank radius re", number(g.flankLow, 2) + " to " + number(g.flankHigh, 2)},
            {"Seat angle", number(g.angleLow, 1) + "° to " + number(g.angleHigh, 1) + "°"},
            {"Tooth width bf1", number(g.tooth, 2) + " h14"},
            {"Over pins Ø" + number(g.measuringPin), number(g.overPins, 3)}};
}

namespace detail {

std::map<std::string, std::string> tableProperties(const std::vector<std::pair<std::string, std::string>>& rows, const std::string& kind, const std::string& title) {
    std::map<std::string, std::string> out{{"Gear kind", kind}, {"Gear table", title}};
    for (std::size_t i = 0; i < rows.size(); ++i) {
        char key[32];
        std::snprintf(key, sizeof key, "Gear row %02d", static_cast<int>(i + 1));
        out[key] = rows[i].first;
        std::snprintf(key, sizeof key, "Gear value %02d", static_cast<int>(i + 1));
        out[key] = rows[i].second;
    }
    return out;
}

}  // namespace detail

std::map<std::string, double> paramsOf(const Sprocket& s) {
    std::map<std::string, double> p;
    const Size* size = findSize(s.chain);
    p["wheel"] = kSprocket;
    sizeParams(p, size);
    p["strands"] = strandsOf(s.strands), p["teeth"] = s.teeth;
    bodyParams(p, s.body);
    return p;
}

Sprocket sprocketOf(const std::map<std::string, double>& p) {
    Sprocket s;
    const Size* size = sizeOf(p);
    s.chain = size ? size->name : std::string();
    s.strands = strandsOf(countOf(p, "strands", 1)), s.teeth = countOf(p, "teeth", 19), s.body = bodyOf(p);
    return s;
}

std::map<std::string, double> idlerParams(const Layout& layout, const Wheel& wheel) {
    std::map<std::string, double> p;
    const Size* size = findSize(layout.chain);
    p["wheel"] = kIdler;
    sizeParams(p, size);
    p["strands"] = strandsOf(layout.strands), p["diameter"] = wheel.diameter;
    bodyParams(p, wheel.body);
    return p;
}

namespace {

WheelForm sprocketForm(const Sprocket& s) {
    WheelForm form;
    const SprocketGeometry g = geometry(s);
    if (!g.problems.empty()) {
        form.error = g.problems.front();
        return form;
    }
    const Size& size = *findSize(s.chain);
    form.teeth = s.teeth, form.width = g.all;
    // A whole tooth between the middles of two spaces.
    const Flank f = flankOf(g, s.teeth, g.tip / 2.0);
    const double step = 2.0 * kPi / s.teeth, c = std::cos(step), n = std::sin(step);
    const auto turn = [&](Point2 p) { return Point2{p.x * c - p.y * n, p.x * n + p.y * c}; };
    const auto put = [&](Point2 p, std::optional<Point2> centre = {}, bool ccw = true) {
        LoopEdge edge;
        if (centre) edge.isArc = true, edge.center = *centre, edge.counterClockwise = ccw;
        form.slice.points.push_back(p), form.slice.edges.push_back(edge);
    };
    const auto mirror = [](Point2 p) { return Point2{p.x, -p.y}; };
    put({0.0, 0.0});
    put({g.root / 2.0, 0.0}, f.seat, false);
    put(f.end, f.middle, true);
    put(f.tip, Point2{0.0, 0.0}, true);
    put(turn(mirror(f.tip)), turn(mirror(f.middle)), true);
    put(turn(mirror(f.end)), turn(f.seat), false);
    put(turn({g.root / 2.0, 0.0}));
    // The sides of the teeth rounded, grooves for the plates between the rows.
    const double ra = g.tip / 2.0, high = std::sqrt(std::max(0.0, 2.0 * g.side * g.relief - g.relief * g.relief)), r0 = ra - high, past = ra + 0.02 * size.pitch;
    const double in = g.side - std::sqrt(g.side * g.side - (past - r0) * (past - r0));
    const double floor = std::max(1.0, std::min(g.shroud / 2.0, g.root / 2.0 - 0.15 * size.roller));
    Loop blank;
    const auto corner = [&](Point2 p, std::optional<Point2> centre = {}) {
        LoopEdge edge;
        if (centre) edge.isArc = true, edge.center = *centre, edge.counterClockwise = true;
        blank.points.push_back(p), blank.edges.push_back(edge);
    };
    corner({0.0, 0.0});
    for (int row = 0; row < strandsOf(s.strands); ++row) {
        const double z0 = row * size.transverse, z1 = z0 + g.tooth;
        if (row > 0) corner({floor, z0});
        corner({r0, z0}, Point2{r0, z0 + g.side});
        corner({past, z0 + in});
        corner({past, z1 - in}, Point2{r0, z1 - g.side});
        corner({r0, z1});
        if (row + 1 < strandsOf(s.strands)) corner({floor, z1});
    }
    corner({0.0, g.all});
    form.turned.push_back(std::move(blank));
    bodyForm(form, s.body, g.shroud, g.root - 0.6 * size.roller);
    return form;
}

}  // namespace

namespace {

// A leaf chain's sheave: a flat bottom between two rims.
WheelForm sheaveForm(const std::map<std::string, double>& p) {
    WheelForm form;
    const double r = valueOf(p, "diameter") / 2.0, groove = valueOf(p, "grooveWidth"), rim = valueOf(p, "rim"), high = r + valueOf(p, "rimHeight");
    if (r <= 0.0 || groove <= 0.0 || rim <= 0.0) {
        form.error = "A sheave needs a diameter and a width";
        return form;
    }
    form.width = groove + 2.0 * rim;
    form.turned.push_back(polygon({{0.0, 0.0}, {high, 0.0}, {high, rim * 0.6}, {r, rim}, {r, rim + groove}, {high, rim * 1.4 + groove}, {high, form.width}, {0.0, form.width}}));
    bodyForm(form, bodyOf(p), high, r * 1.8);
    return form;
}

}  // namespace

WheelForm wheelForm(const std::map<std::string, double>& p) {
    if (countOf(p, "wheel") == kSheave) return sheaveForm(p);
    if (countOf(p, "wheel") >= kTimingPulley) return belt::detail::pulleyForm(p);
    if (countOf(p, "wheel") == kSprocket) return sprocketForm(sprocketOf(p));
    WheelForm form;
    if (countOf(p, "wheel") == kBush) {
        const TaperBush* bush = findBush(std::to_string(countOf(p, "bush")));
        if (bush == nullptr) {
            form.error = "There is no such taper bush";
            return form;
        }
        const double shaft = valueOf(p, "bore"), r = bush->diameter / 2.0, small = r - bush->length * std::tan(4.0 * kPi / 180.0);
        form.width = bush->length;
        form.turned.push_back(polygon({{0.0, -bush->length}, {small, -bush->length}, {r, 0.0}, {0.0, 0.0}}));
        if (shaft <= 0.0 || shaft > bush->bore + 0.01) form.error = "The bush " + bush->name + " takes shafts up to " + number(bush->bore) + " mm";
        WheelBody keyed;
        keyed.bore = shaft, keyed.shaft = gear::Shaft::Keyway;
        form.hole = gear::shaftLoop(holeOf(keyed, form.width));
        form.body.back = bush->length;  // how far down the bore goes
        form.body.shaft = gear::body(holeOf(keyed, form.width)).shaft;
        form.slit = std::max(1.0, bush->diameter * 0.03);
        bushScrews(form, *bush, 0.0);
        return form;
    }
    const Size* size = sizeOf(p);
    const double diameter = valueOf(p, "diameter");
    if (size == nullptr || diameter <= 0.0) {
        form.error = "An idler needs a chain and a diameter";
        return form;
    }
    form.width = size->width[strandsOf(countOf(p, "strands", 1)) - 1] * 1.05;
    form.turned.push_back(polygon({{0.0, 0.0}, {diameter / 2.0, 0.0}, {diameter / 2.0, form.width}, {0.0, form.width}}));
    bodyForm(form, bodyOf(p), diameter * 0.9, diameter * 0.85);
    return form;
}

double pitchDiameter(const std::map<std::string, double>& p) {
    if (countOf(p, "wheel") == kSheave) return 0.0;
    if (countOf(p, "wheel") >= kTimingPulley) return belt::detail::pulleyPitchDiameter(p);
    return countOf(p, "wheel") == kSprocket ? geometry(sprocketOf(p)).pitchDiameter : 0.0;
}

std::map<std::string, std::string> wheelProperties(const std::map<std::string, double>& p) {
    if (countOf(p, "wheel") == kSheave) {
        std::map<std::string, std::string> out{{"Description", "Sheave Ø" + number(valueOf(p, "diameter")) + " x " + number(valueOf(p, "grooveWidth"))}};
        if (const std::string shaft = sheaveForm(p).body.shaft; !shaft.empty()) out["Bore"] = shaft;
        return out;
    }
    if (countOf(p, "wheel") >= kTimingPulley) return belt::detail::pulleyProperties(p);
    std::map<std::string, std::string> out;
    if (countOf(p, "wheel") == kBush) {
        out["Description"] = "Taper bush " + std::to_string(countOf(p, "bush")) + " Ø" + number(valueOf(p, "bore"));
        out["Bore"] = wheelForm(p).body.shaft;
        return out;
    }
    const Size* size = sizeOf(p);
    if (size == nullptr) return out;
    const int strands = strandsOf(countOf(p, "strands", 1));
    if (countOf(p, "wheel") == kSprocket) {
        const Sprocket s = sprocketOf(p);
        out = tableProperties(dataRows(s), "sprocket", "Sprocket data");
        out["Description"] = designation(s);
        out["Standard"] = size->standard();
        out["Teeth"] = std::to_string(s.teeth);
    } else {
        const double diameter = valueOf(p, "diameter");
        out["Description"] = "Idler Ø" + number(diameter) + " for chain " + size->name;
        out["Idler diameter"] = number(diameter);
        out["Idler width"] = number(wheelForm(p).width);
    }
    out["Chain"] = designation(*size, strands);
    if (const std::string shaft = wheelForm(p).body.shaft; !shaft.empty()) out["Bore"] = shaft;
    return out;
}

Document wheelPart(const std::map<std::string, double>& params, const std::string& material) {
    // What such a wheel is usually made of.
    const int kind = countOf(params, "wheel");
    const char* usual = kind == kTimingPulley ? "aluminium" : kind == kVeePulley || kind == kBush ? "cast-iron" : "steel";
    return detail::wheelPart(wheelProperties(params)["Description"], material.empty() ? usual : material, params);
}

Document sprocketPart(const Sprocket& s, const std::string& material) { return wheelPart(designation(s), material, paramsOf(s)); }

// ---- The drive --------------------------------------------------------------------------------

const char* lubricationName(int kind) {
    static const char* const names[] = {"manual", "drip", "oil bath or disc", "forced"};
    return names[std::clamp(kind, 1, 4) - 1];
}

namespace {

double strandFactor(int strands) { return strands >= 3 ? 2.5 : strands == 2 ? 1.7 : 1.0; }

Rating rateOne(const Drive& d, const Size& size, int strands) {
    Rating r;
    r.chain = size.name;
    r.strands = strands;
    const double ratio = d.ratio > 0.0 ? d.ratio : 1.0;
    // The smaller sprocket counts the teeth; the driving one is it when the drive slows down.
    int z1 = d.teeth, z2 = d.driven;
    if (z1 <= 0 && z2 <= 0) {
        const int small = 19;
        z1 = ratio >= 1.0 ? small : static_cast<int>(std::lround(small / ratio));
    }
    if (z1 <= 0) z1 = static_cast<int>(std::lround(z2 / ratio));
    if (z2 <= 0) z2 = static_cast<int>(std::lround(z1 * ratio));
    r.teeth = z1, r.driven = z2;
    if (z1 < 6 || z2 < 6 || z1 > 300 || z2 > 300) {
        r.problems.push_back("A sprocket has 6 to 300 teeth");
        return r;
    }
    r.ratio = static_cast<double>(z2) / z1;
    const int small = std::min(z1, z2);
    const double p = size.pitch, n1 = d.speed, fast = z1 <= z2 ? n1 : n1 / r.ratio;
    const double inches = p / 25.4;
    r.velocity = z1 * p * n1 / 60000.0;
    r.ripple = 100.0 * (1.0 - std::cos(kPi / small));
    // The layout: the centre distance that closes the chain.
    Layout layout;
    layout.chain = size.name, layout.strands = strands, layout.links = d.links;
    const double wished = d.centre > 0.0 ? d.centre : 40.0 * p;
    Wheel a, b;
    a.teeth = z1, b.teeth = z2, b.x = wished;
    layout.wheels = {a, b};
    const Fitted fitted = fit(layout);
    if (!fitted.problems.empty()) {
        r.problems = fitted.problems;
        return r;
    }
    r.links = fitted.layout.links;
    r.centre = fitted.layout.wheels[1].x;
    r.wrap = std::min(fitted.wraps[0], fitted.wraps[1]);
    const double span = std::sqrt(std::max(0.0, r.centre * r.centre - std::pow(p / std::sin(kPi / z2) - p / std::sin(kPi / z1), 2) / 4.0));
    r.slack = 0.015 * span;
    r.mass = size.mass[strands - 1] * r.links * p / 1000.0;
    // Forces.
    if (r.velocity > 0.0) r.pull = 1000.0 * d.power / r.velocity;
    r.centrifugal = size.mass[strands - 1] * r.velocity * r.velocity;
    r.total = r.pull * d.application + r.centrifugal;
    const double breaking = size.strength[strands - 1] * 1000.0;
    r.staticSafety = r.pull > 0.0 ? breaking / r.pull : 0.0;
    r.dynamicSafety = r.total > 0.0 ? breaking / r.total : 0.0;
    r.pressure = (r.pull + r.centrifugal) / size.bearing(strands);
    // Power, as the American Chain Association rates it for 15000 h: the plates' fatigue and, at speed,
    // the impact of the rollers and bushes, which the life and the length of the chain change.
    r.plates = 0.7457 * 0.004 * std::pow(small, 1.08) * std::pow(fast, 0.9) * std::pow(inches, 3.0 - 0.07 * inches);
    r.lengthFactor = std::pow(r.links / 100.0, 0.4);
    const double impact = 0.7457 * 1000.0 * (p < 12.0 ? 29.0 : 17.0) * std::pow(small / std::max(1e-6, fast), 1.5) * std::pow(inches, 0.8) * r.lengthFactor;
    r.rollers = impact * std::pow(15000.0 / std::max(100.0, d.hours), 0.4);
    r.toothFactor = std::pow(19.0 / small, 1.08);
    r.strandFactor = strandFactor(strands);
    r.corrected = d.power * d.application;
    r.power = std::min(r.plates, r.rollers) * r.strandFactor;
    r.use = r.power > 0.0 ? r.corrected / r.power : 0.0;
    if (r.corrected > 0.0) r.life = std::min(100000.0, 15000.0 * std::pow(impact * r.strandFactor / r.corrected, 2.5));
    // Lubrication by the chain's speed.
    const double low = std::pow(p, -0.56);
    r.lubrication = r.velocity <= 2.8 * low ? 1 : r.velocity <= 7.0 * low ? 2 : r.velocity <= 35.0 * low ? 3 : 4;
    // What is wrong and what to think of.
    if (r.use > 1.0) r.problems.push_back("The chain carries " + number(r.power, 2) + " kW, " + number(r.corrected, 2) + " kW are asked for");
    if (r.pull > 0.0 && r.staticSafety < 7.0) r.problems.push_back("Its breaking force is only " + number(r.staticSafety, 1) + " times the pull, 7 is the least");
    if (r.total > 0.0 && r.dynamicSafety < 5.0) r.problems.push_back("With shocks and speed only " + number(r.dynamicSafety, 1) + " times, 5 is the least");
    if (r.wrap < 120.0) r.warnings.push_back("The chain goes only " + number(r.wrap, 0) + "° round the small sprocket, 120° is the least: move them apart or add an idler");
    if (small < 17 && r.velocity > 1.0) r.warnings.push_back("Under 17 teeth the chain runs roughly: its speed changes by " + number(r.ripple, 1) + " %");
    if (std::max(z1, z2) > 120) r.warnings.push_back("Over 120 teeth a worn chain jumps early");
    if (std::max(r.ratio, 1.0 / r.ratio) > 7.0) r.warnings.push_back("A ratio over 7 asks for two steps");
    if (r.centre < 30.0 * p || r.centre > 80.0 * p) r.warnings.push_back("The centre distance is " + number(r.centre / p, 0) + " pitches, 30 to 50 are best, 80 the most");
    if (r.velocity > 12.0) r.warnings.push_back("Over 12 m/s ask the chain's maker");
    if (r.life < d.hours && r.use <= 1.0) r.warnings.push_back("It lives about " + number(r.life, 0) + " h");
    if (r.links % 2 != 0) r.warnings.push_back("An odd number of links needs a cranked one, which carries less");
    if (small % 2 == 0 && r.links % 2 == 0) r.warnings.push_back("An odd number of teeth wears more evenly");
    return r;
}

}  // namespace

std::vector<Rating> choices(const Drive& d) {
    std::vector<Rating> out;
    for (const Size& size : sizes()) {
        if (!d.chain.empty() ? findSize(d.chain) != &size : size.american() != d.american) continue;
        for (int strands = 1; strands <= 3; ++strands) {
            if (d.strands > 0 && strands != strandsOf(d.strands)) continue;
            Rating r = rateOne(d, size, strands);
            // Far too strong ones are no choice.
            if (r.ok() && (r.use > 0.1 || !d.chain.empty())) out.push_back(std::move(r));
        }
    }
    std::stable_sort(out.begin(), out.end(), [](const Rating& a, const Rating& b) {
        const Size *x = findSize(a.chain), *y = findSize(b.chain);
        return x->mass[a.strands - 1] < y->mass[b.strands - 1];
    });
    return out;
}

Rating rate(const Drive& d) {
    if (d.power < 0.0 || d.speed <= 0.0) {
        Rating r;
        r.problems.push_back("The drive needs a power and a speed");
        return r;
    }
    if (!d.chain.empty()) {
        const Size* size = findSize(d.chain);
        if (size == nullptr) {
            Rating r;
            r.problems.push_back("There is no chain " + d.chain + " in ISO 606");
            return r;
        }
        if (size->gall) {
            Rating r;
            r.chain = size->name;
            r.problems.push_back("A Gall chain is for loads, slower than 0.3 m/s, not for driving: see the lifting chains");
            return r;
        }
        if (d.strands > 0) return rateOne(d, *size, strandsOf(d.strands));
        Rating last;
        for (int strands = 1; strands <= 3; ++strands) {
            last = rateOne(d, *size, strands);
            if (last.ok()) break;
        }
        return last;
    }
    // One strand before two: cheaper and easier to line up.
    const std::vector<Rating> all = choices(d);
    for (const Rating& r : all)
        if (r.strands == 1) return r;
    if (!all.empty()) return all.front();
    Rating none = rateOne(d, *findSize(d.american ? "48A" : "72B"), d.strands > 0 ? strandsOf(d.strands) : 3);
    if (none.problems.empty()) none.problems.push_back("No chain of ISO 606 carries it");
    return none;
}

// ---- Round the wheels -------------------------------------------------------------------------

namespace {

double pathRadius(const Size& size, const Wheel& w) { return w.teeth > 0 ? size.pitch / std::sin(kPi / w.teeth) / 2.0 : (w.diameter + size.plate) / 2.0; }
double alongPerRadian(double radius, double pitch) { return radius > pitch / 2.0 ? pitch / (2.0 * std::asin(pitch / (2.0 * radius))) : radius; }

Runner runnerOf(const Size& size, const std::vector<Wheel>& wheels) {
    Runner r;
    r.pitch = size.pitch;
    for (const Wheel& w : wheels) r.wheels.push_back({w.x, w.y, pathRadius(size, w), w.outside});
    return r;
}

}  // namespace

namespace detail {

double closeLoop(Runner& runner, std::size_t moved, double dx, double dy, const std::function<double(double)>& target, bool given, double step, const std::string& what, std::string& error) {
    std::vector<Runner::Wheel>& wheels = runner.wheels;
    if (std::hypot(dx, dy) < 1e-9) {
        dx = dy = 0.0;
        for (std::size_t i = 0; i < wheels.size(); ++i)
            if (i != moved) dx += wheels[moved].x - wheels[i].x, dy += wheels[moved].y - wheels[i].y;
    }
    const double far = std::hypot(dx, dy);
    if (far > 1e-9) dx /= far, dy /= far;
    const Runner::Wheel start = wheels[moved];
    const auto length = [&](double t) {
        wheels[moved].x = start.x + dx * t, wheels[moved].y = start.y + dy * t;
        return runnerLength(runner);
    };
    double now = length(0.0), from = 0.0;
    // Too near for it to go round: apart until it does.
    for (int i = 0; i < 400 && now <= 0.0; ++i) now = length(from += 2.0 * step);
    if (now <= 0.0) {
        wheels[moved] = start;
        error = "The " + what + " does not go round these wheels: they touch or stand in the wrong order (counter-clockwise)";
        return 0.0;
    }
    const double wanted = target(now);
    // Out or in along the line until the length fits.
    double low = from, high = from, atLow = now, atHigh = now;
    bool found = std::abs(now - wanted) < 1e-9;
    for (int i = 0; i < 4000 && !found; ++i) {
        const double t = high + step, value = length(t);
        if (value > 0.0 && (value - wanted) * (atHigh - wanted) <= 0.0) { low = high, atLow = atHigh, high = t, found = true; break; }
        if (value > 0.0) high = t, atHigh = value;
        const double u = low - step, less = length(u);
        if (less > 0.0 && (less - wanted) * (atLow - wanted) <= 0.0) { high = low, low = u, atLow = less, found = true; break; }
        if (less > 0.0) low = u, atLow = less;
        if (value <= 0.0 && less <= 0.0) break;
        if (i > 400 && !given) break;
    }
    if (!found) {
        wheels[moved] = start;
        error = "Moving wheel " + std::to_string(moved + 1) + " that way does not close a " + what + " " + number(wanted) + " mm long";
        return 0.0;
    }
    for (int i = 0; i < 100 && high - low > 1e-10; ++i) {
        const double t = (low + high) / 2.0, value = length(t);
        if ((value - wanted) * (atLow - wanted) > 0.0) low = t, atLow = value;
        else high = t;
    }
    length((low + high) / 2.0);
    return wanted;
}

}  // namespace detail

Fitted fit(const Layout& layout) {
    Fitted out;
    out.layout = layout;
    const Size* size = findSize(layout.chain);
    if (size == nullptr) {
        out.problems.push_back("There is no chain " + layout.chain + " in ISO 606");
        return out;
    }
    std::vector<Wheel>& wheels = out.layout.wheels;
    if (wheels.size() < 2 || wheels.front().teeth <= 0 || wheels.front().outside) {
        out.problems.push_back("The chain needs two wheels, the first a sprocket inside it");
        return out;
    }
    for (const Wheel& w : wheels)
        if ((w.teeth > 0 && (w.teeth < 6 || w.teeth > 300)) || (w.teeth <= 0 && w.diameter <= 0.0)) {
            out.problems.push_back("Every wheel needs 6 to 300 teeth or a diameter");
            return out;
        }
    if (size->gall && layout.links % 2) {
        out.problems.push_back("A Gall chain closes only with an even number of links");
        return out;
    }
    if (size->gall) out.layout.strands = 1;
    const double p = size->pitch;
    const std::size_t moved = layout.adjust >= 0 && layout.adjust < static_cast<int>(wheels.size()) ? static_cast<std::size_t>(layout.adjust) : wheels.size() - 1;
    const bool away = wheels.size() == 2 && layout.alongX == 1.0 && layout.alongY == 0.0;
    Runner path = runnerOf(*size, wheels);
    std::string why;
    const double target = closeLoop(path, moved, away ? 0.0 : layout.alongX, away ? 0.0 : layout.alongY,
                                    [&](double now) { return p * (layout.links > 0 ? layout.links : std::max(8, 2 * static_cast<int>(std::lround(now / p / 2.0)))); }, layout.links > 0, p / 2.0, "chain", why);
    if (target <= 0.0) {
        out.problems.push_back(why);
        return out;
    }
    const int links = static_cast<int>(std::lround(target / p));
    wheels[moved].x = path.wheels[moved].x, wheels[moved].y = path.wheels[moved].y;
    out.layout.links = links;
    out.length = target;
    out.runner = runnerOf(*size, wheels);
    out.runner.name = "Chain " + designation(*size, layout.strands);
    out.runner.scale = wheels.front().teeth * p / 360.0;
    Sprocket first;
    first.chain = size->name, first.strands = strandsOf(layout.strands), first.teeth = wheels.front().teeth, first.body = {};
    out.runner.frame = Transform::translation(0.0, 0.0, geometry(first).all / 2.0);
    const std::vector<RunnerPiece> pieces = runnerPieces(out.runner);
    double at = 0.0;
    const double driving = alongPerRadian(out.runner.wheels.front().radius, p);
    for (std::size_t i = 0; i < pieces.size(); ++i) {
        const Wheel& w = wheels[i];
        const double side = w.outside ? -1.0 : 1.0, per = alongPerRadian(out.runner.wheels[i].radius, p);
        at += pieces[i].length;
        // The first pin on the wheel (or that would be): a tooth space stands under it.
        const double pin = std::ceil(at / p - 1e-9) * p;
        out.turns.push_back(w.teeth > 0 ? std::remainder((pieces[i].from + side * (pin - at) / per) * 180.0 / kPi, 360.0 / w.teeth) : 0.0);
        out.ratios.push_back(side * driving / per);
        out.wraps.push_back(pieces[i].turn * 180.0 / kPi);
        out.engaged.push_back(w.teeth > 0 ? static_cast<int>(std::floor(pieces[i].turn / (2.0 * kPi) * w.teeth + 1e-6)) : 0);
        at += pieces[i].arc;
        if (w.teeth > 0 && out.engaged.back() < 3) out.warnings.push_back(wheelName(out.layout, i) + ": only " + std::to_string(out.engaged.back()) + " teeth in the chain, 3 are the least");
        for (std::size_t k = 0; k < i; ++k) {
            const auto reach = [&](const Wheel& each) { return each.teeth > 0 ? pathRadius(*size, each) + size->plate / 2.0 : each.diameter / 2.0; };
            if (std::hypot(w.x - wheels[k].x, w.y - wheels[k].y) < reach(w) + reach(wheels[k])) out.problems.push_back(wheelName(out.layout, k) + " and " + wheelName(out.layout, i) + " are in each other's way");
        }
    }
    // A straight piece may not run through a wheel it does not touch.
    for (std::size_t i = 0; i < pieces.size(); ++i) {
        const RunnerPiece& line = pieces[i];
        for (std::size_t k = 0; k < wheels.size(); ++k) {
            if (k == i || k == (i + wheels.size() - 1) % wheels.size()) continue;
            const double dx = line.x1 - line.x0, dy = line.y1 - line.y0, all = dx * dx + dy * dy;
            const double t = all > 0.0 ? std::clamp(((wheels[k].x - line.x0) * dx + (wheels[k].y - line.y0) * dy) / all, 0.0, 1.0) : 0.0;
            const double reach = (wheels[k].teeth > 0 ? pathRadius(*size, wheels[k]) + size->roller / 2.0 : wheels[k].diameter / 2.0) + size->plate / 2.0;
            if (std::hypot(line.x0 + dx * t - wheels[k].x, line.y0 + dy * t - wheels[k].y) < reach)
                out.problems.push_back("The chain runs into " + wheelName(out.layout, k) + " on its way to " + wheelName(out.layout, i));
        }
    }
    return out;
}

Layout layoutOf(const Rating& r, const WheelBody& small, const WheelBody& large) {
    Layout layout;
    layout.chain = r.chain, layout.strands = r.strands, layout.links = r.links;
    Wheel a, b;
    a.teeth = r.teeth, a.body = small;
    b.teeth = r.driven, b.body = large, b.x = r.centre;
    layout.wheels = {a, b};
    return layout;
}

ConveyorRating rate(const Conveyor& c) {
    ConveyorRating r;
    if (c.length <= 0.0 || c.speed <= 0.0 || c.chains < 1 || c.teeth < 5) {
        r.problems.push_back("The conveyor needs a length, a speed, a chain and 5 teeth at least");
        return r;
    }
    constexpr double g = 9.80665;
    const auto with = [&](const Size& size) {
        ConveyorRating out;
        out.chain = size.name, out.mass = size.mass[0];
        // A roller turns on its bush and rolls on the track; a bush slides.
        out.friction = c.friction > 0.0 ? c.friction : size.rollers == 'B' ? 0.3 : (0.15 * size.bush + 2.0 * 0.5) / size.roller;
        const double run = c.length / 1000.0, rise = c.rise / 1000.0, flat = std::sqrt(std::max(0.0, run * run - rise * rise));
        const double moving = c.chains * size.mass[0] + c.carried;  // round, kg/m
        // Up with the load; what goes round weighs as much down as up. A tenth more for the bends.
        out.pull = 1.1 * g * ((c.load + 2.0 * moving) * flat * out.friction + c.load * rise);
        out.pull = std::max(out.pull, 1.1 * g * 2.0 * moving * flat * out.friction) + g * moving * std::max(0.0, rise);
        out.each = out.pull * c.application / c.chains * (c.chains > 1 ? 1.15 : 1.0);  // not quite shared
        out.safety = out.each > 0.0 ? size.strength[0] * 1000.0 / out.each : 1e6;
        out.pressure = out.each / (size.over * size.pin);
        const double diameter = size.pitch / std::sin(kPi / c.teeth);
        out.speed = c.speed * 60000.0 / (c.teeth * size.pitch);
        out.torque = (out.pull - g * moving * std::max(0.0, rise)) * diameter / 2000.0;
        out.power = out.torque * 2.0 * kPi * out.speed / 60.0 / 1000.0;
        if (out.safety < c.safety) out.problems.push_back("The chain breaks at " + number(out.safety, 1) + " times its pull, " + number(c.safety, 1) + " times is asked for");
        if (out.pressure > 25.0) out.warnings.push_back("The joints are pressed with " + number(out.pressure, 1) + " N/mm², over 25 they wear fast");
        if (c.speed > (size.pitch > 200.0 ? 0.6 : 1.0)) out.warnings.push_back("So fast such a long pitch knocks: take a shorter one or more teeth");
        if (c.teeth < 8) out.warnings.push_back("With " + std::to_string(c.teeth) + " teeth the speed changes by " + number(100.0 * (1.0 - std::cos(kPi / c.teeth)), 1) + " %");
        return out;
    };
    r.problems.push_back("No chain of ISO 1977 with this pitch carries it");
    for (const int force : conveyorForces()) {
        if (c.force > 0 && force != c.force) continue;
        const Size* size = findSize(conveyorName(force, c.rollers, c.pitch));
        if (size == nullptr) {
            if (c.force > 0) r.problems = {"M" + std::to_string(force) + " is not made with a pitch of " + number(c.pitch) + " mm"};
            continue;
        }
        r = with(*size);
        if (r.ok()) break;
    }
    return r;
}

std::string wheelName(const Layout& layout, std::size_t index) {
    if (index >= layout.wheels.size()) return {};
    const Wheel& w = layout.wheels[index];
    if (w.teeth <= 0) return "Idler " + std::to_string(index + 1);
    return (index == 0 ? "Driving sprocket z" : w.outside ? "Outside sprocket z" : "Sprocket z") + std::to_string(w.teeth);
}

// ---- Links and bands --------------------------------------------------------------------------

namespace {

// A link plate from pin to pin, waisted where the maker does so.
Loop plateLoop(double pitch, double height, bool waisted) {
    Loop loop;
    const double r = height / 2.0, w = r * 0.76;
    const auto line = [&](Point2 p) { loop.points.push_back(p), loop.edges.push_back({}); };
    const auto arc = [&](Point2 p, Point2 c, bool ccw) {
        LoopEdge edge;
        edge.isArc = true, edge.center = c, edge.counterClockwise = ccw;
        loop.points.push_back(p), loop.edges.push_back(edge);
    };
    const double hollow = (pitch * pitch / 4.0 + w * w - r * r) / (2.0 * (r - w));  // its radius, touching both ends
    if (!waisted || hollow < r * 0.3) {
        line({0.0, -r}), arc({pitch, -r}, {pitch, 0.0}, true), line({pitch, r}), arc({0.0, r}, {0.0, 0.0}, true);
        return loop;
    }
    const double far = hollow + w, x = pitch / 2.0 * r / (r + hollow), y = far * r / (r + hollow);
    arc({x, -y}, {pitch / 2.0, -far}, false);
    arc({pitch - x, -y}, {pitch, 0.0}, true);
    arc({pitch - x, y}, {pitch / 2.0, far}, false);
    arc({x, y}, {0.0, 0.0}, true);
    return loop;
}

bool waisted(const Size& size) { return size.pitch > 9.0 && !size.conveyor && !(size.gall && size.pitch >= 70.0); }

void plates(Document& part, const Size& size, const std::vector<std::pair<double, double>>& at, double height, const char* name, double hole = 0.0) {
    for (const auto& [from, thick] : at) {
        Sketch sketch = on(from);
        drawLoop(sketch, plateLoop(size.pitch, height, waisted(size)));
        if (hole > 0.0) sketch.circles.push_back({{0.0, 0.0}, hole / 2.0}), sketch.circles.push_back({{size.pitch, 0.0}, hole / 2.0});
        made(part, FeatureType::Extrude, std::move(sketch), {{"depth", thick}}, name);
    }
}

void rods(Document& part, const Size& size, double from, double length, double diameter, const char* name, double hole = 0.0) {
    Sketch sketch = on(from);
    for (const double d : {diameter, hole})
        if (d > 0.0) sketch.circles.push_back({{0.0, 0.0}, d / 2.0}), sketch.circles.push_back({{size.pitch, 0.0}, d / 2.0});
    made(part, FeatureType::Extrude, std::move(sketch), {{"depth", length}}, name);
}

}  // namespace

namespace {

// A link of a Gall chain: its plates stand beside the shoulders of the pins, in turn with those of the next
// link; the outer ones hold the pins, washers on their ends.
Document gallLink(const Size& size, const std::string& name, bool outer, bool connecting) {
    Document part(DocumentType::Part, name);
    const double step = size.innerThick * 1.02, half = size.inner / 2.0;
    std::vector<std::pair<double, double>> where;
    for (int i = outer ? 1 : 0; i < size.gall; i += 2) {
        const double z = half + 0.02 * size.innerThick + i * step;
        where.push_back({z, size.innerThick}), where.push_back({-z - size.innerThick, size.innerThick});
    }
    plates(part, size, where, size.plate, "Plate", outer ? 0.0 : size.pin * 1.04);
    if (outer) {
        const double reach = size.width[0] / 2.0, end = half + 0.02 * size.innerThick + size.gall * step, washer = std::min(2.0, (reach - end) * 0.5);
        rods(part, size, -reach, 2.0 * reach, size.pin, "Journals");
        rods(part, size, -half, size.inner, size.roller, "Pins");
        rods(part, size, end, washer, size.pin * (connecting ? 1.9 : 1.6), "Washers");
        rods(part, size, -end - washer, washer, size.pin * (connecting ? 1.9 : 1.6), "Washers");
    }
    finish(part, "steel", {{"Description", name}, {"Standard", size.standard()}});
    return part;
}

// K attachments: the plates bent over on both sides, their holes over the link's middle.
void attachments(Document& part, const Size& size, double face, int kind) {
    const double p = size.pitch, long_ = std::min(p * 0.9, kind >= 2 ? std::max(p * 0.6, 4.0 * size.attachHole) : 3.0 * size.attachHole), t = size.outerThick;
    const double x0 = (p - long_) / 2.0, x1 = (p + long_) / 2.0, end = size.attachAcross / 2.0 + 1.3 * size.attachHole, h = size.attachHeight;
    for (const double way : {1.0, -1.0}) {
        Sketch upright = on(way > 0 ? face : -face - t);
        closed(upright, {{x0, -h}, {x1, -h}, {x1, 0.0}, {x0, 0.0}});
        made(part, FeatureType::Extrude, std::move(upright), {{"depth", t}}, "Attachment");
        Sketch flat = on(way > 0 ? face : -end);
        closed(flat, {{x0, -h}, {x1, -h}, {x1, -h + t}, {x0, -h + t}});
        made(part, FeatureType::Extrude, std::move(flat), {{"depth", end - face}}, "Attachment");
    }
    Sketch holes;
    holes.plane = SketchPlane::Top, holes.offset = -h + t + 0.5;
    const std::vector<double> at = kind >= 2 ? std::vector<double>{p / 2.0 - long_ / 4.0, p / 2.0 + long_ / 4.0} : std::vector<double>{p / 2.0};
    for (const double x : at)
        for (const double z : {-size.attachAcross / 2.0, size.attachAcross / 2.0}) holes.circles.push_back({{x, -z}, size.attachHole / 2.0});
    made(part, FeatureType::Cut, std::move(holes), {{"depth", t + 1.0}}, "Attachment holes");
}

}  // namespace

Document innerLink(const Size& size, int strands, int attachment) {
    strands = strandsOf(strands);
    if (size.gall) return gallLink(size, "Inner link " + size.name, false, false);
    Document part(DocumentType::Part, "Inner link " + designation(size, strands));
    for (int i = 0; i < strands; ++i) {
        const double z = (i - (strands - 1) / 2.0) * size.transverse, half = size.inner / 2.0;
        plates(part, size, {{z + half, size.innerThick}, {z - half - size.innerThick, size.innerThick}}, size.plate, "Inner plate", size.pin * 1.04);
        rods(part, size, z - half, size.inner, size.roller, "Rollers", size.pin * 1.04);
    }
    if (size.conveyor && size.rollers == 'F') {
        // Its rim on one side.
        rods(part, size, -size.inner / 2.0, size.flangeThick, size.flange, "Flanges", size.pin * 1.04);
    }
    if (size.conveyor && attachment > 0) attachments(part, size, size.inner / 2.0, attachment);
    finish(part, "steel", {{"Description", "Inner link " + designation(size, strands)}, {"Standard", size.standard()}});
    return part;
}

Document outerLink(const Size& size, int strands, bool connecting, int attachment) {
    strands = strandsOf(strands);
    const std::string name = (connecting ? "Connecting link " : "Outer link ") + designation(size, strands);
    if (size.gall) return gallLink(size, name, true, connecting);
    Document part(DocumentType::Part, name);
    const double all = size.width[strands - 1], gap = std::max(0.05, (size.over - size.inner - 2.0 * size.innerThick) / 2.0 + 0.1);
    const double at = size.inner / 2.0 + size.innerThick + gap, low = -(strands - 1) / 2.0 * size.transverse, high = -low;
    std::vector<std::pair<double, double>> where{{high + at, size.outerThick}, {low - at - size.outerThick, size.outerThick}};
    // Between the strands one plate takes the pins.
    for (int i = 0; i + 1 < strands; ++i) {
        const double middle = low + (i + 0.5) * size.transverse, room = size.transverse - 2.0 * at, thick = std::max(0.3, room);
        where.push_back({middle - thick / 2.0, thick});
    }
    plates(part, size, where, size.plate * 0.94, "Outer plate");
    // Pins as long as the standard allows, at least through the plates.
    const double reach = std::max(all / 2.0, high + at + size.outerThick + 0.1);
    rods(part, size, -reach, 2.0 * reach, size.pin, "Pins");
    if (size.conveyor && attachment > 0) attachments(part, size, at, attachment);
    if (connecting && size.conveyor) {
        // Nuts on the pins of one side.
        rods(part, size, high + at + size.outerThick, std::max(1.0, reach - high - at - size.outerThick), size.pin * 1.7, "Nuts");
    } else if (connecting) {
        // The spring clip on the ends of the pins.
        Sketch clip = on(high + at + size.outerThick);
        drawLoop(clip, plateLoop(size.pitch, size.pin * 1.9, false));
        made(part, FeatureType::Extrude, std::move(clip), {{"depth", std::max(0.4, size.outerThick * 0.6)}}, "Spring clip");
    }
    finish(part, "steel", {{"Description", name}, {"Standard", size.standard()}});
    return part;
}

Document crankedLink(const Size& size, int strands) {
    strands = strandsOf(strands);
    const std::string name = "Cranked link " + designation(size, strands);
    Document part(DocumentType::Part, name);
    const double p = size.pitch, h = size.plate * 0.94, half = size.inner / 2.0, all = size.width[strands - 1];
    const double at = half + size.innerThick + std::max(0.05, (size.over - size.inner - 2.0 * size.innerThick) / 2.0 + 0.1);
    // Bent plates: seen from above, each goes out by its own thickness between the pins.
    const double bend0 = p * 0.5 - (at - half) * 0.7, bend1 = p * 0.5 + (at - half) * 0.7;
    for (int i = 0; i < strands; ++i) {
        const double z = (i - (strands - 1) / 2.0) * size.transverse;
        for (const double way : {1.0, -1.0}) {
            Sketch bent;
            bent.plane = SketchPlane::Top, bent.offset = -h / 2.0;
            const auto put = [&](double x, double out) { return Point2{x, -(z + way * out)}; };
            const double t = size.innerThick, u = i + 1 < strands || i > 0 ? std::min(size.outerThick, (size.transverse - 2.0 * at) / 2.0) : size.outerThick;
            const bool last = (way > 0 && i == strands - 1) || (way < 0 && i == 0);
            const double thick = last ? size.outerThick : std::max(0.2, u);
            closed(bent, {put(-h, half), put(bend0, half), put(bend1, at), put(p + h, at), put(p + h, at + thick), put(bend1, at + thick), put(bend0, half + t), put(-h, half + t)});
            made(part, FeatureType::Extrude, std::move(bent), {{"depth", h}}, "Bent plate");
        }
    }
    Sketch outline = on(all / 2.0 + 1.0);
    drawLoop(outline, plateLoop(p, h, false));
    closed(outline, {{-2.0 * h, -h}, {p + 2.0 * h, -h}, {p + 2.0 * h, h}, {-2.0 * h, h}});
    outline.circles.push_back({{0.0, 0.0}, size.pin * 0.52});
    made(part, FeatureType::Cut, std::move(outline), {{"depth", all + 2.0}}, "Outline");
    for (int i = 0; i < strands; ++i) {
        Sketch roller = on((i - (strands - 1) / 2.0) * size.transverse - half);
        roller.circles.push_back({{0.0, 0.0}, size.roller / 2.0});
        roller.circles.push_back({{0.0, 0.0}, size.pin * 0.52});
        made(part, FeatureType::Extrude, std::move(roller), {{"depth", size.inner}}, "Roller");
    }
    Sketch pin = on(-all / 2.0);
    pin.circles.push_back({{p, 0.0}, size.pin / 2.0});
    made(part, FeatureType::Extrude, std::move(pin), {{"depth", all}}, "Pin");
    finish(part, "steel", {{"Description", name}, {"Standard", size.standard()}});
    return part;
}

Document bushPart(const std::string& bush, double shaft) {
    return wheelPart("Taper bush " + bush + " d" + number(shaft), "cast-iron", {{"wheel", kBush}, {"bush", std::atof(bush.c_str())}, {"bore", shaft}});
}

Document idlerPart(const Layout& layout, const Wheel& wheel) { return wheelPart("Idler " + number(wheel.diameter), "steel", idlerParams(layout, wheel)); }

std::vector<Loop> bandLoops(const Runner& runner, double inside, double outside) {
    std::vector<Loop> out;
    const std::vector<RunnerPiece> pieces = runnerPieces(runner);
    for (const double off : {outside, inside}) {
        Loop loop;
        for (const RunnerPiece& piece : pieces) {
            const double far = std::hypot(piece.x1 - piece.x0, piece.y1 - piece.y0), s = far > 0.0 ? (piece.y1 - piece.y0) / far : 0.0, c = far > 0.0 ? (piece.x1 - piece.x0) / far : 1.0;
            loop.points.push_back({piece.x0 + off * s, piece.y0 - off * c}), loop.edges.push_back({});
            if (piece.turn < 1e-6) continue;
            const Runner::Wheel& w = runner.wheels[piece.wheel];
            LoopEdge arc;
            arc.isArc = true, arc.center = {w.x, w.y}, arc.counterClockwise = !w.outside;
            loop.points.push_back({piece.x1 + off * s, piece.y1 - off * c}), loop.edges.push_back(arc);
        }
        out.push_back(std::move(loop));
    }
    return out;
}

Document bandPart(const Fitted& f) {
    const Size* size = findSize(f.layout.chain);
    const int strands = strandsOf(f.layout.strands);
    const std::string name = "Chain " + (size ? designation(*size, strands) : f.layout.chain) + " x " + std::to_string(f.layout.links);
    Document part(DocumentType::Part, name);
    if (size == nullptr || f.runner.wheels.empty()) return part;
    const std::vector<Loop> loops = bandLoops(f.runner, -size->plate / 2.0, size->plate / 2.0);
    const double reach = size->width[strands - 1] / 2.0, half = size->inner / 2.0;
    double from = -reach;
    for (int i = 0; i < strands; ++i) {
        // The plates only: the teeth stay in sight between them.
        const double z = (i - (strands - 1) / 2.0) * size->transverse;
        Sketch sketch = on(from);
        for (const Loop& loop : loops) drawLoop(sketch, loop);
        made(part, FeatureType::Extrude, std::move(sketch), {{"depth", z - half - from}}, "Plates");
        from = z + half;
    }
    Sketch last = on(from);
    for (const Loop& loop : loops) drawLoop(last, loop);
    made(part, FeatureType::Extrude, std::move(last), {{"depth", reach - from}}, "Plates");
    finish(part, "steel", {{"Description", name}, {"Standard", "ISO 606"}, {"Mass kg", number(size->mass[strands - 1] * f.length / 1000.0, 2)}, {"Length mm", number(f.length, 1)}});
    return part;
}

// ---- As an assembly ---------------------------------------------------------------------------

namespace {

// The shaft in a taper bush: the one said, or a usual one.
double bushShaft(const WheelBody& body) {
    const TaperBush* bush = findBush(body.bush);
    return body.bore > 0.0 ? body.bore : bush ? std::floor(bush->bore * 0.8 / 5.0) * 5.0 : 0.0;
}

// The plate behind the wheels with a shaft for each.
Document framePart(const Making& f, double back, double front) {
    Document part(DocumentType::Part, "Frame");
    double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
    for (std::size_t i = 0; i < f.wheels.size(); ++i) {
        const Runner::Wheel& w = f.runner.wheels[i];
        const double r = std::max(20.0, w.radius * 0.5);
        x0 = std::min(x0, w.x - r), x1 = std::max(x1, w.x + r), y0 = std::min(y0, w.y - r), y1 = std::max(y1, w.y + r);
    }
    const double gap = 0.25 * std::min(60.0, f.runner.pitch) + 3.0, thick = std::max(6.0, std::round((x1 - x0) / 60.0));
    Sketch plate = on(back - gap - thick);
    closed(plate, {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}});
    made(part, FeatureType::Extrude, std::move(plate), {{"depth", thick}}, "Plate");
    for (const Making::Wheel& w : f.wheels) {
        const WheelBody body = bodyOf(w.params);
        const TaperBush* bush = findBush(body.bush);
        const double bore = bush ? bushShaft(body) : body.bore;
        if (bore <= 0.0) continue;
        // Shaped bores turn on the round shaft inside them.
        double r = bore / 2.0;
        if (!bush) {
            const Loop hole = gear::shaftLoop(holeOf(body, 10.0));
            for (std::size_t i = 0; i < hole.points.size() && !hole.isCircle; ++i) {
                const Point2 &a = hole.points[i], &b = hole.points[(i + 1) % hole.points.size()];
                r = std::min({r, std::hypot(a.x, a.y), std::hypot((a.x + b.x) / 2.0, (a.y + b.y) / 2.0)});
            }
        }
        Sketch shaft = on(back - gap);
        shaft.circles.push_back({{w.x, w.y}, r});
        made(part, FeatureType::Extrude, std::move(shaft), {{"depth", front - back + 2.0 * gap}}, "Shaft");
    }
    finish(part, "steel", {{"Description", "Frame"}});
    return part;
}

std::string plainName(const std::string& name) {
    std::string out;
    for (std::size_t i = 0; i < name.size(); ++i) {
        if (name.compare(i, 2, "\xC3\x98") == 0) out += 'd', ++i;  // a diameter's sign
        else out += (name[i] == ' ' || name[i] == '/') ? '_' : name[i];
    }
    return out;
}

}  // namespace

namespace detail {

Built assemble(const Making& f, const BuildOptions& o) {
    Built out;
    const auto file = [&](Document part) {
        // Two alike in name but not in shape are told apart by a number.
        const std::string base = plainName(part.name());
        std::string name = base;
        const auto taken = [&] { return std::any_of(out.files.begin(), out.files.end(), [&](const Built::File& each) { return each.name == name; }); };
        for (int n = 2; taken(); ++n) name = base + "_" + std::to_string(n);
        out.files.push_back({name, std::move(part)});
        return static_cast<int>(out.files.size()) - 1;
    };
    const auto add = [&](const std::string& name, int which, const Transform& place, bool fixed = false) -> Component& {
        Component c;
        c.id = o.components + out.components.size() + 1;
        c.name = name;
        c.placement = o.at * place;
        c.fixed = fixed;
        out.components.push_back(std::move(c));
        out.fileOf.push_back(which);
        return out.components.back();
    };
    // The wheels: one part for those alike.
    const auto turned = [&](std::size_t i) { return Transform::rotation(0.0, 0.0, 1.0, f.wheels[i].turn * kPi / 180.0); };
    double back = 0.0, front = 0.0;
    std::vector<int> partOf;
    const bool standing = o.standing.size() == f.wheels.size();
    for (std::size_t i = 0; i < f.wheels.size() && standing; ++i) {
        const Making::Wheel& w = f.wheels[i];
        Component c = o.standing[i];
        const Transform local = o.at.inverse() * c.placement;
        const Transform turn = Transform::rotation(0.0, 0.0, 1.0, w.turn * kPi / 180.0 - std::atan2(local.m[4], local.m[0])) * Transform::translation(-local.m[3], -local.m[7], 0.0);
        c.placement = o.at * Transform::translation(w.x, w.y, 0.0) * turn * local;
        out.stood.push_back(std::move(c));
    }
    std::vector<WheelForm> forms;
    for (std::size_t i = 0; i < f.wheels.size() && !standing; ++i) {
        const Making::Wheel& w = f.wheels[i];
        forms.push_back(wheelForm(w.params));
        const WheelForm& form = forms.back();
        if (!form.error.empty()) {
            out.error = w.name + ": " + form.error;
            return out;
        }
        back = std::min(back, w.z - form.flange - form.body.back), front = std::max(front, w.z + form.width + form.flange + form.body.front);
        int which = -1;
        for (std::size_t k = 0; k < i && which < 0; ++k)
            if (f.wheels[k].params == w.params) which = partOf[k];
        if (which < 0) which = file(chain::wheelPart(w.params));
        partOf.push_back(which);
        add(w.name, which, Transform::translation(w.x, w.y, w.z) * turned(i));
    }
    const std::vector<Component> wheels = standing ? out.stood : out.components;
    // A wheel that turns already keeps its joint.
    const auto jointOf = [&](std::size_t i) -> const Joint* {
        if (!standing) return nullptr;
        for (const Joint& j : o.existing)
            if (j.moving == wheels[i].id) return &j;
        return nullptr;
    };
    const auto baseOf = [&](const Joint* joint) -> std::optional<Component> {
        for (const Component& c : o.others)
            if (joint && c.id == joint->base) {
                for (const Component& w : wheels)
                    if (w.id == c.id) return w;
                return c;
            }
        return std::nullopt;
    };
    // Taper bushes turn with their wheels.
    std::vector<std::pair<std::size_t, std::size_t>> bushes;  // component, wheel
    for (std::size_t i = 0; i < wheels.size() && !standing; ++i) {
        const Making::Wheel& w = f.wheels[i];
        const WheelBody body = bodyOf(w.params);
        const TaperBush* bush = findBush(body.bush);
        if (bush == nullptr) continue;
        Document part = bushPart(bush->name, bushShaft(body));
        int which = -1;
        for (std::size_t k = 0; k < out.files.size(); ++k)
            if (out.files[k].name == plainName(part.name())) which = static_cast<int>(k);
        if (which < 0) which = file(std::move(part));
        bushes.push_back({out.components.size(), i});
        add("Taper bush " + bush->name, which, Transform::translation(w.x, w.y, w.z + forms[i].width + forms[i].flange + forms[i].body.front) * turned(i));
    }
    Component base;
    if (!standing && (o.frame || !o.base)) base = add("Frame", file(framePart(f, back, front)), Transform{}, true);
    else if (const auto under = baseOf(jointOf(0))) base = *under;
    else if (o.base) base = *o.base;
    else {
        out.error = "The wheels need a component they turn on: fix the frame";
        return out;
    }
    const auto coloured = [&](std::uint32_t color) { out.components.back().color = color; };
    if (!standing && base.name == "Frame" && !out.components.empty()) coloured(0xFFB9C3CC);
    Runner runner = f.runner;
    if (f.band) {
        const int which = file(*f.band);
        for (const double z : f.bandAt) {
            const Transform place = Transform::translation(0.0, 0.0, z);
            runner.still.push_back({add(f.band->name(), which, runner.frame * place).id, place});
            coloured(f.bandColor);
        }
    }
    std::vector<int> kinds;
    if (!f.pieces.empty())
        for (const Document& kind : f.kinds) kinds.push_back(file(kind));
    for (const Making::Piece& piece : f.pieces) {
        const Component& carried = add(piece.name, kinds[static_cast<std::size_t>(piece.kind)], runner.frame * runnerPlace(runner, piece.at));
        runner.marks.push_back({carried.id, piece.at});
        coloured(f.colors[static_cast<std::size_t>(piece.kind)]);
    }
    // The path stands in the base's coordinates.
    runner.frame = base.placement.inverse() * o.at * runner.frame;
    const std::array<double, 3> normal{o.at.m[2], o.at.m[6], o.at.m[10]};
    JointId next = o.joints, first = 0;
    double firstWay = 1.0, firstValue = 0.0;
    for (std::size_t i = 0; i < wheels.size(); ++i) {
        const Making::Wheel& w = f.wheels[i];
        const std::array<double, 3> point = o.at.apply({w.x, w.y, 0.0});
        Joint j;
        double way = 1.0, value = 0.0;
        const Joint* had = jointOf(i);
        if (had) {
            if (had->type != Joint::Type::Revolute) {
                out.error = wheels[i].name + " slides on its joint, it has to turn";
                return out;
            }
            if (i > 0 && had->driver != 0 && had->driver != first) {
                out.error = wheels[i].name + " is driven by another joint already: choose it as the first wheel";
                return out;
            }
            const Component under = baseOf(had).value_or(base);
            const std::array<double, 3> own = [&] {
                const auto& d = had->direction;
                const Transform& t = under.placement;
                return std::array<double, 3>{t.m[0] * d[0] + t.m[1] * d[1] + t.m[2] * d[2], t.m[4] * d[0] + t.m[5] * d[1] + t.m[6] * d[2], t.m[8] * d[0] + t.m[9] * d[1] + t.m[10] * d[2]};
            }();
            const double along = own[0] * normal[0] + own[1] * normal[1] + own[2] * normal[2];
            if (std::abs(std::abs(along) - 1.0) > 1e-6) {
                out.error = wheels[i].name + " does not turn about its own axis";
                return out;
            }
            way = along > 0.0 ? 1.0 : -1.0, value = had->value;
            // As it stands, turned back to where its joint is at 0.
            Component still = wheels[i];
            still.placement = Transform::translation(point[0], point[1], point[2]) * Transform::rotation(own[0], own[1], own[2], -value * kPi / 180.0) * Transform::translation(-point[0], -point[1], -point[2]) * still.placement;
            j = makeJoint(Joint::Type::Revolute, under, still, point, own);
            j.id = had->id, j.name = had->name, j.low = had->low, j.high = had->high, j.value = value, j.speed = had->speed;
            j.driver = had->driver, j.ratio = had->ratio, j.offset = had->offset, j.runners = had->runners;
        } else {
            j = makeJoint(Joint::Type::Revolute, base, wheels[i], point, normal);
            j.id = ++next, j.name = wheels[i].name;
            j.low = -1e6, j.high = 1e6;
        }
        if (i == 0) {
            first = j.id, firstWay = way, firstValue = value;
            runner.scale *= way;
            for (Runner::Mark& mark : runner.marks) mark.at -= value * runner.scale;
            if (!had) j.low = f.low, j.high = f.high;
            j.runners.push_back(runner);
        } else {
            j.driver = first;
            j.ratio = w.ratio * way * firstWay;
            j.offset = value - j.ratio * firstValue;
        }
        (had ? out.changed : out.joints).push_back(std::move(j));
    }
    for (const auto& [component, wheel] : bushes) {
        const Making::Wheel& w = f.wheels[wheel];
        Joint j = makeJoint(Joint::Type::Revolute, base, out.components[component], o.at.apply({w.x, w.y, 0.0}), normal);
        j.id = ++next, j.name = out.components[component].name + " " + std::to_string(wheel + 1);
        j.low = -1e6, j.high = 1e6, j.driver = first, j.ratio = w.ratio;
        out.joints.push_back(std::move(j));
    }
    Pose start, round;
    start.name = "Start", start.seconds = 0.0, start.values = {{first, 0.0}};
    double slowest = f.wheels.size() > 1 && std::abs(f.wheels.back().ratio) > 1e-6 ? std::max(1.0, 1.0 / std::abs(f.wheels.back().ratio)) : 1.0;
    if (f.high < 1e5) slowest = f.high / 360.0;
    round.name = f.high < 1e5 ? "End of the run" : "One turn of the driven wheel", round.seconds = 4.0, round.values = {{first, 360.0 * slowest}};
    out.poses = {start, round};
    return out;
}

}  // namespace detail

Built build(const Fitted& f, const BuildOptions& o) {
    const Size* size = findSize(f.layout.chain);
    if (size == nullptr || f.runner.wheels.empty()) {
        Built out;
        out.error = f.problems.empty() ? "There is no chain" : f.problems.front();
        return out;
    }
    const int strands = strandsOf(f.layout.strands);
    Making m;
    m.runner = f.runner;
    for (std::size_t i = 0; i < f.layout.wheels.size(); ++i) {
        const Wheel& w = f.layout.wheels[i];
        Making::Wheel out;
        out.name = wheelName(f.layout, i), out.x = w.x, out.y = w.y, out.turn = f.turns[i], out.ratio = f.ratios[i];
        if (w.teeth > 0) {
            Sprocket s;
            s.chain = size->name, s.strands = strands, s.teeth = w.teeth, s.body = w.body;
            out.params = paramsOf(s);
        } else {
            out.params = idlerParams(f.layout, w);
            out.z = f.runner.frame.m[11] - wheelForm(out.params).width / 2.0;
        }
        m.wheels.push_back(std::move(out));
    }
    if (o.links) {
        m.kinds = {innerLink(*size, strands), outerLink(*size, strands), f.layout.links % 2 ? crankedLink(*size, strands) : outerLink(*size, strands, true)};
        m.colors = {0xFF555B63, 0xFF8B929B, 0xFFD9902F};
        const int every = std::max(1, f.layout.every);
        if (size->conveyor && f.layout.attachment > 0) {
            // On every so many links: on the inner ones, on the outer ones, or both.
            if (every == 1 || (every % 2 == 1 && f.layout.links > every)) m.kinds.push_back(innerLink(*size, strands, f.layout.attachment)), m.kinds.push_back(outerLink(*size, strands, false, f.layout.attachment));
            else m.kinds.push_back(innerLink(*size, strands)), m.kinds.push_back(outerLink(*size, strands, false, f.layout.attachment));
            m.kinds[3].setName(m.kinds[3].name() + " K" + std::to_string(f.layout.attachment)), m.kinds[4].setName(m.kinds[4].name() + " K" + std::to_string(f.layout.attachment));
            m.colors.push_back(0xFF555B63), m.colors.push_back(0xFF8B929B);
        }
        for (int i = 0; i < f.layout.links; ++i) {
            const bool last = i + 1 == f.layout.links;
            const bool holds = size->conveyor && f.layout.attachment > 0 && !last && i % every == every - 1;
            m.pieces.push_back({last ? 2 : holds ? 3 + i % 2 : i % 2, last ? "Closing link" : (i % 2 ? "Outer link " : "Inner link ") + std::to_string(i / 2 + 1), i * size->pitch});
        }
    } else {
        m.band = bandPart(f), m.bandColor = 0xFF6E757D;
    }
    return assemble(m, o);
}

void merge(const Built& built, std::vector<Component>& components, std::vector<Joint>& joints) {
    for (const Component& stood : built.stood)
        for (Component& c : components)
            if (c.id == stood.id) c.placement = stood.placement;
    components.insert(components.end(), built.components.begin(), built.components.end());
    for (const Joint& changed : built.changed)
        for (Joint& j : joints)
            if (j.id == changed.id) j = changed;
    joints.insert(joints.end(), built.joints.begin(), built.joints.end());
}

namespace detail {

std::string standingAt(const Standing& standing, const Transform& frame, double wide, double middle, bool first, double tolerance, Seen& seen) {
    const std::string& name = standing.component.name;
    const Transform local = frame.inverse() * standing.component.placement;
    if (std::abs(std::abs(local.m[10]) - 1.0) > 1e-6) return name + " is not parallel with the first wheel";
    seen.wheel.x = local.m[3], seen.wheel.y = local.m[7];
    seen.middle = local.m[11] + local.m[10] * wide / 2.0;
    if (!first && std::abs(seen.middle - middle) > tolerance) return name + " is " + number(std::abs(seen.middle - middle), 2) + " mm out of line with the first wheel";
    return {};
}

std::string orderRound(std::vector<Seen>& seen) {
    // Round the hull counter-clockwise; one that is inside it presses on the back, between the two it
    // lengthens the way the least.
    const auto cross = [](const Wheel& a, const Wheel& b, const Wheel& c) { return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x); };
    std::vector<Seen> sorted = seen, hull;
    std::sort(sorted.begin(), sorted.end(), [](const Seen& a, const Seen& b) { return a.wheel.x != b.wheel.x ? a.wheel.x < b.wheel.x : a.wheel.y < b.wheel.y; });
    for (int pass = 0; pass < 2; ++pass) {
        const std::size_t low = hull.size();
        for (const Seen& s : sorted) {
            while (hull.size() >= low + 2 && cross(hull[hull.size() - 2].wheel, hull.back().wheel, s.wheel) <= 1e-9) hull.pop_back();
            hull.push_back(s);
        }
        hull.pop_back();
        std::reverse(sorted.begin(), sorted.end());
    }
    for (const Seen& s : seen) {
        if (std::any_of(hull.begin(), hull.end(), [&](const Seen& h) { return h.which == s.which; })) continue;
        std::size_t best = 0;
        double least = 1e300;
        for (std::size_t i = 0; i < hull.size(); ++i) {
            const Wheel &a = hull[i].wheel, &b = hull[(i + 1) % hull.size()].wheel;
            const double more = std::hypot(s.wheel.x - a.x, s.wheel.y - a.y) + std::hypot(b.x - s.wheel.x, b.y - s.wheel.y) - std::hypot(b.x - a.x, b.y - a.y);
            if (more < least) least = more, best = i + 1;
        }
        Seen in = s;
        in.wheel.outside = true;
        hull.insert(hull.begin() + static_cast<std::ptrdiff_t>(best), in);
    }
    const auto driving = std::find_if(hull.begin(), hull.end(), [](const Seen& h) { return h.which == 0; });
    if (driving == hull.end() || driving->wheel.outside) return "The first wheel must stand on the inside";
    std::rotate(hull.begin(), driving, hull.end());
    seen = std::move(hull);
    return {};
}

}  // namespace detail

std::string putInOrder(std::vector<Wheel>& wheels) {
    if (wheels.size() < 3) return {};
    std::vector<Seen> seen;
    for (std::size_t i = 0; i < wheels.size(); ++i) {
        Seen s;
        s.wheel = wheels[i], s.wheel.outside = false, s.which = i;
        seen.push_back(s);
    }
    const std::string why = orderRound(seen);
    if (!why.empty()) return why;
    for (std::size_t i = 0; i < seen.size(); ++i) wheels[i] = seen[i].wheel;
    return {};
}

Found layoutOf(const std::vector<Standing>& wheels) {
    Found out;
    if (wheels.size() < 2) {
        out.error = "Choose two wheels at least, the driving one first";
        return out;
    }
    out.frame = wheels.front().component.placement;
    std::vector<Seen> seen;
    for (std::size_t i = 0; i < wheels.size(); ++i) {
        const auto value = [&](const char* key) {
            const auto it = wheels[i].properties.find(key);
            return it == wheels[i].properties.end() ? std::string() : it->second;
        };
        const std::string& name = wheels[i].component.name;
        const std::string chain = value("Chain");
        const Size* size = findSize(chain);
        if (size == nullptr) {
            out.error = name + " is not a sprocket or an idler of this program";
            return out;
        }
        const int strands = !size->conveyor && chain.size() > 1 && chain[chain.size() - 2] == '-' ? strandsOf(chain.back() - '0') : 1;
        if (i == 0) out.layout.chain = size->name, out.layout.strands = strands;
        else if (out.layout.chain != size->name || out.layout.strands != strands) {
            out.error = name + " is for the chain " + chain + ", the first one for " + designation(*findSize(out.layout.chain), out.layout.strands);
            return out;
        }
        Seen s;
        s.which = i;
        s.wheel.teeth = std::atoi(value("Teeth").c_str());
        s.wheel.diameter = std::atof(value("Idler diameter").c_str());
        if (i == 0 && s.wheel.teeth <= 0) {
            out.error = "The first wheel must be a sprocket inside the chain";
            return out;
        }
        Sprocket sprocket;
        sprocket.chain = out.layout.chain, sprocket.strands = strands, sprocket.teeth = std::max(6, s.wheel.teeth);
        const double wide = s.wheel.teeth > 0 ? geometry(sprocket).all : std::atof(value("Idler width").c_str());
        out.error = standingAt(wheels[i], out.frame, wide, seen.empty() ? 0.0 : seen.front().middle, i == 0, 0.02 * size->pitch, s);
        if (!out.error.empty()) return out;
        seen.push_back(s);
    }
    out.error = orderRound(seen);
    if (!out.error.empty()) return out;
    for (const Seen& s : seen) out.layout.wheels.push_back(s.wheel), out.order.push_back(s.which);
    return out;
}

}  // namespace ctrl3d::core::chain
