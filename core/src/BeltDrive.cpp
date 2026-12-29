#include "ctrl3d/core/BeltDrive.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>

#include "WheelDetail.h"

namespace ctrl3d::core::belt {

using namespace chain::detail;
using chain::BodySizes;
using chain::WheelForm;

const std::vector<Timing>& timings() {
    static const std::vector<int> t5 = {30, 33, 37, 40, 42, 43, 44, 45, 49, 50, 51, 52, 54, 55, 56, 59, 60, 61, 65, 66, 68, 70, 71, 73, 78, 80, 82, 84, 85, 90, 91, 95, 96, 100, 102, 105, 109, 110, 112, 115, 118, 120, 122, 124, 125, 126, 128, 130, 132, 138, 140, 144, 150, 156, 163, 168, 170, 180, 188, 198, 200, 215, 220, 228, 232, 243, 263, 276};
    static const std::vector<int> t10 = {26, 34, 35, 37, 40, 41, 44, 45, 50, 53, 56, 60, 61, 63, 66, 69, 70, 72, 75, 78, 80, 81, 84, 85, 88, 89, 90, 91, 92, 95, 96, 97, 98, 100, 101, 105, 108, 110, 111, 114, 115, 120, 121, 124, 125, 130, 132, 135, 139, 140, 142, 144, 145, 146, 150, 155, 156, 160, 161, 170, 175, 178, 180, 188, 196, 225};
    static const std::vector<int> m3 = {37, 43, 48, 50, 53, 56, 59, 60, 64, 67, 70, 75, 80, 84, 85, 89, 92, 94, 95, 96, 97, 100, 104, 106, 108, 110, 112, 113, 115, 119, 121, 125, 128, 130, 140, 149, 158, 160, 162, 167, 171, 177, 179, 188, 190, 192, 199, 211, 223, 237, 246, 268, 274, 294, 315, 354, 375, 415, 500, 600};
    static const std::vector<int> m5 = {36, 45, 51, 54, 60, 65, 70, 75, 80, 85, 90, 95, 100, 107, 113, 120, 123, 127, 133, 140, 142, 148, 150, 160, 167, 178, 180, 185, 190, 200, 210, 225, 239, 254, 270, 284, 300, 319, 338, 358, 374, 400, 422, 470};
    static const std::vector<int> m8 = {47, 53, 60, 65, 70, 75, 80, 90, 100, 110, 115, 120, 130, 140, 150, 160, 170, 180, 190, 200, 220, 225, 250, 300, 325, 350, 381, 410, 450, 550};
    static const std::vector<int> m14 = {69, 85, 100, 115, 127, 135, 150, 165, 175, 185, 200, 225, 240, 250, 275, 309, 327, 354, 380, 410, 440, 490};
    // pitch, height, tooth, root, flank, pitch line; the pulley's groove deep and wide; N/cm, fall, from;
    // N/cm in the belt, kg/m a cm, least teeth, teeth counted; widths, lengths.
    static const std::vector<Timing> all = {
        {"T2.5", "T", 2.5, 1.3, 0.7, 1.5, 20, 0.26, 1.0, 1.83, 9.0, 0.447, 330, 108, 0.015, 10, 12, {4, 6, 10}, {}},
        {"T5", "T", 5, 2.2, 1.2, 2.65, 20, 0.415, 1.95, 3.32, 21.8, 0.447, 330, 330, 0.024, 10, 12, {6, 10, 16, 25, 32, 50}, t5},
        {"T10", "T", 10, 4.5, 2.5, 5.3, 20, 0.93, 3.4, 6.57, 50.5, 0.474, 250, 650, 0.048, 12, 12, {16, 25, 32, 50, 75, 100}, t10},
        {"T20", "T", 20, 8, 5, 10.15, 20, 1.415, 6, 12.6, 101, 0.417, 100, 1700, 0.084, 15, 12, {32, 50, 75, 100, 150}, {}},
        {"AT5", "AT", 5, 2.7, 1.2, 2.5, 25, 0.615, 1.25, 2.9, 35.2, 0.447, 330, 490, 0.034, 15, 12, {6, 10, 16, 25, 32, 50}, {}},
        {"AT10", "AT", 10, 4.5, 2.5, 5, 25, 0.92, 2.55, 5.8, 73.5, 0.474, 250, 1000, 0.063, 15, 12, {16, 25, 32, 50, 75, 100}, {}},
        {"AT20", "AT", 20, 8, 5, 10, 25, 1.4, 5.1, 11.3, 151, 0.558, 220, 2050, 0.106, 18, 12, {32, 50, 75, 100, 150}, {}},
        {"HTD 3M", "HTD", 3, 2.4, 1.22, 1.74, 0, 0.381, 1.28, 1.9, 21, 0.447, 330, 120, 0.025, 10, 6, {6, 9, 15}, m3},
        {"HTD 5M", "HTD", 5, 3.8, 2.06, 2.98, 0, 0.5715, 2.16, 3.05, 40, 0.447, 330, 330, 0.041, 14, 6, {9, 15, 25}, m5},
        {"HTD 8M", "HTD", 8, 6, 3.36, 4.92, 0, 0.6858, 3.54, 5.15, 71, 0.447, 330, 800, 0.064, 22, 6, {20, 30, 50, 85}, m8},
        {"HTD 14M", "HTD", 14, 10, 6.02, 9, 0, 1.397, 6.2, 9.25, 135, 0.417, 200, 1700, 0.11, 28, 6, {40, 55, 85, 115, 170}, m14},
        {"GT 2M", "GT", 2, 1.52, 0.76, 1.11, 0, 0.254, 0.8, 1.2, 13, 0.447, 330, 80, 0.014, 12, 6, {3, 6, 9}, {}},
        {"GT 3M", "GT", 3, 2.41, 1.14, 1.7, 0, 0.381, 1.2, 1.82, 27, 0.447, 330, 160, 0.026, 16, 6, {6, 9, 15}, m3},
        {"GT 5M", "GT", 5, 3.81, 1.93, 2.88, 0, 0.5715, 2.02, 3.02, 52, 0.447, 330, 430, 0.041, 18, 6, {9, 15, 25}, m5},
        {"GT 8M", "GT", 8, 5.6, 3.4, 4.9, 0, 0.6858, 3.55, 5.15, 92, 0.447, 330, 1000, 0.06, 22, 6, {20, 30, 50, 85}, m8},
        {"MXL", "Imperial", 2.032, 1.14, 0.51, 1.14, 20, 0.254, 0.64, 1.3, 7, 0.447, 330, 42, 0.011, 10, 6, {3.2, 4.8, 6.4}, {}},
        {"XL", "Imperial", 5.08, 2.3, 1.27, 2.57, 25, 0.254, 1.65, 2.85, 11, 0.447, 330, 53, 0.023, 10, 6, {6.4, 7.9, 9.5}, {}},
        {"L", "Imperial", 9.525, 3.6, 1.91, 4.65, 20, 0.381, 2.67, 5.0, 20, 0.447, 330, 96, 0.037, 12, 6, {12.7, 19.1, 25.4}, {}},
        {"H", "Imperial", 12.7, 4.3, 2.29, 6.12, 20, 0.686, 3.05, 6.6, 52, 0.447, 330, 276, 0.059, 14, 6, {19.1, 25.4, 38.1, 50.8, 76.2}, {}},
        {"XH", "Imperial", 22.225, 11.2, 6.35, 12.57, 20, 1.397, 7.14, 13.4, 85, 0.447, 330, 399, 0.146, 22, 6, {50.8, 76.2, 101.6}, {}},
        {"XXH", "Imperial", 31.75, 15.7, 9.53, 19.05, 20, 1.524, 10.31, 20.2, 110, 0.447, 330, 504, 0.195, 22, 6, {50.8, 76.2, 101.6, 127}, {}},
    };
    return all;
}

const std::vector<Vee>& vees() {
    // Kb, K and b: Shigley's table for A to E, 3V, 5V, 8V (SPZ and SPB are 3V and 5V, Z, SPA and SPC lie
    // on the line through the others by their section), turned into N·m and N.
    const double inch = 0.1129848, pound = 4.448222;
    static const std::vector<Vee> all = {
        {"Z", false, 10, 8.5, 6, 2, 7, 12, 8, 80, 34, 50, 30, 0.06, 92 * inch, 424 * pound, 11.1, 400, 2500},
        {"A", false, 13, 11, 8, 2.75, 8.7, 15, 10, 118, 34, 75, 30, 0.105, 220 * inch, 674 * pound, 11.089, 630, 5000},
        {"B", false, 17, 14, 11, 3.5, 10.8, 19, 12.5, 190, 34, 125, 30, 0.17, 576 * inch, 1193 * pound, 10.926, 900, 7100},
        {"C", false, 22, 19, 14, 4.8, 14.3, 25.5, 17, 315, 34, 200, 30, 0.3, 1600 * inch, 2038 * pound, 11.173, 1400, 10000},
        {"D", false, 32, 27, 19, 8.1, 19.9, 37, 24, 475, 36, 355, 30, 0.63, 5680 * inch, 4208 * pound, 11.105, 2800, 12500},
        {"E", false, 38, 32, 23, 9.6, 23.4, 44.5, 29, 600, 36, 500, 30, 0.97, 10850 * inch, 6061 * pound, 11.1, 4500, 12500},
        {"SPZ", true, 9.7, 8.5, 8, 2, 9, 12, 8, 80, 34, 63, 40, 0.07, 230 * inch, 728 * pound, 12.464, 630, 3550},
        {"SPA", true, 12.7, 11, 10, 2.75, 11, 15, 10, 118, 34, 90, 40, 0.12, 497 * inch, 1092 * pound, 12.5, 800, 4500},
        {"SPB", true, 16.3, 14, 13, 3.5, 14, 19, 12.5, 190, 34, 140, 40, 0.2, 1098 * inch, 1654 * pound, 12.593, 1250, 8000},
        {"SPC", true, 22, 19, 18, 4.8, 19, 25.5, 17, 315, 34, 224, 40, 0.37, 2740 * inch, 2628 * pound, 12.61, 2000, 12500},
    };
    return all;
}

const Timing* findTiming(const std::string& name) {
    for (const Timing& each : timings())
        if (each.name == name || (each.family == "HTD" && each.name.substr(4) == name)) return &each;
    return nullptr;
}
const Vee* findVee(const std::string& name) {
    for (const Vee& each : vees())
        if (each.name == name) return &each;
    return nullptr;
}

const std::vector<double>& datumDiameters() {
    static const std::vector<double> all = {50, 56, 63, 71, 75, 80, 85, 90, 95, 100, 106, 112, 118, 125, 132, 140, 150, 160, 170, 180, 200, 212, 224, 236, 250, 265, 280, 300, 315, 335, 355, 375, 400, 425, 450, 475, 500, 530, 560, 600, 630, 670, 710, 750, 800, 900, 1000, 1120, 1250, 1400, 1600, 2000};
    return all;
}
std::vector<double> datumLengths(const Vee& belt) {
    std::vector<double> out;
    for (const double each : {400, 450, 500, 560, 630, 710, 800, 850, 900, 950, 1000, 1060, 1120, 1180, 1250, 1320, 1400, 1500, 1600, 1700, 1800, 1900, 2000, 2120, 2240, 2360, 2500, 2650, 2800, 3000, 3150, 3350, 3550, 3750, 4000, 4250, 4500, 4750, 5000, 5300, 5600, 6000, 6300, 6700, 7100, 7500, 8000, 8500, 9000, 9500, 10000, 10600, 11200, 11800, 12500})
        if (each >= belt.shortest && each <= belt.longest) out.push_back(each);
    return out;
}

// ---- Pulleys ----------------------------------------------------------------------------------

namespace {

double pitchDiameterOf(const Timing& belt, int teeth) { return teeth * belt.pitch / kPi; }

// Half a tooth space of a timing pulley: from its middle outwards to the outside, a space on +X.
struct Space {
    std::vector<Point2> points;  // from the bottom's middle to the outside
    std::vector<LoopEdge> edges;
};
Space spaceOf(const Timing& belt, double tip) {
    Space out;
    const double ra = tip / 2.0, rb = ra - belt.grooveDepth, half = belt.grooveWidth / 2.0;
    const auto put = [&](Point2 p) { out.points.push_back(p), out.edges.push_back({}); };
    put({rb, 0.0});
    if (belt.round()) {
        // Round at the bottom, straight out from there.
        out.edges.back().isArc = true, out.edges.back().center = {rb + half, 0.0}, out.edges.back().counterClockwise = false;
        put({rb + half, half});
    } else {
        const double lean = std::tan(25.0 * kPi / 180.0);  // the groove's flanks stand at 50°
        put({rb, std::max(0.15 * half, half - belt.grooveDepth * lean)});
    }
    put({std::sqrt(std::max(1.0, ra * ra - half * half)), half});
    return out;
}

double rimOf(const Pulley& p, const Vee& v) { return (std::max(1, p.belts) - 1) * v.pitch + 2.0 * v.edge; }

// Turned: the profile of a V-belt pulley, closed at the axis.
Loop grooves(const Pulley& p, const Vee& v, double angle) {
    const double ra = p.diameter / 2.0 + v.above, rb = p.diameter / 2.0 - v.below, width = rimOf(p, v), t = std::tan(angle * kPi / 360.0);
    const double mouth = v.datum / 2.0 + v.above * t, floor = std::max(0.5, v.datum / 2.0 - v.below * t);
    std::vector<Point2> points = {{0.0, 0.0}, {ra, 0.0}};
    for (int i = 0; i < std::max(1, p.belts); ++i) {
        const double z = v.edge + i * v.pitch;
        points.insert(points.end(), {{ra, z - mouth}, {rb, z - floor}, {rb, z + floor}, {ra, z + mouth}});
    }
    points.push_back({ra, width}), points.push_back({0.0, width});
    return polygon(std::move(points));
}

double grooveAngle(const Vee& v, double diameter) { return diameter <= v.steep ? v.steepAngle : 38.0; }

int indexOf(const std::string& name) {
    for (std::size_t i = 0; i < timings().size(); ++i)
        if (&timings()[i] == findTiming(name)) return static_cast<int>(i);
    for (std::size_t i = 0; i < vees().size(); ++i)
        if (vees()[i].name == name) return static_cast<int>(i);
    return -1;
}

}  // namespace

PulleyGeometry geometry(const Pulley& p) {
    PulleyGeometry g;
    double room = 0.0, rim = 0.0;
    if (const Timing* t = findTiming(p.belt)) {
        if (p.teeth < 8 || p.teeth > 400) {
            g.problems.push_back("A pulley has 8 to 400 teeth");
            return g;
        }
        if (p.width <= 0.0) g.problems.push_back("The belt needs a width");
        g.pitchDiameter = pitchDiameterOf(*t, p.teeth);
        g.tip = g.pitchDiameter - 2.0 * t->line;
        g.root = g.tip - 2.0 * t->grooveDepth;
        g.toothed = std::ceil((p.width + std::max(1.0, 0.06 * p.width)) * 2.0) / 2.0;
        if (p.flanges) {
            g.flange = t->pitch <= 3.0 ? 1.0 : t->pitch <= 5.1 ? 1.5 : t->pitch <= 10.0 ? 2.0 : 3.0;
            g.flangeDiameter = std::ceil(g.tip + 2.0 * std::max(1.5, 0.8 * t->height));
        }
        room = p.flanges ? g.flangeDiameter : g.root, rim = g.root - t->grooveDepth;
    } else if (const Vee* v = findVee(p.belt)) {
        if (p.diameter < 2.0 * v->below + 10.0) {
            g.problems.push_back("The datum diameter " + number(p.diameter) + " mm is too small for " + v->name);
            return g;
        }
        g.pitchDiameter = p.diameter, g.tip = p.diameter + 2.0 * v->above, g.root = p.diameter - 2.0 * v->below;
        g.toothed = rimOf(p, *v), g.angle = grooveAngle(*v, p.diameter);
        room = g.tip, rim = g.root - v->below * 0.6;
    } else {
        g.problems.push_back("There is no belt " + p.belt);
        return g;
    }
    const BodySizes b = chain::bodySizes(p.body, g.toothed + 2.0 * g.flange, room, rim, g.problems);
    g.hubDiameter = b.hubDiameter, g.all = g.toothed + 2.0 * g.flange + b.front + b.back, g.shaft = b.shaft;
    return g;
}

std::string designation(const Pulley& p) {
    if (findVee(p.belt) && !findTiming(p.belt)) return "Pulley " + p.belt + "-" + std::to_string(std::max(1, p.belts)) + " dd" + number(p.diameter);
    return "Pulley " + p.belt + "-" + number(p.width) + " z" + std::to_string(p.teeth);
}

std::vector<std::pair<std::string, std::string>> dataRows(const Pulley& p) {
    const PulleyGeometry g = geometry(p);
    if (g.pitchDiameter <= 0.0) return {};
    if (const Timing* t = findTiming(p.belt)) {
        return {{"Belt", t->name + " " + number(p.width) + " mm"},
                {"Teeth z", std::to_string(p.teeth)},
                {"Pitch p", number(t->pitch)},
                {"Pitch diameter d", number(g.pitchDiameter, 3)},
                {"Outside diameter da", number(g.tip, 2)},
                {"Groove depth", number(t->grooveDepth, 2)},
                {"Groove width at da", number(t->grooveWidth, 2)},
                {t->round() ? "Groove radius" : "Groove angle", t->round() ? number(t->grooveWidth / 2.0, 2) : "50°"},
                {"Toothed width", number(g.toothed)}};
    }
    const Vee& v = *findVee(p.belt);
    return {{"V-belt", v.name + " (" + (v.narrow ? "DIN 7753" : "DIN 2215") + ")"},
            {"Grooves ISO 4183", std::to_string(std::max(1, p.belts))},
            {"Datum diameter dd", number(p.diameter)},
            {"Outside diameter da", number(g.tip)},
            {"Datum width bd", number(v.datum)},
            {"Groove angle", number(g.angle) + "° ± 0.5°"},
            {"Over / under dd", number(v.above) + " / " + number(v.below)},
            {"Groove spacing e", number(v.pitch)},
            {"To the face f", number(v.edge)}};
}

std::map<std::string, double> paramsOf(const Pulley& p) {
    std::map<std::string, double> out;
    const Timing* t = findTiming(p.belt);
    // The belts are told by their numbers in the lists, which only grow at their ends.
    out["wheel"] = t ? kTimingPulley : kVeePulley, out["belt"] = indexOf(p.belt);
    if (t) out["teeth"] = p.teeth, out["beltWidth"] = p.width, out["flanges"] = p.flanges ? 1.0 : 0.0;
    else out["diameter"] = p.diameter, out["belts"] = std::max(1, p.belts);
    bodyParams(out, p.body);
    return out;
}

Pulley pulleyOf(const std::map<std::string, double>& p) {
    Pulley out;
    const int index = countOf(p, "belt", -1);
    out.belt.clear();
    if (countOf(p, "wheel") == kTimingPulley) {
        if (index >= 0 && index < static_cast<int>(timings().size())) out.belt = timings()[static_cast<std::size_t>(index)].name;
        out.teeth = countOf(p, "teeth", 24), out.width = valueOf(p, "beltWidth", 15.0), out.flanges = valueOf(p, "flanges", 1.0) != 0.0;
    } else {
        if (index >= 0 && index < static_cast<int>(vees().size())) out.belt = vees()[static_cast<std::size_t>(index)].name;
        out.diameter = valueOf(p, "diameter"), out.belts = std::clamp(countOf(p, "belts", 1), 1, 30);
    }
    out.body = bodyOf(p);
    return out;
}

Loop toothLoop(const Pulley& p) {
    Loop loop;
    const Timing* t = findTiming(p.belt);
    const PulleyGeometry g = geometry(p);
    if (t == nullptr || g.pitchDiameter <= 0.0) return loop;
    const Space s = spaceOf(*t, g.tip);
    const int n = static_cast<int>(s.points.size());
    for (int i = 0; i < p.teeth; ++i) {
        const double a = 2.0 * kPi * i / p.teeth, c = std::cos(a), k = std::sin(a);
        const auto put = [&](Point2 q, double side) { return Point2{q.x * c - side * q.y * k, q.x * k + side * q.y * c}; };
        // In along one side of the space, out along the other, then the tooth's top.
        for (int j = n - 1; j >= 1; --j) {
            LoopEdge edge = s.edges[static_cast<std::size_t>(j - 1)];
            if (edge.isArc) edge.center = put(edge.center, -1.0);
            // The two halves of a round bottom are one arc.
            loop.points.push_back(put(s.points[static_cast<std::size_t>(j)], -1.0)), loop.edges.push_back(edge);
        }
        if (t->round()) loop.edges.back().counterClockwise = false;
        for (int j = 1; j < n; ++j) {
            loop.points.push_back(put(s.points[static_cast<std::size_t>(j)], 1.0));
            loop.edges.push_back(s.edges[static_cast<std::size_t>(j)]);
        }
        loop.edges.back() = {};
        loop.edges.back().isArc = true, loop.edges.back().center = {0.0, 0.0}, loop.edges.back().counterClockwise = true;
    }
    return loop;
}

Document pulleyPart(const Pulley& pulley, const std::string& material) { return wheelPart(designation(pulley), material, paramsOf(pulley)); }

namespace detail {

WheelForm pulleyForm(const std::map<std::string, double>& params) {
    WheelForm form;
    const auto roller = [&] {
        const double width = valueOf(params, "rollerWidth"), diameter = valueOf(params, "diameter");
        if (width <= 0.0 || diameter <= 0.0) {
            form.error = "A roller needs a width and a diameter";
            return;
        }
        form.width = width;
        form.turned.push_back(polygon({{0.0, 0.0}, {diameter / 2.0, 0.0}, {diameter / 2.0, width}, {0.0, width}}));
        bodyForm(form, bodyOf(params), diameter * 0.9, diameter * 0.85);
    };
    if (countOf(params, "wheel") == kRoller) {
        roller();
        return form;
    }
    const Pulley p = pulleyOf(params);
    const PulleyGeometry g = geometry(p);
    if (!g.problems.empty()) {
        form.error = g.problems.front();
        return form;
    }
    form.width = g.toothed;
    const Timing* t = findTiming(p.belt);
    if (t == nullptr) {
        const Vee& v = *findVee(p.belt);
        form.turned.push_back(grooves(p, v, g.angle));
        bodyForm(form, p.body, g.tip, g.root - v.below * 0.6);
        return form;
    }
    form.teeth = p.teeth, form.flange = g.flange;
    const Space s = spaceOf(*t, g.tip);
    const double step = 2.0 * kPi / p.teeth, c = std::cos(step), k = std::sin(step);
    const auto turn = [&](Point2 q) { return Point2{q.x * c - q.y * k, q.x * k + q.y * c}; };
    const auto mirror = [](Point2 q) { return Point2{q.x, -q.y}; };
    form.slice.points.push_back({0.0, 0.0}), form.slice.edges.push_back({});
    const std::size_t n = s.points.size();
    for (std::size_t j = 0; j < n; ++j) form.slice.points.push_back(s.points[j]), form.slice.edges.push_back(s.edges[j]);
    form.slice.edges.back().isArc = true, form.slice.edges.back().center = {0.0, 0.0}, form.slice.edges.back().counterClockwise = true;
    for (std::size_t j = n; j-- > 0;) {
        LoopEdge edge;
        if (j > 0) {
            edge = s.edges[j - 1];
            if (edge.isArc) edge.center = turn(mirror(edge.center));  // as it is: mirrored and run the other way
        }
        form.slice.points.push_back(turn(mirror(s.points[j]))), form.slice.edges.push_back(edge);
    }
    const double past = g.tip / 2.0 + t->pitch;
    form.turned.push_back(polygon({{0.0, 0.0}, {past, 0.0}, {past, g.toothed}, {0.0, g.toothed}}));
    if (g.flange > 0.0) {
        const double rf = g.flangeDiameter / 2.0;
        form.turned.push_back(polygon({{0.0, -g.flange}, {rf, -g.flange}, {rf, 0.0}, {0.0, 0.0}}));
        form.turned.push_back(polygon({{0.0, g.toothed}, {rf, g.toothed}, {rf, g.toothed + g.flange}, {0.0, g.toothed + g.flange}}));
    }
    bodyForm(form, p.body, g.flange > 0.0 ? g.flangeDiameter : g.root, g.root - t->grooveDepth);
    return form;
}

double pulleyPitchDiameter(const std::map<std::string, double>& params) { return countOf(params, "wheel") == kRoller ? 0.0 : geometry(pulleyOf(params)).pitchDiameter; }

std::map<std::string, std::string> pulleyProperties(const std::map<std::string, double>& params) {
    std::map<std::string, std::string> out;
    if (countOf(params, "wheel") == kRoller) {
        out["Description"] = "Roller Ø" + number(valueOf(params, "diameter")) + " x " + number(valueOf(params, "rollerWidth"));
        out["Idler diameter"] = number(valueOf(params, "diameter")), out["Idler width"] = number(valueOf(params, "rollerWidth"));
        if (const std::string shaft = pulleyForm(params).body.shaft; !shaft.empty()) out["Bore"] = shaft;
        return out;
    }
    const Pulley p = pulleyOf(params);
    const PulleyGeometry g = geometry(p);
    out = tableProperties(dataRows(p), "pulley", "Pulley data");
    out["Description"] = designation(p);
    out["Belt"] = p.belt;
    if (findTiming(p.belt)) out["Teeth"] = std::to_string(p.teeth), out["Belt width"] = number(p.width), out["Standard"] = findTiming(p.belt)->family == "Imperial" ? "ISO 5294" : findTiming(p.belt)->round() ? "ISO 13050" : "DIN 7721";
    else out["Datum diameter"] = number(p.diameter), out["Grooves"] = std::to_string(p.belts), out["Standard"] = "ISO 4183";
    out["Rim width"] = number(g.toothed);
    if (!g.shaft.empty()) out["Bore"] = g.shaft;
    return out;
}

}  // namespace detail

// ---- The drive --------------------------------------------------------------------------------

namespace {

// Where the belt's back runs beyond its pitch line, and its inside before it.
double backOf(const Timing& t) { return t.height - t.tooth - t.line; }
double insideOf(const Timing& t) { return t.tooth + t.line; }

double radiusOf(const Layout& l, const chain::Wheel& w) {
    if (const Timing* t = findTiming(l.belt)) return w.teeth > 0 ? pitchDiameterOf(*t, w.teeth) / 2.0 : w.diameter / 2.0 + (w.outside ? backOf(*t) : insideOf(*t));
    const Vee* v = findVee(l.belt);
    return w.diameter / 2.0 + (w.outside && v ? v->above : 0.0);
}

double toothForce(const Timing& t, double speed) { return t.force * std::max(0.1, 1.0 - t.fall * std::log10(1.0 + std::max(0.0, speed) / t.from)); }

void layOut(Rating& r, const Layout& layout) {
    const Fitted f = fit(layout);
    if (!f.problems.empty()) {
        r.problems = f.problems;
        return;
    }
    r.length = f.length, r.centre = f.layout.wheels[1].x, r.wrap = std::min(f.wraps[0], f.wraps[1]);
}

Rating rateTiming(const Drive& d, const Timing& t, double width) {
    Rating r;
    r.belt = t.name, r.width = width;
    const double ratio = d.ratio > 0.0 ? d.ratio : 1.0;
    int z1 = d.teeth, z2 = d.driven;
    if (z1 <= 0 && z2 <= 0) {
        const int small = std::max(20, t.least + (t.least + 1) / 2);
        z1 = ratio >= 1.0 ? small : static_cast<int>(std::lround(small / ratio));
    }
    if (z1 <= 0) z1 = static_cast<int>(std::lround(z2 / ratio));
    if (z2 <= 0) z2 = static_cast<int>(std::lround(z1 * ratio));
    r.teeth = z1, r.driven = z2;
    if (z1 < 8 || z2 < 8 || z1 > 400 || z2 > 400) {
        r.problems.push_back("A pulley has 8 to 400 teeth");
        return r;
    }
    r.ratio = static_cast<double>(z2) / z1;
    r.diameter1 = pitchDiameterOf(t, z1), r.diameter2 = pitchDiameterOf(t, z2);
    Layout layout;
    layout.belt = t.name, layout.width = width, layout.length = d.length;
    chain::Wheel a, b;
    a.teeth = z1, b.teeth = z2, b.x = d.centre > 0.0 ? d.centre : std::max(1.2 * (r.diameter1 + r.diameter2), 0.6 * (r.diameter1 + r.diameter2) + 4.0 * t.pitch);
    layout.wheels = {a, b};
    layOut(r, layout);
    if (!r.problems.empty()) return r;
    r.lengthTeeth = static_cast<int>(std::lround(r.length / t.pitch));
    r.stock = t.lengths.empty() || std::find(t.lengths.begin(), t.lengths.end(), r.lengthTeeth) != t.lengths.end();
    const int small = std::min(z1, z2);
    const double fast = d.speed * std::max(1.0, 1.0 / r.ratio), cm = width / 10.0;
    r.velocity = z1 * t.pitch * d.speed / 60000.0;
    r.engaged = small * r.wrap / 360.0;
    r.mass = t.mass * cm * r.length / 1000.0;
    r.corrected = d.power * d.application;
    if (r.velocity > 0.0) r.pull = 1000.0 * d.power / r.velocity;
    const double most = toothForce(t, fast) * cm * std::min(static_cast<double>(t.counted), std::floor(r.engaged + 1e-6));
    r.power = most * r.velocity / 1000.0;
    r.use = r.power > 0.0 ? r.corrected / r.power : 0.0;
    const double asked = r.pull * d.application, whirl = t.mass * cm * r.velocity * r.velocity;
    // Tight enough that the slack side does not climb: as much as is carried, divided by the two spans.
    r.preload = 0.6 * asked + whirl;
    r.tight = r.preload + asked / 2.0, r.slack = std::max(0.0, r.preload - asked / 2.0);
    r.shaft = 2.0 * r.preload * std::sin(r.wrap * kPi / 360.0);
    r.bendingRate = r.velocity * 1000.0 / r.length * 2.0;
    if (r.use > 1.0) r.problems.push_back("The teeth carry " + number(r.power, 2) + " kW, " + number(r.corrected, 2) + " kW are asked for");
    if (r.tight > t.tension * cm) r.problems.push_back("The belt is pulled with " + number(r.tight, 0) + " N, " + number(t.tension * cm, 0) + " N are allowed");
    if (small < t.least) r.problems.push_back("The smallest pulley of this belt has " + std::to_string(t.least) + " teeth");
    if (width > 1.1 * std::min(r.diameter1, r.diameter2)) r.warnings.push_back("The belt is wider than the small pulley is large: it climbs its flange");
    if (r.engaged < 6.0) r.warnings.push_back("Only " + number(std::floor(r.engaged), 0) + " teeth are in mesh, 6 are wished");
    if (!r.stock) r.warnings.push_back(std::to_string(r.lengthTeeth) + " teeth is not a usual length");
    if (r.velocity > (t.pitch > 9.0 ? 40.0 : 60.0)) r.warnings.push_back("At " + number(r.velocity, 1) + " m/s ask the belt's maker");
    return r;
}

struct VeeLoad {
    double tight = 0.0, slack = 0.0, life = 0.0;
};
// One belt that carries 'pull': its tensions and how long it lives (the belt's fatigue by Shigley).
VeeLoad loadOf(const Vee& v, double pull, double velocity, double wrap, double d1, double d2, double length) {
    VeeLoad out;
    const double whirl = v.mass * velocity * velocity, grip = std::exp(0.5123 * wrap * kPi / 180.0);
    out.tight = whirl + pull * grip / (grip - 1.0), out.slack = out.tight - pull;
    const double t1 = out.tight + v.bending * 1000.0 / d1, t2 = out.tight + v.bending * 1000.0 / d2;
    const double passes = 1.0 / (std::pow(v.durability / t1, -v.exponent) + std::pow(v.durability / t2, -v.exponent));
    out.life = velocity > 0.0 ? passes * length / 1000.0 / velocity / 3600.0 : 0.0;
    return out;
}

double nextDiameter(double wished) {
    double best = datumDiameters().back();
    for (const double each : datumDiameters())
        if (std::abs(each - wished) < std::abs(best - wished)) best = each;
    return best;
}

Rating rateVee(const Drive& d, const Vee& v, int belts, double driving) {
    Rating r;
    r.belt = v.name, r.belts = belts;
    const double ratio = d.ratio > 0.0 ? d.ratio : 1.0;
    double d1 = d.diameter > 0.0 ? d.diameter : driving, d2 = d.drivenDiameter;
    if (d.diameter <= 0.0 && d2 > 0.0) d1 = nextDiameter(d2 / ratio);
    if (d2 <= 0.0) d2 = nextDiameter(d1 * ratio * 0.99);  // the belt creeps by about a hundredth
    r.diameter1 = d1, r.diameter2 = d2, r.ratio = d2 / d1;
    Layout layout;
    layout.belt = v.name, layout.belts = belts, layout.length = d.length;
    chain::Wheel a, b;
    a.diameter = d1, b.diameter = d2, b.x = d.centre > 0.0 ? d.centre : std::max(1.5 * std::max(d1, d2), 0.75 * (d1 + d2));
    layout.wheels = {a, b};
    layOut(r, layout);
    if (!r.problems.empty()) return r;
    const auto usual = datumLengths(v);
    r.stock = std::any_of(usual.begin(), usual.end(), [&](double each) { return std::abs(each - r.length) < 0.01; });
    r.velocity = kPi * d1 * d.speed / 60000.0;
    r.mass = v.mass * r.length / 1000.0 * belts;
    r.corrected = d.power * d.application;
    if (r.velocity > 0.0) r.pull = 1000.0 * d.power / r.velocity;
    // What one belt may pull for the life wanted.
    double low = 0.0, high = v.durability;
    for (int i = 0; i < 60; ++i) {
        const double pull = (low + high) / 2.0;
        (loadOf(v, pull, r.velocity, r.wrap, d1, d2, r.length).life >= d.hours ? low : high) = pull;
    }
    r.power = low * r.velocity / 1000.0 * belts;
    r.use = r.power > 0.0 ? r.corrected / r.power : std::numeric_limits<double>::infinity();
    const VeeLoad one = loadOf(v, r.pull * d.application / belts, r.velocity, r.wrap, d1, d2, r.length);
    r.tight = one.tight * belts, r.slack = one.slack * belts, r.life = std::min(100000.0, one.life);
    r.preload = (r.tight + r.slack) / 2.0 - v.mass * r.velocity * r.velocity * belts;
    r.shaft = 2.0 * r.preload * std::sin(r.wrap * kPi / 360.0);
    r.bendingRate = r.velocity * 1000.0 / r.length * 2.0;
    if (r.use > 1.0) r.problems.push_back(std::to_string(belts) + (belts == 1 ? " belt carries " : " belts carry ") + number(r.power, 2) + " kW, " + number(r.corrected, 2) + " kW are asked for");
    if (std::min(d1, d2) < v.least) r.problems.push_back("The smallest pulley of " + v.name + " is " + number(v.least) + " mm");
    if (r.velocity > v.fastest) r.problems.push_back("The belt runs " + number(r.velocity, 1) + " m/s, " + number(v.fastest) + " m/s is the most");
    if (r.wrap < 120.0) r.warnings.push_back("The belt goes only " + number(r.wrap, 0) + "° round the small pulley, 120° is the least");
    if (!r.stock) r.warnings.push_back(number(r.length) + " mm is not a usual length");
    if (r.bendingRate > (v.narrow ? 100.0 : 60.0)) r.warnings.push_back("The belt bends " + number(r.bendingRate, 0) + " times a second: take a longer one");
    const double reach = d1 + d2;
    if (r.centre < 0.7 * reach || r.centre > 2.0 * reach) r.warnings.push_back("The centre distance is " + number(r.centre, 0) + " mm, " + number(0.7 * reach, 0) + " to " + number(2.0 * reach, 0) + " mm are best");
    return r;
}

// The least of a belt that does it: its narrowest width, or the fewest side by side.
Rating leastTiming(const Drive& d, const Timing& t) {
    if (d.width > 0.0) return rateTiming(d, t, d.width);
    Rating last;
    for (const double width : t.widths) {
        last = rateTiming(d, t, width);
        if (last.ok()) break;
    }
    return last;
}
Rating leastVee(const Drive& d, const Vee& v) {
    // The small pulley from a little over the least size on; a larger one takes fewer belts.
    std::vector<double> drivers;
    const double ratio = d.ratio > 0.0 ? d.ratio : 1.0;
    if (d.diameter > 0.0 || d.drivenDiameter > 0.0) drivers = {0.0};
    else
        for (const double small : datumDiameters())
            if (small >= v.least * 1.1 && small <= v.least * 2.3) drivers.push_back(ratio >= 1.0 ? small : nextDiameter(small / ratio));
    Rating best;
    best.problems = {"No number of belts " + v.name + " carries it"};
    double least = 1e300;
    for (const double driver : drivers)
        for (int belts = std::max(1, d.belts); belts <= (d.belts > 0 ? d.belts : 8); ++belts) {
            const Rating r = rateVee(d, v, belts, driver);
            if (!r.ok()) {
                if (least > 1e299 && (d.belts > 0 || belts == 8 || r.power <= 0.0)) best = r;
                continue;
            }
            // Small and light, not too many.
            const double size = (r.diameter1 + r.diameter2) * ((belts - 1) * v.pitch + 2.0 * v.edge + 60.0) * (belts > 5 ? 1.5 : 1.0) * (1.0 + 4.0 * std::abs(r.ratio / ratio - 1.0));
            if (size < least) least = size, best = r;
            break;
        }
    return best;
}

}  // namespace

std::vector<Rating> choices(const Drive& d) {
    std::vector<Rating> out;
    if (d.timing) {
        for (const Timing& t : timings()) {
            if (!d.belt.empty() ? findTiming(d.belt) != &t : !d.family.empty() && t.family != d.family) continue;
            Rating r = leastTiming(d, t);
            if (r.ok()) out.push_back(std::move(r));
        }
        std::stable_sort(out.begin(), out.end(), [](const Rating& a, const Rating& b) { return a.width * std::max(a.diameter1, a.diameter2) < b.width * std::max(b.diameter1, b.diameter2); });
    } else {
        for (const Vee& v : vees()) {
            if (!d.belt.empty() ? v.name != d.belt : (d.family == "narrow" && !v.narrow) || (d.family == "classical" && v.narrow)) continue;
            Rating r = leastVee(d, v);
            if (r.ok()) out.push_back(std::move(r));
        }
        std::stable_sort(out.begin(), out.end(), [](const Rating& a, const Rating& b) {
            const auto size = [](const Rating& r) { return (r.diameter1 + r.diameter2) * ((r.belts - 1) * findVee(r.belt)->pitch + 2.0 * findVee(r.belt)->edge + 60.0); };
            return size(a) < size(b);
        });
    }
    return out;
}

Rating rate(const Drive& d) {
    Rating none;
    if (d.power < 0.0 || d.speed <= 0.0) {
        none.problems.push_back("The drive needs a power and a speed");
        return none;
    }
    if (!d.belt.empty()) {
        if (const Timing* t = d.timing ? findTiming(d.belt) : nullptr) return leastTiming(d, *t);
        if (const Vee* v = d.timing ? nullptr : findVee(d.belt)) return leastVee(d, *v);
        none.problems.push_back("There is no belt " + d.belt);
        return none;
    }
    const std::vector<Rating> all = choices(d);
    if (!all.empty()) return all.front();
    none.problems.push_back("No belt of these carries it: larger pulleys or a faster shaft help");
    return none;
}

// ---- Round the wheels -------------------------------------------------------------------------

std::string wheelName(const Layout& layout, std::size_t index) {
    if (index >= layout.wheels.size()) return {};
    const chain::Wheel& w = layout.wheels[index];
    const bool vee = findTiming(layout.belt) == nullptr;
    if ((vee && w.outside) || (!vee && w.teeth <= 0)) return "Roller " + std::to_string(index + 1);
    return (index == 0 ? "Driving pulley " : "Pulley ") + (vee ? "dd" + number(w.diameter) : "z" + std::to_string(w.teeth));
}

std::string designation(const Layout& l, double length) {
    if (const Timing* t = findTiming(l.belt)) return "Belt " + t->name + "-" + number(l.width) + " x " + number(length) + " (" + std::to_string(static_cast<int>(std::lround(length / t->pitch))) + " teeth)";
    return "V-belt " + l.belt + " " + number(length);
}

Fitted fit(const Layout& layout) {
    Fitted out;
    out.layout = layout;
    const Timing* t = findTiming(layout.belt);
    const Vee* v = t ? nullptr : findVee(layout.belt);
    std::vector<chain::Wheel>& wheels = out.layout.wheels;
    if (!t && !v) out.problems.push_back("There is no belt " + layout.belt);
    else if (wheels.size() < 2 || wheels.front().outside || (t && wheels.front().teeth <= 0)) out.problems.push_back("The belt needs two wheels, the first a pulley inside it");
    for (const chain::Wheel& w : wheels) {
        if (!out.problems.empty()) break;
        if (t && w.teeth > 0 && w.outside) out.problems.push_back("The belt's back has no teeth: outside it runs on plain rollers");
        else if (w.teeth > 0 && t ? w.teeth < 8 || w.teeth > 400 : w.diameter <= 0.0) out.problems.push_back("Every wheel needs 8 to 400 teeth or a diameter");
    }
    if (!out.problems.empty()) return out;
    const std::size_t moved = layout.adjust >= 0 && layout.adjust < static_cast<int>(wheels.size()) ? static_cast<std::size_t>(layout.adjust) : wheels.size() - 1;
    Runner path;
    for (const chain::Wheel& w : wheels) path.wheels.push_back({w.x, w.y, radiusOf(layout, w), w.outside});
    std::string why;
    const auto target = [&](double now) {
        if (t) {
            if (layout.length > 0.0) return std::round(layout.length) * t->pitch;
            const double teeth = now / t->pitch;
            int best = static_cast<int>(std::lround(teeth));
            // A usual one, when there is one near.
            double least = std::max(6.0, 0.08 * teeth);
            for (const int each : t->lengths)
                if (std::abs(each - teeth) < least) least = std::abs(each - teeth), best = each;
            return best * t->pitch;
        }
        if (layout.length > 0.0) return layout.length;
        double best = std::round(now);
        double least = 0.12 * now;
        for (const double each : datumLengths(*v))
            if (std::abs(each - now) < least) least = std::abs(each - now), best = each;
        return best;
    };
    const double step = t ? t->pitch : std::max(5.0, v->height);
    out.length = closeLoop(path, moved, layout.alongX, layout.alongY, target, layout.length > 0.0, step, "belt", why);
    if (out.length <= 0.0) {
        out.problems.push_back(why);
        return out;
    }
    wheels[moved].x = path.wheels[moved].x, wheels[moved].y = path.wheels[moved].y;
    out.layout.length = t ? out.length / t->pitch : out.length;
    out.runner = path;
    out.runner.name = designation(layout, out.length);
    out.runner.scale = out.runner.wheels.front().radius * kPi / 180.0;
    Pulley first;
    first.belt = layout.belt, first.width = layout.width, first.belts = layout.belts, first.teeth = wheels.front().teeth, first.diameter = wheels.front().diameter;
    out.runner.frame = Transform::translation(0.0, 0.0, geometry(first).toothed / 2.0);
    const std::vector<RunnerPiece> pieces = runnerPieces(out.runner);
    double at = 0.0;
    for (std::size_t i = 0; i < pieces.size(); ++i) {
        const chain::Wheel& w = wheels[i];
        const double side = w.outside ? -1.0 : 1.0, radius = out.runner.wheels[i].radius;
        at += pieces[i].length;
        double turn = 0.0;
        if (t && w.teeth > 0) {
            const double tooth = std::ceil(at / t->pitch - 1e-9) * t->pitch;
            turn = std::remainder((pieces[i].from + (tooth - at) / radius) * 180.0 / kPi, 360.0 / w.teeth);
        }
        out.turns.push_back(turn);
        out.ratios.push_back(side * out.runner.wheels.front().radius / radius);
        out.wraps.push_back(pieces[i].turn * 180.0 / kPi);
        out.engaged.push_back(t && w.teeth > 0 ? static_cast<int>(std::floor(pieces[i].turn / (2.0 * kPi) * w.teeth + 1e-6)) : 0);
        at += pieces[i].arc;
        if (t && w.teeth > 0 && out.engaged.back() < 6) out.warnings.push_back(wheelName(out.layout, i) + ": only " + std::to_string(out.engaged.back()) + " teeth in mesh, 6 are wished");
        if (t && w.teeth > 0 && w.teeth < t->least) out.warnings.push_back(wheelName(out.layout, i) + ": the smallest pulley of " + t->name + " has " + std::to_string(t->least) + " teeth");
    }
    // Nothing in anything else's way: wheels, and the straight pieces of the belt.
    const double back = t ? backOf(*t) : v->above, inside = t ? insideOf(*t) : v->height - v->above;
    const auto reach = [&](std::size_t i) {
        const chain::Wheel& w = wheels[i];
        return w.outside || (t && w.teeth <= 0) ? w.diameter / 2.0 : out.runner.wheels[i].radius + (t ? 0.0 : v->above);
    };
    for (std::size_t i = 0; i < pieces.size(); ++i) {
        for (std::size_t k = 0; k < i; ++k)
            if (std::hypot(wheels[i].x - wheels[k].x, wheels[i].y - wheels[k].y) < reach(i) + reach(k)) out.problems.push_back(wheelName(out.layout, k) + " and " + wheelName(out.layout, i) + " are in each other's way");
        const RunnerPiece& line = pieces[i];
        for (std::size_t k = 0; k < wheels.size(); ++k) {
            if (k == i || k == (i + wheels.size() - 1) % wheels.size()) continue;
            const double dx = line.x1 - line.x0, dy = line.y1 - line.y0, all = dx * dx + dy * dy;
            const double s = all > 0.0 ? std::clamp(((wheels[k].x - line.x0) * dx + (wheels[k].y - line.y0) * dy) / all, 0.0, 1.0) : 0.0;
            if (std::hypot(line.x0 + dx * s - wheels[k].x, line.y0 + dy * s - wheels[k].y) < reach(k) + std::max(back, inside)) out.problems.push_back("The belt runs into " + wheelName(out.layout, k) + " on its way to " + wheelName(out.layout, i));
        }
    }
    return out;
}

Layout layoutOf(const Rating& r, const chain::WheelBody& small, const chain::WheelBody& large) {
    Layout l;
    l.belt = r.belt;
    chain::Wheel a, b;
    if (r.teeth > 0) l.width = r.width, l.length = r.lengthTeeth, a.teeth = r.teeth, b.teeth = r.driven;
    else l.belts = r.belts, l.length = r.length, a.diameter = r.diameter1, b.diameter = r.diameter2;
    a.body = small, b.body = large, b.x = r.centre;
    l.wheels = {a, b};
    return l;
}

// ---- The belt ---------------------------------------------------------------------------------

namespace {

// A tooth of the belt from its root line inwards: x along the belt, y into the loop.
std::vector<std::pair<Point2, LoopEdge>> toothOutline(const Timing& t) {
    const double half = t.root / 2.0;
    std::vector<std::pair<Point2, LoopEdge>> out;
    if (t.round()) {
        LoopEdge arc;
        const double straight = std::max(0.02 * t.tooth, t.tooth - half);
        // Its radius, or less where a tooth is flatter than half round.
        const double h = t.tooth - straight, r = (half * half + h * h) / (2.0 * h);
        arc.isArc = true, arc.center = {0.0, straight + h - r}, arc.counterClockwise = false;
        out = {{{-half, 0.0}, {}}, {{-half, straight}, arc}, {{half, straight}, {}}, {{half, 0.0}, {}}};
    } else {
        const double top = std::max(0.1 * half, half - t.tooth * std::tan(t.flank * kPi / 180.0));
        out = {{{-half, 0.0}, {}}, {{-top, t.tooth}, {}}, {{top, t.tooth}, {}}, {{half, 0.0}, {}}};
    }
    return out;
}

}  // namespace

Document toothPart(const Timing& t, double width) {
    const std::string name = "Belt tooth " + t.name + "-" + number(width);
    Document part(DocumentType::Part, name);
    Loop loop;
    for (const auto& [point, edge] : toothOutline(t)) loop.points.push_back({point.x, point.y + t.line}), loop.edges.push_back(edge);
    std::reverse(loop.points.begin(), loop.points.end());
    // Run the other way each edge belongs to the point it now begins at.
    std::vector<LoopEdge> edges(loop.edges.size());
    const std::size_t n = loop.edges.size();
    for (std::size_t i = 0; i < n; ++i) {
        edges[i] = loop.edges[(2 * n - 2 - i) % n];
        edges[i].counterClockwise = !edges[i].counterClockwise;
        if (edges[i].isArc) edges[i].center.y += t.line;
    }
    loop.edges = edges;
    Sketch sketch = on(-width / 2.0);
    chain::drawLoop(sketch, loop);
    made(part, FeatureType::Extrude, std::move(sketch), {{"depth", width}}, "Tooth");
    finish(part, "rubber", {{"Description", name}});
    return part;
}

Document beltPart(const Fitted& f, bool teeth) {
    const Timing* t = findTiming(f.layout.belt);
    const Vee* v = t ? nullptr : findVee(f.layout.belt);
    const std::string name = designation(f.layout, f.length);
    Document part(DocumentType::Part, name);
    if ((!t && !v) || f.runner.wheels.empty()) return part;
    std::map<std::string, std::string> properties{{"Description", name}, {"Length mm", number(f.length, 1)}};
    if (v) {
        // Its section swept round: the first straight piece starts it, seen along its run.
        const std::vector<RunnerPiece> pieces = runnerPieces(f.runner);
        Sketch path;
        const auto wheel = [&](std::size_t i) { return f.runner.wheels[i]; };
        for (const RunnerPiece& p : pieces) {
            path.lines.push_back({{p.x0, p.y0}, {p.x1, p.y1}});
            if (p.turn < 1e-6) continue;
            const Runner::Wheel w = wheel(p.wheel);
            const double side = w.outside ? -1.0 : 1.0, from = p.from, to = p.from + side * p.turn;
            const Point2 a{w.x + w.radius * std::cos(from), w.y + w.radius * std::sin(from)}, b{w.x + w.radius * std::cos(to), w.y + w.radius * std::sin(to)};
            if (side > 0) path.arcs.push_back({{w.x, w.y}, a, b});
            else path.arcs.push_back({{w.x, w.y}, b, a});
        }
        const RunnerPiece& first = pieces.front();
        const double far = std::hypot(first.x1 - first.x0, first.y1 - first.y0), c = (first.x1 - first.x0) / far, k = (first.y1 - first.y0) / far;
        // Across the run: x along the axis, y outwards.
        SketchFrame across;
        across.origin = {first.x0, first.y0, 0.0};
        across.x = {0.0, 0.0, 1.0}, across.y = {k, -c, 0.0}, across.normal = {c, k, 0.0};
        const double lean = (v->top - v->datum) / 2.0 / v->above, foot = std::max(0.5, v->top / 2.0 - v->height * lean);
        Sketch section;
        section.frame = across;
        closed(section, {{-foot, v->above - v->height}, {foot, v->above - v->height}, {v->top / 2.0, v->above}, {-v->top / 2.0, v->above}});
        Feature drawn, run, sweep;
        drawn.type = run.type = FeatureType::Sketch;
        drawn.sketch = std::move(section), run.sketch = std::move(path);
        sweep.type = FeatureType::Sweep, sweep.name = "Belt";
        sweep.sketches = {part.addFeature(std::move(drawn)), 0};
        sweep.sketches[1] = part.addFeature(std::move(run));
        part.addFeature(std::move(sweep));
        properties["Standard"] = v->narrow ? "DIN 7753" : "DIN 2215", properties["Mass kg"] = number(v->mass * f.length / 1000.0, 2);
        finish(part, "rubber", std::move(properties));
        return part;
    }
    const double width = f.layout.width;
    std::vector<Loop> loops = chain::bandLoops(f.runner, -t->line, backOf(*t));
    if (teeth) {
        // The inside with a tooth at every pitch.
        const std::vector<RunnerPiece> pieces = runnerPieces(f.runner);
        std::vector<double> ends;  // where along the path each straight piece and each arc ends
        std::vector<int> arcs;     // the arc's wheel, or -1
        double at = 0.0;
        for (const RunnerPiece& p : pieces) {
            ends.push_back(at += p.length), arcs.push_back(-1);
            if (p.arc > 0.0) ends.push_back(at += p.arc), arcs.push_back(static_cast<int>(p.wheel));
        }
        const auto inner = [&](double s, double off) {
            const RunnerPoint q = runnerPoint(f.runner, s);
            return Point2{q.x - off * std::sin(q.angle), q.y + off * std::cos(q.angle)};
        };
        const auto pieceAt = [&](double s) {
            for (std::size_t i = 0; i < ends.size(); ++i)
                if (s < ends[i] - 1e-9) return i;
            return ends.size() - 1;
        };
        const auto edgeOn = [&](std::size_t piece) {
            LoopEdge edge;
            if (arcs[piece] >= 0) {
                const Runner::Wheel& w = f.runner.wheels[static_cast<std::size_t>(arcs[piece])];
                edge.isArc = true, edge.center = {w.x, w.y}, edge.counterClockwise = !w.outside;
            }
            return edge;
        };
        Loop loop;
        const int count = static_cast<int>(std::lround(f.length / t->pitch));
        const auto outline = toothOutline(*t);
        for (int i = 0; i < count; ++i) {
            const double s = i * t->pitch;
            const RunnerPoint q = runnerPoint(f.runner, s);
            const double c = std::cos(q.angle), k = std::sin(q.angle);
            const auto place = [&](Point2 p) { return Point2{q.x + p.x * c - (p.y + t->line) * k, q.y + p.x * k + (p.y + t->line) * c}; };
            // Its foot stands on the belt, wherever that bends.
            const double half = t->root / 2.0;
            const auto wrap = [&](double x) { return std::fmod(x + f.length, f.length); };
            for (std::size_t j = 0; j < outline.size(); ++j) {
                LoopEdge edge = outline[j].second;
                if (edge.isArc) edge.center = place(edge.center);
                const Point2 p = j == 0 ? inner(wrap(s - half), t->line) : j + 1 == outline.size() ? inner(wrap(s + half), t->line) : place(outline[j].first);
                if (j + 1 < outline.size()) loop.points.push_back(p), loop.edges.push_back(edge);
                else {
                    // On to the next tooth along the belt, over the ends of its pieces.
                    double from = wrap(s + half);
                    double left = t->pitch - t->root;
                    Point2 begin = p;
                    for (int guard = 0; guard < 8; ++guard) {
                        const std::size_t piece = pieceAt(from);
                        loop.points.push_back(begin), loop.edges.push_back(edgeOn(piece));
                        const double rest = ends[piece] - from;
                        if (rest >= left - 1e-7) break;
                        left -= rest, from = wrap(ends[piece]), begin = inner(from, t->line);
                    }
                }
            }
        }
        loops[1] = std::move(loop);
    }
    Sketch sketch = on(-width / 2.0);
    for (const Loop& loop : loops) chain::drawLoop(sketch, loop);
    made(part, FeatureType::Extrude, std::move(sketch), {{"depth", width}}, "Belt");
    properties["Teeth"] = std::to_string(static_cast<int>(std::lround(f.length / t->pitch)));
    properties["Mass kg"] = number(t->mass * width / 10.0 * f.length / 1000.0, 3);
    finish(part, "rubber", std::move(properties));
    return part;
}

chain::Built build(const Fitted& f, const chain::BuildOptions& o) {
    const Timing* t = findTiming(f.layout.belt);
    const Vee* v = t ? nullptr : findVee(f.layout.belt);
    if ((!t && !v) || f.runner.wheels.empty()) {
        chain::Built out;
        out.error = f.problems.empty() ? "There is no belt" : f.problems.front();
        return out;
    }
    Making m;
    m.runner = f.runner;
    const double middle = f.runner.frame.m[11];
    for (std::size_t i = 0; i < f.layout.wheels.size(); ++i) {
        const chain::Wheel& w = f.layout.wheels[i];
        Making::Wheel out;
        out.name = wheelName(f.layout, i), out.x = w.x, out.y = w.y, out.turn = f.turns[i], out.ratio = f.ratios[i];
        if (t ? w.teeth <= 0 : w.outside) {
            const double wide = std::ceil(2.0 * middle + (t ? 4.0 : 2.0));
            out.params = {{"wheel", kRoller}, {"diameter", w.diameter}, {"rollerWidth", wide}};
            bodyParams(out.params, w.body);
            out.z = middle - wide / 2.0;
        } else {
            Pulley p;
            p.belt = f.layout.belt, p.teeth = w.teeth, p.diameter = w.diameter, p.width = f.layout.width, p.belts = f.layout.belts, p.body = w.body;
            // Flanges on the smaller of two; of more, on the first and every other one.
            if (t) p.flanges = f.layout.wheels.size() == 2 ? w.teeth <= f.layout.wheels[1 - i].teeth && (i == 0 || w.teeth != f.layout.wheels[0].teeth) : i % 2 == 0;
            out.params = paramsOf(p);
        }
        m.wheels.push_back(std::move(out));
    }
    m.band = beltPart(f, !o.links), m.bandColor = 0xFF26282B;
    if (v) {
        m.bandAt.clear();
        const int belts = std::max(1, f.layout.belts);
        for (int i = 0; i < belts; ++i) m.bandAt.push_back((i - (belts - 1) / 2.0) * v->pitch);
    } else if (o.links) {
        m.kinds = {toothPart(*t, f.layout.width)}, m.colors = {0xFF3A3D42};
        const int count = static_cast<int>(std::lround(f.length / t->pitch));
        for (int i = 0; i < count; ++i) m.pieces.push_back({0, "Tooth " + std::to_string(i + 1), i * t->pitch});
    }
    return assemble(m, o);
}

Found layoutOf(const std::vector<chain::Standing>& wheels) {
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
        Seen s;
        s.which = i;
        const std::string belt = value("Belt");
        if (belt.empty() && value("Idler diameter").empty()) {
            out.error = name + " is not a pulley or a roller of this program";
            return out;
        }
        if (i == 0 && belt.empty()) {
            out.error = "The first wheel must be a pulley inside the belt";
            return out;
        }
        if (i == 0) out.layout.belt = belt, out.layout.width = std::max(1.0, std::atof(value("Belt width").c_str())), out.layout.belts = std::max(1, std::atoi(value("Grooves").c_str()));
        else if (!belt.empty() && belt != out.layout.belt) {
            out.error = name + " is for the belt " + belt + ", the first one for " + out.layout.belt;
            return out;
        }
        s.wheel.teeth = findTiming(belt) ? std::atoi(value("Teeth").c_str()) : 0;
        s.wheel.diameter = std::atof(value(belt.empty() ? "Idler diameter" : "Datum diameter").c_str());
        const double wide = std::atof(value(belt.empty() ? "Idler width" : "Rim width").c_str());
        out.error = standingAt(wheels[i], out.frame, wide, seen.empty() ? 0.0 : seen.front().middle, i == 0, belt.empty() ? wide * 0.5 : 1.0, s);
        if (!out.error.empty()) return out;
        seen.push_back(s);
    }
    out.error = orderRound(seen);
    if (!out.error.empty()) return out;
    for (const Seen& s : seen) out.layout.wheels.push_back(s.wheel), out.order.push_back(s.which);
    return out;
}

}  // namespace ctrl3d::core::belt
