#include "ctrl3d/core/LiftChain.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>

#include "WheelDetail.h"

namespace ctrl3d::core::lift {

using namespace chain::detail;

const std::vector<Leaf>& leaves() {
    static const std::vector<Leaf> all = [] {
        std::vector<Leaf> out;
        struct Heavy {
            const char* name;
            double pitch, height, thick, pin;
            double strength[7];
        };
        // Lacings 2x2, 2x3, 3x4, 4x4, 4x6, 6x6, 8x8.
        static const int lacing[7][2] = {{2, 2}, {2, 3}, {3, 4}, {4, 4}, {4, 6}, {6, 6}, {8, 8}};
        static const Heavy heavy[] = {
            {"08", 12.7, 12.07, 2.08, 5.09, {22.2, 22.2, 33.4, 44.5, 44.5, 66.7, 89.0}},
            {"10", 15.875, 15.09, 2.48, 5.96, {33.4, 33.4, 48.9, 66.7, 66.7, 100.1, 133.4}},
            {"12", 19.05, 18.11, 3.3, 7.94, {48.9, 48.9, 75.6, 97.9, 97.9, 146.8, 195.7}},
            {"16", 25.4, 24.13, 4.09, 9.54, {84.5, 84.5, 129.0, 169.0, 169.0, 253.6, 338.1}},
            {"20", 31.75, 30.18, 4.9, 11.11, {115.6, 115.6, 182.4, 231.3, 231.3, 347.0, 462.6}},
            {"24", 38.1, 36.2, 5.77, 12.71, {151.2, 151.2, 244.7, 302.5, 302.5, 453.7, 605.0}},
            {"28", 44.45, 42.24, 6.6, 14.29, {191.3, 191.3, 315.8, 382.6, 382.6, 578.3, 765.1}},
            {"32", 50.8, 48.26, 7.52, 17.46, {289.1, 289.1, 440.4, 578.3, 578.3, 857.4, 1156.5}},
        };
        for (const Heavy& h : heavy)
            for (int i = 0; i < 7; ++i) out.push_back({std::string("LH") + h.name + std::to_string(lacing[i][0]) + std::to_string(lacing[i][1]), false, h.pitch, h.height, h.thick, h.pin, lacing[i][0], lacing[i][1], h.strength[i]});
        static const Heavy light[] = {
            {"08", 12.7, 10.92, 1.55, 4.45, {18, 36, 54}},   {"10", 15.875, 13.72, 1.65, 5.08, {22, 44, 66}},   {"12", 19.05, 16.13, 1.9, 5.72, {29, 58, 87}},
            {"16", 25.4, 21.08, 3.2, 8.28, {60, 120, 180}},  {"20", 31.75, 26.42, 3.7, 10.19, {95, 190, 285}},  {"24", 38.1, 33.4, 5.2, 14.63, {170, 340, 510}},
            {"28", 44.45, 37.08, 6.45, 15.9, {200, 400, 600}}, {"32", 50.8, 42.29, 6.45, 17.81, {260, 520, 780}}, {"40", 63.5, 52.96, 8.25, 22.89, {360, 720, 1080}},
            {"48", 76.2, 63.88, 10.3, 29.24, {560, 1120, 1680}},
        };
        for (const Heavy& h : light)
            for (int i = 0; i < 3; ++i) out.push_back({std::string("LL") + h.name + std::to_string(2 * i + 2) + std::to_string(2 * i + 2), true, h.pitch, h.height, h.thick, h.pin, 2 * i + 2, 2 * i + 2, h.strength[i]});
        return out;
    }();
    return all;
}

const Leaf* findLeaf(const std::string& name) {
    std::string wanted = name;
    if (name.rfind("BL", 0) == 0 && name.size() >= 5) {
        // BL644 is LH1244: its first number the pitch in eighths of an inch.
        const int eighths = std::atoi(name.substr(2, name.size() - 4).c_str());
        char text[16];
        std::snprintf(text, sizeof text, "LH%02d", eighths * 2);
        wanted = text + name.substr(name.size() - 2);
    }
    for (const Leaf& each : leaves())
        if (each.name == wanted) return &each;
    return nullptr;
}

double Leaf::mass() const {
    const double plate = (pitch * height + kPi / 4.0 * height * height - 2.0 * kPi / 4.0 * pin * pin) * thick;
    return ((outer + inner) / 2.0 * plate + kPi / 4.0 * pin * pin * width()) * 7.85e-6 * 1000.0 / pitch;
}

namespace {

int linksOf(const Lift& l, double pitch, double radius) { return 2 * static_cast<int>(std::lround((l.left + l.right + kPi * radius) / pitch / 2.0)) + 1; }

Rating rateGall(const Lift& l, const chain::Size& chain) {
    Rating out;
    out.chain = chain.name, out.mass = chain.mass[0], out.teeth = l.teeth > 0 ? l.teeth : 12;
    if (out.teeth < 6 || out.teeth > 300) {
        out.problems.push_back("A sprocket has 6 to 300 teeth");
        return out;
    }
    out.sheave = chain.pitch / std::sin(kPi / out.teeth);
    out.safety = l.load > 0.0 ? chain.strength[0] * 1000.0 / l.load : 1e6;
    out.pressure = l.load / chain.bearing(1);
    out.links = linksOf(l, chain.pitch, out.sheave / 2.0);
    out.travel = std::max(0.0, std::min(l.left, l.right) - chain.pitch);
    if (out.safety < l.safety) out.problems.push_back("The chain breaks at " + number(out.safety, 1) + " times the load, " + number(l.safety, 1) + " times is asked for");
    out.warnings.push_back("Gall chains run no faster than 0.3 m/s: their plates turn on small journals");
    return out;
}

}  // namespace

chain::Sprocket sprocketOf(const Lift& l, const Rating& r) {
    chain::Sprocket s;
    s.chain = r.chain, s.teeth = r.teeth, s.body = l.body;
    return s;
}

Rating rate(const Lift& l) {
    if (const chain::Size* size = chain::findSize(l.chain); size && size->gall) return rateGall(l, *size);
    if (l.gall && l.chain.empty()) {
        for (const chain::Size& each : chain::gallSizes())
            if (const Rating one = rateGall(l, each); one.ok() || &each == &chain::gallSizes().back()) return one;
    }
    Rating r;
    const auto with = [&](const Leaf& chain) {
        Rating out;
        out.chain = chain.name, out.mass = chain.mass();
        out.sheave = l.sheave > 0.0 ? l.sheave : std::ceil(5.0 * chain.pitch);
        out.safety = l.load > 0.0 ? chain.strength * 1000.0 / l.load : 1e6;
        out.pressure = l.load / (chain.pin * std::min(chain.outer, chain.inner) * chain.thick);
        const double radius = (out.sheave + chain.height) / 2.0;
        out.links = linksOf(l, chain.pitch, radius);
        out.travel = std::max(0.0, std::min(l.left, l.right) - chain.pitch);
        if (out.safety < l.safety) out.problems.push_back("The chain breaks at " + number(out.safety, 1) + " times the load, " + number(l.safety, 1) + " times is asked for");
        if (out.sheave < 5.0 * chain.pitch - 0.01) out.warnings.push_back("The sheave is smaller than five pitches, " + number(5.0 * chain.pitch, 0) + " mm: the chain wears fast");
        if (chain.light) out.warnings.push_back("The light chains are for a balanced weight; for hoists and forks take the heavy ones");
        return out;
    };
    if (!l.chain.empty()) {
        const Leaf* chain = findLeaf(l.chain);
        if (chain) return with(*chain);
        r.problems.push_back("There is no leaf chain " + l.chain + " in ISO 4347");
        return r;
    }
    r.problems.push_back("No leaf chain carries it");
    double least = 1e300;
    for (const Leaf& each : leaves()) {
        if (each.light != l.light) continue;
        const Rating one = with(each);
        if (one.ok() && one.mass < least) least = one.mass, r = one;
    }
    return r;
}

namespace {

// The plates across the chain, an outer link's at both ends: groups of inner ones between them.
std::vector<bool> lacing(const Leaf& c) {
    std::vector<bool> out;  // true: an outer link's plate
    const int groups = c.outer % 2 ? c.outer - 1 : std::max(1, c.outer / 2);
    for (int i = 0; i < groups; ++i) {
        if (i == 0) out.push_back(true);
        for (int k = 0; k < c.inner / groups + (i < c.inner % groups ? 1 : 0); ++k) out.push_back(false);
        const int between = i + 1 == groups ? 1 : (c.outer - 2) / (groups - 1);
        for (int k = 0; k < between; ++k) out.push_back(true);
    }
    return out;
}

Document link(const Leaf& c, bool outer) {
    const std::string name = (outer ? "Outer link " : "Inner link ") + c.name;
    Document part(DocumentType::Part, name);
    const std::vector<bool> row = lacing(c);
    const double step = c.thick * 1.02, low = -static_cast<double>(row.size()) * step / 2.0, r = c.height / 2.0;
    for (std::size_t i = 0; i < row.size(); ++i) {
        if (row[i] != outer) continue;
        Sketch sketch = on(low + static_cast<double>(i) * step);
        sketch.lines.push_back({{0.0, -r}, {c.pitch, -r}}), sketch.lines.push_back({{c.pitch, r}, {0.0, r}});
        sketch.arcs.push_back({{c.pitch, 0.0}, {c.pitch, -r}, {c.pitch, r}}), sketch.arcs.push_back({{0.0, 0.0}, {0.0, r}, {0.0, -r}});
        if (!outer)
            for (const double x : {0.0, c.pitch}) sketch.circles.push_back({{x, 0.0}, c.pin * 0.52});
        made(part, FeatureType::Extrude, std::move(sketch), {{"depth", c.thick}}, "Plate");
    }
    if (outer) {
        Sketch pins = on(-c.width() / 2.0);
        for (const double x : {0.0, c.pitch}) pins.circles.push_back({{x, 0.0}, c.pin / 2.0});
        made(part, FeatureType::Extrude, std::move(pins), {{"depth", c.width()}}, "Pins");
    }
    finish(part, "steel", {{"Description", name}, {"Standard", "ISO 4347"}});
    return part;
}

std::map<std::string, double> sheaveParams(const Leaf& c, double diameter, const chain::WheelBody& body) {
    std::map<std::string, double> p{{"wheel", kSheave}, {"diameter", diameter}, {"grooveWidth", std::ceil(c.width() * 1.05 + 1.0)}, {"rimHeight", std::ceil(c.height * 0.9)}, {"rim", std::ceil(std::max(4.0, c.pitch * 0.25))}};
    bodyParams(p, body);
    return p;
}

}  // namespace

Document innerLink(const Leaf& chain) { return link(chain, false); }
Document outerLink(const Leaf& chain) { return link(chain, true); }

Document sheavePart(const Leaf& c, double diameter, const chain::WheelBody& body) {
    const auto params = sheaveParams(c, diameter, body);
    return wheelPart(chain::wheelProperties(params).at("Description"), "steel", params);
}

chain::Built build(const Lift& l, const chain::BuildOptions& o) {
    chain::Built out;
    const Rating r = rate(l);
    const Leaf* c = findLeaf(r.chain);
    const chain::Size* gall = chain::findSize(r.chain);
    if ((c == nullptr && (gall == nullptr || !gall->gall)) || r.sheave <= 0.0) {
        out.error = r.problems.empty() ? "There is no chain" : r.problems.front();
        return out;
    }
    const double radius = c ? (r.sheave + c->height) / 2.0 : r.sheave / 2.0, pitch = c ? c->pitch : gall->pitch;
    Making m;
    // Round the sheave on top and one below that is not there: the chain never comes to it.
    const double below = (l.left + l.right) * 1.5 + 4.0 * radius;
    m.runner.pitch = pitch;
    m.runner.wheels = {{0.0, 0.0, radius, false}, {0.0, -below, radius, false}};
    m.runner.name = (c ? "Leaf chain " : "Gall chain ") + r.chain;
    // Along the path the wheel's own edge moves with the pins.
    const double along = pitch / (2.0 * std::asin(std::min(1.0, pitch / (2.0 * radius))));
    m.runner.scale = along * kPi / 180.0;
    Making::Wheel sheave;
    sheave.name = c ? "Sheave" : "Sprocket", sheave.params = c ? sheaveParams(*c, r.sheave, l.body) : chain::paramsOf(sprocketOf(l, r)), sheave.ratio = 1.0;
    const chain::WheelForm form = chain::wheelForm(sheave.params);
    if (!form.error.empty()) {
        out.error = form.error;
        return out;
    }
    m.runner.frame = Transform::translation(0.0, 0.0, form.width / 2.0);
    m.kinds = c ? std::vector<Document>{innerLink(*c), outerLink(*c)} : std::vector<Document>{chain::innerLink(*gall, 1), chain::outerLink(*gall, 1)}, m.colors = {0xFF555B63, 0xFF8B929B};
    // Up on the right, over, down on the left: the path begins at the lower wheel's side.
    const std::vector<RunnerPiece> pieces = runnerPieces(m.runner);
    const double top = pieces[0].length, begin = top - l.right;
    // A tooth space under the first pin on the sprocket.
    if (!c) sheave.turn = std::remainder((pieces[0].from + (begin + std::ceil((top - begin) / pitch - 1e-9) * pitch - top) / along) * 180.0 / kPi, 360.0 / r.teeth);
    m.wheels = {sheave};
    for (int i = 0; i < r.links; ++i) m.pieces.push_back({i % 2 ? 0 : 1, (i % 2 ? "Inner link " : "Outer link ") + std::to_string(i / 2 + 1), begin + i * pitch});
    m.low = -r.travel / m.runner.scale, m.high = r.travel / m.runner.scale;
    return assemble(m, o);
}

}  // namespace ctrl3d::core::lift
