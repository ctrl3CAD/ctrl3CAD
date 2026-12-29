// Springs (EN 13906, DIN EN 16984), gas springs of a lid, shock absorbers, pneumatic cylinders by their
// force, buckling, time and air, and what holds a workpiece: grippers and suction cups.

#include "StudyMachine.h"

namespace ctrl3d::core::machine {

namespace {

JointModel modelOf(const char* name, std::vector<JointPart> made, std::vector<JointView> views) {
    JointModel out;
    out.name = name, out.parts = std::move(made), out.views = std::move(views), out.small = true;
    out.views.push_back(JointView{"isometric"});
    return out;
}
JointDimension upright(std::vector<std::array<double, 2>> xy, bool before = false, int row = 0) {
    JointDimension d;
    for (const auto& p : xy) d.points.push_back({p[0], p[1], 0.0});
    d.vertical = true, d.before = before, d.row = row;
    return d;
}

// --- Compression spring ----------------------------------------------------------------------

struct Wire {
    const char* name;
    double G, E, rho;
    double base, fall, most;  // tensile strength: base - fall lg d, for up to 'most' mm
    double rest, range;       // of it: what twist may reach at rest, how far it may swing for ever
};
const std::vector<Wire>& wires() {
    static const std::vector<Wire> all = {{"EN 10270-1 SM", 81500, 206000, 7.85, 1980, 740, 20, 0.50, 0.19}, {"EN 10270-1 SH", 81500, 206000, 7.85, 2220, 820, 20, 0.50, 0.19},
                                          {"EN 10270-1 DH", 81500, 206000, 7.85, 2220, 820, 20, 0.50, 0.21}, {"EN 10270-2 VDSiCr", 79500, 206000, 7.85, 2080, 260, 10, 0.50, 0.24},
                                          {"EN 10270-3 1.4310", 73000, 190000, 7.9, 1920, 630, 10, 0.50, 0.14}, {"EN 10270-3 1.4568", 78000, 200000, 7.9, 2050, 580, 10, 0.50, 0.17}};
    return all;
}

class SpringStudy : public MachineStudy {
public:
    SpringStudy() : MachineStudy("compression_spring", FIELD("Compression spring"),
                                 "Cold coiled compression spring of round wire by EN 13906-1: rate, forces at two lengths, twist at rest and swinging, solid length and the gap left, buckling, natural frequency. 'design' finds wire, diameter and coils for the two forces wanted. The model is the spring at both lengths.") {}
    std::string wire = "EN 10270-1 SH";
    double d = 2.0, D = 16, n = 8.5, free = 55, first = 45, second = 32, wanted1 = 0, wanted2 = 0, outside = 0, cycles = 10000;
    int ends = 1;
    bool peened = false;
    const Wire& row() const {
        for (const Wire& each : wires()) {
            if (wire == each.name) return each;
        }
        return wires()[1];
    }
    std::vector<SteelField> fields() override {
        std::vector<std::string> names;
        for (const Wire& each : wires()) names.push_back(each.name);
        return Form()
            .group(FIELD("Spring"))
            .text("wire", FIELD("Wire"), wire, names)
            .number("wire_diameter", FIELD("Diameter of the wire"), d, "mm", 0.1, 20, 2)
            .number("mean_diameter", FIELD("Mean diameter of the coils"), D, "mm", 0.5, 300, 2)
            .number("coils", FIELD("Active coils"), n, "", 2, 60, 1)
            .number("free_length", FIELD("Length without load"), free, "mm", 1, 2000, 1)
            .group(FIELD("At work"))
            .number("length_1", FIELD("Length when preloaded"), first, "mm", 1, 2000, 1)
            .number("length_2", FIELD("Length when compressed"), second, "mm", 1, 2000, 1)
            .number("cycles", FIELD("Strokes in its life"), cycles, "", 1, 1e9, 0)
            .flag("peened", FIELD("Shot-peened"), peened)
            .choice("ends", FIELD("Its ends"), ends, {{"fixed", FIELD("Both held upright")}, {"guided", FIELD("Flat on parallel faces")}, {"hinged", FIELD("Both can tilt")}, {"free", FIELD("One end free to move sideways")}})
            .group(FIELD("Wanted, for finding the sizes"))
            .number("force_1", FIELD("Force when preloaded (0: any)"), wanted1, "N", 0, 1e6, 1)
            .number("force_2", FIELD("Force when compressed (0: any)"), wanted2, "N", 0, 1e6, 1)
            .number("outside", FIELD("Largest outside diameter (0: any)"), outside, "mm", 0, 400, 1)
            .take();
    }
    struct Out {
        double Rm, R, F1, F2, tau1, tau2, tauk1, tauk2, solid, solidTau, gap, frequency, buckles, k, range, weight;
    };
    Out work() const {
        const Wire& m = row();
        Out o{};
        o.Rm = m.base - m.fall * std::log10(std::max(d, 0.3));
        o.R = m.G * std::pow(d, 4) / (8.0 * D * D * D * n);
        o.F1 = o.R * (free - first), o.F2 = o.R * (free - second);
        const auto twist = [&](double F) { return 8.0 * F * D / (kPi * d * d * d); };
        const double w = D / d;
        o.k = (w + 0.5) / (w - 0.75);
        o.tau1 = twist(o.F1), o.tau2 = twist(o.F2), o.tauk1 = o.k * o.tau1, o.tauk2 = o.k * o.tau2;
        o.solid = (n + 2.0) * d;
        o.solidTau = twist(o.R * (free - o.solid));
        // The gap that has to be left between the coils; half as much again where it swings.
        o.gap = n * (0.0015 * D * D / d + 0.1 * d) * (cycles > 1e4 ? 1.5 : 1.0);
        o.frequency = 3560.0 * d / (n * D * D) * std::sqrt(m.G / m.rho) / 1.0;
        const double g = m.G / m.E, nu = ends == 0 ? 0.5 : ends == 1 ? 0.7 : ends == 2 ? 1.0 : 2.0;
        const double inside = 1.0 - (1.0 - g) / (0.5 + g) * std::pow(kPi * D / (nu * free), 2);
        o.buckles = inside < 0.0 ? 0.0 : free * 0.5 / (1.0 - g) * (1.0 - std::sqrt(inside));  // the travel at which it gives way; 0: never
        // A Goodman line close to those of EN 13906-1, flatter for few strokes.
        const double life = cycles >= 1e7 ? 1.0 : cycles > 1e4 ? std::pow(1e7 / cycles, 0.09) : 1e9;
        o.range = life > 1e8 ? 0.0 : std::max((m.range * (peened ? 1.2 : 1.0)) * o.Rm * life - 0.25 * o.tauk1, 0.0);
        o.weight = kPi * d * d / 4.0 * kPi * D * (n + 2.0) * m.rho * 1e-3;
        return o;
    }
    const char* wrong() const {
        const double w = D / d;
        if (w < 3.0 || w > 20.0) return FIELD("the mean diameter has to be 4 to 20 times the wire");
        if (free <= (n + 2.0) * d) return FIELD("the spring is longer pressed solid than without load");
        if (!(second < first && first <= free)) return FIELD("the lengths have to grow shorter: free, preloaded, compressed");
        return nullptr;
    }
    bool holds() const {
        if (wrong() != nullptr || D / d < 4.0 || d > row().most) return false;
        const Out o = work();
        return second >= o.solid + o.gap && o.tau2 <= row().rest * o.Rm && o.solidTau <= 0.56 * o.Rm && (o.range <= 0.0 ? cycles <= 1e4 : o.tauk2 - o.tauk1 <= o.range) && (o.buckles <= 0.0 || free - second < o.buckles) &&
               (outside <= 0.0 || D + d <= outside);
    }
    bool canDesign() const override { return true; }
    bool design() override {
        const double keep[] = {d, D, n, free};
        const Out now = work();
        const double f2 = wanted2 > 0.0 ? wanted2 : std::max(now.F2, 0.1), f1 = std::min(wanted1 > 0.0 ? wanted1 : std::max(now.F1, 0.0), 0.95 * f2);
        if (!(second < first)) return false;
        const double R = (f2 - f1) / (first - second);
        double best = 1e300, found[4] = {};
        for (const double each : {0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.1, 1.25, 1.4, 1.6, 1.8, 2.0, 2.25, 2.5, 2.8, 3.2, 3.6, 4.0, 4.5, 5.0, 5.6, 6.3, 7.0, 8.0, 9.0, 10.0, 11.0, 12.5, 14.0, 16.0}) {
            for (double w = 4.0; w <= 14.0; w += 0.5) {
                d = each, D = std::round(w * each * 10.0) / 10.0;
                n = std::round(row().G * std::pow(d, 4) / (8.0 * D * D * D * R) * 2.0) / 2.0;
                if (n < 2.0 || n > 40.0) continue;
                free = std::round((first + f1 / work().R) * 10.0) / 10.0;
                if (!holds()) continue;
                const Out o = work();
                if (std::fabs(o.F2 - f2) > 0.05 * f2) continue;
                const double cost = o.weight * (1.0 + 0.05 * std::fabs(w - 8.0));
                if (cost < best) best = cost, found[0] = d, found[1] = D, found[2] = n, found[3] = free;
            }
        }
        const double* put = best < 1e299 ? found : keep;
        d = put[0], D = put[1], n = put[2], free = put[3];
        return best < 1e299;
    }
    std::optional<JointReport> report(const Translate& translate) override {
        const Writer tr(translate);
        const std::string title = tr("Compression spring") + " " + given(d) + " x " + given(D) + " x " + given(free);
        if (const char* why = wrong()) return refused(tr, translate, title, "EN 13906-1", fields(), why);
        const Out o = work();
        JointReport out = begin(tr, title, "EN 13906-1");
        ReportFigure f;
        f.caption = tr("Force over the length");
        {
            const double top = o.R * (free - o.solid), sx = 100.0 / free, sy = 55.0 / std::max(top, 1e-9);
            const auto at = [&](double L) { return Point2{(free - L) * sx, o.R * (free - L) * sy}; };
            stroke(f, {{0, 0}, {105, 0}}, Pen::Light), stroke(f, {{0, 0}, {0, 60}}, Pen::Light);
            stroke(f, {at(free), at(o.solid)}, Pen::Good);
            stroke(f, {{(free - o.solid) * sx, 0}, {(free - o.solid) * sx, 58}}, Pen::Bad, true);
            for (const auto& [L, F] : {std::pair{first, o.F1}, std::pair{second, o.F2}}) {
                const Point2 p = at(L);
                stroke(f, {{p.x, 0}, p, {0, p.y}}, Pen::Light, true);
                f.labels.push_back({{p.x, -4.5}, given(L), 1, Pen::Light});
                f.labels.push_back({{p.x - 1.5, p.y + 2.5}, num(F, 1) + " N", 2, Pen::Heavy});
            }
        }
        out.figures.push_back(std::move(f));
        giveFields(out, tr, fields());
        ReportSection s{tr("Worked out"), {}};
        line(s, tr("Rate"), "R", o.R, 3, "N/mm", "EN 13906-1");
        s.lines.push_back({tr("Forces, preloaded / compressed"), "F1 / F2", num(o.F1, 1) + " / " + num(o.F2, 1), "N", ""});
        s.lines.push_back({tr("Outside / inside diameter"), "De / Di", given(D + d) + " / " + given(D - d), "mm", ""});
        line(s, tr("Coils in all, ends ground"), "nt", n + 2.0, 1, "");
        line(s, tr("Solid length"), "Lc", o.solid, 1, "mm");
        line(s, tr("Tensile strength of the wire"), "Rm", o.Rm, 0, "N/mm²", wire.substr(0, 10).c_str());
        line(s, tr("Lowest natural frequency"), "fe", o.frequency, 0, "Hz");
        line(s, tr("Mass"), "", o.weight, o.weight < 10 ? 2 : 0, "g");
        out.sections.push_back(std::move(s));
        Checks checks{out};
        checks.add(tr("Shortest length, with the gap between the coils"), o.solid + o.gap, second, "mm", (o.solid + o.gap) / second, "EN 13906-1");
        checks.add(tr("Twist when compressed"), o.tau2, row().rest * o.Rm, "N/mm²", o.tau2 / (row().rest * o.Rm), "EN 13906-1", 0);
        checks.add(tr("Twist pressed solid"), o.solidTau, 0.56 * o.Rm, "N/mm²", o.solidTau / (0.56 * o.Rm), "EN 13906-1", 0);
        if (cycles > 1e4) checks.add(tr("Swing of the twist"), o.tauk2 - o.tauk1, std::max(o.range, 0.1), "N/mm²", (o.tauk2 - o.tauk1) / std::max(o.range, 0.1), "EN 13906-1", 0);
        if (o.buckles > 0.0) checks.add(tr("Buckling: travel"), free - second, o.buckles, "mm", (free - second) / o.buckles, "EN 13906-1");
        if (outside > 0.0) checks.add(tr("Outside diameter"), D + d, outside, "mm", (D + d) / outside, "");
        if (wanted2 > 0.0) checks.add(tr("Force when compressed, off by at most a tenth"), o.F2, wanted2, "N", std::fabs(o.F2 - wanted2) / (0.1 * wanted2), "");
        if (wanted1 > 0.0) checks.add(tr("Force when preloaded, off by at most a tenth"), o.F1, wanted1, "N", std::fabs(o.F1 - wanted1) / (0.1 * wanted1), "");
        std::vector<std::string> notes;
        if (cycles > 1e4) notes.push_back(FIELD("the swing is held against a line close to the fatigue diagrams of the standard; a spring for a dear machine is to be tested"));
        if (o.buckles > 0.0 && free - second >= o.buckles) notes.push_back(FIELD("it gives way sideways: lead it on a pin or in a sleeve"));
        done(out, tr, translate, checks.worst, notes);
        return out;
    }
    // The spring pressed to a length, ends ground.
    JointPart coil(const char* name, double length, double x) const {
        JointPart p{name, parts::steelPart(name), {Transform::translation(x, 0, 0)}};
        Sketch axis = toolbox::on(SketchPlane::Top, d / 2.0);
        axis.circles.push_back({{0, 0}, D / 2.0});
        toolbox::addFeature(p.part, FeatureType::Thread, toolbox::addSketch(p.part, std::move(axis)),
                            {{"wire", d}, {"diameter", D}, {"pitch", (length - d) / (n + 2.0)}, {"depth", length - d}, {"turns", n + 2.0}, {"closed", 1.0}, {"flip", 1.0}});
        const double far = D + 4.0 * d;
        for (const auto& [y0, y1] : {std::pair{-d, 0.28 * d}, std::pair{length - 0.28 * d, length + d}}) {
            Sketch cut = toolbox::on(SketchPlane::Top, y1);
            parts::rectangle(cut, -far, -far, far, far);
            toolbox::addFeature(p.part, FeatureType::Cut, toolbox::addSketch(p.part, std::move(cut)), {{"depth", y1 - y0}});
        }
        return p;
    }
    bool hasModel() const override { return true; }
    std::optional<JointModel> model(std::string* error) override {
        if (const char* why = wrong()) return parts::refuse<JointModel>(error, why);
        if (second < work().solid * 1.01) return parts::refuse<JointModel>(error, "the spring is pressed solid before its shortest length");
        const double step = 1.8 * (D + d);
        std::vector<JointPart> made = {coil(FIELD("Spring without load"), free, 0.0), coil(FIELD("Spring preloaded"), first, step), coil(FIELD("Spring compressed"), second, 2.0 * step)};
        const double r = (D + d) / 2.0;
        JointView front{"front", false, {}};
        double x = 0.0;
        for (const double L : {free, first, second}) {
            JointDimension one = upright({{x + r, 0}, {x + r, L}});
            one.near = true;
            front.dimensions.push_back(one);
            x += step;
        }
        JointDimension wide;
        wide.points = {{-r, 0, 0}, {r, 0, 0}}, wide.before = true;
        front.dimensions.push_back(wide);
        return modelOf(FIELD("Compression spring"), std::move(made), {front});
    }
};

// --- Disc springs ----------------------------------------------------------------------------

class DiscStudy : public MachineStudy {
public:
    DiscStudy() : MachineStudy("disc_springs", FIELD("Disc springs"),
                               "A column of disc springs by DIN EN 16984: discs the same way round in each packet, packets turned against each other; force and travel, stress at the inner edge, how much of the travel is used. The model is the column on its pin.") {}
    ToolboxKind kind = ToolboxKind::DiscSpring;
    std::string size = "40 x 20.4 x 2.25";
    int same = 1, packets = 8;
    double force = 3000;
    std::vector<SteelField> fields() override {
        return Form()
            .group(FIELD("Column"))
            .profile("disc", FIELD("Disc spring"), kind, size, {ToolboxKind::DiscSpring})
            .whole("same_way", FIELD("Discs the same way round in a packet"), same, 1, 4)
            .whole("packets", FIELD("Packets against each other"), packets, 1, 60)
            .group(FIELD("Loads"))
            .number("force", FIELD("Largest force"), force, "N", 1, 1e6, 0)
            .take();
    }
    struct Out {
        double De, Di, t, h, s, F75, L0, stress;
    };
    static double forceAt(double De, double Di, double t, double h, double s) {
        const double d = De / Di, K1 = 1.0 / kPi * std::pow((d - 1.0) / d, 2) / ((d + 1.0) / (d - 1.0) - 2.0 / std::log(d));
        return 4.0 * 206000.0 / (1.0 - 0.09) * std::pow(t, 4) / (K1 * De * De) * s / t * ((h / t - s / t) * (h / t - s / (2.0 * t)) + 1.0);
    }
    Out work(const std::string& which) const {
        Out o{};
        const Document part = *toolboxPart(Standard::Iso, kind, which, 0.0);
        // Its section as it is drawn.
        double top = 0.0;
        for (const Feature& f : part.features()) {
            if (!f.sketch) continue;
            for (const SketchLine& l : f.sketch->lines) o.De = std::max(o.De, 2.0 * l.a.x), top = std::max(top, l.a.y);
        }
        double outer = 0.0;
        std::sscanf(which.c_str(), "%lf x %lf x %lf", &outer, &o.Di, &o.t);
        o.h = top - o.t;
        const double one = force / same;
        double low = 0.0, high = o.h;
        for (int i = 0; i < 60; ++i) {
            const double middle = (low + high) / 2.0;
            (forceAt(o.De, o.Di, o.t, o.h, middle) < one ? low : high) = middle;
        }
        o.s = low;
        o.F75 = forceAt(o.De, o.Di, o.t, o.h, 0.75 * o.h);
        o.L0 = packets * (o.h + same * o.t);
        const double d = o.De / o.Di, K1 = 1.0 / kPi * std::pow((d - 1.0) / d, 2) / ((d + 1.0) / (d - 1.0) - 2.0 / std::log(d));
        o.stress = 4.0 * 206000.0 / 0.91 * o.t * o.t / (K1 * o.De * o.De) * o.s / o.t * 3.0 / kPi;
        return o;
    }
    bool canDesign() const override { return true; }
    bool design() override {
        for (const std::string& each : toolboxSizes(kind)) {
            if (force / same <= work(each).F75) {
                size = each;
                return true;
            }
        }
        return false;
    }
    std::optional<JointReport> report(const Translate& translate) override {
        const Writer tr(translate);
        const Out o = work(size);
        JointReport out = begin(tr, tr("Disc springs") + " " + std::to_string(same) + " x " + std::to_string(packets) + ", " + size, "DIN EN 16984");
        giveFields(out, tr, fields());
        ReportSection s{tr("Worked out"), {}};
        line(s, tr("Length without load"), "L0", o.L0, 1, "mm");
        line(s, tr("Travel under the force"), "s", o.s * packets, 2, "mm", "DIN EN 16984");
        line(s, tr("Length under the force"), "L", o.L0 - o.s * packets, 1, "mm");
        line(s, tr("Force of the column at three quarters of the travel"), "F", o.F75 * same, 0, "N", "DIN EN 16984");
        line(s, tr("Reckoned stress in the middle of the disc"), "σ", o.stress, 0, "N/mm²", "DIN EN 16984");
        out.sections.push_back(std::move(s));
        Checks checks{out};
        checks.add(tr("Force, three quarters of the travel at most"), force, o.F75 * same, "N", force / (o.F75 * same), "DIN EN 16984", 0);
        checks.add(tr("Stress in the middle of the disc"), o.stress, 1600.0, "N/mm²", o.stress / 1600.0, "DIN EN 16984", 0);
        checks.add(tr("Length of the column, three outside diameters at most"), o.L0, 3.0 * o.De, "mm", o.L0 / (3.0 * o.De), "");
        done(out, tr, translate, checks.worst, {FIELD("friction is left out: with two or more discs the same way round it takes 2 to 3 per cent of the force for each")});
        return out;
    }
    bool hasModel() const override { return true; }
    std::optional<JointModel> model(std::string*) override {
        const Out o = work(size);
        std::vector<Transform> places;
        for (int i = 0; i < packets; ++i) {
            const double from = i * (o.h + same * o.t);
            for (int j = 0; j < same; ++j) {
                if (i % 2 == 0) places.push_back(Transform::translation(0, from + j * o.t, 0));
                else places.push_back(parts::along({0, from + o.h + (j + 1) * o.t, 0}, {0, -1, 0}));
            }
        }
        std::vector<JointPart> made = {bought(kind, size, 0.0, std::move(places))};
        JointPart pin{FIELD("Pin"), parts::steelPart(FIELD("Pin")), {Transform{}}};
        Sketch round = parts::level(-o.De * 0.3);
        round.circles.push_back({{0, 0}, o.Di / 2.0 - 0.2});
        parts::extrude(pin.part, std::move(round), o.L0 + 0.6 * o.De, "Pin");
        made.push_back(std::move(pin));
        JointView front{"front", false, {upright({{o.De / 2.0, 0}, {o.De / 2.0, o.L0}})}};
        return modelOf(FIELD("Disc springs"), std::move(made), {front, JointView{"top"}});
    }
};

// --- Gas springs of a lid --------------------------------------------------------------------

class LidStudy : public MachineStudy {
public:
    LidStudy() : MachineStudy("gas_spring_lid", FIELD("Gas springs of a lid"),
                              "Gas springs that hold a lid open: from the lid's mass, its length and hinge, where the spring is fixed on the lid and on the frame: its closed and open length, the stroke, the force that holds the lid open and the hand's force to open and close it. Points are from the hinge, x along the closed lid, y down.") {}
    double mass = 12, lid = 700, centre = 350, angle = 80, lidAt = 250, frameX = 60, frameY = 220, factor = 1.2, rise = 1.3, force = 130;
    int count = 2;
    std::vector<SteelField> fields() override {
        return Form()
            .group(FIELD("Lid"))
            .number("mass", FIELD("Mass of the lid"), mass, "kg", 0.1, 1000, 1)
            .number("length", FIELD("From the hinge to the handle"), lid, "mm", 50, 5000, 0)
            .number("centre", FIELD("From the hinge to its centre of mass"), centre, "mm", 10, 5000, 0)
            .number("opening", FIELD("Opening angle"), angle, "°", 10, 130, 0)
            .group(FIELD("Springs"))
            .whole("count", FIELD("How many"), count, 1, 4)
            .number("on_lid", FIELD("Fixed on the lid, from the hinge"), lidAt, "mm", 20, 3000, 0)
            .number("on_frame_x", FIELD("Fixed on the frame, along the closed lid"), frameX, "mm", -500, 2000, 0)
            .number("on_frame_y", FIELD("Fixed on the frame, under the hinge"), frameY, "mm", 0, 2000, 0)
            .number("force", FIELD("Force of one, extended (F1)"), force, "N", 10, 5000, 0)
            .number("progression", FIELD("Force pushed in over force extended"), rise, "", 1.05, 2, 2)
            .number("holding", FIELD("Holds the open lid with this to spare"), factor, "", 1, 3, 2)
            .take();
    }
    // The spring's length and its lever about the hinge at an angle.
    std::array<double, 2> at(double degrees) const {
        const double a = degrees * kPi / 180.0, x = lidAt * std::cos(a), y = lidAt * std::sin(a), dx = x - frameX, dy = y + frameY, L = std::hypot(dx, dy);
        return {L, (dy * x - dx * y) / L};
    }
    double weight(double degrees) const { return mass * 9.81 * centre * std::cos(degrees * kPi / 180.0); }
    double open() const { return at(angle)[0]; }
    double stroke_() const { return open() - at(0.0)[0]; }
    double forceAt(double degrees, double F1) const {
        const double in = (open() - at(degrees)[0]) / std::max(stroke_(), 1e-6);
        return F1 * (1.0 + (rise - 1.0) * std::clamp(in, 0.0, 1.0));
    }
    // At the handle, up is lifting.
    double hand(double degrees) const { return (weight(degrees) - count * forceAt(degrees, force) * at(degrees)[1]) / lid; }
    // For the last ten degrees the springs alone hold it.
    double needed() const {
        double most = 0.0;
        for (double a = std::max(angle - 10.0, 0.5 * angle); a <= angle + 1e-9; a += 1.0) {
            const double lever = at(a)[1];
            if (lever <= 1.0) return 1e9;
            most = std::max(most, factor * weight(a) / (count * lever * forceAt(a, 1.0)));
        }
        return most;
    }
    bool canDesign() const override { return true; }
    bool design() override {
        const double F = needed();
        if (F > 5000.0 || stroke_() < 20.0) return false;
        force = std::max(50.0, std::ceil(F / 10.0) * 10.0);
        return true;
    }
    std::optional<JointReport> report(const Translate& translate) override {
        const Writer tr(translate);
        const double closed = at(0.0)[0], s = stroke_();
        if (s < 5.0) return refused(tr, translate, tr("Gas springs of a lid"), "", fields(), FIELD("the spring does not grow longer as the lid opens: fix it lower or nearer to the hinge"));
        JointReport out = begin(tr, tr("Gas springs of a lid") + " " + given(mass) + " kg", "");
        ReportFigure f;
        f.caption = tr("Closed and open, and the hand's force at the handle over the angle (up: lift, down: pull shut)");
        {
            const double a = angle * kPi / 180.0;
            stroke(f, {{0, 0}, {lid, 0}}, Pen::Light);
            stroke(f, {{0, 0}, {lid * std::cos(a), lid * std::sin(a)}});
            stroke(f, {{frameX, -frameY}, {lidAt, 0}}, Pen::Light, true);
            stroke(f, {{frameX, -frameY}, {lidAt * std::cos(a), lidAt * std::sin(a)}}, Pen::Good);
            double big = 1.0;
            for (double d = 0; d <= angle; d += 1.0) big = std::max(big, std::fabs(hand(d)));
            const double x0 = 1.15 * lid, w = 0.9 * lid, h = 0.35 * lid, y0 = 0.35 * lid;
            std::vector<Point2> curve;
            for (double d = 0; d <= angle + 1e-9; d += angle / 60.0) curve.push_back({x0 + w * d / angle, y0 + h * hand(d) / big});
            stroke(f, {{x0, y0}, {x0 + w, y0}}, Pen::Light), stroke(f, {{x0, y0 - h}, {x0, y0 + h}}, Pen::Light);
            stroke(f, curve, Pen::Bad);
            f.labels.push_back({{x0 + 0.02 * w, y0 + 1.15 * h}, num(big, 0) + " N", 0, Pen::Bad});
            f.labels.push_back({{x0 + w, y0 - 0.14 * h}, given(angle) + "°", 2, Pen::Light});
        }
        out.figures.push_back(std::move(f));
        giveFields(out, tr, fields());
        ReportSection w{tr("Worked out"), {}};
        w.lines.push_back({tr("Length from eye to eye, closed / open"), "", num(closed, 0) + " / " + num(open(), 0), "mm", ""});
        line(w, tr("Stroke used"), "", s, 0, "mm");
        w.lines.push_back({tr("Lever about the hinge, closed / open"), "", num(at(0.0)[1], 0) + " / " + num(at(angle)[1], 0), "mm", ""});
        line(w, tr("Hand's force to lift the closed lid"), "", hand(0.0), 0, "N");
        line(w, tr("Hand's force to pull the open lid shut"), "", -hand(angle), 0, "N");
        out.sections.push_back(std::move(w));
        Checks checks{out};
        checks.least(tr("Force that holds the lid open"), force, needed(), "N", "", 0);
        checks.add(tr("Hand's force, lifting"), std::max(hand(0.0), 0.0), 150.0, "N", std::max(hand(0.0), 0.0) / 150.0, "EN 1005-3", 0);
        checks.add(tr("Hand's force, pulling shut"), std::max(-hand(angle), 0.0), 150.0, "N", std::max(-hand(angle), 0.0) / 150.0, "EN 1005-3", 0);
        // A gas spring pushed in is as long as its stroke and its ends besides.
        checks.add(tr("Closed length: stroke and 80 mm of ends"), s + 80.0, closed, "mm", (s + 80.0) / closed, "", 0);
        std::vector<std::string> notes = {FIELD("mount it with the rod down where it is closed: the oil then keeps its seal wet and slows the end of the stroke"), FIELD("the force falls by a few per cent in a year and by a third of a per cent for each degree it gets colder")};
        if (hand(0.0) < 0.0) notes.push_back(FIELD("the lid opens by itself: it needs a catch, or springs nearer to the hinge"));
        done(out, tr, translate, checks.worst, notes);
        return out;
    }
};

// --- Shock absorber --------------------------------------------------------------------------

class ShockStudy : public MachineStudy {
public:
    ShockStudy() : MachineStudy("shock_absorber", FIELD("Shock absorber"),
                                "A hydraulic shock absorber that stops a mass moving straight, up, down or on a slope, with a force driving it: the energy of a stroke and of an hour, the effective mass, the deceleration.") {}
    ToolboxKind kind = ToolboxKind::ShockAbsorber;
    std::string size = "M20 x 1.5";
    double mass = 20, speed = 0.8, drive = 150, strokes = 600, slope = 0;
    int count = 1;
    // Energy of a stroke and of an hour, N·m, usual for the size.
    static std::array<double, 2> energy(const std::string& size) {
        static const std::vector<std::pair<const char*, std::array<double, 2>>> all = {{"M8 x 1", {1.25, 6000}},   {"M10 x 1", {2.8, 14000}},    {"M12 x 1", {9, 28000}},     {"M14 x 1.5", {20, 34000}},
                                                                                       {"M20 x 1.5", {41, 45000}}, {"M25 x 1.5", {136, 68000}}, {"M33 x 1.5", {155, 75000}}, {"M36 x 1.5", {270, 85000}}};
        for (const auto& [name, value] : all) {
            if (size == name) return value;
        }
        return {1, 1};
    }
    std::vector<SteelField> fields() override {
        return Form()
            .group(FIELD("Shock absorber"))
            .profile("size", FIELD("Shock absorber"), kind, size, {ToolboxKind::ShockAbsorber})
            .whole("count", FIELD("How many together"), count, 1, 4)
            .group(FIELD("Motion"))
            .number("mass", FIELD("Mass that is stopped"), mass, "kg", 0.01, 50000, 1)
            .number("speed", FIELD("Speed at the stop"), speed, "m/s", 0.01, 10, 2)
            .number("drive", FIELD("Force that drives it on"), drive, "N", 0, 1e6, 0)
            .number("slope", FIELD("Slope of the way, down is positive"), slope, "°", -90, 90, 0)
            .number("strokes", FIELD("Strokes an hour"), strokes, "", 0, 20000, 0)
            .take();
    }
    struct Out {
        double s, W1, W2, all, hour, effective, braking;
    };
    Out work(const std::string& which) const {
        Out o{};
        o.s = toolbox::machineRow(kind, which)[1];
        o.W1 = mass * speed * speed / 2.0 / count;
        const double push = drive + mass * 9.81 * std::sin(slope * kPi / 180.0);
        o.W2 = push * o.s / 1000.0 / count;
        o.all = std::max(o.W1 + o.W2, 0.0), o.hour = o.all * strokes, o.effective = 2.0 * o.all / (speed * speed);
        o.braking = 1.5 * o.all / (o.s / 1000.0);
        return o;
    }
    bool canDesign() const override { return true; }
    bool design() override {
        for (const std::string& each : toolboxSizes(kind)) {
            const Out o = work(each);
            if (o.all > energy(each)[0] || o.hour > energy(each)[1]) continue;
            size = each;
            return true;
        }
        return false;
    }
    std::optional<JointReport> report(const Translate& translate) override {
        const Writer tr(translate);
        const Out o = work(size);
        const auto may = energy(size);
        JointReport out = begin(tr, tr("Shock absorber") + " " + size, "");
        giveFields(out, tr, fields());
        ReportSection s{tr("Worked out, for each"), {}};
        line(s, tr("Stroke"), "s", o.s, 0, "mm");
        line(s, tr("Energy of the mass"), "W1", o.W1, 2, "N·m");
        line(s, tr("Work of the driving force and the weight"), "W2", o.W2, 2, "N·m");
        line(s, tr("Effective mass"), "me", o.effective, 1, "kg");
        line(s, tr("Braking force, about"), "F", o.braking, 0, "N");
        line(s, tr("Deceleration, about"), "a", speed * speed / (2.0 * o.s / 1000.0) * 1.5, 1, "m/s²");
        out.sections.push_back(std::move(s));
        Checks checks{out};
        checks.add(tr("Energy of a stroke"), o.all, may[0], "N·m", o.all / may[0], "", 2);
        checks.add(tr("Energy of an hour"), o.hour, may[1], "N·m", o.hour / may[1], "", 0);
        done(out, tr, translate, checks.worst, {FIELD("energies usual for the size; the maker's table decides, and the effective mass picks the soft, medium or hard one"), FIELD("a fixed stop has to take the mass up a millimetre before the end of the stroke")});
        return out;
    }
};

// --- Pneumatic cylinder ----------------------------------------------------------------------

struct CylinderRow {
    double bore = 0.0, rod = 0.0;
};

class CylinderStudy : public MachineStudy {
public:
    CylinderStudy() : MachineStudy("pneumatic_cylinder", FIELD("Pneumatic cylinder"),
                                   "A pneumatic cylinder (ISO 15552, 21287 or 6432) for a load: force out and in, how much of it the load and its acceleration take, buckling of the rod, energy at the end, air for a stroke and a minute, flow of the valve and bore of the tube. The model is the cylinder with its mountings, body and rod as parts of their own so that it can move.") {}
    ToolboxKind kind = ToolboxKind::Cylinder;
    std::string size = "50";
    double stroke = 200, pressure = 6, mass = 40, outer = 0, angle = 0, friction = 0.1, time = 1.0, cycles = 10, tube = 2.0, part = 0.7;
    int way = 0, held = 1, mounting = 1;
    bool cushion = true;
    std::vector<SteelField> fields() override {
        return Form()
            .group(FIELD("Cylinder"))
            .profile("cylinder", FIELD("Cylinder"), kind, size, {ToolboxKind::Cylinder, ToolboxKind::CompactCylinder, ToolboxKind::MiniCylinder})
            .number("stroke", FIELD("Stroke"), stroke, "mm", 1, 3000, 0)
            .number("pressure", FIELD("Pressure at the cylinder"), pressure, "bar", 1, 10, 1)
            .choice("mounting", FIELD("Mounting"), mounting, {{"front", FIELD("Screwed on at the front")}, {"feet", FIELD("On feet (MS1)")}, {"clevis", FIELD("Rear clevis (MP2), swinging")}})
            .flag("cushion", FIELD("Cushioned at the ends"), cushion)
            .group(FIELD("Load"))
            .choice("way", FIELD("It works"), way, {{"out", FIELD("pushing out")}, {"in", FIELD("pulling in")}})
            .number("mass", FIELD("Mass moved"), mass, "kg", 0, 10000, 1)
            .number("angle", FIELD("Direction of work, 90° is up"), angle, "°", -90, 90, 0)
            .number("friction", FIELD("Friction of the guides"), friction, "", 0, 1, 2)
            .number("force", FIELD("Other force against it"), outer, "N", 0, 1e5, 0)
            .choice("guidance", FIELD("The rod's end is"), held, {{"free", FIELD("free")}, {"hinged", FIELD("led, hinged")}, {"guided", FIELD("led in a guide")}})
            .number("load_factor", FIELD("Part of the force to use (moving 0.7, fast 0.5)"), part, "", 0.1, 1, 2)
            .group(FIELD("Time and air"))
            .number("time", FIELD("Time for the stroke"), time, "s", 0.02, 60, 2)
            .number("cycles", FIELD("Double strokes a minute"), cycles, "", 0, 1000, 0)
            .number("tube_length", FIELD("Tube from valve to cylinder"), tube, "m", 0, 50, 1)
            .take();
    }
    CylinderRow row(const std::string& which) const {
        const auto r = toolbox::machineRow(kind, which);
        return r.size() < 2 ? CylinderRow{} : CylinderRow{r[0], r[1]};
    }
    struct Out {
        double out, in, needed, speed, buckling, energy, cushion, litres, minute, flow, bore;
    };
    // How much energy the ends take, N·m: with an air cushion, or a rubber ring alone.
    double endsTake(double bore) const {
        const bool air = cushion && kind == ToolboxKind::Cylinder;
        return air ? 0.0035 * std::pow(bore, 2.1) : 0.00045 * std::pow(bore, 1.9);
    }
    Out work(const std::string& which) const {
        const CylinderRow r = row(which);
        Out o{};
        const double A = kPi / 4.0 * r.bore * r.bore, B = A - kPi / 4.0 * r.rod * r.rod;
        o.out = A * pressure * 0.1 * 0.9, o.in = B * pressure * 0.1 * 0.9;
        o.speed = 1.4 * stroke / 1000.0 / time;  // on the way; it starts and stops
        const double a = angle * kPi / 180.0, speedUp = o.speed / (0.25 * time);
        o.needed = std::max(mass * 9.81 * (std::sin(a) + friction * std::cos(a)) + mass * speedUp + outer, 0.0);
        // Euler, five times safe; the length from the mounting to the rod's end.
        const double led = held == 0 ? 2.0 : held == 1 ? (mounting == 2 ? 1.0 : 0.7) : (mounting == 2 ? 0.7 : 0.5);
        const double L = led * (stroke * (mounting == 0 ? 1.0 : 2.0) + (mounting == 0 ? 40.0 : 140.0));
        o.buckling = kPi * kPi * 206000.0 * kPi * std::pow(r.rod, 4) / 64.0 / (5.0 * L * L);
        o.energy = mass * o.speed * o.speed / 2.0;
        o.cushion = endsTake(r.bore);
        const double absolute = (pressure + 1.013) / 1.013;
        o.litres = (A + B) * stroke * 1e-6 * absolute;
        o.flow = std::max(A, B) * o.speed * 1000.0 * 1e-6 * absolute * 60.0;  // Nl/min while it moves
        o.bore = std::sqrt(std::max(A, B) * o.speed / 15.0 * 4.0 / kPi);      // 15 m/s in the tube
        const double bores[] = {2.5, 4, 6, 8, 9, 11, 13, 19};
        for (const double each : bores) {
            if (each >= o.bore || each == 19) {
                o.bore = each;
                break;
            }
        }
        o.minute = cycles * (o.litres + 2.0 * tube * kPi / 4.0 * o.bore * o.bore * 1e-3 * absolute);
        return o;
    }
    bool holds(const std::string& which) const {
        const Out o = work(which);
        return o.needed <= part * (way == 0 ? o.out : o.in) && (way != 0 || o.needed <= o.buckling) && o.energy <= o.cushion;
    }
    bool canDesign() const override { return true; }
    bool design() override {
        for (const std::string& each : toolboxSizes(kind)) {
            if (!holds(each)) continue;
            size = each;
            return true;
        }
        return false;
    }
    std::optional<JointReport> report(const Translate& translate) override {
        const Writer tr(translate);
        const Out o = work(size);
        const CylinderRow r = row(size);
        JointReport out = begin(tr, tr("Pneumatic cylinder") + " " + toolboxDesignation(Standard::Iso, kind, size, stroke), kind == ToolboxKind::Cylinder ? "ISO 15552" : kind == ToolboxKind::CompactCylinder ? "ISO 21287" : "ISO 6432");
        giveFields(out, tr, fields());
        ReportSection s{tr("Worked out"), {}};
        s.lines.push_back({tr("Bore / rod"), "", given(r.bore) + " / " + given(r.rod), "mm", ""});
        s.lines.push_back({tr("Force out / in, a tenth lost to friction"), "", num(o.out, 0) + " / " + num(o.in, 0), "N", ""});
        line(s, tr("Largest speed on the way"), "v", o.speed, 2, "m/s");
        line(s, tr("Air for a double stroke"), "", o.litres, 2, "Nl");
        line(s, tr("Air in a minute, with the tubes"), "", o.minute, 1, "Nl/min");
        line(s, tr("Flow the valve must let through"), "qn", o.flow, 0, "Nl/min");
        line(s, tr("Inside diameter of the tube, at least"), "", o.bore, 1, "mm");
        out.sections.push_back(std::move(s));
        Checks checks{out};
        const double has = part * (way == 0 ? o.out : o.in);
        checks.add(tr("Force of the load, the friction and speeding up"), o.needed, has, "N", o.needed / has, "", 0);
        if (way == 0) checks.add(tr("Buckling of the rod, five times safe"), o.needed, o.buckling, "N", o.needed / o.buckling, "ISO 15552", 0);
        checks.add(tr("Energy at the end of the stroke"), o.energy, o.cushion, "N·m", o.energy / o.cushion, "", 2);
        std::vector<std::string> notes = {FIELD("litres are at 1 bar and 20 °C; the compressor has to give a third more for leaks"), FIELD("what the ends take is usual for the bore; the maker's diagram decides")};
        if (o.energy > o.cushion) notes.push_back(FIELD("too much energy at the end: a longer time, or shock absorbers beside it"));
        done(out, tr, translate, checks.worst, notes);
        return out;
    }
    bool hasModel() const override { return true; }
    std::optional<JointModel> model(std::string* error) override {
        // The next stroke of the series; body and rod parted, so that the rod can be moved.
        const auto lengths = toolboxLengths(kind, size);
        const auto next = std::find_if(lengths.begin(), lengths.end(), [&](double each) { return each >= stroke - 1e-6; });
        if (next == lengths.end()) return parts::refuse<JointModel>(error, "there is no cylinder with so long a stroke in the toolbox");
        const double s = *next;
        const std::string name = toolboxDesignation(Standard::Iso, kind, size, s);
        auto body = toolbox::cylinderPiece(kind, size, s, false), rod = toolbox::cylinderPiece(kind, size, s, true);
        if (!body || !rod) return parts::refuse<JointModel>(error, "there is no such cylinder");
        // It lies along X, the rod to the right, its ports up.
        const auto axes = [](parts::Vec x, parts::Vec y, parts::Vec z, double at) {
            Transform t;
            t.m = {x[0], y[0], z[0], at, x[1], y[1], z[1], 0.0, x[2], y[2], z[2], 0.0};
            return t;
        };
        const Transform lies = axes({0, 0, 1}, {1, 0, 0}, {0, 1, 0}, 0.0);
        std::vector<JointPart> made = {{name, std::move(*body), {lies}}, {FIELD("Piston rod"), std::move(*rod), {lies}}};
        const double back = kind == ToolboxKind::Cylinder ? -toolbox::cylinderBody(size) - s : 0.0;
        if (kind == ToolboxKind::Cylinder && mounting == 1) {
            // A foot at each cover, reaching away from it, standing on the floor.
            made.push_back(bought(ToolboxKind::CylinderFoot, size, 0.0, {axes({0, 1, 0}, {1, 0, 0}, {0, 0, -1}, 0.0), axes({0, 1, 0}, {-1, 0, 0}, {0, 0, 1}, back)}));
        } else if (kind == ToolboxKind::Cylinder && mounting == 2) {
            made.push_back(bought(ToolboxKind::CylinderClevis, size, 0.0, {parts::along({back, 0, 0}, {-1, 0, 0})}));
        }
        JointView front{"front", false, {}};
        JointModel out = modelOf(FIELD("Pneumatic cylinder"), std::move(made), {front, JointView{"top"}, JointView{"right"}});
        out.slides = {{0, 1, FIELD("Piston rod"), {0, 0, 0}, {1, 0, 0}, s, std::max(0.05, time)}};
        out.notes = {FIELD("the rod slides in the body by a joint: play its motion on the Motion tab")};
        return out;
    }
};

// --- Gripper ---------------------------------------------------------------------------------

class GripStudy : public MachineStudy {
public:
    GripStudy() : MachineStudy("gripping", FIELD("Gripper and suction cups"),
                               "What holds a workpiece on a robot or an axis: the grip force of a parallel gripper, or the number and size of suction cups, from its mass, the accelerations, the friction and the safety.") {}
    int how = 0, lies = 0, count = 4;
    double mass = 1.5, up = 3, side = 5, friction = 0.15, safety = 2, vacuum = 0.6, pressure = 6;
    ToolboxKind gripKind = ToolboxKind::ParallelGripper, cupKind = ToolboxKind::SuctionCup;
    std::string grip = "40", cup = "40";
    static double gripForce(const std::string& size) {  // N of each jaw at 6 bar, closing, usual for the bore
        const double b = std::atof(size.c_str());
        return b <= 10 ? 13 : b <= 16 ? 40 : b <= 20 ? 50 : b <= 25 ? 78 : b <= 32 ? 190 : 305;
    }
    std::vector<SteelField> fields() override {
        return Form()
            .group(FIELD("What holds it"))
            .choice("how", FIELD("Held by"), how, {{"gripper", FIELD("Parallel gripper, by friction")}, {"cups", FIELD("Suction cups")}})
            .profile("gripper", FIELD("Gripper"), gripKind, grip, {ToolboxKind::ParallelGripper})
            .when([this] { return how == 0; })
            .number("pressure", FIELD("Pressure"), pressure, "bar", 1, 8, 1)
            .when([this] { return how == 0; })
            .profile("cup", FIELD("Suction cup"), cupKind, cup, {ToolboxKind::SuctionCup})
            .when([this] { return how == 1; })
            .whole("cups", FIELD("Cups"), count, 1, 40)
            .when([this] { return how == 1; })
            .number("vacuum", FIELD("Vacuum"), vacuum, "bar", 0.1, 0.95, 2)
            .when([this] { return how == 1; })
            .choice("cups_lie", FIELD("The workpiece hangs"), lies, {{"under", FIELD("under the cups")}, {"beside", FIELD("on a wall of cups")}})
            .when([this] { return how == 1; })
            .group(FIELD("Workpiece and motion"))
            .number("mass", FIELD("Mass"), mass, "kg", 0.001, 2000, 2)
            .number("acceleration_up", FIELD("Acceleration upwards"), up, "m/s²", 0, 100, 1)
            .number("acceleration_side", FIELD("Acceleration sideways"), side, "m/s²", 0, 100, 1)
            .number("friction", FIELD("Friction (oily 0.1, dry steel 0.15, rubber 0.5)"), friction, "", 0.05, 1, 2)
            .number("safety", FIELD("Safety wanted"), safety, "", 1, 8, 1)
            .take();
    }
    double needed() const {
        const double lift = mass * (9.81 + up), push = mass * side;
        if (how == 0) return safety * std::hypot(lift, push) / (2.0 * friction);
        // Hanging under the cups they pull up and hold sideways by friction; on a wall friction does all.
        return lies == 0 ? safety * (lift + push / friction) / count : safety * (std::hypot(lift, 0.0) / friction + push) / count;
    }
    double has(const std::string& which) const {
        if (how == 0) return gripForce(which) * pressure / 6.0;
        const double D = std::atof(which.c_str()) * 0.9;  // the lip's own width does not suck
        return kPi / 4.0 * D * D * vacuum * 0.1;
    }
    bool canDesign() const override { return true; }
    bool design() override {
        const ToolboxKind kind = how == 0 ? gripKind : cupKind;
        for (const std::string& each : toolboxSizes(kind)) {
            if (has(each) < needed()) continue;
            (how == 0 ? grip : cup) = each;
            return true;
        }
        return false;
    }
    std::optional<JointReport> report(const Translate& translate) override {
        const Writer tr(translate);
        const std::string& which = how == 0 ? grip : cup;
        JointReport out = begin(tr, how == 0 ? tr("Parallel gripper") + " " + which : std::to_string(count) + " x " + tr("Suction cup") + " " + which, "");
        giveFields(out, tr, fields());
        ReportSection s{tr("Worked out"), {}};
        line(s, how == 0 ? tr("Force of each jaw needed") : tr("Force of each cup needed"), "F", needed(), 0, "N");
        if (how == 1) line(s, tr("Air in the cups and a metre of tube each"), "", count * (kPi / 12.0 * std::pow(std::atof(which.c_str()), 2) * 0.25 * std::atof(which.c_str()) * 1e-3 + 12.6), 0, "cm³");
        out.sections.push_back(std::move(s));
        Checks checks{out};
        checks.add(how == 0 ? tr("Grip force of each jaw") : tr("Holding force of each cup"), needed(), has(which), "N", needed() / has(which), "", 0);
        std::vector<std::string> notes;
        if (how == 0) notes = {FIELD("force usual for the bore at 6 bar; long fingers take some of it: the maker's diagram decides"), FIELD("fingers shaped round the workpiece hold it by more than friction")};
        else notes = {FIELD("on porous or rough things the vacuum falls: measure it on the workpiece"), FIELD("a check valve or a tank keeps the vacuum when the air fails")};
        done(out, tr, translate, checks.worst, notes);
        return out;
    }
};

}  // namespace

void addMovingStudies(std::vector<std::unique_ptr<SteelStudy>>& all) {
    all.push_back(std::make_unique<SpringStudy>());
    all.push_back(std::make_unique<DiscStudy>());
    all.push_back(std::make_unique<LidStudy>());
    all.push_back(std::make_unique<ShockStudy>());
    all.push_back(std::make_unique<CylinderStudy>());
    all.push_back(std::make_unique<GripStudy>());
}

}  // namespace ctrl3d::core::machine
