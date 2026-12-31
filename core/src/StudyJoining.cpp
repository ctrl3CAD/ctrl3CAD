// What joins parts of a machine: keys (DIN 6892), press fits (DIN 7190), splines (ISO 14), clamping
// elements, couplings by their torque, the preloaded bolt (VDI 2230), the groove of an O-ring.

#include "StudyMachine.h"
#include "ctrl3d/core/Drawing.h"

namespace ctrl3d::core::machine {

namespace {

struct Material {
    const char* name;
    double Re, E, nu, expansion, pressure;  // N/mm²; 1/K e-6; the pressure under a bolt's head (VDI 2230)
    bool brittle = false;
};
const std::vector<Material>& materials() {
    static const std::vector<Material> all = {{"S235JR", 235, 210000, 0.3, 11.5, 490},      {"E295", 295, 210000, 0.3, 11.5, 710},         {"S355J2", 355, 210000, 0.3, 11.5, 760},
                                              {"C45E+QT", 430, 210000, 0.3, 11.5, 700},     {"42CrMo4+QT", 750, 210000, 0.3, 11.5, 1300},  {"1.4301", 210, 200000, 0.3, 16.0, 630},
                                              {"EN-GJS-400-15", 250, 169000, 0.275, 12.5, 600}, {"EN-GJL-250", 125, 110000, 0.26, 10.0, 850, true}, {"EN AW-6082-T6", 250, 70000, 0.33, 23.4, 360},
                                              {"CuSn12-C", 140, 100000, 0.34, 18.0, 300}};
    return all;
}
std::vector<std::string> materialNames() {
    std::vector<std::string> names;
    for (const Material& each : materials()) names.push_back(each.name);
    return names;
}
const Material& material(const std::string& name) {
    for (const Material& each : materials()) {
        if (name == each.name) return each;
    }
    return materials()[2];
}
constexpr const char* kCastIron = FIELD("cast iron does not yield: half its tensile strength is taken instead");

}  // namespace

JointPart turned(const char* name, const std::vector<Point2>& section) {
    JointPart out{name, parts::steelPart(name), {Transform{}}};
    Sketch sketch;
    sketch.plane = SketchPlane::Front;
    toolbox::polygon(sketch, section);
    toolbox::addFeature(out.part, FeatureType::Revolve, toolbox::addSketch(out.part, std::move(sketch)), {{"angle", 360.0}, {"axisX", 0.0}, {"axisY", 0.0}, {"axisDirX", 1.0}, {"axisDirY", 0.0}});
    return out;
}

JointPart bought(ToolboxKind kind, const std::string& size, double length, std::vector<Transform> places) {
    const std::string name = toolboxDesignation(Standard::Iso, kind, size, length);
    auto part = toolboxPart(Standard::Iso, kind, size, length);
    return {name, part ? std::move(*part) : Document(DocumentType::Part, name), std::move(places)};
}

namespace {

// Bevelled at both ends, bored when there is a bore.
JointPart shaftPiece(const char* name, double from, double to, double d, double bore = 0.0) {
    const double r = d / 2.0, b = std::min(1.0, 0.04 * d), ri = bore / 2.0;
    return turned(name, {{from, ri}, {from, r - b}, {from + b, r}, {to - b, r}, {to, r - b}, {to, ri}});
}
JointPart hubPiece(const char* name, double from, double to, double bore, double outside) {
    const double r = outside / 2.0, ri = bore / 2.0, b = std::min(1.0, 0.1 * (r - ri));
    return turned(name, {{from, ri}, {from, r - b}, {from + b, r}, {to - b, r}, {to, r - b}, {to, ri}});
}
JointModel modelOf(const char* name, std::vector<JointPart> made, std::vector<JointView> views) {
    JointModel out;
    out.name = name, out.parts = std::move(made), out.views = std::move(views), out.small = true;
    out.views.push_back(JointView{"isometric"});
    return out;
}
JointDimension across(std::vector<parts::Vec> points, bool vertical, bool before, int row = 0) {
    JointDimension d;
    for (const auto& p : points) d.points.push_back({p[0], p[1], p[2]});
    d.vertical = vertical, d.before = before, d.row = row;
    return d;
}

// --- Parallel key ----------------------------------------------------------------------------

class KeyStudy : public MachineStudy {
public:
    KeyStudy() : MachineStudy("key_joint", FIELD("Parallel key"),
                              "Parallel key by DIN 6892 (method C) and DIN 6885: pressure on the shaft's groove, the hub's groove and the key, shear in the key. The model is a piece of the shaft with the hub and the key.") {}
    double d = 40, outside = 65, length = 50, torque = 300, application = 1.25, safety = 1.5;
    int count = 1;
    std::string shaft = "C45E+QT", hub = "S355J2";
    std::vector<SteelField> fields() override {
        return Form()
            .group(FIELD("Shaft and hub"))
            .number("shaft_diameter", FIELD("Shaft diameter"), d, "mm", 10.5, 200, 1)
            .number("hub_outside", FIELD("Outside diameter of the hub"), outside, "mm", 12, 1000, 1)
            .text("shaft_material", FIELD("Shaft's material"), shaft, materialNames())
            .text("hub_material", FIELD("Hub's material"), hub, materialNames())
            .group(FIELD("Key"))
            .number("length", FIELD("Length of the key"), length, "mm", 8, 400, 0)
            .whole("keys", FIELD("Keys round the shaft"), count, 1, 2)
            .group(FIELD("Loads"))
            .number("torque", FIELD("Torque"), torque, "N·m", 0, 1e6, 1)
            .number("application", FIELD("Application factor KA"), application, "", 1, 4, 2)
            .number("safety", FIELD("Safety wanted"), safety, "", 1, 5, 2)
            .take();
    }
    double made() const {
        const KeySeat* seat = keySeat(d);
        double best = 0.0;
        for (const double each : toolboxLengths(ToolboxKind::ParallelKey, given(seat->b) + " x " + given(seat->h))) {
            if (each <= length + 1e-6) best = each;
        }
        return best > 0.0 ? best : length;
    }
    struct Out {
        double carrying, force, pShaft, pHub, shear, sShaft, sHub, sKey, sShear;
    };
    Out work() const {
        const KeySeat* k = keySeat(d);
        Out o{};
        o.carrying = std::max(made() - k->b, 1.0);
        o.force = 2000.0 * torque * application / d;
        const double sharing = count == 2 ? 2.0 * 0.75 : 1.0, bevel = k->b < 6 ? 0.2 : k->b < 12 ? 0.3 : 0.5;
        o.pShaft = o.force / ((k->t1 - bevel) * o.carrying * sharing);
        o.pHub = o.force / ((k->h - k->t1 - bevel) * o.carrying * sharing);
        o.shear = o.force / (k->b * o.carrying * sharing);
        constexpr double key = 420.0;  // C45+C, DIN 6880
        const double most = std::max({o.pShaft, o.pHub, 1e-9});
        o.sShaft = 0.9 * material(shaft).Re / std::max(o.pShaft, 1e-9), o.sHub = 0.9 * material(hub).Re / std::max(o.pHub, 1e-9);
        o.sKey = 0.9 * key / most, o.sShear = key / std::sqrt(3.0) / std::max(o.shear, 1e-9);
        return o;
    }
    bool holds() const {
        const Out o = work();
        return std::min({o.sShaft, o.sHub, o.sKey, o.sShear}) >= safety;
    }
    bool canDesign() const override { return true; }
    bool design() override {
        // The shortest one, no longer than 1.3 d; then two of them.
        const KeySeat* seat = keySeat(d);
        for (count = 1; count <= 2; ++count) {
            for (const double each : toolboxLengths(ToolboxKind::ParallelKey, given(seat->b) + " x " + given(seat->h))) {
                if (each > 1.3 * d + seat->b) break;
                length = each;
                if (holds()) return true;
            }
        }
        count = 1;
        return false;
    }
    std::optional<JointReport> report(const Translate& translate) override {
        const Writer tr(translate);
        if (outside < 1.25 * d) return refused(tr, translate, tr("Parallel key"), "DIN 6892", fields(), FIELD("the hub is too thin for a key"));
        const KeySeat* k = keySeat(d);
        const Out o = work();
        JointReport out = begin(tr, tr("Parallel key") + " " + given(k->b) + " x " + given(k->h) + " x " + given(made()) + ", Ø" + given(d), "DIN 6892");
        giveFields(out, tr, fields());
        ReportSection s{tr("Worked out"), {}};
        s.lines.push_back({tr("Key, width x height x length"), "", given(k->b) + " x " + given(k->h) + " x " + given(made()), "mm", "DIN 6885-1"});
        s.lines.push_back({tr("Depth in the shaft / in the hub"), "t1 / t2", given(k->t1) + " / " + given(k->t2), "mm", "DIN 6885-1"});
        line(s, tr("Carrying length"), "ltr", o.carrying, 1, "mm");
        line(s, tr("Force on the key"), "Ft", o.force, 0, "N");
        out.sections.push_back(std::move(s));
        Checks checks{out};
        checks.least(tr("Pressure on the shaft's groove: safety"), o.sShaft, safety, "", "DIN 6892", 2);
        checks.least(tr("Pressure on the hub's groove: safety"), o.sHub, safety, "", "DIN 6892", 2);
        checks.least(tr("Pressure on the key: safety"), o.sKey, safety, "", "DIN 6892", 2);
        checks.least(tr("Shear in the key: safety"), o.sShear, safety, "", "", 2);
        std::vector<std::string> notes = {FIELD("method C of the standard: friction of the fit is left out, two keys share as three quarters of two")};
        if (o.carrying > 1.3 * d) notes.push_back(FIELD("more than 1.3 times the diameter the key does not carry evenly: only so much helps"));
        if (material(hub).brittle || material(shaft).brittle) notes.push_back(kCastIron);
        done(out, tr, translate, checks.worst, notes);
        return out;
    }
    bool hasModel() const override { return true; }
    std::optional<JointModel> model(std::string* error) override {
        if (outside < 1.25 * d) return parts::refuse<JointModel>(error, "the hub is too thin for a key");
        const KeySeat* k = keySeat(d);
        const double L = made(), hubLong = L + 0.25 * d + 4.0, more = 0.6 * d;
        JointPart shaftPart = shaftPiece(FIELD("Shaft"), -hubLong / 2.0 - more, hubLong / 2.0 + more, d);
        JointPart hubPart = hubPiece(FIELD("Hub"), -hubLong / 2.0, hubLong / 2.0, d, outside);
        std::vector<Transform> keys;
        for (int i = 0; i < count; ++i) {
            // The second one under the first.
            const double up = i == 0 ? 1.0 : -1.0;
            Sketch groove = parts::at({0.0, up * d / 2.0, 0.0}, {1, 0, 0}, {0, 0, up});
            toolbox::slot(groove, 0.0, 0.0, k->b, L);
            toolbox::addFeature(shaftPart.part, FeatureType::Cut, toolbox::addSketch(shaftPart.part, std::move(groove)), {{"depth", k->t1}, {"direction", 0.0}});
            // Through the hub from its end; a little over the key.
            Sketch slot = parts::at({hubLong / 2.0, 0.0, 0.0}, {0, 0, up}, {0, up, 0});
            parts::rectangle(slot, -k->b / 2.0, 0.0, k->b / 2.0, d / 2.0 + k->t2);
            toolbox::cutThrough(hubPart.part, std::move(slot), hubLong);
            keys.push_back(parts::along({0.0, up * (d / 2.0 - k->t1), 0.0}, {0, up, 0}));
        }
        std::vector<JointPart> made3 = {std::move(shaftPart), std::move(hubPart)};
        made3.push_back(bought(ToolboxKind::ParallelKey, given(k->b) + " x " + given(k->h), L, std::move(keys)));
        JointView front{"front", true, {across({{-hubLong / 2.0, -outside / 2.0, 0}, {hubLong / 2.0, -outside / 2.0, 0}}, false, true)}};
        JointView end{"right", false, {across({{0, -d / 2.0, 0}, {0, d / 2.0, 0}}, true, false), across({{0, -outside / 2.0, 0}, {0, outside / 2.0, 0}}, true, false, 1)}};
        return modelOf(FIELD("Parallel key"), std::move(made3), {front, end});
    }
};

// --- Press fit -------------------------------------------------------------------------------

class PressStudy : public MachineStudy {
public:
    PressStudy() : MachineStudy("press_fit", FIELD("Press fit"),
                                "Cylindrical interference fit by DIN 7190-1, elastic: least and largest interference of an ISO fit less what the surfaces smooth, pressure, what it holds against torque and axial force, the stress in the hub and in a hollow shaft, the force to press it in and the temperature to shrink it on.") {}
    double d = 50, bore = 0, outside = 90, length = 50, roughShaft = 6.3, roughHub = 10, friction = 0.12, torque = 100, axial = 0, slip = 1.5, yield = 1.2;
    std::string shaft = "C45E+QT", hub = "S355J2", holeClass = "H7", shaftClass = "s6";
    static const std::vector<std::string>& shaftClasses() {
        static const std::vector<std::string> all = {"p6", "r6", "s6", "t6", "u6", "v6", "x6", "u8", "x8", "z8"};
        return all;
    }
    std::vector<SteelField> fields() override {
        return Form()
            .group(FIELD("Shaft and hub"))
            .number("diameter", FIELD("Diameter of the joint"), d, "mm", 3, 500, 1)
            .number("bore", FIELD("Bore of a hollow shaft (0: solid)"), bore, "mm", 0, 490, 1)
            .number("hub_outside", FIELD("Outside diameter of the hub"), outside, "mm", 4, 2000, 1)
            .number("length", FIELD("Length of the joint"), length, "mm", 1, 1000, 1)
            .text("shaft_material", FIELD("Shaft's material"), shaft, materialNames())
            .text("hub_material", FIELD("Hub's material"), hub, materialNames())
            .group(FIELD("Fit"))
            .text("hole_class", FIELD("Hole"), holeClass, {"H6", "H7", "H8"})
            .text("shaft_class", FIELD("Shaft"), shaftClass, shaftClasses())
            .number("shaft_roughness", FIELD("Roughness Rz of the shaft"), roughShaft, "µm", 0, 63, 1)
            .number("hub_roughness", FIELD("Roughness Rz of the hub"), roughHub, "µm", 0, 63, 1)
            .number("friction", FIELD("Friction"), friction, "", 0.03, 0.6, 3)
            .group(FIELD("Loads"))
            .number("torque", FIELD("Torque"), torque, "N·m", 0, 1e6, 1)
            .number("axial", FIELD("Axial load"), axial, "N", 0, 1e7, 0)
            .number("slip_safety", FIELD("Safety against slipping"), slip, "", 1, 5, 2)
            .number("yield_safety", FIELD("Yield safety wanted"), yield, "", 1, 5, 2)
            .take();
    }
    struct Out {
        double least, most, smooth, pLeast, pMost, needed, hub, shaft, press, warm;
    };
    std::optional<Out> work(const std::string& cls) const {
        const auto H = isoDeviations(d, holeClass), s = isoDeviations(d, cls);
        if (!H || !s || outside <= d * 1.05 || bore >= d * 0.95) return std::nullopt;
        Out o{};
        o.most = (*s)[0] - (*H)[1], o.least = (*s)[1] - (*H)[0];
        o.smooth = 0.8 * (roughShaft + roughHub) / 1000.0;
        const Material &I = material(shaft), &A = material(hub);
        const double qi = bore / d, qa = d / outside;
        const double K = A.E / I.E * ((1.0 + qi * qi) / (1.0 - qi * qi) - I.nu) + (1.0 + qa * qa) / (1.0 - qa * qa) + A.nu;
        o.pLeast = std::max(o.least - o.smooth, 0.0) / d * A.E / K, o.pMost = std::max(o.most - o.smooth, 0.0) / d * A.E / K;
        const double area = kPi * d * length;
        o.needed = slip * std::hypot(2000.0 * torque / d, axial) / (friction * area);
        o.hub = (1.0 - qa * qa) / std::sqrt(3.0) * A.Re;
        o.shaft = (bore > 0.0 ? 1.0 - qi * qi : 2.0) / std::sqrt(3.0) * I.Re;
        o.press = o.pMost * area * friction;
        o.warm = 20.0 + (o.most + d / 1000.0) / (A.expansion * 1e-6 * d);
        return o;
    }
    bool holds(const Out& o) const { return o.pLeast >= o.needed && o.pMost * yield <= std::min(o.hub, o.shaft); }
    bool canDesign() const override { return true; }
    bool design() override {
        for (const std::string& hole : {std::string("H7"), std::string("H6"), std::string("H8")}) {
            const std::string was = holeClass;
            holeClass = hole;
            for (const std::string& each : shaftClasses()) {
                const auto o = work(each);
                if (o && holds(*o)) {
                    shaftClass = each;
                    return true;
                }
            }
            holeClass = was;
        }
        return false;
    }
    std::optional<JointReport> report(const Translate& translate) override {
        const Writer tr(translate);
        const auto o = work(shaftClass);
        const std::string title = tr("Press fit") + " Ø" + given(d) + " " + holeClass + "/" + shaftClass;
        if (!o) return refused(tr, translate, title, "DIN 7190-1", fields(), FIELD("there is no such fit for this diameter, or the hub or the shaft is too thin"));
        JointReport out = begin(tr, title, "DIN 7190-1");
        giveFields(out, tr, fields());
        ReportSection s{tr("Worked out"), {}};
        s.lines.push_back({tr("Interference, least / largest"), "U", num(o->least * 1000.0, 0) + " / " + num(o->most * 1000.0, 0), "µm", "ISO 286-1"});
        line(s, tr("Lost by smoothing"), "", o->smooth * 1000.0, 1, "µm", "DIN 7190-1");
        s.lines.push_back({tr("Pressure, least / largest"), "p", num(o->pLeast, 1) + " / " + num(o->pMost, 1), "N/mm²", "DIN 7190-1"});
        const double area = kPi * d * length;
        line(s, tr("Torque it holds, without safety"), "T", o->pLeast * friction * area * d / 2000.0, 0, "N·m");
        line(s, tr("Axial force it holds, without safety"), "F", o->pLeast * friction * area / 1000.0, 1, "kN");
        line(s, tr("Force to press it together, largest"), "Fe", o->press / 1000.0, 1, "kN");
        line(s, tr("Or the hub warmed to, over 20 °C"), "ϑ", o->warm, 0, "°C");
        out.sections.push_back(std::move(s));
        Checks checks{out};
        checks.least(tr("Least pressure against slipping"), o->pLeast, o->needed, "N/mm²", "DIN 7190-1");
        checks.add(tr("Largest pressure in the hub"), o->pMost * yield, o->hub, "N/mm²", o->pMost * yield / o->hub, "DIN 7190-1");
        checks.add(tr("Largest pressure in the shaft"), o->pMost * yield, o->shaft, "N/mm²", o->pMost * yield / o->shaft, "DIN 7190-1");
        std::vector<std::string> notes = {FIELD("the hub as long as the joint, of one thickness; the speed's pull on the hub is left out")};
        if (o->warm > 300.0) notes.push_back(FIELD("so hot a hub loses its hardness: cool the shaft too"));
        if (material(hub).brittle || material(shaft).brittle) notes.push_back(kCastIron);
        done(out, tr, translate, checks.worst, notes);
        return out;
    }
    bool hasModel() const override { return true; }
    std::optional<JointModel> model(std::string* error) override {
        if (!work(shaftClass)) return parts::refuse<JointModel>(error, "there is no such fit for this diameter, or the hub or the shaft is too thin");
        std::vector<JointPart> made = {shaftPiece(FIELD("Shaft"), -0.6 * d, length + 0.6 * d, d, bore), hubPiece(FIELD("Hub"), 0.0, length, d, outside)};
        JointView front{"front", true, {across({{0, -outside / 2.0, 0}, {length, -outside / 2.0, 0}}, false, true)}, {}, {{{length + 0.4 * d, d / 2.0, 0.0}, "Ø" + given(d) + " " + holeClass + "/" + shaftClass}}};
        JointView end{"right", false, {across({{0, -outside / 2.0, 0}, {0, outside / 2.0, 0}}, true, false)}};
        return modelOf(FIELD("Press fit"), std::move(made), {front, end});
    }
};

// --- Spline ----------------------------------------------------------------------------------

struct Spline {
    const char* name;
    int n;
    double d, D, B;
};
const std::vector<Spline>& splines() {  // ISO 14, medium series
    static const std::vector<Spline> all = {{"6 x 11 x 14", 6, 11, 14, 3},   {"6 x 13 x 16", 6, 13, 16, 3.5}, {"6 x 16 x 20", 6, 16, 20, 4},   {"6 x 18 x 22", 6, 18, 22, 5},   {"6 x 21 x 25", 6, 21, 25, 5},
                                            {"6 x 23 x 28", 6, 23, 28, 6},   {"6 x 26 x 32", 6, 26, 32, 6},   {"6 x 28 x 34", 6, 28, 34, 7},   {"8 x 32 x 38", 8, 32, 38, 6},   {"8 x 36 x 42", 8, 36, 42, 7},
                                            {"8 x 42 x 48", 8, 42, 48, 8},   {"8 x 46 x 54", 8, 46, 54, 9},   {"8 x 52 x 60", 8, 52, 60, 10},  {"8 x 56 x 65", 8, 56, 65, 10},  {"8 x 62 x 72", 8, 62, 72, 12},
                                            {"10 x 72 x 82", 10, 72, 82, 12}, {"10 x 82 x 92", 10, 82, 92, 12}, {"10 x 92 x 102", 10, 92, 102, 14}, {"10 x 102 x 112", 10, 102, 112, 16}, {"10 x 112 x 125", 10, 112, 125, 18}};
    return all;
}

class SplineStudy : public MachineStudy {
public:
    SplineStudy() : MachineStudy("spline_joint", FIELD("Spline"),
                                 "Straight-sided splines by ISO 14 (medium series): pressure on the flanks of hub and shaft, twist in the core, at rest or sliding under load. The model is the splined shaft in its hub.") {}
    std::string size = "8 x 32 x 38", shaft = "C45E+QT", hub = "S355J2";
    double outside = 60, length = 40, torque = 500, application = 1.25, safety = 1.5;
    bool sliding = false;
    const Spline& row() const {
        for (const Spline& each : splines()) {
            if (size == each.name) return each;
        }
        return splines()[8];
    }
    std::vector<SteelField> fields() override {
        std::vector<std::string> names;
        for (const Spline& each : splines()) names.push_back(each.name);
        return Form()
            .group(FIELD("Spline"))
            .text("size", FIELD("Splines x inside x outside diameter"), size, names)
            .number("length", FIELD("Length of the joint"), length, "mm", 4, 500, 1)
            .number("hub_outside", FIELD("Outside diameter of the hub"), outside, "mm", 16, 500, 1)
            .text("shaft_material", FIELD("Shaft's material"), shaft, materialNames())
            .text("hub_material", FIELD("Hub's material"), hub, materialNames())
            .flag("sliding", FIELD("The hub slides under load"), sliding)
            .group(FIELD("Loads"))
            .number("torque", FIELD("Torque"), torque, "N·m", 0, 1e6, 1)
            .number("application", FIELD("Application factor KA"), application, "", 1, 4, 2)
            .number("safety", FIELD("Safety wanted"), safety, "", 1, 5, 2)
            .take();
    }
    std::array<double, 3> work() const {  // pressure, what may be, twist in the core
        const Spline& s = row();
        const double h = 0.8 * (s.D - s.d) / 2.0, dm = (s.D + s.d) / 2.0;
        const double p = 2000.0 * torque * application / (dm * h * length * s.n * 0.75);
        const double may = 0.9 * std::min(material(hub).Re, material(shaft).Re) * (sliding ? 0.25 : 1.0);
        return {p, may, 2000.0 * torque * application * 8.0 / (kPi * s.d * s.d * s.d)};
    }
    bool canDesign() const override { return true; }
    bool design() override {
        const std::string was = size;
        for (const Spline& each : splines()) {
            size = each.name;
            const auto o = work();
            if (o[0] * safety <= o[1] && o[2] * safety <= material(shaft).Re / std::sqrt(3.0)) {
                outside = std::max(outside, std::ceil(1.4 * each.D));
                return true;
            }
        }
        size = was;
        return false;
    }
    std::optional<JointReport> report(const Translate& translate) override {
        const Writer tr(translate);
        const std::string title = tr("Spline") + " ISO 14 - " + size;
        if (outside < 1.15 * row().D) return refused(tr, translate, title, "ISO 14", fields(), FIELD("the hub is too thin for the splines"));
        JointReport out = begin(tr, title, "ISO 14");
        giveFields(out, tr, fields());
        const auto o = work();
        Checks checks{out};
        checks.add(tr("Pressure on the flanks"), o[0] * safety, o[1], "N/mm²", o[0] * safety / o[1], "");
        const double may = material(shaft).Re / std::sqrt(3.0);
        checks.add(tr("Twist in the shaft's core"), o[2] * safety, may, "N/mm²", o[2] * safety / may, "");
        std::vector<std::string> notes = {FIELD("three quarters of the splines are taken to carry, eight tenths of their height")};
        if (sliding) notes.push_back(FIELD("sliding under load the flanks wear: a quarter of the pressure is let through; harden and grease them"));
        if (material(hub).brittle || material(shaft).brittle) notes.push_back(kCastIron);
        done(out, tr, translate, checks.worst, notes);
        return out;
    }
    // The outline of the splines: n teeth B wide on a core d, out to D.
    static void teeth(Sketch& sketch, const Spline& s, double play) {
        const double r = s.d / 2.0, R = s.D / 2.0, half = s.B / 2.0 + play;
        const double a = std::asin(half / r), A = std::asin(half / R), pitch = 2.0 * kPi / s.n;
        const auto on = [](double radius, double angle) { return Point2{radius * std::cos(angle), radius * std::sin(angle)}; };
        for (int i = 0; i < s.n; ++i) {
            const double m = pitch * i;
            sketch.lines.push_back({on(r, m - a), on(R, m - A)});
            sketch.arcs.push_back({{0, 0}, on(R, m - A), on(R, m + A)});
            sketch.lines.push_back({on(R, m + A), on(r, m + a)});
            sketch.arcs.push_back({{0, 0}, on(r, m + a), on(r, m + pitch - a)});
        }
    }
    bool hasModel() const override { return true; }
    std::optional<JointModel> model(std::string* error) override {
        const Spline& s = row();
        if (outside < 1.15 * s.D) return parts::refuse<JointModel>(error, "the hub is too thin for the splines");
        const double more = 0.8 * s.D;
        JointPart shaftPart{FIELD("Splined shaft"), parts::steelPart(FIELD("Splined shaft")), {Transform{}}};
        Sketch a = parts::at({-more, 0, 0}, {0, 1, 0}, {0, 0, 1});
        teeth(a, s, 0.0);
        parts::extrude(shaftPart.part, std::move(a), length + 2.0 * more, "Shaft");
        JointPart hubPart{FIELD("Hub"), parts::steelPart(FIELD("Hub")), {Transform{}}};
        Sketch b = parts::at({0, 0, 0}, {0, 1, 0}, {0, 0, 1});
        teeth(b, s, 0.0);
        b.circles.push_back({{0, 0}, outside / 2.0});
        parts::extrude(hubPart.part, std::move(b), length, "Hub");
        JointView front{"front", false, {across({{0, -outside / 2.0, 0}, {length, -outside / 2.0, 0}}, false, true)}};
        JointView end{"right", false, {across({{0, -s.D / 2.0, 0}, {0, s.D / 2.0, 0}}, true, false), across({{0, -outside / 2.0, 0}, {0, outside / 2.0, 0}}, true, false, 1)}};
        return modelOf(FIELD("Spline"), {std::move(shaftPart), std::move(hubPart)}, {front, end});
    }
};

// --- Clamping element ------------------------------------------------------------------------

class LockingStudy : public MachineStudy {
public:
    LockingStudy() : MachineStudy("clamping_element", FIELD("Clamping element"),
                                  "Hub clamped on a plain shaft by two cones drawn together with screws: the torque and axial force it holds, the pressure on shaft and hub, the least outside diameter of the hub.") {}
    ToolboxKind kind = ToolboxKind::LockingAssembly;
    std::string size = "40 x 65", hub = "S355J2", shaft = "C45E+QT";
    double outside = 110, torque = 500, axial = 0, friction = 0.12, safety = 1.5;
    std::vector<SteelField> fields() override {
        return Form()
            .group(FIELD("Shaft and hub"))
            .profile("element", FIELD("Clamping element"), kind, size, {ToolboxKind::LockingAssembly})
            .number("hub_outside", FIELD("Outside diameter of the hub"), outside, "mm", 20, 1000, 1)
            .text("shaft_material", FIELD("Shaft's material"), shaft, materialNames())
            .text("hub_material", FIELD("Hub's material"), hub, materialNames())
            .number("friction", FIELD("Friction"), friction, "", 0.05, 0.3, 3)
            .group(FIELD("Loads"))
            .number("torque", FIELD("Torque"), torque, "N·m", 0, 1e6, 1)
            .number("axial", FIELD("Axial load"), axial, "N", 0, 1e7, 0)
            .number("safety", FIELD("Safety against slipping"), safety, "", 1, 5, 2)
            .take();
    }
    struct Out {
        double d, D, tension, force, pShaft, pHub, hubLeast;
    };
    Out work(const std::string& which) const {
        const auto r = toolbox::machineRow(kind, which);
        // Screws 12.9 tightened to 70 % of their yield; two cones of 14 degrees push outwards and inwards.
        const double As = kPi / 4.0 * std::pow(r[3] * (r[3] < 7 ? 0.858 : r[3] < 11 ? 0.86 : 0.875), 2);
        Out o{};
        o.d = r[0], o.D = r[1], o.tension = 0.7 * 1100.0 * As;
        const double normal = r[4] * o.tension / std::tan(14.0 * kPi / 180.0 + std::atan(0.15));
        const double wide = 0.8 * r[2];
        o.force = friction * normal;
        o.pShaft = normal / (kPi * o.d * wide), o.pHub = normal / (kPi * o.D * wide);
        const double Re = material(hub).Re;
        o.hubLeast = o.pHub < 0.99 * Re ? o.D * std::sqrt((Re + 0.8 * o.pHub) / (Re - 0.8 * o.pHub)) : 1e9;
        return o;
    }
    double wanted(double d) const { return std::hypot(2000.0 * torque / d, axial) * safety; }
    bool canDesign() const override { return true; }
    bool design() override {
        for (const std::string& each : toolboxSizes(kind)) {
            const Out o = work(each);
            if (o.d < work(size).d - 1e-9 || o.force < wanted(o.d) || o.hubLeast > 1e6 || o.pShaft > material(shaft).Re) continue;
            size = each;
            outside = std::max(outside, std::ceil(o.hubLeast / 5.0) * 5.0);
            return true;
        }
        return false;
    }
    std::optional<JointReport> report(const Translate& translate) override {
        const Writer tr(translate);
        const Out o = work(size);
        JointReport out = begin(tr, tr("Clamping element") + " " + size, "");
        giveFields(out, tr, fields());
        const auto r = toolbox::machineRow(kind, size);
        ReportSection s{tr("Worked out"), {}};
        s.lines.push_back({tr("Screws"), "", given(r[4]) + "x M" + given(r[3]) + " - 12.9", "", ""});
        line(s, tr("Tension of a screw"), "Fv", o.tension / 1000.0, 1, "kN");
        line(s, tr("Force it holds along the shaft"), "Fax", o.force / 1000.0, 1, "kN");
        line(s, tr("Torque it holds"), "T", o.force * o.d / 2000.0, 0, "N·m");
        s.lines.push_back({tr("Pressure on the shaft / on the hub"), "p", num(o.pShaft, 0) + " / " + num(o.pHub, 0), "N/mm²", ""});
        out.sections.push_back(std::move(s));
        Checks checks{out};
        checks.add(tr("Slipping on the shaft"), wanted(o.d) / 1000.0, o.force / 1000.0, "kN", wanted(o.d) / o.force, "");
        checks.add(tr("Pressure on the shaft"), o.pShaft, material(shaft).Re, "N/mm²", o.pShaft / material(shaft).Re, "", 0);
        checks.least(tr("Outside diameter of the hub"), outside, std::min(o.hubLeast, 9999.0), "mm", "");
        std::vector<std::string> notes = {FIELD("worked out from the screws and the cones; the maker's table decides"), FIELD("shaft h8 and bore H8, Rz 16 at most; the element does not centre: a guide beside it does")};
        if (material(hub).brittle || material(shaft).brittle) notes.push_back(kCastIron);
        done(out, tr, translate, checks.worst, notes);
        return out;
    }
    bool hasModel() const override { return true; }
    std::optional<JointModel> model(std::string* error) override {
        const auto r = toolbox::machineRow(kind, size);
        const double d = r[0], D = r[1], w = r[2], L = w + 0.6 * d;
        if (outside < D + 6.0) return parts::refuse<JointModel>(error, "the hub is thinner than the element in it");
        const double o = outside / 2.0;
        // Bored D for the element at its front, d behind it as the guide.
        JointPart hubPart = turned(FIELD("Hub"), {{0.0, d / 2.0}, {0.0, o - 1.0}, {1.0, o}, {L - 1.0, o}, {L, o - 1.0}, {L, D / 2.0}, {L - w - 1.0, D / 2.0}, {L - w - 1.0, d / 2.0}});
        std::vector<JointPart> made = {shaftPiece(FIELD("Shaft"), -0.6 * d, L + 0.8 * d, d), std::move(hubPart)};
        made.push_back(bought(kind, size, 0.0, {onShaft(L - w)}));
        JointView front{"front", true, {across({{0, -o, 0}, {L, -o, 0}}, false, true)}};
        JointView end{"right", false, {across({{0, -d / 2.0, 0}, {0, d / 2.0, 0}}, true, false), across({{0, -o, 0}, {0, o, 0}}, true, false, 1)}};
        return modelOf(FIELD("Clamping element"), std::move(made), {front, end});
    }
};

// --- Coupling --------------------------------------------------------------------------------

// The jaw coupling's sizes: torque of the spider 98 Shore A, largest bore, largest speed.
struct Jaw {
    const char* size;
    double torque, bore, speed;
};
const std::vector<Jaw>& jaws() {
    static const std::vector<Jaw> all = {{"14", 12.5, 16, 19000}, {"19", 17, 25, 14000},  {"24", 60, 35, 10600},  {"28", 160, 40, 8500},  {"38", 325, 48, 7100},
                                         {"42", 450, 55, 6000},   {"48", 525, 62, 5600},  {"55", 685, 74, 4750},  {"65", 940, 80, 4250},  {"75", 1920, 95, 3550},
                                         {"90", 3600, 110, 2800}};
    return all;
}

class CouplingStudy : public MachineStudy {
public:
    CouplingStudy() : MachineStudy("coupling", FIELD("Coupling"),
                                   "A shaft coupling chosen by its torque: elastic jaw coupling (DIN 740-2: temperature, starts, shocks), bellows coupling without play for servo drives, or steel disc coupling without play and wear. Finds the smallest size for the torque, both shafts and the speed.") {}
    int kind = 0, shocks = 1;
    std::string jaw = "28";
    ToolboxKind bellowsKind = ToolboxKind::BellowsCoupling;
    std::string bellowsSize = "60 Nm - 25";
    ToolboxKind discKind = ToolboxKind::DiscCoupling;
    std::string discSize = "120 Nm - 28";
    double torque = 50, peak = 120, rpm = 1450, a = 28, b = 32, temperature = 40, starts = 30;
    std::vector<SteelField> fields() override {
        std::vector<std::string> sizes;
        for (const Jaw& each : jaws()) sizes.push_back(each.size);
        return Form()
            .group(FIELD("Coupling"))
            .choice("kind", FIELD("Kind"), kind, {{"jaw", FIELD("Elastic jaw coupling")}, {"bellows", FIELD("Bellows coupling, no play")}, {"disc", FIELD("Steel disc coupling, no play")}})
            .text("jaw_size", FIELD("Size"), jaw, sizes)
            .when([this] { return kind == 0; })
            .profile("bellows_size", FIELD("Size"), bellowsKind, bellowsSize, {ToolboxKind::BellowsCoupling})
            .when([this] { return kind == 1; })
            .profile("disc_size", FIELD("Size"), discKind, discSize, {ToolboxKind::DiscCoupling})
            .when([this] { return kind == 2; })
            .group(FIELD("Drive"))
            .number("shaft_a", FIELD("Diameter of the driving shaft"), a, "mm", 3, 110, 0)
            .number("shaft_b", FIELD("Diameter of the driven shaft"), b, "mm", 3, 110, 0)
            .when([this] { return kind == 0; })
            .number("torque", FIELD("Torque"), torque, "N·m", 0, 1e5, 1)
            .number("peak", FIELD("Largest torque, starting or accelerating"), peak, "N·m", 0, 1e5, 1)
            .number("speed", FIELD("Speed"), rpm, "min⁻¹", 0, 30000, 0)
            .choice("shocks", FIELD("Load"), shocks, {{"even", FIELD("Even")}, {"medium", FIELD("Some shocks")}, {"heavy", FIELD("Heavy shocks")}})
            .number("starts", FIELD("Starts an hour"), starts, "", 0, 1000, 0)
            .number("temperature", FIELD("Temperature"), temperature, "°C", -40, 100, 0)
            .take();
    }
    double heat() const { return temperature <= 30 ? 1.0 : temperature <= 40 ? 1.2 : temperature <= 60 ? 1.4 : temperature <= 80 ? 1.8 : 2.2; }
    double often() const { return starts <= 100 ? 1.0 : starts <= 200 ? 1.2 : starts <= 400 ? 1.4 : 1.6; }
    double shock() const { return shocks == 0 ? 1.0 : shocks == 1 ? 1.4 : 1.8; }
    const Jaw& row() const {
        for (const Jaw& each : jaws()) {
            if (jaw == each.size) return each;
        }
        return jaws()[3];
    }
    ToolboxKind metal() const { return kind == 1 ? bellowsKind : discKind; }
    double most() const { return kind == 2 ? 2.0 : 1.0; }  // of its torque while starting
    static double speedOfBellows(double D) { return std::min(10000.0, 35.0 * 60000.0 / (kPi * D)); }  // 35 m/s
    bool canDesign() const override { return true; }
    bool design() override {
        if (kind == 0) {
            for (const Jaw& each : jaws()) {
                if (std::max(a, b) > each.bore || torque * shock() * heat() > each.torque || peak * heat() * often() > 2.0 * each.torque || rpm > each.speed) continue;
                jaw = each.size;
                return true;
            }
            return false;
        }
        for (const std::string& each : toolboxSizes(metal())) {
            const auto r = toolbox::machineRow(metal(), each);
            if (std::fabs(r[3] - a) > 1e-6 || torque * shock() * 1.2 > r[0] || peak * 1.2 > r[0] * most() || rpm > speedOfBellows(r[1])) continue;
            (kind == 1 ? bellowsSize : discSize) = each;
            return true;
        }
        return false;
    }
    std::optional<JointReport> report(const Translate& translate) override {
        const Writer tr(translate);
        const bool elastic = kind == 0;
        const auto r = elastic ? std::vector<double>{} : toolbox::machineRow(metal(), kind == 1 ? bellowsSize : discSize);
        JointReport out = begin(tr, elastic ? tr("Elastic jaw coupling") + " " + jaw : kind == 1 ? tr("Bellows coupling, no play") + " " + bellowsSize : tr("Steel disc coupling, no play") + " " + discSize, elastic ? "DIN 740-2" : "");
        giveFields(out, tr, fields());
        Checks checks{out};
        ReportSection s{tr("Worked out"), {}};
        std::vector<std::string> notes;
        if (elastic) {
            const Jaw& row_ = row();
            line(s, tr("Torque of the coupling / largest"), "TKN", row_.torque, 1, "N·m", "DIN 740-2");
            s.lines.push_back({tr("Factors: temperature, starts, load"), "Sϑ, SZ, SA", num(heat(), 1) + ", " + num(often(), 1) + ", " + num(shock(), 1), "", "DIN 740-2"});
            out.sections.push_back(std::move(s));
            checks.add(tr("Torque with its factors"), torque * shock() * heat(), row_.torque, "N·m", torque * shock() * heat() / row_.torque, "DIN 740-2");
            checks.add(tr("Largest torque with its factors"), peak * heat() * often(), 2.0 * row_.torque, "N·m", peak * heat() * often() / (2.0 * row_.torque), "DIN 740-2");
            checks.add(tr("Bore for the thicker shaft"), std::max(a, b), row_.bore, "mm", std::max(a, b) / row_.bore, "", 0);
            checks.add(tr("Speed"), rpm, row_.speed, "min⁻¹", rpm / row_.speed, "", 0);
            notes.push_back(FIELD("torques of a red spider of 98 Shore A as the makers of couplings by DIN 740 give them"));
        } else {
            line(s, tr("Torque of the coupling"), "TKN", r[0], 1, "N·m");
            out.sections.push_back(std::move(s));
            checks.add(tr("Torque with its factors"), torque * shock() * 1.2, r[0], "N·m", torque * shock() * 1.2 / r[0], "");
            checks.add(tr("Largest torque"), peak * 1.2, r[0] * most(), "N·m", peak * 1.2 / (r[0] * most()), "");
            if (kind == 2) notes.push_back(FIELD("two packs of discs with a spacer between them take a small offset of the shafts besides an angle"));
            checks.add(tr("Speed"), rpm, speedOfBellows(r[1]), "min⁻¹", rpm / speedOfBellows(r[1]), "", 0);
            if (std::fabs(r[3] - a) > 1e-6) {
                notes.push_back(FIELD("the coupling's bore is not the shaft's diameter"));
                checks.worst = std::max(checks.worst, 1.01);
            }
        }
        done(out, tr, translate, checks.worst, notes);
        return out;
    }
};

// --- Preloaded bolt --------------------------------------------------------------------------

struct Screw {
    const char* name;
    double d, P, head, hole;  // the head's bearing diameter; the hole, medium (ISO 273)
};
const std::vector<Screw>& screws() {
    static const std::vector<Screw> all = {{"M5", 5, 0.8, 6.88, 5.5},     {"M6", 6, 1, 8.88, 6.6},       {"M8", 8, 1.25, 11.63, 9},     {"M10", 10, 1.5, 14.63, 11},   {"M12", 12, 1.75, 16.63, 13.5},
                                           {"M14", 14, 2, 19.64, 15.5},   {"M16", 16, 2, 22.49, 17.5},   {"M18", 18, 2.5, 25.34, 20},   {"M20", 20, 2.5, 28.19, 22},   {"M22", 22, 2.5, 31.71, 24},
                                           {"M24", 24, 3, 33.61, 26},     {"M27", 27, 3, 38, 30},        {"M30", 30, 3.5, 42.75, 33},   {"M36", 36, 4, 51.11, 39}};
    return all;
}

class BoltStudy : public MachineStudy {
public:
    BoltStudy() : MachineStudy("preloaded_bolt", FIELD("Preloaded bolt"),
                               "One tightened bolt by VDI 2230-1: resilience of bolt and plates, the load factor, settling, the tightening torque, the clamping force left, stress tightened and at work, the alternating stress, the pressure under the head, slipping.") {}
    std::string size = "M12", strength = "8.8", plate = "S355J2";
    bool nut = true;
    double grip = 40, wide = 60, tension = 10000, tensionLow = 0, shear = 0, joint = 0.12, clamp = 0, thread = 0.12, tighten = 1.6, inlet = 0.5;
    int faces = 1;
    std::vector<SteelField> fields() override {
        std::vector<std::string> sizes;
        for (const Screw& each : screws()) sizes.push_back(each.name);
        return Form()
            .group(FIELD("Bolt"))
            .text("size", FIELD("Size"), size, sizes)
            .text("strength", FIELD("Strength class"), strength, {"8.8", "10.9", "12.9", "A2-70", "A4-80"})
            .flag("nut", FIELD("Through, with a nut"), nut)
            .number("friction", FIELD("Friction in the thread and under the head"), thread, "", 0.04, 0.35, 3)
            .number("tightening", FIELD("Tightening factor αA (torque wrench 1.6)"), tighten, "", 1, 4, 2)
            .group(FIELD("Plates"))
            .number("grip", FIELD("Clamped thickness"), grip, "mm", 2, 1000, 1)
            .number("around", FIELD("Diameter of the plates round the bolt"), wide, "mm", 8, 2000, 1)
            .text("plate_material", FIELD("Material of the plates"), plate, materialNames())
            .whole("faces", FIELD("Faces that can slip"), faces, 1, 6)
            .number("joint_friction", FIELD("Friction between the plates"), joint, "", 0.05, 0.8, 2)
            .group(FIELD("Loads of one bolt"))
            .number("tension", FIELD("Pull along the bolt, largest"), tension, "N", 0, 1e6, 0)
            .number("tension_low", FIELD("Pull along the bolt, least"), tensionLow, "N", -1e6, 1e6, 0)
            .number("shear", FIELD("Force across the bolt"), shear, "N", 0, 1e6, 0)
            .number("clamp", FIELD("Clamping force wanted besides (sealing)"), clamp, "N", 0, 1e6, 0)
            .number("load_inlet", FIELD("Where the pull goes in, n (1 under the head, 0 at the joint)"), inlet, "", 0, 1, 2)
            .take();
    }
    const Screw& row(const std::string& which) const {
        for (const Screw& each : screws()) {
            if (which == each.name) return each;
        }
        return screws()[4];
    }
    struct Out {
        double Rp, As, deltaS, deltaP, phi, settle, needed, most, table, torque, left, reduced, alternating, mayAlternate, under, slipping;
    };
    Out work(const std::string& which) const {
        const Screw& s = row(which);
        Out o{};
        o.Rp = strength == "8.8" ? (s.d <= 16 ? 640 : 660) : strength == "10.9" ? 940 : strength == "12.9" ? 1100 : strength == "A2-70" ? 450 : 600;
        const bool stainless = strength[0] == 'A';
        const double Es = stainless ? 200000.0 : 205000.0, d2 = s.d - 0.6495 * s.P, d3 = s.d - 1.2269 * s.P, d0 = (d2 + d3) / 2.0;
        const double AN = kPi / 4.0 * s.d * s.d, A3 = kPi / 4.0 * d3 * d3;
        o.As = kPi / 4.0 * d0 * d0;
        const Material& m = material(plate);
        const double free = std::min(grip, 2.0 * s.P + std::max(0.0, grip - std::max(0.0, length(s) - (2.0 * s.d + 6.0)))), shank = std::max(0.0, grip - free);
        o.deltaS = (0.5 * s.d / AN + shank / AN + free / A3 + 0.5 * s.d / A3) / Es + (nut ? 0.4 : 0.33) * s.d / (AN * (nut ? Es : m.E));
        // The plates as a cone from the head, and what is left of them as a sleeve.
        const double w = nut ? 1.0 : 2.0, D = std::max(wide, s.head * 1.02), beta = grip / s.head, y = D / s.head;
        const double tangent = nut ? 0.362 + 0.032 * std::log(std::max(beta / 2.0, 0.05)) + 0.153 * std::log(y) : 0.348 + 0.013 * std::log(std::max(beta, 0.05)) + 0.193 * std::log(y);
        const double tan = std::max(tangent, 0.2), full = s.head + w * grip * tan;
        if (D >= full) {
            o.deltaP = 2.0 / (w * m.E * kPi * s.hole * tan) * std::log((s.head + s.hole) * (full - s.hole) / ((s.head - s.hole) * (full + s.hole)));
        } else {
            o.deltaP = (2.0 / (w * s.hole * tan) * std::log((s.head + s.hole) * (D - s.hole) / ((s.head - s.hole) * (D + s.hole))) + 4.0 / (D * D - s.hole * s.hole) * (grip - (D - s.head) / (w * tan))) / (m.E * kPi);
        }
        o.phi = inlet * o.deltaP / (o.deltaS + o.deltaP);
        const double microns = 3.0 + (shear > 0.0 ? 4.5 : 3.0) * (nut ? 2.0 : 1.0) + 2.0 * faces;
        o.settle = microns / 1000.0 / (o.deltaS + o.deltaP);
        o.needed = std::max(shear / (faces * joint), clamp);
        const double least = o.needed + (1.0 - o.phi) * std::max(tension, 0.0) + o.settle;
        o.most = tighten * least;
        const double twist = 1.5 * d2 / d0 * (s.P / (kPi * d2) + 1.155 * thread);
        o.table = o.As * 0.9 * o.Rp / std::sqrt(1.0 + 3.0 * twist * twist);
        o.torque = o.table * (0.16 * s.P + 0.58 * d2 * thread + (s.head + s.hole) / 4.0 * thread) / 1000.0;
        const double largest = o.table + o.phi * std::max(tension, 0.0), grips = o.table * d2 / 2.0 * (s.P / (kPi * d2) + 1.155 * thread), tau = grips / (kPi / 16.0 * d0 * d0 * d0);
        o.reduced = std::hypot(largest / o.As, std::sqrt(3.0) * 0.5 * tau);
        o.alternating = o.phi * std::fabs(tension - tensionLow) / 2.0 / o.As;
        o.mayAlternate = 0.85 * (150.0 / s.d + 45.0);
        o.under = largest / (kPi / 4.0 * (s.head * s.head - s.hole * s.hole));
        o.left = o.table / tighten - (1.0 - o.phi) * std::max(tension, 0.0) - o.settle;
        o.slipping = shear > 0.0 ? o.left * faces * joint / shear : 99.0;
        return o;
    }
    // The bolt's length: washers on both sides, the nut and two threads past it; or 1.5 d into the part.
    double length(const Screw& s) const {
        const double least = nut ? grip + 0.35 * s.d + 0.9 * s.d + 2.0 * s.P : grip + 1.25 * s.d;
        for (const double each : toolboxLengths(ToolboxKind::HexBoltPartial, s.name)) {
            if (each >= least) return each;
        }
        for (const double each : toolboxLengths(ToolboxKind::HexBolt, s.name)) {
            if (each >= least) return each;
        }
        return std::ceil(least / 10.0) * 10.0;
    }
    bool holds(const Out& o) const {
        return o.most <= o.table && o.reduced <= o.Rp && o.alternating * 1.2 <= o.mayAlternate && o.under <= material(plate).pressure && o.slipping >= 1.2 && o.left >= clamp;
    }
    bool canDesign() const override { return true; }
    bool design() override {
        for (const Screw& each : screws()) {
            if (wide < each.head * 1.02 || !holds(work(each.name))) continue;
            size = each.name;
            return true;
        }
        return false;
    }
    std::optional<JointReport> report(const Translate& translate) override {
        const Writer tr(translate);
        const Screw& s = row(size);
        const std::string title = tr("Preloaded bolt") + " " + size + " - " + strength;
        if (wide < s.head) return refused(tr, translate, title, "VDI 2230-1", fields(), FIELD("the plates are smaller than the bolt's head"));
        const Out o = work(size);
        JointReport out = begin(tr, title, "VDI 2230-1");
        // The joint's diagram: the force over what the bolt and the plates give.
        {
            ReportFigure f;
            f.caption = tr("Joint diagram: force of the bolt and of the plates over their stretch");
            const double FM = o.table, a = FM * o.deltaS, b = FM * o.deltaP, k = 100.0 / (a + b), v = 60.0 / (1.35 * FM), FS = o.phi * tension, FP = (1.0 - o.phi) * tension;
            stroke(f, {{0, 0}, {105, 0}}, Pen::Light), stroke(f, {{0, 0}, {0, 62}}, Pen::Light);
            stroke(f, {{0, 0}, {a * k, FM * v}, {(a + FS * o.deltaS) * k, (FM + FS) * v}}, Pen::Good);
            stroke(f, {{a * k, FM * v}, {(a + b) * k, 0}}, Pen::Bad);
            const double x = (a + FS * o.deltaS) * k;
            stroke(f, {{x, (FM - FP) * v}, {x, (FM + FS) * v}});
            f.labels.push_back({{a * k - 2, FM * v + 1}, "FM = " + num(FM / 1000.0, 1) + " kN", 2, Pen::Good});
            f.labels.push_back({{x + 2, (FM + FS / 2 - FP / 2) * v}, "FA = " + num(tension / 1000.0, 1) + " kN", 0, Pen::Heavy});
            f.labels.push_back({{(a + 0.6 * b) * k + 3, 0.42 * FM * v}, "FK = " + num((FM - FP) / 1000.0, 1) + " kN", 0, Pen::Bad});
            out.figures.push_back(std::move(f));
        }
        giveFields(out, tr, fields());
        ReportSection w{tr("Worked out"), {}};
        w.lines.push_back({tr("Resilience of the bolt / of the plates"), "δS / δP", num(o.deltaS * 1e6, 3) + " / " + num(o.deltaP * 1e6, 3), "10⁻⁶ mm/N", "VDI 2230 5.1"});
        line(w, tr("Load factor"), "Φn", o.phi, 3, "", "VDI 2230 5.3");
        line(w, tr("Force lost by settling"), "FZ", o.settle / 1000.0, 2, "kN", "VDI 2230 5.4.2");
        line(w, tr("Clamping force needed"), "FKerf", o.needed / 1000.0, 2, "kN");
        line(w, tr("Preload the class allows, 90 % of yield"), "FM", o.table / 1000.0, 1, "kN", "VDI 2230 5.4.3");
        line(w, tr("Tightening torque"), "MA", o.torque, o.torque < 20.0 ? 1 : 0, "N·m", "VDI 2230 5.4.3");
        line(w, tr("Clamping force left at the least"), "FKR", o.left / 1000.0, 2, "kN");
        line(w, tr("Length of the bolt"), "l", length(s), 0, "mm");
        out.sections.push_back(std::move(w));
        Checks checks{out};
        checks.add(tr("Preload needed at assembly"), o.most / 1000.0, o.table / 1000.0, "kN", o.most / o.table, "VDI 2230 R5-R7");
        checks.add(tr("Stress at work"), o.reduced, o.Rp, "N/mm²", o.reduced / o.Rp, "VDI 2230 R8", 0);
        checks.add(tr("Alternating stress, safety 1.2"), 1.2 * o.alternating, o.mayAlternate, "N/mm²", 1.2 * o.alternating / o.mayAlternate, "VDI 2230 R9");
        checks.add(tr("Pressure under the head"), o.under, material(plate).pressure, "N/mm²", o.under / material(plate).pressure, "VDI 2230 R10", 0);
        if (shear > 0.0) checks.least(tr("Slipping: safety"), std::max(o.slipping, 0.0), 1.2, "", "VDI 2230 R12", 2);
        std::vector<std::string> notes = {FIELD("the bolt is pulled along its axis, in the middle of the pressed faces; a pull beside it bends the bolt and is to be reckoned apart")};
        if (!nut) notes.push_back(FIELD("the thread in the part has to be 1.25 d deep in steel, 1.5 d in grey iron, 2 d in aluminium"));
        done(out, tr, translate, checks.worst, notes);
        return out;
    }
    bool hasModel() const override { return true; }
    std::optional<JointModel> model(std::string* error) override {
        const Screw& s = row(size);
        if (wide < s.head * 1.3) return parts::refuse<JointModel>(error, "the plates are smaller than the bolt's washer");
        const double L = length(s), half = wide / 2.0;
        const auto block = [&](const char* name, double y0, double y1, double hole, double deep) {
            JointPart p{name, parts::steelPart(name), {Transform{}}};
            Sketch b = parts::level(y0);
            parts::rectangle(b, -half, -half, half, half);
            if (deep <= 0.0) b.circles.push_back({{0, 0}, hole / 2.0});
            parts::extrude(p.part, std::move(b), y1 - y0, "Plate");
            if (deep > 0.0) {
                Sketch h = parts::level(y1);
                h.circles.push_back({{0, 0}, hole / 2.0});
                toolbox::cutThrough(p.part, std::move(h), deep);
            }
            return p;
        };
        std::vector<JointPart> made;
        made.push_back(block(FIELD("Upper plate"), nut ? -grip / 2.0 : -grip, 0.0, s.hole, 0.0));
        if (nut) made.push_back(block(FIELD("Lower plate"), -grip, -grip / 2.0, s.hole, 0.0));
        else made.push_back(block(FIELD("Tapped part"), -grip - 2.2 * s.d, -grip, s.d, L - grip + 2.0 * s.P));
        const auto lengths = toolboxLengths(ToolboxKind::HexBoltPartial, s.name);
        const ToolboxKind kind = std::find(lengths.begin(), lengths.end(), L) != lengths.end() ? ToolboxKind::HexBoltPartial : ToolboxKind::HexBolt;
        made.push_back(bought(kind, s.name, L, {Transform{}}));
        if (nut) made.push_back(bought(ToolboxKind::HexNut, s.name, 0.0, {nutUnder(L, grip, s.P)}));
        JointView front{"front", true, {across({{half, 0, 0}, {half, -grip, 0}}, true, false)}, {}, {{{0, 0.6 * s.d, 0}, std::string(s.name) + " - " + strength + ", " + num(work(size).torque, 0) + " Nm"}}};
        JointView top{"top", false, {across({{-half, 0, half}, {half, 0, half}}, false, true)}};
        return modelOf(FIELD("Preloaded bolt"), std::move(made), {front, top});
    }
};

// --- O-ring groove ---------------------------------------------------------------------------

class GrooveStudy : public MachineStudy {
public:
    GrooveStudy() : MachineStudy("o_ring_groove", FIELD("Groove of an O-ring"),
                                 "The groove for an O-ring in a rod's housing or on a piston, at rest or moving: its depth, width and diameters, the ring's squeeze, stretch and how full the groove is (ISO 3601-2). The model is the piston or rod with its ring.") {}
    int where = 0, moving = 0;
    double diameter = 40;
    ToolboxKind kind = ToolboxKind::ORing;
    std::string size = "35 x 3";
    std::vector<SteelField> fields() override {
        return Form()
            .group(FIELD("Seal"))
            .choice("where", FIELD("The groove is"), where, {{"piston", FIELD("in the piston, in a bore")}, {"rod", FIELD("in the housing, round a rod")}})
            .number("diameter", FIELD("Diameter of the bore or rod"), diameter, "mm", 4, 260, 1)
            .choice("moving", FIELD("It"), moving, {{"rest", FIELD("rests")}, {"moves", FIELD("moves to and fro")}})
            .profile("ring", FIELD("O-ring"), kind, size, {ToolboxKind::ORing})
            .take();
    }
    struct Out {
        double inside, cord, depth, width, bottom, squeeze, stretch, full, corner;
    };
    Out work(const std::string& which) const {
        const auto r = toolbox::machineRow(kind, which);
        Out o{};
        o.inside = r[0], o.cord = r[1];
        const double squeeze = moving != 0 ? (o.cord < 2.2 ? 0.17 : o.cord < 4.5 ? 0.14 : 0.12) : (o.cord < 2.2 ? 0.26 : o.cord < 4.5 ? 0.22 : 0.19);
        o.depth = std::round(o.cord * (1.0 - squeeze) * 20.0) / 20.0;
        o.width = std::round(o.cord * 1.33 * 10.0) / 10.0;
        o.bottom = where == 0 ? diameter - 2.0 * o.depth : diameter + 2.0 * o.depth;
        o.squeeze = 1.0 - o.depth / o.cord;
        // On a piston the ring is stretched onto the bottom; round a rod it sits against the bottom from inside.
        o.stretch = where == 0 ? o.bottom / o.inside - 1.0 : (o.inside + 2.0 * o.cord) / o.bottom - 1.0;
        o.full = kPi / 4.0 * o.cord * o.cord / (o.depth * o.width);
        o.corner = o.cord < 3.0 ? 0.3 : 0.6;
        return o;
    }
    bool fits(const Out& o) const { return where == 0 ? o.stretch >= 0.0 && o.stretch <= 0.06 : o.stretch >= -0.001 && o.stretch <= 0.03; }
    bool canDesign() const override { return true; }
    bool design() override {
        // The thickest cord usual for the diameter that fits.
        const double wanted = diameter < 15 ? 1.5 : diameter < 28 ? 2.0 : diameter < 50 ? 3.0 : diameter < 120 ? 4.0 : 5.0;
        double least = 1e9;
        std::string best;
        for (const std::string& each : toolboxSizes(kind)) {
            const Out o = work(each);
            if (!fits(o)) continue;
            const double off = std::fabs(o.cord - wanted) + std::fabs(o.stretch - 0.02);
            if (off < least) least = off, best = each;
        }
        if (best.empty()) return false;
        size = best;
        return true;
    }
    std::optional<JointReport> report(const Translate& translate) override {
        const Writer tr(translate);
        const Out o = work(size);
        JointReport out = begin(tr, tr("Groove of an O-ring") + " " + size + ", Ø" + given(diameter), "ISO 3601-2");
        if (o.bottom <= 0.0) return refused(tr, translate, out.subtitle, "ISO 3601-2", fields(), FIELD("the ring is too thick for this diameter"));
        giveFields(out, tr, fields());
        ReportSection s{tr("Groove"), {}};
        line(s, tr("Depth"), "t", o.depth, 2, "mm", "ISO 3601-2");
        line(s, tr("Width"), "b", o.width, 1, "mm", "ISO 3601-2");
        s.lines.push_back({tr("Diameter of the bottom"), "", num(o.bottom, 1) + (where == 0 ? " h9" : " H9"), "mm", ""});
        s.lines.push_back({tr("The other surface"), "", num(diameter, 1) + (where == 0 ? " H8" : " f7"), "mm", ""});
        line(s, tr("Radius of the bottom's corners"), "r", o.corner, 1, "mm");
        out.sections.push_back(std::move(s));
        Checks checks{out};
        const double most = moving != 0 ? 0.20 : 0.30, least = moving != 0 ? 0.08 : 0.12;
        checks.add(tr("Squeeze, largest"), o.squeeze * 100.0, most * 100.0, "%", o.squeeze / most, "ISO 3601-2");
        checks.least(tr("Squeeze, least"), o.squeeze * 100.0, least * 100.0, "%", "ISO 3601-2");
        checks.add(tr("How full the groove is"), o.full * 100.0, 85.0, "%", o.full / 0.85, "ISO 3601-2");
        const double may = where == 0 ? 0.06 : 0.03;
        checks.add(where == 0 ? tr("Stretch on the piston") : tr("Compression in the housing"), o.stretch * 100.0, may * 100.0, "%", o.stretch < -0.001 ? 99.0 : std::max(o.stretch, 0.0) / may, "ISO 3601-2");
        std::vector<std::string> notes = {FIELD("bevel the edges the ring slides over by 20 degrees; no more than Rz 6.3 on the bottom, Rz 2.5 where it moves")};
        if (o.stretch < -0.001) notes.push_back(FIELD("the ring lies loose in its groove: a smaller one"));
        done(out, tr, translate, checks.worst, notes);
        return out;
    }
    bool hasModel() const override { return true; }
    std::optional<JointModel> model(std::string* error) override {
        const Out o = work(size);
        if (o.bottom <= 2.0) return parts::refuse<JointModel>(error, "the ring is too thick for this diameter");
        const double R = diameter / 2.0, b = o.bottom / 2.0, w = o.width / 2.0, L = std::max(4.0 * o.width, 0.5 * diameter);
        std::vector<JointPart> made;
        if (where == 0) {
            made.push_back(turned(FIELD("Piston"), {{-L, 0}, {-L, R - 1.0}, {-L + 1.0, R}, {-w, R}, {-w, b}, {w, b}, {w, R}, {L - 1.0, R}, {L, R - 1.0}, {L, 0}}));
            made.push_back(turned(FIELD("Bore"), {{-1.3 * L, R}, {-1.3 * L, R + 0.25 * diameter}, {1.3 * L, R + 0.25 * diameter}, {1.3 * L, R}}));
        } else {
            made.push_back(turned(FIELD("Housing"), {{-L, R}, {-L, b + 0.2 * diameter}, {L, b + 0.2 * diameter}, {L, R}, {w, R}, {w, b}, {-w, b}, {-w, R}}));
            made.push_back(turned(FIELD("Rod"), {{-1.5 * L, 0}, {-1.5 * L, R - 1.0}, {-1.5 * L + 1.0, R}, {1.5 * L - 1.0, R}, {1.5 * L, R - 1.0}, {1.5 * L, 0}}));
        }
        // The ring as it lies squeezed: as high as the groove is deep, as wide as its section then needs.
        const double wideRing = std::min(kPi / 4.0 * o.cord * o.cord / o.depth, 0.96 * o.width) / 2.0, lo = where == 0 ? b : R, hi = lo + o.depth, m = std::min(0.3 * o.depth, 0.8 * wideRing);
        JointPart ring = turned(FIELD("O-ring"), {{-wideRing + m, lo}, {wideRing - m, lo}, {wideRing, lo + m}, {wideRing, hi - m}, {wideRing - m, hi}, {-wideRing + m, hi}, {-wideRing, hi - m}, {-wideRing, lo + m}});
        ring.name = toolboxDesignation(Standard::Iso, kind, size, 0.0);
        Appearance look = ring.part.appearance();
        look.material = "rubber";
        ring.part.setAppearance(look);
        ring.part.setName(ring.name);
        made.push_back(std::move(ring));
        JointView front{"front", true, {across({{-w, -diameter / 2.0, 0}, {w, -diameter / 2.0, 0}}, false, true)}};
        JointView end{"right"};
        return modelOf(FIELD("Groove of an O-ring"), std::move(made), {front, end});
    }
};

}  // namespace

void addJoiningStudies(std::vector<std::unique_ptr<SteelStudy>>& all) {
    all.push_back(std::make_unique<KeyStudy>());
    all.push_back(std::make_unique<PressStudy>());
    all.push_back(std::make_unique<SplineStudy>());
    all.push_back(std::make_unique<LockingStudy>());
    all.push_back(std::make_unique<CouplingStudy>());
    all.push_back(std::make_unique<BoltStudy>());
    all.push_back(std::make_unique<GrooveStudy>());
}

}  // namespace ctrl3d::core::machine
