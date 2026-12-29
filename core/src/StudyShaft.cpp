// Rolling bearings by their life (ISO 281) and stepped shafts: bending in two planes, twist, deflection,
// critical speed, fatigue at every step by DIN 743, their bearings, the shaft as a part with its keys.

#include <map>
#include <optional>

#include "StudyMachine.h"
#include "ctrl3d/core/Drawing.h"

namespace ctrl3d::core::machine {

const std::vector<ShaftSteel>& shaftSteels() {
    static const std::vector<ShaftSteel> all = {{"S235JR", 360, 235, 180, 105, 210000},   {"E295", 490, 295, 245, 145, 210000},      {"E335", 590, 335, 290, 180, 210000},      {"S355J2", 510, 355, 255, 150, 210000},
                                                {"C45E+QT", 700, 490, 350, 210, 210000},  {"42CrMo4+QT", 1100, 900, 550, 330, 210000}, {"34CrNiMo6+QT", 1200, 1000, 600, 360, 210000}, {"16MnCr5", 1000, 695, 500, 300, 210000},
                                                {"1.4301", 540, 230, 240, 140, 200000},   {"1.4057+QT", 800, 600, 400, 240, 215000}};
    return all;
}
std::vector<std::string> shaftSteelNames() {
    std::vector<std::string> names;
    for (const ShaftSteel& each : shaftSteels()) names.push_back(each.name);
    return names;
}
const ShaftSteel& shaftSteel(const std::string& name) {
    for (const ShaftSteel& each : shaftSteels()) {
        if (name == each.name) return each;
    }
    return shaftSteels()[4];
}

const KeySeat* keySeat(double shaft) {
    static const std::vector<KeySeat> all = {{10, 12, 4, 4, 2.5, 1.8},  {12, 17, 5, 5, 3, 2.3},     {17, 22, 6, 6, 3.5, 2.8},  {22, 30, 8, 7, 4, 3.3},    {30, 38, 10, 8, 5, 3.3},   {38, 44, 12, 8, 5, 3.3},
                                             {44, 50, 14, 9, 5.5, 3.8}, {50, 58, 16, 10, 6, 4.3},   {58, 65, 18, 11, 7, 4.4},  {65, 75, 20, 12, 7.5, 4.9}, {75, 85, 22, 14, 9, 5.4},  {85, 95, 25, 14, 9, 5.4},
                                             {95, 110, 28, 16, 10, 6.4}, {110, 130, 32, 18, 11, 7.4}, {130, 150, 36, 20, 12, 8.4}, {150, 170, 40, 22, 13, 9.4}, {170, 200, 45, 25, 15, 10.4}};
    for (const KeySeat& each : all) {
        if (shaft > each.from && shaft <= each.to) return &each;
    }
    return nullptr;
}

const std::vector<ToolboxKind>& bearingKinds() {
    static const std::vector<ToolboxKind> all = {ToolboxKind::BallBearing, ToolboxKind::AngularBearing, ToolboxKind::SelfAligningBearing, ToolboxKind::CylindricalBearing,
                                                 ToolboxKind::TaperedBearing, ToolboxKind::SphericalBearing, ToolboxKind::NeedleBearing, ToolboxKind::ThrustBearing};
    return all;
}

namespace {

double between(double x, const std::vector<std::array<double, 2>>& table) {
    if (x <= table.front()[0]) return table.front()[1];
    for (std::size_t i = 1; i < table.size(); ++i) {
        if (x <= table[i][0]) {
            const double t = (std::log(x) - std::log(table[i - 1][0])) / (std::log(table[i][0]) - std::log(table[i - 1][0]));
            return table[i - 1][1] + t * (table[i][1] - table[i - 1][1]);
        }
    }
    return table.back()[1];
}

}  // namespace

BearingLife bearingLife(const BearingData& b, const BearingUse& use) {
    BearingLife out;
    const double Fr = std::fabs(use.radial) / 1000.0, Fa = std::fabs(use.axial) / 1000.0;
    if (b.thrust) {
        out.X = 0.0, out.Y = 1.0, out.P = Fa, out.P0 = Fa;
    } else if (b.f0 > 0.0) {
        // Deep groove ball bearings: e and Y follow the axial load (ISO 281 table 3).
        const double load = std::max(b.f0 * Fa / b.C0, 1e-6);
        out.e = between(load, {{0.172, 0.19}, {0.345, 0.22}, {0.689, 0.26}, {1.03, 0.28}, {1.38, 0.30}, {2.07, 0.34}, {3.45, 0.38}, {5.17, 0.42}, {6.89, 0.44}});
        if (Fr <= 0.0 || Fa / Fr > out.e) {
            out.X = 0.56;
            out.Y = between(load, {{0.172, 2.30}, {0.345, 1.99}, {0.689, 1.71}, {1.03, 1.55}, {1.38, 1.45}, {2.07, 1.31}, {3.45, 1.15}, {5.17, 1.04}, {6.89, 1.00}});
        }
        out.P = std::max(Fr, out.X * Fr + out.Y * Fa);
        out.P0 = std::max(Fr, 0.6 * Fr + 0.5 * Fa);
    } else if (b.e > 0.0) {
        out.e = b.e;
        const bool over = Fr <= 0.0 || Fa / Fr > b.e;
        const bool twoRows = b.Y1 > 0.0;
        if (over) {
            out.X = twoRows ? (b.roller ? 0.67 : 0.65) : (b.roller ? 0.4 : 0.35);
            out.Y = b.Y2;
        } else {
            out.X = 1.0, out.Y = b.Y1;
        }
        out.P = twoRows ? out.X * Fr + out.Y * Fa : std::max(over ? out.X * Fr + out.Y * Fa : Fr, Fr);
        out.P0 = twoRows ? Fr + b.Y0 * Fa : std::max(Fr, 0.5 * Fr + b.Y0 * Fa);
    } else {
        out.P = Fr, out.P0 = Fr;  // cylindrical and needle rollers carry nothing along the shaft
    }
    const double p = b.roller ? 10.0 / 3.0 : 3.0, P = std::max(out.P, 1e-6);
    out.L10 = std::pow(b.C / P, p);
    out.hours = use.rpm > 0.0 ? out.L10 * 1e6 / (60.0 * use.rpm) : 0.0;
    out.safety = out.P0 > 0.0 ? b.C0 / out.P0 : 99.0;
    out.speed = b.speed;
    static const double reliabilities[] = {1.0, 0.64, 0.55, 0.47, 0.37, 0.25};  // ISO 281:2007
    out.a1 = reliabilities[std::clamp(use.reliability, 0, 5)];
    const double middle = (b.d + b.D) / 2.0;
    if (use.viscosity > 0.0 && use.rpm > 0.0) {
        out.nu1 = use.rpm < 1000.0 ? 45000.0 * std::pow(use.rpm, -0.83) / std::sqrt(middle) : 4500.0 / std::sqrt(use.rpm) / std::sqrt(middle);
        out.kappa = std::min(use.viscosity / out.nu1, 4.0);
        const double k = std::max(out.kappa, 0.1);
        // The fatigue load limit by the simple rule of ISO 281 B.3.
        double Cu = b.C0 / (b.roller ? 8.2 : 22.0);
        if (middle > 100.0) Cu *= std::pow(100.0 / middle, b.roller ? 0.3 : 0.5);
        const double load = use.cleanness * Cu / P / (b.thrust ? 3.0 : 1.0);
        double a = 0.0;
        if (b.roller) {
            const double f = k < 0.4 ? 1.5859 - 1.3993 / std::pow(k, 0.054381) : k < 1.0 ? 1.5859 - 1.2348 / std::pow(k, 0.19087) : 1.5859 - 1.2348 / std::pow(k, 0.071739);
            const double inside = 1.0 - f * std::pow(load, 0.4);
            a = inside <= 0.0 ? 50.0 : 0.1 * std::pow(inside, -9.185);
        } else {
            const double f = std::pow(k < 0.4 ? 2.5671 - 2.2649 / std::pow(k, 0.054381) : k < 1.0 ? 2.5671 - 1.9987 / std::pow(k, 0.19087) : 2.5671 - 1.9987 / std::pow(k, 0.071739), 0.83);
            const double inside = 1.0 - f * std::pow(load, 1.0 / 3.0);
            a = inside <= 0.0 ? 50.0 : 0.1 * std::pow(inside, -9.3);
        }
        out.aIso = std::clamp(a, 0.1, 50.0);
    }
    out.modified = out.a1 * out.aIso * out.hours;
    return out;
}

namespace {

constexpr const char* kBearingValues = FIELD("the load ratings are those of the Koyo catalogue BS004EN; another maker's differ by some per cent");

const std::vector<std::pair<std::string, const char*>>& reliabilities() {
    static const std::vector<std::pair<std::string, const char*>> all = {{"90", "90 %"}, {"95", "95 %"}, {"96", "96 %"}, {"97", "97 %"}, {"98", "98 %"}, {"99", "99 %"}};
    return all;
}
const std::vector<std::pair<std::string, const char*>>& cleanness() {
    static const std::vector<std::pair<std::string, const char*>> all = {{"high", FIELD("Very clean: sealed, greased for life")}, {"normal", FIELD("Normal cleanness")}, {"slight", FIELD("A little dirt")}, {"dirty", FIELD("Dirty")}};
    return all;
}
double cleannessOf(int which) {
    static const double values[] = {0.8, 0.5, 0.3, 0.1};
    return values[std::clamp(which, 0, 3)];
}

void writeLife(JointReport& out, Checks& checks, const Writer& tr, const BearingData& b, const BearingLife& life, double hours, double wantedSafety, double rpm, const std::string& before = {}) {
    ReportSection work{before.empty() ? tr("Bearing") : before, {}};
    work.lines.push_back({tr("Bearing"), "", b.name + "  (" + given(b.d) + " x " + given(b.D) + " x " + given(b.width) + ")", "", ""});
    work.lines.push_back({tr("Load ratings, dynamic / static"), "C / C0", given(b.C) + " / " + given(b.C0), "kN", ""});
    if (life.e > 0.0) work.lines.push_back({tr("Axial load factors"), "e / X / Y", num(life.e, 2) + " / " + num(life.X, 2) + " / " + num(life.Y, 2), "", "ISO 281"});
    line(work, tr("Equivalent load, dynamic"), "P", life.P, 3, "kN", "ISO 281");
    line(work, tr("Equivalent load, static"), "P0", life.P0, 3, "kN", "ISO 76");
    line(work, tr("Basic rating life"), "L10", life.L10, 1, "10⁶", "ISO 281");
    if (rpm > 0.0) line(work, tr("Basic rating life"), "L10h", life.hours, 0, "h", "ISO 281");
    if (life.kappa > 0.0) {
        work.lines.push_back({tr("Viscosity needed / ratio"), "ν1 / κ", num(life.nu1, 1) + " / " + num(life.kappa, 2), "", "ISO 281 9.3.3"});
        work.lines.push_back({tr("Factors of reliability and of lubrication"), "a1 / aISO", num(life.a1, 2) + " / " + num(life.aIso, 2), "", "ISO 281 9.2, 9.3"});
        line(work, tr("Modified rating life"), "Lnmh", life.modified, 0, "h", "ISO 281");
    }
    out.sections.push_back(std::move(work));
    const std::string name = before.empty() ? std::string() : before + ": ";
    if (rpm > 0.0) checks.least(name + tr("Life"), life.modified, hours, "h", "ISO 281", 0);
    checks.least(name + tr("Static safety"), life.safety, wantedSafety, "", "ISO 76", 2);
    if (life.speed > 0.0 && rpm > 0.0) checks.add(name + tr("Limiting speed with grease"), rpm, life.speed, "min⁻¹", rpm / life.speed, "", 0);
}

// --- Bearing ---------------------------------------------------------------------------------

class BearingStudy : public SteelStudy {
public:
    ToolboxKind kind = ToolboxKind::BallBearing;
    std::string size = "6306";
    double radial = 2000, axial = 500, rpm = 1450, hours = 20000, safety = 1.0, viscosity = 0.0;
    int reliability = 0, clean = 1;
    const char* id() const override { return "bearing_life"; }
    const char* title() const override { return FIELD("Bearing life"); }
    const char* about() const override {
        return "Rolling bearing by ISO 281 and ISO 76: equivalent loads, basic life, the modified life with reliability, viscosity and cleanness, static safety, limiting speed. Deep groove, angular contact, self-aligning, cylindrical, tapered, spherical, needle and thrust bearings with their ratings.";
    }
    std::vector<SteelField> fields() override {
        return Form()
            .group(FIELD("Bearing"))
            .profile("bearing", FIELD("Bearing"), kind, size, bearingKinds())
            .group(FIELD("Loads"))
            .number("radial", FIELD("Radial load"), radial, "N", 0, 5e6, 0)
            .number("axial", FIELD("Axial load"), axial, "N", 0, 5e6, 0)
            .number("speed", FIELD("Speed"), rpm, "min⁻¹", 0, 100000, 0)
            .group(FIELD("Demands"))
            .number("hours", FIELD("Life wanted"), hours, "h", 1, 500000, 0)
            .choice("reliability", FIELD("Reliability"), reliability, reliabilities())
            .number("safety", FIELD("Static safety wanted"), safety, "", 0.3, 10, 2)
            .group(FIELD("Lubrication"))
            .number("viscosity", FIELD("Viscosity where it runs (0: left out)"), viscosity, "mm²/s", 0, 5000, 0)
            .choice("cleanness", FIELD("Cleanness"), clean, cleanness())
            .when([this] { return viscosity > 0.0; })
            .take();
    }
    BearingLife life(const BearingData& b) const { return bearingLife(b, {radial, axial, rpm, reliability, viscosity, cleannessOf(clean)}); }
    bool holds(const BearingData& b) const {
        const bool rollers = kind == ToolboxKind::CylindricalBearing || kind == ToolboxKind::NeedleBearing;
        if (rollers && axial > 0.0) return false;
        const BearingLife l = life(b);
        return (rpm <= 0.0 || l.modified >= hours) && l.safety >= safety && (l.speed <= 0.0 || rpm <= l.speed);
    }
    bool canDesign() const override { return true; }
    bool design() override {
        // The smallest of its kind that holds, no smaller in its bore.
        const auto now = toolboxBearing(kind, size);
        std::string best;
        double least = 1e300;
        for (const std::string& each : toolboxSizes(kind)) {
            const auto b = toolboxBearing(kind, each);
            if (!b || !holds(*b) || (now && b->d < now->d - 1e-9)) continue;
            const double room = (b->d - (now ? now->d : 0.0)) * 1e6 + b->D * b->D * b->width;
            if (room < least) least = room, best = each;
        }
        if (best.empty()) return false;
        size = best;
        return true;
    }
    std::optional<JointReport> report(const Translate& translate) override {
        const auto b = toolboxBearing(kind, size);
        if (!b) return std::nullopt;
        const Writer tr(translate);
        JointReport out = begin(tr, tr("Bearing") + " " + b->name, "ISO 281");
        giveFields(out, tr, fields());
        Checks checks{out};
        writeLife(out, checks, tr, *b, life(*b), hours, safety, rpm);
        std::vector<std::string> notes = {kBearingValues};
        if (b->thrust && radial > 0.0) notes.push_back(FIELD("a thrust ball bearing carries no radial load: another bearing has to"));
        if ((kind == ToolboxKind::CylindricalBearing || kind == ToolboxKind::NeedleBearing) && axial > 0.0) {
            checks.add(tr("Axial load"), axial, 0.0, "N", 99.0, "", 0);
            notes.push_back(FIELD("this bearing holds nothing along the shaft"));
        }
        if (b->C > 0.0 && !b->thrust && life(*b).P < 0.01 * b->C) notes.push_back(FIELD("the load is under a hundredth of C: the rolling elements may slide"));
        done(out, tr, translate, checks.worst, notes);
        return out;
    }
    bool hasModel() const override { return false; }
};

// --- Shaft -----------------------------------------------------------------------------------

// A beam of steps on two supports, bent in one plane: solved by elements.
struct Beam {
    std::vector<double> x, EI, mass;        // nodes; each element's stiffness and mass a mm (kg/mm)
    int a = 0, b = 0;                       // the supports' nodes
    std::vector<double> matrix;             // the half band of the stiffness, factored
    int n = 0;
    static constexpr int kBand = 4;
    double& at(std::vector<double>& m, int row, int column) const { return m[static_cast<std::size_t>(row * kBand + (row - column))]; }

    std::array<std::array<double, 4>, 4> element(std::size_t e, bool masses) const {
        const double L = x[e + 1] - x[e];
        if (masses) {
            const double m = mass[e] * L / 420.0;
            return {{{156 * m, 22 * L * m, 54 * m, -13 * L * m}, {22 * L * m, 4 * L * L * m, 13 * L * m, -3 * L * L * m}, {54 * m, 13 * L * m, 156 * m, -22 * L * m}, {-13 * L * m, -3 * L * L * m, -22 * L * m, 4 * L * L * m}}};
        }
        const double k = EI[e] / (L * L * L);
        return {{{12 * k, 6 * L * k, -12 * k, 6 * L * k}, {6 * L * k, 4 * L * L * k, -6 * L * k, 2 * L * L * k}, {-12 * k, -6 * L * k, 12 * k, -6 * L * k}, {6 * L * k, 2 * L * L * k, -6 * L * k, 4 * L * L * k}}};
    }
    void factor() {
        n = 2 * static_cast<int>(x.size());
        matrix.assign(static_cast<std::size_t>(n * kBand), 0.0);
        for (std::size_t e = 0; e + 1 < x.size(); ++e) {
            const auto k = element(e, false);
            for (int i = 0; i < 4; ++i)
                for (int j = 0; j <= i; ++j) at(matrix, 2 * static_cast<int>(e) + i, 2 * static_cast<int>(e) + j) += k[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)];
        }
        double stiff = 0.0;
        for (int i = 0; i < n; ++i) stiff = std::max(stiff, at(matrix, i, i));
        for (const int support : {a, b}) at(matrix, 2 * support, 2 * support) += stiff * 1e6;
        for (int i = 0; i < n; ++i) {
            for (int j = std::max(0, i - kBand + 1); j <= i; ++j) {
                double sum = at(matrix, i, j);
                for (int k = std::max({0, i - kBand + 1, j - kBand + 1}); k < j; ++k) sum -= at(matrix, i, k) * at(matrix, j, k);
                at(matrix, i, j) = i == j ? std::sqrt(std::max(sum, 1e-30)) : sum / at(matrix, j, j);
            }
        }
    }
    std::vector<double> solve(std::vector<double> f) const {
        auto& m = const_cast<std::vector<double>&>(matrix);
        for (int i = 0; i < n; ++i) {
            for (int k = std::max(0, i - kBand + 1); k < i; ++k) f[static_cast<std::size_t>(i)] -= at(m, i, k) * f[static_cast<std::size_t>(k)];
            f[static_cast<std::size_t>(i)] /= at(m, i, i);
        }
        for (int i = n - 1; i >= 0; --i) {
            for (int k = i + 1; k < std::min(n, i + kBand); ++k) f[static_cast<std::size_t>(i)] -= at(m, k, i) * f[static_cast<std::size_t>(k)];
            f[static_cast<std::size_t>(i)] /= at(m, i, i);
        }
        return f;
    }
};

struct StepCheck {
    double x = 0.0, d = 0.0, D = 0.0, r = 0.0;
    double Mb = 0.0, T = 0.0, axial = 0.0;                // N·m, N
    double sb = 0.0, tau = 0.0, sax = 0.0;                // N/mm²
    double betaS = 1.0, betaT = 1.0, fatigue = 99.0, yield = 99.0;
    bool key = false;
};

class ShaftStudy : public SteelStudy {
public:
    std::vector<double> diameters{25, 30, 40, 35, 30, 25}, lengths{50, 20, 80, 40, 20, 40};
    double fillet = 1.0, roughness = 6.3;
    std::string steel = "C45E+QT";
    double atA = 60, atB = 200;
    ToolboxKind kindA = ToolboxKind::BallBearing, kindB = ToolboxKind::BallBearing;
    std::string sizeA = "6206", sizeB = "6206";
    int fixed = 0;
    std::vector<double> loadsAt{130}, loadsV{-2500}, loadsH{900}, massesAt, masses;
    double axial = 300, torque = 60, torqueFrom = 25, torqueTo = 130, rpm = 750, overload = 1.0;
    int twist = 1;
    std::vector<double> keysAt{25, 110}, keysLong{36, 50};
    double safety = 1.5, yieldSafety = 1.5, hours = 20000;
    int reliability = 0;

    const char* id() const override { return "shaft"; }
    const char* title() const override { return FIELD("Shaft"); }
    const char* about() const override {
        return "A stepped shaft on two bearings, its left end at 0: reactions, moments, stresses, deflection and slope in the bearings, critical speed, fatigue and yield safety at every step and key seat by DIN 743, the bearings' life by ISO 281. Loads act at 'loads_at' mm, 'loads_v' N up and 'loads_h' N across, one for each place; the torque goes in at 'torque_from' and out at 'torque_to'. The model is the shaft with fillets and key seats, its bearings and keys.";
    }
    std::vector<SteelField> fields() override {
        return Form()
            .group(FIELD("Steps from the left"))
            .numbers("diameters", FIELD("Diameters"), diameters, "mm", 3, 500)
            .numbers("lengths", FIELD("Their lengths"), lengths, "mm", 1, 5000)
            .number("fillet", FIELD("Radius in the corners"), fillet, "mm", 0.1, 50, 1)
            .number("roughness", FIELD("Roughness Rz"), roughness, "µm", 0.4, 200, 1)
            .text("steel", FIELD("Steel"), steel, shaftSteelNames())
            .group(FIELD("Bearings"))
            .number("bearing_a_at", FIELD("Bearing A at"), atA, "mm", 0, 20000, 1)
            .profile("bearing_a", FIELD("Bearing A"), kindA, sizeA, bearingKinds())
            .number("bearing_b_at", FIELD("Bearing B at"), atB, "mm", 0, 20000, 1)
            .profile("bearing_b", FIELD("Bearing B"), kindB, sizeB, bearingKinds())
            .choice("fixed", FIELD("The axial load goes into"), fixed, {{"a", FIELD("Bearing A")}, {"b", FIELD("Bearing B")}})
            .group(FIELD("Loads"))
            .numbers("loads_at", FIELD("Forces at"), loadsAt, "mm", 0, 20000)
            .numbers("loads_v", FIELD("Upright, up is positive"), loadsV, "N", -1e7, 1e7)
            .numbers("loads_h", FIELD("Level"), loadsH, "N", -1e7, 1e7)
            .number("axial", FIELD("Axial load"), axial, "N", 0, 1e7, 0)
            .number("torque", FIELD("Torque"), torque, "N·m", 0, 1e7, 1)
            .number("torque_from", FIELD("Torque goes in at"), torqueFrom, "mm", 0, 20000, 1)
            .number("torque_to", FIELD("Torque goes out at"), torqueTo, "mm", 0, 20000, 1)
            .choice("torque_kind", FIELD("The torque"), twist, {{"steady", FIELD("is steady")}, {"pulsing", FIELD("comes and goes")}, {"reversing", FIELD("changes its way")}})
            .number("overload", FIELD("Shocks: largest load over the usual"), overload, "", 1, 5, 2)
            .number("speed", FIELD("Speed"), rpm, "min⁻¹", 0, 100000, 0)
            .numbers("masses_at", FIELD("Masses on it at"), massesAt, "mm", 0, 20000)
            .numbers("masses", FIELD("Masses"), masses, "kg", 0, 100000)
            .group(FIELD("Key seats (DIN 6885)"))
            .numbers("keys_at", FIELD("Middles at"), keysAt, "mm", 0, 20000)
            .numbers("keys_length", FIELD("Lengths of the keys"), keysLong, "mm", 5, 1000)
            .group(FIELD("Demands"))
            .number("safety", FIELD("Fatigue safety wanted"), safety, "", 1, 10, 2)
            .number("yield_safety", FIELD("Yield safety wanted"), yieldSafety, "", 1, 10, 2)
            .number("hours", FIELD("Life wanted"), hours, "h", 1, 500000, 0)
            .choice("reliability", FIELD("Reliability"), reliability, reliabilities())
            .take();
    }

    struct Result {
        double length = 0.0, mass = 0.0;
        std::vector<double> x, Mv, Mh, M, T, bend;   // along the shaft: N·m, mm
        std::array<double, 2> A{}, B{};              // reactions on the shaft, V and H
        double deflection = 0.0, deflectionAt = 0.0, slopeA = 0.0, slopeB = 0.0, critical = 0.0, turn = 0.0;  // mm, rad, rpm, degrees
        std::vector<StepCheck> steps;
    };
    std::size_t stepAt(double at) const {
        double from = 0.0;
        for (std::size_t i = 0; i < diameters.size(); ++i) {
            from += lengths[i];
            if (at < from - 1e-9) return i;
        }
        return diameters.size() - 1;
    }
    double torqueAt(double x) const {
        const double lo = std::min(torqueFrom, torqueTo), hi = std::max(torqueFrom, torqueTo);
        return x >= lo - 1e-6 && x <= hi + 1e-6 ? torque : 0.0;
    }

    std::optional<Result> work(std::string* why = nullptr) const {
        const auto no = [&](const char* text) -> std::optional<Result> {
            if (why != nullptr) *why = text;
            return std::nullopt;
        };
        if (diameters.empty() || diameters.size() != lengths.size()) return no(FIELD("every step needs its diameter and its length"));
        if (loadsAt.size() != loadsV.size() || (!loadsH.empty() && loadsH.size() != loadsAt.size())) return no(FIELD("every force needs its place and its size both ways"));
        if (massesAt.size() != masses.size()) return no(FIELD("every mass needs its place"));
        if (keysAt.size() != keysLong.size()) return no(FIELD("every key needs its place and its length"));
        Result out;
        for (const double l : lengths) out.length += l;
        const auto inside = [&](double x) { return x >= -1e-9 && x <= out.length + 1e-9; };
        if (!inside(atA) || !inside(atB) || std::fabs(atA - atB) < 1.0) return no(FIELD("the bearings have to stand on the shaft, apart from each other"));
        for (const auto* places : {&loadsAt, &massesAt, &keysAt}) {
            for (const double x : *places) {
                if (!inside(x)) return no(FIELD("a load, a mass or a key lies off the shaft"));
            }
        }
        if (torque > 0.0 && (!inside(torqueFrom) || !inside(torqueTo))) return no(FIELD("a load, a mass or a key lies off the shaft"));
        // Nodes where something changes, and enough between them.
        std::vector<double> marks = {0.0, out.length, atA, atB, torqueFrom, torqueTo};
        double at = 0.0;
        for (const double l : lengths) marks.push_back(at += l);
        marks.insert(marks.end(), loadsAt.begin(), loadsAt.end());
        marks.insert(marks.end(), massesAt.begin(), massesAt.end());
        marks.insert(marks.end(), keysAt.begin(), keysAt.end());
        std::sort(marks.begin(), marks.end());
        Beam beam;
        for (const double m : marks) {
            const double x = std::clamp(m, 0.0, out.length);
            if (beam.x.empty()) {
                beam.x.push_back(x);
            } else if (const double gap = x - beam.x.back(); gap > 1e-4) {
                const double from = beam.x.back();
                const int pieces = std::max(1, static_cast<int>(std::ceil(gap / (out.length / 150.0))));
                for (int i = 1; i <= pieces; ++i) beam.x.push_back(i == pieces ? x : from + gap * i / pieces);
            }
        }
        const auto nodeAt = [&](double x) {
            return static_cast<int>(std::min_element(beam.x.begin(), beam.x.end(), [&](double p, double q) { return std::fabs(p - x) < std::fabs(q - x); }) - beam.x.begin());
        };
        const double E = shaftSteel(steel).E;
        for (std::size_t e = 0; e + 1 < beam.x.size(); ++e) {
            const double d = diameters[stepAt((beam.x[e] + beam.x[e + 1]) / 2.0)], area = kPi * d * d / 4.0;
            beam.EI.push_back(E * kPi * std::pow(d, 4) / 64.0);
            beam.mass.push_back(area * 7.85e-6);
            out.mass += area * 7.85e-6 * (beam.x[e + 1] - beam.x[e]);
            if (const double t = torqueAt((beam.x[e] + beam.x[e + 1]) / 2.0); t > 0.0)
                out.turn += t * 1000.0 * (beam.x[e + 1] - beam.x[e]) / (E / 2.6 * kPi * std::pow(d, 4) / 32.0) * 180.0 / kPi;
        }
        beam.a = nodeAt(atA), beam.b = nodeAt(atB);
        beam.factor();
        const std::size_t nodes = beam.x.size();
        // Both planes; the shaft's own weight and the masses in the upright one.
        std::array<std::vector<double>, 2> bent;
        std::array<std::vector<double>, 2> moment;
        for (int plane = 0; plane < 2; ++plane) {
            std::vector<double> f(2 * nodes, 0.0), point(nodes, 0.0);
            const auto& loads = plane == 0 ? loadsV : loadsH;
            for (std::size_t i = 0; i < loads.size(); ++i) point[static_cast<std::size_t>(nodeAt(loadsAt[i]))] += loads[i];
            if (plane == 0) {
                for (std::size_t i = 0; i < masses.size(); ++i) point[static_cast<std::size_t>(nodeAt(massesAt[i]))] -= masses[i] * 9.81;
                for (std::size_t e = 0; e + 1 < nodes; ++e) {
                    const double half = beam.mass[e] * (beam.x[e + 1] - beam.x[e]) * 9.81 / 2.0;
                    point[e] -= half, point[e + 1] -= half;
                }
            }
            for (std::size_t i = 0; i < nodes; ++i) f[2 * i] = point[i];
            bent[static_cast<std::size_t>(plane)] = beam.solve(f);
            // The reactions by the moments about the other support.
            double sum = 0.0, about = 0.0;
            for (std::size_t i = 0; i < nodes; ++i) sum += point[i], about += point[i] * (beam.x[i] - atA);
            const double RB = -about / (atB - atA), RA = -sum - RB;
            out.A[static_cast<std::size_t>(plane)] = RA, out.B[static_cast<std::size_t>(plane)] = RB;
            point[static_cast<std::size_t>(beam.a)] += RA, point[static_cast<std::size_t>(beam.b)] += RB;
            auto& M = moment[static_cast<std::size_t>(plane)];
            M.assign(nodes, 0.0);
            double shear = 0.0;
            for (std::size_t i = 1; i < nodes; ++i) shear += point[i - 1], M[i] = M[i - 1] + shear * (beam.x[i] - beam.x[i - 1]);
        }
        out.x = beam.x, out.Mv = moment[0], out.Mh = moment[1];
        for (std::size_t i = 0; i < nodes; ++i) {
            out.M.push_back(std::hypot(moment[0][i], moment[1][i]) / 1000.0);
            out.T.push_back(torqueAt(beam.x[i]));
            const double sag = std::hypot(bent[0][2 * i], bent[1][2 * i]);
            out.bend.push_back(sag);
            if (sag > out.deflection) out.deflection = sag, out.deflectionAt = beam.x[i];
        }
        const auto slope = [&](int node) { return std::hypot(bent[0][2 * static_cast<std::size_t>(node) + 1], bent[1][2 * static_cast<std::size_t>(node) + 1]); };
        out.slopeA = slope(beam.a), out.slopeB = slope(beam.b);
        // The lowest bending frequency: the shape that masses times itself bends it into, over and over.
        {
            std::vector<double> shape(2 * nodes, 0.0);
            for (std::size_t i = 0; i < nodes; ++i) shape[2 * i] = 1.0 + 0.3 * std::sin(3.0 * static_cast<double>(i) / static_cast<double>(nodes));
            const auto weigh = [&](const std::vector<double>& v) {
                std::vector<double> f(2 * nodes, 0.0);
                for (std::size_t e = 0; e + 1 < nodes; ++e) {
                    const auto m = beam.element(e, true);
                    for (std::size_t i = 0; i < 4; ++i)
                        for (std::size_t j = 0; j < 4; ++j) f[2 * e + i] += m[i][j] * v[2 * e + j];
                }
                for (std::size_t i = 0; i < masses.size(); ++i) f[2 * static_cast<std::size_t>(nodeAt(massesAt[i]))] += masses[i] * v[2 * static_cast<std::size_t>(nodeAt(massesAt[i]))];
                return f;
            };
            double value = 0.0;
            for (int round = 0; round < 60; ++round) {
                const auto f = weigh(shape);
                auto next = beam.solve(f);
                double top = 0.0, bottom = 0.0, large = 0.0;
                const auto g = weigh(next);
                for (std::size_t i = 0; i < 2 * nodes; ++i) top += next[i] * f[i], bottom += next[i] * g[i];
                for (const double v : next) large = std::max(large, std::fabs(v));
                const double now = bottom > 0.0 ? top / bottom : 0.0;  // N/mm over kg: 1000 / s²
                for (double& v : next) v /= std::max(large, 1e-300);
                shape = next;
                if (round > 3 && std::fabs(now - value) < 1e-9 * now) {
                    value = now;
                    break;
                }
                value = now;
            }
            out.critical = std::sqrt(value * 1000.0) * 30.0 / kPi;
        }
        // Every step and every key seat.
        const auto inter = [&](const std::vector<double>& v, double x) {
            for (std::size_t i = 1; i < nodes; ++i) {
                if (x <= beam.x[i] + 1e-9) {
                    const double t = (x - beam.x[i - 1]) / (beam.x[i] - beam.x[i - 1]);
                    return v[i - 1] + t * (v[i] - v[i - 1]);
                }
            }
            return v.back();
        };
        at = 0.0;
        for (std::size_t i = 0; i + 1 < diameters.size(); ++i) {
            at += lengths[i];
            if (std::fabs(diameters[i] - diameters[i + 1]) < 1e-9) continue;
            StepCheck s;
            s.x = at, s.d = std::min(diameters[i], diameters[i + 1]), s.D = std::max(diameters[i], diameters[i + 1]);
            s.r = std::min(fillet, (s.D - s.d) / 2.0 * 0.99);
            s.Mb = inter(out.M, at);
            s.T = std::max(torqueAt(at - 0.01), torqueAt(at + 0.01));
            out.steps.push_back(s);
        }
        for (std::size_t i = 0; i < keysAt.size(); ++i) {
            const double d = diameters[stepAt(keysAt[i])];
            if (keySeat(d) == nullptr) return no(FIELD("there is no key for a shaft so thin or so thick"));
            StepCheck s;
            s.key = true, s.d = s.D = d;
            // The worse end of the seat.
            for (const double end : {keysAt[i] - keysLong[i] / 2.0, keysAt[i] + keysLong[i] / 2.0}) {
                const double x = std::clamp(end, 0.0, out.length);
                if (const double M = inter(out.M, x); M >= s.Mb) s.Mb = M, s.x = x;
            }
            s.T = std::max({torqueAt(keysAt[i]), torqueAt(s.x)});
            out.steps.push_back(s);
        }
        // The place of the largest moment, plain.
        if (const auto big = std::max_element(out.M.begin(), out.M.end()); big != out.M.end() && *big > 0.0) {
            StepCheck s;
            s.x = beam.x[static_cast<std::size_t>(big - out.M.begin())];
            s.d = std::min(diameters[stepAt(std::max(0.0, s.x - 0.01))], diameters[stepAt(s.x + 0.01)]), s.D = s.d;
            s.Mb = *big, s.T = torqueAt(s.x);
            out.steps.push_back(s);
        }
        const double bearingFrom = fixed == 0 ? atA : atB;
        for (StepCheck& s : out.steps) {
            s.axial = axial > 0.0 && (s.x - bearingFrom) != 0.0 ? axial : 0.0;
            fatigue(s);
        }
        std::sort(out.steps.begin(), out.steps.end(), [](const StepCheck& p, const StepCheck& q) { return p.x < q.x; });
        return out;
    }

    // DIN 743: the notch, the size, the surface; bending goes round with the shaft.
    void fatigue(StepCheck& s) const {
        const ShaftSteel& m = shaftSteel(steel);
        const double d = s.d, big = *std::max_element(diameters.begin(), diameters.end());
        const double wb = kPi * d * d * d / 32.0, area = kPi * d * d / 4.0;
        s.sb = s.Mb * 1000.0 / wb, s.tau = s.T * 1000.0 / (2.0 * wb), s.sax = s.axial / area;
        // The hardening reaches less deep in a thick bar (DIN 743-2 table 6), here for quenched and tempered steel.
        const bool tempered = m.Rm >= 650.0;
        const double k1m = big <= (tempered ? 16.0 : 100.0) ? 1.0 : std::max(1.0 - (tempered ? 0.26 * std::log10(big / 16.0) : 0.23 * std::log10(big / 100.0)), 0.6);
        const double k1s = tempered ? (big <= 16.0 ? 1.0 : std::max(1.0 - 0.34 * std::log10(big / 16.0), 0.55)) : (big <= 32.0 ? 1.0 : std::max(1.0 - 0.26 * std::log10(big / 32.0), 0.7));
        const double Rm = m.Rm * k1m, Re = m.Re * k1s;
        double alphaS = 1.0, alphaT = 1.0, nS = 1.0, nT = 1.0;
        if (s.key) {
            s.betaS = 3.0 * std::pow(Rm / 1000.0, 0.38);
            s.betaT = 0.56 * s.betaS + 0.1;
        } else if (s.D > s.d + 1e-9) {
            const double r = std::max(s.r, 0.05), t = (s.D - s.d) / 2.0, rt = r / t, rd = r / d;
            alphaS = 1.0 + 1.0 / std::sqrt(0.62 * rt + 11.6 * rd * (1.0 + 2.0 * rd) * (1.0 + 2.0 * rd) + 0.2 * rt * rt * rt * d / s.D);
            alphaT = 1.0 + 1.0 / std::sqrt(3.4 * rt + 38.0 * rd * (1.0 + 2.0 * rd) * (1.0 + 2.0 * rd) + rt * rt * d / s.D);
            const double phi = d / s.D > 0.67 ? 1.0 / (4.0 * std::sqrt(t / r) + 2.0) : 0.0;
            const double fall = -(0.33 + Re / 712.0);
            nS = 1.0 + std::sqrt(2.3 * (1.0 + phi) / r) * std::pow(10.0, fall);
            nT = 1.0 + std::sqrt(1.15 / r) * std::pow(10.0, fall);
            s.betaS = std::max(alphaS / nS, 1.0), s.betaT = std::max(alphaT / nT, 1.0);
        }
        const double k2 = d <= 7.5 ? 1.0 : 1.0 - 0.2 * std::log10(std::min(d, 150.0) / 7.5) / std::log10(20.0);
        const double kf = std::min(1.0, 1.0 - 0.22 * std::log10(std::max(roughness, 1.0)) * (std::log10(Rm / 20.0) - 1.0)), kft = 0.575 * kf + 0.425;
        const double Ks = s.betaS / k2 + 1.0 / kf - 1.0, Kt = s.betaT / k2 + 1.0 / kft - 1.0;
        const double bWK = m.bend * k1m / Ks, tWK = m.torsion * k1m / Kt;
        const double psiS = bWK / (2.0 * Rm - bWK), psiT = tWK / (2.0 * Rm - tWK);
        const double ta = twist == 0 ? 0.0 : twist == 1 ? s.tau / 2.0 : s.tau, tm = s.tau - ta;
        const double mean = std::sqrt(s.sax * s.sax + 3.0 * tm * tm);
        const double bADK = std::max(bWK - psiS * mean, 0.05 * bWK), tADK = std::max(tWK - psiT * mean / std::sqrt(3.0), 0.05 * tWK);
        const double use = std::hypot(s.sb / bADK, ta / tADK);
        s.fatigue = use > 0.0 ? std::min(1.0 / use, 99.0) : 99.0;
        // Yield: the surface may give a little under bending and torsion of a solid shaft.
        const double held = 1.1 * Re, load = overload * std::sqrt(std::pow(s.sax + s.sb / 1.2, 2) + 3.0 * std::pow(s.tau / 1.2, 2));
        s.yield = load > 0.0 ? std::min(held / load, 99.0) : 99.0;
    }

    // How far a bearing may lean, rad.
    static double leanOf(ToolboxKind kind) {
        switch (kind) {
            case ToolboxKind::SelfAligningBearing: return 0.04;
            case ToolboxKind::SphericalBearing:    return 0.017;
            case ToolboxKind::BallBearing:         return 0.0023;
            case ToolboxKind::AngularBearing:      return 0.0006;
            default:                               return 0.0009;
        }
    }

    bool canDesign() const override { return true; }
    bool design() override {
        // Thicker step by step, the lengths and the bearings' kinds kept.
        const auto enough = [&] {
            const auto r = work();
            return r && std::all_of(r->steps.begin(), r->steps.end(), [&](const StepCheck& s) { return s.fatigue >= safety && s.yield >= yieldSafety; });
        };
        for (int round = 0; round < 40 && !enough(); ++round) {
            for (double& d : diameters) d = d < 30.0 ? d + 1.0 : 5.0 * std::floor(d / 5.0 + 1.0);
        }
        if (!enough()) return false;
        // Bearings that sit on their steps and last.
        const auto r = work();
        for (const bool a : {true, false}) {
            const double d = diameters[stepAt(a ? atA : atB)];
            ToolboxKind& kind = a ? kindA : kindB;
            std::string& size = a ? sizeA : sizeB;
            const auto& R = a ? r->A : r->B;
            std::string best;
            double least = 1e300;
            for (const std::string& each : toolboxSizes(kind)) {
                const auto b = toolboxBearing(kind, each);
                if (!b || std::fabs(b->d - d) > 1e-6) continue;
                const auto life = bearingLife(*b, {std::hypot(R[0], R[1]), (fixed == 0) == a ? axial : 0.0, rpm, reliability, 0.0, 0.5});
                if (rpm > 0.0 && (life.modified < hours || (life.speed > 0.0 && rpm > life.speed))) continue;
                if (life.safety < 1.0) continue;
                if (const double room = b->D * b->D * b->width; room < least) least = room, best = each;
            }
            if (!best.empty()) size = best;
        }
        return true;
    }

    std::optional<JointReport> report(const Translate& translate) override {
        std::string why;
        const auto r = work(&why);
        const Writer tr(translate);
        if (!r) {
            // What is wrong with the numbers, on the page where they are typed.
            return refused(tr, translate, tr("Shaft"), "DIN 743", fields(), why);
        }
        JointReport out = begin(tr, tr("Shaft") + " " + given(r->length) + " mm, " + steel, "DIN 743, ISO 281");
        // The shaft with its bearings, the moment over it and its bend, both blown up.
        ReportFigure figure;
        figure.caption = tr("Shaft, bending moment (N·m) and deflection (mm)");
        double x = 0.0, thick = *std::max_element(diameters.begin(), diameters.end());
        for (std::size_t i = 0; i < diameters.size(); ++i) {
            const double h = diameters[i] / 2.0;
            stroke(figure, {{x, -h}, {x + lengths[i], -h}, {x + lengths[i], h}, {x, h}, {x, -h}});
            x += lengths[i];
        }
        stroke(figure, {{-0.03 * r->length, 0.0}, {1.03 * r->length, 0.0}}, Pen::Light, true);
        const double tall = 0.22 * r->length, up = thick / 2.0 + 0.10 * r->length;
        for (const auto& [at, name] : {std::pair{atA, "A"}, std::pair{atB, "B"}}) {
            const double h = diameters[stepAt(at)] / 2.0, s = 0.03 * r->length;
            stroke(figure, {{at, -h}, {at - s, -h - 1.6 * s}, {at + s, -h - 1.6 * s}, {at, -h}}, Pen::Good);
            figure.labels.push_back({{at, -h - 2.8 * s}, name, 1, Pen::Good});
        }
        const double topM = *std::max_element(r->M.begin(), r->M.end());
        if (topM > 0.0) {
            std::vector<Point2> curve = {{0.0, up}};
            for (std::size_t i = 0; i < r->x.size(); ++i) curve.push_back({r->x[i], up + tall * r->M[i] / topM});
            curve.push_back({r->length, up}), curve.push_back({0.0, up});
            stroke(figure, curve, Pen::Good);
            const std::size_t at = static_cast<std::size_t>(std::max_element(r->M.begin(), r->M.end()) - r->M.begin());
            figure.labels.push_back({{r->x[at], up + 1.12 * tall}, num(topM, 1), 1, Pen::Good});
        }
        if (r->deflection > 0.0) {
            const double base = -thick / 2.0 - 0.16 * r->length;
            std::vector<Point2> curve;
            for (std::size_t i = 0; i < r->x.size(); ++i) curve.push_back({r->x[i], base - 0.5 * tall * r->bend[i] / r->deflection});
            stroke(figure, {{0.0, base}, {r->length, base}}, Pen::Light);
            stroke(figure, curve, Pen::Bad);
            figure.labels.push_back({{r->deflectionAt, base - 0.68 * tall}, num(r->deflection, 3), 1, Pen::Bad});
        }
        out.figures.push_back(std::move(figure));
        giveFields(out, tr, fields());
        ReportSection worked{tr("Worked out"), {}};
        const double RA = std::hypot(r->A[0], r->A[1]), RB = std::hypot(r->B[0], r->B[1]);
        worked.lines.push_back({tr("Reaction in bearing A, upright / level"), "RA", num(r->A[0], 0) + " / " + num(r->A[1], 0), "N", ""});
        worked.lines.push_back({tr("Reaction in bearing B, upright / level"), "RB", num(r->B[0], 0) + " / " + num(r->B[1], 0), "N", ""});
        line(worked, tr("Largest bending moment"), "Mb", topM, 1, "N·m");
        worked.lines.push_back({tr("Largest deflection / where"), "f", num(r->deflection, 4) + " / " + num(r->deflectionAt, 0), "mm", ""});
        worked.lines.push_back({tr("Slope in the bearings A / B"), "", num(r->slopeA * 1000.0, 3) + " / " + num(r->slopeB * 1000.0, 3), "mrad", ""});
        line(worked, tr("Twist from end to end of the torque"), "φ", r->turn, 3, "°");
        line(worked, tr("First critical speed in bending"), "nk", r->critical, 0, "min⁻¹");
        line(worked, tr("Mass of the shaft"), "", r->mass, 2, "kg");
        out.sections.push_back(std::move(worked));
        ReportSection table{tr("Steps and key seats: moment, stresses, notch factors, safeties"), {}};
        for (const StepCheck& s : r->steps) {
            const std::string what = s.key ? tr("Key seat") : s.D > s.d + 1e-9 ? tr("Step") + " " + given(s.d) + " / " + given(s.D) : tr("Largest moment");
            table.lines.push_back({what + ", x = " + num(s.x, 1), "Mb, σb, τt", num(s.Mb, 1) + " N·m, " + num(s.sb, 1) + ", " + num(s.tau, 1) + " N/mm²", "", ""});
            table.lines.push_back({"", "βσ, βτ / SD / SF", num(s.betaS, 2) + ", " + num(s.betaT, 2) + " / " + num(s.fatigue, 2) + " / " + num(s.yield, 2), "", "DIN 743"});
        }
        out.sections.push_back(std::move(table));
        Checks checks{out};
        const auto weakest = std::min_element(r->steps.begin(), r->steps.end(), [](const StepCheck& p, const StepCheck& q) { return p.fatigue < q.fatigue; });
        const auto softest = std::min_element(r->steps.begin(), r->steps.end(), [](const StepCheck& p, const StepCheck& q) { return p.yield < q.yield; });
        if (weakest != r->steps.end()) {
            checks.least(tr("Fatigue safety, least at x =") + " " + num(weakest->x, 0), weakest->fatigue, safety, "", "DIN 743-1", 2);
            checks.least(tr("Yield safety, least at x =") + " " + num(softest->x, 0), softest->yield, yieldSafety, "", "DIN 743-1", 2);
        }
        checks.add(tr("Deflection, a 3000th of the distance of the bearings"), r->deflection, std::fabs(atB - atA) / 3000.0, "mm", r->deflection / (std::fabs(atB - atA) / 3000.0), "", 4);
        std::vector<std::string> notes;
        for (const bool a : {true, false}) {
            const ToolboxKind kind = a ? kindA : kindB;
            const auto b = toolboxBearing(kind, a ? sizeA : sizeB);
            if (!b) continue;
            const std::string name = tr(a ? "Bearing A" : "Bearing B");
            const double slope = a ? r->slopeA : r->slopeB, lean = leanOf(kind);
            checks.add(name + ": " + tr("slope"), slope * 1000.0, lean * 1000.0, "mrad", slope / lean, "", 3);
            const double load = (fixed == 0) == a ? axial : 0.0;
            writeLife(out, checks, tr, *b, bearingLife(*b, {a ? RA : RB, load, rpm, reliability, 0.0, 0.5}), hours, 1.0, rpm, name);
            if (std::fabs(b->d - diameters[stepAt(a ? atA : atB)]) > 1e-6) {
                notes.push_back(a ? FIELD("bearing A does not fit the shaft's diameter where it stands") : FIELD("bearing B does not fit the shaft's diameter where it stands"));
                checks.worst = std::max(checks.worst, 1.01);
            }
            if (load > 0.0 && (kind == ToolboxKind::CylindricalBearing || kind == ToolboxKind::NeedleBearing)) {
                notes.push_back(FIELD("this bearing holds nothing along the shaft"));
                checks.worst = std::max(checks.worst, 99.0);
            }
        }
        if (rpm > 0.0) checks.add(tr("Speed, 0.8 of the critical one"), rpm, 0.8 * r->critical, "min⁻¹", rpm / (0.8 * r->critical), "", 0);
        notes.push_back(FIELD("bending goes round with the shaft: it is taken as fully reversed; the axial load as steady"));
        notes.push_back(FIELD("the bearings are taken stiff, the shaft steel throughout; shear's own deflection is left out"));
        notes.push_back(FIELD("angular contact and tapered bearings push each other along the shaft: that is to be added to the axial load"));
        notes.push_back(kBearingValues);
        done(out, tr, translate, checks.worst, notes);
        return out;
    }

    bool hasModel() const override { return true; }
    std::optional<JointModel> model(std::string* error) override {
        std::string why;
        const auto r = work(&why);
        if (!r) return parts::refuse<JointModel>(error, why);
        JointModel out;
        out.name = FIELD("Shaft");
        out.plates = FIELD("shaft");
        JointPart shaft{FIELD("Shaft"), parts::steelPart(FIELD("Shaft")), {Transform{}}};
        // Turned about X; the corners between the steps rounded, both ends bevelled.
        std::vector<Point2> outline = {{0.0, 0.0}};
        std::vector<double> radii = {0.0};
        const auto put = [&](double px, double py, double radius) { outline.push_back({px, py}), radii.push_back(radius); };
        const double bevel = std::min({1.0, diameters.front() * 0.05, diameters.back() * 0.05});
        put(0.0, diameters.front() / 2.0 - bevel, 0.0);
        put(bevel, diameters.front() / 2.0, 0.0);
        double x = 0.0;
        for (std::size_t i = 0; i + 1 < diameters.size(); ++i) {
            x += lengths[i];
            const double r0 = diameters[i] / 2.0, r1 = diameters[i + 1] / 2.0;
            if (std::fabs(r0 - r1) < 1e-9) continue;
            const double round = std::min({fillet, std::fabs(r0 - r1) * 0.95, lengths[i] * 0.45, lengths[i + 1] * 0.45});
            put(x, r0, r1 > r0 ? round : 0.0);
            put(x, r1, r1 > r0 ? 0.0 : round);
        }
        put(r->length - bevel, diameters.back() / 2.0, 0.0);
        put(r->length, diameters.back() / 2.0 - bevel, 0.0);
        put(r->length, 0.0, 0.0);
        Sketch section;
        section.plane = SketchPlane::Front;
        toolbox::rounded(section, outline, radii);
        toolbox::addFeature(shaft.part, FeatureType::Revolve, toolbox::addSketch(shaft.part, std::move(section)), {{"angle", 360.0}, {"axisX", 0.0}, {"axisY", 0.0}, {"axisDirX", 1.0}, {"axisDirY", 0.0}});
        std::map<std::string, JointPart> keys;
        for (std::size_t i = 0; i < keysAt.size(); ++i) {
            const double d = diameters[stepAt(keysAt[i])];
            const KeySeat* seat = keySeat(d);
            // The key's own length, the next one of the series.
            double length = 0.0;
            const std::string size = given(seat->b) + " x " + given(seat->h);
            for (const double each : toolboxLengths(ToolboxKind::ParallelKey, size)) {
                if (each <= keysLong[i] + 1e-6) length = each;
            }
            Sketch groove;
            groove.plane = SketchPlane::Top;
            groove.offset = d / 2.0;
            toolbox::slot(groove, keysAt[i], 0.0, seat->b, length > 0.0 ? length : keysLong[i]);
            toolbox::addFeature(shaft.part, FeatureType::Cut, toolbox::addSketch(shaft.part, std::move(groove)), {{"depth", seat->t1}});
            if (length > 0.0) {
                const std::string name = toolboxDesignation(Standard::Iso, ToolboxKind::ParallelKey, size, length);
                auto& key = keys.try_emplace(name, JointPart{name, *toolboxPart(Standard::Iso, ToolboxKind::ParallelKey, size, length), {}}).first->second;
                key.places.push_back(Transform::translation(keysAt[i], d / 2.0 - seat->t1, 0.0));
            }
        }
        // Its own sheet for the workshop: every diameter with its fit, the steps, the seats cut through.
        JointModel sheet;
        sheet.name = FIELD("Shaft, workshop drawing"), sheet.small = true;
        sheet.parts.push_back(shaft);
        {
            JointView side;
            side.from = "front";
            double at = 0.0;
            for (std::size_t i = 0; i < diameters.size(); ++i) {
                JointDimension d;
                const double x0 = at + 0.72 * lengths[i], r0 = diameters[i] / 2.0;
                d.vertical = d.near = true, d.row = -1, d.prefix = "\xE2\x8C\x80";
                d.points = {{x0, -r0, 0.0}, {x0, r0, 0.0}};
                if (stepAt(atA) == i || stepAt(atB) == i) d.fit = "k6";
                else if (std::any_of(keysAt.begin(), keysAt.end(), [&](double k) { return stepAt(k) == i; })) d.fit = "h7";
                side.dimensions.push_back(d);
                at += lengths[i];
            }
            JointDimension steps, whole;
            const double low = -*std::max_element(diameters.begin(), diameters.end()) / 2.0;
            at = 0.0;
            steps.points.push_back({0.0, low, 0.0});
            for (const double l : lengths) at += l, steps.points.push_back({at, low, 0.0});
            steps.before = whole.before = true, whole.row = 1;
            whole.points = {{0.0, low, 0.0}, {at, low, 0.0}};
            side.dimensions.push_back(steps), side.dimensions.push_back(whole);
            for (std::size_t i = 0; i < keysAt.size(); ++i) {
                const double r0 = diameters[stepAt(keysAt[i])] / 2.0;
                JointDimension one;
                one.points = {{keysAt[i] - keysLong[i] / 2.0, r0, 0.0}, {keysAt[i] + keysLong[i] / 2.0, r0, 0.0}};
                side.dimensions.push_back(one);
            }
            if (fillet > 0.0 && diameters.size() > 1) side.callouts.push_back({{lengths[0], std::min(diameters[0], diameters[1]) / 2.0, 0.0}, "R" + given(fillet), {-14.0, 26.0}});
            sheet.views.push_back(side);
            for (std::size_t i = 0; i < keysAt.size() && i < 4; ++i) {
                const double d = diameters[stepAt(keysAt[i])], big = 0.7 * d;
                const KeySeat* seat = keySeat(d);
                JointView cut;
                cut.from = "right", cut.letter = static_cast<char>('A' + i);
                const double x = keysAt[i] - 0.25 * keysLong[i];  // beside the middle, where the dimensions have their values
                cut.cut = {{{x, -big, 0.0}, {x, big, 0.0}}};
                JointDimension deep, wide;
                deep.vertical = true, deep.points = {{x, -d / 2.0, 0.0}, {x, d / 2.0 - seat->t1, 0.0}};
                wide.points = {{x, d / 2.0, -seat->b / 2.0}, {x, d / 2.0, seat->b / 2.0}}, wide.fit = "P9", wide.before = true;
                cut.dimensions = {deep, wide};
                sheet.views.push_back(cut);
            }
        }
        out.also.push_back(std::move(sheet));
        out.parts.push_back(std::move(shaft));
        for (auto& [name, key] : keys) out.parts.push_back(std::move(key));
        std::map<std::string, JointPart> bearings;
        for (const bool a : {true, false}) {
            const ToolboxKind kind = a ? kindA : kindB;
            const std::string& size = a ? sizeA : sizeB;
            const auto b = toolboxBearing(kind, size);
            auto part = toolboxPart(Standard::Iso, kind, size, 0.0);
            if (!b || !part) continue;
            const std::string name = toolboxDesignation(Standard::Iso, kind, size, 0.0);
            auto& one = bearings.try_emplace(name, JointPart{name, std::move(*part), {}}).first->second;
            const bool fromFace = kind == ToolboxKind::TaperedBearing || kind == ToolboxKind::ThrustBearing;
            const double at = a ? atA : atB;
            // Bearings that open one way look at each other.
            const parts::Vec way = a == (atA < atB) ? parts::Vec{1, 0, 0} : parts::Vec{-1, 0, 0};
            one.places.push_back(parts::along({at - (fromFace ? way[0] * b->width / 2.0 : 0.0), 0, 0}, way));
        }
        for (auto& [name, each] : bearings) out.parts.push_back(std::move(each));
        JointView front;
        front.from = "front";
        JointDimension chain;
        x = 0.0;
        const double low = *std::max_element(diameters.begin(), diameters.end()) / 2.0;
        chain.points.push_back({0.0, -diameters.front() / 2.0, 0.0});
        for (std::size_t i = 0; i < lengths.size(); ++i) x += lengths[i], chain.points.push_back({x, -diameters[i] / 2.0, 0.0});
        chain.before = true, chain.row = 0;
        front.dimensions.push_back(chain);
        JointDimension whole;
        whole.points = {{0.0, -low, 0.0}, {r->length, -low, 0.0}}, whole.before = true, whole.row = 1;
        front.dimensions.push_back(whole);
        JointDimension stand;
        stand.points = {{0.0, low, 0.0}, {atA, low, 0.0}, {atB, low, 0.0}};
        std::sort(stand.points.begin(), stand.points.end());
        front.dimensions.push_back(stand);
        out.views = {front, JointView{"right"}, JointView{"isometric"}};
        out.small = true;
        return out;
    }
};

}  // namespace

void addShaftStudies(std::vector<std::unique_ptr<SteelStudy>>& all) {
    all.push_back(std::make_unique<ShaftStudy>());
    all.push_back(std::make_unique<BearingStudy>());
}

}  // namespace ctrl3d::core::machine
