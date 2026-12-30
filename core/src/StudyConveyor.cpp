// Conveyors from one set of numbers: a belt sliding on its bed, driven rollers, two strands of conveyor
// chain. The pull and the power, the belt or the chain, the drum and its shaft with the bearings, a geared
// motor with a hollow shaft out of the library, and all of it as an assembly on its legs.

#include <map>

#include "StudyMachine.h"
#include "ctrl3d/core/ChainDrive.h"
#include "ctrl3d/core/DriveSizing.h"

namespace ctrl3d::core::machine {

namespace {

using Vec = parts::Vec;

struct Band {
    const char* id;
    const char* name;
    double thick, mass, pull, drum;  // mm; kg/m²; N/mm at 1 % stretch, what it may carry always; least drum, mm
};
const std::vector<Band>& bands() {
    static const std::vector<Band> all = {{"pu1", FIELD("PU, 1 ply, 1.2 mm"), 1.2, 1.3, 5, 15},      {"pvc2", FIELD("PVC, 2 plies, 2 mm"), 2.0, 2.3, 8, 40},
                                          {"pvc2h", FIELD("PVC, 2 plies, 3 mm"), 3.0, 3.4, 12, 60},  {"pvc3", FIELD("PVC, 3 plies, 4.5 mm"), 4.5, 5.2, 20, 100},
                                          {"rubber", FIELD("Rubber EP 250/2, 7 mm"), 7.0, 8.5, 25, 160}};
    return all;
}
// Bearing units UCFL: how far the unit stands off its plate, how long its ears are, C and C0 (kN).
struct Block {
    double d, off, ears, C, C0;
    const char* size;
};
const std::vector<Block>& blocks() {
    static const std::vector<Block> all = {{20, 33.3, 113, 12.8, 6.65, "204"}, {25, 35.8, 130, 14.0, 7.85, "205"}, {30, 40.2, 148, 19.5, 11.3, "206"}, {35, 44.4, 161, 25.7, 15.4, "207"},
                                           {40, 51.2, 175, 29.1, 17.8, "208"}, {45, 52.2, 188, 34.1, 21.3, "209"}, {50, 54.6, 197, 35.1, 23.3, "210"}};
    return all;
}
const Block* blockOf(double shaft) {
    for (const Block& each : blocks()) {
        if (std::fabs(each.d - shaft) < 1e-6) return &each;
    }
    return nullptr;
}

double earsOf(const Block& block) { return block.size == std::string("204") ? 90 : block.size == std::string("205") ? 99 : block.size == std::string("206") ? 117 : block.size == std::string("207") ? 130 : block.size == std::string("208") ? 144 : block.size == std::string("209") ? 148 : 157; }  // from bolt to bolt
double earThread(double shaft) { return shaft < 28 ? 10 : shaft < 33 ? 14 : shaft < 45 ? 14 : 16; }

constexpr double kWeb = 3.0, kFlange = 25.0, kSide = 40.0, kLeg = 50.0;  // the side channel's sheet and flanges; from the belt's edge to the channel; the legs' tube

struct Motor {
    std::string name, form;  // "SK 92172.1 - 63 LP/4 i=15,23", "A"
    double power = 0.0, torque = 0.0, speed = 0.0, mass = 0.0;
    DriveShape shape;
};

class ConveyorStudy : public MachineStudy {
public:
    ConveyorStudy() : MachineStudy("conveyor_design", FIELD("Conveyor"),
                                   "A whole conveyor from its length, width, load and speed: a belt on a slider bed, driven rollers with poly-V belts, or two strands of conveyor chain. Works out the pull, power, torque and speed at the drum, the belt or chain, the drum's bend, its shaft and bearings, chooses a right-angle geared motor with a hollow shaft from the library, and models it with frame, legs, drums, bearings, torque arm and screws, with a drawing.") {}
    int kind = 0;
    double length = 3000, width = 400, height = 800, slope = 0;
    double piece = 10, pieces = 3, pieceLong = 400, speed = 0.3;
    double friction = 0.33, drum = 80, shaft = 25, application = 1.2, hours = 20000;
    int band = 1, legs = 0;
    bool guards = true;
    double roller = 50, pitch = 100;
    int teeth = 8;
    double chainPitch = 63;
    std::string wanted;  // a motor by its name; empty: chosen
    bool takesDrives() const override { return true; }
    void useDrives(std::function<DriveCatalogue()> read) override { m_read = std::move(read), m_known = false; }

    std::vector<SteelField> fields() override {
        std::vector<std::pair<std::string, const char*>> belts;
        for (const Band& each : bands()) belts.push_back({each.id, each.name});
        return Form()
            .group(FIELD("Conveyor"))
            .choice("kind", FIELD("Kind"), kind, {{"belt", FIELD("Belt on a slider bed")}, {"rollers", FIELD("Driven rollers")}, {"chains", FIELD("Two strands of chain")}})
            .number("length", FIELD("Length from axis to axis"), length, "mm", 500, 30000, 0)
            .number("width", FIELD("Width that carries"), width, "mm", 100, 2000, 0)
            .number("height", FIELD("Height of the load over the floor, at the tail"), height, "mm", 250, 3000, 0)
            .number("slope", FIELD("Slope, the head higher"), slope, "°", 0, 30, 1)
            .flag("guards", FIELD("With guards over the points that draw in"), guards)
            .whole("legs", FIELD("Pairs of legs (0: as many as it needs)"), legs, 0, 20)
            .group(FIELD("Load"))
            .number("piece", FIELD("Mass of a piece"), piece, "kg", 0, 5000, 2)
            .number("pieces", FIELD("Pieces on it at once"), pieces, "", 0, 1000, 0)
            .number("piece_length", FIELD("Length of a piece"), pieceLong, "mm", 10, 10000, 0)
            .number("speed", FIELD("Speed"), speed, "m/s", 0.01, 3, 2)
            .number("application", FIELD("Application factor (starting, shocks)"), application, "", 1, 3, 2)
            .group(FIELD("Belt, rollers, chain"))
            .choice("belt", FIELD("Belt"), band, belts)
            .when([this] { return kind == 0; })
            .number("friction", FIELD("Friction of the belt on its bed"), friction, "", 0.05, 1, 2)
            .when([this] { return kind == 0; })
            .number("drum", FIELD("Diameter of the drums"), drum, "mm", 40, 320, 0)
            .when([this] { return kind == 0; })
            .number("roller", FIELD("Diameter of the rollers"), roller, "mm", 40, 89, 0)
            .when([this] { return kind == 1; })
            .number("roller_pitch", FIELD("From roller to roller"), pitch, "mm", 60, 500, 0)
            .when([this] { return kind == 1; })
            .number("chain_pitch", FIELD("Pitch of the chain (ISO 1977)"), chainPitch, "mm", 40, 200, 0)
            .when([this] { return kind == 2; })
            .whole("teeth", FIELD("Teeth of the chain wheels"), teeth, 6, 16)
            .when([this] { return kind == 2; })
            .group(FIELD("Drive shaft"))
            .number("shaft", FIELD("Diameter in the bearings and the gear"), shaft, "mm", 20, 50, 0)
            .number("hours", FIELD("Life wanted"), hours, "h", 100, 200000, 0)
            .take();
    }

    struct Out {
        double load = 0.0, onIt = 0.0, pull = 0.0, torque = 0.0, turns = 0.0, power = 0.0, wheel = 0.0;  // N, kg, N, N·m, rpm, kW, mm
        double tight = 0.0, slack = 0.0, perWidth = 0.0;   // the belt's tension
        double radial = 0.0;                               // on the drive shaft from the belt or chains, N
        double bend = 0.0, stress = 0.0, life = 0.0, sag = 0.0;
        chain::ConveyorRating chains;
        double rollerLoad = 0.0, rollerMay = 0.0, belts = 0.0;
        int rollers = 0;
        std::optional<Motor> motor;
        std::string why;
    };

    int rollerCount() const { return static_cast<int>(std::floor(length / pitch + 1e-9)) + 1; }
    // The rollers run close to the channel, where the nuts of the drive's bearings are.
    bool bearingsMeetRollers() const {
        const Block* block = blockOf(shaft);
        if (block == nullptr) return false;
        const double screw = earsOf(*block) / 2.0, room = roller / 2.0 + (earThread(shaft) < 11 ? 9.3 : earThread(shaft) < 15 ? 12.2 : 13.9) + 1.0;
        for (int k = 1; k < 4; ++k)
            if (std::fabs(k * pitch - screw) < room) return true;
        return false;
    }
    double wheelDiameter() const {
        if (kind == 0) return drum + bands()[static_cast<std::size_t>(band)].thick;
        if (kind == 1) return roller;
        return chainPitch / std::sin(kPi / teeth);
    }
    double webAt() const { return width / 2.0 + (kind == 1 ? 10.0 : kSide); }  // the channels' inner faces
    chain::Conveyor chainOf() const {
        chain::Conveyor c;
        const double a = slope * kPi / 180.0;
        c.length = length, c.rise = length * std::sin(a), c.load = piece * pieces / (length / 1000.0), c.speed = speed, c.teeth = teeth, c.pitch = chainPitch, c.application = application, c.rollers = 'S';
        return c;
    }

    Out work() {
        Out o;
        const double g = 9.81, a = slope * kPi / 180.0;
        o.onIt = piece * pieces;
        o.load = o.onIt * g;
        o.wheel = wheelDiameter();
        const Block* block = blockOf(shaft);
        if (block == nullptr) {
            o.why = FIELD("the drive shaft has to be 20, 25, 30, 35, 40, 45 or 50 mm");
            return o;
        }
        const double lift = o.load * std::sin(a), press = o.load * std::cos(a);
        if (kind == 0) {
            const Band& b = bands()[static_cast<std::size_t>(band)];
            if (drum < shaft + 14.0) {
                o.why = FIELD("the drum is too thin for its shaft");
                return o;
            }
            const double belt = b.mass * width / 1000.0 * length / 1000.0 * g;
            // On the bed with the load, back over its rollers; a tenth more for the drums and the scraper.
            o.pull = (press + belt * std::cos(a)) * friction + belt * 0.05 + lift;
            o.pull = std::max(1.1 * o.pull, 1.1 * belt * friction + 20.0);
            const double grip = std::exp(0.25 * kPi), F = o.pull * application;  // steel drum, half a turn
            o.slack = F / (grip - 1.0) * 1.2, o.tight = F + o.slack, o.perWidth = o.tight / width;
            o.radial = o.tight + o.slack;
        } else if (kind == 1) {
            o.rollers = rollerCount();
            if (bearingsMeetRollers()) {
                o.why = FIELD("the rollers beside the drive meet the screws of its bearings: a wider pitch");
                return o;
            }
            const double each = kPi / 4.0 * (roller * roller - (roller - 3.0) * (roller - 3.0)) * (width + 10.0) * 7.85e-6 + 0.3;
            o.pull = 1.1 * ((press + each * o.rollers * g) * 0.05 + lift) * 1.25 + 5.0;  // the poly-V belts take a fifth of it
            const int under = std::max(1, static_cast<int>(std::floor(pieceLong / pitch)));
            o.rollerLoad = piece * g / std::max(1.0, 0.7 * under);
            // The tube bent between its bearings, 160 N/mm² at most, and what the usual bearing 6002 in it takes.
            const double W = kPi / 32.0 * (std::pow(roller, 4) - std::pow(roller - 3.0, 4)) / roller;
            o.rollerMay = std::min(160.0 * W * 8.0 / (width + 10.0), 2000.0);
            // The drive in the middle: each belt beside it pulls half the rollers.
            o.belts = o.pull * application / 2.0;
            o.radial = 0.6 * piece * g + 2.0 * 300.0;
        } else {
            o.chains = chain::rate(chainOf());
            if (o.chains.chain.empty()) {
                o.why = FIELD("there is no chain of this pitch for the load");
                return o;
            }
            o.pull = o.chains.pull;
            o.radial = o.pull * application * 1.1;
        }
        o.torque = o.pull * o.wheel / 2000.0;
        o.turns = speed * 60000.0 / (kPi * o.wheel);
        o.power = o.pull * speed / 1000.0 / 0.94;
        if (kind == 2 && !o.chains.chain.empty()) o.torque = o.chains.torque, o.turns = o.chains.speed;
        // The drive shaft beside the drum: between the bearing and the drum's end disc, or the wheel.
        const double arm = kind == 2 ? 0.15 * width + kSide : kSide + 12.0;
        const double M = o.radial / 2.0 * arm / 1000.0, T = o.torque * application;
        o.bend = M;
        const double wb = kPi * shaft * shaft * shaft / 32000.0;
        o.stress = std::sqrt(M * M + 0.75 * std::pow(0.7 * T, 2)) / wb;
        o.life = std::pow(block->C * 1000.0 / std::max(o.radial / 2.0 + 100.0, 1.0), 3) * 1e6 / (60.0 * o.turns);
        // The channel between two pairs of legs.
        const double span = legPlaces().size() > 1 ? legPlaces()[1] - legPlaces()[0] : length;
        const double H = channelHeight(), I = (kWeb * H * H * H / 12.0 + 2.0 * kFlange * kWeb * std::pow(H / 2.0, 2));
        const double line_ = (o.load / length + 0.25) / 2.0;
        o.sag = 5.0 * line_ * std::pow(span, 4) / (384.0 * 210000.0 * I);
        o.motor = motorFor(o);
        return o;
    }

    // --- the geared motor ---

    const std::vector<Motor>& known() {
        if (m_known) return m_motors;
        m_known = true;
        m_motors.clear();
        if (!m_read) return m_motors;
        for (const CatalogueMotor& m : m_read().motors) {
            if (!m.geared || m.power <= 0.0 || m.rated <= 0.0) continue;
            for (const auto& [form, shape] : m.forms) {
                // Square to its shaft, hollow for a key, no flange nor shrink disc, with holes in its face.
                if (!shape.angled() || !shape.hollow() || shape.disc > 0.0 || shape.cover > 0.0 || shape.keyWidth <= 0.0 || shape.circle <= 0.0 || shape.thread <= 0.0) continue;
                m_motors.push_back({m.name, form, m.power, m.rated, m.speed, m.mass, shape});
            }
        }
        return m_motors;
    }
    std::optional<Motor> motorFor(const Out& o) {
        // The cheapest that turns within a tenth of the speed and carries the torque: by its power, then its mass.
        const Motor* best = nullptr;
        double least = 1e300;
        for (const Motor& m : known()) {
            const double off = std::fabs(m.speed - o.turns) / o.turns;
            if (std::fabs(m.shape.bore - shaft) > 0.01 || off > 0.12 || m.torque < o.torque * application || m.power < o.power * application) continue;
            const double cost = m.power * 1000.0 + m.mass * 10.0 + off * 600.0;
            if (cost < least) least = cost, best = &m;
        }
        return best == nullptr ? std::nullopt : std::optional<Motor>(*best);
    }

    bool canDesign() const override { return true; }
    bool design() override {
        // The belt that carries the pull, a drum for it, then the shaft with a gear that takes it.
        const auto enough = [&](const Out& o) {
            if (!o.why.empty() || o.stress > 60.0 || o.life < hours) return false;
            if (kind == 0) {
                const Band& b = bands()[static_cast<std::size_t>(band)];
                return o.perWidth <= b.pull && drum >= b.drum;
            }
            return kind == 1 ? o.rollerLoad <= o.rollerMay && o.belts <= 300.0 : o.chains.ok();
        };
        if (kind == 1) {
            pitch = std::clamp(std::floor(pieceLong / 3.0 / 5.0) * 5.0, roller + 10.0, 300.0);
            for (const double each : {50.0, 60.0, 80.0, 89.0}) {
                roller = each, pitch = std::max(pitch, roller + 10.0);
                while (bearingsMeetRollers() && pitch < 300.0) pitch += 5.0;
                const Out o = work();
                if (o.rollerLoad <= o.rollerMay) break;
            }
        }
        const bool has = !known().empty();
        struct Kept {
            int band;
            double shaft, drum;
        };
        std::optional<Kept> without;  // enough by itself, only no gear for it among those installed
        for (std::size_t b = 0; b < (kind == 0 ? bands().size() : 1); ++b) {
            if (kind == 0) {
                if (b < 1 && width > 600) continue;
                band = static_cast<int>(b);
            }
            for (const Block& each : blocks()) {
                shaft = each.d;
                if (kind == 1 && shaft > roller - 15.0) break;
                while (kind == 1 && bearingsMeetRollers() && pitch < 300.0) pitch += 5.0;
                // Of the drums the smallest that is thick enough, then thicker ones: slower, longer for the bearings.
                std::vector<double> drums = {drum};
                if (kind == 0) {
                    const double least = std::max(bands()[b].drum, shaft + 20.0);
                    drums.clear();
                    for (const double D : {40.0, 60.0, 80.0, 100.0, 125.0, 160.0, 200.0, 250.0}) {
                        if (D >= least && drums.size() < 4) drums.push_back(D);
                    }
                }
                for (const double D : drums) {
                    drum = D;
                    const Out o = work();
                    if (!enough(o)) continue;
                    if (!has || o.motor) return true;
                    if (!without) without = Kept{band, shaft, drum};
                }
            }
        }
        if (without) band = without->band, shaft = without->shaft, drum = without->drum;
        return without.has_value();
    }

    std::optional<JointReport> report(const Translate& translate) override {
        const Writer tr(translate);
        static const char* const kinds[] = {FIELD("Belt conveyor"), FIELD("Roller conveyor"), FIELD("Chain conveyor")};
        const std::string title = tr(kinds[kind]) + " " + given(length) + " x " + given(width);
        const Out o = work();
        if (!o.why.empty()) return refused(tr, translate, title, "", fields(), o.why);
        JointReport out = begin(tr, title, kind == 2 ? "ISO 1977" : "");
        giveFields(out, tr, fields());
        ReportSection s{tr("Pull and drive"), {}};
        line(s, tr("Load on it"), "", o.onIt, 1, "kg");
        line(s, tr("Pull at the drive"), "F", o.pull, 0, "N");
        line(s, tr("Torque at the drive shaft"), "T", o.torque, 1, "N·m");
        line(s, tr("Speed of the drive shaft"), "n", o.turns, 1, "min⁻¹");
        line(s, tr("Power the motor has to give, with its factor"), "P", o.power * application, 3, "kW");
        if (o.motor) {
            s.lines.push_back({tr("Geared motor"), "", o.motor->name + " " + o.motor->form, "", ""});
            s.lines.push_back({tr("Its power, torque, speed"), "", given(o.motor->power) + " kW, " + num(o.motor->torque, 0) + " N·m, " + num(o.motor->speed, 0) + " min⁻¹", "", ""});
            line(s, tr("Speed of the load with it"), "v", o.motor->speed * kPi * o.wheel / 60000.0, 3, "m/s");
        }
        out.sections.push_back(std::move(s));
        Checks checks{out};
        std::vector<std::string> notes;
        ReportSection p{tr(kinds[kind]), {}};
        if (kind == 0) {
            const Band& b = bands()[static_cast<std::size_t>(band)];
            p.lines.push_back({tr("Belt tension, tight / slack side"), "F1 / F2", num(o.tight, 0) + " / " + num(o.slack, 0), "N", ""});
            line(p, tr("Length of the belt, endless"), "", 2.0 * length + kPi * o.wheel, 0, "mm");
            line(p, tr("Stretching way at the tail, a hundredth of the length"), "", length / 100.0, 0, "mm");
            checks.add(tr("Pull on the belt"), o.perWidth, b.pull, "N/mm", o.perWidth / b.pull, "");
            checks.least(tr("Drum for this belt"), drum, b.drum, "mm", "", 0);
            if (slope > 18.0) notes.push_back(FIELD("steeper than 18 degrees pieces slide on a smooth belt: one with ribs or cleats"));
        } else if (kind == 1) {
            p.lines.push_back({tr("Rollers"), "", std::to_string(o.rollers) + " x Ø" + given(roller), "", ""});
            const int under = static_cast<int>(std::floor(pieceLong / pitch));
            checks.least(tr("Rollers under a piece"), under, 3.0, "", "", 0);
            checks.add(tr("Load on a roller"), o.rollerLoad, o.rollerMay, "N", o.rollerLoad / o.rollerMay, "", 0);
            checks.add(tr("Pull on the first poly-V belts"), o.belts, 300.0, "N", o.belts / 300.0, "", 0);
            notes.push_back(FIELD("the drive sits in the middle and pulls the rollers both ways by poly-V belts, two to a roller; over 300 N take chains"));
        } else {
            p.lines.push_back({tr("Chain"), "", o.chains.chain, "", "ISO 1977"});
            line(p, tr("Pull on one chain"), "", o.chains.each, 0, "N");
            line(p, tr("Pitch diameter of the wheels"), "", o.wheel, 1, "mm");
            checks.least(tr("Breaking force over the pull"), std::min(o.chains.safety, 999.0), 8.0, "", "ISO 1977");
            for (const std::string& w : o.chains.warnings) {
                if (w.rfind("With ", 0) == 0) notes.push_back(FIELD("so few teeth make the speed swing: the load moves in jerks"));
            }
        }
        line(p, tr("Sag of the side channels between the legs"), "", o.sag, 2, "mm");
        out.sections.push_back(std::move(p));
        checks.add(tr("Stress in the drive shaft"), o.stress, 60.0, "N/mm²", o.stress / 60.0, "");
        checks.least(tr("Life of the bearings of the drive shaft"), o.life, hours, "h", "ISO 281", 0);
        checks.add(tr("Speed"), speed, kind == 0 ? 2.0 : kind == 1 ? 1.0 : 0.6, "m/s", speed / (kind == 0 ? 2.0 : kind == 1 ? 1.0 : 0.6), "", 2);
        const double span = legPlaces().size() > 1 ? legPlaces()[1] - legPlaces()[0] : length;
        checks.add(tr("Sag of the side channels, a 500th"), o.sag, span / 500.0, "mm", o.sag / (span / 500.0), "", 2);
        if (o.motor) {
            checks.add(tr("Torque of the geared motor"), o.torque * application, o.motor->torque, "N·m", o.torque * application / o.motor->torque, "");
        } else {
            notes.push_back(known().empty() ? FIELD("install a maker's geared motors from the library to have one chosen and modelled: right-angle, hollow shaft")
                                            : FIELD("none of the installed geared motors has this bore, speed and torque: another shaft or drum"));
        }
        notes.push_back(guards ? FIELD("the guards close the underside, the ends and the belts of the rollers; what the load itself draws in between it and a frame, and the shaft's end, is to be looked at on the machine (EN 619, EN 620)")
                               : FIELD("the points where a belt, a chain or a roller draws in need guards (EN 619, EN 620, ISO 13857)"));
        if (kind != 1) notes.push_back(FIELD("the shaft's stress is held to 60 N/mm²: S355 or C45 turning under a steady load; work out more under Shaft"));
        done(out, tr, translate, checks.worst, notes);
        return out;
    }

    // --- the model -------------------------------------------------------------------------

    double channelHeight() const {
        const double wheel = kind == 0 ? drum : kind == 1 ? roller : wheelDiameter();
        const double ears = blockOf(shaft) != nullptr ? 0.62 * blockOf(shaft)->ears : 90.0;
        return std::ceil(std::max({120.0, wheel + (kind == 1 ? 60.0 : 80.0), ears + 30.0}) / 10.0) * 10.0;
    }
    double endReach() const { return (kind == 2 ? chainPitch / 2.0 : 0.0) + std::max(wheelDiameter() / 2.0 + 25.0, blockOf(shaft) != nullptr ? blockOf(shaft)->ears / 2.0 + 10.0 : 80.0); }
    std::vector<double> legPlaces() const {
        const auto from = [&](double room) { return std::min(std::max(endReach() + room, 0.12 * length), 0.42 * length); };
        const double in = from(60.0), end = length - from(kind == 1 ? 60.0 : 200.0);  // the torque arm wants its room at the head
        int n = legs > 1 ? legs : std::max(2, static_cast<int>(std::ceil((end - in) / 2500.0 - 1e-9)) + 1);
        // None under the drive in the middle of the rollers.
        if (kind == 1 && n % 2 == 1) ++n;
        std::vector<double> out;
        for (int i = 0; i < n; ++i) out.push_back(in + (end - in) * i / (n - 1));
        return out;
    }
    bool hasModel() const override { return true; }

    std::optional<JointModel> model(std::string* error) override {
        const Out o = work();
        if (!o.why.empty()) return parts::refuse<JointModel>(error, o.why);
        const Block& block = *blockOf(shaft);
        const bool belt = kind == 0, rolls = kind == 1, chains = kind == 2;
        const Band& b = bands()[static_cast<std::size_t>(band)];
        const double thick = belt ? b.thick : 0.0, R = belt ? drum / 2.0 : rolls ? roller / 2.0 : o.wheel / 2.0;
        if (rolls && shaft > roller - 12.0) return parts::refuse<JointModel>(error, "the drive shaft is too thick for the roller");
        const chain::Size* link = chains ? chain::findSize(o.chains.chain) : nullptr;
        // Everything of the conveyor itself is drawn lying from the tail's axis along X, the load at y = 0,
        // and stood at its slope on its legs.
        const double over = belt ? thick : chains && link != nullptr ? link->plate / 2.0 : 0.0;  // of the load over the wheel's radius
        const double axis = -(R + over), web = webAt(), outside = web + kWeb, H = channelHeight();
        const double top = belt ? -thick - kWeb : rolls ? -8.0 : axis + 0.5 * (H - 10.0), bottom = top - H, reach = endReach();
        const double a = slope * kPi / 180.0;
        const Transform lies = Transform::translation(0, height, 0) * Transform::rotation(0, 0, 1, a);
        const double drive = rolls ? pitch * ((rollerCount() - 1) / 2) : length;  // the driven axis
        if (height + bottom * std::cos(a) < 60.0) return parts::refuse<JointModel>(error, "the load lies too low for the frame: higher, or a smaller drum");
        JointModel out;
        static const char* const names[] = {FIELD("Belt conveyor"), FIELD("Roller conveyor"), FIELD("Chain conveyor")};
        out.name = names[kind];
        out.large = true;
        const auto stood = [&](const Transform& t) { return lies * t; };
        const auto put = [&](JointPart p, const std::vector<Transform>& at, std::uint32_t colour = 0, const char* material = nullptr) {
            p.places.clear();
            for (const Transform& t : at) p.places.push_back(stood(t));
            Appearance look = p.part.appearance();
            if (colour != 0) look.color = colour;
            if (material != nullptr) look.material = material;
            p.part.setAppearance(look);
            out.parts.push_back(std::move(p));
        };
        const auto shift = [](double x, double y, double z) { return Transform::translation(x, y, z); };
        const auto across = [](double x, double y, double z, bool out_) { return parts::along({x, y, z}, {0, 0, out_ ? 1.0 : -1.0}); };  // a part's Y along Z
        const auto fresh = [](const char* name) { return JointPart{name, parts::steelPart(name), {}}; };
        // A turned body along Z about (0,0): z and radius.
        const auto turnedZ = [&](const char* name, const std::vector<Point2>& section) {
            JointPart p = fresh(name);
            Sketch s = parts::at({0, 0, 0}, {0, 0, 1}, {0, 1, 0});
            toolbox::polygon(s, section);
            toolbox::addFeature(p.part, FeatureType::Revolve, toolbox::addSketch(p.part, std::move(s)), {{"angle", 360.0}, {"axisX", 0.0}, {"axisY", 0.0}, {"axisDirX", 1.0}, {"axisDirY", 0.0}});
            return p;
        };
        const auto holes = [&](Document& part, const std::vector<std::array<double, 3>>& at, double z, double deep) {
            Sketch s = parts::at({0, 0, z}, {1, 0, 0}, {0, 1, 0});
            for (const auto& h : at) s.circles.push_back({{h[0], h[1]}, h[2] / 2.0});
            toolbox::addFeature(part, FeatureType::Cut, toolbox::addSketch(part, std::move(s)), {{"depth", deep}});
        };

        // The chain closes round its wheels when the tail's stands where a whole number of links reaches.
        double tailX = 0.0;
        chain::Fitted fitted;
        if (chains && link != nullptr) {
            chain::Layout layout;
            layout.chain = o.chains.chain;
            chain::Wheel w;
            w.teeth = teeth;
            w.body.bore = shaft;
            w.x = length;
            layout.wheels = {w, w};
            layout.wheels[1].x = 0.0;
            layout.alongX = -1.0;
            fitted = chain::fit(layout);
            if (!fitted.problems.empty()) return parts::refuse<JointModel>(error, "the chain does not close round these wheels");
            tailX = fitted.layout.wheels[1].x;
        }

        // The legs: outside the channels, upright whatever the slope.
        const auto places = legPlaces();
        const double boltY = rolls ? bottom + 38.0 : (top + bottom) / 2.0;  // under the rollers' axles
        std::vector<std::array<double, 3>> webHoles, webHolesTail, webHolesHead;  // x, y, diameter
        for (const double x : places) webHoles.push_back({x, boltY + 22.0, 11.0}), webHoles.push_back({x, boltY - 22.0, 11.0});
        // Screws from outside keep clear of the legs.
        const auto besideLegs = [&](double x) {
            for (const double leg : places) {
                if (std::fabs(x - leg) < kLeg / 2.0 + 14.0) return leg + (x < leg ? -1.0 : 1.0) * (kLeg / 2.0 + 14.0);
            }
            return x;
        };
        // Cross ties between the channels.
        std::vector<double> ties;
        const double tieY = belt ? bottom + 16.0 : rolls ? bottom + 20.0 : axis, lowTie = bottom + 19.0;
        {
            const int n = std::max(2, static_cast<int>(std::ceil(length / 1200.0)) + (chains ? 1 : 0));
            const double in = chains ? R + 60.0 : 0.0;
            for (int i = 0; i < n; ++i) ties.push_back(in + (length - 2.0 * in) * i / (n - 1));
            if (!chains) ties.front() += 40.0, ties.back() -= 40.0;
            for (double& x : ties) x = besideLegs(x);
            for (const double x : ties) {
                webHoles.push_back({x, tieY, 9.0});
                if (chains) webHoles.push_back({x, lowTie, 9.0});
            }
        }
        // Rollers that hold the belt on its way back.
        std::vector<double> backs;
        const double backY = axis - R - thick - 20.0;
        if (belt) {
            const int n = std::max(1, static_cast<int>(std::floor(length / 1500.0)));
            for (int i = 0; i < n; ++i) backs.push_back(besideLegs(length * (i + 0.5) / n + 13.0));
            for (const double x : backs) webHoles.push_back({x, backY, 9.0});
        }
        const double ear = earsOf(block), earBolt = earThread(shaft);
        const std::string earSize = earBolt == 10 ? "M10" : earBolt == 14 ? "M14" : "M16";
        std::vector<double> bearingAt = rolls ? std::vector<double>{drive} : std::vector<double>{tailX, length};
        for (const double x : bearingAt) {
            const bool tail = !rolls && x == tailX;
            if (tail) continue;  // slots there, to stretch it
            webHoles.push_back({x, axis, shaft + 16.0});
            webHoles.push_back({x - ear / 2.0, axis, earBolt + 1.0}), webHoles.push_back({x + ear / 2.0, axis, earBolt + 1.0});
        }
        // The stud of the torque arm.
        const double armBody = o.motor ? o.motor->shape.circle / 2.0 : 60.0, armRoom = drive - places.back() - kLeg / 2.0 - 22.0 - armBody;
        const double armX = drive - armBody - (rolls ? 130.0 : std::clamp(armRoom, 40.0, 130.0));
        std::vector<double> rollerAt;
        if (rolls) {
            for (int i = 0; i < rollerCount(); ++i) {
                const double x = pitch * i;
                if (std::fabs(x - drive) < 1e-6) continue;
                rollerAt.push_back(x);
                webHoles.push_back({x, axis, 9.0});
            }
        }
        // Where the guards are screwed on: the underside in lengths a sheet comes in, the ends, the rollers' belts.
        const double sheet = 1.5, from = -reach, whole = length + 2.0 * reach;
        const int covers = std::max(1, static_cast<int>(std::ceil(whole / 2000.0)));
        const double coverLong = whole / covers;
        std::vector<double> coverAt;  // screws of one length of the underside, from its middle
        std::vector<double> stripAt;  // screws of the strip over the belts of the rollers, along the channel
        if (guards) {
            // The same in every length: they keep clear of all ties, and of the tabs of the ends.
            const auto clear = [&](double u) {
                for (int i = 0; i < covers; ++i) {
                    const double x = from + coverLong * (i + 0.5) + u;
                    for (const double t : ties)
                        if (std::fabs(x - t) < 25.0) return false;
                    if (!rolls && (x < from + 34.0 || x > from + whole - 34.0)) return false;
                    for (const double leg : places)
                        if (std::fabs(x - leg) < 20.0) return false;
                }
                return true;
            };
            const int n = std::max(2, static_cast<int>(std::ceil(coverLong / 600.0)) + 1);
            for (int i = 0; i < n; ++i) {
                const double wished = -coverLong / 2.0 + 25.0 + (coverLong - 50.0) * i / (n - 1);
                for (int step = 0; step < 60; ++step) {
                    const double u = wished + (step % 2 ? 1.0 : -1.0) * ((step + 1) / 2) * 5.0;
                    if (std::fabs(u) > coverLong / 2.0 - 12.0 || !clear(u) || (!coverAt.empty() && u - coverAt.back() < 30.0)) continue;
                    coverAt.push_back(u);
                    break;
                }
            }
            if (rolls) {
                double last = -1e9;
                for (int i = 0; i + 1 < rollerCount(); ++i) {
                    const double x = pitch * (i + 0.5);
                    const bool leg = std::any_of(places.begin(), places.end(), [&](double at) { return std::fabs(x - at) < kLeg / 2.0 + 16.0; });
                    if (leg || std::fabs(x - drive) < block.ears / 2.0 + 18.0 || (x - last < 400.0 && i + 2 < rollerCount())) continue;
                    stripAt.push_back(x), last = x;
                }
            } else {
                for (const double x : {from + 10.0, from + whole - 10.0})
                    for (const double y : {bottom + 14.0, bottom + 36.0}) webHoles.push_back({x, y, 7.0});
            }
        }
        const bool stud = o.motor.has_value();
        const double armY = rolls ? boltY : axis;
        for (const double side : {1.0, -1.0}) {
            JointPart channel = fresh(side > 0 ? FIELD("Side channel, drive side") : FIELD("Side channel"));
            // The section, its flanges towards the middle, from the inside out.
            Sketch s = parts::at({-reach, 0, 0}, {0, 0, side}, {0, 1, 0});
            if (side < 0) s = parts::at({length + reach, 0, 0}, {0, 0, -1}, {0, 1, 0});
            if (rolls) parts::outline(s, {{web, top}, {outside, top}, {outside, bottom}, {web - kFlange, bottom}, {web - kFlange, bottom + kWeb}, {web, bottom + kWeb}});  // no flange in the rollers' way
            else parts::outline(s, {{web - kFlange, top}, {outside, top}, {outside, bottom}, {web - kFlange, bottom}, {web - kFlange, bottom + kWeb}, {web, bottom + kWeb}, {web, top - kWeb}, {web - kFlange, top - kWeb}});
            const Vec grows = parts::cross({0, 0, side > 0 ? side : -1.0}, {0, 1, 0});
            // Along +X whichever way the plane looks.
            s.frame->origin = {grows[0] > 0 ? -reach : length + reach, 0, 0};
            parts::extrude(channel.part, std::move(s), length + 2.0 * reach, "Channel");
            const double z = side > 0 ? outside : -web;
            auto all = webHoles;
            if (stud && side > 0) all.push_back({armX, armY, 11.0});
            holes(channel.part, all, z, kWeb);
            if (!rolls) {
                // As far as the slots leave the sheet whole between them.
                const double way = std::min(std::max(10.0, std::ceil(length / 200.0)) * 2.0, ear / 2.0 - (earBolt + 1.0) / 2.0 - (shaft + 16.0) / 2.0 - 3.0);
                Sketch slots = parts::at({0, 0, z}, {1, 0, 0}, {0, 1, 0});
                toolbox::slot(slots, tailX, axis, shaft + 16.0, shaft + 16.0 + way);
                toolbox::slot(slots, tailX - ear / 2.0, axis, earBolt + 1.0, earBolt + 1.0 + way);
                toolbox::slot(slots, tailX + ear / 2.0, axis, earBolt + 1.0, earBolt + 1.0 + way);
                toolbox::addFeature(channel.part, FeatureType::Cut, toolbox::addSketch(channel.part, std::move(slots)), {{"depth", kWeb}});
            }
            if (guards) {
                Sketch under = parts::level(bottom + kWeb);
                for (int i = 0; i < covers; ++i)
                    for (const double u : coverAt) under.circles.push_back({{side * (web - 12.5), from + coverLong * (i + 0.5) + u}, 3.5});
                toolbox::addFeature(channel.part, FeatureType::Cut, toolbox::addSketch(channel.part, std::move(under)), {{"depth", kWeb}});
                if (side < 0 && !stripAt.empty()) {
                    // Tapped: no room for nuts between the rollers.
                    Sketch into = parts::at({0, 0, -outside}, {1, 0, 0}, {0, -1, 0});
                    for (const double x : stripAt) into.circles.push_back({{x, -axis}, 3.0});
                    toolbox::addFeature(channel.part, FeatureType::Hole, toolbox::addSketch(channel.part, std::move(into)), {{"diameter", 6.0}, {"pitch", 1.0}, {"depth", kWeb}, {"through", 1.0}});
                }
            }
            put(std::move(channel), {Transform{}}, 0xFFC9CDD2);
        }

        // Screws: a hexagon screw through 'grip' with its nut, along Z.
        std::map<std::string, std::vector<Transform>> bolts, nuts;
        const auto bolt = [&](const std::string& size, double x, double y, double from, double grip, bool outwards) {
            // Its head at 'from', the shank running against 'outwards'.
            const double d = std::atof(size.c_str() + 1), least = grip + 1.15 * d;
            double L = 0.0;
            for (const double each : toolboxLengths(ToolboxKind::HexBolt, size)) {
                if (each >= least) {
                    L = each;
                    break;
                }
            }
            if (L <= 0.0) return;
            bolts[size + " " + given(L)].push_back(stood(across(x, y, from, outwards)));
            nuts[size].push_back(stood(across(x, y, from, outwards)) * nutUnder(L, grip, pitchOf(d)));
        };
        std::map<std::string, std::vector<Transform>> screws;  // into a tapped hole
        const auto screw = [&](const std::string& size, double L, double x, double y, double z, bool outwards, double grip) {
            screws[size + " " + given(L)].push_back(stood(across(x, y, z, outwards)) * inThread(L, grip, pitchOf(std::atof(size.c_str() + 1))));
        };

        // Bearings.
        std::vector<Transform> units;
        for (const double x : bearingAt) {
            for (const double side : {1.0, -1.0}) {
                // The unit stands on Z = 0 with its ears up: turned so that they lie along the channel.
                Transform t;
                if (side > 0) t.m = {0, -1, 0, x, 1, 0, 0, axis, 0, 0, 1, outside};
                else t.m = {0, 1, 0, x, 1, 0, 0, axis, 0, 0, -1, -outside};
                units.push_back(t);
                const double flange = shaft < 22 ? 11 : shaft < 33 ? 13 : shaft < 38 ? 15 : 16;
                for (const double e : {-1.0, 1.0}) bolt(earSize, x + e * ear / 2.0, axis, side * (outside + flange), flange + kWeb, side > 0);
            }
        }
        put(bought(ToolboxKind::FlangeUnit2, block.size, 0.0, {}), units);

        // Shafts and what they carry.
        const double seat = outside + block.off + 5.0, plain = seat - 4.0;  // where the hollow shaft begins
        const double hub = o.motor ? o.motor->shape.boreLength : 0.0, free = stud ? seat + hub - 3.0 : seat + 60.0;
        const double r = shaft / 2.0, bevel = 1.0;
        const auto shaftSection = [&](double z1) { return std::vector<Point2>{{-plain, 0}, {-plain, r - bevel}, {-plain + bevel, r}, {z1 - bevel, r}, {z1, r - bevel}, {z1, 0}}; };
        const auto drumOn = [&](JointPart& p, double radius, double half, double wall) {
            Sketch s = parts::at({0, 0, 0}, {0, 0, 1}, {0, 1, 0});
            toolbox::polygon(s, {{-half, r}, {-half, radius}, {half, radius}, {half, r}, {half - 10.0, r}, {half - 10.0, radius - wall}, {-half + 10.0, radius - wall}, {-half + 10.0, r}});
            toolbox::addFeature(p.part, FeatureType::Revolve, toolbox::addSketch(p.part, std::move(s)), {{"angle", 360.0}, {"axisX", 0.0}, {"axisY", 0.0}, {"axisDirX", 1.0}, {"axisDirY", 0.0}});
        };
        const KeySeat* seatKey = keySeat(shaft);
        double keyLong = 0.0;
        const std::string keySize = seatKey != nullptr ? given(seatKey->b) + " x " + given(seatKey->h) : std::string();
        for (const double each : seatKey != nullptr ? toolboxLengths(ToolboxKind::ParallelKey, keySize) : std::vector<double>{}) {
            if (each <= (hub > 0.0 ? hub * 0.75 : 45.0)) keyLong = each;
        }
        const double keyAt = stud ? seat + hub / 2.0 : seat + 30.0;
        // The gear's keyway looks where its housing is up: with the motor hanging down that is along the conveyor.
        const bool hangs = stud && height + (axis - o.motor->shape.motorStart() - o.motor->shape.motorLength) * std::cos(a) > 80.0;
        const Vec motorWay = hangs ? Vec{0, -1, 0} : Vec{1, 0, 0};
        const Vec keyWay = parts::cross({0, 0, -1}, motorWay);
        const auto keyed = [&](Document& part) {
            if (keyLong <= 0.0) return;
            Sketch s;
            s.frame = SketchFrame{{keyWay[0] * r, keyWay[1] * r, 0.0}, {0, 0, 1}, parts::cross(keyWay, {0, 0, 1}), keyWay};
            toolbox::slot(s, keyAt, 0.0, seatKey->b, keyLong);
            toolbox::addFeature(part, FeatureType::Cut, toolbox::addSketch(part, std::move(s)), {{"depth", seatKey->t1}});
            Sketch h = parts::at({0, 0, free}, {1, 0, 0}, {0, 1, 0});
            const double m = shaft < 28 ? 10 : shaft < 38 ? 12 : 16, P = m == 10 ? 1.5 : m == 12 ? 1.75 : 2.0;
            h.circles.push_back({{0, 0}, m / 2.0});
            toolbox::addFeature(part, FeatureType::Hole, toolbox::addSketch(part, std::move(h)), {{"diameter", m}, {"pitch", P}, {"depth", 2.2 * m}});
        };
        const double half = belt ? width / 2.0 + 10.0 : rolls ? web - 5.0 : 0.0, wall = belt ? std::max(4.0, 0.04 * drum) : 3.0;
        if (!chains) {
            JointPart driven = turnedZ(rolls ? FIELD("Drive roller") : FIELD("Drive drum"), shaftSection(free));
            drumOn(driven, R, half, wall);
            keyed(driven.part);
            put(std::move(driven), {shift(drive, axis, 0)}, 0xFFB9C0C6);
        } else {
            JointPart driven = turnedZ(FIELD("Drive shaft"), shaftSection(free));
            // Seats for the keys of the two wheels.
            keyed(driven.part);
            put(std::move(driven), {shift(drive, axis, 0)}, 0xFFB9C0C6);
        }
        if (belt) {
            JointPart tail = turnedZ(FIELD("Tail drum"), shaftSection(plain));
            drumOn(tail, R, half, wall);
            put(std::move(tail), {shift(0, axis, 0)}, 0xFFB9C0C6);
        } else if (chains) {
            put(turnedZ(FIELD("Tail shaft"), shaftSection(plain)), {shift(tailX, axis, 0)}, 0xFFB9C0C6);
        }

        if (belt) {
            JointPart loop = fresh(FIELD("Belt"));
            Sketch s = parts::at({0, 0, -width / 2.0}, {1, 0, 0}, {0, 1, 0});
            for (const double rr : {R, R + thick}) {
                s.lines.push_back({{0, axis + rr}, {length, axis + rr}}), s.lines.push_back({{0, axis - rr}, {length, axis - rr}});
                s.arcs.push_back({{length, axis}, {length, axis - rr}, {length, axis + rr}});
                s.arcs.push_back({{0, axis}, {0, axis + rr}, {0, axis - rr}});
            }
            parts::extrude(loop.part, std::move(s), width, "Belt");
            put(std::move(loop), {Transform{}}, 0xFF1F6F4A, "rubber");
            // The bed on the channels' flanges, bent down at both ends so that the belt runs on smoothly.
            JointPart bed = fresh(FIELD("Slider bed"));
            Sketch flat = parts::at({0, 0, -web + 1.0}, {1, 0, 0}, {0, 1, 0});
            const double x0 = 0.75 * R + 12.0, x1 = length - 0.75 * R - 12.0, y1 = -thick, y0 = y1 - kWeb;
            parts::outline(flat, {{x0, y0}, {x1, y0}, {x1, y1 - 0.5}, {x1 - 4.0, y1}, {x0 + 4.0, y1}, {x0, y1 - 0.5}});
            parts::extrude(bed.part, std::move(flat), 2.0 * web - 2.0, "Sheet");
            put(std::move(bed), {Transform{}}, 0xFFD5D9DD);
            // The rollers of the way back, on their own axles.
            JointPart back = turnedZ(FIELD("Return roller"), {{-web, 0}, {-web, 7.5}, {-width / 2.0 - 10.0, 7.5}, {-width / 2.0 - 10.0, 20}, {width / 2.0 + 10.0, 20}, {width / 2.0 + 10.0, 7.5}, {web, 7.5}, {web, 0}});
            tapEnds(back.part, web, 8.0);
            std::vector<Transform> at;
            for (const double x : backs) {
                at.push_back(shift(x, backY, 0));
                for (const double side : {1.0, -1.0}) screw("M8", 16, x, backY, side * outside, side > 0, kWeb);
            }
            put(std::move(back), at, 0xFF55595E);
        }
        if (rolls) {
            JointPart one = turnedZ(FIELD("Roller"), {{-web, 0}, {-web, 7.5}, {-half, 7.5}, {-half, R}, {half, R}, {half, 7.5}, {web, 7.5}, {web, 0}});
            tapEnds(one.part, web, 8.0);
            std::vector<Transform> at;
            for (const double x : rollerAt) {
                at.push_back(shift(x, axis, 0));
                // Beside the bearing unit of the drive its ears are in the way: those rollers hang on their neighbours' side.
                for (const double side : {1.0, -1.0}) {
                    if (std::fabs(x - drive) > block.ears / 2.0 + 8.0) screw("M8", 16, x, axis, side * outside, side > 0, kWeb);
                }
            }
            put(std::move(one), at, 0xFFB9C0C6);
            // Poly-V belts from roller to roller, one beside the other by turns.
            JointPart vee = fresh(FIELD("Poly-V belt"));
            Sketch s = parts::at({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
            for (const double rr : {R, R + 2.0}) {
                s.lines.push_back({{0, rr}, {pitch, rr}}), s.lines.push_back({{0, -rr}, {pitch, -rr}});
                s.arcs.push_back({{pitch, 0}, {pitch, -rr}, {pitch, rr}});
                s.arcs.push_back({{0, 0}, {0, rr}, {0, -rr}});
            }
            parts::extrude(vee.part, std::move(s), 7.0, "Belt");
            std::vector<Transform> loops;
            for (int i = 0; i + 1 < rollerCount(); ++i) loops.push_back(shift(pitch * i, axis, -half + 8.0 + (i % 2) * 12.0));
            put(std::move(vee), loops, 0xFF202225, "rubber");
        }
        if (chains && link != nullptr) {
            const double z = width / 2.0 - 0.15 * width;
            JointPart loop{FIELD("Conveyor chain"), chain::bandPart(fitted), {}};
            loop.part.setName(loop.name);
            put(std::move(loop), {shift(0, axis, z), shift(0, axis, -z)}, 0xFF7A8087);
            chain::Sprocket wheel;
            wheel.chain = o.chains.chain, wheel.teeth = teeth;
            wheel.body.bore = shaft;
            JointPart spoke{FIELD("Chain wheel"), chain::sprocketPart(wheel), {}};
            spoke.part.setName(spoke.name);
            const double tooth = chain::geometry(wheel).tooth;
            std::vector<Transform> at;
            for (const double side : {1.0, -1.0}) {
                // Hubs towards the middle.
                for (const auto& [x, turn] : {std::pair{length, fitted.turns.empty() ? 0.0 : fitted.turns[0]}, std::pair{tailX, fitted.turns.size() > 1 ? fitted.turns[1] : 0.0}}) {
                    // Turned over, a tooth space that looked along +X looks along -X.
                    if (side > 0) at.push_back(shift(x, axis, z + tooth / 2.0) * Transform::rotation(0, 0, 1, turn * kPi / 180.0 - kPi) * Transform::rotation(0, 1, 0, kPi));
                    else at.push_back(shift(x, axis, -z - tooth / 2.0) * Transform::rotation(0, 0, 1, turn * kPi / 180.0));
                }
            }
            put(std::move(spoke), at, 0xFF55595E);
            // The rails both runs lie on, each on its ties.
            const double under = axis + R - link->roller / 2.0, lower = axis - R - link->roller / 2.0, wide = std::max(6.0, 0.8 * link->inner);
            for (const auto& [name, from, to] : {std::tuple{FIELD("Rail"), axis + 15.0, under}, std::tuple{FIELD("Return rail"), lowTie + 15.0, lower}}) {
                if (to - from < 4.0) continue;
                JointPart rail = fresh(name);
                Sketch s = parts::at({tailX + R + 20.0, 0, 0}, {0, 1, 0}, {0, 0, 1});
                parts::rectangle(s, from, -wide / 2.0, to, wide / 2.0);
                parts::extrude(rail.part, std::move(s), length - tailX - 2.0 * R - 40.0, "Rail");
                put(std::move(rail), {shift(0, 0, z), shift(0, 0, -z)}, 0xFFE8E6DE);
            }
        }
        if (guards) {
            const std::uint32_t yellow = 0xFFE3B23C;
            JointPart cover = fresh(FIELD("Bottom cover"));
            Sketch flat = parts::level(bottom - sheet);
            parts::rectangle(flat, -outside, -coverLong / 2.0 + 0.5, outside, coverLong / 2.0 - 0.5);
            for (const double u : coverAt)
                for (const double z : {web - 12.5, 12.5 - web}) flat.circles.push_back({{z, u}, 3.5});
            parts::extrude(cover.part, std::move(flat), sheet, "Sheet");
            std::vector<Transform> at;
            for (int i = 0; i < covers; ++i) {
                const double x = from + coverLong * (i + 0.5);
                at.push_back(shift(x, 0, 0));
                for (const double u : coverAt)
                    for (const double z : {web - 12.5, 12.5 - web}) {
                        // Its head below, the nut on the channel's flange.
                        const Transform head = parts::along({x + u, bottom - sheet, z}, {0, -1, 0});
                        bolts["M6 12"].push_back(stood(head));
                        nuts["M6"].push_back(stood(head) * nutUnder(12.0, kWeb + sheet, 1.0));
                    }
            }
            put(std::move(cover), at, yellow);
            if (!rolls) {
                // Over each end: a sheet before the channels, its top bent in as near to the belt as a finger is thick.
                const double way = std::min(std::max(10.0, std::ceil(length / 200.0)) * 2.0, ear / 2.0 - (earBolt + 1.0) / 2.0 - (shaft + 16.0) / 2.0 - 3.0) / 2.0;
                const double lip = belt ? top : -6.0 - sheet, side_ = belt ? outside : web - 0.5;
                const double round = belt ? R + thick : R + over + 2.0, rise = lip - axis;
                const double out_ = std::fabs(rise) < round ? std::sqrt(round * round - rise * rise) : 0.0;
                for (const bool head : {true, false}) {
                    const double gap = 5.0 + (head ? 0.0 : way), wheelX = head ? length : tailX, endX = head ? length + reach : -reach, s = head ? 1.0 : -1.0;
                    JointPart hood = fresh(head ? FIELD("Head guard") : FIELD("Tail guard"));
                    Sketch front = parts::at({endX + (head ? 0.0 : -sheet), 0, 0}, {0, 1, 0}, {0, 0, 1});
                    parts::rectangle(front, bottom - sheet, -outside, lip + sheet, outside);
                    parts::extrude(hood.part, std::move(front), sheet, "Sheet");
                    Sketch over_ = parts::level(lip);
                    if (belt) {
                        const double in = wheelX + s * (out_ + gap);
                        parts::rectangle(over_, -side_, std::min(in, endX), side_, std::max(in, endX));
                    } else {
                        // A comb between the strands, far enough over the wheels that nothing reaches where the chain meets them.
                        const double in = wheelX - s * (R + 15.0), z = width / 2.0 - 0.15 * width, slot = (link != nullptr ? std::max(link->width[0], link->over + 4.0 * link->outerThick) : 40.0) / 2.0 + 6.0;
                        const double far = wheelX + s * (out_ + gap);
                        parts::rectangle(over_, -side_, std::min(far, endX), side_, std::max(far, endX));
                        parts::extrude(hood.part, std::move(over_), sheet, "Lip");
                        for (const auto& [z0, z1] : {std::pair{-side_, -z - slot}, std::pair{-z + slot, z - slot}, std::pair{z + slot, side_}}) {
                            if (z1 - z0 < 8.0) continue;
                            Sketch tooth = parts::level(lip);
                            parts::rectangle(tooth, z0, std::min(in, far), z1, std::max(in, far));
                            parts::extrude(hood.part, std::move(tooth), sheet, "Tooth");
                        }
                    }
                    if (belt) parts::extrude(hood.part, std::move(over_), sheet, "Lip");
                    // A tab inside each channel, screwed from outside.
                    for (const double z : {1.0, -1.0}) {
                        Sketch tab = parts::at({0, 0, z > 0 ? web - sheet : -web}, {1, 0, 0}, {0, 1, 0});
                        parts::rectangle(tab, std::min(endX, endX - s * 20.0), bottom + 6.0, std::max(endX, endX - s * 20.0), bottom + 46.0);
                        for (const double y : {bottom + 14.0, bottom + 36.0}) {
                            tab.circles.push_back({{endX - s * 10.0, y}, 3.5});
                            bolt("M6", endX - s * 10.0, y, z * outside, kWeb + sheet, z > 0);
                        }
                        parts::extrude(hood.part, std::move(tab), sheet, "Tab");
                    }
                    put(std::move(hood), {Transform{}}, yellow);
                }
            } else {
                // Over the poly-V belts: an angle on the channel they run beside, cut out round what stands on it.
                JointPart strip = fresh(FIELD("Guard of the poly-V belts"));
                const double low = axis - 12.0, high = 4.0, x0 = -R - 12.0, x1 = pitch * (rollerCount() - 1) + R + 12.0;
                Sketch top_ = parts::level(high);
                parts::rectangle(top_, -outside - sheet, x0, 36.0 - web, x1);
                parts::extrude(strip.part, std::move(top_), sheet, "Lip");
                Sketch skirt = parts::at({0, 0, -outside - sheet}, {1, 0, 0}, {0, 1, 0});
                parts::rectangle(skirt, x0, low, x1, high);
                for (const double x : stripAt) skirt.circles.push_back({{x, axis}, 3.5}), screw("M6", 12, x, axis, -outside - sheet, false, sheet);
                parts::extrude(strip.part, std::move(skirt), sheet, "Skirt");
                Sketch gaps = parts::at({0, 0, -outside}, {1, 0, 0}, {0, 1, 0});
                const auto cut = [&](double x, double half_, double to) {
                    if (to > low) parts::rectangle(gaps, std::max(x - half_, x0 - 1.0), low - 1.0, std::min(x + half_, x1 + 1.0), to);
                };
                for (const double x : rollerAt)
                    if (std::fabs(x - drive) > block.ears / 2.0 + 8.0) cut(x, 10.0, axis + 10.0);
                const double legTop = boltY + 45.0 + 6.0 + (kLeg / 2.0) * std::tan(a) + 45.0 * (1.0 / std::cos(a) - 1.0);
                cut(drive, block.ears / 2.0 + 8.0, high + 2.0 * sheet);  // the unit stands higher than the channel
                Sketch more = parts::at({0, 0, -outside}, {1, 0, 0}, {0, 1, 0});
                toolbox::addFeature(strip.part, FeatureType::Cut, toolbox::addSketch(strip.part, std::move(gaps)), {{"depth", sheet}});
                if (legTop > low) {
                    for (const double x : places) parts::rectangle(more, x - kLeg / 2.0 - 8.0, low - 1.0, x + kLeg / 2.0 + 8.0, legTop);
                    toolbox::addFeature(strip.part, FeatureType::Cut, toolbox::addSketch(strip.part, std::move(more)), {{"depth", sheet}});
                }
                put(std::move(strip), {Transform{}}, yellow);
            }
        }
        // The ties, screwed on from outside.
        {
            JointPart tie = fresh(FIELD("Cross tie"));
            Sketch s = parts::at({0, 0, -web}, {1, 0, 0}, {0, 1, 0});
            parts::rectangle(s, -15, -15 + (belt ? 2.0 : 0.0), 15, 15);
            parts::extrude(tie.part, std::move(s), 2.0 * web, "Tie");
            tapEnds(tie.part, web, 8.0);
            std::vector<Transform> at;
            for (const double x : ties) {
                for (const double y : chains ? std::vector<double>{tieY, lowTie} : std::vector<double>{tieY}) {
                    at.push_back(shift(x, y, 0));
                    for (const double side : {1.0, -1.0}) screw("M8", 16, x, y, side * outside, side > 0, kWeb);
                }
            }
            put(std::move(tie), at, 0xFFC9CDD2);
        }
        // The legs, each pair one welded frame.
        {
            std::map<int, std::size_t> made;
            for (const double x : places) {
                // Where the bolts' middle comes to stand.
                const auto middle = lies.apply({x, boltY, 0.0});
                const double high = middle[1] + 45.0;
                const auto key = static_cast<int>(std::lround(high * 10.0));
                const Transform at = shift(middle[0], 0, 0);
                if (const auto found = made.find(key); found != made.end()) {
                    out.parts[found->second].places.push_back(at);
                    continue;
                }
                const std::string name = places.size() > 1 && slope > 0.0 ? "Leg frame " + given(std::round(high)) : std::string("Leg frame");
                JointPart leg{name, parts::steelPart(name), {at}};
                const double z = outside + kLeg / 2.0, tie = std::max(120.0, std::min(0.35 * high, 300.0));
                for (const double side : {1.0, -1.0}) {
                    Sketch plate = parts::level(0.0);
                    parts::rectangle(plate, side * z - 40.0, -60.0, side * z + 40.0, 60.0);
                    for (const double e : {-1.0, 1.0}) plate.circles.push_back({{side * z, e * 45.0}, 6.5});
                    parts::extrude(leg.part, std::move(plate), 8.0, "Foot plate");
                    Sketch tube = parts::level(8.0);
                    parts::rectangle(tube, side * z - 25.0, -25.0, side * z + 25.0, 25.0);
                    parts::rectangle(tube, side * z - 22.0, -22.0, side * z + 22.0, 22.0);
                    parts::extrude(leg.part, std::move(tube), high - 8.0, "Leg");
                }
                if (high - 45.0 - H / 2.0 > tie + 40.0) {
                    Sketch bar = parts::at({0, tie, -outside}, {1, 0, 0}, {0, 1, 0});
                    parts::rectangle(bar, -20, -20, 20, 20), parts::rectangle(bar, -17, -17, 17, 17);
                    parts::extrude(leg.part, std::move(bar), 2.0 * outside, "Tie");
                }
                // The holes stand at the channel's slope.
                std::vector<std::array<double, 3>> two;
                for (const double e : {-22.0, 22.0}) two.push_back({-std::sin(a) * e, middle[1] + std::cos(a) * e, 11.0});
                holes(leg.part, two, outside + kLeg, kLeg);
                holes(leg.part, two, -outside, kLeg);
                Appearance look = leg.part.appearance();
                look.color = 0xFF3E4A57;
                leg.part.setAppearance(look);
                made[key] = out.parts.size();
                out.parts.push_back(std::move(leg));
            }
            for (const double x : places) {
                for (const double e : {-22.0, 22.0}) {
                    for (const double side : {1.0, -1.0}) bolt("M10", x, boltY + e, side * web, kLeg + kWeb, side < 0);  // its head inside
                }
            }
        }
        // The drive: on the shaft with a key, held against turning by an arm.
        if (stud) {
            const DriveShape& m = o.motor->shape;
            std::string name = "Geared motor " + o.motor->name + " " + o.motor->form;
            std::replace(name.begin(), name.end(), '/', '-');  // it is a file's name too
            auto body = drivePart(m, name);
            if (!body) return parts::refuse<JointModel>(error, "the geared motor's sizes are not complete");
            const double face = seat + (m.collarLength - m.recess);
            Transform t;
            const Vec x = motorWay, zz{0, 0, -1}, y = parts::cross(zz, x);
            t.m = {x[0], y[0], zz[0], drive, x[1], y[1], zz[1], axis, x[2], y[2], zz[2], face};
            put(JointPart{name, std::move(*body), {}}, {t});
            if (keyLong > 0.0) {
                Transform k;
                // The key's own Y out of the shaft, its length (X) along it.
                const Vec ky = keyWay, kx{0, 0, 1}, kz = parts::cross(kx, ky);
                k.m = {kx[0], ky[0], kz[0], drive + ky[0] * (r - seatKey->t1), kx[1], ky[1], kz[1], axis + ky[1] * (r - seatKey->t1), kx[2], ky[2], kz[2], keyAt};
                put(bought(ToolboxKind::ParallelKey, keySize, keyLong, {}), {k});
            }
            const std::string end = shaft < 28 ? "M10" : shaft < 38 ? "M12" : "M16";
            const double endSize = std::atof(end.c_str() + 1), disc = 5.0;
            JointPart cap = fresh(FIELD("Shaft disc"));
            Sketch round = parts::at({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
            round.circles.push_back({{0, 0}, std::min(m.shaft, shaft + 14.0) / 2.0}), round.circles.push_back({{0, 0}, endSize / 2.0 + 0.5});
            parts::extrude(cap.part, std::move(round), disc, "Disc");
            put(std::move(cap), {shift(drive, axis, seat + hub)});
            screw(end, endSize < 12 ? 25 : endSize < 16 ? 30 : 40, drive, axis, seat + hub + disc, true, seat + hub + disc - free);
            // The arm on the gear's face, its end on a sleeve before the channel.
            const double plate = 5.0, z1 = face, z0 = z1 - plate, big = m.circle / 2.0 + 14.0;
            JointPart arm = fresh(FIELD("Torque arm"));
            Sketch s = parts::at({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
            const double dx = armX - drive, dy = armY - axis;
            parts::outline(s, {{dx - 20.0, dy - 18.0}, {-0.4 * big, -big}, {0.4 * big, -big}, {big, -0.4 * big}, {big, 0.4 * big}, {0.4 * big, big}, {-0.4 * big, big}, {dx - 20.0, dy + 18.0}});
            s.circles.push_back({{0, 0}, m.shaft / 2.0 + 4.0});
            s.circles.push_back({{dx, dy}, 8.0});
            std::vector<Transform> into;
            for (int i = 0; i < m.holes(); ++i) {
                const double at = m.holeAt(i), px = m.circle / 2.0 * std::cos(at), py = m.circle / 2.0 * std::sin(at);
                const Vec p{x[0] * px + y[0] * py, x[1] * px + y[1] * py, 0.0};
                s.circles.push_back({{p[0], p[1]}, m.thread / 2.0 + 0.5});
                into.push_back(shift(drive + p[0], axis + p[1], 0));
            }
            parts::extrude(arm.part, std::move(s), plate, "Arm");
            put(std::move(arm), {shift(drive, axis, z0)}, 0xFF3E4A57);
            const std::string small = "M" + given(m.thread);
            for (const Transform& p : into) screw(small, m.thread < 7 ? 12 : m.thread < 9 ? 16 : 20, p.m[3], p.m[7], z0, false, plate);
            JointPart sleeve = fresh(FIELD("Sleeve"));
            Sketch tube = parts::at({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
            tube.circles.push_back({{0, 0}, 12.0}), tube.circles.push_back({{0, 0}, 5.5});
            parts::extrude(sleeve.part, std::move(tube), z0 - outside, "Sleeve");
            put(std::move(sleeve), {shift(armX, armY, outside)});
            JointPart bush = turnedZ(FIELD("Rubber bushing"), {{0, 5.5}, {0, 7.9}, {plate, 7.9}, {plate, 14}, {plate + 6.0, 14}, {plate + 6.0, 5.5}});
            put(std::move(bush), {shift(armX, armY, z0)}, 0xFF202225, "rubber");
            bolt("M10", armX, armY, z0 + plate + 6.0, z0 + plate + 6.0 - web, true);
        }
        for (const auto& [name, at] : screws) bolts[name].insert(bolts[name].end(), at.begin(), at.end());
        for (const auto& [list, nut] : {std::pair{&bolts, false}, std::pair{&nuts, true}}) {
            for (const auto& [name, at] : *list) {
                const auto space = name.find(' ');
                out.parts.push_back(nut ? bought(ToolboxKind::HexNut, name, 0.0, at) : bought(ToolboxKind::HexBolt, name.substr(0, space), std::atof(name.c_str() + space + 1), at));
            }
        }

        // The drawing.
        JointView front{"front"};
        const auto point = [&](double x, double y) {
            const auto p = lies.apply({x, y, 0.0});
            return Vec3d{p[0], p[1], p[2]};
        };
        JointDimension L;
        L.points = {point(0, axis), point(length, axis)}, L.before = false;
        if (slope > 0.0) L.aligned = true, L.off = 150.0;
        front.dimensions.push_back(L);
        JointDimension up;
        up.vertical = true, up.points = {{-reach, 0, 0}, point(0, 0)}, up.before = true;
        front.dimensions.push_back(up);
        JointDimension stands;
        for (const double x : places) stands.points.push_back({lies.apply({x, boltY, 0.0})[0], 0.0, 0.0});
        stands.before = true;
        front.dimensions.push_back(stands);
        JointView topView{"top"};
        JointDimension wide;
        wide.vertical = true, wide.points = {{0, 0, outside + kLeg}, {0, 0, -outside - kLeg}}, wide.before = true;
        topView.dimensions.push_back(wide);
        out.views = {front, topView, JointView{"right"}, JointView{"isometric"}};
        if (!stud) out.notes.push_back(known().empty() ? FIELD("install a maker's geared motors from the library to have one chosen and modelled: right-angle, hollow shaft")
                                                       : FIELD("none of the installed geared motors has this bore, speed and torque: another shaft or drum"));
        return out;
    }

private:
    // A tapped hole in each end of a bar along Z that reaches from -z to z.
    static void tapEnds(Document& part, double z, double m) {
        for (const double side : {1.0, -1.0}) {
            Sketch s = parts::at({0, 0, side * z}, {1, 0, 0}, {0, side, 0});
            s.circles.push_back({{0, 0}, m / 2.0});
            toolbox::addFeature(part, FeatureType::Hole, toolbox::addSketch(part, std::move(s)), {{"diameter", m}, {"pitch", m < 9 ? 1.25 : 1.5}, {"depth", 2.5 * m}});
        }
    }
    std::function<DriveCatalogue()> m_read;
    std::vector<Motor> m_motors;
    bool m_known = false;
};

}  // namespace

void addConveyorStudies(std::vector<std::unique_ptr<SteelStudy>>& all) { all.push_back(std::make_unique<ConveyorStudy>()); }

}  // namespace ctrl3d::core::machine
