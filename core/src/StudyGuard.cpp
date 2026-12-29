// Keeping people away from a machine: distances by ISO 13857 and ISO 13855, a fence with its doors.
// And the chain of tolerances that decides whether parts go together.

#include <map>

#include "StudyMachine.h"
#include "ctrl3d/core/Drawing.h"

namespace ctrl3d::core::machine {

namespace {

// ISO 13857 tables 1 and 2: how far a hazard has to be behind a fence, by the hazard's height (rows)
// and the fence's (columns).
constexpr double kNever = 1e9;
struct Reach {
    std::vector<double> fences;
    std::vector<std::pair<double, std::vector<double>>> rows;  // from the top down
};
const Reach& reachOver(bool high) {
    static const Reach highRisk = {{1000, 1200, 1400, 1600, 1800, 2000, 2200, 2400, 2500, 2700},
                                   {{2700, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0}},
                                    {2600, {900, 800, 700, 600, 600, 500, 400, 300, 100, 0}},
                                    {2400, {1100, 1000, 900, 800, 700, 600, 400, 300, 100, 0}},
                                    {2200, {1300, 1200, 1000, 900, 800, 600, 400, 300, 0, 0}},
                                    {2000, {1400, 1300, 1100, 900, 800, 600, 400, 0, 0, 0}},
                                    {1800, {1500, 1400, 1100, 900, 800, 600, 0, 0, 0, 0}},
                                    {1600, {1500, 1400, 1100, 900, 800, 500, 0, 0, 0, 0}},
                                    {1400, {1500, 1400, 1100, 900, 800, 0, 0, 0, 0, 0}},
                                    {1200, {1500, 1400, 1100, 900, 700, 0, 0, 0, 0, 0}},
                                    {1000, {1500, 1400, 1000, 800, 0, 0, 0, 0, 0, 0}},
                                    {800, {1500, 1300, 900, 600, 0, 0, 0, 0, 0, 0}},
                                    {600, {1400, 1300, 800, 0, 0, 0, 0, 0, 0, 0}},
                                    {400, {1400, 1200, 400, 0, 0, 0, 0, 0, 0, 0}},
                                    {200, {1200, 900, 0, 0, 0, 0, 0, 0, 0, 0}},
                                    {0, {1100, 500, 0, 0, 0, 0, 0, 0, 0, 0}}}};
    static const Reach lowRisk = {{1000, 1200, 1400, 1600, 1800, 2000, 2200, 2400, 2500},
                                  {{2500, {0, 0, 0, 0, 0, 0, 0, 0, 0}},
                                   {2400, {100, 100, 100, 100, 100, 100, 100, 100, 0}},
                                   {2200, {600, 600, 500, 500, 400, 350, 250, 0, 0}},
                                   {2000, {1100, 900, 700, 600, 500, 350, 0, 0, 0}},
                                   {1800, {1100, 1000, 900, 900, 600, 0, 0, 0, 0}},
                                   {1600, {1300, 1000, 900, 900, 500, 0, 0, 0, 0}},
                                   {1400, {1300, 1000, 900, 800, 100, 0, 0, 0, 0}},
                                   {1200, {1400, 1000, 900, 500, 0, 0, 0, 0, 0}},
                                   {1000, {1400, 1000, 900, 300, 0, 0, 0, 0, 0}},
                                   {800, {1300, 900, 600, 0, 0, 0, 0, 0, 0}},
                                   {600, {1200, 500, 0, 0, 0, 0, 0, 0, 0}},
                                   {400, {1200, 300, 0, 0, 0, 0, 0, 0, 0}},
                                   {200, {1100, 200, 0, 0, 0, 0, 0, 0, 0}},
                                   {0, {1100, 200, 0, 0, 0, 0, 0, 0, 0}}}};
    return high ? highRisk : lowRisk;
}
// No values between the table's: the lower fence, and of the two heights the farther one.
double overFence(bool high, double fence, double hazard) {
    const Reach& t = reachOver(high);
    std::size_t column = t.fences.size();
    for (std::size_t i = 0; i < t.fences.size(); ++i) {
        if (t.fences[i] <= fence + 1e-6) column = i;
    }
    if (column == t.fences.size()) return kNever;
    double need = 0.0;
    if (hazard >= t.rows.front().first) return 0.0;
    for (std::size_t i = 1; i < t.rows.size(); ++i) {
        if (hazard > t.rows[i].first + 1e-6 || i + 1 == t.rows.size() || std::fabs(hazard - t.rows[i].first) <= 1e-6) {
            need = t.rows[i].second[column];
            if (hazard > t.rows[i].first + 1e-6) need = std::max(need, t.rows[i - 1].second[column]);
            return need;
        }
    }
    return need;
}
// Table 4, people of 14 and older: how far through an opening e. Shape 0 slot, 1 square, 2 round.
double throughOpening(double e, int shape, double length) {
    const std::vector<std::pair<double, std::array<double, 3>>> table = {{4, {2, 2, 2}},          {6, {10, 5, 5}},      {8, {20, 15, 5}},      {10, {80, 25, 20}},   {12, {100, 80, 80}},
                                                                         {20, {120, 120, 120}}, {30, {850, 120, 120}}, {40, {850, 200, 120}}, {120, {850, 850, 850}}};
    for (const auto& [most, need] : table) {
        if (e > most + 1e-9) continue;
        // A slot of 12 to 20 mm longer than 65 mm lets the whole hand past the thumb's root through.
        if (shape == 0 && e > 12.0 && e <= 20.0 && length > 65.0) return 850.0;
        return need[static_cast<std::size_t>(shape)];
    }
    return kNever;
}
// Table 7: feet and legs under the fence.
double underFence(double e) {
    const std::vector<std::pair<double, double>> table = {{5, 0}, {15, 10}, {35, 80}, {60, 180}, {80, 650}, {95, 1100}, {180, 1100}};
    for (const auto& [most, need] : table) {
        if (e <= most + 1e-9) return need;
    }
    return kNever;
}

// --- Safety distance -------------------------------------------------------------------------

class DistanceStudy : public MachineStudy {
public:
    DistanceStudy() : MachineStudy("safety_distance", FIELD("Safety distance"),
                                   "How far a hazard has to be from people: over a fence, through an opening of its mesh and under it by ISO 13857; behind a light curtain, a guard that opens or a two-hand control by the machine's stopping time by ISO 13855.") {}
    int what = 0, risk = 1, shape = 1;
    double fence = 2000, hazard = 1200, opening = 40, slotLong = 100, under = 120, stop = 0.3, response = 0.03, resolution = 30, actual = 1200;
    std::vector<SteelField> fields() override {
        const auto isFence = [this] { return what == 0; };
        return Form()
            .group(FIELD("What keeps people away"))
            .choice("guard", FIELD("By"), what, {{"fence", FIELD("A fence")}, {"curtain", FIELD("A light curtain, walked through")}, {"door", FIELD("A guard without a lock that stops the machine")}, {"two_hand", FIELD("A two-hand control")}})
            .number("distance", FIELD("Distance to the hazard as built"), actual, "mm", 0, 20000, 0)
            .group(FIELD("Fence"))
            .choice("risk", FIELD("What the hazard can do"), risk, {{"low", FIELD("a light injury")}, {"high", FIELD("a grave injury")}})
            .when(isFence)
            .number("fence_height", FIELD("Height of the fence"), fence, "mm", 1000, 5000, 0)
            .when(isFence)
            .number("hazard_height", FIELD("Height of the hazard over the floor"), hazard, "mm", 0, 5000, 0)
            .when(isFence)
            .choice("opening_shape", FIELD("Openings in it"), shape, {{"slot", FIELD("slots")}, {"square", FIELD("square")}, {"round", FIELD("round")}})
            .when(isFence)
            .number("opening", FIELD("Width of the openings"), opening, "mm", 0, 200, 0)
            .when(isFence)
            .number("slot_length", FIELD("Length of the slots"), slotLong, "mm", 0, 5000, 0)
            .when([this] { return what == 0 && shape == 0; })
            .number("under", FIELD("Gap under the fence"), under, "mm", 0, 300, 0)
            .when(isFence)
            .group(FIELD("Stopping"))
            .number("stopping", FIELD("Time the machine takes to stop"), stop, "s", 0, 20, 3)
            .when([this] { return what != 0; })
            .number("response", FIELD("Time of the sensor and the control"), response, "s", 0, 5, 3)
            .when([this] { return what != 0; })
            .number("resolution", FIELD("Resolution of the light curtain"), resolution, "mm", 14, 120, 0)
            .when([this] { return what == 1; })
            .take();
    }
    double needed() const {
        if (what == 0) return std::max({overFence(risk == 1, fence, hazard), throughOpening(opening, shape, slotLong), underFence(under)});
        const double T = stop + response;
        if (what == 1) {
            if (resolution > 40.0) return 1600.0 * T + 850.0;
            const double C = std::max(8.0 * (resolution - 14.0), 0.0), S = std::max(2000.0 * T + C, 100.0);
            return S > 500.0 ? std::max(1600.0 * T + C, 500.0) : S;
        }
        if (what == 2) return 1600.0 * T;
        return std::max(1600.0 * T + 250.0, 100.0);
    }
    std::optional<JointReport> report(const Translate& translate) override {
        const Writer tr(translate);
        const char* standard = what == 0 ? "ISO 13857" : "ISO 13855";
        JointReport out = begin(tr, tr("Safety distance"), standard);
        giveFields(out, tr, fields());
        Checks checks{out};
        std::vector<std::string> notes;
        const auto need = [&](const std::string& name, double mm, const char* clause) { checks.add(name, std::min(mm, 99999.0), actual, "mm", mm <= 0.0 ? 0.0 : actual > 0.0 ? mm / actual : 99.0, clause, 0); };
        if (what == 0) {
            need(tr("Reaching over the fence"), overFence(risk == 1, fence, hazard), risk == 1 ? "ISO 13857 Tab. 2" : "ISO 13857 Tab. 1");
            need(tr("Reaching through the openings"), throughOpening(opening, shape, slotLong), "ISO 13857 Tab. 4");
            need(tr("Legs under the fence"), underFence(under), "ISO 13857 Tab. 7");
            checks.add(tr("Gap under the fence"), under, 180.0, "mm", under / 180.0, "ISO 13857", 0);
            if (risk == 1) checks.least(tr("Height of the fence"), fence, 1400.0, "mm", "ISO 13857 4.2.2", 0);
            notes.push_back(FIELD("the table is read without values between: the lower fence and the farther of the two heights"));
            notes.push_back(FIELD("for people of 14 and older; children reach through smaller openings"));
        } else {
            ReportSection s{tr("Worked out"), {}};
            line(s, tr("Stopping in all"), "T", stop + response, 3, "s", "ISO 13855");
            line(s, tr("Least distance"), "S", needed(), 0, "mm", "ISO 13855");
            out.sections.push_back(std::move(s));
            need(tr("Distance to the hazard"), needed(), "ISO 13855");
            notes.push_back(FIELD("the stopping time is to be measured on the machine, and again as its brakes wear"));
            if (what == 2) notes.push_back(FIELD("a guard with a lock that opens only when the machine stands needs no such distance"));
            if (what == 1) notes.push_back(FIELD("nobody must be able to stand between the curtain and the machine unseen, nor reach over it (ISO 13855, reaching over)"));
        }
        ReportSection s{tr("Result"), {}};
        line(s, tr("The hazard at least this far"), "", std::min(needed(), 99999.0), 0, "mm", standard);
        out.sections.push_back(std::move(s));
        done(out, tr, translate, checks.worst, notes);
        return out;
    }
};

// --- Fence -----------------------------------------------------------------------------------

class FenceStudy : public MachineStudy {
public:
    FenceStudy() : MachineStudy("machine_fence", FIELD("Machine fence"),
                                "A guard fence round a machine: posts on base plates, framed mesh panels, hinged doors, all sizes from the outline; held against ISO 13857 (over, through, under) and ISO 14120. The model has every post, panel and door with hinges, handle and anchors, the drawing its plan.") {}
    double length = 5000, depth = 3500, height = 2000, under = 120, widest = 1200, mesh = 40, wire = 4, hazard = 1200, distance = 1200, doorWidth = 900;
    int doorsFront = 1, doorsBack = 0, doorsLeft = 0, doorsRight = 0, risk = 1;
    bool back = true;
    std::vector<SteelField> fields() override {
        return Form()
            .group(FIELD("Outline"))
            .number("length", FIELD("Length, middle of the posts"), length, "mm", 600, 60000, 0)
            .number("depth", FIELD("Depth, middle of the posts"), depth, "mm", 600, 60000, 0)
            .flag("back", FIELD("Closed at the back (else a wall there)"), back)
            .number("height", FIELD("Height of the fence"), height, "mm", 1000, 3000, 0)
            .number("under", FIELD("Gap under the fence"), under, "mm", 20, 300, 0)
            .number("panel", FIELD("Widest panel"), widest, "mm", 400, 2000, 0)
            .group(FIELD("Mesh"))
            .number("mesh", FIELD("Width of the openings"), mesh, "mm", 8, 100, 0)
            .number("wire", FIELD("Diameter of the wire"), wire, "mm", 2, 8, 1)
            .group(FIELD("Doors"))
            .whole("doors_front", FIELD("At the front"), doorsFront, 0, 4)
            .whole("doors_back", FIELD("At the back"), doorsBack, 0, 4)
            .when([this] { return back; })
            .whole("doors_left", FIELD("On the left"), doorsLeft, 0, 4)
            .whole("doors_right", FIELD("On the right"), doorsRight, 0, 4)
            .number("door_width", FIELD("Clear width of a door"), doorWidth, "mm", 500, 1500, 0)
            .group(FIELD("Hazard behind it"))
            .choice("risk", FIELD("What the hazard can do"), risk, {{"low", FIELD("a light injury")}, {"high", FIELD("a grave injury")}})
            .number("hazard_height", FIELD("Height of the hazard over the floor"), hazard, "mm", 0, 5000, 0)
            .number("distance", FIELD("Distance from the fence to the hazard"), distance, "mm", 0, 20000, 0)
            .take();
    }
    static constexpr double kPost = 50.0, kTube = 20.0, kGap = 8.0;  // post, panel frame, from post to panel
    // Bays along a side: true a door. Doors first, at its middle.
    std::vector<std::pair<double, bool>> bays(double side, int doors) const {
        std::vector<std::pair<double, bool>> out;
        const double door = doorWidth + kPost, rest = side - doors * door;
        if (rest < -1e-6) return out;
        if (doors > 0 && rest < 200.0) {
            for (int i = 0; i < doors; ++i) out.push_back({side / doors, true});
            return out;
        }
        const int plain = std::max(1, static_cast<int>(std::ceil(rest / widest - 1e-9)));
        const double wide = rest / plain;
        for (int i = 0; i < plain; ++i) {
            if (i == plain / 2) {
                for (int j = 0; j < doors; ++j) out.push_back({door, true});
            }
            out.push_back({wide, false});
        }
        return out;
    }
    struct Side {
        std::vector<std::pair<double, bool>> bays;
        parts::Vec from, along;
        double length;
    };
    std::vector<Side> sides() const {
        std::vector<Side> all;
        const double x = length / 2.0, z = depth / 2.0;
        all.push_back({bays(length, doorsFront), {-x, 0, z}, {1, 0, 0}, length});
        all.push_back({bays(depth, doorsRight), {x, 0, z}, {0, 0, -1}, depth});
        if (back) all.push_back({bays(length, doorsBack), {x, 0, -z}, {-1, 0, 0}, length});
        all.push_back({bays(depth, doorsLeft), {-x, 0, -z}, {0, 0, 1}, depth});
        return all;
    }
    std::string wrong() const {
        for (const Side& s : sides()) {
            if (s.bays.empty()) return FIELD("the doors are wider than the side they stand in");
        }
        return {};
    }
    std::optional<JointReport> report(const Translate& translate) override {
        const Writer tr(translate);
        const std::string title = tr("Machine fence") + " " + given(length) + " x " + given(depth) + " x " + given(height);
        if (const std::string why = wrong(); !why.empty()) return refused(tr, translate, title, "ISO 13857", fields(), why);
        JointReport out = begin(tr, title, "ISO 13857, ISO 14120");
        ReportFigure plan;
        plan.caption = tr("Plan: posts, panels and doors");
        int posts = 0, panels = 0, doors = 0;
        for (const Side& s : sides()) {
            double at = 0.0;
            const auto point = [&](double t, double off = 0.0) { return Point2{s.from[0] + s.along[0] * t + s.along[2] * off, -(s.from[2] + s.along[2] * t) + s.along[0] * off}; };
            for (const auto& [wide, door] : s.bays) {
                const double r = 0.012 * std::max(length, depth);
                const Point2 p = point(at);
                stroke(plan, {{p.x - r, p.y - r}, {p.x + r, p.y - r}, {p.x + r, p.y + r}, {p.x - r, p.y + r}, {p.x - r, p.y - r}});
                ++posts;
                if (door) {
                    // Open, its arc.
                    std::vector<Point2> arc;
                    for (int i = 0; i <= 12; ++i) arc.push_back(point(at + wide * std::cos(kPi / 24.0 * i), -wide * std::sin(kPi / 24.0 * i)));
                    stroke(plan, arc, Pen::Light);
                    stroke(plan, {point(at), arc.back()}, Pen::Good);
                    ++doors;
                } else {
                    stroke(plan, {point(at), point(at + wide)});
                    ++panels;
                }
                at += wide;
            }
        }
        if (!back) ++posts;
        plan.labels.push_back({{0.0, -depth / 2.0 - 0.09 * std::max(length, depth)}, given(length), 1, Pen::Light});
        plan.labels.push_back({{length / 2.0 + 0.03 * length, 0.0}, given(depth), 0, Pen::Light});
        out.figures.push_back(std::move(plan));
        giveFields(out, tr, fields());
        ReportSection s{tr("What it takes"), {}};
        s.lines.push_back({tr("Posts") + ", 50 x 50 x 2", "", std::to_string(posts), "", ""});
        s.lines.push_back({tr("Panels") + ", 20 x 20 x 2", "", std::to_string(panels), "", ""});
        s.lines.push_back({tr("Doors"), "", std::to_string(doors), "", ""});
        out.sections.push_back(std::move(s));
        Checks checks{out};
        const auto need = [&](const std::string& name, double mm, const char* clause) { checks.add(name, std::min(mm, 99999.0), distance, "mm", mm <= 0.0 ? 0.0 : distance > 0.0 ? mm / distance : 99.0, clause, 0); };
        need(tr("Reaching over the fence"), overFence(risk == 1, height, hazard), risk == 1 ? "ISO 13857 Tab. 2" : "ISO 13857 Tab. 1");
        need(tr("Reaching through the openings"), throughOpening(mesh, 1, mesh), "ISO 13857 Tab. 4");
        need(tr("Legs under the fence"), underFence(under), "ISO 13857 Tab. 7");
        checks.add(tr("Gap under the fence"), under, 180.0, "mm", under / 180.0, "ISO 13857", 0);
        if (risk == 1) checks.least(tr("Height of the fence"), height, 1400.0, "mm", "ISO 13857 4.2.2", 0);
        std::vector<std::string> notes = {FIELD("each door needs a switch that stops the machine, with a lock where it runs on (ISO 14119); its distance is worked out under Safety distance"),
                                          FIELD("panels come off with a tool only, their screws stay in them (ISO 14120)")};
        if (doors == 0) notes.push_back(FIELD("there is no door: nobody can get in to clean or mend"));
        done(out, tr, translate, checks.worst, notes);
        return out;
    }
    bool canDesign() const override { return true; }
    bool design() override {
        for (const double each : {1400.0, 1600.0, 1800.0, 2000.0, 2200.0, 2400.0, 2500.0, 2700.0}) {
            if (overFence(risk == 1, each, hazard) > distance) continue;
            height = std::max(each, 1400.0);
            for (const double open : {100.0, 50.0, 40.0, 30.0, 20.0, 10.0, 8.0}) {
                if (throughOpening(open, 1, open) > distance) continue;
                mesh = open;
                break;
            }
            for (const double gap : {150.0, 80.0, 60.0, 35.0, 20.0}) {
                if (underFence(gap) > distance) continue;
                under = gap;
                break;
            }
            return throughOpening(mesh, 1, mesh) <= distance && underFence(under) <= distance;
        }
        return false;
    }
    // A frame of square tube round w x h, standing on the plane z = 0 with its corner at 0,0; the tubes
    // of the sides run through.
    static JointPart frame(const std::string& name, double w, double h, bool middle) {
        JointPart p{name, parts::steelPart(name), {}};
        const double t = kTube, i = 2.0;
        const auto tube = [&](double x0, double y0, double long_, bool up) {
            Sketch s = up ? parts::at({x0 + t / 2.0, y0, 0.0}, {0, 0, 1}, {1, 0, 0}) : parts::at({x0, y0 + t / 2.0, 0.0}, {0, 1, 0}, {0, 0, 1});
            parts::rectangle(s, -t / 2.0, -t / 2.0, t / 2.0, t / 2.0);
            parts::rectangle(s, -t / 2.0 + i, -t / 2.0 + i, t / 2.0 - i, t / 2.0 - i);
            parts::extrude(p.part, std::move(s), long_, "Tube");
        };
        tube(0.0, 0.0, h, true), tube(w - t, 0.0, h, true);
        tube(t, 0.0, w - 2.0 * t, false), tube(t, h - t, w - 2.0 * t, false);
        if (middle) tube(t, 0.45 * h, w - 2.0 * t, false);
        return p;
    }
    // Wires one way in the frame, each end on the frame's back.
    JointPart wires(const std::string& name, double w, double h, bool up) const {
        JointPart p{name, parts::steelPart(name), {}};
        const double t = kTube, over = 0.7 * t, span = up ? w - 2.0 * t : h - 2.0 * t, z = -kTube / 2.0 - wire / 2.0 - (up ? 0.0 : wire);
        const int n = std::max(1, static_cast<int>(std::ceil(span / (mesh + wire) - 1e-9)) - 1);
        Sketch s = up ? parts::at({0, t - over, z}, {0, 0, 1}, {1, 0, 0}) : parts::at({t - over, 0, z}, {0, 1, 0}, {0, 0, 1});
        for (int i = 1; i <= n; ++i) {
            const double at = t + span * i / (n + 1);
            s.circles.push_back({up ? Point2{0.0, at} : Point2{at, 0.0}, wire / 2.0});
        }
        parts::extrude(p.part, std::move(s), (up ? h : w) - 2.0 * (t - over), "Wires");
        return p;
    }
    bool hasModel() const override { return true; }
    std::optional<JointModel> model(std::string* error) override {
        if (const std::string why = wrong(); !why.empty()) return parts::refuse<JointModel>(error, why);
        JointModel out;
        out.name = FIELD("Machine fence");
        out.large = true;
        JointPart post{FIELD("Post"), parts::steelPart(FIELD("Post")), {}};
        {
            Sketch plate = parts::level(0.0);
            parts::rectangle(plate, -65, -65, 65, 65);
            for (const double x : {-1.0, 1.0}) plate.circles.push_back({{x * 47, x * 47}, 6.0});
            parts::extrude(post.part, std::move(plate), 8.0, "Base plate");
            Sketch tube = parts::level(8.0);
            parts::rectangle(tube, -kPost / 2, -kPost / 2, kPost / 2, kPost / 2);
            parts::rectangle(tube, -kPost / 2 + 2, -kPost / 2 + 2, kPost / 2 - 2, kPost / 2 - 2);
            parts::extrude(post.part, std::move(tube), height - 11.0, "Tube");
            Sketch cap = parts::level(height - 3.0);
            parts::rectangle(cap, -kPost / 2, -kPost / 2, kPost / 2, kPost / 2);
            parts::extrude(post.part, std::move(cap), 3.0, "Cap");
        }
        std::map<std::string, std::size_t> known;
        std::vector<JointPart> made;
        const auto put = [&](const std::string& name, const Transform& at, const std::function<JointPart()>& make) {
            const auto found = known.find(name);
            if (found == known.end()) {
                known[name] = made.size();
                made.push_back(make());
                made.back().places.push_back(at);
            } else {
                made[found->second].places.push_back(at);
            }
        };
        std::vector<Transform> posts, hinges, handles, anchors, lugs, screws;
        const double high = height - under;
        for (const Side& s : sides()) {
            // Along the side, up, and out of the fence.
            const parts::Vec x = s.along, y{0, 1, 0}, z = parts::cross(x, y);
            const auto place = [&](double t, double up, double off) {
                Transform m;
                m.m = {x[0], y[0], z[0], s.from[0] + x[0] * t + z[0] * off, x[1], y[1], z[1], up, x[2], y[2], z[2], s.from[2] + x[2] * t + z[2] * off};
                return m;
            };
            double at = 0.0;
            for (std::size_t i = 0; i < s.bays.size(); ++i) {
                const auto [wide, door] = s.bays[i];
                posts.push_back(place(at, 0.0, 0.0));
                const double w = wide - kPost - 2.0 * kGap, from = at + kPost / 2.0 + kGap;
                const std::string size = given(std::round(w)) + " x " + given(high);
                const std::string kind = door ? "Door" : "Panel";
                put(kind + " " + size, place(from, under, 0.0), [&] { return frame(kind + " " + size, w, high, door || high > 1500.0); });
                put("Wires upright " + size, place(from, under, 0.0), [&] { return wires("Wires upright " + size, w, high, true); });
                put("Wires level " + size, place(from, under, 0.0), [&] { return wires("Wires level " + size, w, high, false); });
                if (door) {
                    for (const double up : {0.12, 0.5, 0.88}) hinges.push_back(place(at + kPost / 2.0 + kGap / 2.0, under + up * high, kPost / 2.0));
                    handles.push_back(place(from + w - kTube / 2.0, under + 0.45 * high + 80.0, kTube / 2.0));
                } else {
                    // Four lugs hold a panel to its posts, a screw through each into the frame.
                    for (const double up : {0.1, 0.9}) {
                        for (const double side : {0.0, 1.0}) lugs.push_back(place(side == 0.0 ? at + kPost / 2.0 : at + wide - kPost / 2.0, under + up * high, 0.0) * (side == 0.0 ? Transform{} : Transform::rotation(0, 0, 1, kPi)));
                    }
                }
                at += wide;
            }
            // Where the fence ends at a wall there is no next side to bring the last post.
            if (!back && s.along[2] < 0.0) posts.push_back(place(at, 0.0, 0.0));
        }
        for (const Transform& p : posts) {
            for (const double e : {-1.0, 1.0}) anchors.push_back(p * Transform::translation(e * 47, 0.0, e * 47));
        }
        post.places = posts;
        JointPart anchor{FIELD("Anchor M10 x 90"), parts::steelPart(FIELD("Anchor M10 x 90")), std::move(anchors)};
        {
            Sketch rod = parts::level(-70.0);
            rod.circles.push_back({{0, 0}, 5.0});
            parts::extrude(anchor.part, std::move(rod), 92.0, "Anchor rod");
            Sketch nut = parts::level(8.0);
            parts::hexagon(nut, 16.0);
            parts::extrude(anchor.part, std::move(nut), 8.0, "Nut");
        }
        out.parts.push_back(std::move(post));
        for (JointPart& each : made) out.parts.push_back(std::move(each));
        if (!lugs.empty()) {
            // From the post to the panel's frame, 4 mm thick, at the frame's outside.
            JointPart lug{FIELD("Fixing lug"), parts::steelPart(FIELD("Fixing lug")), lugs};
            Sketch flat = parts::at({0.0, 0.0, kTube / 2.0}, {1, 0, 0}, {0, 1, 0});
            parts::rectangle(flat, 0.0, -15.0, kGap + kTube, 15.0);
            flat.circles.push_back({{kGap + kTube / 2.0, 0.0}, 3.3});
            parts::extrude(lug.part, std::move(flat), 4.0, "Plate");
            out.parts.push_back(std::move(lug));
        }
        if (!hinges.empty()) {
            // Its pin upright at the outside of the gap, a leaf on the post and one on the door's frame.
            JointPart hinge{FIELD("Door hinge"), parts::steelPart(FIELD("Door hinge")), std::move(hinges)};
            Sketch pin = parts::at({0, -40, 7.0}, {0, 0, 1}, {1, 0, 0});
            pin.circles.push_back({{0, 0}, 7.0});
            parts::extrude(hinge.part, std::move(pin), 80.0, "Barrel");
            Sketch onPost = parts::at({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
            parts::rectangle(onPost, -34.0, -40.0, 0.0, 0.0);
            parts::extrude(hinge.part, std::move(onPost), 4.0, "Leaf");
            Sketch onDoor = parts::at({0, 0, kTube / 2.0 - kPost / 2.0}, {1, 0, 0}, {0, 1, 0});
            parts::rectangle(onDoor, kGap / 2.0, 1.0, kGap / 2.0 + kTube, 40.0);
            parts::extrude(hinge.part, std::move(onDoor), 4.0, "Leaf");
            Sketch arm = parts::at({0, 0, kTube / 2.0 - kPost / 2.0}, {1, 0, 0}, {0, 1, 0});
            parts::rectangle(arm, 1.0, 1.0, 5.0, 40.0);
            parts::extrude(hinge.part, std::move(arm), kPost / 2.0 - kTube / 2.0 + 7.0, "Leaf");
            out.parts.push_back(std::move(hinge));
        }
        if (!handles.empty()) {
            JointPart handle{FIELD("Door handle"), parts::steelPart(FIELD("Door handle")), std::move(handles)};
            for (const double y : {-60.0, 60.0}) {
                Sketch foot = parts::at({0, y, 0}, {1, 0, 0}, {0, 1, 0});
                foot.circles.push_back({{0, 0}, 5.0});
                parts::extrude(handle.part, std::move(foot), 40.0, "Foot");
            }
            Sketch grip = parts::at({0, -72, 40}, {0, 0, 1}, {1, 0, 0});
            grip.circles.push_back({{0, 0}, 7.0});
            parts::extrude(handle.part, std::move(grip), 144.0, "Grip");
            Appearance look = handle.part.appearance();
            look.color = 0xFF202225;
            handle.part.setAppearance(look);
            out.parts.push_back(std::move(handle));
        }
        out.parts.push_back(std::move(anchor));
        // The posts yellow, the panels black, as fences are.
        for (JointPart& each : out.parts) {
            Appearance look = each.part.appearance();
            if (each.name == "Post") look.color = 0xFFF2B705;
            else if (each.name.rfind("Panel", 0) == 0 || each.name.rfind("Door ", 0) == 0 || each.name.rfind("Wires", 0) == 0) look.color = 0xFF2B2D30;
            each.part.setAppearance(look);
        }
        JointView front{"front", false, {}};
        JointDimension along;
        for (const auto& p : posts) {
            if (std::fabs(p.m[11] - depth / 2.0) < 1e-6) along.points.push_back({p.m[3], 0.0, depth / 2.0});
        }
        std::sort(along.points.begin(), along.points.end());
        along.before = true;
        front.dimensions.push_back(along);
        JointDimension whole;
        whole.points = {{-length / 2.0, 0, depth / 2.0}, {length / 2.0, 0, depth / 2.0}}, whole.before = true, whole.row = 1;
        front.dimensions.push_back(whole);
        JointDimension up;
        up.vertical = true, up.points = {{-length / 2.0, 0, depth / 2.0}, {-length / 2.0, under, depth / 2.0}, {-length / 2.0, height, depth / 2.0}}, up.before = true;
        front.dimensions.push_back(up);
        JointView top{"top", false, {}};
        JointDimension deep;
        deep.vertical = true, deep.points = {{length / 2.0, 0, depth / 2.0}, {length / 2.0, 0, -depth / 2.0}};
        top.dimensions.push_back(deep);
        out.views = {front, top, JointView{"right"}, JointView{"isometric"}};
        return out;
    }
};

// --- Chain of tolerances ---------------------------------------------------------------------

class ToleranceStudy : public MachineStudy {
public:
    ToleranceStudy() : MachineStudy("tolerance_chain", FIELD("Chain of tolerances"),
                                    "The gap or overlap that is left when parts are put together: 'sizes' in mm one after another, those that open the gap positive, those that close it negative, with their upper and lower deviations; the worst case and the statistical one (each size normally spread over its tolerance), what each size adds, the share of assemblies out of the limits. 'design' gives every size the same ISO 286 grade, the coarsest that keeps the limits.") {}
    std::vector<double> sizes{60, -20, -20, -19.75}, upper{0.1, 0.05, 0.05, 0.05}, lower{-0.1, -0.05, -0.05, -0.05};
    double least = 0.0, most = 0.5, sigma = 3.0;
    int how = 0;
    std::vector<SteelField> fields() override {
        return Form()
            .group(FIELD("Sizes, those that close the gap negative"))
            .numbers("sizes", FIELD("Sizes"), sizes, "mm", -10000, 10000)
            .numbers("upper", FIELD("Upper deviations"), upper, "mm", -100, 100)
            .numbers("lower", FIELD("Lower deviations"), lower, "mm", -100, 100)
            .group(FIELD("The gap wanted"))
            .number("least", FIELD("At least"), least, "mm", -1000, 1000, 3)
            .number("most", FIELD("At most"), most, "mm", -1000, 1000, 3)
            .choice("method", FIELD("Judged by"), how, {{"worst", FIELD("the worst case: every assembly goes")}, {"statistical", FIELD("statistics: large numbers of parts")}})
            .number("sigma", FIELD("A size's tolerance is so many σ each way"), sigma, "", 1, 6, 1)
            .take();
    }
    struct Out {
        double nominal = 0, low = 0, high = 0, mean = 0, spread = 0, outside = 0;
    };
    bool sound() const { return !sizes.empty() && upper.size() == sizes.size() && lower.size() == sizes.size() && most > least; }
    Out work() const {
        Out o;
        double square = 0.0;
        for (std::size_t i = 0; i < sizes.size(); ++i) {
            const double way = sizes[i] >= 0.0 ? 1.0 : -1.0, hi = std::max(upper[i], lower[i]), lo = std::min(upper[i], lower[i]);
            o.nominal += sizes[i];
            o.high += sizes[i] + (way > 0 ? hi : -lo), o.low += sizes[i] + (way > 0 ? lo : -hi);
            o.mean += sizes[i] + way * (hi + lo) / 2.0;
            square += (hi - lo) * (hi - lo);
        }
        o.spread = std::sqrt(square) / 2.0;  // each way, for as many sigma as a size has
        const double s = std::max(o.spread / sigma, 1e-12);
        const auto below = [](double z) { return 0.5 * std::erfc(-z / std::sqrt(2.0)); };
        o.outside = below((least - o.mean) / s) + 1.0 - below((most - o.mean) / s);
        return o;
    }
    bool holds() const {
        const Out o = work();
        return how == 0 ? o.low >= least - 1e-9 && o.high <= most + 1e-9 : o.mean - o.spread >= least - 1e-9 && o.mean + o.spread <= most + 1e-9;
    }
    bool canDesign() const override { return true; }
    bool design() override {
        if (sizes.empty()) return false;
        upper.assign(sizes.size(), 0.0), lower.assign(sizes.size(), 0.0);
        for (int grade = 14; grade >= 4; --grade) {
            for (std::size_t i = 0; i < sizes.size(); ++i) {
                double it = standardTolerance(std::fabs(sizes[i]), grade);
                if (it <= 0.0) it = standardTolerance(500.0, grade) * std::fabs(sizes[i]) / 500.0;
                upper[i] = it / 2.0, lower[i] = -it / 2.0;
            }
            if (holds()) return true;
        }
        return false;
    }
    std::optional<JointReport> report(const Translate& translate) override {
        const Writer tr(translate);
        const std::string title = tr("Chain of tolerances");
        if (!sound()) return refused(tr, translate, title, "ISO 286-1", fields(), FIELD("every size needs an upper and a lower deviation, and the gap a largest over its least"));
        const Out o = work();
        JointReport out = begin(tr, title, "ISO 286-1");
        // The limits, the worst case and the bell of the statistical one.
        ReportFigure f;
        f.caption = tr("The gap: its limits, the worst case (light) and how it is spread");
        {
            const double from = std::min(least, o.low), to = std::max(most, o.high), room = std::max(to - from, 1e-6), k = 100.0 / room;
            const auto at = [&](double v) { return (v - from) * k; };
            stroke(f, {{-4, 0}, {104, 0}}, Pen::Light);
            for (const double v : {least, most}) {
                stroke(f, {{at(v), -3}, {at(v), 42}}, Pen::Bad);
                f.labels.push_back({{at(v), -8}, num(v, 3), 1, Pen::Bad});
            }
            stroke(f, {{at(o.low), 4}, {at(o.high), 4}}, Pen::Light);
            stroke(f, {{at(o.low), 1.5}, {at(o.low), 6.5}}, Pen::Light), stroke(f, {{at(o.high), 1.5}, {at(o.high), 6.5}}, Pen::Light);
            const double s = std::max(o.spread / sigma, 1e-9);
            std::vector<Point2> bell;
            for (int i = -40; i <= 40; ++i) bell.push_back({at(o.mean + 0.1 * i * s), 38.0 * std::exp(-0.005 * i * i)});
            stroke(f, bell, Pen::Good);
        }
        out.figures.push_back(std::move(f));
        giveFields(out, tr, fields());
        ReportSection s{tr("What each size adds"), {}};
        double all = 0.0, square = 0.0;
        for (std::size_t i = 0; i < sizes.size(); ++i) all += std::fabs(upper[i] - lower[i]), square += std::pow(upper[i] - lower[i], 2);
        for (std::size_t i = 0; i < sizes.size(); ++i) {
            const double t = std::fabs(upper[i] - lower[i]);
            s.lines.push_back({std::to_string(i + 1) + ".  " + given(sizes[i]), "", num(t, 3) + " mm, " + num(all > 0 ? 100.0 * t / all : 0.0, 0) + " % / " + num(square > 0 ? 100.0 * t * t / square : 0.0, 0) + " %", "", ""});
        }
        out.sections.push_back(std::move(s));
        ReportSection g{tr("The gap"), {}};
        line(g, tr("By the sizes alone"), "", o.nominal, 3, "mm");
        g.lines.push_back({tr("Worst case, least / largest"), "", num(o.low, 3) + " / " + num(o.high, 3), "mm", ""});
        g.lines.push_back({tr("Statistical, least / largest"), "", num(o.mean - o.spread, 3) + " / " + num(o.mean + o.spread, 3), "mm", ""});
        g.lines.push_back({tr("Assemblies out of the limits"), "", o.outside < 1e-7 ? "< 0,1" : num(o.outside * 1e6, o.outside < 1e-5 ? 1 : 0), "ppm", ""});
        out.sections.push_back(std::move(g));
        Checks checks{out};
        const double low = how == 0 ? o.low : o.mean - o.spread, high = how == 0 ? o.high : o.mean + o.spread, middle = (least + most) / 2.0, half = (most - least) / 2.0;
        checks.add(tr("Least gap"), low, least, "mm", (middle - low) / half, "", 3);
        checks.add(tr("Largest gap"), high, most, "mm", (high - middle) / half, "", 3);
        std::vector<std::string> notes = {FIELD("the second share is the statistical one: the coarsest size rules it; tighten that one first")};
        if (how == 1) notes.push_back(FIELD("statistics hold for parts made in numbers, in the middle of their tolerance; for a single machine take the worst case"));
        done(out, tr, translate, checks.worst, notes);
        return out;
    }
};

}  // namespace

void addGuardStudies(std::vector<std::unique_ptr<SteelStudy>>& all) {
    all.push_back(std::make_unique<FenceStudy>());
    all.push_back(std::make_unique<DistanceStudy>());
    all.push_back(std::make_unique<ToleranceStudy>());
}

}  // namespace ctrl3d::core::machine
