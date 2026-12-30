#pragma once

// What the studies of machine elements give each other; for the sources of core alone.

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "JointParts.h"
#include "StudyForm.h"
#include "ToolboxParts.h"
#include "ctrl3d/core/SteelStudy.h"

#ifndef FIELD
#define FIELD(text) QT_TRANSLATE_NOOP("Joint", text)
#endif

namespace ctrl3d::core::machine {

using namespace writing;
constexpr double kPi = 3.14159265358979323846;

inline JointReport begin(const Writer& tr, const std::string& subtitle, const char* standard) {
    JointReport out = start(tr, subtitle);
    out.title = tr(FIELD("Calculation of a machine element"));
    out.standard = standard;
    return out;
}
// A check with its use kept in the report's worst.
struct Checks {
    JointReport& out;
    double worst = 0.0;
    void add(const std::string& name, double acting, double resistance, const char* unit, double use, const char* clause, int decimals = 1) {
        out.checks.push_back({name, num(acting, decimals), num(resistance, decimals), unit, std::min(use, 99.0), clause});
        worst = std::max(worst, use);
    }
    // At least so much is wanted.
    void least(const std::string& name, double has, double wanted, const char* unit, const char* clause, int decimals = 1) {
        add(name, wanted, has, unit, has > 0.0 ? wanted / has : 99.0, clause, decimals);
    }
};
inline void line(ReportSection& to, const std::string& text, const char* symbol, double value, int decimals, const char* unit, const char* clause = "") {
    to.lines.push_back({text, symbol, num(value, decimals), unit, clause});
}
// Without the sentence on clauses of the steel standards.
inline void done(JointReport& out, const Writer& tr, const Translate& translate, double worst, const std::vector<std::string>& notes) {
    finish(out, tr, translate, worst, {}, nullptr);
    for (const std::string& note : notes) out.notes.push_back(capital(tr(note.c_str())));
    out.verdict = worst <= 1.0 ? tr(FIELD("It is enough.")) : tr(FIELD("It is not enough."));
}

// What a study is called, kept once.
class MachineStudy : public SteelStudy {
public:
    MachineStudy(const char* id, const char* title, const char* about) : m_id(id), m_title(title), m_about(about) {}
    const char* id() const override { return m_id; }
    const char* title() const override { return m_title; }
    const char* about() const override { return m_about; }

private:
    const char *m_id, *m_title, *m_about;
};
// Numbers that make no sense together: a report that says so.
inline JointReport refused(const Writer& tr, const Translate& translate, const std::string& subtitle, const char* standard, const std::vector<SteelField>& fields, const std::string& why);

// A turned body about X from x = 0: its half section as x along the shaft and radius.
JointPart turned(const char* name, const std::vector<Point2>& section);
// A toolbox part with its own designation as its name.
JointPart bought(ToolboxKind kind, const std::string& size, double length, std::vector<Transform> places);
// Its Y along X, its y = 0 at x.
inline Transform onShaft(double x, bool turnedRound = false) { return parts::along({x, 0, 0}, {turnedRound ? -1.0 : 1.0, 0, 0}); }

inline JointReport refused(const Writer& tr, const Translate& translate, const std::string& subtitle, const char* standard, const std::vector<SteelField>& fields, const std::string& why) {
    JointReport out = begin(tr, subtitle, standard);
    giveFields(out, tr, fields);
    done(out, tr, translate, 99.0, {why});
    return out;
}

// ISO 261, coarse.
inline double pitchOf(double d) {
    return d <= 3 ? 0.5 : d <= 4 ? 0.7 : d <= 5 ? 0.8 : d <= 6 ? 1.0 : d <= 8 ? 1.25 : d <= 10 ? 1.5 : d <= 12 ? 1.75 : d <= 16 ? 2.0 : d <= 22 ? 2.5 : d <= 27 ? 3.0 : d <= 33 ? 3.5 : 4.0;
}
// How far a hexagon screw L long is turned to lie in the thread of a hole that begins 'grip' under its
// head: the threads of both start in the X of their own frames.
inline double threadTurn(double L, double grip, double pitch) {
    const double turns = (L - grip) / pitch;
    return kPi - 2.0 * kPi * (turns - std::floor(turns));
}
inline Transform inThread(double L, double grip, double pitch) { return Transform::rotation(0, 1, 0, threadTurn(L, grip, pitch)); }
// Its nut, 'grip' under the head, in the frame of the screw.
inline Transform nutUnder(double L, double grip, double pitch) {
    const double a = threadTurn(L, grip, pitch), c = std::cos(a), s = std::sin(a);
    Transform t;
    t.m = {c, 0, s, 0, 0, -1, 0, -grip, s, 0, -c, 0};
    return t;
}

using Pen = ReportFigure::Pen;
inline void stroke(ReportFigure& f, std::vector<Point2> points, Pen pen = Pen::Heavy, bool dashed = false) { f.lines.push_back({std::move(points), pen, dashed}); }

struct ShaftSteel {
    const char* name;
    double Rm, Re, bend, torsion, E;  // N/mm², fatigue limits fully reversed (DIN 743-3), for 16 mm
};
const std::vector<ShaftSteel>& shaftSteels();
std::vector<std::string> shaftSteelNames();
const ShaftSteel& shaftSteel(const std::string& name);

// DIN 6885-1: the key and its seat for a shaft.
struct KeySeat {
    double from, to, b, h, t1, t2;  // over 'from' up to 'to' mm; the seat's depth in the shaft and the hub
};
const KeySeat* keySeat(double shaft);

const std::vector<ToolboxKind>& bearingKinds();
// The life and what goes into it, ISO 281.
struct BearingLife {
    double P = 0.0, P0 = 0.0, e = 0.0, X = 1.0, Y = 0.0;  // kN
    double L10 = 0.0, hours = 0.0;                        // million turns, hours
    double a1 = 1.0, aIso = 1.0, modified = 0.0;          // hours with a1 and aISO
    double kappa = 0.0, nu1 = 0.0;
    double safety = 0.0;                                  // C0 / P0
    double speed = 0.0;                                   // the limit, 0 unknown
};
struct BearingUse {
    double radial = 0.0, axial = 0.0, rpm = 0.0;  // N
    int reliability = 0;                          // of 90, 95, 96, 97, 98, 99 %
    double viscosity = 0.0;                       // mm²/s where it runs; 0: aISO left at 1
    double cleanness = 0.5;                       // eC
};
BearingLife bearingLife(const BearingData& bearing, const BearingUse& use);

void addShaftStudies(std::vector<std::unique_ptr<SteelStudy>>& all);    // StudyShaft.cpp
void addJoiningStudies(std::vector<std::unique_ptr<SteelStudy>>& all);  // StudyJoining.cpp
void addMovingStudies(std::vector<std::unique_ptr<SteelStudy>>& all);   // StudyMoving.cpp: springs, cylinders
void addGuardStudies(std::vector<std::unique_ptr<SteelStudy>>& all);    // StudyGuard.cpp: fences, distances, tolerances
void addConveyorStudies(std::vector<std::unique_ptr<SteelStudy>>& all); // StudyConveyor.cpp
void addMachineTexts(std::vector<const char*>& names, std::vector<const char*>& notes);

}  // namespace ctrl3d::core::machine
