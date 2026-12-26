#include "ctrl3d/core/StructuralModel.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <set>

namespace ctrl3d::core {

namespace {

constexpr double kPi = 3.14159265358979323846;
using Vector = StructuralModel::Vector;
using Works = StructuralModel::Works;
using Kind = FrameMember::Kind;

double part(double a, double b, double from, double to) { return b > a ? std::max(0.0, std::min(b, to) - std::max(a, from)) / (b - a) : 0.0; }
bool nothing(const Vector& v, double under) { return std::fabs(v[0]) < under && std::fabs(v[1]) < under && std::fabs(v[2]) < under; }

class Builder {
public:
    StructuralModel out;

    int node(const Vector& at) {
        const std::array<long long, 3> cell = {std::llround(at[0]), std::llround(at[1]), std::llround(at[2])};
        for (long long x = -1; x <= 1; ++x)
            for (long long y = -1; y <= 1; ++y)
                for (long long z = -1; z <= 1; ++z)
                    if (const auto found = m_nodes.find({cell[0] + x, cell[1] + y, cell[2] + z}); found != m_nodes.end()) return found->second;
        out.nodes.push_back({at, {}});
        return m_nodes[cell] = static_cast<int>(out.nodes.size()) - 1;
    }
    int section(ToolboxKind kind, const std::string& size, double haunch = 0.0) {
        haunch = std::round(haunch);
        for (std::size_t i = 0; i < out.sections.size(); ++i)
            if (out.sections[i].kind == kind && out.sections[i].size == size && out.sections[i].haunch == haunch) return static_cast<int>(i);
        std::string name = toolboxDesignation(Standard::Iso, kind, size, 0.0);
        if (haunch > 0.0) name += " + " + std::to_string(static_cast<int>(haunch));
        out.sections.push_back({kind, size, name, haunch});
        return static_cast<int>(out.sections.size()) - 1;
    }
    // Two bars never lie on one another: the first one stays.
    int member(const char* name, int a, int b, int section, const std::string& grade, const Vector& up, Works works = Works::Bent, bool hinged = false) {
        if (a == b || !m_pairs.insert({std::min(a, b), std::max(a, b)}).second) return -1;
        StructuralModel::Member m;
        m.name = name, m.a = a, m.b = b, m.section = section, m.grade = grade, m.up = up, m.works = works;
        if (hinged) m.freeA[4] = m.freeA[5] = m.freeB[4] = m.freeB[5] = true;
        out.members.push_back(std::move(m));
        return static_cast<int>(out.members.size()) - 1;
    }

private:
    std::map<std::array<long long, 3>, int> m_nodes;
    std::set<std::pair<int, int>> m_pairs;
};

// One frame of the plane calculation set up in space.
struct Stood {
    struct Segment {
        int bar = 0, member = 0;         // of the model, of the frame
        double from = 0.0, to = 0.0;     // mm along the frame's member
    };
    std::vector<Segment> segments;
    std::vector<std::vector<std::pair<double, int>>> stops;     // of each of the frame's members: mm along it, node
    double z = 0.0, strip = 1.0;         // of what the plane frame carries
    // The node at a stop, the nearest within a hand's breadth.
    int at(std::size_t member, double s) const {
        int best = -1;
        double near = 60.0;
        for (const auto& [where, node] : stops[member])
            if (std::fabs(where - s) < near) near = std::fabs(where - s), best = node;
        return best;
    }
};

struct Plane {
    PortalFrame f;
    FrameStatics s;
    double cos = 1.0, sin = 0.0;

    Vector placed(const FrameMember& m, double along, double z) const {
        const double x0 = m.aisle * f.span;
        if (m.kind == Kind::Column) return {m.right ? f.width() : 0.0, along, z};
        if (m.kind == Kind::Inner) return {x0, along, z};
        return {m.right ? x0 + f.span - along * cos : x0 + along * cos, f.eaves + along * sin, z};
    }
    // Where a point of the plane lies along this member, if it does.
    std::optional<double> along(const FrameMember& m, double x, double y) const {
        const double s1 = m.kind == Kind::Rafter ? (m.right ? (m.aisle + 1) * f.span - x : x - m.aisle * f.span) / cos : y;
        if (s1 < -1.0 || s1 > m.length + 1.0) return std::nullopt;
        const Vector p = placed(m, s1, 0.0);
        return std::hypot(p[0] - x, p[1] - y) < 1.0 ? std::optional(s1) : std::nullopt;
    }
    Vector up(const FrameMember& m) const {
        if (m.kind != Kind::Rafter) return {1, 0, 0};
        return {m.right ? sin : -sin, cos, 0};
    }
    // What a load is on this stretch of a member, on the average.
    std::array<double, 2> mean(const FrameLoad& load, std::size_t member, double from, double to) const {
        std::array<double, 2> q{};
        for (std::size_t i = 0; i < s.bars.size(); ++i) {
            if (static_cast<std::size_t>(s.bars[i].member) != member) continue;
            const double share = part(from, to, s.bars[i].from, s.bars[i].to);
            q[0] += share * load.bars[i][0], q[1] += share * load.bars[i][1];
        }
        return q;
    }
    double own(std::size_t member, double from, double to) const {
        double q = 0.0;
        for (const FrameStatics::Bar& bar : s.bars)
            if (static_cast<std::size_t>(bar.member) == member) q += bar.own * part(from, to, bar.from, bar.to);
        return q;
    }
    double deep(std::size_t member, double from, double to) const {
        double d = 0.0;
        for (const FrameStatics::Bar& bar : s.bars)
            if (static_cast<std::size_t>(bar.member) == member) d += bar.deep * part(from, to, bar.from, bar.to);
        return d;
    }
};

std::optional<Plane> planeOf(const PortalFrame& frame, std::string* error) {
    const auto refuse = [&](const std::string& why) {
        if (error != nullptr) *error = why;
        return std::nullopt;
    };
    Plane p;
    p.f = frame.settled();
    const auto check = checkPortal(frame, &p.s);
    if (!check) return refuse("the frame's sizes make no sense together");
    if (!check->refuses.empty()) return refuse(check->refuses);
    const double slope = p.f.slope * kPi / 180.0;
    p.cos = std::cos(slope), p.sin = std::sin(slope);
    return p;
}

// Where a member of the frame has to have a node: at its ends, where a force acts, where the wind changes, in its haunch.
std::vector<double> neededOn(const Plane& p, std::size_t member) {
    const FrameMember& m = p.s.members[member];
    std::vector<double> must = {0.0, m.length};
    for (std::size_t n = 0; n < p.s.frame.nodes.size(); ++n) {
        const bool loaded = std::any_of(p.s.actions.begin(), p.s.actions.end(), [&](const FrameStatics::Action& a) { return n < a.load.nodes.size() && !nothing(a.load.nodes[n], 1e-6); });
        if (!loaded) continue;
        if (const auto s = p.along(m, p.s.frame.nodes[n].x, p.s.frame.nodes[n].y)) must.push_back(*s);
    }
    for (const FrameStatics::Action& a : p.s.actions)
        if (a.force > 0.0 && m.kind == Kind::Column && !m.right) must.push_back(a.height);
    std::vector<double> good;
    std::vector<const FrameStatics::Bar*> bars;
    for (const FrameStatics::Bar& bar : p.s.bars)
        if (static_cast<std::size_t>(bar.member) == member) bars.push_back(&bar);
    std::sort(bars.begin(), bars.end(), [](const auto* a, const auto* b) { return a->from < b->from; });
    double haunchFrom = -1.0;
    for (std::size_t i = 0; i <= bars.size(); ++i) {
        const bool deep = i < bars.size() && bars[i]->deep > 0.0;
        if (deep && haunchFrom < 0.0) haunchFrom = bars[i]->from;
        if (!deep && haunchFrom >= 0.0) {
            const double to = bars[i - 1]->to;
            for (int k = 0; k <= 3; ++k) good.push_back(haunchFrom + (to - haunchFrom) * k / 3.0);
            haunchFrom = -1.0;
        }
        if (i == 0 || i == bars.size()) continue;
        const std::size_t before = static_cast<std::size_t>(bars[i - 1] - p.s.bars.data()), after = static_cast<std::size_t>(bars[i] - p.s.bars.data());
        const bool jumps = std::any_of(p.s.actions.begin(), p.s.actions.end(), [&](const FrameStatics::Action& a) {
            return a.group == 'W' && std::hypot(a.load.bars[before][0] - a.load.bars[after][0], a.load.bars[before][1] - a.load.bars[after][1]) > 0.02;
        });
        if (jumps) good.push_back(bars[i]->from);
    }
    must.insert(must.end(), good.begin(), good.end());
    return must;
}

Stood stand(Builder& build, const Plane& p, double z, double strip, const std::vector<std::vector<double>>& more) {
    Stood out;
    out.z = z, out.strip = strip;
    out.stops.resize(p.s.members.size());
    const PortalFrame& f = p.f;
    for (std::size_t i = 0; i < p.s.members.size(); ++i) {
        const FrameMember& m = p.s.members[i];
        // What joins it here goes first, then what the loads want.
        std::vector<double> kept = {0.0, m.length};
        const auto take = [&](const std::vector<double>& all, double near) {
            for (const double s : all)
                if (s > near && s < m.length - near && std::none_of(kept.begin(), kept.end(), [&](double k) { return std::fabs(k - s) < near; })) kept.push_back(s);
        };
        take(more[i], 30.0);
        take(neededOn(p, i), 30.0);
        std::sort(kept.begin(), kept.end());
        for (const double s : kept) out.stops[i].push_back({s, build.node(p.placed(m, s, z))});
        const bool rafter = m.kind == Kind::Rafter;
        const ToolboxKind kind = rafter ? f.rafterKind : m.kind == Kind::Inner ? f.innerKind : f.columnKind;
        const std::string& size = rafter ? f.rafterSize : m.kind == Kind::Inner ? f.innerSize : f.columnSize;
        for (std::size_t k = 0; k + 1 < kept.size(); ++k) {
            const int bar = build.member(rafter ? "Rafter" : "Column", out.stops[i][k].second, out.stops[i][k + 1].second, build.section(kind, size, rafter ? p.deep(i, kept[k], kept[k + 1]) : 0.0), f.grade, p.up(m));
            if (bar >= 0) out.segments.push_back({bar, static_cast<int>(i), kept[k], kept[k + 1]});
        }
        if (rafter) continue;
        auto& held = build.out.nodes[static_cast<std::size_t>(out.stops[i].front().second)].held;
        held[0] = held[1] = held[2] = held[4] = true;
        held[5] = f.fixedBase;
    }
    return out;
}

// An action of the plane frame on one of the frames in space.
void loadFrame(StructuralModel::Case& to, const Plane& p, const Stood& at, const FrameStatics::Action& a, const FrameLoad& load, double factor) {
    for (const Stood::Segment& s : at.segments) {
        const auto q = p.mean(load, static_cast<std::size_t>(s.member), s.from, s.to);
        const double own = a.group == 'G' ? p.own(static_cast<std::size_t>(s.member), s.from, s.to) : 0.0;   // the same in every frame
        const Vector all = {q[0] * factor, (q[1] + own) * factor - own, 0.0};
        if (!nothing(all, 1e-9)) to.lines.push_back({s.bar, all});
    }
    for (std::size_t n = 0; n < load.nodes.size(); ++n) {
        const auto& force = load.nodes[n];
        if (nothing(force, 1e-6)) continue;
        for (std::size_t i = 0; i < p.s.members.size(); ++i) {
            const auto s = p.along(p.s.members[i], p.s.frame.nodes[n].x, p.s.frame.nodes[n].y);
            const int node = s ? at.at(i, *s) : -1;
            if (node < 0) continue;
            to.points.push_back({node, {force[0] * factor, force[1] * factor, 0.0}, {0.0, 0.0, force[2] * factor}});
            break;
        }
    }
}

std::string factorOf(double value) {
    char text[32];
    std::snprintf(text, sizeof text, "%.3f", value);
    std::string out = text;
    while (out.back() == '0') out.pop_back();
    if (out.back() == '.') out.pop_back();
    return out;
}
void nameCombination(StructuralModel::Combination& c, const std::vector<StructuralModel::Case>& cases) {
    c.name.clear();
    for (const auto& [factor, which] : c.parts) {
        if (!c.name.empty()) c.name += factor < 0.0 ? " - " : " + ";
        if (std::fabs(factor) != 1.0) c.name += factorOf(std::fabs(factor)) + " ";
        c.name += cases[static_cast<std::size_t>(which)].symbol;
    }
}

void generalNotes(StructuralModel& out, const Plane& p) {
    out.notes.push_back("the case G holds the weight of every bar: do not let the program add it again");
    out.notes.push_back("the frames' initial sway is not among the loads: 1/" + std::to_string(std::lround(1.0 / p.s.sway)));
    if (p.f.side.where > 0) out.notes.push_back("the lean-to is there as the loads it puts on the columns");
}

}  // namespace

double StructuralModel::lengthOf(const Member& m) const {
    const Vector &p = nodes[static_cast<std::size_t>(m.a)].at, &q = nodes[static_cast<std::size_t>(m.b)].at;
    return std::sqrt((q[0] - p[0]) * (q[0] - p[0]) + (q[1] - p[1]) * (q[1] - p[1]) + (q[2] - p[2]) * (q[2] - p[2]));
}

StructuralModel::Vector StructuralModel::total(const Case& load) const {
    Vector out{};
    for (const LineLoad& l : load.lines)
        for (std::size_t a = 0; a < 3; ++a) out[a] += l.q[a] * lengthOf(members[static_cast<std::size_t>(l.member)]);
    for (const PointLoad& l : load.points)
        for (std::size_t a = 0; a < 3; ++a) out[a] += l.force[a];
    return out;
}

std::optional<StructuralSection> sectionOf(const StructuralModel::Section& section) {
    const auto v = toolboxSection(section.kind, section.size);
    if (!v) return std::nullopt;
    const auto d = rolledDimensions(section.kind, section.size);
    StructuralSection out{v->area, v->Iy, v->Iz, v->It, 0.0, 0.0};
    if (d) out.low = -d->h / 2.0, out.high = d->h / 2.0;
    if (section.haunch <= 0.0 || !d) return out;
    // As the frame is calculated: a flange and a web like the beam's own under it.
    if (section.haunch <= d->tf) return out;
    const double web = section.haunch - d->tf, flange = d->b * d->tf, wall = web * d->tw;
    const double zf = -(d->h / 2.0 + section.haunch - d->tf / 2.0), zw = -(d->h / 2.0 + web / 2.0);
    out.area += flange + wall;
    const double middle = (flange * zf + wall * zw) / out.area;
    out.Iy = v->Iy + v->area * middle * middle + flange * (zf - middle) * (zf - middle) + wall * web * web / 12.0 + wall * (zw - middle) * (zw - middle) + flange * d->tf * d->tf / 12.0;
    out.Iz += d->tf * d->b * d->b * d->b / 12.0 + web * d->tw * d->tw * d->tw / 12.0;
    out.It += (d->b * d->tf * d->tf * d->tf + web * d->tw * d->tw * d->tw) / 3.0;
    out.high = d->h / 2.0 - middle, out.low = -d->h / 2.0 - section.haunch - middle;
    return out;
}

std::optional<StructuralModel> portalStructure(const PortalFrame& frame, std::string* error) {
    const auto plane = planeOf(frame, error);
    if (!plane) return std::nullopt;
    const Plane& p = *plane;
    Builder build;
    StructuralModel& out = build.out;
    out.name = "Portal frame", out.plane = true;
    // The purlins and the bracing at the eaves hold it upright.
    const auto check = checkPortal(frame);
    std::vector<std::vector<double>> more(p.s.members.size());
    for (std::size_t i = 0; i < more.size(); ++i)
        if (p.s.members[i].kind == Kind::Rafter) more[i] = check->purlinsAt;
    const Stood at = stand(build, p, 0.0, 1.0, more);
    for (std::size_t i = 0; i < more.size(); ++i) {
        for (const double s : more[i])
            if (const int node = at.at(i, s); node >= 0) out.nodes[static_cast<std::size_t>(node)].held[2] = true;
        out.nodes[static_cast<std::size_t>(at.stops[i].back().second)].held[2] = true;
    }
    for (const FrameStatics::Action& a : p.s.actions) {
        StructuralModel::Case one{a.symbol, a.text, a.group, {}, {}, 0.0};
        loadFrame(one, p, at, a, a.load, 1.0);
        if (!a.load.heat.empty()) one.heat = a.load.heat.front() / kSteelStretch;
        if (a.force > 0.0)
            if (const int node = at.at(0, a.height); node >= 0) one.points.push_back({node, {0.0, 0.0, a.force * 1000.0}, {}});
        out.cases.push_back(std::move(one));
    }
    for (const FrameStatics::Mix& mix : p.s.mixes) {
        StructuralModel::Combination one{"", mix.parts, mix.service, mix.accident};
        nameCombination(one, out.cases);
        out.combinations.push_back(std::move(one));
    }
    generalNotes(out, p);
    return std::move(build.out);
}

std::optional<StructuralModel> hallStructure(const SteelHall& hall, std::string* error) {
    const auto refuse = [&](const std::string& why) {
        if (error != nullptr) *error = why;
        return std::nullopt;
    };
    const auto checked = checkHall(hall);
    if (!checked) return refuse("the frame's sizes make no sense together");
    if (!checked->frame.refuses.empty()) return refuse(checked->frame.refuses);
    const HallCheck& c = *checked;
    const SteelHall& h = c.together;
    const auto plane = planeOf(h.frame, error);
    if (!plane) return std::nullopt;
    const Plane& p = *plane;
    const PortalFrame& f = p.f;
    const HallBracing& b = h.bracing;
    Builder build;
    StructuralModel& out = build.out;
    out.name = "Steel hall";
    const std::size_t frames = static_cast<std::size_t>(f.bays) + 1, last = frames - 1;
    const std::vector<int> bays = bracedBays(b);
    const auto isBraced = [&](int bay) { return std::find(bays.begin(), bays.end(), bay) != bays.end(); };
    const int panels = f.mono ? b.panels : b.panels / 2;
    const std::vector<GableLine> lines = c.posts.empty() ? std::vector<GableLine>{} : gableLines(h, c);
    const auto railsOn = [&](const FrameMember& m) -> const std::vector<double>& { return m.right ? c.railsRight : c.railsAt; };
    const auto tierOf = [&](const FrameMember& m, int i) { return m.length * i / b.tiers; };

    // --- The frames ----------------------------------------------------------------------------------------
    std::vector<Stood> stood;
    for (std::size_t k = 0; k < frames; ++k) {
        const int at = static_cast<int>(k);
        const bool braced = (at > 0 && isBraced(at - 1)) || (at < f.bays && isBraced(at));
        const double strip = ((at > 0 ? f.bayAt(at - 1) : 0.0) + (at < f.bays ? f.bayAt(at) : 0.0)) / 2.0;
        std::vector<std::vector<double>> more(p.s.members.size());
        for (std::size_t i = 0; i < more.size(); ++i) {
            const FrameMember& m = p.s.members[i];
            if (m.kind == Kind::Rafter) {
                if (braced)
                    for (int n = 0; n <= panels; ++n) more[i].push_back(m.length * n / panels);
                if (k == 0 || k == last)
                    for (const GableLine& line : lines)
                        if (const auto s = p.along(m, line.x, f.axisAt(line.x)); s && line.post >= 0) more[i].push_back(*s);
                more[i].insert(more[i].end(), c.frame.purlinsAt.begin(), c.frame.purlinsAt.end());
            } else {
                if (braced)
                    for (int n = 1; n < b.tiers; ++n) more[i].push_back(tierOf(m, n));
                if (m.kind == Kind::Column) more[i].insert(more[i].end(), railsOn(m).begin(), railsOn(m).end());
            }
        }
        stood.push_back(stand(build, p, f.frameAt(at), strip / f.spacing, more));
    }
    // --- What runs along the hall ---------------------------------------------------------------------------
    const int purlin = build.section(h.purlin.kind, h.purlin.size), rail = build.section(h.rail.kind, h.rail.size);
    const int postOf = build.section(b.postKind, b.postSize), roofOf = build.section(b.roofKind, b.roofSize), wallOf = build.section(b.wallKind, b.wallSize);
    for (int bay = 0; bay < f.bays; ++bay) {
        const Stood &back = stood[static_cast<std::size_t>(bay)], &front = stood[static_cast<std::size_t>(bay) + 1];
        const bool braced = isBraced(bay);
        const auto across = [&](const char* name, int a, int z, int section, const std::string& grade, const Vector& up, Works works) {
            if (a >= 0 && z >= 0) build.member(name, a, z, section, grade, up, works, works == Works::Bent);
        };
        for (std::size_t i = 0; i < p.s.members.size(); ++i) {
            const FrameMember& m = p.s.members[i];
            const Vector up = p.up(m);
            if (m.kind == Kind::Rafter) {
                if (braced) {
                    for (int n = 0; n <= panels; ++n) {
                        const double s = m.length * n / panels, next = m.length * (n + 1) / panels;
                        across("Bracing post", back.at(i, s), front.at(i, s), postOf, b.grade, up, Works::Axial);
                        if (n == panels) break;
                        across("Roof diagonal", back.at(i, s), front.at(i, next), roofOf, b.grade, up, Works::Pulled);
                        across("Roof diagonal", back.at(i, next), front.at(i, s), roofOf, b.grade, up, Works::Pulled);
                    }
                }
                for (const double s : c.frame.purlinsAt) across("Purlin", back.at(i, s), front.at(i, s), purlin, h.purlin.grade, up, Works::Bent);
                continue;
            }
            if (braced) {
                for (int n = 0; n < b.tiers; ++n) {
                    const double low = tierOf(m, n), high = tierOf(m, n + 1);
                    across("Wall diagonal", back.at(i, low), front.at(i, high), wallOf, b.grade, up, Works::Pulled);
                    across("Wall diagonal", back.at(i, high), front.at(i, low), wallOf, b.grade, up, Works::Pulled);
                    if (n > 0) across("Bracing post", back.at(i, low), front.at(i, low), postOf, b.grade, up, Works::Axial);
                }
            }
            if (m.kind != Kind::Column) continue;
            const HallSide side = m.right ? HallSide::Right : HallSide::Left;
            const std::vector<double>& rails = railsOn(m);
            for (std::size_t r = 0; r < rails.size(); ++r) {
                // Not where it ends at a gate's or a window's jambs.
                const bool cut = std::any_of(c.openings.begin(), c.openings.end(), [&](const HallOpening& o) { return o.side == side && o.cell == bay && std::find(o.cut.begin(), o.cut.end(), static_cast<int>(r)) != o.cut.end(); });
                if (!cut) across("Rail", back.at(i, rails[r]), front.at(i, rails[r]), rail, h.rail.grade, {m.right ? 1.0 : -1.0, 0, 0}, Works::Bent);
            }
        }
    }
    // --- The gables' posts ------------------------------------------------------------------------------------
    struct Post {
        std::size_t gable = 0;           // 0 at the back, 1 in front
        std::vector<std::pair<int, double>> bars;     // of the model: its length
        double x = 0.0, wide = 0.0, from = 0.0, to = 0.0;
        double own = 0.0;                // N/mm
    };
    std::vector<Post> posts;
    for (const std::size_t gable : {std::size_t{0}, std::size_t{1}}) {
        const Stood& at = stood[gable == 0 ? 0 : last];
        for (std::size_t i = 0; i < lines.size(); ++i) {
            const GableLine& line = lines[i];
            Post one;
            one.gable = gable, one.x = line.x;
            one.from = i > 0 ? (lines[i - 1].x + line.x) / 2.0 : line.x, one.to = i + 1 < lines.size() ? (lines[i + 1].x + line.x) / 2.0 : line.x;
            one.wide = one.to - one.from;
            if (line.post < 0) {
                for (const Stood::Segment& s : at.segments) {
                    const FrameMember& m = p.s.members[static_cast<std::size_t>(s.member)];
                    if (m.kind != Kind::Rafter && std::fabs(p.placed(m, 0.0, 0.0)[0] - line.x) < 1.0) one.bars.push_back({s.bar, s.to - s.from});
                }
            } else {
                int head = -1;
                for (std::size_t m = 0; m < p.s.members.size() && head < 0; ++m)
                    if (p.s.members[m].kind == Kind::Rafter)
                        if (const auto s = p.along(p.s.members[m], line.x, f.axisAt(line.x))) head = at.at(m, *s);
                if (head < 0) continue;
                const Vector top = out.nodes[static_cast<std::size_t>(head)].at;
                const int foot = build.node({top[0], 0.0, at.z});
                auto& held = out.nodes[static_cast<std::size_t>(foot)].held;
                held[0] = held[1] = held[2] = held[4] = true;
                const int bar = build.member("Gable post", foot, head, build.section(h.post.kind, h.post.size), h.post.grade, {0, 0, gable == 0 ? -1.0 : 1.0});
                if (bar < 0) continue;
                // Its bolts stand in upright slots: the rafter does not sit on it.
                out.members[static_cast<std::size_t>(bar)].freeB = {true, false, false, true, true, true};
                one.bars.push_back({bar, top[1]});
                if (const auto v = toolboxSection(h.post.kind, h.post.size)) one.own = v->mass * 9.81 / 1000.0;
            }
            posts.push_back(std::move(one));
        }
    }

    // --- The loads ---------------------------------------------------------------------------------------------
    const std::size_t second = std::min<std::size_t>(1, last);      // where a crane stands, a vehicle hits
    const double qp = c.frame.pressure.qp, height = f.top(), wide = f.width(), length = f.hallLength(), eAcross = std::min(length, 2.0 * height);
    // Table 7.1, along the hall as the bracing takes it.
    const double hd = std::clamp((height / length - 0.25) / 0.75, 0.0, 1.0), D = 0.7 + 0.1 * hd, E = -(0.3 + 0.2 * hd);
    double rafters = 0.0;                // mm, of all frames, each by its strip
    for (const Stood& each : stood)
        for (const Stood::Segment& s : each.segments)
            if (p.s.members[static_cast<std::size_t>(s.member)].kind == Kind::Rafter) rafters += (s.to - s.from) * each.strip;
    const auto alongRoof = [&](StructuralModel::Case& to, double force) {    // N along the hall over the whole roof
        for (const Stood& each : stood)
            for (const Stood::Segment& s : each.segments)
                if (p.s.members[static_cast<std::size_t>(s.member)].kind == Kind::Rafter) to.lines.push_back({s.bar, {0.0, 0.0, force * each.strip / rafters}});
    };
    // A pressure on a gable, + inwards: on its posts and corner columns, or without any on its rafters, the upper half.
    const auto onGable = [&](StructuralModel::Case& to, std::size_t gable, const std::function<double(double, double)>& pressure) {
        const double way = gable == 0 ? 1.0 : -1.0;
        for (const Post& post : posts) {
            if (post.gable != gable) continue;
            const double q = way * pressure(post.from, post.to) * post.wide / 1000.0;
            for (const auto& [bar, own] : post.bars) to.lines.push_back({bar, {0.0, 0.0, q}});
        }
        if (!lines.empty()) return;
        const Stood& at = stood[gable == 0 ? 0 : last];
        for (const Stood::Segment& s : at.segments) {
            const FrameMember& m = p.s.members[static_cast<std::size_t>(s.member)];
            if (m.kind != Kind::Rafter) continue;
            const Vector one = p.placed(m, s.from, 0.0), two = p.placed(m, s.to, 0.0);
            to.lines.push_back({s.bar, {0.0, 0.0, way * pressure(std::min(one[0], two[0]), std::max(one[0], two[0])) * (one[1] + two[1]) / 4.0 / 1000.0 * p.cos}});
        }
    };
    std::vector<std::vector<int>> caseOf(p.s.actions.size());    // the wind along the hall is two: from the back, from the front
    int shakenAcross = -1, shakenAlong = -1;
    for (std::size_t i = 0; i < p.s.actions.size(); ++i) {
        const FrameStatics::Action& a = p.s.actions[i];
        if (a.braced) continue;          // the bracing is in the model itself
        if (a.group == 'E') {
            if (shakenAcross >= 0) continue;
            StructuralModel::Case x{"Ex", "an earthquake across the hall", 'E', {}, {}, 0.0};
            for (const Stood& each : stood) loadFrame(x, p, each, a, p.s.push, each.strip);
            shakenAcross = static_cast<int>(out.cases.size());
            out.cases.push_back(std::move(x));
            if (b.quake > 0.0) {
                StructuralModel::Case z{"Ez", "an earthquake along the hall", 'E', {}, {}, 0.0};
                alongRoof(z, b.quake * 1000.0);
                shakenAlong = static_cast<int>(out.cases.size());
                out.cases.push_back(std::move(z));
            }
            continue;
        }
        for (const bool fromFront : {false, true}) {
            if (fromFront && a.blows != 2) continue;
            StructuralModel::Case one{a.symbol, a.text, a.group, {}, {}, 0.0};
            if (a.group == 'C' || a.group == 'A') {
                loadFrame(one, p, stood[second], a, a.load, 1.0);
            } else {
                for (const Stood& each : stood) loadFrame(one, p, each, a, a.load, each.strip);
            }
            if (!a.load.heat.empty()) one.heat = a.load.heat.front() / kSteelStretch;
            if (a.force > 0.0)
                if (const int node = stood[second].at(0, a.height); node >= 0) one.points.push_back({node, {0.0, 0.0, a.force * 1000.0}, {}});
            if (a.group == 'G')
                for (const Post& post : posts)
                    for (const auto& [bar, own] : post.bars) one.lines.push_back({bar, {0.0, -1.1 * post.own - h.post.cladding * post.wide / 1000.0, 0.0}});
            if (a.group == 'W') {
                for (const std::size_t gable : {std::size_t{0}, std::size_t{1}}) {
                    if (a.blows == 2) {
                        const double cp = (fromFront == (gable == 1) ? D : E) - a.inside;
                        onGable(one, gable, [&](double, double) { return cp * qp; });
                    } else {
                        // Beside the wind the zones A, B and C of a wall.
                        onGable(one, gable, [&](double from, double to) {
                            const double x0 = a.blows > 0 ? from : wide - to, x1 = a.blows > 0 ? to : wide - from;
                            const double A = part(x0, x1, 0.0, eAcross / 5.0), B = part(x0, x1, eAcross / 5.0, eAcross);
                            return (-1.2 * A - 0.8 * B - 0.5 * (1.0 - A - B) - a.inside) * qp;
                        });
                    }
                }
                if (a.blows == 2) {
                    one.symbol += fromFront ? "b" : "a";
                    one.text = (fromFront ? "from the front: " : "from the back: ") + a.text;
                    if (c.bracing.rubbing > 0.0) alongRoof(one, (fromFront ? -1.0 : 1.0) * c.bracing.rubbing * 1000.0);
                }
            }
            caseOf[i].push_back(static_cast<int>(out.cases.size()));
            out.cases.push_back(std::move(one));
        }
    }
    if (b.crane > 0.0 && f.crane.height > 0.0) {
        StructuralModel::Case one{"Cz", "the crane braking along the hall", 'C', {}, {}, 0.0};
        for (std::size_t i = 0; i < p.s.members.size(); ++i)
            if (p.s.members[i].kind == Kind::Column)
                if (const int node = stood[second].at(i, f.crane.height); node >= 0) one.points.push_back({node, {0.0, 0.0, b.crane * 1000.0}, {}});
        out.cases.push_back(std::move(one));
    }

    // --- The combinations ---------------------------------------------------------------------------------------
    std::set<std::string> told;
    for (const FrameStatics::Mix& mix : p.s.mixes) {
        std::vector<StructuralModel::Combination> ones = {{"", {}, mix.service, mix.accident}};
        bool left = false;
        for (const auto& [factor, which] : mix.parts) {
            const FrameStatics::Action& a = p.s.actions[static_cast<std::size_t>(which)];
            if (a.braced) left = true;
            if (a.group == 'E') {
                for (auto& one : ones) {
                    if (a.across != 0.0) one.parts.push_back({factor * a.across, shakenAcross});
                    if (a.along != 0.0 && shakenAlong >= 0) one.parts.push_back({factor * a.along, shakenAlong});
                }
                continue;
            }
            const std::vector<int>& to = caseOf[static_cast<std::size_t>(which)];
            if (to.empty()) continue;
            std::vector<StructuralModel::Combination> next;
            for (const int each : to)
                for (auto one : ones) one.parts.push_back({factor, each}), next.push_back(std::move(one));
            ones = std::move(next);
        }
        if (left) continue;              // the same is there without what the bracing adds
        for (auto& one : ones) {
            nameCombination(one, out.cases);
            if (told.insert((one.service ? "s " : one.accident ? "a " : "u ") + one.name).second) out.combinations.push_back(std::move(one));
        }
    }

    generalNotes(out, p);
    out.notes.push_back("the diagonals work in tension alone: let them be calculated so, or leave one of each cross out");
    out.notes.push_back("the loads of the roof and walls lie on the frames; the purlins and rails are there to hold them");
    if (f.wind > 0.0) out.notes.push_back("every frame has the wind of the most pressed one, behind the gable; wind from the right is only there where the hall is not alike on both sides");
    if ((f.crane.height > 0.0 && f.crane.most > 0.0) || f.vehicle > 0) out.notes.push_back("the crane and the vehicle stand at the second frame from the back: move them to look elsewhere");
    if (h.mezzanine.where > 0) out.notes.push_back("the floor in the hall stands by itself and is not in the model");
    return std::move(build.out);
}

void nameStructure(StructuralModel& model, const Translate& translate) {
    if (!translate) return;
    model.name = translate(model.name.c_str());
    for (auto& each : model.members) each.name = translate(each.name.c_str());
    for (auto& each : model.cases) each.text = jointNote(each.text, translate);
    for (auto& each : model.notes) each = jointNote(each, translate);
}

}  // namespace ctrl3d::core
