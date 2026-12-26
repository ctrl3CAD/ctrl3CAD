#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <regex>
#include <set>
#include <string>

#include "ctrl3d/core/SteelStudy.h"
#include "ctrl3d/core/StructuralModel.h"
#include "ctrl3d/geom/IfcStructural.h"

using namespace ctrl3d;
using namespace ctrl3d::core;
using Catch::Approx;

namespace {

// The model of one frame put back into the plane calculation.
PlaneFrame planeOf(const StructuralModel& m) {
    PlaneFrame out;
    for (const auto& n : m.nodes) out.nodes.push_back({n.at[0], n.at[1], n.held[0], n.held[1], n.held[5]});
    for (const auto& b : m.members) {
        const auto v = sectionOf(m.sections[static_cast<std::size_t>(b.section)]);
        REQUIRE(v);
        out.bars.push_back({b.a, b.b, 210000.0 * v->area, 210000.0 * v->Iy});
    }
    return out;
}
FrameLoad loadOf(const StructuralModel& m, const PlaneFrame& frame, const StructuralModel::Combination& c) {
    FrameLoad out = frame.noLoad();
    for (const auto& [factor, which] : c.parts) {
        const auto& one = m.cases[static_cast<std::size_t>(which)];
        for (const auto& l : one.lines)
            for (std::size_t a = 0; a < 2; ++a) out.bars[static_cast<std::size_t>(l.member)][a] += factor * l.q[a];
        for (const auto& p : one.points) {
            auto& at = out.nodes[static_cast<std::size_t>(p.node)];
            at[0] += factor * p.force[0], at[1] += factor * p.force[1], at[2] += factor * p.moment[2];
        }
    }
    return out;
}
const StructuralModel::Case& caseOf(const StructuralModel& m, const std::string& symbol) {
    const auto at = std::find_if(m.cases.begin(), m.cases.end(), [&](const auto& each) { return each.symbol == symbol; });
    REQUIRE(at != m.cases.end());
    return *at;
}
int countOf(const StructuralModel& m, const std::string& name) {
    return static_cast<int>(std::count_if(m.members.begin(), m.members.end(), [&](const auto& each) { return each.name == name; }));
}
// Nothing hangs in the air, nothing points nowhere.
void sound(const StructuralModel& m) {
    std::set<int> used;
    for (const auto& b : m.members) {
        REQUIRE(b.a >= 0);
        REQUIRE(static_cast<std::size_t>(std::max(b.a, b.b)) < m.nodes.size());
        CHECK(m.lengthOf(b) > 20.0);
        CHECK(sectionOf(m.sections[static_cast<std::size_t>(b.section)]).has_value());
        CHECK(std::hypot(std::hypot(b.up[0], b.up[1]), b.up[2]) == Approx(1.0));
        used.insert(b.a), used.insert(b.b);
    }
    CHECK(used.size() == m.nodes.size());
    for (const auto& c : m.cases) {
        INFO(c.symbol);
        CHECK((!c.lines.empty() || !c.points.empty() || c.heat != 0.0));
        for (const auto& l : c.lines) CHECK(static_cast<std::size_t>(l.member) < m.members.size());
        for (const auto& l : c.points) CHECK(static_cast<std::size_t>(l.node) < m.nodes.size());
    }
    for (const auto& c : m.combinations) {
        CHECK_FALSE(c.parts.empty());
        for (const auto& [factor, which] : c.parts) CHECK((which >= 0 && static_cast<std::size_t>(which) < m.cases.size()));
    }
}

}  // namespace

TEST_CASE("A frame for another program is calculated to the same", "[structural]") {
    std::vector<PortalFrame> all(4);
    all[1].aisles = 2, all[1].side = {};
    all[2].mono = true, all[2].span = 12000.0;
    all[3].fixedBase = true, all[3].crane = {4000.0, 400.0, 120.0, 40.0, 12.0, 4600.0};
    for (const PortalFrame& f : all) {
        INFO(f.aisles << " aisles, " << (f.mono ? "one slope" : "two slopes") << ", crane at " << f.crane.height);
        const auto check = checkPortal(f);
        const auto model = portalStructure(f);
        REQUIRE(check);
        REQUIRE(model);
        CHECK(model->plane);
        sound(*model);
        const PlaneFrame frame = planeOf(*model);
        int compared = 0;
        for (const auto& c : model->combinations) {
            if (!c.service) continue;
            const auto same = std::find_if(check->combinations.begin(), check->combinations.end(), [&](const FrameCombination& each) { return each.service && each.name == c.name; });
            REQUIRE(same != check->combinations.end());
            const auto found = frame.solve(loadOf(*model, frame, c), true);
            REQUIRE(found);
            double up = 0.0, out = 0.0, across = 0.0;
            for (std::size_t n = 0; n < frame.nodes.size(); ++n) {
                up += found->reactions[n][1] / 1000.0, across += found->reactions[n][0] / 1000.0;
                if (std::fabs(frame.nodes[n].y - f.eaves) < 1.0 && std::fabs(frame.nodes[n].x) < 1.0) out = std::max(out, std::fabs(found->moves[n][0]));
                if (std::fabs(frame.nodes[n].y - f.rightEaves()) < 1.0 && std::fabs(frame.nodes[n].x - f.width()) < 1.0) out = std::max(out, std::fabs(found->moves[n][0]));
            }
            double sum = same->baseLeft[1] + same->baseRight[1], level = same->baseLeft[0] - same->baseRight[0];
            for (const auto& inner : same->baseInner) sum += inner[1], level += inner[0];
            INFO(c.name);
            CHECK(up == Approx(sum).margin(0.02));
            CHECK(across == Approx(level).margin(0.02));
            CHECK(out == Approx(same->sway).epsilon(0.02).margin(0.1));
            ++compared;
        }
        CHECK(compared > 5);
    }
    // Colder and warmer.
    PortalFrame hot;
    hot.heat = 30.0;
    const auto model = portalStructure(hot);
    REQUIRE(model);
    CHECK(caseOf(*model, "T1").heat == Approx(30.0));
    CHECK(caseOf(*model, "T2").heat == Approx(-30.0));
    CHECK(std::any_of(model->combinations.begin(), model->combinations.end(), [](const auto& c) { return c.name.find("T1") != std::string::npos; }));
    // A frame that makes no sense says so.
    PortalFrame flat;
    flat.span = 100.0;
    std::string error;
    CHECK_FALSE(portalStructure(flat, &error));
    CHECK_FALSE(error.empty());
}

TEST_CASE("A hall for another program: its bars and its loads", "[structural]") {
    SteelHall h;
    h.purlin.size = "180", h.rail.size = "180", h.rail.rail = true, h.post.size = "270";
    const auto model = hallStructure(h);
    REQUIRE(model);
    const StructuralModel& m = *model;
    sound(m);
    const PortalFrame& f = h.frame;
    const double length = f.hallLength() / 1000.0, wide = f.span / 1000.0;
    // The snow over the whole of its plan, the gables' frames with half a strip.
    CHECK(-m.total(caseOf(m, "S1"))[1] / 1000.0 == Approx(0.8 * f.snow * length * wide).epsilon(0.001));
    CHECK(-m.total(caseOf(m, "Q"))[1] / 1000.0 == Approx(f.imposed * length * wide).epsilon(0.001));
    const Vec3d push = m.total(caseOf(m, "W1"));
    CHECK(push[0] > 0.0);
    CHECK(std::fabs(push[2]) < 1.0);
    // Along the hall: the pressures on both gables, there and back.
    const double height = f.top(), qp = windPressure(f.wind, f.terrain, height).qp, area = wide * (f.eaves + height) / 2.0 / 1000.0;
    const auto from = std::find_if(m.cases.begin(), m.cases.end(), [](const auto& c) { return c.text.rfind("from the back", 0) == 0; });
    REQUIRE(from != m.cases.end());
    const Vec3d there = m.total(*from), back = m.total(*std::next(from));
    CHECK(there[2] > 0.9 * qp * area * 1000.0);
    CHECK(there[2] < 1.2 * qp * area * 1000.0);
    CHECK(back[2] == Approx(-there[2]));
    // Every kind of bar, and as many of them as there are.
    const int bays = f.bays, braced = h.bracing.braced, panels = h.bracing.panels;
    CHECK(countOf(m, "Roof diagonal") == 2 * braced * panels);
    CHECK(countOf(m, "Wall diagonal") == 2 * braced * 2);
    CHECK(countOf(m, "Bracing post") == braced * (panels + 1));
    CHECK(countOf(m, "Gable post") == 2 * h.gablePosts);
    CHECK(countOf(m, "Purlin") % bays == 0);
    CHECK(countOf(m, "Rail") > 0);
    for (const auto& b : m.members) {
        if (b.name == "Roof diagonal") CHECK(b.works == StructuralModel::Works::Pulled);
        if (b.name == "Purlin") CHECK((b.freeA[4] && b.freeB[4] && !b.freeA[0]));
        if (b.name == "Gable post") CHECK((b.freeB[0] && !b.freeB[1]));
    }
    CHECK(std::count_if(m.nodes.begin(), m.nodes.end(), [](const auto& n) { return n.held[1]; }) == 2 * (bays + 1) + 2 * h.gablePosts);
    // What the bracing gives the frames is not a load here: it is in the model.
    for (const auto& c : m.cases) CHECK(c.text.find("the bracing") == std::string::npos);

    SECTION("with crosses over one another, aisles, an earthquake") {
        h.frame.aisles = 2, h.frame.span = 15000.0, h.bracing.tiers = 2;
        h.frame.quake.ground = 1.0;
        const auto two = hallStructure(h);
        REQUIRE(two);
        sound(*two);
        const int rows = 3;
        CHECK(countOf(*two, "Wall diagonal") == 2 * 2 * braced * rows);
        // A strut in every row between the crosses, beside the ones of the roof; the valley's is one.
        CHECK(countOf(*two, "Bracing post") == braced * (2 * panels + 1) + braced * rows);
        CHECK(two->total(caseOf(*two, "Ex"))[0] > 0.0);
        CHECK(two->total(caseOf(*two, "Ez"))[2] > 0.0);
        bool turned = false;
        for (const auto& c : two->combinations) turned = turned || c.name.find("0.3 Ez") != std::string::npos;
        CHECK(turned);
    }
    SECTION("without posts in the gables") {
        h.gablePosts = 0, h.openings.gateWidth = 0.0, h.frame.span = 10000.0;
        const auto bare = hallStructure(h);
        REQUIRE(bare);
        sound(*bare);
        CHECK(countOf(*bare, "Gable post") == 0);
        CHECK(bare->total(*std::find_if(bare->cases.begin(), bare->cases.end(), [](const auto& c) { return c.text.rfind("from the back", 0) == 0; }))[2] > 0.0);
    }
    SECTION("in another language") {
        StructuralModel said = m;
        nameStructure(said, [](const char* text) { return "#" + std::string(text); });
        CHECK(said.name == "#Steel hall");
        for (const auto& each : said.members) CHECK(each.name[0] == '#');
        for (const auto& each : said.cases) CHECK(each.text[0] == '#');
        for (const auto& each : said.notes) CHECK(each[0] == '#');
    }
}

TEST_CASE("The strut between a wall's crosses is in the solid model too", "[structural][models]") {
    SteelHall h;
    h.purlin.size = "180", h.rail.size = "180", h.rail.rail = true, h.post.size = "270";
    h.frame.eaves = 8000.0, h.frame.bays = 2, h.bracing.braced = 1, h.fasteners = false, h.foundations = false, h.openings.gateWidth = 0.0, h.openings.doorWidth = 0.0;
    const auto struts = [&] {
        std::string error;
        const auto model = hallModel(h, &error);
        INFO(error);
        REQUIRE(model);
        std::size_t out = 0;
        for (const JointPart& each : model->parts)
            if (each.name.find(" strut ") != std::string::npos) out += each.places.size();
        return out;
    };
    const std::size_t one = struts();
    h.bracing.tiers = 2;
    CHECK(one == 2);
    CHECK(struts() == 4);
}

TEST_CASE("The structural model as an IFC file", "[structural][ifc]") {
    namespace fs = std::filesystem;
    SteelHall h;
    h.purlin.kind = ToolboxKind::ZPurlin, h.purlin.size = toolboxSizes(ToolboxKind::ZPurlin).back();
    h.rail.size = "180", h.rail.rail = true, h.post.size = "270";
    const auto model = hallStructure(h);
    REQUIRE(model);
    const fs::path file = fs::temp_directory_path() / "ctrl3d_statics.ifc";
    std::string error;
    REQUIRE(geom::exportStructuralIfc(*model, file.string(), error, "2026-01-01T00:00:00"));
    std::ifstream in(file, std::ios::binary);
    const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
    in.close();  // Windows removes no open file
    const auto count = [&](const std::string& what) {
        std::size_t out = 0;
        for (std::size_t at = 0; (at = text.find("=" + what + "(", at)) != std::string::npos; ++at) ++out;
        return out;
    };
    std::size_t lines = 0, points = 0;
    for (const auto& c : model->cases) lines += c.lines.size(), points += c.points.size();
    CHECK(count("IFCSTRUCTURALANALYSISMODEL") == 1);
    CHECK(count("IFCSTRUCTURALCURVEMEMBER") == model->members.size());
    CHECK(count("IFCSTRUCTURALPOINTCONNECTION") == model->nodes.size());
    CHECK(count("IFCRELCONNECTSSTRUCTURALMEMBER") == 2 * model->members.size());
    CHECK(count("IFCSTRUCTURALLINEARACTION") == lines);
    CHECK(count("IFCSTRUCTURALPOINTACTION") == points);
    CHECK(count("IFCSTRUCTURALLOADCASE") == model->cases.size());
    CHECK(count("IFCSTRUCTURALLOADGROUP") == model->combinations.size());
    CHECK(text.find(".LOADING_3D.") != std::string::npos);
    CHECK(text.find("TENSION_MEMBER") != std::string::npos);
    // Every line that is asked for is there, and every global number once.
    std::set<std::string> known, ids;
    const std::regex line("\n(#\\d+)="), reference("#\\d+"), id("\\('([0-9A-Za-z_$]{22})',\\$");
    for (std::sregex_iterator at(text.begin(), text.end(), line), end; at != end; ++at) known.insert((*at)[1]);
    std::size_t lost = 0, twice = 0;
    for (std::sregex_iterator at(text.begin(), text.end(), reference), end; at != end; ++at) lost += known.count(at->str()) == 0 ? 1 : 0;
    for (std::sregex_iterator at(text.begin(), text.end(), id), end; at != end; ++at) twice += at->str(1).rfind("Pset_", 0) == 0 || ids.insert((*at)[1]).second ? 0 : 1;
    CHECK(lost == 0);
    CHECK(twice == 0);
    fs::remove(file);
    // A place that cannot be written to, a structure without bars.
    CHECK_FALSE(geom::exportStructuralIfc(*model, "/no/such/folder/a.ifc", error));
    CHECK_FALSE(geom::exportStructuralIfc({}, file.string(), error));
    // Which studies have one.
    int with = 0;
    for (const auto& study : steelStudies()) {
        const auto one = study->structure(&error);
        CHECK(one.has_value() == study->hasStructure());
        with += one ? 1 : 0;
    }
    CHECK(with == 2);
}
