#include "ctrl3d/geom/IfcStructural.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <map>

#include "IfcWriter.h"
#include "ctrl3d/core/SteelCold.h"
#include "ctrl3d/core/TubeJoint.h"

namespace ctrl3d::geom {

namespace {

using namespace ifc;
using core::StructuralModel;

// Ours has Y up, theirs Z.
Vec upright(const Vec& v) { return {v[0], -v[2], v[1]}; }

// A small or a large number, all of its digits.
std::string exact(double value) {
    if (!std::isfinite(value)) value = 0.0;
    char text[40];
    std::snprintf(text, sizeof text, "%.8E", value);
    return text;
}

Id outline(Writer& w, const std::string& name, const std::vector<std::array<double, 2>>& mm) {
    std::vector<Id> points;
    for (const auto& p : mm) points.push_back(w.once("IFCCARTESIANPOINT((" + number(p[0] / 1000.0) + "," + number(p[1] / 1000.0) + "))"));
    points.push_back(points.front());
    return w.add("IFCARBITRARYCLOSEDPROFILEDEF(.AREA.," + ifcText(name) + "," + ref(w.add("IFCPOLYLINE(" + refs(points) + ")")) + ")");
}

Id profileOf(Writer& w, const StructuralModel::Section& s) {
    using K = core::ToolboxKind;
    const std::string named = "(.AREA.," + ifcText(s.name) + ",$";
    const auto join = [](std::initializer_list<double> all) {
        std::string out;
        for (const double each : all) out += "," + number(each / 1000.0);
        return out;
    };
    const auto d = core::rolledDimensions(s.kind, s.size);
    if (const auto t = core::tubeSize(s.kind, s.size)) {
        if (t->round) return w.add("IFCCIRCLEHOLLOWPROFILEDEF" + named + join({t->h / 2.0, t->t}) + ")");
        return w.add("IFCRECTANGLEHOLLOWPROFILEDEF" + named + join({t->b, t->h, t->t}) + ",$,$)");
    }
    if (const auto c = core::coldDimensions(s.kind, s.size)) {
        if (s.kind == K::CPurlin) return w.add("IFCCSHAPEPROFILEDEF" + named + join({c->h, c->b, c->t, c->c, c->r}) + ")");
        const double t = c->t, y = c->h / 2.0, x = c->b - t / 2.0;
        std::vector<std::array<double, 2>> half = {{-t / 2.0, y}, {x, y}, {x, y - c->c}, {x - t, y - c->c}, {x - t, y - t}, {t / 2.0, y - t}}, all = half;
        for (const auto& p : half) all.push_back({-p[0], -p[1]});
        return outline(w, s.name, all);
    }
    if (d) {
        switch (s.kind) {
            case K::IBeam: case K::WideBeamA: case K::WideBeamB: case K::IBeamN: case K::WideBeamM: {
                if (s.haunch <= d->tf) return w.add("IFCISHAPEPROFILEDEF" + named + join({d->b, d->h, d->tw, d->tf, d->r}) + ",$,$)");
                // The flange and web of the haunch under the beam, about the middle of all of it.
                const auto v = core::sectionOf(s);
                const double top = v ? v->high : d->h / 2.0, b = d->b / 2.0, web = d->tw / 2.0, tf = d->tf, h = d->h, low = top - h - s.haunch;
                std::vector<std::array<double, 2>> half = {{b, top}, {b, top - tf}, {web, top - tf}, {web, top - h + tf}, {b, top - h + tf}, {b, top - h}, {web, top - h}, {web, low + tf}, {b, low + tf}, {b, low}}, all = half;
                for (std::size_t i = half.size(); i-- > 0;) all.push_back({-half[i][0], half[i][1]});
                return outline(w, s.name, all);
            }
            case K::Channel: case K::ChannelN: return w.add("IFCUSHAPEPROFILEDEF" + named + join({d->h, d->b, d->tw, d->tf, d->r}) + ",$,$)");
            case K::EqualAngle: case K::UnequalAngle: return w.add("IFCLSHAPEPROFILEDEF" + named + join({d->h, d->b, d->tw, d->r}) + ",$,$)");
            default: break;
        }
    }
    return w.add("IFCPROFILEDEF(.AREA.," + ifcText(s.name) + ")");
}

struct Source {
    const char *type, *source;
};
Source sourceOf(char group) {
    switch (group) {
        case 'G': return {"PERMANENT_G", "DEAD_LOAD_G"};
        case 'g': return {"PERMANENT_G", "COMPLETION_G1"};
        case 'Q': return {"VARIABLE_Q", "LIVE_LOAD_Q"};
        case 'S': return {"VARIABLE_Q", "SNOW_S"};
        case 'W': return {"VARIABLE_Q", "WIND_W"};
        case 'C': return {"VARIABLE_Q", "TRANSPORT"};
        case 'T': return {"VARIABLE_Q", "TEMPERATURE_T"};
        case 'E': return {"EXTRAORDINARY_A", "EARTHQUAKE_E"};
        case 'A': return {"EXTRAORDINARY_A", "IMPACT"};
        default: return {"NOTDEFINED", "NOTDEFINED"};
    }
}

std::string stem(const std::string& path) {
    const std::size_t slash = path.find_last_of("/\\"), from = slash == std::string::npos ? 0 : slash + 1, dot = path.find_last_of('.');
    return path.substr(from, dot == std::string::npos || dot < from ? std::string::npos : dot - from);
}

}  // namespace

bool exportStructuralIfc(const StructuralModel& model, const std::string& path, std::string& error, const std::string& created) {
    if (model.members.empty()) return error = "there is no bar in the structure", false;
    std::ofstream out(std::filesystem::path(std::u8string(path.begin(), path.end())), std::ios::binary);
    if (!out) return error = "the file could not be written: " + path, false;
    out << "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('ViewDefinition [StructuralAnalysisView]'),'2;1');\nFILE_NAME(" << ifcText(stem(path) + ".ifc") << "," << ifcText(stamp(created))
        << ",(''),(''),'ctrl3CAD','ctrl3CAD','');\nFILE_SCHEMA(('IFC4'));\nENDSEC;\nDATA;\n";
    Writer w(out);
    const auto guid = [&](const std::string& of) { return "'" + globalId(model.name + "\nstatics " + of) + "'"; };
    // --- The project and its units --------------------------------------------------------------------------
    const Id world = w.axes({});
    const Id context = w.add("IFCGEOMETRICREPRESENTATIONCONTEXT($,'Model',3,1.E-5," + ref(world) + ",$)");
    const Id reference = w.add("IFCGEOMETRICREPRESENTATIONSUBCONTEXT('Reference','Model',*,*,*,*," + ref(context) + ",$,.GRAPH_VIEW.,$)");
    const Id metre = w.add("IFCSIUNIT(*,.LENGTHUNIT.,$,.METRE.)"), newton = w.add("IFCSIUNIT(*,.FORCEUNIT.,$,.NEWTON.)"), kelvin = w.add("IFCSIUNIT(*,.THERMODYNAMICTEMPERATUREUNIT.,$,.KELVIN.)"), kilogram = w.add("IFCSIUNIT(*,.MASSUNIT.,.KILO.,.GRAM.)");
    std::vector<Id> units = {metre, w.add("IFCSIUNIT(*,.AREAUNIT.,$,.SQUARE_METRE.)"), w.add("IFCSIUNIT(*,.VOLUMEUNIT.,$,.CUBIC_METRE.)"), kilogram, w.add("IFCSIUNIT(*,.PLANEANGLEUNIT.,$,.RADIAN.)"),
                             newton, w.add("IFCSIUNIT(*,.PRESSUREUNIT.,$,.PASCAL.)"), kelvin, w.add("IFCSIUNIT(*,.TIMEUNIT.,$,.SECOND.)")};
    const auto derived = [&](const char* kind, std::initializer_list<std::pair<Id, int>> of) {
        std::vector<Id> elements;
        for (const auto& [unit, power] : of) elements.push_back(w.once("IFCDERIVEDUNITELEMENT(" + ref(unit) + "," + std::to_string(power) + ")"));
        units.push_back(w.add("IFCDERIVEDUNIT(" + refs(elements) + ",." + kind + ".,$)"));
    };
    derived("LINEARFORCEUNIT", {{newton, 1}, {metre, -1}});
    derived("TORQUEUNIT", {{newton, 1}, {metre, 1}});
    derived("MODULUSOFELASTICITYUNIT", {{newton, 1}, {metre, -2}});
    derived("SHEARMODULUSUNIT", {{newton, 1}, {metre, -2}});
    derived("MASSDENSITYUNIT", {{kilogram, 1}, {metre, -3}});
    derived("MASSPERLENGTHUNIT", {{kilogram, 1}, {metre, -1}});
    derived("MOMENTOFINERTIAUNIT", {{metre, 4}});
    derived("THERMALEXPANSIONCOEFFICIENTUNIT", {{kelvin, -1}});
    const Id project = w.add("IFCPROJECT(" + guid("project") + ",$," + ifcText(model.name) + ",$,$,$,$," + refs({context}) + "," + ref(w.add("IFCUNITASSIGNMENT(" + refs(units) + ")")) + ")");
    const Id place = w.add("IFCLOCALPLACEMENT($," + ref(world) + ")");
    const Id site = w.add("IFCSITE(" + guid("site") + ",$,'Site',$,$," + ref(place) + ",$,$,.ELEMENT.,$,$,$,$,$)");
    const Id house = w.add("IFCBUILDING(" + guid("building") + ",$," + ifcText(model.name) + ",$,$," + ref(place) + ",$,$,.ELEMENT.,$,$,$)");
    w.add("IFCRELAGGREGATES(" + guid("in the project") + ",$,$,$," + ref(project) + "," + refs({site}) + ")");
    w.add("IFCRELAGGREGATES(" + guid("on the site") + ",$,$,$," + ref(site) + "," + refs({house}) + ")");

    // --- The nodes -------------------------------------------------------------------------------------------
    const auto yes = [](bool rigid) { return std::string("IFCBOOLEAN(") + (rigid ? ".T." : ".F.") + ")"; };
    // Of a support or of a bar's end: what is rigid there. In the order X, Y, Z of whoever reads it.
    const auto condition = [&](const char* name, const std::array<bool, 6>& rigid) {
        std::string line = std::string("IFCBOUNDARYNODECONDITION('") + name + "'";
        for (const bool each : rigid) line += "," + yes(each);
        return w.once(line + ")");
    };
    const auto shown = [&](const char* type, Id item) {
        return w.add("IFCPRODUCTDEFINITIONSHAPE($,$," + refs({w.add("IFCTOPOLOGYREPRESENTATION(" + ref(reference) + ",'Reference','" + type + "'," + refs({item}) + ")")}) + ")");
    };
    std::vector<Id> all, vertices, joints;
    for (std::size_t i = 0; i < model.nodes.size(); ++i) {
        const auto& n = model.nodes[i];
        const Vec at = upright(n.at);
        vertices.push_back(w.add("IFCVERTEXPOINT(" + ref(w.point({at[0] / 1000.0, at[1] / 1000.0, at[2] / 1000.0})) + ")"));
        Id held = 0;
        // Ours along and about X, Y, Z are theirs X, -Z, Y.
        if (std::find(n.held.begin(), n.held.end(), true) != n.held.end()) held = condition("Support", {n.held[0], n.held[2], n.held[1], n.held[3], n.held[5], n.held[4]});
        const std::string name = "N" + std::to_string(i + 1);
        joints.push_back(w.add("IFCSTRUCTURALPOINTCONNECTION(" + guid(name) + ",$,'" + name + "',$,$," + ref(place) + "," + ref(shown("Vertex", vertices.back())) + "," + ref(held) + ",$)"));
        all.push_back(joints.back());
    }

    // --- The bars, with their profile and steel ---------------------------------------------------------------
    std::map<std::string, Id> steels;
    const auto single = [&](const char* name, const char* measure, double value) { return w.once(std::string("IFCPROPERTYSINGLEVALUE('") + name + "',$," + measure + "(" + exact(value) + "),$)"); };
    const auto steelOf = [&](const std::string& grade) {
        Id& steel = steels[grade];
        if (steel != 0) return steel;
        steel = w.add("IFCMATERIAL(" + ifcText(grade) + ",$,'steel')");
        w.add("IFCMATERIALPROPERTIES('Pset_MaterialCommon',$," + refs({single("MassDensity", "IFCMASSDENSITYMEASURE", 7850.0)}) + "," + ref(steel) + ")");
        w.add("IFCMATERIALPROPERTIES('Pset_MaterialMechanical',$," + refs({single("YoungModulus", "IFCMODULUSOFELASTICITYMEASURE", 210e9), single("ShearModulus", "IFCMODULUSOFELASTICITYMEASURE", 210e9 / 2.6), single("PoissonRatio", "IFCPOSITIVERATIOMEASURE", 0.3), single("ThermalExpansionCoefficient", "IFCTHERMALEXPANSIONCOEFFICIENTMEASURE", core::kSteelStretch)}) + "," + ref(steel) + ")");
        const core::SteelGrade* known = core::findSteelGrade(grade);
        const double fy = known != nullptr ? known->fy40 : grade == core::kColdGrade ? core::kColdYield : 0.0, fu = known != nullptr ? known->fu : core::kColdUltimate;
        if (fy > 0.0) w.add("IFCMATERIALPROPERTIES('Pset_MaterialSteel',$," + refs({single("YieldStress", "IFCPRESSUREMEASURE", fy * 1e6), single("UltimateStress", "IFCPRESSUREMEASURE", fu * 1e6)}) + "," + ref(steel) + ")");
        return steel;
    };
    std::vector<Id> profiles(model.sections.size(), 0);
    std::map<std::pair<int, std::string>, std::pair<Id, std::vector<Id>>> made;
    std::vector<Id> bars;
    for (std::size_t i = 0; i < model.members.size(); ++i) {
        const auto& m = model.members[i];
        const std::size_t a = static_cast<std::size_t>(m.a), b = static_cast<std::size_t>(m.b), which = static_cast<std::size_t>(m.section);
        if (profiles[which] == 0) {
            const auto& section = model.sections[which];
            profiles[which] = profileOf(w, section);
            if (const auto v = core::sectionOf(section))
                w.add("IFCPROFILEPROPERTIES('Pset_ProfileMechanical',$," +
                      refs({single("MassPerLength", "IFCMASSPERLENGTHMEASURE", v->area * 7850e-6), single("CrossSectionArea", "IFCAREAMEASURE", v->area * 1e-6), single("MomentOfInertiaY", "IFCMOMENTOFINERTIAMEASURE", v->Iy * 1e-12), single("MomentOfInertiaZ", "IFCMOMENTOFINERTIAMEASURE", v->Iz * 1e-12), single("TorsionalConstantX", "IFCMOMENTOFINERTIAMEASURE", v->It * 1e-12)}) +
                      "," + ref(profiles[which]) + ")");
        }
        auto& [set, of] = made[{m.section, m.grade}];
        if (set == 0) {
            const std::string name = ifcText(model.sections[which].name);
            set = w.add("IFCMATERIALPROFILESET(" + name + ",$," + refs({w.add("IFCMATERIALPROFILE(" + name + ",$," + ref(steelOf(m.grade)) + "," + ref(profiles[which]) + ",$,$)")}) + ",$)");
        }
        const std::string number1 = std::to_string(i + 1);
        const char* const works = m.works == StructuralModel::Works::Pulled ? "TENSION_MEMBER" : m.works == StructuralModel::Works::Axial ? "PIN_JOINED_MEMBER" : "RIGID_JOINED_MEMBER";
        const Id edge = w.add("IFCEDGE(" + ref(vertices[a]) + "," + ref(vertices[b]) + ")");
        const Id bar = w.add("IFCSTRUCTURALCURVEMEMBER(" + guid("bar " + number1) + ",$," + ifcText(m.name + " " + number1) + ",$," + ifcText(m.name) + "," + ref(place) + "," + ref(shown("Edge", edge)) + ",." + works + ".," + ref(w.direction(upright(m.up))) + ")");
        bars.push_back(bar), all.push_back(bar), of.push_back(bar);
        const bool axial = m.works != StructuralModel::Works::Bent;
        for (const bool end : {false, true}) {
            std::array<bool, 6> rigid{};
            const auto& free = end ? m.freeB : m.freeA;
            for (std::size_t k = 0; k < 6; ++k) rigid[k] = !free[k] && !(axial && k > 3);
            const bool whole = std::find(rigid.begin(), rigid.end(), false) == rigid.end();
            w.add("IFCRELCONNECTSSTRUCTURALMEMBER(" + guid("end " + number1 + (end ? "b" : "a")) + ",$,$,$," + ref(bar) + "," + ref(joints[end ? b : a]) + "," + (whole ? "$" : ref(condition("Hinge", rigid))) + ",$,$,$)");
        }
    }
    for (const auto& [key, value] : made) w.add("IFCRELASSOCIATESMATERIAL(" + guid("steel " + std::to_string(key.first) + key.second) + ",$,$,$," + refs(value.second) + "," + ref(value.first) + ")");

    // --- The load cases ---------------------------------------------------------------------------------------
    std::vector<Id> cases, by;
    for (std::size_t i = 0; i < model.cases.size(); ++i) {
        const auto& c = model.cases[i];
        const std::string own = "case " + std::to_string(i);
        std::vector<Id> loads;
        const auto put = [&](Id on, const std::string& entity, Id load, const std::string& more) {
            const std::string key = own + " load " + std::to_string(loads.size());
            const Id action = w.add(entity + "(" + guid(key) + ",$,$,$,$," + ref(place) + ",$," + ref(load) + ",.GLOBAL_COORDS.,.F." + more + ")");
            w.add("IFCRELCONNECTSSTRUCTURALACTIVITY(" + guid(key + " on") + ",$,$,$," + ref(on) + "," + ref(action) + ")");
            loads.push_back(action);
        };
        for (const auto& l : c.lines) {
            const Vec q = upright(l.q);
            put(bars[static_cast<std::size_t>(l.member)], "IFCSTRUCTURALLINEARACTION", w.once("IFCSTRUCTURALLOADLINEARFORCE($," + number(q[0] * 1000.0) + "," + number(q[1] * 1000.0) + "," + number(q[2] * 1000.0) + ",0.,0.,0.)"), ",.TRUE_LENGTH.,.CONST.");
        }
        for (const auto& l : c.points) {
            const Vec f = upright(l.force), m = upright(l.moment);
            put(joints[static_cast<std::size_t>(l.node)], "IFCSTRUCTURALPOINTACTION", w.once("IFCSTRUCTURALLOADSINGLEFORCE($," + number(f[0]) + "," + number(f[1]) + "," + number(f[2]) + "," + number(m[0] / 1000.0) + "," + number(m[1] / 1000.0) + "," + number(m[2] / 1000.0) + ")"), "");
        }
        if (c.heat != 0.0)
            for (const Id bar : bars) put(bar, "IFCSTRUCTURALLINEARACTION", w.once("IFCSTRUCTURALLOADTEMPERATURE($," + number(c.heat) + ",0.,0.)"), ",$,.CONST.");
        const Source from = sourceOf(c.group);
        cases.push_back(w.add("IFCSTRUCTURALLOADCASE(" + guid(own) + ",$," + ifcText(c.symbol) + "," + ifcText(c.text) + ",$,.LOAD_CASE.,." + from.type + ".,." + from.source + ".,1.,$,$)"));
        if (!loads.empty()) w.add("IFCRELASSIGNSTOGROUP(" + guid(own + " of") + ",$,$,$," + refs(loads) + ",$," + ref(cases.back()) + ")");
        by.push_back(cases.back());
    }
    for (std::size_t i = 0; i < model.combinations.size(); ++i) {
        const auto& c = model.combinations[i];
        const std::string own = "combination " + std::to_string(i), number1 = "CO" + std::to_string(i + 1);
        const char* const purpose = c.service ? "SLS characteristic" : c.accident ? "ULS accidental" : "ULS";
        const Id mix = w.add("IFCSTRUCTURALLOADGROUP(" + guid(own) + ",$,'" + number1 + "'," + ifcText(c.name) + ",$,.LOAD_COMBINATION.,.NOTDEFINED.,.NOTDEFINED.,1.,'" + purpose + "')");
        std::map<double, std::vector<Id>> factors;
        for (const auto& [factor, which] : c.parts) factors[factor].push_back(cases[static_cast<std::size_t>(which)]);
        for (const auto& [factor, which] : factors) w.add("IFCRELASSIGNSTOGROUPBYFACTOR(" + guid(own + " by " + number(factor)) + ",$,$,$," + refs(which) + ",$," + ref(mix) + "," + number(factor) + ")");
        by.push_back(mix);
    }
    std::string about;
    for (const std::string& note : model.notes) about += (about.empty() ? "" : "; ") + note;
    const Id flat = model.plane ? w.axes(Transform{{1, 0, 0, 0, 0, 0, -1, 0, 0, 1, 0, 0}}) : 0;     // across and up
    const Id whole = w.add("IFCSTRUCTURALANALYSISMODEL(" + guid("model") + ",$," + ifcText(model.name) + "," + ifcText(about) + ",$,." + (model.plane ? "IN_PLANE_LOADING_2D" : "LOADING_3D") + ".," + ref(flat) + "," + refs(by) + ",$," + ref(place) + ")");
    w.add("IFCRELASSIGNSTOGROUP(" + guid("in the model") + ",$,$,$," + refs(all) + ",$," + ref(whole) + ")");
    w.add("IFCRELSERVICESBUILDINGS(" + guid("of the building") + ",$,$,$," + ref(whole) + "," + refs({house}) + ")");
    out << "ENDSEC;\nEND-ISO-10303-21;\n";
    out.close();
    if (!out) return error = "the file could not be written: " + path, false;
    return true;
}

}  // namespace ctrl3d::geom
