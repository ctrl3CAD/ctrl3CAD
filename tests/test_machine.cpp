#include <algorithm>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <filesystem>
#include <memory>
#include <set>

#include "clash_volume.h"
#include "ctrl3d/core/JointReport.h"
#include "ctrl3d/core/SteelStudy.h"
#include "ctrl3d/core/Toolbox.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/geom/Collision.h"
#include "ctrl3d/geom/JointDrawing.h"
#include "ctrl3d/geom/Model.h"
#include "ctrl3d/geom/PartStress.h"
#include "ctrl3d/io/DocumentFile.h"
#include "ctrl3d/io/JointFiles.h"

using namespace ctrl3d::core;
using Catch::Approx;

namespace {

std::unique_ptr<SteelStudy> study(const std::string& id, const std::vector<std::pair<std::string, std::string>>& values = {}) {
    for (auto& each : machineStudies()) {
        if (id != each->id()) continue;
        for (const auto& [name, value] : values) {
            bool found = false;
            for (const SteelField& f : each->fields()) {
                if (f.id != name) continue;
                found = true;
                INFO(id << " " << name << " " << value);
                REQUIRE(setField(f, value));
            }
            INFO(id << " " << name);
            REQUIRE(found);
        }
        return std::move(each);
    }
    FAIL("no study " << id);
    return nullptr;
}
double use(const JointReport& r, const std::string& check) {
    for (const ReportCheck& each : r.checks) {
        if (each.text.find(check) != std::string::npos) return each.use;
    }
    FAIL("no check " << check);
    return 0.0;
}
std::string worked(const JointReport& r, const std::string& line) {
    for (const ReportSection& s : r.sections) {
        for (const ReportLine& l : s.lines) {
            if (l.text.find(line) != std::string::npos) return l.value;
        }
    }
    FAIL("no line " << line);
    return {};
}
double number(std::string text) {
    std::replace(text.begin(), text.end(), ',', '.');
    return std::atof(text.c_str());
}

void checkModel(const JointModel& model) {
    namespace fs = std::filesystem;
    INFO(model.name);
    const Translate marked = [](const char* text) { return "#" + std::string(text); };
    for (const std::string& note : model.notes) CHECK(jointNote(note, marked)[0] == '#');
    std::set<std::string> names;
    for (const JointPart& part : model.parts) CHECK(names.insert(part.name).second);
    JointModel told = model;
    nameJoint(told, marked);
    CHECK(told.name[0] == '#');
    for (std::size_t i = 0; i < told.parts.size(); ++i) {
        // What is bought goes by its standard; the rest by a name in every language.
        INFO(model.parts[i].name);
        const bool standard = model.parts[i].name.find("ISO ") == 0 || model.parts[i].name.find("EN ") == 0 || model.parts[i].name.find("UCFL ") == 0 || model.parts[i].name.find("DIN ") == 0;
        if (!standard) CHECK(told.parts[i].name.find('#') != std::string::npos);
    }
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) return;
    const fs::path folder = fs::temp_directory_path() / "ctrl3d_machine_models";
    fs::remove_all(folder);
    std::string error;
    const std::string path = ctrl3d::io::writeJointModel(model, folder.string(), error);
    INFO(error);
    REQUIRE_FALSE(path.empty());
    Document assembly;
    REQUIRE(ctrl3d::io::load(path, assembly, error));
    const auto load = [](const std::string& file, Document& part, std::string& why) { return ctrl3d::io::load(file, part, why); };
    ctrl3d::geom::AssemblyBuilder builder(*kernel, load);
    const auto built = builder.build(assembly);
    CHECK(built.errors.empty());
    ctrl3d::geom::CollisionChecker checker;
    for (const auto& pair : checker.check(built.mesh, built.parts, assembly.components(), assembly.components(), {}, {})) {
        INFO(ctrl3d::tests::sharedBy(*kernel, assembly, pair));
        CHECK(false);
    }
    ctrl3d::geom::DrawingBuilder drawer(*kernel, load);
    const Document sheets = ctrl3d::geom::jointDrawing(drawer, model, path);
    for (std::size_t i = 0; i < sheets.drawing().sheets.size(); ++i) CHECK(drawer.draw(sheets.drawing(), i).warnings.empty());
    if (!model.slides.empty()) {
        // It moves: half way through its motion the rod is out, at the end back in.
        REQUIRE(assembly.joints().size() == model.slides.size());
        const auto out = jointsAt(assembly.joints(), assembly.poses(), model.slides[0].seconds + 0.3);
        CHECK(out[0].value == Approx(model.slides[0].travel));
        CHECK(jointsAt(assembly.joints(), assembly.poses(), motionSeconds(assembly.poses()))[0].value == Approx(0.0).margin(1e-9));
        auto components = assembly.components();
        applyJoints(components, out);
        CHECK(components[1].placement.m[3] == Approx(model.slides[0].travel));
    }
    fs::remove_all(folder);
}

}  // namespace

TEST_CASE("Every study of machine elements: its fields, its report, its texts", "[machine]") {
    const Translate marked = [](const char* text) { return "#" + std::string(text); };
    std::set<std::string> ids;
    for (const auto& one : machineStudies()) {
        INFO(one->id());
        CHECK(ids.insert(one->id()).second);
        std::set<std::string> fields;
        for (const SteelField& f : one->fields()) {
            INFO(f.id);
            CHECK(fields.insert(f.id).second);
            const std::string text = fieldText(f);
            CHECK(setField(f, text));
            CHECK(fieldText(f) == text);
            CHECK_FALSE(setField(f, "nonsense"));
            CHECK(fieldText(f) == text);
        }
        const auto plain = one->report(), told = one->report(marked);
        REQUIRE(plain);
        REQUIRE(told);
        CHECK_FALSE(plain->checks.empty());
        CHECK(plain->worst <= 1.0 + 1e-9);  // what it opens with holds
        double worst = 0.0;
        for (const ReportCheck& each : plain->checks) worst = std::max(worst, each.use);
        CHECK(plain->worst >= worst - 0.02);
        for (const std::string& note : told->notes) {
            INFO(note);
            CHECK(note[0] == '#');
        }
        for (const ReportSection& s : told->sections) CHECK(s.heading[0] == '#');
        if (one->canDesign()) {
            CHECK(one->design());
            CHECK(one->report()->worst <= 1.0 + 1e-9);
        }
    }
    CHECK(ids.size() == 19);
}

TEST_CASE("Bearings by ISO 281", "[machine]") {
    // 6206 with C 24.3, C0 11.3 kN of the table; 2 kN, 1500 rpm: L10h = (24.3/2)^3 10^6 / (60 1500).
    const auto b = toolboxBearing(ToolboxKind::BallBearing, "6206");
    REQUIRE(b);
    CHECK(b->d == 30.0);
    const auto plain = study("bearing_life", {{"bearing", "6206"}, {"radial", "2000"}, {"axial", "0"}, {"speed", "1500"}, {"hours", "10000"}});
    const double hours = std::pow(b->C / 2.0, 3) * 1e6 / 90000.0;
    CHECK(use(*plain->report(), "Life") == Approx(10000.0 / hours).epsilon(1e-6));
    // An axial load over e takes the factors 0.56 and Y; 99 % reliability a quarter of the life.
    const auto pushed = study("bearing_life", {{"bearing", "6206"}, {"radial", "1000"}, {"axial", "1000"}, {"speed", "1500"}, {"hours", "10000"}});
    CHECK(worked(*pushed->report(), "Axial load factors").find("0,56") != std::string::npos);
    const auto sure = study("bearing_life", {{"bearing", "6206"}, {"radial", "2000"}, {"axial", "0"}, {"speed", "1500"}, {"hours", "10000"}, {"reliability", "99"}});
    CHECK(use(*sure->report(), "Life") == Approx(4.0 * use(*plain->report(), "Life")).epsilon(1e-6));
    // Cylindrical rollers hold nothing along the shaft.
    auto rolls = study("bearing_life", {{"axial", "100"}});
    for (const SteelField& f : rolls->fields()) {
        if (f.id == "bearing") *f.profile = ToolboxKind::CylindricalBearing, *f.text = toolboxSizes(ToolboxKind::CylindricalBearing).front();
    }
    CHECK(rolls->report()->worst > 1.0);
    for (const ToolboxKind kind : {ToolboxKind::AngularBearing, ToolboxKind::SelfAligningBearing, ToolboxKind::CylindricalBearing, ToolboxKind::TaperedBearing, ToolboxKind::SphericalBearing, ToolboxKind::ThrustBearing, ToolboxKind::NeedleBearing}) {
        for (const std::string& size : toolboxSizes(kind)) {
            const auto data = toolboxBearing(kind, size);
            INFO(size);
            REQUIRE(data);
            CHECK(data->D > data->d);
            CHECK(data->C > 0.0);
            CHECK(data->C0 > 0.0);
        }
    }
}

TEST_CASE("A shaft by the formulas of a beam", "[machine]") {
    // Ø30 on two supports 400 apart, 1000 N in the middle: f = F L³ / 48 E I, σ = F L / 4 W.
    const auto one = study("shaft", {{"diameters", "30"}, {"lengths", "400"}, {"bearing_a_at", "0"}, {"bearing_b_at", "400"}, {"loads_at", "200"}, {"loads_v", "-1000"}, {"loads_h", "0"}, {"axial", "0"}, {"torque", "0"}, {"keys_at", ""}, {"keys_length", ""}, {"steel", "S355J2"}});
    const auto r = one->report();
    const double I = 3.14159265358979 * std::pow(30.0, 4) / 64.0;
    const double own = 3.14159265358979 * 225.0 * 7.85e-6 * 9.81, sag = 1000.0 * std::pow(400.0, 3) / (48.0 * 210000.0 * I) + 5.0 * own * std::pow(400.0, 4) / (384.0 * 210000.0 * I);
    CHECK(number(worked(*r, "Largest deflection")) == Approx(sag).margin(1e-4));
    CHECK(number(worked(*r, "Largest bending moment")) == Approx(100.0 + own * 400.0 * 400.0 / 8.0 / 1000.0).margin(0.06));
    // Its first critical speed: 30/π (π/L)² √(E I / m).
    const double critical = 30.0 / 3.14159265358979 * std::pow(3.14159265358979 / 0.4, 2) * std::sqrt(210000.0 * I * 1e-6 / (3.14159265358979 * 225.0 * 7.85e-3));
    CHECK(number(worked(*r, "critical speed")) == Approx(critical).epsilon(1e-3));
    // What makes no sense is said, not worked out.
    CHECK(study("shaft", {{"diameters", "30 40"}, {"lengths", "100"}})->report()->worst > 1.0);
}

TEST_CASE("Steel disc couplings", "[machine]") {
    // 60 N·m with some shocks and a fifth over: 100.8, so the one of 120; twice that at the start.
    auto one = study("coupling", {{"kind", "disc"}, {"shaft_a", "28"}, {"torque", "60"}, {"peak", "150"}, {"speed", "1450"}});
    REQUIRE(one->design());
    const auto r = one->report();
    CHECK((r->title + r->subtitle).find("120 Nm - 28") != std::string::npos);
    CHECK(use(*r, "Torque with its factors") == Approx(60.0 * 1.4 * 1.2 / 120.0));
    CHECK(use(*r, "Largest torque") == Approx(150.0 * 1.2 / 240.0));
    CHECK_FALSE(study("coupling", {{"kind", "disc"}, {"shaft_a", "70"}})->design());
}

TEST_CASE("Machine elements against the tables", "[machine]") {
    // VDI 2230 table A1: M12 - 8.8 with µ 0.12 has 43.0 kN and 84 N·m.
    const auto bolt = study("preloaded_bolt", {{"size", "M12"}, {"strength", "8.8"}, {"friction", "0.12"}})->report();
    CHECK(number(worked(*bolt, "Preload the class allows")) == Approx(43.0).margin(0.3));
    CHECK(number(worked(*bolt, "Tightening torque")) == Approx(84.0).margin(1.0));
    // DIN 2093 A 40 x 20.4 x 2.25 at three quarters: 6500 N.
    CHECK(number(worked(*study("disc_springs", {{"disc", "40 x 20.4 x 2.25"}})->report(), "three quarters")) == Approx(6500.0).epsilon(0.02));
    // R = G d⁴ / 8 D³ n.
    CHECK(number(worked(*study("compression_spring", {{"wire_diameter", "2"}, {"mean_diameter", "16"}, {"coils", "8.5"}})->report(), "Rate")) == Approx(81500.0 * 16.0 / (8.0 * 4096.0 * 8.5)).epsilon(1e-3));
    // Springs found for two forces give them.
    auto wanted = study("compression_spring", {{"length_1", "60"}, {"length_2", "40"}, {"force_1", "100"}, {"force_2", "250"}, {"cycles", "1000000"}});
    REQUIRE(wanted->design());
    CHECK(wanted->report()->worst <= 1.0);
    // Lamé: a solid shaft in a hub, E and ν the same, p = U E (1 - Q²) / 2 d.
    const auto press = study("press_fit", {{"diameter", "50"}, {"hub_outside", "100"}, {"shaft_roughness", "0"}, {"hub_roughness", "0"}})->report();
    CHECK(number(worked(*press, "Pressure, least / largest")) == Approx(0.018 / 50.0 * 210000.0 * 0.75 / 2.0).epsilon(0.02));
    // ISO 13857 table 2: a hazard 1200 up behind a fence of 1600 stands 900 off, one of 1700 is read as 1600.
    for (const char* height : {"1600", "1700"}) {
        const auto r = study("safety_distance", {{"fence_height", height}, {"hazard_height", "1200"}, {"distance", "900"}, {"under", "60"}})->report();
        CHECK(use(*r, "Reaching over") == Approx(1.0));
    }
    // ISO 13855: 14 mm curtain, 0.2 s: 2000 · 0.2 = 400 mm.
    CHECK(number(worked(*study("safety_distance", {{"guard", "curtain"}, {"stopping", "0.17"}, {"response", "0.03"}, {"resolution", "14"}})->report(), "Least distance")) == Approx(400.0));
    // Four sizes of ±0.1: ±0.4 at the worst, ±0.2 statistically.
    const auto chain = study("tolerance_chain", {{"sizes", "50 -20 -20 -9"}, {"upper", "4x0.1"}, {"lower", "4x-0.1"}, {"least", "0"}, {"most", "2"}})->report();
    CHECK(worked(*chain, "Worst case") == "0,600 / 1,400");
    CHECK(worked(*chain, "Statistical") == "0,800 / 1,200");
}

TEST_CASE("Machine elements as solids", "[machine][models]") {
    const std::vector<std::pair<std::string, std::vector<std::pair<std::string, std::string>>>> all = {
        {"shaft", {}}, {"key_joint", {{"keys", "2"}}}, {"press_fit", {}}, {"spline_joint", {}}, {"clamping_element", {{"element", "25 x 50"}, {"hub_outside", "80"}}}, {"preloaded_bolt", {}},
        {"preloaded_bolt", {{"nut", "false"}, {"size", "M10"}}}, {"o_ring_groove", {}}, {"compression_spring", {{"coils", "4"}, {"free_length", "40"}, {"length_1", "30"}, {"length_2", "22"}}},
        {"disc_springs", {{"same_way", "2"}, {"packets", "3"}}}, {"pneumatic_cylinder", {{"stroke", "50"}}}, {"pneumatic_cylinder", {{"cylinder", "ISO 6432 - 25"}, {"stroke", "25"}, {"mounting", "front"}}},
        {"machine_fence", {{"length", "1800"}, {"depth", "1200"}, {"height", "1400"}, {"mesh", "100"}, {"back", "false"}}},
        {"conveyor_design", {{"length", "1200"}, {"width", "200"}}}, {"conveyor_design", {{"kind", "rollers"}, {"length", "900"}, {"width", "200"}, {"roller_pitch", "150"}}},
        {"conveyor_design", {{"kind", "chains"}, {"length", "1500"}, {"slope", "5"}}},
        {"conveyor_design", {{"length", "1000"}, {"width", "200"}, {"guards", "false"}}}};
    for (const auto& [id, values] : all) {
        INFO(id);
        std::string error;
        const auto model = study(id, values)->model(&error);
        INFO(error);
        REQUIRE(model);
        checkModel(*model);
    }
}

TEST_CASE("A conveyor takes its geared motor from the library", "[machine]") {
    CatalogueMotor motor;
    motor.name = "Geared 63/4 i=15", motor.geared = true, motor.rated = 40.0, motor.speed = 72.0, motor.power = 0.18, motor.mass = 12.0;
    DriveShape s;
    s.frame = 130, s.boxHeight = 115, s.boxWidth = 100, s.boxLength = 100, s.boxFrom = 12, s.gearFront = 63, s.gearBack = 139, s.motorLength = 192, s.gearDepth = 120, s.gearWidth = 126, s.gearTop = 67, s.gearBottom = 63;
    s.motorDepth = 60, s.body = 120, s.bore = 25, s.shaft = 50, s.boreLength = 125, s.keyWidth = 8, s.keyOver = 28.3, s.circle = 106, s.thread = 8, s.threadDepth = 18, s.holeAngle = 90, s.collarLength = 2.5;
    motor.shape = s;
    motor.forms = {{"A", s}};
    auto one = study("conveyor_design", {{"length", "1500"}, {"width", "300"}, {"shaft", "25"}, {"drum", "80"}});
    CHECK(one->takesDrives());
    CHECK(worked(*one->report(), "Pull at the drive") != "");
    one->useDrives([motor] { return DriveCatalogue{{motor}, {}}; });
    CHECK(worked(*one->report(), "Geared motor") == "Geared 63/4 i=15 A");
    std::string error;
    const auto model = one->model(&error);
    INFO(error);
    REQUIRE(model);
    CHECK(std::any_of(model->parts.begin(), model->parts.end(), [](const JointPart& p) { return p.name == "Geared motor Geared 63-4 i=15 A"; }));
    checkModel(*model);
}

TEST_CASE("Strength of a part by finite elements", "[machine][stress]") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) return;
    using namespace ctrl3d::geom;
    // A bar 100 x 10 x 10 held at one end, 100 N down at the other.
    Document bar(DocumentType::Part, "Bar");
    Sketch square;
    square.plane = SketchPlane::Right;
    square.lines = {{{-5, -5}, {5, -5}}, {{5, -5}, {5, 5}}, {{5, 5}, {-5, 5}}, {{-5, 5}, {-5, -5}}};
    Feature drawn;
    drawn.type = FeatureType::Sketch, drawn.sketch = square;
    Feature solid;
    solid.type = FeatureType::Extrude, solid.sketches = {bar.addFeature(std::move(drawn))}, solid.params = {{"depth", 100.0}};
    bar.addFeature(std::move(solid));
    const Mesh plain = kernel->tessellate(buildModel(*kernel, bar).shape), mesh = stressMesh(plain, 6000);
    CHECK(mesh.triangleCount() > plain.triangleCount());
    StressInput in;
    in.cells = 6000;
    in.held = {faceNear(plain, {0, 0, 0})};
    in.loads = {{{faceNear(plain, {100, 0, 0})}, {0, -100, 0}, 0.0}};
    const auto r = partStress(mesh, in);
    INFO(r.error);
    REQUIRE(r.error.empty());
    CHECK(r.largest == Approx(100.0 * 1e6 / (3.0 * 210000.0 * 1e4 / 12.0)).epsilon(0.02));
    CHECK(r.worst == Approx(60.0).epsilon(0.12));
    CHECK(r.mass == Approx(0.0785).epsilon(1e-3));
    CHECK(r.applied[1] == Approx(-100.0));
    in.modes = 2;
    const auto swing = partStress(mesh, in);
    REQUIRE(swing.frequencies.size() == 2);
    CHECK(swing.frequencies[0] == Approx(835.5).epsilon(0.01));
    CHECK(swing.shapes[0].size() == mesh.positions.size());
    // Pressed along itself it buckles by Euler, both ways alike; pulled it does not.
    in.modes = 0, in.buckles = 2, in.loads = {{{faceNear(plain, {100, 0, 0})}, {-1000, 0, 0}, 0.0}};
    const auto pressed = partStress(mesh, in);
    REQUIRE(pressed.buckling.size() == 2);
    const double euler = 9.8696 * 210000.0 * (1e4 / 12.0) / (4.0 * 1e4) / 1000.0;
    CHECK(pressed.buckling[0] == Approx(euler).epsilon(0.02));
    CHECK(pressed.buckling[1] == Approx(euler).epsilon(0.02));
    CHECK(pressed.buckled[0].size() == mesh.positions.size());
    CHECK(pressed.worst > 0.0);
    in.loads[0].force = {1000, 0, 0};
    CHECK(partStress(mesh, in).buckling.empty());
    in.buckles = 0;
    // What cannot be worked out says why.
    in.modes = 0, in.held.clear();
    CHECK(partStress(mesh, in).error == "no face is held");
    in.held = {0}, in.loads.clear();
    CHECK(partStress(mesh, in).error == "there is no load");
    const auto picture = stressPicture(mesh, r.stress, r.worst, r.moved, 10.0, {}, 120, 80);
    CHECK(picture.size() == 3u * 120u * 80u);
    CHECK(std::count(picture.begin(), picture.end(), std::uint8_t{255}) < static_cast<std::ptrdiff_t>(picture.size()));
}
