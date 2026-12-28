#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <filesystem>

#include "ctrl3d/core/History.h"
#include "ctrl3d/core/SlottedProfile.h"
#include "ctrl3d/core/Weldment.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/geom/Collision.h"
#include "ctrl3d/geom/Model.h"
#include "ctrl3d/geom/ProductDrawing.h"
#include "ctrl3d/geom/Weldment.h"
#include "ctrl3d/io/DocumentFile.h"
#include "ctrl3d/io/Packages.h"
#include "ctrl3d/io/PipeRouteFiles.h"
#include "profiles_text.h"

using namespace ctrl3d;
using Catch::Approx;
namespace fs = std::filesystem;

namespace {
struct Folder {
    fs::path path;
    explicit Folder(const char* name) : path(fs::temp_directory_path() / name) { fs::remove_all(path), fs::create_directories(path); }
    ~Folder() {
        std::error_code code;
        fs::remove_all(path, code);
    }
};
bool load(const std::string& path, core::Document& out, std::string& error) { return io::load(path, out, error); }
}  // namespace

TEST_CASE("The makers' profiles are read, and drawn to give their values", "[slotted]") {
    const auto all = io::readProfiles(kProfiles);
    REQUIRE(all);
    REQUIRE(all->size() == 3);
    for (const core::SlottedProfile& p : *all) {
        INFO(p.name);
        const auto section = core::slottedSection(p);
        REQUIRE(section);
        const core::SectionValues drawn = core::sectionValues(*section);
        CHECK(drawn.area == Approx(p.area).epsilon(0.02));
        CHECK(drawn.Iy == Approx(p.ix).epsilon(0.09));
        CHECK(drawn.Iz == Approx(p.iy).epsilon(0.09));
        CHECK(p.mass == Approx(p.area * 2.7e-3).epsilon(0.03));
        // Kept with a feature and read back.
        CHECK(core::slottedOf(core::slottedParams(p), core::slottedWords(p)) == p);
    }
    CHECK(core::findSlotted(*all, "Maker Profile 8 80x40 light")->width == 80.0);
    CHECK(core::findSlotted(*all, "Profile 8 80x40 light") != nullptr);
    CHECK(core::findSlotted(*all, "Profile 9") == nullptr);
    // What does not fit is no profile, and a text that is none says so.
    core::SlottedProfile wrong = all->front();
    wrong.depth = 30.0;
    std::string error;
    CHECK_FALSE(core::slottedSection(wrong, &error));
    CHECK_FALSE(error.empty());
    CHECK_FALSE(io::readProfiles("{}", &error));
    CHECK(io::readProfiles(R"({"maker":"M","profiles":[{"name":"x","width":40,"height":40,"module":40}, 5]})")->empty());
}

TEST_CASE("A structural member of a maker's profile", "[slotted][weldment]") {
    const auto all = io::readProfiles(kProfiles);
    const core::SlottedProfile* p = core::findSlotted(*all, "Profile 8 80x40 light");
    REQUIRE(p != nullptr);
    core::Document part(core::DocumentType::Part, "Frame");
    core::Sketch sketch;
    // Two uprights and a bar that ends on their sides.
    sketch.lines = {{{0, 0}, {0, 500}}, {{600, 0}, {600, 500}}, {{0, 250}, {600, 250}}};
    core::Feature drawn;
    drawn.type = core::FeatureType::Sketch, drawn.sketch = sketch;
    const core::FeatureId id = part.addFeature(std::move(drawn));
    core::Feature member;
    member.type = core::FeatureType::StructuralMember, member.sketches = {id};
    member.params = core::slottedParams(*p), member.path = core::slottedWords(*p);
    member.params[geom::kParamProfile] = 7.0, member.params[geom::kParamTrim] = 1.0;
    const core::FeatureId bars = part.addFeature(std::move(member));

    const Folder folder("ctrl3d_slotted");
    std::string error;
    const std::string file = (folder.path / "frame.ctrl3d").string();
    REQUIRE(io::save(part, file, error));
    core::Document back(core::DocumentType::Part, "");
    REQUIRE(io::load(file, back, error));
    CHECK(geom::memberProfileOf(*back.find(bars)).slotted == *p);

    const auto kernel = geom::createKernel();
    if (kernel->isExact()) {
        const geom::WeldList list = geom::weldList(*kernel, back);
        REQUIRE(list.pieces.size() == 3);
        double length = 0.0, mass = 0.0;
        for (const auto& item : list.items) length += item.length * double(item.pieces.size()), mass += item.mass * double(item.pieces.size());
        // The bar between ends on the outside of the uprights, not in their slots; its mass is the maker's.
        CHECK(length == Approx(500.0 + 500.0 + 520.0));
        CHECK(mass == Approx(p->mass * length / 1000.0).epsilon(0.001));
        CHECK(geom::weldSeams(*kernel, list, 4.0).empty());
    }

    // Another profile, and back again.
    core::History history;
    const core::SlottedProfile& other = all->front();
    std::map<std::string, double> params = core::slottedParams(other);
    params[geom::kParamProfile] = 7.0;
    REQUIRE(history.execute(back, std::make_unique<core::SetParamsCommand>(bars, params, core::slottedWords(other))));
    CHECK(core::sizeText(geom::memberProfileOf(*back.find(bars))) == core::fullName(other));
    history.undo(back);
    CHECK(geom::memberProfileOf(*back.find(bars)).slotted == *p);
}

TEST_CASE("A frame of profiles is put together without its parts running into each other", "[slotted][assembly]") {
    const auto all = io::readProfiles(kProfiles);
    core::ProfileFrameSpec spec;
    spec.beam = *core::findSlotted(*all, "Profile 8 80x40 light");
    spec.post = *core::findSlotted(*all, "Profile 8 40x40 light");
    spec.width = 900.0, spec.depth = 600.0, spec.height = 800.0, spec.across = 1, spec.load = 1000.0;
    const core::ProfileFramePlan plan = core::planProfileFrame(spec);
    INFO((plan.problems.empty() ? std::string() : plan.problems.front()));
    REQUIRE(plan.problems.empty());
    // Four posts, two levels of four beams, one bar across; standing on edge.
    int count = 0;
    double cut = 0.0;
    for (const auto& each : plan.bars) count += each.count, cut += each.count * each.length;
    CHECK(count == 4 + 8 + 1);
    CHECK(cut == Approx(4 * (800.0 - 40.0 - 3.0) + 4 * 820.0 + 4 * 520.0 + 520.0));
    CHECK(plan.cutting.size() == 2);
    CHECK(plan.span == 820.0);
    // 5 F L³ / 384 E I with half the load and the beam's own weight, the profile's high side up.
    const double force = 500.0 + spec.beam.mass * 0.82 * 9.81;
    CHECK(plan.sag == Approx(5.0 * force * 820.0 * 820.0 * 820.0 / (384.0 * 70000.0 * spec.beam.iy)));
    spec.flat = true;
    CHECK_FALSE(core::planProfileFrame(spec).problems.empty());     // wider than its posts
    spec.flat = false;

    const Folder folder("ctrl3d_profile_frame");
    core::Document assembly(core::DocumentType::Assembly, "A");
    std::string error;
    auto made = io::makeProfileFrame(assembly, "Table", spec, folder.path.string(), error);
    INFO(error);
    REQUIRE(made);
    core::History history;
    REQUIRE(history.execute(assembly, std::make_unique<core::SetRouteCommand>(made->components, made->mates, made->properties, "frame")));
    CHECK(assembly.components().size() == plan.places.size());
    const auto kept = io::profileFramesOf(assembly);
    REQUIRE(kept.count("Table") == 1);
    CHECK(kept.at("Table").beam == spec.beam);
    CHECK(kept.at("Table").post == spec.post);
    CHECK(kept.at("Table").width == 900.0);
    CHECK_FALSE(io::profileFrameFromText("{\"beam\":5}"));
    // The same name again takes its place.
    spec.across = 0;
    auto again = io::makeProfileFrame(assembly, "Table", spec, folder.path.string(), error);
    REQUIRE(again);
    CHECK(again->components.size() == again->plan.places.size());

    const auto kernel = geom::createKernel();
    if (kernel->isExact()) {
        geom::AssemblyBuilder builder(*kernel, load);
        const geom::AssemblyResult built = builder.build(assembly);
        geom::CollisionChecker checker;
        CHECK(checker.check(built.mesh, built.parts, assembly.components(), assembly.components(), {}, {}).empty());
        // The highest and widest point of the frame are what was asked for.
        const auto& mesh = built.mesh;
        double low[3] = {1e9, 1e9, 1e9}, high[3] = {-1e9, -1e9, -1e9};
        for (std::size_t i = 0; i + 2 < mesh.positions.size(); i += 3)
            for (std::size_t k = 0; k < 3; ++k) low[k] = std::min(low[k], double(mesh.positions[i + k])), high[k] = std::max(high[k], double(mesh.positions[i + k]));
        CHECK(high[1] == Approx(800.0).margin(0.01));
        CHECK(low[1] == Approx(0.0).margin(0.01));
        CHECK(high[0] - low[0] == Approx(900.0).margin(5.0));      // a foot's pad is a little wider than its post
    }

    core::ProfileFrameSpec small = spec;
    small.width = 100.0;
    CHECK_FALSE(core::planProfileFrame(small).problems.empty());
    small = spec, small.beam = *core::findSlotted(*all, "Profile 8 40x40 1N light");
    CHECK_FALSE(core::planProfileFrame(small).problems.empty());
}

TEST_CASE("A profile's drawing says what its maker says", "[slotted][product][drawing]") {
    const auto all = io::readProfiles(kProfiles);
    const core::SlottedProfile& p = *core::findSlotted(*all, "Profile 8 80x40 light");
    const Folder folder("ctrl3d_slotted_drawing");
    const std::string file = (folder.path / "p.ctrl3d").string();
    std::string error;
    REQUIRE(io::save(*core::slottedPart(p, 200.0), file, error));
    CHECK_FALSE(core::slottedPart(p, 0.0));
    const auto kernel = geom::createKernel();
    geom::DrawingBuilder builder(*kernel, load);
    const core::Document sheet = geom::slottedDrawing(builder, file, p, 200.0);
    const auto& drawn = sheet.drawing().sheets.at(0);
    CHECK(drawn.views.size() == 2);
    REQUIRE(drawn.tables.size() == 1);
    CHECK(drawn.tables[0].cells.size() >= 6);
    CHECK(builder.draw(sheet.drawing(), 0).lost.empty());
}
