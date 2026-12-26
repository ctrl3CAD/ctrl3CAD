#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <string>
#include <tuple>
#include <vector>

#include "ctrl3d/core/DriveSizing.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/geom/Model.h"
#include "ctrl3d/geom/ProductDrawing.h"
#include "ctrl3d/io/DocumentFile.h"
#include "ctrl3d/io/Packages.h"
#include "ctrl3d/io/RobotFiles.h"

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
const char* const kDrives = R"({"maker":"Maker","source":"s","motors":[
    {"name":"M","type":"servo","rated_torque":2.6,"rated_speed":3000,"inertia":0.0003,"size":{"flange_square":96,"flange_corners":120,"flange_thickness":10,"pilot":80,"pilot_height":3,"bolt_circle":100,"hole":7,
     "shaft":19,"shaft_length":40,"body_length":174,"shaft_thread":6,"shaft_thread_depth":16}},
    {"name":"unsaid","type":"servo","rated_torque":1.0,"rated_speed":3000,"inertia":0.0001}],
    "gearboxes":[{"name":"G","ratio":5,"torque":20,"efficiency":0.98,"input_speed":4000,"size":{"housing":80,"housing_length":60,"body_length":93.5,"pilot":60,"pilot_height":3,"bolt_circle":70,"thread":6,"thread_depth":10,
     "shaft":20,"shaft_length":40,"collar":25,"collar_length":4,"key_width":6,"key_height":6,"key_length":28,"key_end":4,"key_over":22.5}}]})";

bool load(const std::string& path, core::Document& out, std::string& error) { return io::load(path, out, error); }

// What the dimensions of a sheet say, in the order of their size.
std::vector<double> values(const core::Drawing& drawing) {
    std::vector<double> out;
    for (const core::Annotation& a : drawing.sheets.at(0).annotations) {
        using K = core::AnnotationKind;
        if (a.kind == K::Diameter) out.push_back(2.0 * a.radius);
        if (a.points.size() < 2) continue;
        const double dx = std::abs(a.points[1].x - a.points[0].x), dy = std::abs(a.points[1].y - a.points[0].y);
        if (a.kind == K::Horizontal) out.push_back(dx);
        else if (a.kind == K::Vertical) out.push_back(dy);
        else if (a.kind == K::Aligned) out.push_back(std::hypot(dx, dy));
    }
    std::sort(out.begin(), out.end());
    return out;
}
bool has(const std::vector<double>& all, double value, double off = 0.01) {
    return std::any_of(all.begin(), all.end(), [&](double each) { return std::abs(each - value) < off; });
}

}  // namespace

TEST_CASE("A drive's model is made by its maker's dimension sheet", "[product]") {
    const auto catalogue = io::readDrives(kDrives);
    REQUIRE(catalogue);
    REQUIRE(catalogue->motors.size() == 2);
    const core::DriveShape& motor = catalogue->motors[0].shape;
    CHECK(motor.square == 96.0);
    CHECK(motor.body == 174.0);
    CHECK_FALSE(catalogue->motors[1].shape.known());
    CHECK_FALSE(core::drivePart(catalogue->motors[1].shape, "unsaid"));

    const auto kernel = geom::createKernel();
    for (const core::DriveShape* shape : {&motor, &catalogue->gearboxes.at(0).shape}) {
        const auto part = core::drivePart(*shape, "drive");
        REQUIRE(part);
        const auto built = geom::buildModel(*kernel, *part);
        if (!kernel->isExact()) continue;  // no solids to look at
        CHECK(built.errors.empty());
        const auto mesh = kernel->tessellate(built.shape);
        REQUIRE_FALSE(mesh.positions.empty());
        double low[3] = {1e9, 1e9, 1e9}, high[3] = {-1e9, -1e9, -1e9};
        for (std::size_t i = 0; i + 2 < mesh.positions.size(); i += 3)
            for (std::size_t k = 0; k < 3; ++k) low[k] = std::min(low[k], double(mesh.positions[i + k])), high[k] = std::max(high[k], double(mesh.positions[i + k]));
        CHECK(high[2] == Approx(shape->shaftLength).margin(0.01));
        CHECK(low[2] == Approx(-shape->body).margin(0.01));
        CHECK(high[0] - low[0] == Approx(shape->across()).margin(0.2));
    }
}

TEST_CASE("A drive's drawing has the dimensions to build it in", "[product][drawing]") {
    const Folder folder("ctrl3d_product_drive");
    const auto catalogue = io::readDrives(kDrives);
    const auto kernel = geom::createKernel();
    geom::DrawingBuilder builder(*kernel, load);
    std::string error;
    const std::string file = (folder.path / "motor.ctrl3d").string();
    const core::DriveShape& shape = catalogue->motors.at(0).shape;
    REQUIRE(io::save(*core::drivePart(shape, "motor"), file, error));
    core::Sheet fresh;
    fresh.titleBlock.fields["title"] = "M";
    const core::Document sheet = geom::driveDrawing(builder, file, shape, fresh);
    const auto& drawn = sheet.drawing().sheets.at(0);
    CHECK(drawn.views.size() == 2);
    CHECK(drawn.format == core::SheetFormat::A4);
    CHECK(drawn.titleBlock.fields.at("title") == "M");
    const auto all = values(sheet.drawing());
    for (const double each : {174.0, 40.0, 19.0, 80.0, 96.0}) {
        INFO(each);
        CHECK(has(all, each));
    }
    const auto picture = builder.draw(sheet.drawing(), 0);
    if (kernel->isExact()) CHECK(picture.warnings.empty());
    CHECK(picture.lost.empty());  // every dimension holds on to an edge

    const std::string geared = (folder.path / "gearbox.ctrl3d").string();
    REQUIRE(io::save(*core::drivePart(catalogue->gearboxes.at(0).shape, "gearbox"), geared, error));
    const core::Document second = geom::driveDrawing(builder, geared, catalogue->gearboxes.at(0).shape, fresh);
    CHECK(has(values(second.drawing()), 133.5));
    CHECK(has(values(second.drawing()), 80.0));
    CHECK(builder.draw(second.drawing(), 0).lost.empty());
}

TEST_CASE("A robot's drawing shows its shape out of meshes and the space it reaches", "[product][drawing][robot]") {
    const Folder folder("ctrl3d_product_robot");
    const auto kernel = geom::createKernel();
    geom::DrawingBuilder builder(*kernel, load);
    std::string error;
    // KUKA says how far the wrist gets, Stäubli how far the flange does, Universal Robots how big a ball about the shoulder is.
    for (const auto& [id, reach, off] : {std::tuple{"kuka_kr6_r900_sixx", 901.0, 4.0}, std::tuple{"staubli_tx2_60", 670.0, 2.0}, std::tuple{"ur_ur10e", 1300.0, 1.0}, std::tuple{"abb_irb360_8_1130", 1130.0, 2.0}}) {
        INFO(id);
        const std::string from = std::string(CTRL3D_TEST_ROBOTS) + "/" + id, file = (folder.path / (std::string(id) + ".ctrl3dasm")).string();
        const auto robot = io::loadRobot(from, &error);
        REQUIRE(robot);
        const auto model = io::robotOnShow(from, &error);
        REQUIRE(model);
        REQUIRE(io::save(*model, file, error));
        const core::Document sheet = geom::robotDrawing(builder, file, *robot);
        const auto& drawn = sheet.drawing().sheets.at(0);
        REQUIRE(drawn.views.size() == 2);
        CHECK(has(values(sheet.drawing()), reach, off));
        CHECK(builder.draw(sheet.drawing(), 0).lost.empty());
        const auto* seen = builder.viewProjection(sheet.drawing(), drawn.views[0]);
        REQUIRE(seen != nullptr);
        CHECK(seen->box[3] - seen->box[1] > 400.0);
    }
}
