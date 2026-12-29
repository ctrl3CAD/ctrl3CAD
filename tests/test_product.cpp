#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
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

// A motor of two mountings, as WEG and NORD give theirs.
const char* const kIec = R"({"maker":"Maker","source":"s","motors":[{"name":"M 132","type":"induction","power":7.5,"rated_torque":48.9,"peak_torque":122,"rated_speed":1465,"inertia":0.0563,"rated_current":14.6,"forms":[
    {"name":"B3","size":{"frame":272,"body_length":409,"shaft_height":132,"foot_across":216,"foot_along":178,"foot_from_shaft":89,"foot_hole":12,"box_height":220,"foot_width":248,"foot_pad":45.5,"foot_thickness":16,
     "shaft":38,"shaft_length":80,"key_width":10,"key_height":8,"key_over":41,"shaft_thread":12,"shaft_thread_depth":28}},
    {"name":"B5","size":{"frame":272,"body_length":409,"flange_round":300,"pilot":230,"pilot_height":4,"bolt_circle":265,"hole":15,"flange_thickness":20,"box_height":220,"shaft":38,"shaft_length":80,"key_width":10,"key_height":8,"key_over":41}}]}]})";

// Geared motors, as NORD gives its NORDBLOC.1: sizes that many share stand once, by their names.
const char* const kGeared = R"({"maker":"Maker","source":"s","sizes":{
    "feet":{"shaft":60,"shaft_length":120,"key_width":18,"key_height":11,"key_length":100,"key_end":10,"frame":320,"box_height":242,"box_width":186,"box_length":186,"box_from":52,"motor_drop":11.5,"body_length":798,
     "gear_length":306,"gear_width":348,"gear_top":147,"shaft_height":225,"foot_across":250,"foot_along":310,"foot_from_shaft":40,"foot_hole":22,"foot_end":27.5,"foot_width":340,"foot_length":365,"foot_pad":90,"foot_thickness":50},
    "flange":{"shaft":35,"shaft_length":70,"frame":165,"box_height":142,"box_width":114,"box_length":114,"box_from":47,"body_length":489,"gear_length":228,"gear_width":190,"gear_top":92.5,"gear_bottom":114.5,
     "flange_round":250,"flange_thickness":15,"pilot":180,"pilot_height":4,"bolt_circle":215,"hole":13.5}},"motors":[
    {"name":"G - 80 i=10","type":"geared","power":0.55,"rated_torque":36,"peak_torque":90,"rated_speed":142,"ratio":10,"inertia":0.1,"mass":24,"forms":[{"name":"B3","size":"feet"},{"name":"F250","size":"flange"}]},
    {"name":"G - 80 i=20","type":"geared","power":0.55,"rated_torque":73,"peak_torque":180,"rated_speed":71,"ratio":20,"inertia":0.4,"mass":24,"size":"flange"},
    {"name":"G - 80 i=5","type":"geared","power":0.55,"rated_torque":18,"peak_torque":45,"rated_speed":284,"ratio":5,"inertia":0.02,"mass":24,"size":"flange"}],
    "gearboxes":[{"name":"P","ratio":2,"torque":200,"efficiency":0.98,"input_speed":4000}]})";

// Geared motors with their output beside or square to their motor, as NORD gives its SK 2282, SK 9022.1 and worm gears.
const char* const kUnits = R"({"maker":"Maker","source":"s","motors":[
    {"name":"parallel","type":"geared","rated_torque":100,"rated_speed":100,"ratio":14,"size":{"frame":165,"box_height":142,"box_width":114,"box_length":114,"box_from":41,"motor_rise":147,"gear_width":191,"gear_top":237,"gear_bottom":90,"gear_depth":126,"arm_hole":14,"arm_height":211,"arm_width":16,"shaft":50,"bore":35,"bore_length":139,"key_width":10,"key_over":38.3,"gear_from":5,"gear_length":131,"body_length":386,"arm_from":38}},
    {"name":"parallel flange","type":"geared","rated_torque":100,"rated_speed":100,"ratio":14,"size":{"frame":165,"box_height":142,"box_width":114,"box_length":114,"box_from":41,"motor_rise":147,"gear_width":191,"gear_top":237,"gear_bottom":90,"gear_depth":126,"arm_hole":14,"arm_height":211,"arm_width":16,"shaft":35,"shaft_length":35,"shaft_thread":12,"shaft_thread_depth":28,"key_width":10,"key_height":8,"key_length":60,"key_end":5,"key_over":38,"flange_round":250,"flange_thickness":16,"pilot":180,"pilot_height":4,"bolt_circle":215,"hole":13.5,"recess":35,"gear_from":40,"gear_length":166,"body_length":421,"arm_from":73}},
    {"name":"bevel","type":"geared","rated_torque":100,"rated_speed":100,"ratio":14,"size":{"frame":165,"box_height":142,"box_width":114,"box_length":114,"box_from":47,"motor_length":261,"gear_front":100,"gear_back":189,"gear_width":289,"gear_depth":172,"motor_drop":14,"shaft":35,"shaft_length":70,"shaft_thread":12,"shaft_thread_depth":28,"key_width":10,"key_height":8,"key_length":60,"key_end":5,"key_over":38,"gear_from":5,"motor_depth":91,"shaft_height":140,"gear_top":96,"foot_across":120,"foot_along":140,"foot_from_shaft":21,"foot_hole":14,"foot_front":30,"foot_thickness":22,"body_length":177}},
    {"name":"bevel flange","type":"geared","rated_torque":100,"rated_speed":100,"ratio":14,"size":{"frame":165,"box_height":142,"box_width":114,"box_length":114,"box_from":47,"motor_length":261,"gear_front":100,"gear_back":189,"gear_width":289,"gear_depth":172,"motor_drop":14,"shaft":55,"bore":40,"bore_length":180,"key_width":12,"key_over":43.3,"flange_round":250,"flange_thickness":16,"pilot":180,"pilot_height":4,"bolt_circle":215,"hole":13.5,"recess":44,"gear_from":48,"gear_length":249,"motor_depth":134,"gear_bottom":143,"gear_top":105,"body_length":220}},
    {"name":"worm","type":"geared","rated_torque":100,"rated_speed":100,"ratio":14,"size":{"frame":165,"box_height":142,"box_width":114,"box_length":114,"box_from":47,"motor_length":240,"gear_front":50,"gear_back":70,"gear_width":120,"gear_depth":78,"motor_drop":14,"shaft":50,"bore":35,"bore_length":83,"key_width":10,"key_over":38.3,"gear_length":100,"motor_depth":41.5,"gear_from":2.5,"shaft_height":100,"gear_top":60,"foot_across":80,"foot_along":100,"foot_hole":9,"foot_front":40,"foot_thickness":10,"foot_width":120,"foot_length":96,"body_length":80.5}},
    {"name":"side","type":"geared","rated_torque":100,"rated_speed":100,"ratio":14,"size":{"frame":165,"box_height":142,"box_width":114,"box_length":114,"box_from":47,"motor_length":261,"gear_front":100,"gear_back":189,"gear_width":289,"gear_depth":172,"motor_drop":14,"shaft":50,"bore":35,"bore_length":180,"key_width":10,"key_over":38.3,"motor_depth":86,"gear_bottom":143,"gear_top":105,"collar_length":4,"bolt_circle":130,"thread":8,"thread_depth":13,"hole_count":7,"hole_angle":135,"hole_step":45,"body_length":172}}]})";

// Fewer and more gears, and the other ways to hold them.
const char* const kForms = R"({"maker":"Maker","source":"s","motors":[
    {"name":"single stage","type":"geared","rated_torque":100,"rated_speed":100,"ratio":14,"size":{"shaft":15,"shaft_length":30,"shaft_thread":5,"shaft_thread_depth":12.5,"key_width":5,"key_height":5,"key_length":25,"key_end":2.5,"key_over":17,"frame":145,"box_height":124,"box_width":100,"box_length":100,"box_from":20,"motor_rise":31.5,"body_length":314,"gear_length":100,"gear_width":136,"gear_top":98.5,"shaft_height":50,"foot_across":110,"foot_along":80,"foot_from_shaft":29,"foot_hole":7,"foot_end":8,"foot_width":136,"foot_length":95,"foot_pad":28,"foot_thickness":15}},
    {"name":"gears before gears","type":"geared","rated_torque":100,"rated_speed":100,"ratio":14,"size":{"shaft":130,"shaft_length":250,"shaft_thread":24,"shaft_thread_depth":50,"key_width":32,"key_height":18,"key_length":220,"key_end":15,"key_over":137,"frame":145,"box_height":124,"box_width":100,"box_length":100,"box_from":36,"body_length":1232,"gear_width":600,"gear_top":264,"gear_bottom":442,"flange_round":550,"flange_thickness":32,"pilot":450,"pilot_height":5,"bolt_circle":500,"hole":18,"hole_count":8,"fore_length":368,"fore_below":212,"fore_above":125,"fore_width":260,"fore_drop":42.5,"gear_length":634}},
    {"name":"shrink disc","type":"geared","rated_torque":100,"rated_speed":100,"ratio":14,"size":{"frame":228,"box_height":179,"box_width":114,"box_length":114,"box_from":38,"gear_depth":262,"gear_width":344,"gear_bottom":167,"gear_top":403,"motor_rise":281,"arm_height":357,"arm_hole":26,"arm_width":35,"bore":70,"shaft":100,"bore_length":370,"gear_from":7,"gear_length":247.5,"arm_from":57.5,"pilot":230,"pilot_height":4,"collar":300,"bolt_circle":265,"thread":12,"thread_depth":20,"hole_count":8,"collar_length":12.5,"cover":194,"cover_length":110,"body_length":601.5}},
    {"name":"wall","type":"geared","rated_torque":100,"rated_speed":100,"ratio":14,"size":{"frame":184,"box_height":147,"box_width":114,"box_length":114,"box_from":46,"gear_depth":162,"gear_width":226,"gear_bottom":106,"gear_top":278,"motor_rise":178,"arm_height":250,"arm_hole":14,"arm_width":18,"shaft":45,"shaft_length":90,"shaft_thread":16,"shaft_thread_depth":36,"key_width":14,"key_height":9,"key_over":48.5,"key_length":80,"key_end":5,"gear_from":6,"gear_length":151,"arm_from":39,"side_along":195,"side_up":125,"side_thickness":25,"side_length":225,"side_height":40,"side_hole":13,"side_low":62,"side_ahead":11,"side_width":236,"body_length":447}},
    {"name":"square flange","type":"geared","rated_torque":100,"rated_speed":100,"ratio":14,"size":{"frame":183,"box_height":147,"box_width":114,"box_length":114,"box_from":26,"gear_front":86,"gear_back":114,"motor_length":276,"gear_depth":125,"gear_width":200,"gear_top":112,"motor_depth":107,"gear_from":44.5,"gear_length":150,"motor_rise":75,"gear_bottom":86,"body_length":169.5,"shaft":35,"shaft_length":70,"shaft_thread":12,"shaft_thread_depth":28,"key_width":10,"key_height":8,"key_over":38,"flange_round":170,"flange_thickness":12,"bolt_circle":200,"hole":14,"flange_side":170,"socket":130,"socket_depth":6}},
    {"name":"worm before worm","type":"geared","rated_torque":100,"rated_speed":100,"ratio":14,"size":{"frame":130,"box_height":116,"box_width":100,"box_length":100,"box_from":12,"gear_front":60,"gear_back":71,"motor_length":192,"gear_depth":92,"gear_width":131,"gear_top":70,"motor_depth":48.5,"gear_from":2.5,"motor_rise":50,"shaft_height":63,"foot_along":100,"foot_across":80,"foot_front":40,"foot_hole":9,"foot_thickness":12,"body_length":94.5,"bore":25,"shaft":40,"bore_length":97,"key_width":8,"key_over":28.3,"foot_width":120,"foot_length":120,"fore_side":66.5,"fore_rise":31,"fore_front":40,"fore_depth":57,"fore_length":86.5,"fore_below":40,"fore_above":50,"fore_width":63}},
    {"name":"bevel, gears before it","type":"geared","rated_torque":100,"rated_speed":100,"ratio":14,"size":{"frame":145,"box_height":124,"box_width":100,"box_length":100,"box_from":36,"gear_front":200,"gear_back":368,"motor_length":230,"gear_depth":340,"gear_width":568,"gear_top":194,"motor_depth":177,"gear_from":7,"motor_drop":55.7,"shaft_height":315,"foot_along":270,"foot_across":280,"foot_front":95,"foot_from_shaft":42,"foot_hole":33,"foot_thickness":42,"body_length":347,"shaft":90,"shaft_length":170,"shaft_thread":24,"shaft_thread_depth":50,"key_width":25,"key_height":14,"key_over":95,"key_length":140,"key_end":15,"fore_length":219,"fore_below":155,"fore_above":103,"fore_width":210}},
    {"name":"threads apart","type":"geared","rated_torque":100,"rated_speed":100,"ratio":14,"size":{"frame":130,"box_height":116,"box_width":100,"box_length":100,"box_from":16,"gear_depth":118,"gear_width":160,"gear_bottom":79,"gear_top":177,"motor_rise":114,"arm_height":158,"arm_hole":14,"arm_width":12,"bore":25,"shaft":45,"bore_length":120,"key_width":8,"key_over":28.3,"pilot":80,"pilot_height":3,"collar":110,"bolt_circle":94,"thread":8,"thread_depth":16,"hole_angles":[90,168,245,295,12],"gear_from":9,"gear_length":127,"arm_from":40.5,"recess":9,"body_length":323}}]})";

}  // namespace

TEST_CASE("An IEC motor with feet or a flange", "[product][drawing]") {
    const Folder folder("ctrl3d_product_iec");
    const auto catalogue = io::readDrives(kIec);
    REQUIRE(catalogue);
    CHECK(catalogue->motors.at(0).power == 7.5);
    CHECK(catalogue->motors.at(0).ratedCurrent == 14.6);
    const auto products = core::driveProducts(*catalogue);
    REQUIRE(products.size() == 2);
    CHECK(products[0].name == "M 132 B3");
    CHECK(products[1].name == "M 132 B5");
    CHECK(core::driveProduct(*catalogue, "M 132 B5")->shape.disc == products[1].shape.disc);
    CHECK_FALSE(core::driveProduct(*catalogue, "M 132"));
    CHECK(products[1].motor == 1);
    const auto kernel = geom::createKernel();
    geom::DrawingBuilder builder(*kernel, load);
    std::string error;
    for (const core::DriveProduct& each : products) {
        INFO(each.name);
        const auto part = core::drivePart(each.shape, each.name);
        REQUIRE(part);
        const std::string file = (folder.path / (each.name + ".ctrl3d")).string();
        REQUIRE(io::save(*part, file, error));
        const core::Document sheet = geom::driveDrawing(builder, file, each.shape);
        const auto all = values(sheet.drawing());
        const bool feet = each.shape.feet();
        for (const double value : feet ? std::vector<double>{489, 80, 178, 89, 216, 248, 132, 220, 38, 272} : std::vector<double>{489, 80, 20, 4, 230, 300, 15, 220, 38, 272}) {
            INFO(value);
            CHECK(has(all, value));
        }
        CHECK(builder.draw(sheet.drawing(), 0).lost.empty());
        if (!kernel->isExact()) continue;
        const auto built = geom::buildModel(*kernel, *part);
        CHECK(built.errors.empty());
        const auto mesh = kernel->tessellate(built.shape);
        REQUIRE_FALSE(mesh.positions.empty());
        double low[3] = {1e9, 1e9, 1e9}, high[3] = {-1e9, -1e9, -1e9};
        for (std::size_t i = 0; i + 2 < mesh.positions.size(); i += 3)
            for (std::size_t k = 0; k < 3; ++k) low[k] = std::min(low[k], double(mesh.positions[i + k])), high[k] = std::max(high[k], double(mesh.positions[i + k]));
        CHECK(low[1] == Approx(feet ? -132.0 : -150.0).margin(0.3));  // on the floor, nothing under it
        CHECK(high[1] == Approx(220.0).margin(0.01));
        CHECK(high[2] - low[2] == Approx(489.0).margin(0.01));
    }
}

TEST_CASE("A brake motor with a tapped face, its box where the catalogue has it", "[product][drawing]") {
    const Folder folder("ctrl3d_product_face");
    // The key's place on the shaft is not said: it lies in the middle.
    const auto catalogue = io::readDrives(R"({"maker":"Maker","source":"s","motors":[{"name":"63 BRE 5","type":"induction","rated_torque":0.84,"rated_speed":1370,"brake_torque":5,"forms":[{"name":"B14","size":
        {"shaft":11,"shaft_length":23,"key_width":4,"key_height":4,"key_over":12.5,"key_length":16,"shaft_thread":4,"shaft_thread_depth":10,"frame":123,"body_length":248,"box_height":123,"box_width":89,"box_length":134,"box_from":19,
         "flange_round":90,"pilot":60,"pilot_height":2.5,"bolt_circle":75,"thread":5,"thread_depth":8}}]}]})");
    REQUIRE(catalogue);
    CHECK(catalogue->motors.at(0).brake == 5.0);
    const auto product = core::driveProducts(*catalogue).at(0);
    const auto part = core::drivePart(product.shape, product.name);
    REQUIRE(part);
    std::string error;
    const std::string file = (folder.path / "face.ctrl3d").string();
    REQUIRE(io::save(*part, file, error));
    const auto kernel = geom::createKernel();
    geom::DrawingBuilder builder(*kernel, load);
    const core::Document sheet = geom::driveDrawing(builder, file, product.shape);
    const auto& notes = sheet.drawing().sheets[0].annotations;
    CHECK(std::any_of(notes.begin(), notes.end(), [](const core::Annotation& a) { return a.text == "4\xC3\x97 M5 \xC3\x97 8"; }));
    CHECK(builder.draw(sheet.drawing(), 0).lost.empty());
    if (!kernel->isExact()) return;
    const auto built = geom::buildModel(*kernel, *part);
    CHECK(built.errors.empty());
    const auto mesh = kernel->tessellate(built.shape);
    double front = -1e9, back = 1e9, round = -1e9;
    for (std::size_t i = 0; i + 2 < mesh.positions.size(); i += 3) {
        const double x = mesh.positions[i], y = mesh.positions[i + 1], z = mesh.positions[i + 2];
        if (y > 122.0) front = std::max(front, z), back = std::min(back, z);
        if (z > 3.0 && z < 22.9) round = std::max(round, std::hypot(x, y));
    }
    CHECK(front == Approx(-19.0).margin(0.01));
    CHECK(back == Approx(-153.0).margin(0.01));
    CHECK(round == Approx(7.28).margin(0.05));  // the corners of the key
}

TEST_CASE("A geared motor on feet or behind a flange", "[product][drawing]") {
    const Folder folder("ctrl3d_product_geared");
    const auto catalogue = io::readDrives(kGeared);
    REQUIRE(catalogue);
    CHECK(catalogue->motors.at(0).geared);
    CHECK(catalogue->motors.at(0).ratio == 10.0);
    const auto products = core::driveProducts(*catalogue);
    REQUIRE(products.size() == 5);  // with the gearbox
    CHECK(products[2].shape.body == 489.0);  // a size of its name, without mountings
    const auto kernel = geom::createKernel();
    geom::DrawingBuilder builder(*kernel, load);
    std::string error;
    for (std::size_t at : {0, 1}) {
        const core::DriveProduct& each = products[at];
        INFO(each.name);
        const bool feet = each.shape.feet();
        REQUIRE(each.shape.geared());
        CHECK(feet == (at == 0));
        const auto part = core::drivePart(each.shape, each.name);
        REQUIRE(part);
        const std::string file = (folder.path / (std::to_string(at) + ".ctrl3d")).string();
        REQUIRE(io::save(*part, file, error));
        const core::Document sheet = geom::driveDrawing(builder, file, each.shape);
        const auto all = values(sheet.drawing());
        for (const double value : feet ? std::vector<double>{918, 120, 306, 310, 40, 250, 340, 348, 147, 225, 242, 320, 60, 11.5} : std::vector<double>{559, 70, 228, 15, 4, 180, 250, 190, 92.5, 114.5, 142, 165, 35, 13.5}) {
            INFO(value);
            CHECK(has(all, value));
        }
        CHECK(builder.draw(sheet.drawing(), 0).lost.empty());
        if (!kernel->isExact()) continue;
        const auto built = geom::buildModel(*kernel, *part);
        CHECK(built.errors.empty());
        const auto mesh = kernel->tessellate(built.shape);
        REQUIRE_FALSE(mesh.positions.empty());
        double low[3] = {1e9, 1e9, 1e9}, high[3] = {-1e9, -1e9, -1e9};
        for (std::size_t i = 0; i + 2 < mesh.positions.size(); i += 3)
            for (std::size_t k = 0; k < 3; ++k) low[k] = std::min(low[k], double(mesh.positions[i + k])), high[k] = std::max(high[k], double(mesh.positions[i + k]));
        CHECK(high[0] == Approx(feet ? 242.0 : 142.0).margin(0.01));  // the terminal box, at the side
        CHECK(low[1] == Approx(feet ? -225.0 : -125.0).margin(0.3));
        CHECK(low[2] == Approx(feet ? -798.0 : -489.0).margin(0.01));
        CHECK(high[2] == Approx(feet ? 120.0 : 70.0).margin(0.01));
    }
}

TEST_CASE("Geared motors with parallel shafts, bevel and worm gears", "[product][drawing]") {
    const Folder folder("ctrl3d_product_units");
    const auto catalogue = io::readDrives(kUnits);
    REQUIRE(catalogue);
    const auto products = core::driveProducts(*catalogue);
    REQUIRE(products.size() == 6);
    // What its drawing says, and from where to where it reaches.
    struct Wanted {
        std::vector<double> dimensions;
        std::array<double, 6> box;
    };
    const Wanted wanted[] = {
        {{386, 131, 147, 211, 191, 90, 237, 142, 165}, {-95.5, -90, -386, 142, 237, 0}},
        {{456, 166, 35, 16, 4, 180, 250, 147, 211, 142}, {-125, -125, -421, 142, 237, 35}},
        {{550, 100, 189, 30, 90, 140, 21, 96, 14, 142, 91, 70, 177}, {-100, -140, -177, 450, 96, 70}},
        {{610, 100, 189, 16, 4, 180, 250, 143, 105, 134, 220}, {-125, -143, -224, 510, 125, 8}},
        {{390, 50, 70, 40, 100, 60, 165}, {-50, -100, -124, 340, 68.5, 100.5}},
        {{550, 100, 189, 143, 105, 86, 172, 4}, {-100, -143, -176, 450, 105, 56}}};
    const auto kernel = geom::createKernel();
    geom::DrawingBuilder builder(*kernel, load);
    std::string error;
    for (std::size_t at = 0; at < products.size(); ++at) {
        const core::DriveProduct& each = products[at];
        INFO(each.name);
        REQUIRE(each.shape.unit());
        CHECK_FALSE(each.shape.geared());
        CHECK(each.shape.known());
        CHECK(each.shape.angled() == (at >= 2));
        CHECK(each.shape.hollow() == (at != 1 && at != 2));
        CHECK(each.shape.feet() == (at == 2 || at == 4));
        const auto part = core::drivePart(each.shape, each.name);
        REQUIRE(part);
        const std::string file = (folder.path / (std::to_string(at) + ".ctrl3d")).string();
        REQUIRE(io::save(*part, file, error));
        const core::Document sheet = geom::driveDrawing(builder, file, each.shape);
        const auto all = values(sheet.drawing());
        for (const double value : wanted[at].dimensions) {
            INFO(value);
            CHECK(has(all, value));
        }
        CHECK(builder.draw(sheet.drawing(), 0).lost.empty());
        if (!kernel->isExact()) continue;
        const auto built = geom::buildModel(*kernel, *part);
        CHECK(built.errors.empty());
        const auto mesh = kernel->tessellate(built.shape);
        REQUIRE_FALSE(mesh.positions.empty());
        double low[3] = {1e9, 1e9, 1e9}, high[3] = {-1e9, -1e9, -1e9};
        for (std::size_t i = 0; i + 2 < mesh.positions.size(); i += 3)
            for (std::size_t k = 0; k < 3; ++k) low[k] = std::min(low[k], double(mesh.positions[i + k])), high[k] = std::max(high[k], double(mesh.positions[i + k]));
        for (std::size_t k = 0; k < 3; ++k) {
            INFO(k);
            CHECK(low[k] == Approx(wanted[at].box[k]).margin(0.4));
            CHECK(high[k] == Approx(wanted[at].box[k + 3]).margin(0.4));
        }
    }
    // Seven threads, one place in eight left free.
    const core::DriveShape side = products[5].shape;
    CHECK(side.holeAt(0) == Approx(std::acos(-1.0) * 0.75));
    CHECK(side.holeAt(6) == Approx(std::acos(-1.0) * 2.25));
}

TEST_CASE("Geared motors with one stage, with gears before their gears, shrink discs, side feet and slots", "[product][drawing]") {
    const Folder folder("ctrl3d_product_forms");
    const auto catalogue = io::readDrives(kForms);
    REQUIRE(catalogue);
    const auto products = core::driveProducts(*catalogue);
    struct Wanted {
        std::vector<double> dimensions;
        std::array<double, 6> box;
    };
    const Wanted wanted[] = {
        {{344, 30, 80, 98.5, 50, 110, 136, 31.5, 145, 124}, {-72.5, -50, -314, 124, 104, 30}},
        {{1482, 250, 634, 368, 42.5, 442, 264, 600, 450, 550}, {-300, -442, -1232, 300, 275, 250}},
        {{614, 269, 110, 12.5, 4, 230, 281, 357, 344, 228}, {-172, -167, -601.5, 179, 403, 12.5}},
        {{537, 90, 168, 195, 125, 226, 236, 178, 250, 184}, {-118, -106, -447, 147, 278, 90}},
        {{512, 70, 169.5, 107, 12, 170, 86, 114, 112, 75, 183}, {-86, -86, -198.5, 426, 166.5, 70}},
        {{327, 137.5, 81, 130, 60, 71, 40, 100}, {-60, -63, -327, 253.5, 146, 11.5}},
        {{1017, 170, 347, 42, 270, 219, 368, 200, 185, 95, 55.7, 145}, {-200, -315, -347, 817, 194, 170}},
        {{323, 127, 3, 80, 114, 158, 177, 79, 160}, {-80, -79, -323, 116, 179, 3}}};
    REQUIRE(products.size() == std::size(wanted));
    const auto kernel = geom::createKernel();
    geom::DrawingBuilder builder(*kernel, load);
    std::string error;
    for (std::size_t at = 0; at < products.size(); ++at) {
        const core::DriveProduct& each = products[at];
        INFO(each.name);
        CHECK(each.shape.known());
        CHECK(each.shape.fore() == (at == 1 || at == 5 || at == 6));
        CHECK(each.shape.turned() == (at == 5));
        CHECK(each.shape.sideFeet() == (at == 3));
        const auto part = core::drivePart(each.shape, each.name);
        REQUIRE(part);
        const std::string file = (folder.path / (std::to_string(at) + ".ctrl3d")).string();
        REQUIRE(io::save(*part, file, error));
        const core::Document sheet = geom::driveDrawing(builder, file, each.shape);
        const auto all = values(sheet.drawing());
        for (const double value : wanted[at].dimensions) {
            INFO(value);
            CHECK(has(all, value));
        }
        CHECK(builder.draw(sheet.drawing(), 0).lost.empty());
        if (!kernel->isExact()) continue;
        const auto built = geom::buildModel(*kernel, *part);
        CHECK(built.errors.empty());
        CHECK(kernel->solids(built.shape) == 1);
        const auto mesh = kernel->tessellate(built.shape);
        REQUIRE_FALSE(mesh.positions.empty());
        double low[3] = {1e9, 1e9, 1e9}, high[3] = {-1e9, -1e9, -1e9};
        for (std::size_t i = 0; i + 2 < mesh.positions.size(); i += 3)
            for (std::size_t k = 0; k < 3; ++k) low[k] = std::min(low[k], double(mesh.positions[i + k])), high[k] = std::max(high[k], double(mesh.positions[i + k]));
        for (std::size_t k = 0; k < 3; ++k) {
            INFO(k);
            CHECK(low[k] == Approx(wanted[at].box[k]).margin(0.6));
            CHECK(high[k] == Approx(wanted[at].box[k + 3]).margin(0.6));
        }
    }
    // Threads that stand anywhere.
    const core::DriveShape apart = products[7].shape;
    REQUIRE(apart.holes() == 5);
    CHECK(apart.holeAt(1) == Approx(std::acos(-1.0) * 168.0 / 180.0));
    // No keyway under a shrink disc.
    CHECK(products[2].shape.keyWidth == 0.0);
    const auto one = core::driveProduct(*catalogue, "wall");
    REQUIRE(one);
    CHECK(one->motor == 4);
    CHECK(one->shape.sideFeet());
    CHECK_FALSE(core::driveProduct(*catalogue, "wal"));
}

TEST_CASE("A flange with eight holes", "[product][drawing]") {
    const Folder folder("ctrl3d_product_eight");
    const auto catalogue = io::readDrives(R"({"maker":"Maker","source":"s","motors":[{"name":"225 B5","type":"induction","rated_torque":238,"rated_speed":1485,"size":
        {"shaft":60,"shaft_length":140,"frame":443,"body_length":742,"flange_round":450,"flange_thickness":20,"pilot":350,"pilot_height":5,"bolt_circle":400,"hole":18,"hole_count":8}}]})");
    REQUIRE(catalogue);
    const core::DriveShape shape = catalogue->motors.at(0).shape;
    CHECK(shape.holes() == 8);
    CHECK(core::DriveShape{}.holes() == 4);
    const auto part = core::drivePart(shape, "225 B5");
    REQUIRE(part);
    int circles = 0;
    for (const core::Feature& feature : part->features())
        if (feature.sketch && feature.sketch->circles.size() == 8) {
            for (const auto& circle : feature.sketch->circles) {
                ++circles;
                CHECK(std::hypot(circle.center.x, circle.center.y) == Approx(200.0));
                CHECK(std::min(std::abs(circle.center.x), std::abs(circle.center.y)) == Approx(200.0 * std::sin(std::acos(-1.0) / 8.0)));
            }
        }
    CHECK(circles == 8);
    const auto kernel = geom::createKernel();
    geom::DrawingBuilder builder(*kernel, load);
    std::string error;
    const std::string file = (folder.path / "eight.ctrl3d").string();
    REQUIRE(io::save(*part, file, error));
    const core::Document sheet = geom::driveDrawing(builder, file, shape);
    bool said = false;
    for (const core::Annotation& each : sheet.drawing().sheets.at(0).annotations) said = said || each.prefix == "8\xC3\x97 ";
    CHECK(said);
    CHECK(builder.draw(sheet.drawing(), 0).lost.empty());
}

TEST_CASE("A geared motor is chosen by its output and takes no other gearbox", "[product]") {
    const auto catalogue = io::readDrives(kGeared);
    REQUIRE(catalogue);
    core::DriveNeed need;
    need.speed = 60.0, need.steadyTorque = 10.0, need.peakTorque = 12.0;
    const auto choices = core::driveChoices(need, *catalogue, 1.5);
    REQUIRE(choices.size() == 2);  // of the three ratios those that turn the least too fast
    for (const core::DriveChoice& each : choices) {
        CHECK(each.geared);
        CHECK(each.gearbox.empty());
        CHECK(each.motor != "G - 80 i=5");
        CHECK(each.motorSpeed == 60.0);
    }
    need.speed = 100.0;
    const auto faster = core::driveChoices(need, *catalogue, 1.5);
    REQUIRE(faster.size() == 2);
    CHECK(faster[0].ratio == (faster[0].motor == "G - 80 i=10" ? 10.0 : 5.0));
    need.steadyTorque = 100.0, need.peakTorque = 100.0;
    CHECK(core::driveChoices(need, *catalogue, 1.5).empty());
}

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

TEST_CASE("A maker's own model of a drive is unpacked, turned and drawn", "[product][drawing]") {
    const Folder folder("ctrl3d_product_model");
    const auto kernel = geom::createKernel();
    const core::DriveShape made = io::readDrives(kDrives)->motors.at(0).shape;
    std::string error;
    // As a maker has it: the shaft along +X. Written by this program, turned by a component of an import.
    const std::string step = (folder.path / "maker.step").string();
    if (kernel->isExact()) {
        const auto body = geom::buildModel(*kernel, *core::drivePart(made, "maker")).shape;
        REQUIRE(kernel->exportStep(kernel->transformed(body, core::Transform::rotation(0, 1, 0, std::acos(-1.0) / 2.0)), step));
    } else {
        std::ofstream(step) << "ISO-10303-21;";
    }
    core::DriveShape shape = made;
    shape.model = step, shape.modelTurn = {0.0, -90.0, 0.0};
    const std::string file = (folder.path / "shown.ctrl3d").string();
    const auto part = io::driveDocument(shape, "motor", file, &error);
    REQUIRE(part);
    CHECK(part->features().back().type == core::FeatureType::Import);
    CHECK(std::filesystem::exists(folder.path / "shown.step"));
    CHECK(part->properties().at("3D model") == "original");
    REQUIRE(io::save(*part, file, error));
    // A model that is not there: the part made by its dimensions; without those nothing, and why.
    core::DriveShape gone = made;
    gone.model = (folder.path / "none.step").string();
    const auto instead = io::driveDocument(gone, "motor", file, &error);
    REQUIRE(instead);
    CHECK(instead->features().size() > part->features().size());
    CHECK(instead->properties().at("3D model") == "generated");
    core::DriveShape nothing;
    nothing.model = gone.model;
    CHECK_FALSE(io::driveDocument(nothing, "motor", file, &error));
    CHECK(error.find("none.step") != std::string::npos);
    if (!kernel->isExact()) return;

    core::Document read;
    REQUIRE(io::load(file, read, error));
    const auto mesh = kernel->tessellate(geom::buildModel(*kernel, read).shape);
    double low[3] = {1e9, 1e9, 1e9}, high[3] = {-1e9, -1e9, -1e9};
    for (std::size_t i = 0; i + 2 < mesh.positions.size(); i += 3)
        for (std::size_t k = 0; k < 3; ++k) low[k] = std::min(low[k], double(mesh.positions[i + k])), high[k] = std::max(high[k], double(mesh.positions[i + k]));
    CHECK(high[2] == Approx(shape.shaftLength).margin(0.01));
    CHECK(low[2] == Approx(-shape.body).margin(0.01));
    geom::DrawingBuilder builder(*kernel, load);
    const core::Document sheet = geom::driveDrawing(builder, file, shape, {});
    CHECK(has(values(sheet.drawing()), 174.0));
    const auto picture = builder.draw(sheet.drawing(), 0);
    CHECK(picture.lost.empty());
    CHECK(picture.warnings.empty());
}

TEST_CASE("Dimensions hold on to a maker's model whose edges are broken", "[product][drawing]") {
    const auto kernel = geom::createKernel();
    if (!kernel->isExact()) return;
    const Folder folder("ctrl3d_product_broken");
    core::DriveShape shape = io::readDrives(kDrives)->motors.at(0).shape;
    std::string error;
    const std::string step = (folder.path / "maker.step").string(), file = (folder.path / "shown.ctrl3d").string();
    // The back of the model lies 0.1 mm nearer than the dimension sheet says, and its edges are broken.
    core::DriveShape real = shape;
    real.body -= 0.1;
    core::Document part = *core::drivePart(real, "maker");
    core::Feature broken;
    broken.type = core::FeatureType::Chamfer, broken.params["distance"] = 1.0;
    const auto whole = kernel->tessellate(geom::buildModel(*kernel, part).shape);
    for (std::size_t i = 0; i < whole.edges.size(); ++i) {
        const auto& line = whole.edges[i];
        bool back = line.size() >= 6;
        for (std::size_t k = 2; k < line.size(); k += 3) back = back && std::abs(line[k] + real.body) < 1e-3;
        if (back) broken.edges.push_back(static_cast<int>(i) + 1);
    }
    REQUIRE_FALSE(broken.edges.empty());
    part.addFeature(std::move(broken));
    const auto built = geom::buildModel(*kernel, part);
    REQUIRE(built.errors.empty());
    REQUIRE(kernel->exportStep(built.shape, step));
    shape.model = step;
    REQUIRE(io::save(*io::driveDocument(shape, "motor", file, &error), file, error));
    geom::DrawingBuilder builder(*kernel, load);
    const core::Document sheet = geom::driveDrawing(builder, file, shape, {});
    CHECK(builder.draw(sheet.drawing(), 0).lost.empty());
    // It still says what the dimension sheet does.
    const auto& all = sheet.drawing().sheets.at(0).annotations;
    CHECK(std::any_of(all.begin(), all.end(), [](const core::Annotation& each) { return each.kind == core::AnnotationKind::Horizontal && each.text == "174"; }));
}

TEST_CASE("A model stands once with the size that many products share", "[product]") {
    const auto catalogue = io::readDrives(R"({"maker":"Maker","source":"s","sizes":{"a":{"shaft":20,"shaft_length":40,"pilot":80,"body_length":300,"model_kind":"original","model":{"file":"models/a.stpz","turn":[90,0,0]}},
        "b":{"shaft":20,"shaft_length":40,"pilot":80,"body_length":300,"model_kind":"generated"}},"motors":[
        {"name":"G i=5","type":"geared","rated_torque":10,"rated_speed":280,"ratio":5,"forms":[{"name":"F1","size":"a"},{"name":"F2","size":"b"}]},
        {"name":"G i=10","type":"geared","rated_torque":20,"rated_speed":140,"ratio":10,"forms":[{"name":"F1","size":"a"},{"name":"F2","size":"b","model":{"file":"models/own.step"}}]}]})");
    REQUIRE(catalogue);
    const auto products = core::driveProducts(*catalogue);
    REQUIRE(products.size() == 4);
    CHECK(products[0].shape.original());
    CHECK(products[0].shape.model == "models/a.stpz");
    CHECK(products[2].shape.modelTurn[0] == 90.0);
    CHECK_FALSE(products[1].shape.original());
    CHECK(products[3].shape.model == "models/own.step");
}

TEST_CASE("A STEP file is read again when it has changed", "[product]") {
    const Folder folder("ctrl3d_product_again");
    const auto kernel = geom::createKernel();
    if (!kernel->isExact()) return;
    const std::string step = (folder.path / "part.step").string();
    const auto high = [&] {
        double out = -1e9;
        const auto mesh = kernel->tessellate(kernel->importStep(step));
        for (std::size_t i = 2; i < mesh.positions.size(); i += 3) out = std::max(out, double(mesh.positions[i]));
        return out;
    };
    auto shape = io::readDrives(kDrives)->motors.at(0).shape;
    REQUIRE(kernel->exportStep(geom::buildModel(*kernel, *core::drivePart(shape, "a")).shape, step));
    CHECK(high() == Approx(40.0).margin(0.01));
    shape.shaftLength = 123.0;
    REQUIRE(kernel->exportStep(geom::buildModel(*kernel, *core::drivePart(shape, "b")).shape, step));
    fs::last_write_time(step, fs::last_write_time(step) + std::chrono::seconds(2));
    CHECK(high() == Approx(123.0).margin(0.01));
}

TEST_CASE("Packed models are unpacked only when they are whole", "[product]") {
    // gzip of "ISO-10303-21;" as Python's gzip writes it.
    const unsigned char packed[] = {31, 139, 8, 0, 0, 0, 0, 0, 2, 255, 243, 12, 246, 215, 53, 52, 48, 54, 48, 214, 53, 50, 180, 6, 0, 39, 101, 140, 68, 13, 0, 0, 0};
    const std::string bytes(reinterpret_cast<const char*>(packed), sizeof packed);
    CHECK(io::unpackGzip(bytes) == "ISO-10303-21;");
    CHECK_FALSE(io::unpackGzip(bytes.substr(0, bytes.size() - 6)));
    CHECK_FALSE(io::unpackGzip("ISO-10303-21;"));
    CHECK_FALSE(io::unpackGzip(""));
    // The name of a model stays in its package.
    const auto read = [](const std::string& file) { return io::readDrives(R"({"motors":[{"name":"M","rated_torque":1,"size":{"shaft":10},"model":{"file":")" + file + R"(","turn":[0,-90,180],"shift":[1,2,3]}}]})")->motors.at(0).shape; };
    CHECK(read("models/a.stpz").model == "models/a.stpz");
    CHECK(read("models/a.stpz").modelTurn == std::array<double, 3>{0.0, -90.0, 180.0});
    CHECK(read("models/a.stpz").modelShift == std::array<double, 3>{1.0, 2.0, 3.0});
    CHECK(read("../a.stpz").model.empty());
    CHECK(read("/etc/a").model.empty());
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
