#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>

#include "ctrl3d/core/BeltDrive.h"
#include "ctrl3d/core/CableCarrier.h"
#include "ctrl3d/core/ChainDrive.h"
#include "ctrl3d/core/LiftChain.h"
#include "ctrl3d/core/History.h"
#include "ctrl3d/geom/GearShape.h"
#include "ctrl3d/geom/Kernel.h"
#include "ctrl3d/io/ChainFiles.h"
#include "ctrl3d/io/DocumentFile.h"

using namespace ctrl3d;
using namespace ctrl3d::core;
using namespace ctrl3d::core::chain;
using Catch::Approx;

namespace {

constexpr double kPi = 3.14159265358979323846;

Layout two(int z1, int z2, double centre) {
    Layout l;
    l.chain = "08B";
    Wheel a, b;
    a.teeth = z1, b.teeth = z2, b.x = centre;
    l.wheels = {a, b};
    return l;
}

// Where a component's own point is.
std::array<double, 3> at(const std::vector<Component>& all, ComponentId id, std::array<double, 3> p) {
    for (const Component& c : all)
        if (c.id == id) return c.placement.apply(p);
    return {};
}

// Every pin on a sprocket's arc lies in one of its tooth spaces, on its pitch circle.
void checkPins(const Built& built, const std::vector<Component>& all, const Fitted& f, double pitch) {
    const Runner& r = built.joints.front().runners.front();
    for (std::size_t w = 0; w < f.layout.wheels.size(); ++w) {
        const Wheel& wheel = f.layout.wheels[w];
        if (wheel.teeth <= 0) continue;
        const double radius = pitch / std::sin(kPi / wheel.teeth) / 2.0;
        const auto space = at(all, built.components[w].id, {1.0, 0.0, 0.0});
        const auto middle = at(all, built.components[w].id, {0.0, 0.0, 0.0});
        const double turned = std::atan2(space[1] - middle[1], space[0] - middle[0]);
        int on = 0;
        for (const Runner::Mark& m : r.marks) {
            const auto pin = at(all, m.component, {0.0, 0.0, 0.0});
            const double dx = pin[0] - middle[0], dy = pin[1] - middle[1];
            if (std::abs(std::hypot(dx, dy) - radius) > 1e-6) continue;
            const double off = std::remainder(std::atan2(dy, dx) - turned, 2.0 * kPi / wheel.teeth);
            if (std::abs(off) > 1e-6) continue;
            ++on;
        }
        CHECK(on >= f.engaged[w] - 1);
    }
}

}  // namespace

TEST_CASE("Chains of ISO 606: the table holds together", "[chain]") {
    REQUIRE(sizes().size() == 27);
    for (const Size& s : sizes()) {
        INFO(s.name);
        CHECK(s.roller < s.pitch);
        CHECK(s.pin < s.roller);
        CHECK(s.inner + 2.0 * s.innerThick <= s.over + 0.06);
        CHECK(s.over < s.width[0]);
        CHECK(s.width[1] - s.width[0] == Approx(s.transverse).margin(0.35));
        CHECK(s.width[2] - s.width[1] == Approx(s.transverse).margin(0.35));
        CHECK(s.strength[1] > 1.6 * s.strength[0]);
        CHECK(s.plate < 1.02 * s.pitch);
    }
    CHECK(findSize("10B-2") == findSize("10B"));
    CHECK(findSize("11B") == nullptr);
}

TEST_CASE("A sprocket's teeth by ISO 606", "[chain]") {
    Sprocket s;
    s.chain = "08B", s.teeth = 20;
    const SprocketGeometry g = geometry(s);
    CHECK(g.problems.empty());
    CHECK(g.pitchDiameter == Approx(81.184).margin(0.001));
    CHECK(g.root == Approx(81.184 - 8.51).margin(0.001));
    CHECK(g.overPins == Approx(81.184 + 8.51).margin(0.001));
    CHECK(g.tip > g.tipLow - 1e-6);
    CHECK(g.tip < g.tipHigh + 1e-6);
    CHECK(g.tooth == Approx(0.93 * 7.75));
    // The outline: closed arcs, inside the tip and outside the root.
    for (const int z : {9, 11, 17, 25, 57, 114}) {
        s.teeth = z;
        const Loop loop = toothLoop(s);
        const SprocketGeometry each = geometry(s);
        REQUIRE(loop.points.size() == static_cast<std::size_t>(4 * z));
        double least = 1e9, most = 0.0;
        for (std::size_t i = 0; i < loop.points.size(); ++i) {
            const Point2 &a = loop.points[i], &b = loop.points[(i + 1) % loop.points.size()];
            REQUIRE(loop.edges[i].isArc);
            const Point2& c = loop.edges[i].center;
            CHECK(std::hypot(a.x - c.x, a.y - c.y) == Approx(std::hypot(b.x - c.x, b.y - c.y)).margin(1e-9));
            most = std::max(most, std::hypot(a.x, a.y)), least = std::min(least, std::hypot(a.x, a.y));
        }
        CHECK(most == Approx(each.tip / 2.0));
        CHECK(least > each.root / 2.0);
    }
    s.body.bore = 70.0, s.teeth = 20;
    CHECK_FALSE(problem(s).empty());
    s.body.bore = 0.0, s.body.bush = "9999";
    CHECK_FALSE(problem(s).empty());
    // Its numbers there and back.
    s.body = {}, s.body.bore = 25.0, s.body.shaft = gear::Shaft::Keyway, s.body.holes = 4, s.strands = 2, s.chain = "16A";
    CHECK(sprocketOf(paramsOf(s)) == s);
}

TEST_CASE("The number of links and the exact centre distance", "[chain]") {
    // By ISO 606's own formula: X = 2a/p + (z1+z2)/2 + ((z2-z1)/2pi)^2 p/a, near enough to compare.
    const Fitted f = fit(two(19, 57, 500.0));
    REQUIRE(f.problems.empty());
    const double p = 12.7, a = f.layout.wheels[1].x;
    const double links = 2.0 * a / p + 38.0 + std::pow(38.0 / (2.0 * kPi), 2) * p / a;
    CHECK(links == Approx(f.layout.links).margin(0.05));
    CHECK(f.layout.links % 2 == 0);
    CHECK(runnerLength(f.runner) == Approx(f.layout.links * p).margin(1e-6));
    CHECK(std::abs(a - 500.0) < p);
    CHECK(f.ratios[1] == Approx(19.0 / 57.0));
    // Equal sprockets: the distance is exact without any formula.
    Layout same = two(20, 20, 300.0);
    same.links = 80;
    CHECK(fit(same).layout.wheels[1].x == Approx((80 - 20) / 2.0 * p));
    // Too few links for these wheels.
    same.links = 18;
    CHECK_FALSE(fit(same).problems.empty());
}

TEST_CASE("Every pin lies in a tooth space, at any angle", "[chain]") {
    Layout l = two(17, 31, 420.0);
    Wheel idler, back;
    idler.teeth = 13, idler.x = 200.0, idler.y = 140.0;
    back.teeth = 11, back.x = 90.0, back.y = 40.0, back.outside = true;
    l.wheels.push_back(idler), l.wheels.push_back(back);
    l.adjust = 1, l.alongX = 1.0, l.alongY = 0.2;
    const Fitted f = fit(l);
    REQUIRE(f.problems.empty());
    CHECK(f.ratios[2] == Approx(17.0 / 13.0));
    CHECK(f.ratios[3] == Approx(-17.0 / 11.0));
    BuildOptions o;
    o.at = Transform::translation(10.0, 20.0, 30.0);
    const Built built = build(f, o);
    REQUIRE(built.error.empty());
    CHECK(built.components.size() == static_cast<std::size_t>(4 + 1 + f.layout.links));
    CHECK(built.joints.size() == 4);
    Document set(DocumentType::Assembly, "drive");
    REQUIRE(set.setAssembly(built.components, {}));
    REQUIRE(set.setJoints(built.joints));
    for (const double angle : {0.0, 7.3, 123.4, 1000.0, -55.0}) {
        INFO(angle);
        std::vector<Joint> joints = set.joints();
        driveJoint(joints, joints.front().id, angle);
        REQUIRE(set.setJoints(joints));
        checkPins(built, set.components(), f, 12.7);
        // Neighbouring links hold on to each other (where the chain runs onto a wheel its path is no polygon).
        const auto& marks = built.joints.front().runners.front().marks;
        for (std::size_t i = 0; i < marks.size(); ++i) {
            const auto end = at(set.components(), marks[i].component, {12.7, 0.0, 0.0});
            const auto begin = at(set.components(), marks[(i + 1) % marks.size()].component, {0.0, 0.0, 0.0});
            CHECK(std::hypot(end[0] - begin[0], end[1] - begin[1], end[2] - begin[2]) < 0.005 * 12.7);
        }
    }
    // Links and sprockets are made to touch; the frame and a stranger are not.
    const ComponentId first = built.components.front().id, link = built.components.back().id;
    CHECK(fittedByJoints(built.joints, first, link));
    CHECK(fittedByJoints(built.joints, link - 1, link));
    CHECK_FALSE(fittedByJoints(built.joints, link, 100000));
}

TEST_CASE("A chain led round wheels that stand in an assembly", "[chain]") {
    const auto wheel = [](int z, double x, double y, ComponentId id) {
        Sprocket s;
        s.teeth = z;
        Standing out;
        out.properties = wheelProperties(paramsOf(s));
        out.component.id = id, out.component.name = "Sprocket " + std::to_string(id);
        out.component.placement = Transform::rotation(1.0, 0.0, 0.0, kPi / 2.0) * Transform::translation(x, y, 5.0) * Transform::rotation(0.0, 0.0, 1.0, 0.3 * static_cast<double>(id));
        return out;
    };
    std::vector<Standing> wheels = {wheel(15, 0.0, 0.0, 1), wheel(30, 0.0, 300.0, 2), wheel(12, 60.0, 150.0, 3)};
    // One turned over: its other face to the front.
    wheels[1].component.placement = wheels[1].component.placement * Transform::translation(0.0, 0.0, 0.93 * 7.75) * Transform::rotation(1.0, 0.0, 0.0, kPi);
    Found found = layoutOf(wheels);
    REQUIRE(found.error.empty());
    REQUIRE(found.order.size() == 3);
    CHECK(found.order.front() == 0);
    found.layout.adjust = static_cast<int>(std::find(found.order.begin(), found.order.end(), 1u) - found.order.begin());
    found.layout.alongX = found.layout.alongY = 0.0;
    const Fitted f = fit(found.layout);
    REQUIRE(f.problems.empty());
    Component base;
    base.id = 9, base.name = "Base", base.fixed = true;
    std::vector<Component> components{base};
    for (const Standing& s : wheels) components.push_back(s.component);
    // The second wheel has a joint already, the other way round and not at 0.
    Joint had = makeJoint(Joint::Type::Revolute, base, components[2], components[2].placement.apply({0.0, 0.0, 0.0}), {0.0, 1.0, 0.0});
    had.id = 4, had.name = "Shaft", had.low = -1e6, had.high = 1e6;
    BuildOptions o;
    o.at = found.frame, o.frame = false, o.base = base, o.components = 9, o.joints = 4;
    for (const std::size_t i : found.order) o.standing.push_back(wheels[i].component);
    o.existing = {had}, o.others = components;
    const Built built = build(f, o);
    REQUIRE(built.error.empty());
    CHECK(built.changed.size() == 1);
    CHECK(built.joints.size() == 2);
    std::vector<Joint> joints{had};
    std::vector<Component> all = components;
    merge(built, all, joints);
    Document set(DocumentType::Assembly, "machine");
    REQUIRE(set.setAssembly(components, {}));
    History history;
    REQUIRE(history.execute(set, std::make_unique<SetMechanismCommand>(all, joints)));
    CHECK(set.joints().size() == 3);
    // Nothing jumped when the joints were set.
    for (const Component& stood : built.stood) {
        const Component* now = set.findComponent(stood.id);
        REQUIRE(now);
        for (int i = 0; i < 12; ++i) CHECK(now->placement.m[static_cast<std::size_t>(i)] == Approx(stood.placement.m[static_cast<std::size_t>(i)]).margin(1e-9));
    }
    // Turned, the pins stay in the tooth spaces of the turned-over wheel too.
    joints = set.joints();
    driveJoint(joints, built.joints.front().id, 47.0);
    REQUIRE(set.setJoints(joints));
    const Transform in = found.frame.inverse();
    const auto local = [&](ComponentId id, std::array<double, 3> p) { return in.apply(set.findComponent(id)->placement.apply(p)); };
    const auto middle = local(2, {0.0, 0.0, 0.0}), space = local(2, {1.0, 0.0, 0.0});
    int on = 0;
    for (const auto& m : built.joints.front().runners.front().marks) {
        const auto pin = local(m.component, {0.0, 0.0, 0.0});
        const double dx = pin[0] - middle[0], dy = pin[1] - middle[1];
        if (std::abs(std::hypot(dx, dy) - 12.7 / std::sin(kPi / 30.0) / 2.0) > 1e-6) continue;
        if (std::abs(std::remainder(std::atan2(dy, dx) - std::atan2(space[1] - middle[1], space[0] - middle[0]), 2.0 * kPi / 30.0)) < 1e-6) ++on;
    }
    CHECK(on > 10);
    history.undo(set);
    CHECK(set.components().size() == 4);
    CHECK(set.joints().empty());
}

TEST_CASE("A chain drive worked out", "[chain]") {
    Drive d;
    d.power = 5.48 * 0.7457, d.speed = 1000.0, d.ratio = 1.0, d.teeth = 17, d.chain = "08A", d.strands = 1, d.application = 1.0;
    // The American chain tables give 5.5 hp for an ANSI 40 chain on 17 teeth at 1000 rpm.
    CHECK(rate(d).power == Approx(4.09).margin(0.05));
    d = {};
    d.power = 5.5, d.speed = 960.0, d.ratio = 3.0, d.application = 1.4;
    const Rating r = rate(d);
    CHECK(r.ok());
    CHECK(r.strands == 1);
    CHECK(r.teeth == 19);
    CHECK(r.driven == 57);
    CHECK(r.velocity == Approx(19 * findSize(r.chain)->pitch * 960.0 / 60000.0));
    CHECK(r.pull == Approx(5500.0 / r.velocity));
    CHECK(r.use <= 1.0);
    CHECK(r.wrap > 120.0);
    // A lighter one of the same kind would not do.
    for (const Size& s : sizes()) {
        if (s.american() || s.mass[0] >= findSize(r.chain)->mass[0]) continue;
        d.chain = s.name, d.strands = 1;
        CHECK_FALSE(rate(d).ok());
    }
    // One that speeds up: the small sprocket is the driven one.
    d = {};
    d.ratio = 0.5;
    const Rating fast = rate(d);
    CHECK(fast.driven == 19);
    CHECK(fast.teeth == 38);
}

TEST_CASE("Sprockets, bushes and links as solids", "[chain]") {
    const auto kernel = geom::createKernel();
    if (!kernel->isExact()) return;
    const auto solid = [&](const Sprocket& s) {
        std::string error;
        const geom::Shape shape = geom::wheelSolid(*kernel, wheelForm(paramsOf(s)), &error);
        INFO(designation(s) << ": " << error);
        REQUIRE_FALSE(shape.isNull());
        CHECK(kernel->solids(shape) == 1);
        const auto box = kernel->boundingBox(shape);
        REQUIRE(box);
        return std::make_pair(kernel->volume(shape), *box);
    };
    Sprocket s;
    s.teeth = 19, s.body.hub = gear::Hub::None;
    const auto [volume, box] = solid(s);
    const SprocketGeometry g = geometry(s);
    CHECK(volume < kPi / 4.0 * g.tip * g.tip * g.all);
    CHECK(volume > kPi / 4.0 * g.root * g.root * g.all * 0.98);
    CHECK(box[5] - box[2] == Approx(g.all).margin(0.01));
    s.body.hub = gear::Hub::Front, s.body.bore = 20.0, s.body.shaft = gear::Shaft::Keyway, s.body.setScrew = 5.0;
    CHECK(solid(s).second[5] == Approx(g.all + geometry(s).frontHub).margin(0.01));
    s = {}, s.chain = "16B", s.strands = 3, s.teeth = 38, s.body.bush = "2517", s.body.holes = 6;
    solid(s);
    s = {}, s.chain = "05B", s.teeth = 8, s.body.hub = gear::Hub::None;
    solid(s);
    std::string error;
    CHECK_FALSE(geom::wheelSolid(*kernel, wheelForm({{"wheel", 3}, {"bush", 2012}, {"bore", 40}}), &error).isNull());
}

TEST_CASE("A chain drive saved and read back", "[chain]") {
    const auto dir = std::filesystem::temp_directory_path() / "ctrl3d_chain";
    std::filesystem::remove_all(dir);
    const Fitted f = fit(two(15, 23, 200.0));
    std::string error;
    for (const bool links : {true, false}) {
        BuildOptions o;
        o.links = links;
        const Built built = build(f, o);
        const std::string file = (dir / (links ? "links.ctrl3dasm" : "band.ctrl3dasm")).string();
        const auto files = io::saveChainDrive(built, (dir / "parts").string(), file, error);
        INFO(error);
        REQUIRE(files.size() == built.files.size() + 1);
        Document back;
        REQUIRE(io::load(file, back, error));
        CHECK(back.joints().size() == 2);
        CHECK(back.joints().front().runners == built.joints.front().runners);
        CHECK(back.poses().size() == 2);
        CHECK(back.components().size() == built.components.size());
    }
    Document part;
    REQUIRE(io::load((dir / "parts" / "Sprocket_08B-1_z15.ctrl3d").string(), part, error));
    CHECK(part.properties().at("Teeth") == "15");
    std::filesystem::remove_all(dir);
}

TEST_CASE("Timing and V-belts led round their pulleys", "[chain]") {
    namespace bt = ctrl3d::core::belt;
    for (const bt::Timing& t : bt::timings()) {
        INFO(t.name);
        CHECK(t.tooth + t.line < t.height);
        CHECK(t.root < t.grooveWidth);
        CHECK(t.tooth <= t.grooveDepth);
        CHECK(t.grooveWidth < t.pitch);
    }
    bt::Layout l;
    l.belt = "HTD 8M", l.width = 20.0;
    Wheel a, b, roller;
    a.teeth = 28, b.teeth = 56, b.x = 300.0, roller.diameter = 60.0, roller.x = 140.0, roller.y = 45.0, roller.outside = true;
    l.wheels = {a, b, roller};
    const bt::Fitted f = bt::fit(l);
    REQUIRE(f.problems.empty());
    CHECK(std::abs(std::remainder(f.length, 8.0)) < 1e-6);
    CHECK(runnerLength(f.runner) == Approx(f.length).margin(1e-6));
    CHECK(f.ratios[1] == Approx(0.5));
    CHECK(f.ratios[2] < 0.0);
    // A tooth on a pulley lies in a space, turned too.
    const Built built = bt::build(f);
    REQUIRE(built.error.empty());
    Document set(DocumentType::Assembly, "belt");
    REQUIRE(set.setAssembly(built.components, {}));
    std::vector<Joint> joints = built.joints;
    driveJoint(joints, joints.front().id, 77.0);
    REQUIRE(set.setJoints(joints));
    for (std::size_t w = 0; w < 2; ++w) {
        const auto middle = at(set.components(), built.components[w].id, {0, 0, 0}), space = at(set.components(), built.components[w].id, {1, 0, 0});
        int on = 0;
        for (const auto& m : built.joints.front().runners.front().marks) {
            const auto p = at(set.components(), m.component, {0, 0, 0});
            const double dx = p[0] - middle[0], dy = p[1] - middle[1];
            if (std::abs(std::hypot(dx, dy) - f.runner.wheels[w].radius) > 1e-6) continue;
            CHECK(std::abs(std::remainder(std::atan2(dy, dx) - std::atan2(space[1] - middle[1], space[0] - middle[0]), 2.0 * kPi / f.layout.wheels[w].teeth)) < 1e-6);
            ++on;
        }
        CHECK(on >= f.engaged[w] - 1);
    }
    // An open V-belt's length by the usual formula.
    bt::Layout v;
    v.belt = "SPA";
    Wheel c, d;
    c.diameter = 125.0, d.diameter = 280.0, d.x = 420.0;
    v.wheels = {c, d}, v.length = 1500.0;
    const bt::Fitted g = bt::fit(v);
    REQUIRE(g.problems.empty());
    const double x = g.layout.wheels[1].x;
    CHECK(2.0 * x + kPi / 2.0 * 405.0 + 155.0 * 155.0 / (4.0 * x) == Approx(1500.0).margin(0.5));
}

TEST_CASE("Belt drives worked out", "[chain]") {
    namespace bt = ctrl3d::core::belt;
    bt::Drive d;
    d.power = 1.5, d.family = "HTD";
    const bt::Rating r = bt::rate(d);
    CHECK(r.ok());
    CHECK(r.use <= 1.0);
    CHECK(r.pull == Approx(1500.0 / r.velocity));
    d.power = 3.0;
    CHECK(bt::rate(d).width * bt::rate(d).diameter1 >= r.width * r.diameter1);
    d = {}, d.timing = false, d.power = 7.5, d.family = "narrow", d.hours = 20000.0;
    const bt::Rating v = bt::rate(d);
    CHECK(v.ok());
    CHECK(v.life >= 20000.0);
    CHECK(v.tight - v.slack == Approx(v.pull * d.application));
    CHECK(v.ratio == Approx(2.0).margin(0.1));
}

TEST_CASE("Pulleys and belts as solids", "[chain]") {
    namespace bt = ctrl3d::core::belt;
    const auto kernel = geom::createKernel();
    if (!kernel->isExact()) return;
    std::vector<bt::Pulley> pulleys;
    for (const bt::Timing& t : bt::timings()) {
        bt::Pulley p;
        p.belt = t.name, p.width = t.widths.front(), p.teeth = t.least + 8, p.body.hub = gear::Hub::None;
        pulleys.push_back(p);
    }
    for (const bt::Vee& v : bt::vees()) {
        bt::Pulley p;
        p.belt = v.name, p.diameter = v.least * 1.5, p.belts = 2, p.body.bore = 20.0;
        pulleys.push_back(p);
    }
    for (const bt::Pulley& p : pulleys) {
        std::string error;
        const geom::Shape shape = geom::wheelSolid(*kernel, wheelForm(bt::paramsOf(p)), &error);
        INFO(bt::designation(p) << ": " << error);
        REQUIRE_FALSE(shape.isNull());
        CHECK(kernel->solids(shape) == 1);
        CHECK(bt::pulleyOf(bt::paramsOf(p)) == p);
    }
}

TEST_CASE("Conveyor chains, lifting chains", "[chain]") {
    const Size* m56 = findSize("M56-F-100");
    REQUIRE(m56);
    CHECK(m56->roller == 42.0);
    CHECK(findSize("M56-F-40") == nullptr);
    CHECK(findSize("M57-P-100") == nullptr);
    Sprocket s;
    s.chain = "M56-P-100", s.teeth = 8;
    CHECK(problem(s).empty());
    CHECK(sprocketOf(paramsOf(s)) == s);
    Conveyor c;
    c.length = 10000.0, c.load = 100.0, c.friction = 0.1, c.carried = 0.0;
    const ConveyorRating flat = rate(c);
    CHECK(flat.ok());
    CHECK(flat.pull == Approx(1.1 * 9.80665 * (100.0 + 4.0 * flat.mass) * 10.0 * 0.1).margin(0.1));
    c.rise = 3000.0;
    CHECK(rate(c).power > flat.power);
    namespace lf = ctrl3d::core::lift;
    CHECK(lf::findLeaf("BL644") == lf::findLeaf("LH1244"));
    lf::Lift l;
    l.load = 20000.0;
    const lf::Rating r = lf::rate(l);
    CHECK(r.ok());
    CHECK(r.safety >= 5.0);
    const Built built = lf::build(l);
    REQUIRE(built.error.empty());
    Document set(DocumentType::Assembly, "lift");
    REQUIRE(set.setAssembly(built.components, {}));
    std::vector<Joint> joints = built.joints;
    const auto& marks = joints.front().runners.front().marks;
    const double before = at(built.components, marks.back().component, {0, 0, 0})[1];
    joints.front().value = 90.0;
    REQUIRE(set.setJoints(joints));
    const double after = at(set.components(), marks.back().component, {0, 0, 0})[1];
    CHECK(before - after == Approx(90.0 * joints.front().runners.front().scale));
}

TEST_CASE("Gall chains lift over a sprocket", "[chain]") {
    namespace lf = ctrl3d::core::lift;
    REQUIRE(gallSizes().size() == 16);
    for (const Size& each : gallSizes()) {
        INFO(each.name);
        CHECK(findSize(each.name) == &each);
        // All plates between the shoulders and the ends of the pins, rather light than heavier than the table.
        CHECK(each.inner + 2.0 * each.gall * each.innerThick * 1.02 < each.width[0]);
        const double plates = each.gall * (each.pitch * each.plate + kPi / 4.0 * each.plate * each.plate - kPi / 2.0 * each.pin * each.pin) * each.innerThick;
        const double pin = kPi / 4.0 * (each.roller * each.roller * each.inner + each.pin * each.pin * (each.width[0] - each.inner));
        CHECK((plates + pin) * 7.85e-3 / each.pitch == Approx(each.mass[0]).epsilon(0.2));
        Sprocket s;
        s.chain = each.name, s.teeth = 12;
        CHECK(problem(s).empty());
        CHECK(sprocketOf(paramsOf(s)) == s);
    }
    CHECK(findSize("GK50") == findSize("GK-50"));
    CHECK(findSize("GK-51") == nullptr);
    CHECK(findSize("GK-50")->bearing(1) == Approx(324.0));  // DIN 8150: 3.24 cm2
    Drive drive;
    drive.chain = "GK-50";
    CHECK_FALSE(rate(drive).ok());
    lf::Lift l;
    l.gall = true, l.load = 20000.0;
    const lf::Rating r = lf::rate(l);
    REQUIRE(r.ok());
    CHECK(r.chain == "GK-45");
    const Built built = lf::build(l);
    REQUIRE(built.error.empty());
    // Every pin on the sprocket lies in a tooth space.
    const Joint& joint = built.joints.front();
    const auto wheel = std::find_if(built.components.begin(), built.components.end(), [&](const Component& c) { return c.id == joint.moving; });
    REQUIRE(wheel != built.components.end());
    int seated = 0;
    for (const auto& mark : joint.runners.front().marks) {
        const auto link = std::find_if(built.components.begin(), built.components.end(), [&](const Component& c) { return c.id == mark.component; });
        REQUIRE(link != built.components.end());
        const Transform in = wheel->placement.inverse() * link->placement;
        if (std::abs(std::hypot(in.m[3], in.m[7]) - r.sheave / 2.0) > 1e-6 || link->placement.m[7] < 0.0) continue;
        ++seated;
        CHECK(std::remainder(std::atan2(in.m[7], in.m[3]) * 180.0 / kPi, 360.0 / r.teeth) == Approx(0.0).margin(1e-6));
    }
    CHECK(seated >= r.teeth / 2 - 1);
    // Round two sprockets it closes with an even number of links only.
    Layout loop;
    loop.chain = "GK-30", loop.wheels.resize(2), loop.wheels[0].teeth = 10, loop.wheels[1].teeth = 15, loop.wheels[1].x = 500.0;
    CHECK(fit(loop).problems.empty());
    loop.links = 47;
    CHECK_FALSE(fit(loop).problems.empty());
}

TEST_CASE("A cable carrier rolls with its axis", "[chain]") {
    namespace cr = ctrl3d::core::carrier;
    cr::Need n;
    n.stroke = 1200.0, n.cables = {{12.0, 0.2, 3, 0.0}, {8.0, 0.1, 2, 0.0}};
    const cr::Design d = cr::design(n);
    REQUIRE(d.ok());
    CHECK(d.radius >= 120.0);
    CHECK(d.length >= 600.0 + kPi * d.radius);
    for (const bool under : {false, true}) {
        cr::Options o;
        o.under = under;
        const Built built = cr::build(n, o);
        REQUIRE(built.error.empty());
        Document set(DocumentType::Assembly, "carrier");
        REQUIRE(set.setAssembly(built.components, {}));
        for (const double value : {0.0, 333.0, 1200.0}) {
            std::vector<Joint> joints = built.joints;
            joints.front().value = value;
            REQUIRE(set.setJoints(joints));
            // The last link ends at the moving bracket, the first begins at the fixed one.
            const auto& marks = joints.front().runners.front().marks;
            const auto end = at(set.components(), marks.back().component, {cr::findSize(d.size)->pitch, 0, 0}), held = at(set.components(), built.components[1].id, {0, 0, 0});
            CHECK(std::hypot(end[0] - held[0], end[1] - held[1], end[2] - held[2]) < 1e-6);
            const auto begin = at(set.components(), marks.front().component, {0, 0, 0});
            CHECK(std::hypot(begin[0], begin[1], begin[2]) < 1e-9);
        }
    }
    // On a machine's own axis, along Z with up along X, not at its 0.
    Component bed, table;
    bed.id = 1, bed.name = "Bed", table.id = 2, table.name = "Table", table.placement = Transform::translation(5.0, 50.0, 200.0);
    Joint axis = makeJoint(Joint::Type::Prismatic, bed, table, {0, 0, 0}, {0, 0, 1});
    axis.id = 1, axis.name = "Z", axis.low = -100.0, axis.high = 1100.0;
    Document machine(DocumentType::Assembly, "machine");
    REQUIRE(machine.setAssembly({bed, table}, {}));
    REQUIRE(machine.setJoints({axis}));
    cr::Options o;
    o.joint = machine.joints().front(), o.up = {1.0, 0.0, 0.0}, o.at = {5.0, 80.0, 200.0};
    o.base.components = 2, o.base.joints = 1, o.base.others = machine.components();
    const Built built = cr::build(n, o);
    REQUIRE(built.error.empty());
    auto components = machine.components();
    auto joints = machine.joints();
    merge(built, components, joints);
    joints.front().value = 700.0;
    REQUIRE(machine.setAssembly(components, {}));
    REQUIRE(machine.setJoints(joints));
    const auto held = at(machine.components(), built.components[1].id, {0, 0, 0});
    CHECK(held[0] == Approx(5.0));
    CHECK(held[1] == Approx(80.0));
    CHECK(held[2] == Approx(900.0));
    const auto end = at(machine.components(), machine.joints().front().runners.front().marks.back().component, {cr::findSize(d.size)->pitch, 0, 0});
    CHECK(std::hypot(end[0] - held[0], end[1] - held[1], end[2] - held[2]) < 1e-6);
}
