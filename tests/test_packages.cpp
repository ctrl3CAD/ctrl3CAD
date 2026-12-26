#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <fstream>
#include <map>
#include <nlohmann/json.hpp>
#include <string>

#include "ctrl3d/core/DriveSizing.h"
#include "ctrl3d/io/Packages.h"

using namespace ctrl3d;
using Catch::Approx;
using nlohmann::json;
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
std::string read(const fs::path& path) {
    std::ifstream in(path, std::ios::binary);
    return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}
json words(const std::string& id, const std::string& version) {
    return {{"id", id}, {"name", "KR 6 R900"}, {"category", "robots"}, {"kind", "robot"}, {"maker", "Stäubli"}, {"version", version}, {"summary", "a small arm"}, {"licence", "MIT"}, {"source", "https://example.org"},
            {"facts", {{{"name", "Payload"}, {"value", 6}, {"unit", "kg"}}, {{"name", "Speed"}, {"value", "2 to 5"}, {"unit", "rpm"}}}}};
}
// A package of these files as the index has it.
json indexed(json package, const std::map<std::string, std::string>& files) {
    for (const auto& [path, bytes] : files) package["files"].push_back({{"path", path}, {"size", bytes.size()}, {"sha256", io::sha256(bytes)}});
    return package;
}
std::string index(const json& packages, int format = 1) { return json{{"format", format}, {"updated", "2026-12-26"}, {"packages", packages}}.dump(); }

}  // namespace

TEST_CASE("SHA-256 of known texts", "[packages]") {
    CHECK(io::sha256("") == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    CHECK(io::sha256("abc") == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    CHECK(io::sha256("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq") == "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
    CHECK(io::sha256(std::string(1000000, 'a')) == "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
}

TEST_CASE("The index of the library: what it lists, and what is left out", "[packages]") {
    std::string error;
    CHECK_FALSE(io::readPackageIndex("no json", &error));
    CHECK_FALSE(io::readPackageIndex("{}", &error));
    CHECK_FALSE(io::readPackageIndex(index(json::array(), 99), &error));
    CHECK(error == "the library is made for a newer version of the program");
    const std::map<std::string, std::string> files = {{"package.json", "{}"}, {"sub/link 1.stl", "abc"}};
    json bad = json::array();
    for (const char* path : {"../out.txt", "/etc/passwd", "a/../../b", "C:/x", "a\\b", "", ".hidden", "a//b", "a/.", "end."}) {
        json one = words("bad" + std::to_string(bad.size()), "1.0.0");
        one["files"] = {{{"path", path}, {"size", 1}, {"sha256", io::sha256("a")}}};
        bad.push_back(one);
    }
    json sum = words("sum", "1.0.0"), name = indexed(words("../up", "1.0.0"), files), none = words("none", "1.0.0"), huge = words("huge", "1.0.0"), twice = indexed(words("same", "1.0.0"), files);
    sum["files"] = {{{"path", "a"}, {"size", 1}, {"sha256", "abc"}}};
    huge["files"] = {{{"path", "a"}, {"size", 1e12}, {"sha256", io::sha256("a")}}};
    json two = indexed(words("two", "1.0.0"), files);
    two["files"].push_back(two["files"][0]);
    for (const json& each : {sum, name, none, huge, two, json("text")}) bad.push_back(each);
    const std::size_t wrong = bad.size();
    bad.push_back(twice), bad.push_back(twice);
    const auto found = io::readPackageIndex(index(bad), &error);
    REQUIRE(found);
    REQUIRE(found->packages.size() == 1);
    CHECK(found->left.size() == wrong + 1);
    const io::Package& p = found->packages.front();
    CHECK(p.id == "same");
    CHECK(p.size() == 5);
    CHECK(p.folder() == "robots/same");
    REQUIRE(p.facts.size() == 2);
    CHECK(p.facts[0].value == 6.0);
    CHECK(p.facts[1].text == "2 to 5");
    CHECK(found->updated == "2026-12-26");
}

TEST_CASE("Versions and the search", "[packages]") {
    CHECK(io::compareVersions("1.10.0", "1.9.9") == 1);
    CHECK(io::compareVersions("1.0", "1.0.0") == 0);
    CHECK(io::compareVersions("0.9.1", "1") == -1);
    std::vector<io::Package> all(3);
    all[0].id = "a", all[0].name = "KR 6 R900 sixx", all[0].maker = "KUKA", all[0].category = "robots", all[0].facts = {{"Payload", "kg", "", 6.0}};
    all[1].id = "b", all[1].name = "TX2-60", all[1].maker = "Stäubli", all[1].category = "robots", all[1].summary = "arm for 4 kg";
    all[2].id = "c", all[2].name = "1FK7 servo motors", all[2].maker = "Siemens", all[2].category = "drives", all[2].products = {"1FK7032-2AK71", "1FK7042-2AF71"};
    const auto ids = [&](const char* words1, const char* category = "", const char* maker = "") {
        std::string out;
        for (const io::Package* p : io::findPackages(all, words1, category, maker)) out += p->id;
        return out;
    };
    CHECK(ids("") == "abc");
    CHECK(ids("kr6") == "a");
    CHECK(ids("kuka kr") == "a");
    CHECK(ids("staubli") == "b");
    CHECK(ids("STÄUBLI tx2") == "b");
    CHECK(ids("servo") == "c");
    CHECK(ids("1fk7042") == "c");
    CHECK(ids("", "drives") == "c");
    CHECK(ids("", "robots", "KUKA") == "a");
    CHECK(ids("nothing like it").empty());
}

TEST_CASE("A package comes whole or not at all", "[packages]") {
    const Folder home("ctrl3d_packages_test");
    const std::string folder = home.path.string();
    const std::string mesh = "mesh of the link", first = words("arm", "1.0.0").dump(), second = words("arm", "1.1.0").dump();
    const auto one = io::readPackageIndex(index(json::array({indexed(words("arm", "1.0.0"), {{"package.json", first}, {"meshes/link_0.stl", mesh}})})));
    REQUIRE(one);
    const io::Package& p = one->packages.front();
    CHECK(io::stateOf(p, io::installedPackages(folder)) == io::PackageState::Available);
    std::string error;
    {
        // Given up half way: nothing is left of it.
        io::PackageInstall half(folder, p);
        CHECK(half.missing().size() == 2);
        CHECK_FALSE(half.take("meshes/link_0.stl", "something else", &error));
        CHECK_FALSE(half.take("other.txt", mesh, &error));
        CHECK(half.take("meshes/link_0.stl", mesh, &error));
        CHECK_FALSE(half.finish(&error));
    }
    CHECK(io::installedPackages(folder).empty());
    CHECK_FALSE(fs::exists(home.path / "robots"));
    {
        io::PackageInstall whole(folder, p);
        CHECK(whole.take("meshes/link_0.stl", mesh));
        CHECK(whole.take("package.json", first));
        CHECK(whole.finish(&error));
        INFO(error);
    }
    REQUIRE(io::installedPackages(folder).size() == 1);
    CHECK(read(home.path / "robots/arm/meshes/link_0.stl") == mesh);
    CHECK_FALSE(fs::exists(home.path / ".incoming"));
    CHECK(io::stateOf(p, io::installedPackages(folder)) == io::PackageState::Installed);
    // The next version: what is the same is not asked for again.
    const auto next = io::readPackageIndex(index(json::array({indexed(words("arm", "1.1.0"), {{"package.json", second}, {"meshes/link_0.stl", mesh}, {"new.txt", "n"}})})));
    CHECK(io::stateOf(next->packages.front(), io::installedPackages(folder)) == io::PackageState::Newer);
    {
        io::PackageInstall update(folder, next->packages.front());
        REQUIRE(update.missing().size() == 2);
        CHECK(update.take("package.json", second));
        CHECK(update.take("new.txt", "n"));
        // Until then the old one stands.
        CHECK(io::installedPackages(folder).front().version == "1.0.0");
        CHECK(update.finish(&error));
    }
    CHECK(io::installedPackages(folder).front().version == "1.1.0");
    CHECK(fs::exists(home.path / "robots/arm/new.txt"));
    // One that says it is another is not taken.
    const auto liar = io::readPackageIndex(index(json::array({indexed(words("arm", "2.0.0"), {{"package.json", first}})})));
    {
        io::PackageInstall lie(folder, liar->packages.front());
        CHECK(lie.take("package.json", first));
        CHECK_FALSE(lie.finish(&error));
    }
    CHECK(io::installedPackages(folder).front().version == "1.1.0");
    CHECK(io::removePackage(folder, p));
    CHECK(io::installedPackages(folder).empty());
}

TEST_CASE("Drives sized by their makers' values", "[packages][drive]") {
    const auto catalogue = io::readDrives(R"({"maker":"Maker","source":"s","motors":[
        {"name":"small","type":"servo","rated_torque":1.0,"peak_torque":4.0,"rated_speed":3000,"max_speed":5000,"inertia":0.0001},
        {"name":"big","type":"servo","rated_torque":8.0,"peak_torque":24.0,"rated_speed":3000,"max_speed":5000,"inertia":0.001},
        {"name":"broken","type":"servo"}],
        "gearboxes":[{"name":"five","ratio":5,"torque":20,"peak_torque":40,"efficiency":0.98,"inertia":0.00001,"input_speed":4000},{"name":"ten","ratio":10,"torque":10,"efficiency":0.98,"input_speed":4000}]})");
    REQUIRE(catalogue);
    CHECK(catalogue->motors.size() == 2);
    CHECK(catalogue->gearboxes.size() == 2);
    CHECK(catalogue->motors[0].maker == "Maker");
    core::DriveLoad load;
    load.torque = 3.0, load.inertia = 0.005, load.speed = 300.0, load.rampSeconds = 0.1;
    const core::DriveNeed need = core::driveNeed(load);
    const auto choices = core::driveChoices(need, *catalogue, 1.5);
    REQUIRE_FALSE(choices.empty());
    // 3 N·m through 10 : 1 are 0.31 N·m always, at the 3000 rpm the motor is rated for; speeding up asks for less of the peak.
    CHECK(choices.front().motor == "small");
    CHECK(choices.front().gearbox == "ten");
    const double steady = 3.0 / (10 * 0.98), peak = need.peakTorque / (10 * 0.98) + 0.0001 * need.acceleration * 10;
    CHECK(choices.front().used == Approx(std::max(steady / 1.0, peak / 4.0)));
    REQUIRE(choices.size() > 1);
    CHECK(choices[1].gearbox == "five");
    CHECK(choices[1].used == Approx(3.0 / (5 * 0.98)));
    CHECK(choices.front().maker == "Maker");
    // None beyond what it may give.
    for (const auto& c : choices) {
        CHECK(c.used * 1.5 <= 1.0 + 1e-9);
        CHECK(c.motorSpeed <= 3000.0 * 1.001);
    }
    // Faster than any of them turns.
    load.speed = 6000.0;
    CHECK(core::driveChoices(core::driveNeed(load), *catalogue, 1.5).empty());
    std::string error;
    CHECK_FALSE(io::readDrives("{}", &error));
}
