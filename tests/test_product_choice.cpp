#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstring>
#include <filesystem>
#include <fstream>

#include "ctrl3d/core/ProductChoice.h"
#include "ctrl3d/geom/MeshFile.h"
#include "ctrl3d/io/Packages.h"

using namespace ctrl3d;

namespace {

constexpr const char* kMotors = R"({"maker":"M","source":"s","sizes":{"a":{"flange_square":80,"pilot":60,"shaft":14,"shaft_length":30,"body_length":100},"b":{"flange_square":80,"pilot":60,"shaft":14,"shaft_length":30,"body_length":140,"model":{"file":"models/b.stpz"}}},"motors":[
 {"name":"A 1","rated_torque":2,"rated_speed":3000,"options":{"Size":"A","Feedback":"Resolver"},"size":"a"},
 {"name":"A 2","rated_torque":2,"rated_speed":4500,"brake_torque":4,"options":{"Size":"A","Feedback":"Encoder"},"size":"b"},
 {"name":"B 1","rated_torque":5,"rated_speed":3000,"options":{"Size":"B","Feedback":"Resolver"},"size":"a"},
 {"name":"B 2","rated_torque":5,"rated_speed":3000,"options":{"Size":"B"},"forms":[{"name":"B3","size":"a"},{"name":"B5","size":"b"}]}]})";

int axis(const std::vector<core::ProductAxis>& all, const char* name) {
    const auto at = std::find_if(all.begin(), all.end(), [&](const auto& one) { return one.name == name; });
    return at == all.end() ? -1 : static_cast<int>(at - all.begin());
}

}  // namespace

TEST_CASE("Products are chosen by what they differ in", "[product][packages]") {
    const auto catalogue = io::readDrives(kMotors);
    REQUIRE(catalogue);
    const auto products = core::driveProducts(*catalogue);
    REQUIRE(products.size() == 5);
    const auto axes = core::productAxes(*catalogue, products);
    REQUIRE(axes.size() == 7);
    CHECK(axes.front().name == "Size");
    CHECK(axis(axes, "Rated power") == -1);   // nobody says it
    const int size = axis(axes, "Size"), speed = axis(axes, "Rated speed"), brake = axis(axes, "Brake"), feedback = axis(axes, "Feedback"), mounting = axis(axes, "Mounting"), model = axis(axes, "3D model");
    REQUIRE(std::min({size, speed, brake, feedback, mounting, model}) >= 0);
    CHECK(axes[static_cast<std::size_t>(speed)].numbers == std::vector<double>{3000, 4500});
    CHECK(axes[static_cast<std::size_t>(speed)].unit == "rpm");
    CHECK(axes[static_cast<std::size_t>(feedback)].of == std::vector<int>{0, 1, 0, -1, -1});

    std::vector<int> picked(axes.size(), -1);
    CHECK(core::productsThat(axes, picked, products.size()).size() == 5);
    picked[static_cast<std::size_t>(size)] = 1;   // B
    CHECK(core::productsThat(axes, picked, products.size()) == std::vector<std::size_t>{2, 3, 4});
    CHECK(core::valuesLeft(axes, picked, products.size(), speed) == std::vector<int>{0});
    CHECK(core::valuesLeft(axes, picked, products.size(), brake) == std::vector<int>{0});
    CHECK(core::valuesLeft(axes, picked, products.size(), size) == std::vector<int>{0, 1});   // its own can be changed
    picked[static_cast<std::size_t>(mounting)] = 1;
    CHECK(core::productsThat(axes, picked, products.size()) == std::vector<std::size_t>{4});
    CHECK(core::valuesLeft(axes, picked, products.size(), 99).empty());
}

TEST_CASE("A package leaves the models that come when they are looked at", "[packages]") {
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_later";
    std::filesystem::remove_all(folder);
    const std::string words = R"({"id":"m","name":"M","category":"drives","kind":"drives","maker":"M","version":"1.0.0","summary":"s","licence":"l","source":"s"})", big = "ISO-10303 a model";
    const std::string text = R"({"format":1,"updated":"2026-12-31","packages":[)" + words.substr(0, words.size() - 1) + R"(,"files":[{"path":"package.json","size":)" + std::to_string(words.size()) + R"(,"sha256":")" + io::sha256(words) +
                             R"("},{"path":"models/a.step","size":)" + std::to_string(big.size()) + R"(,"sha256":")" + io::sha256(big) + R"(","later":true}]}]})";
    const auto index = io::readPackageIndex(text);
    REQUIRE(index);
    REQUIRE(index->packages.size() == 1);
    CHECK(index->packages[0].size() == static_cast<std::int64_t>(words.size()));
    {
        io::PackageInstall coming(folder.string(), index->packages[0]);
        CHECK(coming.missing().size() == 1);
        CHECK(coming.missing(true).size() == 2);
        CHECK(coming.take("package.json", words));
        CHECK(coming.finish());
    }
    CHECK(io::installedPackages(folder.string()).size() == 1);
    CHECK_FALSE(std::filesystem::exists(folder / "drives/m/models/a.step"));
    {
        // One that was looked at is kept by the next version of the package.
        std::filesystem::create_directories(folder / "drives/m/models");
        std::ofstream(folder / "drives/m/models/a.step", std::ios::binary) << big;
        io::PackageInstall again(folder.string(), index->packages[0]);
        CHECK(again.missing(true).empty());
        CHECK(again.finish());
    }
    CHECK(std::filesystem::exists(folder / "drives/m/models/a.step"));
    std::filesystem::remove_all(folder);
}

TEST_CASE("An index names the stores the makers' models lie in", "[packages]") {
    const std::string sum(64, 'a');
    const auto read = [&](const std::string& stores, const std::string& file) {
        return io::readPackageIndex(R"({"format":1,"stores":{)" + stores + R"(},"packages":[{"id":"m","name":"M","category":"drives","kind":"drives","version":"1.0.0","files":[{"path":"package.json","size":1,"sha256":")" + sum + R"("},{"path":"models/a.stpz","size":5,"sha256":")" + sum +
                                    "\"" + file + "}]}]}");
    };
    const auto index = read(R"("p":"https://example.org/models")", R"(,"later":true,"store":"p")");
    REQUIRE(index);
    REQUIRE(index->packages.size() == 1);
    const io::Package& p = index->packages[0];
    CHECK(p.files[1].from == "https://example.org/models/m/a.stpz");
    CHECK(p.files[0].from.empty());
    CHECK(p.size() == 1);
    CHECK(p.sizeLater() == 5);
    CHECK(read(R"("p":"../models/")", R"(,"later":true,"store":"p")")->packages.at(0).files[1].from == "../models/m/a.stpz");
    // Nothing is fetched from elsewhere than a store that is said and safe.
    CHECK(read(R"("p":"http://example.org/")", R"(,"later":true,"store":"p")")->packages.empty());
    CHECK(read(R"("p":"file:///etc/")", R"(,"later":true,"store":"p")")->packages.empty());
    CHECK(read(R"("p":"/etc/")", R"(,"later":true,"store":"p")")->packages.empty());
    CHECK(read(R"("p":"https://example.org/")", R"(,"later":true,"store":"q")")->packages.empty());
    CHECK(read(R"("p":"https://example.org/")", R"(,"store":"p")")->packages.empty());
}

TEST_CASE("A mesh for a web page is a small binary glTF", "[product]") {
    geom::Mesh mesh;
    mesh.positions = {0, 0, 0, 100, 0, 0, 0, 50, 0, 0, 0, 0, 0, 50, 0, 0, 0, 20};
    mesh.indices = {0, 1, 2, 3, 4, 5};
    mesh.triangleFace = {0, 1};
    mesh.faceColor = {0xFFFF0000, 0};
    const std::string glb = geom::glbOf(mesh);
    REQUIRE(glb.size() > 20);
    CHECK(glb.substr(0, 4) == "glTF");
    std::uint32_t total = 0, head = 0, body = 0;
    std::memcpy(&total, glb.data() + 8, 4), std::memcpy(&head, glb.data() + 12, 4);
    CHECK(total == glb.size());
    CHECK(head % 4 == 0);
    std::memcpy(&body, glb.data() + 20 + head, 4);
    CHECK(28 + head + body == glb.size());
    const std::string json = glb.substr(20, head);
    CHECK(json.find("\"baseColorFactor\":[1,0,0,1]") != std::string::npos);
    CHECK(json.find("\"scale\":[0.05,0.05,0.05],\"translation\":[0.05,0.025,0.01]") != std::string::npos);
    CHECK(geom::glbOf({}).empty());
}
