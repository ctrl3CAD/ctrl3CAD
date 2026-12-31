#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <filesystem>
#include <fstream>

#include "ctrl3d/core/ProductChoice.h"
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
