#include "ctrl3d/io/Packages.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <set>
#include <tuple>
#include <unordered_map>

#include <nlohmann/json.hpp>

#include "Zip.h"

namespace ctrl3d::io {

namespace {

using json = nlohmann::json;
namespace fs = std::filesystem;

constexpr std::int64_t kMostBytes = 512LL * 1024 * 1024;     // of one package
constexpr std::size_t kMostFiles = 2000;

fs::path pathOf(const std::string& utf8) { return fs::path(std::u8string(utf8.begin(), utf8.end())); }

std::optional<std::string> readAll(const fs::path& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return std::nullopt;
    return std::string{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

std::string textOf(const json& j, const char* key) {
    const auto at = j.find(key);
    return at != j.end() && at->is_string() ? at->get<std::string>() : std::string();
}
double numberOf(const json& j, const char* key, double otherwise = 0.0) {
    const auto at = j.find(key);
    if (at == j.end() || !at->is_number()) return otherwise;
    const double value = at->get<double>();
    return std::isfinite(value) ? value : otherwise;
}

// A name that is a folder's: small letters, digits, - and _.
bool plainName(const std::string& name) {
    return !name.empty() && name.size() <= 80 && std::all_of(name.begin(), name.end(), [](unsigned char c) { return std::islower(c) || std::isdigit(c) || c == '_' || c == '-'; });
}
// A path that stays in its folder on every system.
bool plainPath(const std::string& path) {
    if (path.empty() || path.size() > 200) return false;
    std::size_t from = 0;
    while (from <= path.size()) {
        const std::size_t to = std::min(path.find('/', from), path.size());
        const std::string part = path.substr(from, to - from);
        if (part.empty() || part.front() == '.' || part.back() == '.' || part.back() == ' ') return false;
        for (const unsigned char c : part)
            if (!(std::isalnum(c) || c == '.' || c == '_' || c == '-' || c == ' ')) return false;
        from = to + 1;
    }
    return true;
}

std::optional<Package> packageOf(const json& j, std::string& why) {
    if (!j.is_object()) return why = "it is no package", std::nullopt;
    Package p;
    p.id = textOf(j, "id"), p.name = textOf(j, "name"), p.maker = textOf(j, "maker"), p.version = textOf(j, "version");
    p.summary = textOf(j, "summary"), p.note = textOf(j, "note"), p.licence = textOf(j, "licence"), p.source = textOf(j, "source");
    p.category = textOf(j, "category"), p.kind = textOf(j, "kind"), p.preview = textOf(j, "preview");
    if (!plainName(p.id) || !plainName(p.category)) return why = "its name is no name of a folder", std::nullopt;
    if (p.name.empty()) p.name = p.id;
    if (p.version.empty()) return why = "it has no version", std::nullopt;
    if (const auto facts = j.find("facts"); facts != j.end() && facts->is_array())
        for (const json& each : *facts) {
            if (!each.is_object()) continue;
            PackageFact f;
            f.name = textOf(each, "name"), f.unit = textOf(each, "unit");
            if (const auto value = each.find("value"); value != each.end()) {
                if (value->is_number()) f.value = value->get<double>();
                else if (value->is_string()) f.text = value->get<std::string>();
            }
            if (!f.name.empty()) p.facts.push_back(std::move(f));
        }
    if (const auto products = j.find("products"); products != j.end() && products->is_array())
        for (const json& each : *products)
            if (each.is_string() && p.products.size() < 10000) p.products.push_back(each.get<std::string>());
    return p;
}

// Folded for a search: small letters without their accents, as far as Latin goes.
std::string folded(const std::string& utf8) {
    static const std::array<const char*, 0x80> latin = [] {
        std::array<const char*, 0x80> out{};
        const std::pair<std::pair<int, int>, const char*> all[] = {
            {{0xC0, 0xC5}, "a"}, {{0xC7, 0xC7}, "c"}, {{0xC8, 0xCB}, "e"}, {{0xCC, 0xCF}, "i"}, {{0xD1, 0xD1}, "n"}, {{0xD2, 0xD6}, "o"}, {{0xD9, 0xDC}, "u"}, {{0xDD, 0xDD}, "y"},
            {{0xE0, 0xE5}, "a"}, {{0xE7, 0xE7}, "c"}, {{0xE8, 0xEB}, "e"}, {{0xEC, 0xEF}, "i"}, {{0xF1, 0xF1}, "n"}, {{0xF2, 0xF6}, "o"}, {{0xF9, 0xFC}, "u"}, {{0xFD, 0xFD}, "y"}};
        for (const auto& [range, to] : all)
            for (int c = range.first; c <= range.second; ++c) out[static_cast<std::size_t>(c - 0x80)] = to;
        return out;
    }();
    std::string out;
    for (std::size_t i = 0; i < utf8.size(); ++i) {
        const unsigned char c = static_cast<unsigned char>(utf8[i]);
        if (c < 0x80) {
            out += static_cast<char>(std::tolower(c));
        } else if ((c == 0xC2 || c == 0xC3) && i + 1 < utf8.size()) {
            const int code = ((c & 0x1F) << 6) | (static_cast<unsigned char>(utf8[++i]) & 0x3F);
            if (const char* to = latin[static_cast<std::size_t>(code - 0x80)]) out += to;
            else out += static_cast<char>(c), out += utf8[i];
        } else {
            out += utf8[i];
        }
    }
    return out;
}

}  // namespace

std::int64_t Package::size() const {
    std::int64_t out = 0;
    for (const PackageFile& each : files)
        if (!each.later) out += each.size;
    return out;
}

std::int64_t Package::sizeLater() const {
    std::int64_t out = 0;
    for (const PackageFile& each : files)
        if (each.later) out += each.size;
    return out;
}

std::string sha256(const std::string& bytes) {
    static constexpr std::array<std::uint32_t, 64> k = {
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
        0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
        0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
        0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};
    std::array<std::uint32_t, 8> h = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
    const auto turn = [](std::uint32_t x, int n) { return (x >> n) | (x << (32 - n)); };
    const auto block = [&](const unsigned char* p) {
        std::array<std::uint32_t, 64> w{};
        for (std::size_t i = 0; i < 16; ++i) w[i] = (std::uint32_t(p[4 * i]) << 24) | (std::uint32_t(p[4 * i + 1]) << 16) | (std::uint32_t(p[4 * i + 2]) << 8) | p[4 * i + 3];
        for (std::size_t i = 16; i < 64; ++i)
            w[i] = w[i - 16] + (turn(w[i - 15], 7) ^ turn(w[i - 15], 18) ^ (w[i - 15] >> 3)) + w[i - 7] + (turn(w[i - 2], 17) ^ turn(w[i - 2], 19) ^ (w[i - 2] >> 10));
        auto [a, b, c, d, e, f, g, q] = h;
        for (std::size_t i = 0; i < 64; ++i) {
            const std::uint32_t t1 = q + (turn(e, 6) ^ turn(e, 11) ^ turn(e, 25)) + ((e & f) ^ (~e & g)) + k[i] + w[i];
            const std::uint32_t t2 = (turn(a, 2) ^ turn(a, 13) ^ turn(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
            q = g, g = f, f = e, e = d + t1, d = c, c = b, b = a, a = t1 + t2;
        }
        h = {h[0] + a, h[1] + b, h[2] + c, h[3] + d, h[4] + e, h[5] + f, h[6] + g, h[7] + q};
    };
    const auto* data = reinterpret_cast<const unsigned char*>(bytes.data());
    std::size_t done = 0;
    for (; done + 64 <= bytes.size(); done += 64) block(data + done);
    std::array<unsigned char, 128> last{};
    const std::size_t rest = bytes.size() - done, blocks = rest + 9 > 64 ? 2 : 1;
    std::copy(data + done, data + bytes.size(), last.begin());
    last[rest] = 0x80;
    const std::uint64_t bits = static_cast<std::uint64_t>(bytes.size()) * 8;
    for (std::size_t i = 0; i < 8; ++i) last[blocks * 64 - 1 - i] = static_cast<unsigned char>(bits >> (8 * i));
    for (std::size_t i = 0; i < blocks; ++i) block(last.data() + 64 * i);
    std::string out;
    for (const std::uint32_t each : h) {
        char text[9];
        std::snprintf(text, sizeof text, "%08x", static_cast<unsigned>(each));
        out += text;
    }
    return out;
}

std::optional<PackageIndex> readPackageIndex(const std::string& text, std::string* error) {
    const auto refuse = [&](const std::string& why) {
        if (error != nullptr) *error = why;
        return std::nullopt;
    };
    const json j = json::parse(text, nullptr, false);
    if (!j.is_object() || !j.contains("packages") || !j["packages"].is_array() || !j.contains("format") || !j["format"].is_number_integer()) return refuse("it is no index of a library");
    if (j["format"].get<int>() > kIndexFormat) return refuse("the library is made for a newer version of the program");
    PackageIndex out;
    out.updated = textOf(j, "updated");
    std::unordered_map<std::string, std::string> stores;
    if (const auto all = j.find("stores"); all != j.end() && all->is_object())
        for (const auto& [name, address] : all->items()) {
            std::string at = address.is_string() ? address.get<std::string>() : std::string();
            const bool beside = at.find(':') == std::string::npos && !at.starts_with("/") && at.find('\\') == std::string::npos;
            if (at.empty() || (!at.starts_with("https://") && !beside)) continue;
            stores[name] = at.back() == '/' ? at : at + "/";
        }
    std::set<std::string> known;
    for (const json& each : j["packages"]) {
        std::string why;
        auto p = packageOf(each, why);
        const std::string name = each.is_object() ? textOf(each, "id") : std::string();
        const auto leave = [&](const std::string& because) { out.left.push_back((name.empty() ? "?" : name) + ": " + because); };
        if (!p) {
            leave(why);
            continue;
        }
        const auto files = each.find("files");
        bool good = files != each.end() && files->is_array() && !files->empty() && files->size() <= kMostFiles;
        std::set<std::string> paths;
        if (good)
            for (const json& f : *files) {
                PackageFile one;
                if (f.is_object()) one.path = textOf(f, "path"), one.sha256 = textOf(f, "sha256"), one.size = static_cast<std::int64_t>(numberOf(f, "size", -1.0));
                const bool sum = one.sha256.size() == 64 && std::all_of(one.sha256.begin(), one.sha256.end(), [](char c) { return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'); });
                if (!plainPath(one.path) || !sum || one.size < 0 || one.size > kMostBytes || !paths.insert(folded(one.path)).second) {
                    good = false;
                    break;
                }
                if (const auto later = f.find("later"); later != f.end() && later->is_boolean()) one.later = later->get<bool>() && one.path != "package.json";
                if (const std::string store = textOf(f, "store"); !store.empty()) {
                    const auto at = stores.find(store);
                    if (at == stores.end() || !one.later) {
                        good = false;
                        break;
                    }
                    one.from = at->second + p->id + "/" + (one.path.starts_with("models/") ? one.path.substr(7) : one.path);
                }
                p->files.push_back(std::move(one));
            }
        if (!good || p->size() > kMostBytes) {
            leave("its list of files is not right");
            continue;
        }
        if (!known.insert(p->id).second) {
            leave("it is there twice");
            continue;
        }
        if (paths.count(folded(p->preview)) == 0) p->preview.clear();
        out.packages.push_back(std::move(*p));
    }
    return out;
}

std::vector<Package> installedPackages(const std::string& folder) {
    std::vector<Package> out;
    std::error_code code;
    for (fs::directory_iterator category(pathOf(folder), code), end; !code && category != end; category.increment(code)) {
        std::error_code inner;
        if (!category->is_directory(inner) || !plainName(category->path().filename().string())) continue;
        for (fs::directory_iterator at(category->path(), inner), last; !inner && at != last; at.increment(inner)) {
            const auto text = readAll(at->path() / "package.json");
            if (!text) continue;
            const json j = json::parse(*text, nullptr, false);
            std::string why;
            if (auto p = packageOf(j, why); p && p->id == at->path().filename().string() && p->category == category->path().filename().string()) out.push_back(std::move(*p));
        }
    }
    std::sort(out.begin(), out.end(), [](const Package& a, const Package& b) { return a.id < b.id; });
    return out;
}

int compareVersions(const std::string& a, const std::string& b) {
    const auto numbers = [](const std::string& text) {
        std::vector<long> out{0};
        for (const unsigned char c : text) {
            if (std::isdigit(c)) out.back() = std::min(out.back() * 10 + (c - '0'), 1000000000L);
            else if (c == '.') out.push_back(0);
            else break;
        }
        return out;
    };
    std::vector<long> p = numbers(a), q = numbers(b);
    p.resize(std::max(p.size(), q.size())), q.resize(p.size());
    return p < q ? -1 : q < p ? 1 : 0;
}

PackageState stateOf(const Package& package, const std::vector<Package>& installed) {
    for (const Package& each : installed)
        if (each.id == package.id && each.category == package.category) return compareVersions(package.version, each.version) > 0 ? PackageState::Newer : PackageState::Installed;
    return PackageState::Available;
}

std::vector<const Package*> findPackages(const std::vector<Package>& all, const std::string& words, const std::string& category, const std::string& maker) {
    std::vector<std::string> wanted;
    std::string word;
    for (const char c : folded(words) + " ") {
        if (c != ' ' && c != ',' && c != '\t') word += c;
        else if (!word.empty()) wanted.push_back(word), word.clear();
    }
    std::vector<std::pair<int, const Package*>> found;
    for (const Package& p : all) {
        if ((!category.empty() && p.category != category) || (!maker.empty() && p.maker != maker)) continue;
        const std::string name = folded(p.name), by = folded(p.maker), id = folded(p.id);
        std::string rest = folded(p.summary) + " " + folded(p.category);
        for (const std::string& each : p.products) rest += " " + folded(each);
        for (const PackageFact& f : p.facts) rest += " " + folded(f.name) + " " + folded(f.text);
        // "KR6" is found as "KR 6" too.
        std::string joined;
        for (const char c : name) joined += c == ' ' || c == '-' ? "" : std::string(1, c);
        int points = 0;
        bool every = true;
        for (const std::string& w : wanted) {
            if (name.rfind(w, 0) == 0 || name.find(" " + w) != std::string::npos) points += 4;
            else if (name.find(w) != std::string::npos || joined.find(w) != std::string::npos || id.find(w) != std::string::npos) points += 3;
            else if (by.find(w) != std::string::npos) points += 2;
            else if (rest.find(w) != std::string::npos) points += 1;
            else every = false;
        }
        if (every) found.push_back({points, &p});
    }
    std::stable_sort(found.begin(), found.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
    std::vector<const Package*> out;
    for (const auto& [points, p] : found) out.push_back(p);
    return out;
}

PackageInstall::PackageInstall(std::string folder, Package package) : m_folder(std::move(folder)), m_package(std::move(package)) {
    m_beside = m_folder + "/.incoming/" + m_package.id;
    std::error_code code;
    fs::remove_all(pathOf(m_beside), code);
    // What the version here has the same of needs not come again.
    const fs::path here = pathOf(m_folder + "/" + m_package.folder());
    for (const PackageFile& file : m_package.files) {
        const auto size = fs::file_size(here / pathOf(file.path), code);
        if (code || static_cast<std::int64_t>(size) != file.size) continue;
        if (const auto bytes = readAll(here / pathOf(file.path))) take(file.path, *bytes);
    }
}

PackageInstall::~PackageInstall() {
    if (m_finished) return;
    std::error_code code;
    fs::remove_all(pathOf(m_beside), code);
}

std::vector<PackageFile> PackageInstall::missing(bool every) const {
    std::vector<PackageFile> out;
    for (const PackageFile& each : m_package.files)
        if ((every || !each.later) && std::find(m_done.begin(), m_done.end(), each.path) == m_done.end()) out.push_back(each);
    return out;
}

bool PackageInstall::take(const std::string& path, const std::string& bytes, std::string* error) {
    const auto refuse = [&](const std::string& why) {
        if (error != nullptr) *error = why;
        return false;
    };
    const auto file = std::find_if(m_package.files.begin(), m_package.files.end(), [&](const PackageFile& each) { return each.path == path; });
    if (file == m_package.files.end() || !plainPath(path)) return refuse("it is no file of the package: " + path);
    if (static_cast<std::int64_t>(bytes.size()) != file->size || sha256(bytes) != file->sha256) return refuse("the file came damaged: " + path);
    const fs::path target = pathOf(m_beside) / pathOf(path);
    std::error_code code;
    fs::create_directories(target.parent_path(), code);
    std::ofstream out(target, std::ios::binary);
    out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    out.close();
    if (!out) return refuse("the file could not be written: " + path);
    if (std::find(m_done.begin(), m_done.end(), path) == m_done.end()) m_done.push_back(path);
    return true;
}

bool PackageInstall::finish(std::string* error) {
    const auto refuse = [&](const std::string& why) {
        if (error != nullptr) *error = why;
        return false;
    };
    if (m_finished) return true;
    if (!missing().empty()) return refuse("not all of its files have come");
    // It says itself what it is.
    std::string why;
    const auto text = readAll(pathOf(m_beside) / "package.json");
    const auto own = text ? packageOf(json::parse(*text, nullptr, false), why) : std::nullopt;
    if (!own || own->id != m_package.id || own->category != m_package.category || own->version != m_package.version) return refuse("the package is not the one of the index");
    const fs::path here = pathOf(m_folder + "/" + m_package.folder()), old = pathOf(m_beside + ".old");
    std::error_code code;
    fs::create_directories(here.parent_path(), code);
    fs::remove_all(old, code);
    code.clear();
    const bool before = fs::exists(here, code);
    if (before) fs::rename(here, old, code);
    if (code) return refuse("the package is in use: " + m_package.name);
    fs::rename(pathOf(m_beside), here, code);
    if (code) {
        std::error_code back;
        if (before) fs::rename(old, here, back);
        return refuse("the package could not be put in its place: " + code.message());
    }
    fs::remove_all(old, code);
    fs::remove(pathOf(m_folder + "/.incoming"), code);       // when nothing else is on its way
    return m_finished = true;
}

bool removePackage(const std::string& folder, const Package& package, std::string* error) {
    std::error_code code;
    if (!plainName(package.id) || !plainName(package.category)) return false;
    fs::remove_all(pathOf(folder + "/" + package.folder()), code);
    if (code && error != nullptr) *error = code.message();
    return !code;
}

namespace {
// "size" of a motor or a gearbox: mm, by its maker's dimension sheet.
core::DriveShape shapeOf(const json& product, const json& shared) {
    core::DriveShape out;
    auto size = product.find("size");
    if (size == product.end()) return out;
    const json* holder = &product;  // of the maker's model: the product, or the size it shares
    // Many products of one size share it: by its name in "sizes".
    if (size->is_string()) {
        if (!shared.is_object()) return out;
        const auto found = shared.find(size->get<std::string>());
        if (found == shared.end()) return out;
        size = found;
        if (!product.contains("model") && found->is_object()) holder = &*found;
    }
    if (!size->is_object()) return out;
    const std::pair<const char*, double core::DriveShape::*> known[] = {
        {"flange_square", &core::DriveShape::square}, {"flange_corners", &core::DriveShape::corners}, {"flange_thickness", &core::DriveShape::plate},
        {"pilot", &core::DriveShape::pilot}, {"pilot_height", &core::DriveShape::pilotHeight}, {"bolt_circle", &core::DriveShape::circle}, {"hole", &core::DriveShape::hole}, {"hole_count", &core::DriveShape::holeCount},
        {"thread", &core::DriveShape::thread}, {"thread_depth", &core::DriveShape::threadDepth}, {"shaft", &core::DriveShape::shaft}, {"shaft_length", &core::DriveShape::shaftLength},
        {"collar", &core::DriveShape::collar}, {"collar_length", &core::DriveShape::collarLength}, {"shaft_thread", &core::DriveShape::shaftThread}, {"shaft_thread_depth", &core::DriveShape::shaftThreadDepth},
        {"key_width", &core::DriveShape::keyWidth}, {"key_height", &core::DriveShape::keyHeight}, {"key_length", &core::DriveShape::keyLength}, {"key_end", &core::DriveShape::keyEnd}, {"key_over", &core::DriveShape::keyOver},
        {"housing", &core::DriveShape::round}, {"housing_length", &core::DriveShape::housingLength}, {"body_length", &core::DriveShape::body},
        {"frame", &core::DriveShape::frame}, {"flange_round", &core::DriveShape::disc}, {"shaft_height", &core::DriveShape::height}, {"foot_across", &core::DriveShape::footAcross}, {"foot_along", &core::DriveShape::footAlong},
        {"foot_from_shaft", &core::DriveShape::footFrom}, {"foot_hole", &core::DriveShape::footHole}, {"foot_width", &core::DriveShape::footWidth}, {"foot_length", &core::DriveShape::footLength},
        {"foot_pad", &core::DriveShape::footPad}, {"foot_thickness", &core::DriveShape::footThickness}, {"box_height", &core::DriveShape::boxHeight}, {"box_width", &core::DriveShape::boxWidth}, {"box_length", &core::DriveShape::boxLength},
        {"foot_end", &core::DriveShape::footEnd}, {"gear_length", &core::DriveShape::gearLength}, {"gear_width", &core::DriveShape::gearWidth}, {"gear_top", &core::DriveShape::gearTop},
        {"gear_bottom", &core::DriveShape::gearBottom}, {"motor_drop", &core::DriveShape::motorDrop}, {"box_from", &core::DriveShape::boxFrom},
        {"motor_rise", &core::DriveShape::motorRise}, {"recess", &core::DriveShape::recess}, {"gear_from", &core::DriveShape::gearFrom}, {"gear_depth", &core::DriveShape::gearDepth},
        {"gear_front", &core::DriveShape::gearFront}, {"gear_back", &core::DriveShape::gearBack}, {"motor_length", &core::DriveShape::motorLength}, {"motor_depth", &core::DriveShape::motorDepth},
        {"foot_front", &core::DriveShape::footFront}, {"foot_middle", &core::DriveShape::footMiddle}, {"hole_angle", &core::DriveShape::holeAngle}, {"hole_step", &core::DriveShape::holeStep}, {"bore", &core::DriveShape::bore}, {"bore_length", &core::DriveShape::boreLength},
        {"arm_hole", &core::DriveShape::armHole}, {"arm_height", &core::DriveShape::armHeight}, {"arm_from", &core::DriveShape::armFrom}, {"arm_width", &core::DriveShape::armWidth},
        {"cover", &core::DriveShape::cover}, {"cover_length", &core::DriveShape::coverLength}, {"flange_side", &core::DriveShape::flangeSide}, {"socket", &core::DriveShape::socket}, {"socket_depth", &core::DriveShape::socketDepth},
        {"side_along", &core::DriveShape::sideAlong}, {"side_up", &core::DriveShape::sideUp}, {"side_hole", &core::DriveShape::sideHole}, {"side_ahead", &core::DriveShape::sideAhead}, {"side_low", &core::DriveShape::sideLow},
        {"side_width", &core::DriveShape::sideWidth}, {"side_thickness", &core::DriveShape::sideThick}, {"side_length", &core::DriveShape::sideLength}, {"side_height", &core::DriveShape::sideTall},
        {"fore_length", &core::DriveShape::foreLength}, {"fore_below", &core::DriveShape::foreBelow}, {"fore_above", &core::DriveShape::foreAbove}, {"fore_width", &core::DriveShape::foreWidth}, {"fore_drop", &core::DriveShape::foreDrop},
        {"fore_side", &core::DriveShape::foreSide}, {"fore_rise", &core::DriveShape::foreRise}, {"fore_front", &core::DriveShape::foreFront}, {"fore_depth", &core::DriveShape::foreDepth}};
    for (const auto& [name, member] : known) {
        const double value = numberOf(*size, name);
        if (value > 0.0 && value < 10000.0) out.*member = value;
    }
    if (const auto angles = size->find("hole_angles"); angles != size->end() && angles->is_array() && angles->size() <= 24)
        for (const json& each : *angles)
            if (each.is_number()) out.holeAngles.push_back(std::clamp(each.get<double>(), -360.0, 360.0));
    if (const auto model = holder->find("model"); model != holder->end() && model->is_object() && plainPath(textOf(*model, "file"))) {
        out.model = textOf(*model, "file");
        for (const auto& [name, to, most] : {std::tuple{"turn", &out.modelTurn, 360.0}, std::tuple{"shift", &out.modelShift, 10000.0}})
            if (const auto three = model->find(name); three != model->end() && three->is_array() && three->size() == 3)
                for (std::size_t i = 0; i < 3; ++i)
                    if ((*three)[i].is_number()) (*to)[i] = std::clamp((*three)[i].get<double>(), -most, most);
    }
    return out;
}
// "options" of a product: what its maker offers it with.
core::ProductOptions optionsOf(const json& product) {
    core::ProductOptions out;
    if (const auto all = product.find("options"); all != product.end() && all->is_object())
        for (const auto& [name, value] : all->items())
            if (value.is_string() && !name.empty() && out.size() < 16) out.push_back({name, value.get<std::string>()});
    return out;
}
}  // namespace

std::optional<core::DriveCatalogue> readDrives(const std::string& text, std::string* error) {
    const json j = json::parse(text, nullptr, false);
    if (!j.is_object() || (!j.contains("motors") && !j.contains("gearboxes"))) {
        if (error != nullptr) *error = "it holds no motors and no gearboxes";
        return std::nullopt;
    }
    core::DriveCatalogue out;
    const std::string maker = textOf(j, "maker"), source = textOf(j, "source");
    const auto sizes = j.find("sizes");
    const json none = json::object();
    const json& shared = sizes != j.end() ? *sizes : none;
    // A size that many products share is read once.
    std::unordered_map<std::string, core::DriveShape> read;
    const auto shapeFor = [&](const json& product) {
        const auto size = product.find("size");
        if (size == product.end() || !size->is_string() || product.contains("model")) return shapeOf(product, shared);
        const auto [at, fresh] = read.try_emplace(size->get<std::string>());
        if (fresh) at->second = shapeOf(product, shared);
        return at->second;
    };
    if (const auto all = j.find("motors"); all != j.end() && all->is_array())
        for (const json& each : *all) {
            if (!each.is_object()) continue;
            core::CatalogueMotor m;
            m.name = textOf(each, "name"), m.maker = maker, m.source = source, m.stepper = textOf(each, "type") == "stepper";
            m.rated = numberOf(each, m.stepper ? "holding_torque" : "rated_torque"), m.stall = numberOf(each, "stall_torque"), m.peak = numberOf(each, "peak_torque");
            m.speed = numberOf(each, "rated_speed"), m.fastest = numberOf(each, "max_speed");
            m.inertia = numberOf(each, "inertia"), m.mass = numberOf(each, "mass"), m.current = numberOf(each, "stall_current");
            m.geared = textOf(each, "type") == "geared", m.ratio = numberOf(each, "ratio");
            m.power = numberOf(each, "power"), m.ratedCurrent = numberOf(each, "rated_current"), m.brake = numberOf(each, "brake_torque");
            m.shape = shapeFor(each), m.options = optionsOf(each);
            if (const auto forms = each.find("forms"); forms != each.end() && forms->is_array())
                for (const json& one : *forms)
                    if (one.is_object() && !textOf(one, "name").empty()) m.forms.push_back({textOf(one, "name"), shapeFor(one)});
            if (!m.forms.empty()) m.shape = m.forms.front().second;
            if (!m.name.empty() && m.rated > 0.0) out.motors.push_back(std::move(m));
        }
    if (const auto all = j.find("gearboxes"); all != j.end() && all->is_array())
        for (const json& each : *all) {
            if (!each.is_object()) continue;
            core::CatalogueGearbox g;
            g.name = textOf(each, "name"), g.maker = maker, g.source = source;
            g.ratio = numberOf(each, "ratio"), g.torque = numberOf(each, "torque"), g.peak = numberOf(each, "peak_torque"), g.efficiency = numberOf(each, "efficiency", 0.95);
            g.inertia = numberOf(each, "inertia"), g.speed = numberOf(each, "input_speed"), g.fastest = numberOf(each, "max_input_speed"), g.mass = numberOf(each, "mass");
            g.shape = shapeFor(each), g.options = optionsOf(each);
            if (!g.name.empty() && g.ratio > 0.0 && g.torque > 0.0 && g.efficiency > 0.0 && g.efficiency <= 1.0) out.gearboxes.push_back(std::move(g));
        }
    return out;
}

core::DriveCatalogue driveCatalogue(const std::string& folder) {
    core::DriveCatalogue out;
    for (const Package& each : installedPackages(folder)) {
        if (each.kind != "drives") continue;
        const auto text = readAll(pathOf(folder + "/" + each.folder() + "/drives.json"));
        if (!text) continue;
        if (auto one = readDrives(*text)) {
            const auto placed = [&](core::DriveShape& shape) {
                if (!shape.model.empty()) shape.model = folder + "/" + each.folder() + "/" + shape.model;
            };
            for (auto& motor : one->motors) {
                placed(motor.shape);
                for (auto& form : motor.forms) placed(form.second);
            }
            for (auto& gearbox : one->gearboxes) placed(gearbox.shape);
            std::move(one->motors.begin(), one->motors.end(), std::back_inserter(out.motors));
            std::move(one->gearboxes.begin(), one->gearboxes.end(), std::back_inserter(out.gearboxes));
        }
    }
    return out;
}

std::optional<std::string> unpackGzip(const std::string& bytes) {
    const auto at = [&](std::size_t i) { return i < bytes.size() ? static_cast<unsigned char>(bytes[i]) : 0u; };
    if (bytes.size() < 18 || at(0) != 0x1Fu || at(1) != 0x8Bu || at(2) != 8u) return std::nullopt;
    const unsigned flags = at(3);
    std::size_t from = 10;
    if (flags & 4u) from += 2 + at(from) + (at(from + 1) << 8);
    for (const unsigned text : {8u, 16u})  // its name, a comment
        if (flags & text) {
            while (from < bytes.size() && bytes[from] != 0) ++from;
            ++from;
        }
    if (flags & 2u) from += 2;
    if (from + 8 >= bytes.size()) return std::nullopt;
    std::string out;
    if (!inflate(reinterpret_cast<const unsigned char*>(bytes.data()) + from, bytes.size() - from - 8, out)) return std::nullopt;
    const std::size_t end = bytes.size() - 4;
    const std::uint32_t said = at(end) | (at(end + 1) << 8) | (at(end + 2) << 16) | (at(end + 3) << 24);
    if (said != static_cast<std::uint32_t>(out.size())) return std::nullopt;
    return out;
}

std::optional<core::Document> driveDocument(const core::DriveShape& shape, const std::string& name, const std::string& file, std::string* error) {
    const auto made = [&](const std::string& why) {
        auto part = core::drivePart(shape, name);
        if (part) part->setProperties({{"3D model", "generated"}}), part->markSaved();
        if (!part && error != nullptr) *error = why;
        return part;
    };
    if (shape.model.empty()) return made("the library does not say how big it is");
    auto text = readAll(pathOf(shape.model));
    if (text && text->size() > 2 && static_cast<unsigned char>((*text)[0]) == 0x1Fu && static_cast<unsigned char>((*text)[1]) == 0x8Bu) text = unpackGzip(*text);
    if (!text || text->compare(0, 9, "ISO-10303") != 0) return made("its model could not be read: " + shape.model);
    std::error_code code;
    const fs::path beside = fs::absolute(pathOf(file), code).replace_extension(".step");
    if (fs::file_size(beside, code) != text->size() || code || readAll(beside) != text) {
        std::ofstream to(beside, std::ios::binary);
        if (!to.write(text->data(), static_cast<std::streamsize>(text->size()))) return made("its model could not be written to " + beside.string());
    }
    core::Document part(core::DocumentType::Part, name);
    core::Feature body;
    body.type = core::FeatureType::Import, body.name = "Model";
    const std::u8string where = beside.generic_u8string();
    body.path.assign(where.begin(), where.end());
    for (std::size_t i = 0; i < 3; ++i) {
        if (shape.modelTurn[i] != 0.0) body.params[core::kParamPlace[i]] = shape.modelTurn[i];
        if (shape.modelShift[i] != 0.0) body.params[core::kParamPlace[3 + i]] = shape.modelShift[i];
    }
    part.addFeature(std::move(body));
    part.setProperties({{"3D model", "original"}});
    part.markSaved();
    return part;
}

std::optional<std::vector<core::SlottedProfile>> readProfiles(const std::string& text, std::string* error) {
    const json j = json::parse(text, nullptr, false);
    const auto all = j.is_object() ? j.find("profiles") : j.end();
    if (!j.is_object() || all == j.end() || !all->is_array()) {
        if (error != nullptr) *error = "it holds no profiles";
        return std::nullopt;
    }
    std::vector<core::SlottedProfile> out;
    for (const json& each : *all) {
        if (!each.is_object()) continue;
        using P = core::SlottedProfile;
        P p;
        p.maker = textOf(j, "maker"), p.material = textOf(j, "material");
        p.name = textOf(each, "name"), p.number = textOf(each, "number"), p.line = textOf(each, "line"), p.screw = textOf(each, "screw");
        const auto inside = each.find("section");
        const json& in = inside != each.end() && inside->is_object() ? *inside : each;
        const std::tuple<const json&, const char*, double P::*> numbers[] = {
            {each, "width", &P::width}, {each, "height", &P::height}, {each, "module", &P::module}, {each, "slot", &P::slot}, {each, "mouth", &P::mouth},
            {each, "area", &P::area}, {each, "ix", &P::ix}, {each, "iy", &P::iy}, {each, "it", &P::it}, {each, "mass", &P::mass},
            {in, "lip", &P::lip}, {in, "inner", &P::inner}, {in, "shoulder", &P::shoulder}, {in, "depth", &P::depth}, {in, "core", &P::core}, {in, "corner", &P::corner},
            {in, "wall", &P::wall}, {in, "chamber", &P::chamber}, {in, "room", &P::room}, {in, "room_width", &P::roomWidth}, {in, "centre", &P::centre}};
        for (const auto& [from, name, member] : numbers) {
            const double value = numberOf(from, name);
            p.*member = std::isfinite(value) && value > 0.0 && value < 1e10 ? value : 0.0;
        }
        if (const auto closed = each.find("closed"); closed != each.end() && closed->is_array())
            for (const json& side : *closed)
                if (side.is_string()) {
                    const std::string word = side.get<std::string>();
                    p.closed |= word == "bottom" ? P::Bottom : word == "right" ? P::Right : word == "top" ? P::Top : word == "left" ? P::Left : 0u;
                }
        // Its words are kept as one text.
        for (std::string* word : {&p.maker, &p.name, &p.number, &p.line, &p.screw, &p.material}) std::replace(word->begin(), word->end(), '|', '/');
        if (!p.name.empty() && core::slottedSection(p)) out.push_back(std::move(p));
    }
    return out;
}

std::vector<core::SlottedProfile> slottedProfiles(const std::string& folder) {
    std::vector<core::SlottedProfile> out;
    for (const Package& each : installedPackages(folder)) {
        if (each.kind != "profiles") continue;
        const auto text = readAll(pathOf(folder + "/" + each.folder() + "/profiles.json"));
        if (!text) continue;
        if (auto some = readProfiles(*text)) out.insert(out.end(), std::make_move_iterator(some->begin()), std::make_move_iterator(some->end()));
    }
    return out;
}

}  // namespace ctrl3d::io
