#pragma once

// The library that is downloaded: an index of packages (robots, motors and gearboxes, parts), each a
// folder of files with its size and SHA-256, and the ones that are on this computer. Nothing here goes
// to the network: whoever does hands the bytes over, and they are checked before they are kept.

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/DriveSizing.h"
#include "ctrl3d/core/SlottedProfile.h"

namespace ctrl3d::io {

// Where the index is; each file of a package lies under "packages/<category>/<id>/" beside it.
constexpr const char* kLibraryAddress = "https://raw.githubusercontent.com/ctrl3CAD/ctrl3CAD-library/main/";
constexpr int kIndexFormat = 1;      // what this program reads

struct PackageFact {
    std::string name, unit, text;    // "Payload", "kg"; a value that is no number as its text
    std::optional<double> value;
};
struct PackageFile {
    std::string path;                // in the package's folder, with /
    std::int64_t size = 0;
    std::string sha256;              // 64 small hexadecimal digits
    bool later = false;              // a maker's model that comes when it is looked at, not with the package
    std::string from;                // the whole address of one that lies elsewhere, else empty: beside the index
};
struct Package {
    std::string id, name, maker, version, summary, note, licence, source;
    std::string category;            // "robots": the folder it is in
    std::string kind;                // "robot", "drives", "profiles", "parts"
    std::string preview;             // one of its files, a picture (empty: none)
    std::vector<PackageFact> facts;
    std::vector<std::string> products;  // the names of the products in it, when it holds more than one
    std::vector<PackageFile> files;
    std::int64_t size() const;       // of what comes with it
    std::int64_t sizeLater() const;  // of the rest
    std::string folder() const { return category + "/" + id; }
};
struct PackageIndex {
    std::string updated;             // "2026-12-26"
    std::vector<Package> packages;
    std::vector<std::string> left;   // what this program cannot use, and why
};
// An index names the stores its later files lie in, "stores": {"parker": "https://…/"}; a file says "store" and
// is there under "<package>/<its path without models/>". A store is https or a place beside the index.
// Nothing, with 'error', for a text that is no index or one of a later format. A package whose names or
// files could lead out of its folder, or that says no checksum, is left out.
std::optional<PackageIndex> readPackageIndex(const std::string& text, std::string* error = nullptr);
// The packages in a library folder of this computer.
std::vector<Package> installedPackages(const std::string& folder);

// -1, 0, 1 by the numbers in them: "1.10.0" is after "1.9".
int compareVersions(const std::string& a, const std::string& b);
enum class PackageState { Available, Installed, Newer };     // Newer: there is a later one than the installed
PackageState stateOf(const Package& package, const std::vector<Package>& installed);
// The ones with every word of 'words' in their name, maker, summary, facts or products, the best fitting first;
// 'category' and 'maker' empty: all.
std::vector<const Package*> findPackages(const std::vector<Package>& all, const std::string& words, const std::string& category = {}, const std::string& maker = {});

std::string sha256(const std::string& bytes);

// Puts a package on this computer: file by file beside its place, and there in one step when all of it
// has come. What was there before stays until then.
class PackageInstall {
public:
    PackageInstall(std::string folder, Package package);
    ~PackageInstall();               // what is not finished goes away
    PackageInstall(const PackageInstall&) = delete;
    PackageInstall& operator=(const PackageInstall&) = delete;
    // The files still to come: those of the installed version that are the same are taken from there.
    // With 'every' those too that come only when they are looked at.
    std::vector<PackageFile> missing(bool every = false) const;
    // False, with 'error', when the bytes are not that file.
    bool take(const std::string& path, const std::string& bytes, std::string* error = nullptr);
    bool finish(std::string* error = nullptr);
    const Package& package() const { return m_package; }

private:
    std::string m_folder, m_beside;
    Package m_package;
    std::vector<std::string> m_done;
    bool m_finished = false;
};
bool removePackage(const std::string& folder, const Package& package, std::string* error = nullptr);

// The motors and gearboxes of the packages in a folder, for core::driveChoices.
core::DriveCatalogue driveCatalogue(const std::string& folder);
// Of one package's drives.json; nothing, with 'error', when it is none.
std::optional<core::DriveCatalogue> readDrives(const std::string& text, std::string* error = nullptr);

// A drive as a part for 'file' (*.ctrl3d, not written here): its maker's own model when the package has one,
// unpacked beside 'file' as *.step, otherwise core::drivePart. Nothing, with 'error', when neither can be had.
std::optional<core::Document> driveDocument(const core::DriveShape& shape, const std::string& name, const std::string& file, std::string* error = nullptr);

// What a gzip file (*.stpz, *.gz) holds; nothing when it is damaged.
std::optional<std::string> unpackGzip(const std::string& bytes);

// The aluminium profiles of the packages in a folder, and those of one package's profiles.json.
std::vector<core::SlottedProfile> slottedProfiles(const std::string& folder);
std::optional<std::vector<core::SlottedProfile>> readProfiles(const std::string& text, std::string* error = nullptr);

}  // namespace ctrl3d::io
