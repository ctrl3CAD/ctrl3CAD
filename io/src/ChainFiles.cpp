#include "ctrl3d/io/ChainFiles.h"

#include <filesystem>

#include "ctrl3d/io/DocumentFile.h"
#include "ctrl3d/io/Dxf.h"

namespace ctrl3d::io {

namespace {

namespace fs = std::filesystem;
fs::path pathOf(const std::string& utf8) { return fs::path(std::u8string(utf8.begin(), utf8.end())); }
std::string utf8Of(const fs::path& path) {
    const std::u8string text = path.u8string();
    return std::string(text.begin(), text.end());
}

}  // namespace

bool writeSprocketDxf(const core::chain::Sprocket& sprocket, const std::string& path, std::string& error) {
    error = core::chain::problem(sprocket);
    if (!error.empty()) return false;
    core::FlatDrawing drawing;
    drawing.outlines.push_back(core::chain::toothLoop(sprocket));
    if (sprocket.body.bush.empty() && sprocket.body.bore > 0.0) {
        core::gear::Spec hole;
        hole.module = std::max(1.0, sprocket.body.bore / 10.0), hole.teeth = 60, hole.bore = sprocket.body.bore, hole.shaft = sprocket.body.shaft;
        drawing.outlines.push_back(core::gear::shaftLoop(hole));
    }
    if (!writeDxf(drawing, path)) {
        error = "the file could not be written: " + path;
        return false;
    }
    return true;
}

std::vector<std::string> saveChainParts(core::chain::Built& built, const std::string& folder, std::string& error) {
    std::error_code ec;
    fs::create_directories(pathOf(folder), ec);
    std::vector<std::string> written;
    const fs::path where = fs::absolute(pathOf(folder), ec);
    for (const core::chain::Built::File& file : built.files) {
        const std::string path = utf8Of(where / pathOf(file.name + ".ctrl3d"));
        if (!save(file.part, path, error)) return {};
        written.push_back(path);
    }
    if (written.empty()) error = "there is nothing to save";
    for (std::size_t i = 0; i < built.components.size() && !written.empty(); ++i) built.components[i].path = written[static_cast<std::size_t>(built.fileOf[i])];
    return written;
}

std::vector<std::string> saveChainDrive(core::chain::Built built, const std::string& folder, const std::string& assembly, std::string& error) {
    std::vector<std::string> written = saveChainParts(built, folder, error);
    if (written.empty()) return {};
    core::Document set(core::DocumentType::Assembly, utf8Of(pathOf(assembly).stem()));
    if (!set.setAssembly(built.components, {}) || !set.setJoints(built.joints)) {
        error = "the joints of the drive could not be made";
        return {};
    }
    set.setPoses(built.poses);
    if (!save(set, assembly, error)) return {};
    written.push_back(assembly);
    return written;
}

}  // namespace ctrl3d::io
