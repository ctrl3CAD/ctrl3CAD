#include "ctrl3d/io/JointFiles.h"

#include <filesystem>
#include <system_error>

#include "ctrl3d/core/BuildingKind.h"
#include "ctrl3d/io/DocumentFile.h"

namespace ctrl3d::io {

namespace {

namespace fs = std::filesystem;
fs::path pathOf(const std::string& utf8) { return fs::path(std::u8string(utf8.begin(), utf8.end())); }
std::string utf8Of(const fs::path& path) {
    const std::u8string text = path.u8string();
    return std::string(text.begin(), text.end());
}

}  // namespace

std::string writeJointModel(const core::JointModel& given, const std::string& folder, std::string& error) {
    core::JointModel model = given;
    core::markBuildingKinds(model);
    std::error_code code;
    fs::path home = pathOf(folder) / pathOf(model.name);
    for (int number = 2; fs::exists(home, code); ++number) home = pathOf(folder) / pathOf(model.name + " " + std::to_string(number));
    fs::create_directories(home, code);
    if (code) {
        error = "the folder could not be made: " + utf8Of(home);
        return {};
    }
    // The assembly of the parts; the files of the parts themselves are written once.
    const auto put = [&](const core::JointModel& model, bool files, const fs::path& home) -> std::string {
    core::Document assembly(core::DocumentType::Assembly, model.name);
    for (const core::JointPart& part : model.parts) {
        const std::string path = utf8Of(home / pathOf(part.name + ".ctrl3d"));
        if (files && !save(part.part, path, error)) return {};
        for (std::size_t i = 0; i < part.places.size(); ++i) {
            core::Component component;
            component.path = path;
            component.name = part.places.size() > 1 ? part.name + " <" + std::to_string(i + 1) + ">" : part.name;
            component.placement = part.places[i];
            component.fixed = true;  // everything stands where the joint puts it
            assembly.addComponent(std::move(component));
        }
    }
    std::vector<core::Joint> joints;
    for (const core::JointSlide& each : model.slides) {
        const auto first = [&](std::size_t part) {
            std::size_t at = 0;
            for (std::size_t i = 0; i < part; ++i) at += model.parts[i].places.size();
            return at;
        };
        core::Joint joint = core::makeJoint(core::Joint::Type::Prismatic, assembly.components()[first(each.base)], assembly.components()[first(each.moving)], {each.point[0], each.point[1], each.point[2]}, {each.direction[0], each.direction[1], each.direction[2]});
        joint.id = joints.size() + 1, joint.name = each.name, joint.low = 0.0, joint.high = each.travel;
        joints.push_back(std::move(joint));
    }
    if (!joints.empty()) {
        // In, out and in again.
        std::vector<core::Pose> poses(3);
        for (std::size_t i = 0; i < poses.size(); ++i) {
            poses[i].id = i + 1, poses[i].name = std::to_string(i + 1), poses[i].seconds = model.slides.front().seconds, poses[i].hold = 0.3;
            for (std::size_t j = 0; j < joints.size(); ++j) poses[i].values.push_back({joints[j].id, i == 1 ? model.slides[j].travel : 0.0});
        }
        assembly.setJoints(std::move(joints));
        assembly.setPoses(std::move(poses));
    }
    const std::string path = utf8Of(home / pathOf(model.name + ".ctrl3dasm"));
    if (!save(assembly, path, error)) return {};
    return path;
    };
    for (const core::JointModel& each : model.also)
    {
        const fs::path at = each.apart ? home / pathOf(each.name) : home;
        if (each.apart) fs::create_directories(at, code);
        if (put(each, each.apart, at).empty()) return {};
    }
    return put(model, true, home);
}

}  // namespace ctrl3d::io
