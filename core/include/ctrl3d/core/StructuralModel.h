#pragma once

// A steel structure as its bars, supports and loads alone, the way a structural program takes it: what
// the checks of a frame or a whole hall are worked out with, to be worked out again by another program.
// In the coordinates of the solid model (Y up, a hall along Z); mm and N throughout.

#include <array>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "ctrl3d/core/JointReport.h"
#include "ctrl3d/core/SteelHall.h"
#include "ctrl3d/core/Toolbox.h"

namespace ctrl3d::core {

struct StructuralModel {
    using Vector = std::array<double, 3>;
    struct Node {
        Vector at{};
        std::array<bool, 6> held{};      // moves along and turns about X, Y, Z
    };
    // A profile, or a rolled beam with a haunch of the same flange and web under it.
    struct Section {
        ToolboxKind kind{};
        std::string size, name;
        double haunch = 0.0;             // mm under the beam
    };
    enum class Works { Bent, Axial, Pulled };        // all forces; only along itself; only pulled
    struct Member {
        std::string name;                // "Rafter", in English until named
        int a = 0, b = 0, section = 0;
        std::string grade;
        Vector up{};                     // its own z: where the section's height points
        Works works = Works::Bent;
        std::array<bool, 6> freeA{}, freeB{};        // released at its ends, in its own x (along it), y, z
    };
    struct LineLoad {
        int member = 0;
        Vector q{};                      // N/mm of its length
    };
    struct PointLoad {
        int node = 0;
        Vector force{}, moment{};
    };
    struct Case {
        std::string symbol, text;
        char group = 'G';                // as FrameStatics::Action::group
        std::vector<LineLoad> lines;
        std::vector<PointLoad> points;
        double heat = 0.0;               // K, of every member
    };
    struct Combination {
        std::string name;
        std::vector<std::pair<double, int>> parts;   // factor, case
        bool service = false, accident = false;
    };
    std::string name;
    bool plane = false;                  // one frame, loaded in its plane
    std::vector<Node> nodes;
    std::vector<Section> sections;
    std::vector<Member> members;
    std::vector<Case> cases;
    std::vector<Combination> combinations;
    std::vector<std::string> notes;      // what whoever reads it has to know

    double lengthOf(const Member& member) const;
    // All of a case: the forces it puts on the structure, N.
    Vector total(const Case& load) const;
};
// A section's own values: of a haunched one about its own middle axis. Units mm.
struct StructuralSection {
    double area = 0.0, Iy = 0.0, Iz = 0.0, It = 0.0;
    double low = 0.0, high = 0.0;        // from the centre of gravity to its under- and upperside
};
std::optional<StructuralSection> sectionOf(const StructuralModel::Section& section);

// One frame; nothing, with 'error', when the check refuses it.
std::optional<StructuralModel> portalStructure(const PortalFrame& frame, std::string* error = nullptr);
// The hall: every frame with its own strip of the loads, purlins, wall rails, the bracing's crosses and
// posts, the gables' posts with the wind on the gables.
std::optional<StructuralModel> hallStructure(const SteelHall& hall, std::string* error = nullptr);
// Its names, cases and notes in another language.
void nameStructure(StructuralModel& model, const Translate& translate);

}  // namespace ctrl3d::core
