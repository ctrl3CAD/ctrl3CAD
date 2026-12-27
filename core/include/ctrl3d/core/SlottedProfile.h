#pragma once

// Aluminium profiles with T-slots, as their makers sell them (item, Bosch Rexroth, MiniTec, V-Slot...),
// and frames put together of them: bars, brackets, T-nuts and screws in the slots, caps and feet.

#include <array>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Assembly.h"
#include "ctrl3d/core/Bill.h"
#include "ctrl3d/core/Document.h"

namespace ctrl3d::core {

// A profile by its maker's catalogue. The outside, the slot and the values of the section are the
// maker's; the rooms inside are drawn so that the area and the second moments are those values.
struct SlottedProfile {
    enum Side : unsigned { Bottom = 1, Right = 2, Top = 4, Left = 8 };
    std::string name, maker, number, line, screw = "M8", material;   // screw: what goes into its slots
    double width = 40.0, height = 40.0;   // along x and y, mm
    double module = 40.0;                 // a slot in the middle of every so many mm of a side
    double slot = 8.0, mouth = 0.0;       // the slot's opening; a V-slot is wider at the face
    double lip = 4.5, inner = 20.0, shoulder = 3.0, depth = 12.0;   // under the lips: how wide, how deep before it narrows, how deep in all
    double core = 6.8, corner = 1.5;      // the hole in the middle of a module, the radius of the corners
    double wall = 1.5, chamber = 0.0;     // the closed rooms in the corners of a module
    double room = 0.0, roomWidth = 0.0;   // and between two modules, from their border towards the core
    double centre = 0.0;                  // half the room where four modules meet
    unsigned closed = 0;                  // sides without open slots
    // The maker's: mm², mm⁴ about the horizontal and the vertical axis, torsion, kg/m. 0: not said.
    double area = 0.0, ix = 0.0, iy = 0.0, it = 0.0, mass = 0.0;

    bool operator==(const SlottedProfile&) const = default;
};
// "item Profile 8 40x40 light"
std::string fullName(const SlottedProfile& profile);
// Centred on the origin. Nothing, with 'error', when its sizes make no bar.
std::optional<Profile> slottedSection(const SlottedProfile& profile, std::string* error = nullptr);
// The maker's values, those of the drawn section where the maker says none.
struct SlottedValues {
    double area = 0.0, ix = 0.0, iy = 0.0, it = 0.0, mass = 0.0;
};
SlottedValues valuesOf(const SlottedProfile& profile);
// The one called so, with or without its maker's name.
const SlottedProfile* findSlotted(const std::vector<SlottedProfile>& all, const std::string& name);

// Kept in a structural member: its numbers as parameters, its words as one text.
std::map<std::string, double> slottedParams(const SlottedProfile& profile);
std::string slottedWords(const SlottedProfile& profile);
SlottedProfile slottedOf(const std::map<std::string, double>& params, const std::string& words);

// A piece of it as a part, along Z from 0.
std::optional<Document> slottedPart(const SlottedProfile& profile, double length);

// A frame: a box with a post in every corner and beams between them at chosen heights.
struct ProfileFrameSpec {
    std::string name = "Frame";
    SlottedProfile beam;
    std::optional<SlottedProfile> post;   // the beams' when none
    double width = 1000.0, depth = 600.0, height = 800.0;   // outside, along X, Z and Y, with the feet
    std::vector<double> levels;           // more beams all round: the height of their top over the floor
    int across = 0;                       // bars from front to back in every level but the lowest
    double lowest = -1.0;                 // the top of the lowest beams over the floor (0: none, under 0: as low as brackets allow)
    bool feet = true, caps = true;
    bool flat = false;                    // beams of an oblong profile lying instead of standing on edge
    double load = 0.0;                    // N spread over a level: what the sag is worked out for
    double stock = 6000.0;                // the length the bars are bought in, mm
    std::array<double, 3> at{};           // the middle of its floor in the assembly
};
struct ProfileFramePlan {
    struct Part {
        std::string name;                 // also its file's
        Document model;
        int count = 0;
        double mass = 0.0;                // kg, each
    };
    struct Place {
        std::size_t part = 0;
        Transform at;
        std::string name;
    };
    struct Bar {
        std::string profile;
        double length = 0.0;
        int count = 0;
    };
    std::vector<Part> parts;
    std::vector<Place> places;
    std::vector<Bar> bars;                // the cut list, longest first
    std::vector<std::pair<std::string, std::vector<BarStock>>> cutting;   // by profile
    double mass = 0.0;                    // kg, all
    // The beam that bends most under the load, held at its ends as if it could turn there.
    double sag = 0.0, stress = 0.0, span = 0.0;   // mm, N/mm², mm
    std::vector<std::string> problems, warnings;
};
ProfileFramePlan planProfileFrame(const ProfileFrameSpec& spec);

}  // namespace ctrl3d::core
