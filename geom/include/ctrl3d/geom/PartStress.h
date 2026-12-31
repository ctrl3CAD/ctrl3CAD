#pragma once

// Strength of a part: how it is stressed and bent under forces on its faces and its own weight, and how
// it swings by itself. The body is filled with a regular grid of bricks, those on its surface as stiff as
// they are full; no mesh has to be made and none can fail. Stresses at a notch come out a little low on a
// coarse grid and grow as it gets finer: compare two.

#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "ctrl3d/geom/Kernel.h"

namespace ctrl3d::geom {

struct StressMaterial {
    double E = 210000.0, nu = 0.3;   // N/mm²
    double density = 7.85;           // g/cm³
};
struct StressLoad {
    std::vector<std::uint32_t> faces;      // of the mesh
    std::array<double, 3> force{};         // N, spread over all of them
    double pressure = 0.0;                 // N/mm², against them
};
struct StressInput {
    StressMaterial material;
    std::vector<std::uint32_t> held;       // faces that cannot move
    std::vector<StressLoad> loads;
    std::array<double, 3> gravity{};       // m/s²
    int cells = 60000;                     // bricks wished in the body
    int buckles = 0;                       // ways of buckling wished, worked out after the stresses
    int modes = 0;                         // natural frequencies wished; the loads are then left out
    std::function<bool(double)> progress;  // 0 to 1; false: stop
};
struct StressResult {
    std::string error;                     // empty: it worked
    std::vector<float> stress;             // equivalent (von Mises), N/mm², at every point of the mesh
    std::vector<float> moved;              // x, y, z of every point, mm
    double worst = 0.0, worstAway = 0.0;   // the largest; away from the held faces
    std::array<double, 3> worstAt{}, worstAwayAt{};
    double largest = 0.0;                  // movement, mm
    std::array<double, 3> largestAt{};
    std::array<double, 3> applied{};       // N, all loads and the weight
    double mass = 0.0;                     // kg
    double cell = 0.0;                     // a brick's edge, mm
    int cells = 0, steps = 0;
    // How many times the loads the body carries before it buckles, the least first; none: over 1000 times, or they only pull.
    std::vector<double> buckling;
    std::vector<std::vector<float>> buckled;  // the shape of each, as those below
    std::vector<double> frequencies;       // Hz
    std::vector<std::vector<float>> shapes;  // of each: x, y, z of every point, the largest 1
};
StressResult partStress(const Mesh& mesh, const StressInput& input);
// The mesh with its triangles cut down to the size of the bricks: large flat faces have points only at
// their corners, and values are given at the points.
Mesh stressMesh(const Mesh& mesh, int cells);
// The face nearest to a point.
std::uint32_t faceNear(const Mesh& mesh, const std::array<double, 3>& point);

struct StressSteel {
    const char* name;
    StressMaterial material;
    double yield;                          // N/mm²; of a brittle one half its strength
};
const std::vector<StressSteel>& stressMaterials();

// It drawn: a colour for each value from 0 (blue) to 'top' (red), moved by 'scale' times 'moved'. 'yaw'
// and 'pitch' turn it, degrees. Three bytes a point, from the top left; what is not hit is white.
struct StressView {
    double yaw = 35.0, pitch = 25.0, zoom = 1.0;
    double panX = 0.0, panY = 0.0;         // parts of the picture's height
};
std::vector<std::uint8_t> stressPicture(const Mesh& mesh, const std::vector<float>& values, double top, const std::vector<float>& moved, double scale, const StressView& view, int width, int height);
std::array<std::uint8_t, 3> stressColour(double part);  // of the scale, 0 to 1

}  // namespace ctrl3d::geom
