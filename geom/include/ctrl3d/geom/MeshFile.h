#pragma once

// Meshes from files: an STL file (binary or text, in mm) read as a mesh, the triangles of one colour
// one face (a binary file's attribute 0x8000 | RGB555 gives a triangle's colour), the sharp edges
// found for drawing; and a mesh simplified to fewer triangles keeping its shape (quadric error
// edge collapse, each colour on its own, the borders kept).

#include <cstdint>
#include <string>

#include "ctrl3d/geom/Kernel.h"

namespace ctrl3d::geom {

// The mesh of an STL file; empty with 'error' set when it cannot be read.
Mesh readStl(const std::string& path, std::string* error = nullptr);
// Its triangles down to about 'triangles' (Garland and Heckbert's quadric error metric).
Mesh simplifyMesh(const Mesh& mesh, std::size_t triangles);
// Its edges where the faces meet at more than 'angleDegrees', and its open borders, as polylines.
void findSharpEdges(Mesh& mesh, double angleDegrees = 35.0);
// The volume a closed mesh holds, mm3.
double meshVolume(const Mesh& mesh);
// Writes it as a binary STL, each face's colour in its triangles' attribute.
bool writeColouredStl(const Mesh& mesh, const std::string& path);

// A mesh for a web page: binary glTF 2.0 (*.glb) in metres, a material for each colour, smooth within a
// face and sharp between them. Kept small: corners as 16-bit and normals as 8-bit numbers
// (KHR_mesh_quantization, which three.js and model-viewer read). 'plain' is the colour of what has none.
std::string glbOf(const Mesh& mesh, std::uint32_t plain = 0xFFB4B8BD);
bool writeGlb(const Mesh& mesh, const std::string& path, std::uint32_t plain = 0xFFB4B8BD);

}  // namespace ctrl3d::geom
