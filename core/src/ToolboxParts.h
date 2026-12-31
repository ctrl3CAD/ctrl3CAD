#pragma once

// Inside the toolbox: the strokes its parts are drawn with, and the kinds of MachineParts.cpp.

#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/Toolbox.h"

namespace ctrl3d::core::toolbox {

Sketch on(SketchPlane plane, double offset = 0.0);
void polygon(Sketch& sketch, const std::vector<Point2>& points);
// A closed outline through the points, the corners with a radius rounded.
void rounded(Sketch& sketch, const std::vector<Point2>& points, const std::vector<double>& radii);
void hexagon(Sketch& sketch, double flats);
void slot(Sketch& sketch, double x, double y, double width, double length);
FeatureId addSketch(Document& part, Sketch sketch);
FeatureId addFeature(Document& part, FeatureType type, FeatureId sketch, std::map<std::string, double> params);
FeatureId extrude(Document& part, Sketch sketch, double depth, bool bothWays = false);
void cutThrough(Document& part, Sketch sketch, double depth);
// Turns a half section drawn on the Front plane about the Y axis.
FeatureId turn(Document& part, Sketch sketch, bool removes = false);
FeatureId turn(Document& part, const std::vector<Point2>& section, bool removes = false);
void thread(Document& part, double diameter, double pitch, double end, double threaded, bool internal);
void socket(Document& part, double flats, double depth, double top);
void nutBody(Document& part, double flats, double height, double d, double pitch);
void ring(Document& part, double bore, double outer, double height);

struct MachineKind {
    ToolboxKind kind;
    const char* id;
    const char* name;
    ToolboxGroup group;
    std::function<std::vector<std::string>()> sizes;
    std::function<std::vector<double>(const std::string& size)> lengths;  // empty: no length
    std::function<std::string(bool iso, const std::string& size, double length)> designation;
    std::function<void(Document& part, const std::string& size, double length)> build;
};
const std::vector<MachineKind>& machineKinds();
const MachineKind* machineKind(ToolboxKind kind);

// A line of a bearing table.
struct BearingRow {
    std::string name;
    double d = 0, D = 0, B = 0;  // B: the width of the whole; of a tapered one its T
    double C = 0, C0 = 0;
    std::vector<double> more;    // what the kind has besides, in its table's order
};
const std::vector<BearingRow>& bearingRows(ToolboxKind kind);
const BearingRow* bearingRow(ToolboxKind kind, const std::string& size);

// The numbers of a size of the other kinds the calculations need; empty for a size there is not.
//   LockingAssembly    shaft, bore, width, screw, how many screws
//   BellowsCoupling    torque N·m, outside diameter, length, bore, clamp length
//   DiscCoupling       torque N·m, outside diameter, length, bore, hub length
//   CompressionSpring  wire, mean diameter, active coils, free length
//   ORing              inside diameter, cord
//   ShockAbsorber      thread, stroke, body, rod
//   Cylinder, CompactCylinder, MiniCylinder  bore, rod
std::vector<double> machineRow(ToolboxKind kind, const std::string& size);
// Of a cylinder the body, bored, or the rod with its piston, drawn in, both where the whole one has them.
std::optional<Document> cylinderPiece(ToolboxKind kind, const std::string& size, double stroke, bool rod);
double cylinderBody(const std::string& size);  // ISO 15552: from cover to cover without the stroke

}  // namespace ctrl3d::core::toolbox
