#pragma once

// What the chain and the belt drives share beside their public headers.

#include <cstdint>
#include <functional>
#include <optional>

#include "ctrl3d/core/ChainDrive.h"

namespace ctrl3d::core::chain::detail {

constexpr double kPi = 3.14159265358979323846;
constexpr int kSprocket = 1, kIdler = 2, kBush = 3, kTimingPulley = 4, kVeePulley = 5, kRoller = 6, kSheave = 7;

std::string number(double v);
std::string number(double v, int digits);
Sketch on(double z);
FeatureId made(Document& part, FeatureType type, Sketch sketch, std::map<std::string, double> params, const char* name);
void closed(Sketch& sketch, const std::vector<Point2>& points);
void finish(Document& part, const std::string& material, std::map<std::string, std::string> properties);
Loop polygon(std::vector<Point2> points);
std::map<std::string, std::string> tableProperties(const std::vector<std::pair<std::string, std::string>>& rows, const std::string& kind, const std::string& title);

double valueOf(const std::map<std::string, double>& p, const char* key, double fallback = 0.0);
int countOf(const std::map<std::string, double>& p, const char* key, int fallback = 0);
void bodyParams(std::map<std::string, double>& p, const WheelBody& b);
WheelBody bodyOf(const std::map<std::string, double>& p);
void bodyForm(WheelForm& form, const WheelBody& body, double room, double rim);
Document wheelPart(const std::string& name, const std::string& material, const std::map<std::string, double>& params);

// Moves 'wheel' of the runner along (dx, dy) - 0, 0: away from the middle of the others - until its loop is
// as long as 'target' says for the length it has. Returns that length; 0, with the reason in 'error',
// when it cannot.
double closeLoop(Runner& runner, std::size_t wheel, double dx, double dy, const std::function<double(double)>& target, bool given, double step, const std::string& what, std::string& error);

// Everything an assembly of a drive is made of.
struct Making {
    struct Wheel {
        std::string name;
        std::map<std::string, double> params;
        double x = 0.0, y = 0.0, z = 0.0;  // z: where its own 0 lies
        double turn = 0.0, ratio = 0.0;
    };
    struct Piece {
        int kind = 0;
        std::string name;
        double at = 0.0;
    };
    std::vector<Wheel> wheels;
    std::vector<Document> kinds;       // the parts carried along the path
    std::vector<std::uint32_t> colors;
    std::vector<Piece> pieces;
    std::optional<Document> band;      // what lies still
    std::uint32_t bandColor = 0;
    std::vector<double> bandAt{0.0};   // beside each other along the axis
    Runner runner;
    double low = -1e6, high = 1e6;     // how far the first wheel may turn
};
Built assemble(const Making& making, const BuildOptions& options);

// A wheel that stands in an assembly, in the first one's plane.
struct Seen {
    Wheel wheel;
    std::size_t which = 0;
    double middle = 0.0;
};
std::string standingAt(const Standing& standing, const Transform& frame, double wide, double middle, bool first, double tolerance, Seen& seen);
std::string orderRound(std::vector<Seen>& seen);

}  // namespace ctrl3d::core::chain::detail

namespace ctrl3d::core::belt::detail {

// The pulleys among the wheels made by numbers.
chain::WheelForm pulleyForm(const std::map<std::string, double>& params);
std::map<std::string, std::string> pulleyProperties(const std::map<std::string, double>& params);
double pulleyPitchDiameter(const std::map<std::string, double>& params);

}  // namespace ctrl3d::core::belt::detail
