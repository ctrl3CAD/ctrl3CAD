#pragma once

// The sheet a product of the library shows: its views with the main dimensions, those one needs to
// build it in.

#include <map>
#include <string>

#include "ctrl3d/core/ChainDrive.h"
#include "ctrl3d/core/DriveSizing.h"
#include "ctrl3d/core/RobotProgram.h"
#include "ctrl3d/core/SlottedProfile.h"
#include "ctrl3d/geom/DrawingModel.h"

namespace ctrl3d::geom {

// A motor or a gearbox made by core::drivePart and saved as 'file': from the side and from its shaft,
// an A4 sheet. 'fresh' is the sheet to start from (its standard, projection, title block).
core::Document driveDrawing(DrawingBuilder& builder, const std::string& file, const core::DriveShape& shape, const core::Sheet& fresh = {});

// A piece of an aluminium profile made by core::slottedPart and saved as 'file': its section with what
// its maker says of it, and the piece itself.
core::Document slottedDrawing(DrawingBuilder& builder, const std::string& file, const core::SlottedProfile& profile, double length, const core::Sheet& fresh = {});

// A robot standing in the assembly 'file' with its base at the origin: from the side with the space
// its flange reaches, and from above; an A3 sheet.
core::Document robotDrawing(DrawingBuilder& builder, const std::string& file, const core::robot::RobotModel& robot, const core::Sheet& fresh = {});

// A wheel of a chain or belt drive made by core::chain and saved as 'file': from its front and cut along
// its axis, dimensioned, with the table of its teeth; an A3 sheet.
core::Document wheelDrawing(DrawingBuilder& builder, const std::string& file, const std::map<std::string, double>& params, const core::Sheet& fresh = {});

}  // namespace ctrl3d::geom
