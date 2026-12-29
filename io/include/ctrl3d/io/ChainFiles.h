#pragma once

#include <string>
#include <vector>

#include "ctrl3d/core/ChainDrive.h"

namespace ctrl3d::io {

// A sprocket's outline across its axis with its bore, as a DXF file for a cutting machine.
bool writeSprocketDxf(const core::chain::Sprocket& sprocket, const std::string& path, std::string& error);

// The parts of a chain drive written into 'folder', their paths put into its components. Returns the
// files written; empty, with the reason in 'error', on failure.
std::vector<std::string> saveChainParts(core::chain::Built& built, const std::string& folder, std::string& error);

// A chain drive as files: its parts in 'folder' and the assembly that turns at 'assembly', which comes last.
std::vector<std::string> saveChainDrive(core::chain::Built built, const std::string& folder, const std::string& assembly, std::string& error);

}  // namespace ctrl3d::io
