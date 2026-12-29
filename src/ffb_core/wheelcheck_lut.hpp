#pragma once

#include <filesystem>
#include <istream>
#include <string>

#include "config/car_config.hpp"

namespace gta6sim::ffb {

/**
 * Parses a WheelCheck / Assetto Corsa .lut ('in|out') or .csv ('in,out') stream
 * into a Curve2D<32> lookup table.
 *
 * Skips blank lines, '#' / '//' comments, and an optional text header row.
 * Validates finite values in [0, 1] and monotonic non-decreasing input axis.
 * Downsamples uniformly to 32 points (preserving exact endpoints) when > 32 rows exist.
 */
bool parse_wheelcheck_lut(std::istream& in, config::Curve2D<32>& out_lut, std::string& err);

/**
 * Loads and parses a WheelCheck .lut / .csv file from disk into Curve2D<32>.
 */
bool load_wheelcheck_lut_csv(const std::filesystem::path& path,
                             config::Curve2D<32>& out_lut,
                             std::string& err);

} // namespace gta6sim::ffb
