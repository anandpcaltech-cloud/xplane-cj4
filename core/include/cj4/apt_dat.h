// Reads airports and runways from an X-Plane apt.dat file.
#pragma once

#include <atomic>
#include <istream>

#include "cj4/fms.h"

namespace cj4 {

/// Adds every land airport's runways to `out`. Stops early once `cancel` becomes true.
/// Returns the number of runway ends read. Lines that do not parse are skipped.
std::size_t readRunways(std::istream& file, StaticNavDatabase& out,
                        const std::atomic<bool>& cancel);

}  // namespace cj4
