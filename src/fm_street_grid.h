#pragma once

#include "../../arnis_types.h"

#include <cstddef>
#include <functional>
#include <vector>

namespace arnis::fm_street_grid
{

// Aligns gently drifting, at-grade road nodes to their shared grid lines while
// preserving junctions, bridges, rail-adjacent streets and water-side geometry.
std::size_t straighten_streets(std::vector<ProcessedElement> &elements,
		const std::function<bool(int, int)> &near_water);

} // namespace arnis::fm_street_grid
