#pragma once

#include "../../arnis_adapter.h"

#include <functional>
#include <utility>

namespace arnis::element_processing::fm_building_approaches
{

// Lay a short, collision-safe walk from an elevated porch to mapped paving.
// The route is intentionally committed only after it reaches a real path.
void garden_walk(WorldEditor &editor, std::pair<int, int> door,
		std::pair<int, int> normal, int floor, double scale,
		const std::function<bool(int, int)> &paved,
		const std::function<bool(int, int)> &foreign);

} // namespace arnis::element_processing::fm_building_approaches
