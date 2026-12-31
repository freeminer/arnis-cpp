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

// Dress exposed, tall plinths with the same material-family courses as Rust.
Block retaining_course(Block base, int depth, int height, int x, int z);

// Let building facades own mapped entrances and remove only the default pair
// if the standalone node was rendered first.
void claim_mapped_door(WorldEditor &editor, int x, int z);

} // namespace arnis::element_processing::fm_building_approaches
