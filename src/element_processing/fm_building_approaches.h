#pragma once

#include "../../arnis_adapter.h"
#include "building_facade.h"
#include "../floodfill_cache.h"

#include <functional>
#include <utility>

namespace arnis::element_processing::fm_building_approaches
{

// Blocks a vehicle-sized entrance or driveway approach, excluding an ordinary
// carriageway so callers can decide whether a road itself is an acceptable end.
bool drive_obstructed(const WorldEditor &editor, int x, int z);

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

// Fill the inward jambs where a mapped door sits beside a stepped wall.
void close_mapped_jambs(WorldEditor &editor, int x, int z, int nx, int nz, int floor,
		const building_facade::FacadePlan &facade, const CoordinateBitmap *passages,
		Block own_wall, const std::function<bool(int, int)> &inside,
		const std::function<bool(int, int)> &wall,
		const std::function<bool(int, int)> &flat);

} // namespace arnis::element_processing::fm_building_approaches
