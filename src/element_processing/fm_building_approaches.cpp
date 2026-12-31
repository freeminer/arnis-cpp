#include "fm_building_approaches.h"

#include "../../arnis_world_editor.h"
#include "../block_definitions.h"
#include "../fm_garden_land.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <vector>

namespace arnis::element_processing::fm_building_approaches
{

void garden_walk(WorldEditor &editor, std::pair<int, int> door,
		std::pair<int, int> normal, int floor, double scale,
		const std::function<bool(int, int)> &paved,
		const std::function<bool(int, int)> &foreign)
{
	const auto [nx, nz] = normal;
	if (std::abs(nx) + std::abs(nz) != 1)
		return;

	struct WalkCell
	{
		int x;
		int y;
		int z;
	};
	std::vector<WalkCell> path;
	int previous = floor;
	const int distance = std::clamp(static_cast<int>(std::lround(11.0 * scale)), 3, 18);
	for (int d = 1; d <= distance; ++d) {
		const int x = door.first + d * nx;
		const int z = door.second + d * nz;
		const int ground = editor.get_ground_level(x, z);
		// The threshold occupies the first cell; permit a one-block grade change
		// below it without accepting a larger step down to the first paving.
		const int y = d == 1 ? std::max(ground, floor) : ground;
		if (!editor.in_bounds(x, z) || editor.on_carriageway(x, z) ||
				editor.on_sunk_street(x, z) || editor.on_wall_footprint(x, z) ||
				editor.on_rail_bed(x, z) || editor.is_barrier(x, z) ||
				editor.water_at(x, z) || editor.at_skylight(x, z) ||
				editor.mapped_trunk_at(x, z) || foreign(x, z) ||
				std::abs(ground - previous) > 1 ||
				editor.get_block_absolute(x, y + 1, z).value_or(AIR) != AIR ||
				editor.get_block_absolute(x, y + 2, z).value_or(AIR) != AIR ||
				(editor.garden_land && editor.garden_land->grounds.contains(x, z)))
			return;

		if (editor.on_mapped_path(x, z) || editor.on_pedestrian_street(x, z) ||
				paved(x, z)) {
			if (d < 3)
				return;
			for (const auto &cell : path) {
				editor.keep_door_way(cell.x, cell.z);
				editor.set_block_absolute(SMOOTH_STONE, cell.x, cell.y, cell.z,
						std::vector<Block>{AIR, GRASS_BLOCK, DIRT}, std::nullopt);
			}
			return;
		}

		if (d > 1) {
			const auto surface = editor.get_block_absolute(x, y, z);
			if (surface && *surface != AIR && *surface != GRASS_BLOCK && *surface != DIRT)
				return;
			path.push_back({x, y, z});
		}
		previous = y;
	}
}

Block retaining_course(Block base, int depth, int height, int x, int z)
{
	if (height < 5)
		return base;
	if (depth == 0 || depth == 7 || depth == 14 || depth == 21) {
		if (base == STONE_BRICKS)
			return POLISHED_ANDESITE;
		if (base == COBBLESTONE)
			return STONE_BRICKS;
		if (base == POLISHED_BLACKSTONE)
			return POLISHED_BLACKSTONE_BRICKS;
	}
	const std::int64_t pattern =
			std::int64_t{x} * 37 ^ std::int64_t{z} * 61 ^ std::int64_t{depth} * 29;
	// Rust uses rem_euclid here. C++'s remainder is negative for negative
	// coordinates, so normalize it to keep the deterministic masonry pattern
	// identical on both sides of the world origin.
	if (base == STONE_BRICKS && height > 8 && ((pattern % 19) + 19) % 19 == 0)
		return CRACKED_STONE_BRICKS;
	return base;
}

void claim_mapped_door(WorldEditor &editor, int x, int z)
{
	editor.claim_building_door(x, z);
	const int y = editor.get_ground_level(x, z);
	const auto lower = editor.get_block_with_properties_absolute(x, y + 1, z);
	const auto upper = editor.get_block_with_properties_absolute(x, y + 2, z);
	if (lower && upper && lower->block == DARK_OAK_DOOR_LOWER &&
			upper->block == DARK_OAK_DOOR_UPPER && !lower->properties &&
			!upper->properties && !lower->nbt_properties && !upper->nbt_properties) {
		editor.clear_block_absolute(x, y + 1, z);
		editor.clear_block_absolute(x, y + 2, z);
	}
}

} // namespace arnis::element_processing::fm_building_approaches
