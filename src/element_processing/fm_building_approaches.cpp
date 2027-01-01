#include "fm_building_approaches.h"

#include "../../arnis_world_editor.h"
#include "../block_definitions.h"
#include "connected_blocks.h"
#include "../fm_garden_land.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <vector>

namespace arnis::element_processing::fm_building_approaches
{

bool drive_obstructed(const WorldEditor &editor, int x, int z)
{
	return !editor.in_bounds(x, z) || editor.on_sunk_street(x, z) ||
		   editor.on_wall_footprint(x, z) || editor.on_rail_bed(x, z) ||
		   editor.is_barrier(x, z) || editor.water_at(x, z) || editor.at_skylight(x, z) ||
		   editor.mapped_trunk_at(x, z);
}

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

void close_mapped_jambs(WorldEditor &editor, int x, int z, int nx, int nz, int floor,
		const building_facade::FacadePlan &facade, const CoordinateBitmap *passages,
		Block own_wall, const std::function<bool(int, int)> &inside,
		const std::function<bool(int, int)> &wall,
		const std::function<bool(int, int)> &flat)
{
	if (nx == 0 && nz == 0)
		return;
	const auto back = std::pair{x - nx, z - nz};
	if (!inside(back.first, back.second) || wall(back.first, back.second))
		return;
	const auto lower = editor.get_block_absolute(x, floor + 1, z);
	const auto lower_name = lower ? editor.block_name(*lower) : std::nullopt;
	if (!lower_name || lower_name->find("door") == std::string::npos)
		return;
	const auto obstructs_door = [&](int px, int py, int pz) {
		const auto block = editor.get_block_absolute(px, py, pz);
		if (!block)
			return false;
		const auto name = editor.block_name(*block);
		return name && name->find("door") != std::string::npos;
	};
	for (const int side : {-1, 1}) {
		const int sx = x + side * nz;
		const int sz = z - side * nx;
		const int wx = sx + nx;
		const int wz = sz + nz;
		if (!inside(sx, sz) || !wall(wx, wz) || wall(sx, sz) ||
				obstructs_door(sx, floor + 1, sz) || obstructs_door(sx, floor + 2, sz) ||
				(passages &&
						(passages->contains(sx, sz) || passages->contains(wx, wz))) ||
				facade.is_door(sx, sz) || facade.is_door(wx, wz) ||
				facade.is_party(sx, sz) || facade.is_party(wx, wz) || flat(sx, sz) ||
				flat(wx, wz))
			continue;
		const auto course = [&](int y) -> std::optional<Block> {
			const auto block = editor.get_block_absolute(wx, y, wz);
			if (!block || block->id() == LIGHT.id() ||
					!connected_blocks::whole_block(*block, editor))
				return std::nullopt;
			return block;
		};
		const auto base = course(floor + 1);
		if (!base)
			continue;
		const Block top = course(floor + 2).value_or(own_wall);
		for (const auto &[dy, block] :
				std::array<std::pair<int, Block>, 2>{{{1, *base}, {2, top}}}) {
			const auto below = editor.get_block_absolute(sx, floor + dy - 1, sz);
			const Block supported = block == LIGHT_GRAY_CONCRETE_POWDER &&
													(!below || below->id() == AIR.id() ||
															below->id() == LIGHT.id())
											? SMOOTH_STONE
											: block;
			editor.set_block_absolute(
					supported, sx, floor + dy, sz, std::nullopt, std::nullopt);
		}
	}
}

} // namespace arnis::element_processing::fm_building_approaches
