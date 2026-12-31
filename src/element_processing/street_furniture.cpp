#include "street_furniture.h"

#include "../block_definitions.h"
#include "connected_blocks.h"
#include "road_mask_search.h"
#include "surfaces.h"
#include "../ground_decoration.h"
#include "../map_transformation/rotate/rotator.h"
#include "structure_kit.h"
#include "../strict_parse.h"
#include "../bresenham.h"
#include "../unicode_text.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <utility>

namespace arnis::street_furniture
{
namespace
{
constexpr int ROAD_FRAME_RADIUS = 8;
constexpr int PATH_SHIFT = 3;
constexpr double PI = 3.14159265358979323846;

std::string tag(const tags_t &tags, const char *key)
{
	return tags.get(key);
}

std::pair<bool, std::pair<int, int>> road_frame(
		int x, int z, const RoadMaskBitmap &road_mask, std::uint64_t seed)
{
	double n = 0, sx = 0, sz = 0, sxx = 0, szz = 0;
	for (int dz = -ROAD_FRAME_RADIUS; dz <= ROAD_FRAME_RADIUS; ++dz)
		for (int dx = -ROAD_FRAME_RADIUS; dx <= ROAD_FRAME_RADIUS; ++dx) {
			if (dx * dx + dz * dz > ROAD_FRAME_RADIUS * ROAD_FRAME_RADIUS ||
					!road_mask.contains(x + dx, z + dz))
				continue;
			const double fx = dx, fz = dz;
			++n;
			sx += fx;
			sz += fz;
			sxx += fx * fx;
			szz += fz * fz;
		}
	if (n < 3) {
		const bool along_x = seed % 2 == 0;
		const int side = seed % 4 < 2 ? 1 : -1;
		return {along_x, along_x ? std::pair{0, side} : std::pair{side, 0}};
	}
	const double mx = sx / n, mz = sz / n;
	const bool along_x = sxx / n - mx * mx >= szz / n - mz * mz;
	auto sign = [](double v) { return v < 0 ? -1 : 1; };
	return {along_x, along_x ? std::pair{0, sign(mz)} : std::pair{sign(mx), 0}};
}

std::pair<int, int> frame_cell(
		int x, int z, bool along_x, std::pair<int, int> toward, int a, int d)
{
	const int ax = along_x ? 1 : 0, az = along_x ? 0 : 1;
	return {x + ax * a - toward.first * d, z + az * a - toward.second * d};
}

std::pair<int, int> unit_step(double dx, double dz)
{
	if (std::abs(dx) > std::abs(dz))
		return {dx > 0 ? 1 : dx < 0 ? -1 : 0, 0};
	return {0, dz > 0 ? 1 : dz < 0 ? -1 : 0};
}

std::optional<std::pair<int, int>> mapped_outlook(const tags_t &tags)
{
	const auto direction = tag(tags, "direction");
	const auto bearing = map_transformation::rotate::compass_bearing_degrees(direction);
	if (!bearing)
		return std::nullopt;
	const double radians = *bearing * PI / 180.0;
	return unit_step(std::sin(radians), -std::cos(radians));
}

std::optional<std::pair<int, int>> path_outlook(
		int x, int z, const RoadMaskBitmap &road_mask)
{
	if (road_mask.contains(x, z))
		return road_frame(x, z, road_mask, 0).second;
	if (const auto road = element_processing::get_nearest_road_block(x, z, 4, road_mask))
		return unit_step(road->first - x, road->second - z);
	return std::nullopt;
}

using CellsAt = std::function<std::vector<std::pair<int, int>>(
		std::pair<int, int>, std::pair<int, int>)>;

std::optional<std::pair<std::pair<int, int>, std::pair<int, int>>> beside_path(
		WorldEditor &editor, const RoadMaskBitmap &road_mask,
		std::pair<int, int> origin, std::optional<std::pair<int, int>> look,
		const CellsAt &covers, const std::function<bool(int, int)> &stands)
{
	const auto [x, z] = origin;
	const auto toward = look ? look : path_outlook(x, z, road_mask);
	const auto drawn = covers(origin, toward.value_or(std::pair{0, 1}));
	std::array<std::pair<int, int>, 4> sides{{{0, 1}, {1, 0}, {0, -1}, {-1, 0}}};
	auto walk = [&](int cx, int cz) {
		return road_mask.contains(cx, cz) && !editor.on_carriageway(cx, cz);
	};
	auto passed = [&](const auto &side) {
		const auto [dx, dz] = side;
		for (int d = 0; d <= 4; ++d)
			for (int a = -3; a <= 3; ++a)
				if (!walk(x + dx * d + dz * a, z + dz * d + dx * a))
					return false;
		return true;
	};
	if (std::none_of(drawn.begin(), drawn.end(),
				[&](const auto &p) { return road_mask.contains(p.first, p.second); }) ||
			std::any_of(sides.begin(), sides.end(), passed))
		return std::nullopt;

	const int level = editor.get_absolute_y(x, 0, z);
	auto open = [&](int cx, int cz) {
		return editor.in_bounds(cx, cz) && editor.owns(cx, cz) &&
			   !editor.is_barrier(cx, cz) && !editor.on_wall_footprint(cx, cz) &&
			   !editor.water_at(cx, cz) &&
			   !editor.check_for_block(cx, 0, cz,
					   std::optional<std::vector<Block>>({block_definitions::WATER}));
	};
	auto free = [&](int cx, int cz, int y) {
		const auto above = editor.get_block_absolute(cx, y + 1, cz);
		return open(cx, cz) && stands(cx, cz) && editor.get_absolute_y(cx, 0, cz) == y &&
			   (!above || ground_decoration::is_undergrowth(*above)) &&
			   !editor.in_clear_corridor(cx, cz) && !editor.in_door_way(cx, cz) &&
			   !editor.keeps_a_pit(cx, cz, [](int, int) { return false; });
	};
	std::stable_sort(sides.begin(), sides.end(), [&](const auto &a, const auto &b) {
		const auto preferred = [&](const auto &side) {
			return look && *look == std::pair{-side.first, -side.second};
		};
		return preferred(a) > preferred(b);
	});
	const bool driven = std::any_of(drawn.begin(), drawn.end(),
			[&](const auto &p) { return editor.on_carriageway(p.first, p.second); });
	auto search = [&](const std::function<bool(int, int)> &onto)
			-> std::optional<std::pair<std::pair<int, int>, std::pair<int, int>>> {
		for (int d = 1; d <= PATH_SHIFT; ++d)
			for (const auto &[dx, dz] : sides) {
				const std::pair<int, int> spot{x + dx * d, z + dz * d};
				const int y = editor.get_absolute_y(spot.first, 0, spot.second);
				const std::pair<int, int> back{-dx, -dz};
				if (std::abs(y - level) > 1)
					continue;
				bool clear = true;
				for (int s = 1; s < d; ++s)
					clear &= open(x + dx * s, z + dz * s);
				if (!clear)
					continue;
				const auto cells = covers(spot, look.value_or(back));
				if (std::all_of(cells.begin(), cells.end(), [&](const auto &p) {
						return onto(p.first, p.second) && free(p.first, p.second, y);
					}))
					return std::pair{spot, back};
			}
		return std::nullopt;
	};
	auto beside = [&](int cx, int cz) { return !road_mask.contains(cx, cz); };
	if (auto result = search([&](int cx, int cz) {
			return beside(cx, cz) && !editor.surface_is_sealed(cx, cz);
		});
			result)
		return result;
	if (auto result = search(beside); result)
		return result;
	if (driven)
		return search([&](int cx, int cz) { return !editor.on_carriageway(cx, cz); });
	return std::nullopt;
}

std::pair<Block, Block> bench_blocks(const tags_t &tags)
{
	const auto material = tag(tags, "material");
	if (material == "stone" || material == "concrete" || material == "granite" ||
			material == "brick" || material == "sandstone")
		return {STONE_BRICK_STAIRS, STONE_BRICK_SLAB};
	if (material == "metal" || material == "steel" || material == "iron" ||
			material == "aluminium")
		return {POLISHED_ANDESITE_STAIRS, POLISHED_ANDESITE_SLAB};
	return {OAK_STAIRS, OAK_SLAB};
}

void post(WorldEditor &editor, const Block &block, int x, int z, int top)
{
	const int ground = editor.get_absolute_y(x, 0, z);
	for (int y = ground + 1; y <= top; ++y)
		editor.set_block_absolute(block, x, y, z);
}

enum class ShelterKind
{
	Transit,
	Pavilion,
	PavilionTable,
	LeanTo
};

std::optional<ShelterKind> shelter_kind(const tags_t &tags)
{
	const auto type = tag(tags, "shelter_type");
	if (type == "public_transport")
		return ShelterKind::Transit;
	if (type == "rock_shelter")
		return std::nullopt;
	if (type == "lean_to" || type == "basic_hut" || type == "weather_shelter" ||
			type == "field_shelter" || type == "changing_rooms")
		return ShelterKind::LeanTo;
	if (type == "gazebo" || type == "sun_shelter" || type == "pavilion")
		return ShelterKind::Pavilion;
	if (tag(tags, "bus") == "yes" || tags.contains("public_transport") ||
			tag(tags, "highway") == "bus_stop")
		return ShelterKind::Transit;
	return ShelterKind::PavilionTable;
}

void transit_shelter(WorldEditor &editor, int x, int z, int base, bool along_x,
		std::pair<int, int> toward)
{
	auto cell = [&](int a, int d) { return frame_cell(x, z, along_x, toward, a, d); };
	for (const auto &[gx, gz] : [&] {
			 std::vector<std::pair<int, int>> v;
			 for (int a = -2; a <= 2; ++a)
				 v.push_back(cell(a, 1));
			 v.push_back(cell(-2, 0));
			 v.push_back(cell(2, 0));
			 return v;
		 }()) {
		const int ground = editor.get_absolute_y(gx, 0, gz);
		for (int y = ground + 1; y <= base + 2; ++y)
			connected_blocks::place_connected(editor, GLASS_PANE, gx, y, gz);
	}
	for (int a = -1; a <= 1; ++a) {
		const auto [bx, bz] = cell(a, 0);
		editor.set_block_absolute(OAK_SLAB_TOP, bx, base + 1, bz);
	}
	for (int a = -2; a <= 2; ++a)
		for (int d = 0; d <= 1; ++d) {
			const auto [rx, rz] = cell(a, d);
			editor.set_block_absolute(SMOOTH_STONE_SLAB, rx, base + 3, rz);
		}
}

BlockWithProperties hip_stair(int dx, int dz, int radius)
{
	using F = StairFacing;
	using S = StairShape;
	F facing;
	S shape = S::Straight;
	const int x_edge = dx == 0 ? 0 : (dx > 0 ? 1 : -1);
	const int z_edge = dz == 0 ? 0 : (dz > 0 ? 1 : -1);
	if (std::abs(dx) == radius && std::abs(dz) == radius) {
		if (x_edge > 0 && z_edge > 0) {
			facing = F::North;
			shape = S::OuterLeft;
		} else if (x_edge < 0 && z_edge > 0) {
			facing = F::North;
			shape = S::OuterRight;
		} else if (x_edge > 0) {
			facing = F::South;
			shape = S::OuterRight;
		} else {
			facing = F::South;
			shape = S::OuterLeft;
		}
	} else if (z_edge > 0)
		facing = F::North;
	else if (z_edge < 0)
		facing = F::South;
	else if (x_edge > 0)
		facing = F::West;
	else
		facing = F::East;
	return create_stair_with_properties(SPRUCE_STAIRS, facing, shape);
}

void pavilion(WorldEditor &editor, int x, int z, int base)
{
	for (const auto &[dx, dz] : {std::pair{-2, -2}, {2, -2}, {-2, 2}, {2, 2}})
		post(editor, SPRUCE_FENCE, x + dx, z + dz, base + 3);
	for (int radius = 1; radius <= 2; ++radius) {
		const int y = base + 6 - radius;
		for (int dz = -radius; dz <= radius; ++dz)
			for (int dx = -radius; dx <= radius; ++dx)
				if (std::max(std::abs(dx), std::abs(dz)) == radius)
					editor.set_block_with_properties_absolute(hip_stair(dx, dz, radius),
							x + dx, y, z + dz, std::nullopt, std::nullopt);
	}
	editor.set_block_absolute(SPRUCE_PLANKS, x, base + 5, z);
	editor.set_block_absolute(SPRUCE_SLAB, x, base + 6, z);
}

void picnic_table_impl(WorldEditor &editor, int x, int z, int base, bool along_x)
{
	const auto &loose = ground_decoration::loose_plant_blocks();
	const auto &stacked = ground_decoration::stacked_plant_parts();
	for (int a = -1; a <= 1; ++a)
		for (int side = -1; side <= 1; ++side) {
			const auto [cx, cz] =
					along_x ? std::pair{x + a, z + side} : std::pair{x + side, z + a};
			editor.set_block_absolute(side == 0 ? OAK_SLAB_TOP : OAK_SLAB, cx, base + 1,
					cz, &loose, nullptr);
			editor.set_block_absolute(AIR, cx, base + 2, cz, &stacked, nullptr);
		}
}

void lean_to(WorldEditor &editor, int x, int z, int base, bool along_x,
		std::pair<int, int> toward)
{
	auto cell = [&](int a, int d) { return frame_cell(x, z, along_x, toward, a, d); };
	for (int a = -2; a <= 2; ++a)
		for (int d = 0; d <= 2; ++d)
			if (std::abs(a) == 2 || d == 2) {
				const auto [cx, cz] = cell(a, d);
				post(editor, SPRUCE_PLANKS, cx, cz, base + 2);
			}
	for (int a = -1; a <= 1; ++a) {
		const auto [bx, bz] = cell(a, 1);
		editor.set_block_absolute(SPRUCE_SLAB, bx, base + 1, bz);
	}
	for (int a = -2; a <= 2; ++a)
		for (int d = -1; d <= 2; ++d) {
			const auto [rx, rz] = cell(a, d);
			editor.set_block_absolute(SPRUCE_SLAB, rx, base + 3, rz);
		}
}
} // namespace

void picnic_table(WorldEditor &editor, int x, int z, int base, bool along_x)
{
	picnic_table_impl(editor, x, z, base, along_x);
}

void generate_bench(WorldEditor &editor, const tags_t &tags, std::uint64_t id,
		std::pair<int, int> position, int base, const RoadMaskBitmap &road_mask,
		const std::function<bool(int, int)> &stands)
{
	const auto seat_text = tag(tags, "seats");
	const std::string_view seat_view(seat_text);
	const auto [seat_begin, seat_end] = unicode_text::trim_whitespace(seat_view);
	const auto parsed_seats =
			strict_parse::i32(seat_view.substr(seat_begin, seat_end - seat_begin));
	int lo = -1, hi = 1;
	if (parsed_seats == 1) {
		lo = hi = 0;
	} else if (parsed_seats == 2) {
		lo = 0;
		hi = 1;
	} else if (parsed_seats && *parsed_seats >= 5) {
		lo = -2;
		hi = 2;
	}
	const auto look = mapped_outlook(tags);
	auto outlook = look ? look : path_outlook(position.first, position.second, road_mask);
	int x = position.first, z = position.second;
	if (base == editor.get_absolute_y(x, 0, z)) {
		const CellsAt row = [=](std::pair<int, int> at, std::pair<int, int> facing) {
			std::vector<std::pair<int, int>> cells;
			for (int a = lo; a <= hi; ++a)
				cells.emplace_back(at.first + std::abs(facing.second) * a,
						at.second + std::abs(facing.first) * a);
			return cells;
		};
		if (const auto shift =
						beside_path(editor, road_mask, {x, z}, look, row, stands)) {
			x = shift->first.first;
			z = shift->first.second;
			base = editor.get_absolute_y(x, 0, z);
			if (!look)
				outlook = shift->second;
		}
	}
	const bool backrest = tag(tags, "backrest") != "no";
	const bool has_back = outlook.has_value() && backrest;
	const auto [fx, fz] =
			outlook.value_or(id % 2 == 0 ? std::pair{0, 1} : std::pair{1, 0});
	int ax = std::abs(fz), az = std::abs(fx);
	if (!(stands(x - ax, z - az) && stands(x + ax, z + az)) && stands(x - az, z - ax) &&
			stands(x + az, z + ax))
		std::swap(ax, az);
	const bool aligned_back = has_back && ax == std::abs(fz) && az == std::abs(fx);
	const int ground = editor.get_absolute_y(x, 0, z);
	auto fits = [&](int cx, int cz) {
		if (cx == x && cz == z)
			return true;
		const auto above = editor.get_block_absolute(cx, base + 1, cz);
		return stands(cx, cz) && (!above || ground_decoration::is_undergrowth(*above)) &&
			   (base != ground || editor.get_absolute_y(cx, 0, cz) == ground);
	};
	auto room = [&](int step) {
		int count = 0;
		for (int a = 1; a <= hi - lo; ++a) {
			if (!fits(x + ax * a * step, z + az * a * step))
				break;
			++count;
		}
		return count;
	};
	const int down = room(-1), up = room(1);
	const int low = std::max(-down, std::min(lo, up - (hi - lo)));
	const int high = std::min(up, low + (hi - lo));
	std::vector<std::pair<int, int>> row;
	for (int a = low; a <= high; ++a)
		row.emplace_back(x + ax * a, z + az * a);
	const auto [stairs, slab] = bench_blocks(tags);
	const std::vector<Block> blacklist{OAK_LOG, SPRUCE_LOG};
	auto facing = [](int dx, int dz) {
		if (dx > 0)
			return StairFacing::East;
		if (dx < 0)
			return StairFacing::West;
		if (dz > 0)
			return StairFacing::South;
		return StairFacing::North;
	};
	for (std::size_t i = 0; i < row.size(); ++i) {
		const auto [cx, cz] = row[i];
		BlockWithProperties block = BlockWithProperties::simple(slab);
		if (aligned_back) {
			block = create_stair_with_properties(
					stairs, facing(-fx, -fz), StairShape::Straight);
		} else if (row.size() > 1 && (i == 0 || i + 1 == row.size())) {
			const int out = i == 0 ? -1 : 1;
			block = top_stair(create_stair_with_properties(
					stairs, facing(ax * out, az * out), StairShape::Straight));
		} else if (row.size() > 1) {
			block = slab == OAK_SLAB ? BlockWithProperties::simple(OAK_SLAB_TOP)
									 : structure_kit::top_slab(slab);
		}
		editor.set_block_with_properties_absolute(
				block, cx, base + 1, cz, std::nullopt, blacklist);
		editor.set_block_absolute(AIR, cx, base + 2, cz,
				&ground_decoration::stacked_plant_parts(), nullptr);
	}
	std::vector<std::tuple<int, int, int>> placed;
	placed.reserve(row.size());
	for (const auto &[cx, cz] : row)
		placed.emplace_back(cx, base + 1, cz);
	editor.register_furniture(std::move(placed));
}

void generate_bench_line(WorldEditor &editor, const ProcessedWay &way)
{
	const auto [stairs, slab] = bench_blocks(way.tags);
	(void)stairs;
	std::vector<std::tuple<int, int, int>> placed;
	for (std::size_t i = 1; i < way.nodes.size(); ++i)
		for (const auto &point : bresenham_line(way.nodes[i - 1].x, 0, way.nodes[i - 1].z,
					 way.nodes[i].x, 0, way.nodes[i].z)) {
			const int x = std::get<0>(point);
			const int z = std::get<2>(point);
			const int y = editor.get_absolute_y(x, 1, z);
			if (editor.on_carriageway(x, z) ||
					std::find(placed.begin(), placed.end(), std::tuple{x, y, z}) !=
							placed.end())
				continue;
			editor.set_block_absolute(slab, x, y, z, nullptr, nullptr);
			placed.emplace_back(x, y, z);
		}
	editor.register_furniture(std::move(placed));
}

void generate_picnic_table(WorldEditor &editor, const ProcessedNode &node,
		const RoadMaskBitmap &road_mask, const CoordinateBitmap &building_footprints)
{
	const CellsAt footprint = [](std::pair<int, int> at, std::pair<int, int>) {
		std::vector<std::pair<int, int>> cells;
		for (int dx = -1; dx <= 1; ++dx)
			for (int dz = -1; dz <= 1; ++dz)
				cells.emplace_back(at.first + dx, at.second + dz);
		return cells;
	};
	const auto outside = [&](int x, int z) {
		return !building_footprints.contains(x, z);
	};
	const auto moved = beside_path(
			editor, road_mask, {node.x, node.z}, std::nullopt, footprint, outside);
	const auto &[x, z] = moved ? moved->first : std::pair{node.x, node.z};
	const int base = editor.get_absolute_y(x, 0, z);
	const auto cells = footprint({x, z}, {0, 1});
	for (const auto &[cx, cz] : cells) {
		const auto above = editor.get_block_absolute(cx, base + 1, cz);
		if (editor.get_absolute_y(cx, 0, cz) != base ||
				(above && !ground_decoration::is_undergrowth(*above)) ||
				editor.on_carriageway(cx, cz) || !outside(cx, cz))
			return;
	}
	const auto [along_x, toward] = road_frame(x, z, road_mask, node.id);
	(void)toward;
	picnic_table(editor, x, z, base, along_x);
	std::vector<std::tuple<int, int, int>> placed;
	for (const auto &[cx, cz] : cells)
		placed.emplace_back(cx, base + 1, cz);
	editor.register_furniture(std::move(placed));
}

void generate_bicycle_parking_area(WorldEditor &editor, const ProcessedElement &element,
		const std::vector<std::pair<int32_t, int32_t>> &area)
{
	if (const auto surface = tag(element.tags(), "surface"); !surface.empty()) {
		if (const auto blocks = surfaces::get_blocks_for_surface(surface);
				!blocks.empty())
			for (const auto &[x, z] : area)
				editor.set_block(blocks.front(), x, 0, z);
	}
	const auto parking = tag(element.tags(), "bicycle_parking");
	const bool covered = tag(element.tags(), "covered") == "yes" || parking == "shed" ||
						 parking == "building";
	if (!covered)
		return;
	for (const auto &node : element.nodes())
		for (int y = 1; y <= 3; ++y)
			editor.set_block(SPRUCE_FENCE, node.x, y, node.z);
	for (const auto &[x, z] : area)
		editor.set_block(SMOOTH_STONE_SLAB, x, 4, z);
}

void generate_shelter_node(
		WorldEditor &editor, const ProcessedNode &node, const RoadMaskBitmap &road_mask)
{
	const auto kind = shelter_kind(node.tags);
	if (!kind)
		return;
	const auto [along_x, toward] = road_frame(node.x, node.z, road_mask, node.id);
	int x = node.x, z = node.z;
	if (*kind == ShelterKind::Pavilion || *kind == ShelterKind::PavilionTable) {
		for (int distance = 0; distance <= 3; ++distance) {
			const int candidate_x = node.x - toward.first * distance;
			const int candidate_z = node.z - toward.second * distance;
			bool clear = true;
			for (int dz = -2; dz <= 2 && clear; ++dz)
				for (int dx = -2; dx <= 2; ++dx)
					if (road_mask.contains(candidate_x + dx, candidate_z + dz)) {
						clear = false;
						break;
					}
			if (clear) {
				x = candidate_x;
				z = candidate_z;
				break;
			}
		}
	}
	const int base = editor.get_absolute_y(x, 0, z);
	switch (*kind) {
	case ShelterKind::Transit:
		transit_shelter(editor, node.x, node.z, base, along_x, toward);
		break;
	case ShelterKind::Pavilion:
		pavilion(editor, x, z, base);
		break;
	case ShelterKind::PavilionTable:
		pavilion(editor, x, z, base);
		picnic_table(editor, x, z, base, along_x);
		break;
	case ShelterKind::LeanTo:
		lean_to(editor, node.x, node.z, base, along_x, toward);
		break;
	}
}

} // namespace arnis::street_furniture
