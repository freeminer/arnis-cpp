#include "public_space.h"

#include "../../../arnis_world_editor.h"
#include "../args.h"
#include "../floodfill_cache.h"
#include "../osm_parser.h"
#include "highways.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace arnis::element_processing::public_space
{
namespace
{
constexpr std::array<Cell, 4> SIDES{{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};

std::optional<std::string_view> tag(const ProcessedWay &way, std::string_view key)
{
	auto it = way.tags.find(std::string(key));
	return it == way.tags.end() ? std::nullopt
								: std::optional<std::string_view>(it->second);
}

bool protected_cell(const world_editor::WorldEditor &editor, int x, int z)
{
	return editor.on_wall_footprint(x, z) || editor.on_carriageway(x, z) ||
		   editor.on_sunk_street(x, z) || editor.on_rail_bed(x, z) ||
		   editor.water_at(x, z) || editor.at_skylight(x, z) ||
		   editor.nested_area_owns(x, z);
}
} // namespace

bool at_grade(const ProcessedWay &way)
{
	for (const auto key :
			{"bridge", "tunnel", "ford", "covered", "indoor", "embankment", "cutting"}) {
		auto value = tag(way, key);
		if (value && *value != "no")
			return false;
	}
	for (const auto key : {"incline", "building", "building:part", "steps", "ele"})
		if (way.tags.contains(key))
			return false;
	for (const auto key : {"level", "layer"}) {
		auto value = tag(way, key);
		if (value && *value != "0")
			return false;
	}
	return true;
}

void note_squares(world_editor::WorldEditor &editor,
		const std::vector<ProcessedElement> &elements, const FloodFillCache &cache,
		const Args &args)
{
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		terrace(editor, way, cache, args);
		const auto highway = tag(way, "highway");
		if ((highway != "pedestrian" && highway != "footway") ||
				tag(way, "area") != "yes" || highways::area_under_ground(way.tags))
			continue;
		const auto cells = cache.get_or_compute(way, args.timeout);
		if (!cells)
			continue;
		for (const auto &[x, z] : *cells)
			if (!editor.nested_area_owns(x, z))
				editor.register_pedestrian(x, z);
	}
}

void terrace(world_editor::WorldEditor &editor, const ProcessedWay &way,
		const FloodFillCache &cache, const Args &args)
{
	const auto place = tag(way, "place");
	const auto highway = tag(way, "highway");
	const auto amenity = tag(way, "amenity");
	const auto parking = tag(way, "parking");
	const bool plaza =
			place == "square" || (highway == "pedestrian" && tag(way, "area") == "yes");
	const bool surface_parking = amenity == "parking" && !way.tags.contains("building") &&
								 parking != "multi-storey" && parking != "underground" &&
								 parking != "rooftop" &&
								 (!parking || parking == "surface");
	const bool bus_station = amenity == "bus_station";
	if (!(plaza || surface_parking || bus_station) || !at_grade(way) ||
			way.nodes.size() < 4 || tag(way, "area") == "no" || !args.terrain ||
			args.one_world_enabled() || args.scale < 0.7)
		return;
	const auto surface = tag(way, "surface");
	if (surface == "grass" || surface == "sand" || surface == "dirt" ||
			surface == "ground" || surface == "unpaved" || surface == "earth" ||
			surface == "mud")
		return;
	const auto &first = way.nodes.front();
	const auto &last = way.nodes.back();
	if (first.x != last.x || first.z != last.z)
		return;
	for (const auto &node : way.nodes)
		if (std::abs(static_cast<std::int64_t>(node.x) - first.x) > 256 ||
				std::abs(static_cast<std::int64_t>(node.z) - first.z) > 256)
			return;
	const auto cells = cache.get_or_compute(way, args.timeout);
	if (!cells || cells->size() < 100 || cells->size() > 24'000)
		return;
	std::vector<int> heights;
	heights.reserve(cells->size());
	for (const auto &[x, z] : *cells) {
		auto height = editor.terrain_level(x, z);
		if (!height)
			return;
		heights.push_back(*height);
	}
	auto middle = heights.begin() + static_cast<std::ptrdiff_t>(heights.size() / 2);
	std::nth_element(heights.begin(), middle, heights.end());
	const int target = *middle;
	const auto outliers = std::count_if(heights.begin(), heights.end(),
			[target](int y) { return std::abs(y - target) > 2; });
	if (outliers * 10 > static_cast<std::ptrdiff_t>(heights.size()))
		return;
	for (const auto &[x, z] : *cells) {
		if (!editor.in_bounds(x, z) || editor.surface_override(x, z) ||
				protected_cell(editor, x, z))
			continue;
		const int y = editor.get_ground_level(x, z);
		if (y == target)
			continue;
		const int proposed = y + ((target > y) - (target < y));
		const bool neighbors_ok =
				std::all_of(SIDES.begin(), SIDES.end(), [&](const Cell &offset) {
					const int nx = x + offset.first, nz = z + offset.second;
					if (protected_cell(editor, nx, nz))
						return false;
					auto override_y = editor.surface_override(nx, nz);
					if (override_y && std::abs(*override_y - proposed) > 1)
						return false;
					auto terrain_y = editor.terrain_level(nx, nz);
					return terrain_y && std::abs(*terrain_y - proposed) <= 1;
				});
		if (neighbors_ok)
			editor.register_road_surface_y(x, z, proposed);
	}
}

void pond_walk(const world_editor::WorldEditor &editor, const ProcessedWay &way,
		const std::vector<Cell> &cells, int half_width, std::vector<double> &smooth)
{
	const auto highway = tag(way, "highway");
	if ((highway != "path" && highway != "footway") || half_width > 3 || !at_grade(way) ||
			cells.size() < 7 || way.tags.contains("crossing") ||
			way.tags.contains("footway") || smooth.size() != cells.size())
		return;
	const int reach = half_width + 2;
	int run = 0;
	std::optional<int> previous;
	for (std::size_t i = 0; i < cells.size(); ++i) {
		const auto [x, z] = cells[i];
		const auto [ax, az] = cells[i - std::min<std::size_t>(2, i)];
		const auto [bx, bz] = cells[std::min(cells.size() - 1, i + 2)];
		const int u = (az - bz > 0) - (az - bz < 0);
		const int v = (bx - ax > 0) - (bx - ax < 0);
		std::optional<int> level;
		if ((u != 0 || v != 0) && !editor.in_water_polygon(x, z)) {
			const auto bank = [&](int side) -> std::optional<int> {
				for (int k = 1; k <= reach; ++k) {
					const int px = x + k * u * side, pz = z + k * v * side;
					if (editor.in_water_polygon(px, pz))
						return editor.get_water_level(px, pz);
				}
				return std::nullopt;
			};
			const auto left = bank(-1), right = bank(1);
			const auto terrain_y = editor.terrain_level(x, z);
			if (left && right && *left == *right && terrain_y == left &&
					!editor.on_carriageway(x, z) && !editor.on_rail_bed(x, z) &&
					!editor.on_wall_footprint(x, z) && std::abs(smooth[i] - *left) <= 0.4)
				level = left;
		}
		if (previous != level) {
			run = 0;
			previous = level;
		}
		if (level) {
			++run;
			if (run >= 4) {
				const auto first = run == 4 ? i - 3 : i;
				std::fill(smooth.begin() + static_cast<std::ptrdiff_t>(first),
						smooth.begin() + static_cast<std::ptrdiff_t>(i + 1),
						static_cast<double>(*level + 1));
			}
		}
	}
}

bool bank_edge(const world_editor::WorldEditor &editor, int x, int z, int y)
{
	if (editor.terrain_level(x, z) != y - 1 || editor.in_water_polygon(x, z))
		return false;
	return std::any_of(SIDES.begin(), SIDES.end(), [&](const Cell &offset) {
		return editor.in_water_polygon(x + offset.first, z + offset.second);
	});
}

} // namespace arnis::element_processing::public_space
