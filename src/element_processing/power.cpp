#include "power.h"
#include "../bresenham.h"
#include "../strict_parse.h"
#include "../unicode_text.h"
#include "bridges.h"
#include "connected_blocks.h"
#include "rooftops.h"
#include "../structures/structures.h"
#include "../world_editor/floor_state.h"
#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>

namespace arnis
{
namespace power
{

bool rooftop_solar(const tags_t &tags)
{
	const auto location = tags.get("location");
	const auto method = tags.get("generator:method");
	return tags.get("power") == "generator" && tags.get("generator:source") == "solar" &&
		   (location == "roof" || location == "rooftop") &&
		   (method.empty() || method == "photovoltaic") &&
		   !tags.contains("generator:output:heat");
}

namespace
{
constexpr int POLE_ARM = 2;
constexpr int TOWER_ARM = 5;
constexpr int TOWER_ARM_DROP = 4;
constexpr int POLE_CLEARANCE = 6;
constexpr int TOWER_CLEARANCE = 8;
constexpr int DECK_ROOM = 4;

void place_rooftop_solar(WorldEditor &editor, const ProcessedWay &way,
		const CoordinateBitmap &footprints, const std::vector<std::pair<int, int>> &cells,
		std::pair<int, Block> roof)
{
	const auto [y, membrane] = roof;
	const int ceiling = world_editor::world_max_y();
	if (cells.empty() || y < world_editor::min_y() || y >= ceiling)
		return;
	int x0 = std::numeric_limits<int>::max(), x1 = std::numeric_limits<int>::min();
	int z0 = std::numeric_limits<int>::max(), z1 = std::numeric_limits<int>::min();
	for (const auto &[x, z] : cells) {
		x0 = std::min(x0, x);
		x1 = std::max(x1, x);
		z0 = std::min(z0, z);
		z1 = std::max(z1, z);
	}
	const std::uint64_t dx = static_cast<std::uint64_t>(x1 - x0) + 1;
	const std::uint64_t dz = static_cast<std::uint64_t>(z1 - z0) + 1;
	const std::uint64_t width = std::max(dx, dz), depth = std::min(dx, dz);
	std::uint64_t modules = std::numeric_limits<std::uint64_t>::max();
	if (const auto value = way.tags.get("generator:solar:modules"); !value.empty()) {
		std::uint32_t count = 0;
		const auto [end, error] =
				std::from_chars(value.data(), value.data() + value.size(), count);
		if (error == std::errc{} && end == value.data() + value.size() && count > 0)
			modules = static_cast<std::uint64_t>(
					std::llround(static_cast<double>(count) *
								 std::pow(std::max(1.0, editor.scale()), 2.0)));
	}
	const std::uint64_t columns = width - width / 9;
	if (columns == 0)
		return;
	const std::uint64_t rows =
			std::min(depth - depth / 3, (modules + columns - 1) / columns);
	const auto row_at = [&](std::uint64_t v) { return (v * rows + depth / 2) / depth; };
	for (const auto &[x, z] : cells) {
		const std::uint64_t u0 = static_cast<std::uint64_t>(std::abs(x - x0));
		const std::uint64_t v0 = static_cast<std::uint64_t>(std::abs(z - z0));
		const auto [u, v] = dx >= dz ? std::pair{u0, v0} : std::pair{v0, u0};
		const std::uint64_t row = row_at(v);
		if (u % 9 == 8 || row == row_at(v + 1) || row * columns + (u - u / 9) >= modules)
			continue;
		if (footprints.contains(x, z) &&
				editor.get_block_absolute(x, y, z) == std::optional<Block>(membrane) &&
				editor.highest_block_between(x, z, y + 1, ceiling) == std::nullopt)
			editor.set_block_absolute(POLISHED_BLACKSTONE_SLAB, x, y + 1, z);
	}
}

struct WireMount
{
	int height;
	int spread;
	bool tower;
};

template <typename Tags>
int tagged_height(const Tags &tags, const char *key, int fallback, int low, int high)
{
	const auto it = tags.find(key);
	return std::clamp(it == tags.end() ? fallback
									   : strict_parse::i32(it->second).value_or(fallback),
			low, high);
}

template <typename Tags>
std::optional<WireMount> support_mount(const Tags &tags)
{
	const auto power = tags.find("power");
	if (power == tags.end())
		return std::nullopt;
	if (power->second == "pole")
		return WireMount{tagged_height(tags, "height", 10, 6, 15), POLE_ARM, false};
	if (power->second == "tower")
		return WireMount{tagged_height(tags, "height", 25, 15, 40) - TOWER_ARM_DROP - 2,
				TOWER_ARM, true};
	return std::nullopt;
}

void place_crossarm(WorldEditor &editor, int x, int top, int z, int ux, int uz)
{
	for (int side : {-1, 1}) {
		for (int step = 1; step <= POLE_ARM; ++step)
			connected_blocks::place_connected(
					editor, OAK_FENCE, x + ux * side * step, top, z + uz * side * step);
		const int ex = x + ux * side * POLE_ARM;
		const int ez = z + uz * side * POLE_ARM;
		editor.set_block_absolute(END_ROD, ex, top + 1, ez, std::nullopt, std::nullopt);
	}
}

std::vector<int> wire_heights(
		int start_y, int end_y, int max_sag, const std::vector<int> &need)
{
	const std::size_t last = need.size() > 1 ? need.size() - 1 : 1;
	const double rise = static_cast<double>(end_y) - start_y;
	auto hung = [&](int sag) {
		std::vector<int> result;
		result.reserve(need.size());
		for (std::size_t i = 0; i < need.size(); ++i) {
			const double t = static_cast<double>(i) / static_cast<double>(last);
			const int line = static_cast<int>(std::llround(start_y + rise * t));
			result.push_back(line - static_cast<int>(4.0 * sag * t * (1.0 - t)));
		}
		return result;
	};
	for (int sag = max_sag; sag >= 0; --sag) {
		auto wire = hung(sag);
		bool fits = true;
		for (std::size_t i = 1; i < last && i < need.size(); ++i)
			fits &= wire[i] >= need[i];
		if (fits)
			return wire;
	}

	struct Point
	{
		std::int64_t x;
		std::int64_t y;
	};
	std::vector<Point> hull{{0, start_y}};
	const auto straight = hung(0);
	for (std::size_t i = 1; i <= last && i < need.size(); ++i) {
		if (need[i] <= straight[i] && i != last)
			continue;
		const Point p{static_cast<std::int64_t>(i), i == last ? end_y : need[i]};
		while (hull.size() >= 2) {
			const auto &a = hull[hull.size() - 2];
			const auto &b = hull.back();
			if ((b.x - a.x) * (p.y - a.y) < (b.y - a.y) * (p.x - a.x))
				break;
			hull.pop_back();
		}
		hull.push_back(p);
	}
	std::vector<int> wire;
	wire.reserve(need.size());
	for (std::size_t i = 1; i < hull.size(); ++i) {
		const auto [x0, y0] = hull[i - 1];
		const auto [x1, y1] = hull[i];
		const double slope = static_cast<double>(y1 - y0) / static_cast<double>(x1 - x0);
		for (auto x = x0; x < x1; ++x) {
			const double y =
					static_cast<double>(y0) + slope * static_cast<double>(x - x0) - 1e-9;
			wire.push_back(static_cast<int>(std::ceil(y)));
		}
	}
	wire.push_back(end_y);
	return wire;
}

std::vector<int> string_wire(int start_y, int end_y, int max_sag, std::vector<int> need,
		const std::vector<std::vector<int>> &decks, int clearance)
{
	for (;;) {
		auto wire = wire_heights(start_y, end_y, max_sag, need);
		if (wire.size() < 3)
			return wire;
		std::optional<std::pair<std::size_t, int>> hit;
		for (std::size_t i = 1; i + 1 < wire.size() && i < decks.size() && !hit; ++i)
			for (const int deck : decks[i])
				if (wire[i] > deck - DECK_ROOM && wire[i] < deck + clearance) {
					hit = std::pair{i, deck};
					break;
				}
		if (!hit)
			return wire;
		const auto [at, deck] = *hit;
		need[at] = std::max(need[at], deck + clearance);
		for (const int step : {-1, 1}) {
			int i = static_cast<int>(at) + step;
			int y = deck;
			while (i >= 0 && static_cast<std::size_t>(i) < decks.size()) {
				const auto it = std::find_if(decks[static_cast<std::size_t>(i)].begin(),
						decks[static_cast<std::size_t>(i)].end(),
						[y](int d) { return std::abs(d - y) <= 2; });
				if (it == decks[static_cast<std::size_t>(i)].end())
					break;
				need[static_cast<std::size_t>(i)] =
						std::max(need[static_cast<std::size_t>(i)], *it + clearance);
				y = *it;
				i += step;
			}
		}
	}
}
} // namespace

static std::optional<double> parse_rust_metre_tag(const std::string &text)
{
	std::string_view value(text);
	while (!value.empty() && value.back() == 'm')
		value.remove_suffix(1);
	const auto [begin, end] = unicode_text::trim_whitespace(value);
	value = value.substr(begin, end - begin);
	return strict_parse::f64(value);
}

static int rem_euclid_4(int value)
{
	const int remainder = value % 4;
	return remainder < 0 ? remainder + 4 : remainder;
}

template <typename Tags>
static bool is_mounted_or_micro_turbine(const Tags &tags)
{
	auto positive = [&tags](const char *key) {
		auto it = tags.find(key);
		if (it == tags.end())
			return false;
		return parse_rust_metre_tag(it->second).value_or(0.0) > 0.0;
	};
	if (positive("min_height") || positive("level"))
		return true;
	if (auto it = tags.find("location");
			it != tags.end() && (it->second == "roof" || it->second == "rooftop"))
		return true;
	if (auto it = tags.find("generator:type");
			it != tags.end() && it->second == "vertical_axis")
		return true;
	if (auto it = tags.find("rotor:diameter"); it != tags.end()) {
		if (const auto diameter = parse_rust_metre_tag(it->second))
			return *diameter < 10.0;
	}
	return false;
}

void generate_power(WorldEditor &editor, const ProcessedElement &element,
		const CoordinateBitmap &building_footprints,
		const FloodFillCache &flood_fill_cache, const bridges::BridgeSurfaceMap &bridges,
		const std::optional<std::chrono::milliseconds> &timeout)
{
	// Match Rust parse::<i32>().unwrap_or(0): malformed tags default to zero.
	for (const char *key : {"layer", "level"}) {
		if (const auto it = element.tags().find(key);
				it != element.tags().end() && strict_parse::i32_or_zero(it->second) < 0)
			return;
	}

	// Skip underground power infrastructure
	auto it_location = element.tags().find("location");
	if (it_location != element.tags().end() &&
			(it_location->second == "underground" ||
					it_location->second == "underwater")) {
		return;
	}

	auto it_tunnel = element.tags().find("tunnel");
	if (it_tunnel != element.tags().end() && it_tunnel->second == "yes") {
		return;
	}

	auto it_power = element.tags().find("power");
	if (it_power != element.tags().end()) {
		const std::string &power_type = it_power->second;
		if (power_type == "line" || power_type == "minor_line") {
			if (element.is_way()) {
				generate_power_line(editor, element.as_way(), bridges);
			}
		} else if (power_type == "tower") {
			generate_power_tower(editor, element);
		} else if (power_type == "pole") {
			generate_power_pole(editor, element);
		} else if (power_type == "generator") {
			auto source = element.tags().find("generator:source");
			if (source != element.tags().end() && source->second == "wind" &&
					!is_mounted_or_micro_turbine(element.tags()) &&
					!element.nodes().empty()) {
				int64_t sx = 0, sz = 0;
				for (const auto &node : element.nodes()) {
					sx += node.x;
					sz += node.z;
				}
				const auto count = static_cast<std::int64_t>(element.nodes().size());
				structures::windturbine::place(editor, static_cast<int>(sx / count),
						static_cast<int>(sz / count));
			} else if (source != element.tags().end() && source->second == "solar" &&
					   element.is_way()) {
				const auto &way = element.as_way();
				const auto location = way.tags.get("location");
				if (location == "roof" || location == "rooftop") {
					if (!rooftop_solar(way.tags) || !editor.mapped_roofs)
						return;
					if (const auto roof = editor.mapped_roofs->solar_surface(way.id)) {
						const auto fill_result =
								flood_fill_cache.get_or_compute(way, timeout);
						place_rooftop_solar(
								editor, way, building_footprints, *fill_result, *roof);
					}
					return;
				}
				const auto fill_result = flood_fill_cache.get_or_compute(way, timeout);
				const auto &cells = *fill_result;
				if (cells.size() < 60)
					return;
				int min_x = std::numeric_limits<int>::max(),
					max_x = std::numeric_limits<int>::min();
				int min_z = std::numeric_limits<int>::max(),
					max_z = std::numeric_limits<int>::min();
				for (const auto &[x, z] : cells) {
					min_x = std::min(min_x, static_cast<int>(x));
					max_x = std::max(max_x, static_cast<int>(x));
					min_z = std::min(min_z, static_cast<int>(z));
					max_z = std::max(max_z, static_cast<int>(z));
				}
				const bool rows_along_x = max_x - min_x >= max_z - min_z;
				for (const auto &[x0, z0] : cells) {
					const int x = x0, z = z0;
					if (building_footprints.contains(x, z) || editor.is_lc_water(x, z))
						continue;
					const int lane = rows_along_x ? rem_euclid_4(z - min_z)
												  : rem_euclid_4(x - min_x);
					editor.set_block(lane < 3 ? DAYLIGHT_DETECTOR : GRAVEL, x,
							lane < 3 ? 1 : 0, z, std::nullopt, std::nullopt);
				}
			}
		}
	}
}

void generate_power(WorldEditor &editor, const ProcessedElement &element)
{
	const CoordinateBitmap empty_footprints = CoordinateBitmap::new_empty();
	const FloodFillCache empty_cache;
	const bridges::BridgeSurfaceMap empty_bridges;
	generate_power(
			editor, element, empty_footprints, empty_cache, empty_bridges, std::nullopt);
}

void generate_power_nodes(WorldEditor &editor, const ProcessedNode &node)
{
	// Match Rust parse::<i32>().unwrap_or(0): malformed tags default to zero.
	for (const char *key : {"layer", "level"}) {
		if (const auto it = node.tags.find(key);
				it != node.tags.end() && strict_parse::i32_or_zero(it->second) < 0)
			return;
	}

	// Skip underground power infrastructure
	auto it_location = node.tags.find("location");
	if (it_location != node.tags.end() && (it_location->second == "underground" ||
												  it_location->second == "underwater")) {
		return;
	}

	auto it_tunnel = node.tags.find("tunnel");
	if (it_tunnel != node.tags.end() && it_tunnel->second == "yes") {
		return;
	}

	auto it_power = node.tags.find("power");
	if (it_power != node.tags.end()) {
		const std::string &power_type = it_power->second;
		if (power_type == "tower") {
			generate_power_tower_from_node(editor, node);
		} else if (power_type == "pole") {
			generate_power_pole_from_node(editor, node);
		} else if (power_type == "generator") {
			auto source = node.tags.find("generator:source");
			if (source != node.tags.end() && source->second == "wind" &&
					!is_mounted_or_micro_turbine(node.tags))
				structures::windturbine::place(editor, node.x, node.z);
		}
	}
}

void generate_power_tower(WorldEditor &editor, const ProcessedElement &element)
{
	auto first_node_it = element.nodes().begin();
	if (first_node_it == element.nodes().end()) {
		return;
	}

	int height = 25;
	auto it_height = element.tags().find("height");
	if (it_height != element.tags().end()) {
		height = strict_parse::i32(it_height->second).value_or(height);
	}
	height = std::clamp(height, 15, 40);

	generate_power_tower_impl(editor, first_node_it->x, first_node_it->z, height);
}

void generate_power_tower_from_node(WorldEditor &editor, const ProcessedNode &node)
{
	int height = 25;
	auto it_height = node.tags.find("height");
	if (it_height != node.tags.end()) {
		height = strict_parse::i32(it_height->second).value_or(height);
	}
	height = std::clamp(height, 15, 40);

	generate_power_tower_impl(editor, node.x, node.z, height);
}

void generate_power_tower_impl(WorldEditor &editor, int x, int z, int height)
{
	// Tower design constants
	int base_width = 3;			 // Half-width at base (so 7x7 footprint)
	int top_width = 1;			 // Half-width at top (so 3x3)
	int arm_height = height - 4; // Height where arms extend
	int arm_length = 5;			 // How far arms extend horizontally
	// Keep the full tower level on the centre column's terrain, matching Rust. Sampling
	// ground separately under each leg makes the top and cross-arms tilt on slopes.
	const int base = editor.get_ground_level(x, z);

	// Build the four corner legs with tapering
	for (int y = 1; y <= height; ++y) {
		// Calculate taper: legs get closer together as we go up
		float progress = static_cast<float>(y) / static_cast<float>(height);
		int current_width =
				base_width - static_cast<int>((base_width - top_width) * progress);

		// Four corner positions
		std::vector<std::pair<int, int>> corners = {
				{x - current_width, z - current_width},
				{x + current_width, z - current_width},
				{x - current_width, z + current_width},
				{x + current_width, z + current_width},
		};

		for (const auto &corner : corners) {
			editor.set_block_absolute(IRON_BLOCK, corner.first, base + y, corner.second,
					std::nullopt, std::nullopt);
		}

		// Add horizontal cross-bracing every 5 blocks
		if (y % 5 == 0 && y < height - 2) {
			// Connect corners horizontally
			for (int dx = -current_width; dx <= current_width; ++dx) {
				editor.set_block_absolute(IRON_BLOCK, x + dx, base + y, z - current_width,
						std::nullopt, std::nullopt);
				editor.set_block_absolute(IRON_BLOCK, x + dx, base + y, z + current_width,
						std::nullopt, std::nullopt);
			}
			for (int dz = -current_width; dz <= current_width; ++dz) {
				editor.set_block_absolute(IRON_BLOCK, x - current_width, base + y, z + dz,
						std::nullopt, std::nullopt);
				editor.set_block_absolute(IRON_BLOCK, x + current_width, base + y, z + dz,
						std::nullopt, std::nullopt);
			}
		}

		// Add diagonal bracing between cross-brace levels
		if (y % 5 >= 1 && y % 5 <= 4 && y > 1 && y < height - 2) {
			int prev_width =
					base_width - static_cast<int>((base_width - top_width) *
												  ((y - 1) / static_cast<float>(height)));

			// Only add center vertical support if the width changed
			if (current_width != prev_width || y % 5 == 2) {
				editor.set_block_absolute(
						IRON_BARS, x, base + y, z, std::nullopt, std::nullopt);
			}
		}
	}

	// Create the cross-arms at arm_height for holding power lines
	// These extend outward in two directions (perpendicular to typical line direction)
	for (int arm_offset : {-arm_length, arm_length}) {
		// Main arm beam (iron blocks for strength)
		for (int dx = 0; dx <= arm_length; ++dx) {
			int arm_x = (arm_offset < 0) ? x - dx : x + dx;
			editor.set_block_absolute(
					IRON_BLOCK, arm_x, base + arm_height, z, std::nullopt, std::nullopt);
			// Add second arm perpendicular
			editor.set_block_absolute(IRON_BLOCK, x, base + arm_height,
					z + ((arm_offset < 0) ? -dx : dx), std::nullopt, std::nullopt);
		}

		// Insulators hanging from arm ends (end rods to simulate ceramic insulators)
		int end_x = (arm_offset < 0) ? x - arm_length : x + arm_length;
		editor.set_block_absolute(
				END_ROD, end_x, base + arm_height - 1, z, std::nullopt, std::nullopt);
		editor.set_block_absolute(END_ROD, x, base + arm_height - 1, z + arm_offset,
				std::nullopt, std::nullopt);
	}

	// Add a second, smaller arm set lower for additional circuits
	int lower_arm_height = arm_height - 6;
	if (lower_arm_height > 5) {
		int lower_arm_length = arm_length - 1;
		for (int arm_offset : {-lower_arm_length, lower_arm_length}) {
			for (int dx = 0; dx <= lower_arm_length; ++dx) {
				int arm_x = (arm_offset < 0) ? x - dx : x + dx;
				editor.set_block_absolute(IRON_BLOCK, arm_x, base + lower_arm_height, z,
						std::nullopt, std::nullopt);
			}
			int end_x = (arm_offset < 0) ? x - lower_arm_length : x + lower_arm_length;
			editor.set_block_absolute(END_ROD, end_x, base + lower_arm_height - 1, z,
					std::nullopt, std::nullopt);
		}
	}

	// Top finial/lightning rod
	editor.set_block_absolute(
			IRON_BLOCK, x, base + height, z, std::nullopt, std::nullopt);
	editor.set_block_absolute(
			LIGHTNING_ROD, x, base + height + 1, z, std::nullopt, std::nullopt);

	// Extend the four feet to the terrain below the centre's elevation.
	for (int dx : {-base_width, base_width}) {
		for (int dz : {-base_width, base_width}) {
			const int cx = x + dx, cz = z + dz;
			for (int y = editor.get_ground_level(cx, cz) + 1; y <= base; ++y)
				editor.set_block_absolute(
						IRON_BLOCK, cx, y, cz, std::nullopt, std::nullopt);
		}
	}

	// Concrete foundation at base
	for (int dx = -3; dx <= 3; ++dx) {
		for (int dz = -3; dz <= 3; ++dz) {
			editor.set_block(GRAY_CONCRETE, x + dx, 0, z + dz);
		}
	}
}

void generate_power_pole(WorldEditor &editor, const ProcessedElement &element)
{
	auto first_node_it = element.nodes().begin();
	if (first_node_it == element.nodes().end()) {
		return;
	}

	int height = 10;
	auto it_height = element.tags().find("height");
	if (it_height != element.tags().end()) {
		height = strict_parse::i32(it_height->second).value_or(height);
	}
	height = std::clamp(height, 6, 15);

	std::string pole_material = "wood";
	auto it_material = element.tags().find("material");
	if (it_material != element.tags().end()) {
		pole_material = it_material->second;
	}

	generate_power_pole_impl(
			editor, first_node_it->x, first_node_it->z, height, pole_material);
}

void generate_power_pole_from_node(WorldEditor &editor, const ProcessedNode &node)
{
	int height = 10;
	auto it_height = node.tags.find("height");
	if (it_height != node.tags.end()) {
		height = strict_parse::i32(it_height->second).value_or(height);
	}
	height = std::clamp(height, 6, 15);

	std::string pole_material = "wood";
	auto it_material = node.tags.find("material");
	if (it_material != node.tags.end()) {
		pole_material = it_material->second;
	}

	generate_power_pole_impl(editor, node.x, node.z, height, pole_material);
}

void generate_power_pole_impl(
		WorldEditor &editor, int x, int z, int height, const std::string &pole_material)
{
	Block pole_block = OAK_LOG; // Default to wood
	if (pole_material == "concrete") {
		pole_block = LIGHT_GRAY_CONCRETE;
	} else if (pole_material == "steel" || pole_material == "metal") {
		pole_block = IRON_BLOCK;
	}

	// Build the main pole
	for (int y = 1; y <= height; ++y) {
		editor.set_block(pole_block, x, y, z, std::nullopt, std::nullopt);
	}

	// Keep the connected crossarm level with the pole even on sloping terrain.
	const int top = editor.get_ground_level(x, z) + height;
	place_crossarm(editor, x, top, z, 1, 0);
	editor.set_block_absolute(END_ROD, x, top + 1, z, std::nullopt, std::nullopt);
}

void generate_power_line(WorldEditor &editor, const ProcessedWay &way,
		const bridges::BridgeSurfaceMap &bridges)
{
	if (way.nodes.size() < 2) {
		return;
	}

	// Determine line height based on voltage (higher voltage = taller structures)
	int base_height = 15;
	auto it_voltage = way.tags.find("voltage");
	if (it_voltage != way.tags.end()) {
		if (const auto parsed_voltage = strict_parse::i32(it_voltage->second)) {
			const int voltage = *parsed_voltage;
			if (voltage >= 220000) {
				base_height = 22; // High voltage transmission
			} else if (voltage >= 110000) {
				base_height = 18;
			} else if (voltage >= 33000) {
				base_height = 14;
			} else {
				base_height = 10; // Distribution lines
			}
		}
	}

	const auto line_mount = [&]() {
		for (const auto &node : way.nodes)
			if (const auto mount = support_mount(node.tags))
				return *mount;
		return WireMount{base_height, 1, false};
	}();
	auto mount_for = [&](const ProcessedNode &node) {
		return support_mount(node.tags).value_or(line_mount);
	};

	// Process consecutive node pairs. Support-tagged nodes determine the mount and phase
	// spread at each endpoint; bridge decks and terrain constrain the sag along each span.
	for (size_t i = 1; i < way.nodes.size(); ++i) {
		const auto &start = way.nodes[i - 1];
		const auto &end = way.nodes[i];
		const WireMount start_mount = mount_for(start);
		const WireMount end_mount = mount_for(end);

		// Widen before subtracting so projected-coordinate deltas cannot overflow.
		const double dx = static_cast<double>(end.x) - static_cast<double>(start.x);
		const double dz = static_cast<double>(end.z) - static_cast<double>(start.z);
		double distance = std::sqrt(dx * dx + dz * dz);

		// Calculate sag based on span length (longer spans = more sag)
		int max_sag = static_cast<int>(std::clamp(distance / 15.0, 1.0, 6.0));

		// Determine chain orientation based on line direction
		// If the line runs more along X-axis, use CHAIN_X; if more along Z-axis, use CHAIN_Z
		Block chain_block = (std::abs(dx) >= std::abs(dz)) ? CHAIN_X : CHAIN_Z;

		// Absolute endpoint heights let the wire span remain level with its supports,
		// while the interpolated sag follows the terrain clearance below.
		const int start_y =
				editor.get_ground_level(start.x, start.z) + start_mount.height;
		const int end_y = editor.get_ground_level(end.x, end.z) + end_mount.height;
		const bool three_phase =
				base_height >= 18 || start_mount.tower || end_mount.tower;
		const std::pair<int, int> side =
				std::abs(dx) >= std::abs(dz) ? std::pair{0, 1} : std::pair{1, 0};

		if (three_phase && side == std::pair{0, 1}) {
			for (const auto &[node, support] :
					std::array<std::pair<const ProcessedNode *, WireMount>, 2>{
							std::pair{&start, start_mount}, std::pair{&end, end_mount}}) {
				const auto tagged = support_mount(node->tags);
				if (!tagged || tagged->tower)
					continue;
				const int top =
						editor.get_ground_level(node->x, node->z) + support.height;
				if (editor.check_for_block_absolute(node->x, top, node->z,
							std::optional<std::vector<Block>>(std::vector<Block>{
									OAK_LOG, LIGHT_GRAY_CONCRETE, IRON_BLOCK})))
					place_crossarm(editor, node->x, top, node->z, 0, 1);
			}
		}

		// Generate points along the line using Bresenham.
		std::vector<std::tuple<int, int, int>> line_points =
				bresenham_line(start.x, 0, start.z, end.x, 0, end.z);
		const std::size_t last = line_points.empty() ? 0 : line_points.size() - 1;
		const double denom = static_cast<double>(std::max<std::size_t>(last, 1));
		std::vector<std::vector<std::pair<int, int>>> cells;
		cells.reserve(line_points.size());
		for (std::size_t idx = 0; idx < line_points.size(); ++idx) {
			const auto &[lx, _, lz] = line_points[idx];
			if (!three_phase) {
				cells.push_back({{lx, lz}});
				continue;
			}
			const double t = static_cast<double>(idx) / denom;
			const int spread = static_cast<int>(std::llround(
					start_mount.spread + (end_mount.spread - start_mount.spread) * t));
			const int ox = side.first * spread;
			const int oz = side.second * spread;
			cells.push_back({{lx, lz}, {lx + ox, lz + oz}, {lx - ox, lz - oz}});
		}
		const int clearance = std::min(three_phase ? TOWER_CLEARANCE : POLE_CLEARANCE,
				std::min(start_mount.height, end_mount.height) - 1);
		std::vector<int> need;
		std::vector<std::vector<int>> decks;
		need.reserve(cells.size());
		decks.reserve(cells.size());
		for (const auto &bundle : cells) {
			std::optional<int> highest;
			std::vector<int> deck_heights;
			for (const auto &[x, z] : bundle) {
				const int terrain = editor.terrain_level(x, z).value_or(
						editor.get_ground_level(x, z));
				highest = highest ? std::max(*highest, terrain) : terrain;
				if (const auto span = bridges.lane_span_at(x, z)) {
					deck_heights.push_back(span->first);
					deck_heights.push_back(span->second);
				}
				if (const auto deck = bridges.deck_y_at(x, z))
					deck_heights.push_back(*deck);
				if (const auto deck = bridges.rail_deck_at(x, z))
					deck_heights.push_back(*deck);
			}
			need.push_back(highest.value_or(start_y) + clearance);
			std::sort(deck_heights.begin(), deck_heights.end());
			deck_heights.erase(std::unique(deck_heights.begin(), deck_heights.end()),
					deck_heights.end());
			decks.push_back(std::move(deck_heights));
		}
		const auto wire =
				string_wire(start_y, end_y, max_sag, std::move(need), decks, clearance);
		for (std::size_t idx = 0; idx < cells.size() && idx < wire.size(); ++idx)
			for (const auto &[x, z] : cells[idx])
				editor.set_block_absolute(
						chain_block, x, wire[idx], z, std::nullopt, std::nullopt);
	}
}

}
}
