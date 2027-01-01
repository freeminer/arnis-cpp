#include "fm_houseboats.h"

#include "../block_definitions.h"
#include "../deterministic_rng.h"
#include "../mapillary/facades.h"
#include "../survey/roofs.h"
#include "../strict_parse.h"
#include "../world_editor/floor_state.h"
#include "connected_blocks.h"
#include "buildings.h"
#include "subprocessor/buildings_interior.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>
#include <tuple>

namespace arnis::element_processing::fm_houseboats
{
namespace
{
constexpr std::pair<int, int> SIDES[]{{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
constexpr std::pair<int, int> QUARTERS[]{{-1, -1}, {1, -1}, {-1, 1}, {1, 1}};

bool edge(const building_inset::CellSet &cells, int x, int z)
{
	return std::any_of(std::begin(SIDES), std::end(SIDES),
			[&](const auto &d) { return !cells.contains({x + d.first, z + d.second}); });
}

bool is_timber(Block block)
{
	static const std::array<Block, 15> blocks{OAK_PLANKS, SPRUCE_PLANKS, BIRCH_PLANKS,
			DARK_OAK_PLANKS, CHERRY_PLANKS, MANGROVE_PLANKS, CRIMSON_PLANKS,
			PALE_OAK_PLANKS, OAK_LOG, SPRUCE_LOG, BIRCH_LOG, DARK_OAK_LOG, CHERRY_LOG,
			JUNGLE_LOG, ACACIA_LOG};
	return std::find(blocks.begin(), blocks.end(), block) != blocks.end() ||
		   block == MANGROVE_LOG;
}

int scaled_floor(int value, double scale)
{
	if (scale == 1.0)
		return value;
	if (scale == 2.0)
		return value << 1;
	if (scale == 4.0)
		return value << 2;
	return static_cast<int>(std::floor(static_cast<double>(value) * scale));
}

bool rail(const Hull &hull, int x, int z)
{
	if (!hull.cells.contains({x, z}) || hull.cabin.contains({x, z}) ||
			hull.frame.local(x, z).first <= hull.frame.length() * 0.5)
		return false;
	return edge(hull.cells, x, z) ||
		   std::any_of(std::begin(QUARTERS), std::end(QUARTERS), [&](const auto &d) {
			   return !hull.cells.contains({x + d.first, z + d.second});
		   });
}

std::string_view facing(int nx, int nz)
{
	if (nx > 0)
		return "east";
	if (nx < 0)
		return "west";
	if (nz > 0)
		return "south";
	return "north";
}

bool simple(const ProcessedWay &way, bool normal_condition)
{
	const auto &tags = way.tags;
	if (!normal_condition || tags.get("building") != "houseboat" ||
			tags.contains("building:part") || tags.contains("height") ||
			tags.contains("roof:height") || tags.contains("roof:angle"))
		return false;
	const auto roof_shape = tags.get("roof:shape").empty()
									? tags.get(survey::roofs::SHAPE_HINT)
									: tags.get("roof:shape");
	if (!roof_shape.empty() && roof_shape != "flat")
		return false;
	if (const auto levels = tags.get("building:levels"); !levels.empty()) {
		const auto parsed = strict_parse::f64(levels);
		if (!parsed || *parsed != 1.0)
			return false;
	}
	if (const auto levels = tags.get("roof:levels"); !levels.empty()) {
		const auto parsed = strict_parse::f64(levels);
		if (!parsed || *parsed != 0.0)
			return false;
	}
	for (const auto &node : way.nodes)
		if (node.tags.contains("entrance") || node.tags.contains("door"))
			return false;
	return !mapillary::facades::has_building(way.id);
}

BlockWithProperties door_block(std::string_view half, std::string_view direction)
{
	BlockWithProperties::Properties properties;
	properties.emplace("half", std::string(half));
	properties.emplace("facing", std::string(direction));
	properties.emplace("hinge", "left");
	return {OAK_DOOR, std::move(properties)};
}

double area(const std::vector<ProcessedNode> &nodes)
{
	std::int64_t sum = 0;
	for (std::size_t i = 0; i + 1 < nodes.size(); ++i)
		sum += std::int64_t{nodes[i].x} * nodes[i + 1].z -
			   std::int64_t{nodes[i + 1].x} * nodes[i].z;
	return std::abs(static_cast<double>(sum)) * 0.5;
}
} // namespace

std::optional<Hull> fit(const ProcessedWay &way,
		const std::vector<std::pair<int, int>> &fill, double scale)
{
	const auto frame = area_layout::Frame::of(way.nodes);
	if (!frame)
		return std::nullopt;
	const double length = frame->length(), width = frame->width();
	if (length < 9.0 || width < 2.5 || length < 1.8 * width || length > 50.0 * scale ||
			width > 10.0 * scale || area(way.nodes) < 0.65 * length * width)
		return std::nullopt;
	Hull hull{*frame, 0.0, {}, {}, {}, {}};
	for (const auto &[x, z] : building_inset::ring_cells(way.nodes))
		hull.cells.insert({x, z});
	if (hull.cells.empty())
		return std::nullopt;
	hull.cells.insert(fill.begin(), fill.end());
	hull.deck = std::max(1.5, std::min(length * 0.12, 3.0 * scale));
	for (int t = static_cast<int>(std::ceil(hull.deck));
			t <= static_cast<int>(std::floor(length - hull.deck)); ++t)
		if (!hull.cells.contains(hull.frame.column(t, width * 0.5)))
			return std::nullopt;
	for (const auto &cell : hull.cells) {
		const auto [along, unused_across] = hull.frame.local(cell.first, cell.second);
		(void)unused_across;
		if (along >= hull.deck && along <= length - hull.deck)
			hull.cabin.insert(cell);
	}
	hull.inward = hull.frame.along_axis();
	const auto [dx, dz] = hull.inward;
	std::optional<std::tuple<int, int, int>> best;
	for (const auto &[x, z] : hull.cabin) {
		const std::pair<int, int> landing{x - dx, z - dz};
		const std::pair<int, int> next{x + dx, z + dz};
		if (!hull.cells.contains(landing) || hull.cabin.contains(landing) ||
				!hull.cabin.contains(next) || edge(hull.cabin, next.first, next.second))
			continue;
		const auto [along, across] = hull.frame.local(x, z);
		const int score = static_cast<int>(std::lround(
				(std::abs(across - width * 0.5) + along - hull.deck) * 100.0));
		const auto candidate = std::tuple{score, x, z};
		if (!best || candidate < *best)
			best = candidate;
	}
	if (!best)
		return std::nullopt;
	hull.door = {std::get<1>(*best), std::get<2>(*best)};
	return hull;
}

std::optional<building_facade::FacadeAnchor> generate(WorldEditor &editor,
		const ProcessedWay &way, const std::vector<std::pair<int, int>> &fill, int base,
		const Args &args, const CoordinateBitmap &building_passages, bool terrain_enabled,
		bool normal_condition, const interior_uses::InteriorUseIndex *interior_index)
{
	if (!simple(way, normal_condition))
		return std::nullopt;
	const auto hull = fit(way, fill, args.scale);
	if (!hull)
		return std::nullopt;
	int keel = base;
	int waterline = base;
	for (const auto &[x, z] : hull->cells) {
		if (building_passages.contains(x, z))
			return std::nullopt;
		if (!terrain_enabled)
			continue;
		const int ground = editor.terrain_level(x, z).value_or(base);
		const int surface = editor.water_at(x, z) ? editor.get_water_level(x, z) : ground;
		keel = std::min(keel, surface);
		waterline = std::max(waterline, ground);
		if (waterline - keel > 1)
			return std::nullopt;
	}

	auto rng = element_rng(way.id);
	const std::array<Block, 5> siding{WHITE_CONCRETE, BIRCH_PLANKS, SPRUCE_PLANKS,
			LIGHT_GRAY_CONCRETE, MANGROVE_PLANKS};
	const auto tagged_wall = buildings::houseboat_wall_from_tags(way, rng);
	const Block wall =
			tagged_wall ? *tagged_wall
						: siding[rng.uniform(static_cast<std::uint32_t>(siding.size()))];
	const auto mapped_roof = buildings::houseboat_roof_from_tags(way, rng);
	const Block roof = mapped_roof.value_or(
			is_timber(wall) ? SMOOTH_QUARTZ_SLAB : SMOOTH_STONE_SLAB);
	const Block trim = rng.random_bool() ? DARK_OAK_PLANKS : DEEPSLATE_TILES;
	const int vertical_scale = std::max(1, scaled_floor(1, args.scale));
	const int floor = waterline + vertical_scale;
	const int top = floor + std::max(3, scaled_floor(3, args.scale));
	if (top > world_editor::world_max_y())
		return std::nullopt;
	const int glass_from = floor + std::max(1, scaled_floor(1, args.scale)) + 1;
	const int pane =
			std::max(2, scaled_floor(static_cast<int>(rng.uniform(2) + 2), args.scale));
	const int period = pane + std::max(1, scaled_floor(1, args.scale));
	const auto [dx, dz] = hull->inward;
	const auto [door_x, door_z] = hull->door;
	const bool has_door = !editor.get_block_absolute(door_x, floor + 1, door_z) &&
						  !editor.get_block_absolute(door_x, floor + 2, door_z);
	if (has_door) {
		editor.fix_step(door_x, door_z);
		editor.keep_door_way(door_x - dx, door_z - dz);
		editor.keep_door_way(door_x + dx, door_z + dz);
	}
	const bool rooflight =
			!mapped_roof && hull->frame.length() >= 14.0 && rng.random_bool(0.65);

	for (const auto &[x, z] : hull->cells) {
		const auto [along, across] = hull->frame.local(x, z);
		const bool rim = edge(hull->cells, x, z);
		for (int y = keel; y < floor; ++y)
			editor.set_block_absolute(trim, x, y, z,
					std::optional<std::vector<Block>>{std::vector<Block>{WATER}},
					std::nullopt);
		editor.set_block_absolute(rim ? trim : OAK_PLANKS, x, floor, z);
		if (!hull->cabin.contains({x, z})) {
			const bool rail_here = rail(*hull, x, z);
			if (rail_here) {
				auto joins = [&](int nx, int nz) {
					return rail(*hull, nx, nz) || hull->cabin.contains({nx, nz});
				};
				const auto rail =
						connected_blocks::connected_fence(IRON_BARS, joins(x, z - 1),
								joins(x, z + 1), joins(x + 1, z), joins(x - 1, z));
				editor.set_block_with_properties_absolute(rail, x, floor + 1, z);
			}
			continue;
		}
		const bool inside = !edge(hull->cabin, x, z);
		const bool glazed = inside && rooflight &&
							std::abs(across - hull->frame.width() * 0.5) <= 0.75 &&
							std::abs(along - hull->frame.length() * 0.6) <= 1.5;
		editor.set_block_absolute(glazed ? GRAY_STAINED_GLASS : roof, x, top, z);
		if (inside) {
			if (!args.interior && !args.sandbox() && (x + 2 * z) % 5 == 0)
				editor.set_block_absolute(LIGHT, x, top - 1, z);
			continue;
		}
		const bool end = std::min(along, hull->frame.length() - along) < hull->deck + 1.0;
		const int longitudinal = static_cast<int>(std::lround(along));
		const int window_phase = (longitudinal % period + period) % period;
		const bool window = end ? across >= 1.0 && across <= hull->frame.width() - 1.0
								: window_phase < pane;
		for (int y = floor + 1; y < top; ++y) {
			if (has_door && x == door_x && z == door_z && y <= floor + 2) {
				const auto half = y == floor + 1 ? "lower" : "upper";
				editor.set_block_with_properties_absolute(
						door_block(half, facing(-dx, -dz)), x, y, z);
			} else {
				editor.set_block_absolute(
						window && y >= glass_from ? LIGHT_GRAY_STAINED_GLASS : wall, x, y,
						z);
			}
		}
	}
	const int side = rng.random_bool() ? -1 : 1;
	const int detail_x = door_x - dx + side * dz;
	const int detail_z = door_z - dz - side * dx;
	if (has_door && hull->frame.width() >= 4.0 &&
			hull->cells.contains({detail_x, detail_z}) &&
			!hull->cabin.contains({detail_x, detail_z}) &&
			hull->cabin.contains({detail_x + dx, detail_z + dz})) {
		const auto deck_block = editor.get_block_absolute(detail_x, floor, detail_z);
		if (deck_block &&
				(deck_block->id() == trim.id() || deck_block->id() == OAK_PLANKS.id()) &&
				editor.try_set_block_with_properties_absolute(
						BlockWithProperties{SPRUCE_LOG}, detail_x, floor + 1, detail_z,
						std::nullopt, std::nullopt)) {
			const bool lit = way.tags.get("lit").empty() ? rng.random_bool()
														 : way.tags.get("lit") == "yes";
			// Keep the planter choices aligned with the Rust houseboat renderer.
			// FLOWER_POT resolves to the potted poppy in the target game.
			static const std::array<Block, 4> plants{
					FLOWER_POT, POTTED_RED_TULIP, POTTED_DANDELION, POTTED_BLUE_ORCHID};
			const Block detail =
					lit ? LANTERN
						: plants[rng.uniform(static_cast<std::uint32_t>(plants.size()))];
			editor.set_block_absolute(detail, detail_x, floor + 2, detail_z);
		}
	}
	if (args.interior && hull->cabin.size() >= 24) {
		std::vector<std::pair<int, int>> cabin(hull->cabin.begin(), hull->cabin.end());
		std::sort(cabin.begin(), cabin.end());
		int min_x = std::numeric_limits<int>::max();
		int min_z = std::numeric_limits<int>::max();
		int max_x = std::numeric_limits<int>::min();
		int max_z = std::numeric_limits<int>::min();
		for (const auto &node : way.nodes) {
			min_x = std::min(min_x, node.x);
			min_z = std::min(min_z, node.z);
			max_x = std::max(max_x, node.x);
			max_z = std::max(max_z, node.z);
		}
		static const interior_uses::InteriorUseIndex empty_index;
		const auto &uses = interior_index ? *interior_index : empty_index;
		const interior_uses::PlanInputs inputs{way.tags, "houseboat", 1, 0, false,
				cabin.size(), {(min_x + max_x) / 2, (min_z + max_z) / 2},
				uses.tenants(way.id), uses.area(way.id)};
		const auto plan = interior_uses::plan_interior(inputs);
		const std::vector<int> floor_levels{floor};
		std::vector<interior_uses::Entry> entrances;
		if (has_door)
			entrances.push_back({{door_x + dx, door_z + dz}, hull->inward});
		const InteriorRequest request{cabin, floor_levels, floor, top - floor - 1, 0,
				wall, plan, false, building_passages, 0, entrances,
				{{min_x, min_z}, {max_x, max_z}}, uses.claims(way.id), args.scale,
				OAK_PLANKS, way.id, false, true};
		generate_building_interior(editor, request);
	}
	return building_facade::FacadeAnchor{door_x, door_z, {-dx, -dz}, floor + 3, floor + 2,
			has_door ? std::optional<std::pair<int, int>>(hull->door) : std::nullopt};
}

} // namespace arnis::element_processing::fm_houseboats
