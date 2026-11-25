#include "mobile_homes.h"

#include "area_layout.h"
#include "../block_definitions.h"
#include "../bresenham.h"
#include "../deterministic_rng.h"
#include "../strict_parse.h"
#include "buildings.h"
#include "../structures/structures.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <iterator>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <string_view>
#include <tuple>

namespace arnis::mobile_homes
{
namespace
{
using Cell = std::pair<int, int>;
namespace area_layout = element_processing::area_layout;
using area_layout::Frame;
constexpr std::string_view PARK_TAG = "arnis:mobile_home";
constexpr std::array<std::string_view, 4> MAPPED_TYPES{
		"static_caravan", "mobile_home", "trailer", "caravan"};
constexpr std::array<Cell, 4> SIDES{{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};

std::string_view trim(std::string_view value)
{
	while (!value.empty() && std::isspace(static_cast<unsigned char>(value.front())))
		value.remove_prefix(1);
	while (!value.empty() && std::isspace(static_cast<unsigned char>(value.back())))
		value.remove_suffix(1);
	return value;
}

std::optional<std::string> tag(const tags_t &tags, std::string_view key)
{
	const auto found = tags.find(std::string(key));
	if (found == tags.end())
		return std::nullopt;
	return found->second;
}

bool overture_guess(const tags_t &tags)
{
	return tag(tags, "source") == "overture_maps" ||
		   tag(tags, "arnis:height_source") == "overture_maps";
}

bool one_storey(const tags_t &tags)
{
	if (overture_guess(tags))
		return true;
	const auto levels = tag(tags, "building:levels");
	if (!levels)
		return true;
	const auto parsed = strict_parse::f64(trim(*levels));
	return !parsed || *parsed < 2.0;
}

bool named_as_park(std::string name)
{
	std::transform(name.begin(), name.end(), name.begin(),
			[](unsigned char c) { return static_cast<char>(std::tolower(c)); });
	constexpr std::array<std::string_view, 11> phrases{"trailer", "mobile home",
			"mobile park", "mobile estate", "mobile village", "mobile court",
			"mobile manor", "mobile ranch", "mobile villa", "mobile community",
			"manufactured home"};
	for (auto phrase : phrases)
		if (name.find(phrase) != std::string::npos)
			return true;
	std::string word;
	for (unsigned char c : name) {
		if (std::isalnum(c)) {
			word.push_back(static_cast<char>(c));
		} else {
			if (word == "mhp")
				return true;
			word.clear();
		}
	}
	return word == "mhp";
}

bool could_be_one(const tags_t &tags)
{
	const auto building = tag(tags, "building");
	const bool plain =
			building && (*building == "yes" || *building == "house" ||
								*building == "residential" || *building == "detached" ||
								*building == "bungalow" || *building == "cabin" ||
								(*building == "apartments" &&
										tag(tags, "source") == "overture_maps"));
	for (auto key : {"amenity", "shop", "office", "craft", "leisure", "tourism",
				 "man_made", "building:part"})
		if (tags.contains(key))
			return false;
	bool low = overture_guess(tags);
	if (const auto height = tag(tags, "height")) {
		std::string_view value = *height;
		while (!value.empty() && value.back() == 'm')
			value.remove_suffix(1);
		const auto parsed = strict_parse::f64(trim(value));
		low = low || !parsed || *parsed <= 6.0;
	} else {
		low = true;
	}
	return plain && low && one_storey(tags);
}

double ring_area(const std::vector<ProcessedNode> &nodes)
{
	double twice = 0.0;
	for (std::size_t i = 1; i < nodes.size(); ++i)
		twice += static_cast<double>(nodes[i - 1].x) * nodes[i].z -
				 static_cast<double>(nodes[i].x) * nodes[i - 1].z;
	return std::abs(twice) * 0.5;
}

bool shaped_like_one(const std::vector<ProcessedNode> &nodes, double scale)
{
	const auto frame = Frame::of(nodes);
	if (!frame || scale <= 0.0)
		return false;
	const double length = frame->length() / scale;
	const double width = frame->width() / scale;
	const double area = ring_area(nodes) / (scale * scale);
	if (width < 2.5 || length > 30.0 || area < 0.75 * length * width)
		return false;
	if (width <= 6.0)
		return length >= 8.0 && length >= 2.4 * width;
	return width <= 12.5 && length <= 26.0 && length >= 1.3 * width && area <= 260.0;
}

struct Park
{
	area_layout::Bounds bounds{};
	std::vector<std::vector<ProcessedNode>> rings;
};

Cell snap(std::pair<double, double> v)
{
	return std::abs(v.first) >= std::abs(v.second) ? Cell{v.first >= 0.0 ? 1 : -1, 0}
												   : Cell{0, v.second >= 0.0 ? 1 : -1};
}

Cell step(Cell p, Cell d, int n = 1)
{
	return {p.first + d.first * n, p.second + d.second * n};
}

int floor_div(int value, int divisor)
{
	int q = value / divisor;
	if (value < 0 && value % divisor)
		--q;
	return q;
}

std::string facing(Cell n)
{
	if (n.first > 0)
		return "east";
	if (n.first < 0)
		return "west";
	if (n.second > 0)
		return "south";
	return "north";
}

BlockWithProperties prop(Block block, BlockProperties properties)
{
	return BlockWithProperties(block, std::move(properties));
}

template <typename T, std::size_t N>
T pick(ChaCha8Rng &rng, const std::array<std::pair<T, std::uint32_t>, N> &options)
{
	std::uint32_t total = 0;
	for (const auto &[value, weight] : options) {
		(void)value;
		total += weight;
	}
	auto roll = rng.uniform(total);
	for (const auto &[value, weight] : options) {
		if (roll < weight)
			return value;
		roll -= weight;
	}
	return options.front().first;
}

} // namespace

bool claims(const tags_t &tags)
{
	const auto building = tag(tags, "building");
	const bool mapped = building && std::find(MAPPED_TYPES.begin(), MAPPED_TYPES.end(),
											*building) != MAPPED_TYPES.end();
	return (mapped || tags.contains(std::string(PARK_TAG))) && one_storey(tags);
}

bool is_trailer_park(const tags_t &tags)
{
	const auto residential = tag(tags, "residential");
	if (residential &&
			(*residential == "trailer_park" || *residential == "mobile_home_park" ||
					*residential == "mobile_home" || *residential == "mobile"))
		return true;
	const bool area = tag(tags, "landuse") == "residential" ||
					  tag(tags, "place") == "neighbourhood";
	const auto name = tag(tags, "name");
	return area && name && named_as_park(*name);
}

void prepare(std::vector<ProcessedElement> &elements, double scale)
{
	constexpr int CELL_SIZE = 128;
	std::vector<Park> parks;
	for (const auto &element : elements) {
		if (!is_trailer_park(element.tags()))
			continue;
		Park park;
		if (element.is_way()) {
			park.rings.push_back(element.as_way().nodes);
		} else if (element.is_relation()) {
			for (const auto &member : element.as_relation().members)
				if (member.role != ProcessedMemberRole::Part && member.way)
					park.rings.push_back(member.way->nodes);
		} else {
			continue;
		}
		std::vector<ProcessedNode> all;
		for (const auto &ring : park.rings)
			all.insert(all.end(), ring.begin(), ring.end());
		const auto bounds = area_layout::bounds(all);
		if (!bounds)
			continue;
		park.bounds = *bounds;
		parks.push_back(std::move(park));
	}
	if (parks.empty())
		return;
	std::map<Cell, std::vector<std::size_t>> grid;
	for (std::size_t i = 0; i < parks.size(); ++i) {
		const auto &b = parks[i].bounds;
		const int x0 = floor_div(static_cast<int>(b[0]), CELL_SIZE);
		const int z0 = floor_div(static_cast<int>(b[1]), CELL_SIZE);
		const int x1 = floor_div(static_cast<int>(b[2]), CELL_SIZE);
		const int z1 = floor_div(static_cast<int>(b[3]), CELL_SIZE);
		for (int x = x0; x <= x1; ++x)
			for (int z = z0; z <= z1; ++z)
				grid[{x, z}].push_back(i);
	}
	for (auto &element : elements) {
		if (!element.is_way())
			continue;
		auto &way = element.as_way();
		if (way.nodes.size() < 4 || claims(way.tags) || !could_be_one(way.tags))
			continue;
		std::vector<ProcessedNode> open(way.nodes.begin(), way.nodes.end() - 1);
		const auto center = area_layout::centroid(open);
		const Cell key{floor_div(static_cast<int>(center.first), CELL_SIZE),
				floor_div(static_cast<int>(center.second), CELL_SIZE)};
		const auto found = grid.find(key);
		if (found == grid.end())
			continue;
		const bool in_park = std::any_of(
				found->second.begin(), found->second.end(), [&](std::size_t i) {
					std::vector<const std::vector<ProcessedNode> *> rings;
					for (const auto &ring : parks[i].rings)
						rings.push_back(&ring);
					return area_layout::inside(parks[i].bounds, center) &&
						   area_layout::point_in_rings(rings, center);
				});
		if (in_park && shaped_like_one(way.nodes, scale))
			way.tags[std::string(PARK_TAG)] = "yes";
	}
}

bool generate(WorldEditor &editor, const ProcessedWay &way,
		const std::vector<std::pair<int32_t, int32_t>> &fill, int ground,
		const Args &args, const RoadMaskBitmap &roads,
		const BuildingFootprintBitmap &footprints)
{
	if (!claims(way.tags) || fill.empty())
		return false;
	const auto frame = Frame::of(way.nodes);
	if (!frame)
		return false;
	std::set<Cell> cells(fill.begin(), fill.end());
	for (std::size_t i = 1; i < way.nodes.size(); ++i)
		for (const auto &[x, y, z] : bresenham_line(way.nodes[i - 1].x, 0,
					 way.nodes[i - 1].z, way.nodes[i].x, 0, way.nodes[i].z)) {
			(void)y;
			cells.emplace(x, z);
		}
	const Cell along = snap(frame->along);
	Cell front = frame->across_axis();
	if (front.first == along.first && front.second == along.second)
		front = {-front.first, -front.second};
	int length = static_cast<int>(std::lround(frame->length()));
	int width = static_cast<int>(std::lround(frame->width()));
	if (width < 3 || length < 5 || cells.size() < 15)
		return false;
	const double scale = std::max(0.1, args.scale);
	auto rng = element_rng(way.id ^ 0x7A11'E400'0000'0001ULL);
	const int floor = ground + std::max(1, static_cast<int>(std::lround(.7 * scale)));
	const int wall_top = floor + std::max(2, static_cast<int>(std::lround(2.4 * scale)));
	const int eave = wall_top + 1;
	auto has = [&](Cell p) { return cells.contains(p); };
	auto wall = [&](Cell p) {
		return std::any_of(
				SIDES.begin(), SIDES.end(), [&](Cell d) { return !has(step(p, d)); });
	};
	// Rust's Shell::side() keeps one wall cell per rounded along-position,
	// preferring straight wall cells over corners. Use that same canonical side
	// for door, AC, and yard placement so ties don't depend on x/z iteration.
	auto side = [&](Cell direction) {
		std::map<int, std::pair<Cell, bool>> selected;
		for (const Cell c : cells) {
			if (has(step(c, direction)))
				continue;
			const int a =
					static_cast<int>(std::lround(frame->local(c.first, c.second).first));
			const bool corner =
					!has(step(c, along)) || !has(step(c, {-along.first, -along.second}));
			auto [it, inserted] = selected.emplace(a, std::pair{c, corner});
			if (!inserted && it->second.second && !corner)
				it->second = {c, false};
		}
		std::map<int, Cell> result;
		for (const auto &[a, candidate] : selected)
			result.emplace(a, candidate.first);
		return result;
	};
	auto nearest = [](const std::map<int, Cell> &candidates,
						   int at) -> std::optional<Cell> {
		if (candidates.empty())
			return std::nullopt;
		auto best = candidates.begin();
		for (auto it = std::next(best); it != candidates.end(); ++it)
			if (std::pair{std::abs(it->first - at), it->first} <
					std::pair{std::abs(best->first - at), best->first})
				best = it;
		return best->second;
	};
	const Cell back_direction{-front.first, -front.second};
	const Block siding = pick(
			rng, std::array<std::pair<Block, std::uint32_t>, 9>{
						 {{WHITE_CONCRETE, 20}, {SMOOTH_QUARTZ, 8}, {BIRCH_PLANKS, 14},
								 {SMOOTH_SANDSTONE, 12}, {WHITE_TERRACOTTA, 8},
								 {END_STONE_BRICKS, 6}, {LIGHT_BLUE_TERRACOTTA, 9},
								 {LIGHT_GRAY_CONCRETE, 10}, {CALCITE, 5}}});
	std::optional<Block> band;
	if (rng.random_bool(.15)) {
		const Block selected = pick(
				rng, std::array<std::pair<Block, std::uint32_t>, 4>{
							 {{LIGHT_BLUE_TERRACOTTA, 3}, {GRAY_TERRACOTTA, 2},
									 {BROWN_TERRACOTTA, 2}, {LIGHT_GRAY_CONCRETE, 2}}});
		if (selected != siding)
			band = selected;
	}
	Block skirting;
	do {
		skirting = pick(rng,
				std::array<std::pair<Block, std::uint32_t>, 7>{
						{{STONE_BRICKS, 5}, {LIGHT_GRAY_TERRACOTTA, 4},
								{GRAY_TERRACOTTA, 3}, {POLISHED_ANDESITE, 3},
								{WHITE_TERRACOTTA, 2}, {BRICK, 2}, {COBBLESTONE, 2}}});
	} while (skirting == siding);
	const auto roof = pick(
			rng, std::array<std::pair<std::pair<Block, Block>, std::uint32_t>, 4>{
						 {{{SMOOTH_STONE, SMOOTH_STONE_SLAB}, 35},
								 {{SMOOTH_QUARTZ, SMOOTH_QUARTZ_SLAB}, 20},
								 {{POLISHED_ANDESITE, POLISHED_ANDESITE_SLAB}, 25},
								 {{COBBLED_DEEPSLATE, COBBLED_DEEPSLATE_SLAB}, 20}}});
	const Block roof_block = roof.first, roof_slab = roof.second;
	const Block door = pick(rng, std::array<std::pair<Block, std::uint32_t>, 2>{
										 {{BIRCH_DOOR, 5}, {DARK_OAK_DOOR_LOWER, 4}}});
	const Block glass = pick(rng, std::array<std::pair<Block, std::uint32_t>, 2>{
										  {{GLASS, 4}, {LIGHT_GRAY_STAINED_GLASS, 1}}});
	std::optional<Block> shutters;
	if (rng.random_bool(.35))
		shutters = pick(rng,
				std::array<std::pair<Block, std::uint32_t>, 3>{{{DARK_OAK_TRAPDOOR, 3},
						{SPRUCE_TRAPDOOR, 2}, {IRON_TRAPDOOR, 1}}});
	const auto deck_material =
			pick(rng, std::array<std::pair<std::pair<Block, Block>, std::uint32_t>, 2>{
							  {{{OAK_PLANKS, OAK_STAIRS}, 3},
									  {{SPRUCE_PLANKS, SPRUCE_STAIRS}, 2}}});
	const Block planks = deck_material.first, stair_block = deck_material.second;
	const bool peaked = rng.random_bool(.35);
	// Match Rust's draw order: choose the unit's appearance first, then choose
	// the road-facing entrance side and its position.
	const int road_reach = width + static_cast<int>(std::lround(12.0 * scale));
	auto road_distance = [&](Cell direction) {
		int best = std::numeric_limits<int>::max();
		for (const auto &[a, c] : side(direction)) {
			(void)a;
			for (int k = 1; k <= road_reach; ++k)
				if (roads.contains(c.first + direction.first * k,
							c.second + direction.second * k)) {
					best = std::min(best, k);
					break;
				}
		}
		return best;
	};
	const int front_road = road_distance(front);
	const int back_road = road_distance(back_direction);
	if (back_road < front_road || (back_road == front_road && rng.random_bool(.5)))
		front = back_direction;
	constexpr std::array<double, 4> door_shares{.3, .35, .65, .7};
	const int door_at = std::clamp(
			static_cast<int>(std::lround(
					length * door_shares[rng.uniform(
									 static_cast<std::uint32_t>(door_shares.size()))])),
			2, std::max(2, length - 3));
	const auto door_cell = nearest(side(front), door_at);
	const Cell back{-front.first, -front.second};
	const int period = std::max(3, static_cast<int>(std::lround(3.5 * scale)));
	const int pane = rng.random_bool(.5) ? 1 : 2;
	const int front_phase =
			static_cast<int>(rng.uniform(static_cast<std::uint32_t>(period)));
	const int back_phase =
			static_cast<int>(rng.uniform(static_cast<std::uint32_t>(period)));
	const bool rear_door = rng.random_bool(.4);
	const int rear_at = length - door_at;
	std::optional<Cell> rear_door_cell;
	if (rear_door)
		rear_door_cell = nearest(side(back), rear_at);
	std::vector<Cell> door_cells;
	if (door_cell)
		door_cells.push_back(*door_cell);
	if (rear_door_cell)
		door_cells.push_back(*rear_door_cell);
	const int window_low = floor + std::max(1, static_cast<int>(std::lround(scale))) + 1;
	const int window_high = wall_top - static_cast<int>(std::lround(0.4 * scale));
	std::set<Cell> glazed;
	double middle = 0.0;
	for (const Cell c : cells) {
		const auto across = frame->local(c.first, c.second).second;
		middle = std::max(
				middle, std::max(0.0, std::min(across, frame->width() - across)));
	}
	for (const Cell c : cells) {
		if (!wall(c)) {
			editor.set_block_absolute(
					planks, c.first, floor, c.second, std::nullopt, std::nullopt);
		} else {
			const int base =
					args.terrain_enabled()
							? editor.terrain_level(c.first, c.second).value_or(ground)
							: ground;
			for (int y = std::min(base, floor); y <= floor; ++y)
				editor.set_block_absolute(
						skirting, c.first, y, c.second, std::nullopt, std::nullopt);
			const auto local = frame->local(c.first, c.second);
			const int a = static_cast<int>(std::lround(local.first));
			const int across = static_cast<int>(std::lround(local.second));
			const bool front_wall = !has(step(c, front));
			const bool back_wall = !has(step(c, back));
			const bool end_wall =
					!has(step(c, along)) || !has(step(c, {-along.first, -along.second}));
			const bool straight =
					has(step(c, along)) && has(step(c, {-along.first, -along.second}));
			const bool front_door = door_cell && c == *door_cell;
			const bool rear_entry = rear_door_cell && c == *rear_door_cell;
			const bool door_here = front_door || rear_entry;
			const bool long_window =
					straight && a > 1 && a < length - 1 &&
					((a - (front_wall ? front_phase : back_phase) + period) % period <
							pane) &&
					(front_wall ? std::abs(a - door_at) > 1
								: !rear_door || std::abs(a - rear_at) > 1);
			const bool double_wide = static_cast<double>(width) / scale > 6.5;
			const bool end_window =
					double_wide ? (across == width / 3 || across == width - width / 3)
								: across == width / 2;
			const bool is_window =
					!door_here && (front_wall		  ? long_window
										  : back_wall ? long_window
													  : end_wall && end_window);
			if (is_window)
				glazed.insert(c);
			for (int y = floor + 1; y <= wall_top; ++y) {
				Block block = is_window && y >= window_low && y <= window_high
									  ? glass
									  : (y == floor + 1 && band ? *band : siding);
				if (door_here && y >= floor + 3)
					block = siding;
				if (door_here && (y == floor + 1 || y == floor + 2)) {
					const bool lower = y == floor + 1;
					const Cell outward = rear_entry ? back : front;
					const BlockWithProperties state = prop(door,
							{{"half", lower ? "lower" : "upper"},
									{"facing", facing(outward)}, {"hinge", "left"}});
					editor.set_block_with_properties_absolute(
							state, c.first, y, c.second, std::nullopt, std::nullopt);
				} else {
					editor.set_block_absolute(
							block, c.first, y, c.second, std::nullopt, std::nullopt);
				}
			}
		}
		const auto local = frame->local(c.first, c.second);
		// Shell::depth() and the roof rise are measured in world blocks in Rust;
		// only the single/double-wide classification is measured in metres.
		const double depth =
				std::max(0.0, std::min(local.second, frame->width() - local.second));
		const bool double_wide = frame->width() / scale > 6.5;
		const double steps = double_wide
									 ? std::clamp(std::floor((middle - .5) / 2.0), 0.0,
											   std::max(2.0, std::round(2.0 * scale)))
									 : (peaked && middle >= 1.75 ? 1.0 : 0.0);
		const double run = double_wide ? 2.0 : (peaked && middle >= 1.75 ? .5 : 1.0);
		const int roof_rows =
				depth < .5 ? 1
						   : 2 + static_cast<int>(std::max(0.0,
										 steps - std::floor((middle - depth) / run)));
		for (int k = 0; k < roof_rows / 2; ++k)
			editor.set_block_absolute(
					roof_block, c.first, eave + k, c.second, std::nullopt, std::nullopt);
		if (roof_rows % 2)
			editor.set_block_absolute(roof_slab, c.first, eave + roof_rows / 2, c.second,
					std::nullopt, std::nullopt);
	}
	std::set<Cell> taken;
	auto terrain_at = [&](Cell p) {
		return args.terrain_enabled()
					   ? editor.terrain_level(p.first, p.second).value_or(ground)
					   : ground;
	};
	auto free = [&](Cell p) {
		return !cells.contains(p) && !taken.contains(p) &&
			   !footprints.contains(p.first, p.second) &&
			   !roads.contains(p.first, p.second) &&
			   !editor.is_mapped_water(p.first, p.second) && terrain_at(p) < floor;
	};
	auto stair_run =
			[&](Cell from, Cell out) -> std::optional<std::vector<std::pair<Cell, int>>> {
		const Cell first = step(from, out);
		const int drop = floor - terrain_at(first);
		if (drop > 4)
			return std::nullopt;
		std::vector<std::pair<Cell, int>> run;
		for (int i = 1; i <= drop; ++i) {
			const Cell p = step(from, out, i);
			const int y = floor + 1 - i;
			if (!free(p) || terrain_at(p) >= y)
				return std::nullopt;
			run.emplace_back(p, y);
		}
		return run;
	};
	auto place_steps = [&](Cell from, Cell out) {
		const auto run = stair_run(from, out);
		if (!run)
			return;
		const StairFacing facing = out.first > 0	? StairFacing::West
								   : out.first < 0	? StairFacing::East
								   : out.second > 0 ? StairFacing::North
													: StairFacing::South;
		const auto state =
				create_stair_with_properties(stair_block, facing, StairShape::Straight);
		for (const auto &[p, y] : *run) {
			editor.set_block_with_properties_absolute(
					state, p.first, y, p.second, std::nullopt, std::nullopt);
			taken.insert(p);
		}
	};
	auto make_deck = [&](Cell door_pos, Cell out, bool porch) {
		const int deck_width = std::max(3, static_cast<int>(std::lround(4.0 * scale)));
		const int depth = std::max(2, static_cast<int>(std::lround(2.0 * scale)));
		const int u0 = -1, u1 = deck_width - 2;
		std::vector<std::tuple<int, int, Cell>> deck_cells;
		for (int t = 1; t <= depth; ++t)
			for (int u = u0; u <= u1; ++u) {
				const Cell p = step(step(door_pos, out, t), along, u);
				if (!free(p) || terrain_at(p) < floor - 4)
					return false;
				deck_cells.emplace_back(t, u, p);
			}
		const Cell gate = step(door_pos, out, depth);
		if (!stair_run(gate, out))
			return false;
		for (const auto &[t, u, p] : deck_cells) {
			taken.insert(p);
			editor.set_block_absolute(
					planks, p.first, floor, p.second, std::nullopt, std::nullopt);
			const bool corner = t == depth && (u == u0 || u == u1);
			if (corner)
				for (int y = terrain_at(p) + 1; y < floor; ++y)
					editor.set_block_absolute(
							OAK_FENCE, p.first, y, p.second, std::nullopt, std::nullopt);
			const bool edge = t == depth || u == u0 || u == u1;
			if (edge && !(t == depth && u == 0))
				editor.set_block_absolute(OAK_FENCE, p.first, floor + 1, p.second,
						std::nullopt, std::nullopt);
			if (porch) {
				if (corner)
					for (int y = floor + 2; y < eave; ++y)
						editor.set_block_absolute(OAK_FENCE, p.first, y, p.second,
								std::nullopt, std::nullopt);
				editor.set_block_absolute(
						roof_slab, p.first, eave, p.second, std::nullopt, std::nullopt);
			}
		}
		place_steps(gate, out);
		return true;
	};
	// Both entrances use the same clearance-checked stair run. A front deck is
	// optional, but is rejected unless its far edge can also be reached safely.
	if (door_cell) {
		const bool porch = rng.random_bool(.35);
		if (!(rng.random_bool(.45) && make_deck(*door_cell, front, porch)))
			place_steps(*door_cell, front);
		taken.insert(step(*door_cell, front));
	}
	if (rear_door_cell) {
		place_steps(*rear_door_cell, back);
		taken.insert(step(*rear_door_cell, back));
	}
	if (shutters) {
		const BlockWithProperties shutter(prop(*shutters,
				{{"facing", facing(front)}, {"open", "true"}, {"half", "top"}}));
		for (const Cell window : glazed) {
			if (has(step(window, front)))
				continue;
			for (const Cell tangent : {along, Cell{-along.first, -along.second}}) {
				const Cell adjacent = step(window, tangent);
				if (!has(adjacent) || has(step(adjacent, front)) ||
						glazed.contains(adjacent) ||
						(door_cell && adjacent == *door_cell) ||
						(rear_door_cell && adjacent == *rear_door_cell))
					continue;
				const Cell outside = step(adjacent, front);
				if (!free(outside))
					continue;
				for (int y = window_low; y <= window_high; ++y)
					editor.set_block_with_properties_absolute(shutter, outside.first, y,
							outside.second, std::nullopt, std::nullopt);
			}
		}
	}
	// Ancillary yard details stay outside the mapped building/road/water masks.
	if (rng.random_bool(.2)) {
		const int len = std::max(4, static_cast<int>(std::lround(6.0 * scale)));
		const std::pair<int, int> span = door_at < length / 2
												 ? std::pair{length - 1 - len, length - 1}
												 : std::pair{1, 1 + len};
		const int depth = std::max(3, static_cast<int>(std::lround(3.5 * scale)));
		const auto front_side = side(front);
		std::vector<std::tuple<int, int, Cell>> carport;
		bool valid = true;
		for (int a = span.first; a <= span.second && valid; ++a) {
			const auto found = front_side.find(a);
			if (found == front_side.end()) {
				valid = false;
				break;
			}
			for (int t = 1; t <= depth; ++t) {
				const Cell p = step(found->second, front, t);
				if (!free(p) || terrain_at(p) < floor - 4) {
					valid = false;
					break;
				}
				carport.emplace_back(a, t, p);
			}
		}
		const auto seed = rng.random_u64();
		if (valid) {
			const Block cover = (seed & 1) ? SMOOTH_QUARTZ_SLAB : SMOOTH_STONE_SLAB;
			const int middle = (span.first + span.second) / 2;
			for (const auto &[a, t, p] : carport) {
				taken.insert(p);
				editor.set_block_absolute(
						cover, p.first, eave, p.second, std::nullopt, std::nullopt);
				if (t == depth && (a == span.first || a == span.second || a == middle))
					for (int y = terrain_at(p) + 1; y < eave; ++y)
						editor.set_block_absolute(IRON_BARS, p.first, y, p.second,
								std::nullopt, std::nullopt);
			}
			if (((seed >> 1) % 5) < 3) {
				const auto found = front_side.find(middle);
				if (found != front_side.end()) {
					const Cell centre = step(found->second, front, depth / 2 + 1);
					structures::car::place_vehicle(editor, centre.first, centre.second,
							along.first ? 1 : 0, false, seed >> 8);
				}
			}
		}
	}
	if (rng.random_bool(.5)) {
		const int at = rng.random_bool(.5) ? length / 3 : length - length / 3;
		const auto back_wall = nearest(side(back), at);
		if (back_wall) {
			const Cell p = step(*back_wall, back);
			if (free(p)) {
				editor.set_block_absolute(SMOOTH_STONE, p.first, terrain_at(p) + 1,
						p.second, std::nullopt, std::nullopt);
				taken.insert(p);
			}
		}
	}
	if (rng.random_bool(.3)) {
		const Cell end = rng.random_bool(.5) ? along : Cell{-along.first, -along.second};
		const int mid = width / 2;
		std::map<int, Cell> candidates;
		for (const Cell c : cells)
			if (wall(c) && !has(step(c, end))) {
				const int across = static_cast<int>(
						std::lround(frame->local(c.first, c.second).second));
				if (across == mid || across == mid + 1)
					candidates.emplace(across, step(c, end, 2));
			}
		if (candidates.size() == 2 &&
				std::all_of(candidates.begin(), candidates.end(),
						[&](const auto &entry) { return free(entry.second); }))
			for (const auto &[a, p] : candidates) {
				(void)a;
				editor.set_block_absolute(SMOOTH_QUARTZ, p.first, terrain_at(p) + 1,
						p.second, std::nullopt, std::nullopt);
				taken.insert(p);
			}
	}
	if (args.interior && cells.size() >= 15) {
		std::map<int, Cell> by_back;
		for (const Cell c : cells) {
			if (wall(c) || !wall(step(c, back)))
				continue;
			const int a =
					static_cast<int>(std::lround(frame->local(c.first, c.second).first));
			if (std::abs(a - door_at) <= 1)
				continue;
			bool clear = true;
			for (const Cell d : door_cells) {
				const int door_a = static_cast<int>(
						std::lround(frame->local(d.first, d.second).first));
				if (std::abs(a - door_a) <= 1) {
					clear = false;
					break;
				}
			}
			if (clear)
				by_back.insert_or_assign(a, c);
		}
		if (by_back.size() >= 8) {
			std::vector<Cell> room;
			for (const auto &[a, c] : by_back) {
				(void)a;
				room.push_back(c);
			}
			if (door_at < length / 2)
				std::reverse(room.begin(), room.end());
			const int y = floor + 1;
			auto is_room = [&](Cell c) { return cells.contains(c) && !wall(c); };
			const Cell head = room[1];
			const Cell foot = step(head, front);
			if (is_room(foot)) {
				const std::string bed_facing = facing(back);
				for (const auto &[c, part] :
						{std::pair{foot, "foot"}, std::pair{head, "head"}}) {
					auto state = prop(
							RED_BED_NORTH_HEAD, {{"facing", bed_facing}, {"part", part},
														{"occupied", "false"}});
					editor.set_block_with_properties_absolute(
							state, c.first, y, c.second, std::nullopt, std::nullopt);
					editor.set_bed_block_entity_absolute(c.first, y, c.second);
				}
			}
			const std::string kitchen_facing = facing(front);
			const std::size_t centre = room.size() / 2;
			const std::size_t k0 = centre - 2, k1 = centre + 2;
			const std::array<Block, 4> kitchen{BARREL, CAULDRON, FURNACE, BARREL};
			for (std::size_t i = 0; i < kitchen.size(); ++i) {
				const Cell c = room[k0 + i];
				if (kitchen[i] == CAULDRON) {
					editor.set_block_absolute(
							kitchen[i], c.first, y, c.second, std::nullopt, std::nullopt);
				} else {
					auto state = prop(kitchen[i], {{"facing", kitchen_facing}});
					editor.set_block_with_properties_absolute(
							state, c.first, y, c.second, std::nullopt, std::nullopt);
				}
			}
			const auto seat = create_stair_with_properties(OAK_STAIRS,
					back.first > 0	  ? StairFacing::East
					: back.first < 0  ? StairFacing::West
					: back.second > 0 ? StairFacing::South
									  : StairFacing::North,
					StairShape::Straight);
			for (std::size_t i = 0; i < 3; ++i) {
				const std::size_t index = door_at < length / 2 ? i : room.size() - 1 - i;
				if (index >= k0 && index < k1)
					continue;
				const Cell c = room[index];
				editor.set_block_with_properties_absolute(
						seat, c.first, y, c.second, std::nullopt, std::nullopt);
			}
		}
	}
	return true;
}

} // namespace arnis::mobile_homes
