#include "fm_christmas.h"

#include "../block_definitions.h"
#include "../deterministic_rng.h"
#include "../ground_decoration.h"
#include "../osm_parser.h"
#include "../../../arnis_world_editor.h"
#include "connected_blocks.h"
#include "fm_christmas_filter.h"
#include "structure_kit.h"
#include "area_layout.h"
#include "way_segments.h"
#include "../floodfill.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>
#include <unordered_set>

namespace arnis::element_processing::christmas
{
namespace
{
constexpr std::string_view FEATURE_TAG = "xmas:feature";

std::string feature_value(const tags_t &tags)
{
	auto value = tags.get(std::string(FEATURE_TAG));
	if (value.empty())
		return {};
	const auto separator = value.find(';');
	if (separator != std::string::npos)
		value.resize(separator);
	const auto first = value.find_first_not_of(" \t\r\n");
	if (first == std::string::npos)
		return {};
	const auto last = value.find_last_not_of(" \t\r\n");
	value = value.substr(first, last - first + 1);
	std::transform(value.begin(), value.end(), value.begin(),
			[](unsigned char c) { return static_cast<char>(std::tolower(c)); });
	return value;
}

int tree_height(const tags_t &tags, double scale)
{
	double metres = 15.0;
	const auto value = tags.get("height");
	if (!value.empty()) {
		try {
			auto text = value;
			const auto first = text.find_first_not_of(" \t\r\n");
			if (first != std::string::npos)
				text.erase(0, first);
			const auto last = text.find_last_not_of(" \t\r\n");
			text.resize(last + 1);
			if (!text.empty() && text.back() == 'm')
				text.pop_back();
			const double parsed = std::stod(text);
			if (std::isfinite(parsed) && parsed > 0.0)
				metres = parsed;
		} catch (...) {
			// Rust falls back to the feature's default height on invalid tags.
		}
	}
	return static_cast<int>(std::clamp(std::round(metres * scale), 6.0, 40.0));
}

int tree_radius(int height)
{
	return static_cast<int>(std::clamp(std::round(height * 0.27), 2.0, 9.0));
}

std::uint64_t mix(std::uint64_t value)
{
	value ^= value >> 30;
	value *= 0xbf58476d1ce4e5b9ULL;
	value ^= value >> 27;
	value *= 0x94d049bb133111ebULL;
	return value ^ (value >> 31);
}

using Point = std::pair<int, int>;

bool undergrowth(const WorldEditor &editor, int x, int y, int z);
bool closed_way(const std::vector<ProcessedNode> &nodes);
void draw_tree(WorldEditor &editor, int x, int z, int height, std::uint64_t seed);

std::vector<Point> disc(Point center, int radius)
{
	std::vector<Point> cells;
	for (int dz = -radius; dz <= radius; ++dz)
		for (int dx = -radius; dx <= radius; ++dx)
			if (dx * dx + dz * dz <= radius * radius + radius)
				cells.emplace_back(center.first + dx, center.second + dz);
	return cells;
}

Point local(Point origin, Point right, Point back, int u, int v)
{
	return {origin.first + u * right.first + v * back.first,
			origin.second + u * right.second + v * back.second};
}

int floor_level(WorldEditor &editor, const std::vector<Point> &cells)
{
	int base = std::numeric_limits<int>::min();
	for (const auto &[x, z] : cells)
		base = std::max(base, editor.get_ground_level(x, z));
	return base == std::numeric_limits<int>::min() ? editor.get_ground_level(0, 0) : base;
}

class Canvas
{
	WorldEditor &editor_;
	Point origin_, right_, back_;
	int base_;

public:
	Canvas(WorldEditor &editor, Point origin, Point right, Point back, int base) :
			editor_(editor), origin_(origin), right_(right), back_(back), base_(base)
	{
	}
	Point cell(int u, int v) const { return local(origin_, right_, back_, u, v); }
	Point dir(int du, int dv) const
	{
		return {du * right_.first + dv * back_.first,
				du * right_.second + dv * back_.second};
	}
	const char *facing(int du, int dv) const
	{
		return structure_kit::facing_name(dir(du, dv));
	}
	void put(const Block &block, int u, int v, int y)
	{
		const auto [x, z] = cell(u, v);
		const int ay = base_ + y;
		if (undergrowth(editor_, x, ay, z))
			editor_.clear_block_absolute(x, ay, z);
		editor_.set_block_absolute(block, x, ay, z);
	}
	void prop(const Block &block, int u, int v, int y,
			const std::vector<std::pair<std::string, std::string>> &properties)
	{
		const auto [x, z] = cell(u, v);
		const int ay = base_ + y;
		if (undergrowth(editor_, x, ay, z))
			editor_.clear_block_absolute(x, ay, z);
		editor_.set_block_with_properties_absolute(
				structure_kit::with_props(block, properties), x, ay, z);
	}
	void force(const Block &block, int u, int v, int y)
	{
		const auto [x, z] = cell(u, v);
		editor_.set_block_absolute(
				block, x, base_ + y, z, std::nullopt, std::vector<Block>{});
	}
	void log(const Block &block, int u, int v, int y, int du, int dv)
	{
		const auto d = dir(du, dv);
		prop(block, u, v, y, {{"axis", du == 0 && dv == 0 ? "y" : d.first ? "x" : "z"}});
	}
	void stairs(const Block &block, int u, int v, int y, int du, int dv)
	{
		prop(block, u, v, y, {{"facing", facing(du, dv)}, {"half", "bottom"}});
	}
	void lantern(int u, int v, int y, bool hanging)
	{
		prop(block_definitions::LANTERN, u, v, y,
				{{"hanging", hanging ? "true" : "false"}});
	}
	void candles(int u, int v, int y, const Block &block, int count)
	{
		prop(block, u, v, y,
				{{"candles", std::to_string(std::clamp(count, 1, 4))}, {"lit", "true"}});
	}
	void footing(int u, int v, const Block &block)
	{
		const auto [x, z] = cell(u, v);
		for (int y = editor_.get_ground_level(x, z) + 1; y <= base_; ++y)
			editor_.set_block_absolute(block, x, y, z);
	}
	void fence(const Block &block, int u, int v, int y)
	{
		const auto [x, z] = cell(u, v);
		connected_blocks::place_connected(editor_, block, x, base_ + y, z);
	}
	int base() const { return base_; }
};

bool clear_site(WorldEditor &editor, const BuildingFootprintBitmap &footprints,
		const CoordinateBitmap &carriageway, const CoordinateBitmap &rail,
		const std::vector<Point> &cells, int height)
{
	if (std::any_of(cells.begin(), cells.end(),
				[&](const Point &p) { return !editor.in_bounds(p.first, p.second); }))
		return false;
	const int base = floor_level(editor, cells);
	for (const auto &[x, z] : cells) {
		if (!editor.in_bounds(x, z) || footprints.contains(x, z) ||
				carriageway.contains(x, z) || rail.contains(x, z))
			return false;
		const int floor = editor.get_ground_level(x, z);
		for (int y = floor + 1; y <= base + height; ++y) {
			const auto block = editor.get_block_absolute(x, y, z);
			if (block && *block != block_definitions::AIR &&
					!undergrowth(editor, x, y, z))
				return false;
		}
	}
	return true;
}

std::vector<Point> stall_cells(Point origin, Point right, Point back)
{
	std::vector<Point> cells;
	for (int u = -2; u <= 2; ++u)
		for (int v = -1; v <= 4; ++v)
			cells.push_back(local(origin, right, back, u, v));
	return cells;
}

void draw_market_stall(WorldEditor &editor, Point origin, Point right, Point back)
{
	const auto cells = stall_cells(origin, right, back);
	const int base = floor_level(editor, cells);
	Canvas canvas(editor, origin, right, back, base);
	const Block posts = block_definitions::SPRUCE_LOG;
	const Block boards = block_definitions::SPRUCE_PLANKS;
	const Block roof_a = block_definitions::RED_WOOL;
	const Block roof_b = block_definitions::WHITE_WOOL;

	for (int u : {-2, 2}) {
		for (int v : {0, 3}) {
			canvas.footing(u, v, block_definitions::STONE_BRICKS);
			for (int y = 1; y <= 4; ++y)
				canvas.log(posts, u, v, y, 0, 0);
		}
	}
	for (int u = -2; u <= 2; ++u) {
		canvas.put(boards, u, 4, 1);
		canvas.put(boards, u, 0, 4);
		canvas.put((u & 1) ? roof_a : roof_b, u, 0, 5);
		canvas.put((u & 1) ? roof_a : roof_b, u, 1, 5);
	}
	for (int v = 0; v <= 4; ++v) {
		canvas.put(boards, -2, v, 4);
		canvas.put(boards, 2, v, 4);
	}
	canvas.put(block_definitions::GLOWSTONE, 0, 2, 2);
	canvas.lantern(0, 2, 3, true);
}

void place_market_cluster(WorldEditor &editor,
		const BuildingFootprintBitmap &building_footprints,
		const CoordinateBitmap &carriageway, const CoordinateBitmap &rail, Point at,
		Point right, const std::vector<const std::vector<ProcessedNode> *> &rings)
{
	const Point back{-right.second, right.first};
	int placed = 0;
	for (int row = -1; row <= 1 && placed < 6; ++row) {
		for (int col = 0; col <= 1 && placed < 6; ++col) {
			const Point origin = local(at, right, back, col * 8 - 3, row * 8 - 1);
			const auto cells = stall_cells(origin, right, back);
			if (std::any_of(cells.begin(), cells.end(), [&](const Point &p) {
					return !editor.in_bounds(p.first, p.second);
				}))
				continue;
			if (!rings.empty() &&
					std::any_of(cells.begin(), cells.end(), [&](const Point &p) {
						return !area_layout::point_in_rings(
								rings, {p.first + 0.5, p.second + 0.5});
					}))
				continue;
			const bool dry =
					std::none_of(cells.begin(), cells.end(), [&](const Point &p) {
						const int y = editor.get_ground_level(p.first, p.second);
						return editor.is_lc_water(p.first, p.second) ||
							   editor.get_block_absolute(p.first, y, p.second) ==
									   std::optional<Block>(block_definitions::WATER);
					});
			if (dry && clear_site(editor, building_footprints, carriageway, rail, cells,
							   8)) {
				draw_market_stall(editor, origin, right, back);
				++placed;
			}
		}
	}
}

void place_market_cluster(WorldEditor &editor,
		const BuildingFootprintBitmap &building_footprints,
		const CoordinateBitmap &carriageway, const CoordinateBitmap &rail, Point at,
		Point right, const std::vector<ProcessedNode> *outline)
{
	const std::vector<const std::vector<ProcessedNode> *> rings =
			outline ? std::vector<const std::vector<ProcessedNode> *>{outline}
					: std::vector<const std::vector<ProcessedNode> *>{};
	place_market_cluster(
			editor, building_footprints, carriageway, rail, at, right, rings);
}

bool open_christmas_square(const tags_t &tags)
{
	if (tags.contains("building") || tags.get("covered") == "yes" ||
			tags.contains("tunnel") || tags.get("indoor") == "yes")
		return false;
	const auto layer = tags.get("layer");
	const auto level = tags.get("level");
	if ((!layer.empty() && layer.front() == '-') ||
			(!level.empty() && level.front() == '-'))
		return false;
	if (tags.get("place") == "square" || tags.get("amenity") == "marketplace" ||
			tags.get("area:highway") == "pedestrian")
		return tags.get("place") == "square" || tags.get("amenity") == "marketplace" ||
			   tags.get("area:highway") == "pedestrian";
	return (tags.get("highway") == "pedestrian" || tags.get("highway") == "footway") &&
		   (tags.get("area") == "yes" || tags.get("type") == "multipolygon");
}

std::optional<Point> feature_spot(const ProcessedElement &element)
{
	if (element.is_node()) {
		const auto &node = element.as_node();
		return Point{node.x, node.z};
	}
	if (element.is_way()) {
		const auto &way = element.as_way();
		if (closed_way(way.nodes)) {
			if (const auto p = area_layout::interior_point(way.nodes))
				return Point{static_cast<int>(std::llround(p->first)),
						static_cast<int>(std::llround(p->second))};
		}
		if (!way.nodes.empty()) {
			const auto &node = way.nodes[way.nodes.size() / 2];
			return Point{node.x, node.z};
		}
	}
	if (element.is_relation()) {
		std::vector<std::vector<ProcessedNode>> outer_rings;
		for (const auto &member : element.as_relation().members)
			if (member.role == ProcessedMemberRole::Outer && member.way)
				outer_rings.push_back(member.way->nodes);
		merge_way_segments(outer_rings);
		for (const auto &ring : outer_rings) {
			if (!closed_way(ring))
				continue;
			if (const auto p = area_layout::interior_point(ring))
				return Point{static_cast<int>(std::llround(p->first)),
						static_cast<int>(std::llround(p->second))};
		}
	}
	return std::nullopt;
}

void place_town_hall_trees(WorldEditor &editor,
		const std::vector<ProcessedElement> &elements, const Args &args,
		const BuildingFootprintBitmap &building_footprints,
		const CoordinateBitmap &carriageway, const CoordinateBitmap &rail)
{
	struct Square
	{
		std::uint64_t id;
		std::vector<std::vector<ProcessedNode>> outers;
		std::vector<std::vector<ProcessedNode>> inners;
		std::array<double, 4> bounds;
		Point middle;
		double size;
	};
	std::vector<Square> squares;
	std::vector<Point> halls;
	std::vector<std::pair<std::string, Point>> mapped;
	for (const auto &element : elements) {
		const auto &tags = element.tags();
		if (tags.get("amenity") == "townhall")
			if (const auto spot = feature_spot(element))
				halls.push_back(*spot);
		const auto feature = feature_value(tags);
		if (feature == "tree" || feature == "christmas_tree" || feature == "market" ||
				feature == "christmas_market") {
			if (const auto p = feature_spot(element))
				mapped.emplace_back(feature, *p);
		}
		if (!open_christmas_square(tags))
			continue;
		std::vector<std::vector<ProcessedNode>> outers, inners;
		std::uint64_t id = element.id();
		if (element.is_way()) {
			const auto &way = element.as_way();
			if (closed_way(way.nodes))
				outers.push_back(way.nodes);
		} else if (element.is_relation()) {
			const auto &relation = element.as_relation();
			for (const auto &member : relation.members) {
				if (!member.way)
					continue;
				if (member.role == ProcessedMemberRole::Outer)
					outers.push_back(member.way->nodes);
				else if (member.role == ProcessedMemberRole::Inner)
					inners.push_back(member.way->nodes);
			}
			merge_way_segments(outers);
			merge_way_segments(inners);
			std::erase_if(outers, [](const auto &ring) { return !closed_way(ring); });
			std::erase_if(inners, [](const auto &ring) { return !closed_way(ring); });
		}
		if (outers.empty())
			continue;
		std::optional<std::array<double, 4>> bounds;
		for (const auto &outer : outers) {
			const auto b = area_layout::bounds(outer);
			if (!b)
				continue;
			if (!bounds)
				bounds = *b;
			else {
				(*bounds)[0] = std::min((*bounds)[0], (*b)[0]);
				(*bounds)[1] = std::min((*bounds)[1], (*b)[1]);
				(*bounds)[2] = std::max((*bounds)[2], (*b)[2]);
				(*bounds)[3] = std::max((*bounds)[3], (*b)[3]);
			}
		}
		const auto middle = area_layout::interior_point(outers.front());
		if (!bounds || !middle)
			continue;
		const double width = bounds->at(2) - bounds->at(0) + 1.0;
		const double depth = bounds->at(3) - bounds->at(1) + 1.0;
		squares.push_back({id, std::move(outers), std::move(inners), *bounds,
				{static_cast<int>(std::llround(middle->first)),
						static_cast<int>(std::llround(middle->second))},
				width * depth});
	}
	std::unordered_set<std::uint64_t> used;
	std::vector<Point> inferred_trees;
	const double scale = args.scale;
	const int hall_reach = static_cast<int>(90.0 * scale);
	const int quiet = static_cast<int>(150.0 * scale);
	for (const auto &hall : halls) {
		if (!editor.in_bounds(hall.first, hall.second))
			continue;
		const Square *nearest = nullptr;
		double best = std::numeric_limits<double>::infinity();
		for (const auto &square : squares) {
			if (used.contains(square.id) || square.size < 250.0 * scale * scale)
				continue;
			const double dx = std::max({square.bounds[0] - hall.first,
					double(hall.first) - square.bounds[2], 0.0});
			const double dz = std::max({square.bounds[1] - hall.second,
					double(hall.second) - square.bounds[3], 0.0});
			if (std::hypot(dx, dz) > hall_reach)
				continue;
			const double d = std::hypot(double(square.middle.first) - hall.first,
					double(square.middle.second) - hall.second);
			if (d <= hall_reach && d < best) {
				best = d;
				nearest = &square;
			}
		}
		if (!nearest)
			continue;
		used.insert(nearest->id);
		const auto mapped_near = [&](std::string_view kind) {
			return std::any_of(mapped.begin(), mapped.end(), [&](const auto &entry) {
				const auto dx = std::int64_t(entry.second.first) - nearest->middle.first;
				const auto dz =
						std::int64_t(entry.second.second) - nearest->middle.second;
				return (entry.first == kind ||
							   (kind == "tree" && entry.first == "christmas_tree") ||
							   (kind == "market" && entry.first == "christmas_market")) &&
					   dx * dx + dz * dz <= std::int64_t(quiet) * quiet;
			});
		};
		const bool inferred_near =
				std::any_of(inferred_trees.begin(), inferred_trees.end(), [&](Point p) {
					const auto dx = std::int64_t(p.first) - nearest->middle.first;
					const auto dz = std::int64_t(p.second) - nearest->middle.second;
					return dx * dx + dz * dz <= std::int64_t(quiet) * quiet;
				});
		if (mapped_near("tree") || mapped_near("market") || inferred_near)
			continue;
		std::vector<const std::vector<ProcessedNode> *> ring_refs;
		std::vector<std::pair<int, int>> cells;
		ring_refs.reserve(nearest->outers.size() + nearest->inners.size());
		for (const auto &outer : nearest->outers) {
			ring_refs.push_back(&outer);
			std::vector<std::pair<int, int>> outline;
			outline.reserve(outer.size());
			for (const auto &node : outer)
				outline.emplace_back(node.x, node.z);
			auto filled = flood_fill_area(outline, nullptr);
			cells.insert(cells.end(), filled.begin(), filled.end());
		}
		for (const auto &inner : nearest->inners)
			ring_refs.push_back(&inner);
		std::sort(cells.begin(), cells.end());
		cells.erase(std::unique(cells.begin(), cells.end()), cells.end());
		std::erase_if(cells, [&](const auto &cell) {
			return !area_layout::point_in_rings(
					ring_refs, {cell.first + 0.5, cell.second + 0.5});
		});
		const Point target{
				static_cast<int>(
						(std::int64_t(nearest->middle.first) * 2 + hall.first) / 3),
				static_cast<int>(
						(std::int64_t(nearest->middle.second) * 2 + hall.second) / 3)};
		std::vector<Point> candidates;
		candidates.reserve(cells.size());
		for (const auto &cell : cells)
			candidates.emplace_back(cell.first, cell.second);
		std::stable_sort(candidates.begin(), candidates.end(), [&](Point a, Point b) {
			const auto score = [&](Point p) {
				const auto dx = std::int64_t(p.first) - target.first;
				const auto dz = std::int64_t(p.second) - target.second;
				return dx * dx + dz * dz;
			};
			return score(a) < score(b);
		});
		for (const Point at : candidates) {
			bool placed = false;
			for (const int height : {std::max(6, static_cast<int>(14.0 * scale)),
						 std::max(6, static_cast<int>(10.0 * scale)), 7}) {
				const auto canopy = tree_radius(height) + 1;
				const auto footprint = disc(at, canopy);
				if (std::any_of(footprint.begin(), footprint.end(), [&](Point p) {
						return !editor.in_bounds(p.first, p.second);
					}))
					continue;
				if (std::any_of(footprint.begin(), footprint.end(),
							[&](Point p) {
								return !area_layout::point_in_rings(ring_refs,
											   {p.first + 0.5, p.second + 0.5}) ||
									   editor.water_at(p.first, p.second) ||
									   editor.under_mapped_crown(p.first, p.second);
							}) ||
						!clear_site(editor, building_footprints, carriageway, rail,
								footprint, height + 5))
					continue;
				const auto seed = seeded(mix(nearest->id ^ 0x54524545ULL));
				draw_tree(editor, at.first, at.second, height, seed);
				inferred_trees.push_back(at);
				placed = true;
				break;
			}
			if (placed)
				break;
		}
	}
}

struct LightSpan
{
	Point a, b, into_a, into_b;
};

bool closed_way(const std::vector<ProcessedNode> &nodes)
{
	return nodes.size() >= 4 &&
		   ((nodes.front().id && nodes.front().id == nodes.back().id) ||
				   (nodes.front().x == nodes.back().x &&
						   nodes.front().z == nodes.back().z));
}

std::optional<LightSpan> light_span_at(double px, double pz, double nx, double nz,
		const BuildingFootprintBitmap &walls, int reach)
{
	const Point normal = std::abs(nx) >= std::abs(nz) ? Point{nx < 0.0 ? -1 : 1, 0}
													  : Point{0, nz < 0.0 ? -1 : 1};
	const Point center{
			static_cast<int>(std::floor(px)), static_cast<int>(std::floor(pz))};
	if (walls.contains(center.first, center.second))
		return std::nullopt;
	const auto side = [&](int sx, int sz) -> std::optional<std::pair<Point, Point>> {
		for (int k = 1; k <= reach; ++k) {
			const Point wall{center.first + sx * k, center.second + sz * k};
			if (walls.contains(wall.first, wall.second))
				return std::pair{Point{wall.first - sx, wall.second - sz}, Point{sx, sz}};
		}
		return std::nullopt;
	};
	const auto a = side(normal.first, normal.second);
	const auto b = side(-normal.first, -normal.second);
	if (!a || !b)
		return std::nullopt;
	const int width = std::abs(a->first.first - b->first.first) +
					  std::abs(a->first.second - b->first.second);
	if (width < 3)
		return std::nullopt;
	return LightSpan{a->first, b->first, a->second, b->second};
}

std::vector<LightSpan> light_spans_along(const std::vector<ProcessedNode> &nodes,
		const BuildingFootprintBitmap &walls, double step, int reach)
{
	std::vector<LightSpan> spans;
	double to_next = step / 2.0;
	for (std::size_t i = 1; i < nodes.size(); ++i) {
		const auto &a = nodes[i - 1];
		const auto &b = nodes[i];
		const double ax = a.x + 0.5, az = a.z + 0.5;
		const double dx = double(b.x) - a.x, dz = double(b.z) - a.z;
		const double len = std::hypot(dx, dz);
		if (len < 1e-6)
			continue;
		const double ux = dx / len, uz = dz / len;
		double t = to_next;
		while (t <= len) {
			if (auto span = light_span_at(
						ax + ux * t, az + uz * t, -uz, ux, walls, reach))
				spans.push_back(*span);
			t += step;
		}
		to_next = t - len;
	}
	return spans;
}

void draw_lights(WorldEditor &editor, const LightSpan &span)
{
	using namespace block_definitions;
	const int ground = std::max(editor.get_ground_level(span.a.first, span.a.second),
			editor.get_ground_level(span.b.first, span.b.second));
	const auto wall_at = [&](Point end, Point into, int y) {
		const auto block = editor.get_block_absolute(
				end.first + into.first, y, end.second + into.second);
		return block && *block != AIR;
	};
	int y = ground + 9;
	while (y >= ground + 6 &&
			!(wall_at(span.a, span.into_a, y) && wall_at(span.b, span.into_b, y)))
		--y;
	if (y < ground + 6)
		return;
	const double length = std::abs(span.a.first - span.b.first) +
						  std::abs(span.a.second - span.b.second);
	const double sag = length > 12.0 && y >= ground + 7 ? 2.0 : 1.0;
	const auto point = [&](double t) {
		return structure_kit::Point3{
				span.a.first + 0.5 + (span.b.first - span.a.first) * t,
				y + 0.5 - sag * 4.0 * t * (1.0 - t),
				span.a.second + 0.5 + (span.b.second - span.a.second) * t};
	};
	std::vector<std::pair<std::array<int, 3>, std::uint8_t>> cells;
	constexpr int pieces = 8;
	for (int i = 0; i < pieces; ++i)
		for (const auto &cell : structure_kit::line_cells(
					 point(double(i) / pieces), point(double(i + 1) / pieces)))
			if (cells.empty() || cells.back().first != cell.first)
				cells.push_back(cell);
	if (cells.empty())
		return;
	size_t middle = 0;
	for (size_t i = 0; i < cells.size(); ++i)
		if (cells[i].second != 1 &&
				std::abs(static_cast<std::int64_t>(i) -
						 static_cast<std::int64_t>(cells.size() / 2)) <
						std::abs(static_cast<std::int64_t>(middle) -
								 static_cast<std::int64_t>(cells.size() / 2)))
			middle = i;
	const std::array<std::pair<Point, const char *>, 2> along =
			span.into_a.first ? std::array{std::pair{Point{1, 0}, "east"},
										std::pair{Point{-1, 0}, "west"}}
							  : std::array{std::pair{Point{0, 1}, "south"},
										std::pair{Point{0, -1}, "north"}};
	std::vector<bool> hangs(cells.size(), false);
	int links = 0;
	for (std::size_t i = 0; i < cells.size(); ++i) {
		if (cells[i].second == 1)
			continue;
		++links;
		if ((i == middle && length >= 6.0) ||
				(links % 3 == 2 && (i > middle ? i - middle : middle - i) > 2))
			hangs[i] = true;
	}
	for (std::size_t i = 0; i < cells.size(); ++i) {
		const auto &[coord, axis] = cells[i];
		const auto [x, cy, z] = coord;
		const bool hang = hangs[i];
		const Block chain = hang || axis == 1 ? CHAIN_Y : axis == 2 ? CHAIN_Z : CHAIN_X;
		editor.set_block_absolute(chain, x, cy, z);
		if (!hang || editor.get_block_absolute(x, cy, z) != std::optional<Block>(CHAIN_Y))
			continue;
		editor.set_block_with_properties_absolute(
				structure_kit::with_props(LANTERN, {{"hanging", "true"}}), x, cy - 1, z);
		if (i == middle) {
			for (const auto &[dir, facing] : along)
				editor.set_block_with_properties_absolute(
						structure_kit::with_props(END_ROD, {{"facing", facing}}),
						x + dir.first, cy - 1, z + dir.second);
			if (cy - 2 >= ground + 4)
				editor.set_block_with_properties_absolute(
						structure_kit::with_props(END_ROD, {{"facing", "down"}}), x,
						cy - 2, z);
		}
	}
}

void place_pedestrian_street_lights(WorldEditor &editor,
		const std::vector<ProcessedElement> &elements, const Args &args,
		const BuildingFootprintBitmap &building_footprints)
{
	if (args.scale < 0.5)
		return;
	const auto quiet = static_cast<std::int64_t>(120.0 * args.scale);
	std::vector<Point> mapped_lights;
	for (const auto &element : elements) {
		if (feature_value(element.tags()) != "lighting")
			continue;
		if (const auto spot = feature_spot(element))
			mapped_lights.push_back(*spot);
	}
	std::size_t placed = 0;
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (way.nodes.size() < 2 || closed_way(way.nodes) ||
				way.tags.get("highway") != "pedestrian" ||
				way.tags.get("area") == "yes" || !feature_value(way.tags).empty())
			continue;
		const auto &middle = way.nodes[way.nodes.size() / 2];
		const bool has_nearby_lighting =
				std::any_of(mapped_lights.begin(), mapped_lights.end(), [&](Point light) {
					const auto dx = std::int64_t(light.first) - middle.x;
					const auto dz = std::int64_t(light.second) - middle.z;
					return dx * dx + dz * dz <= quiet * quiet;
				});
		if (has_nearby_lighting)
			continue;
		const auto spans = light_spans_along(way.nodes, building_footprints,
				9.0 * args.scale, std::max(1, static_cast<int>(12.0 * args.scale)));
		for (const auto &span : spans) {
			if (placed >= 2000)
				return;
			const int min_x = std::min(span.a.first, span.b.first);
			const int max_x = std::max(span.a.first, span.b.first);
			const int min_z = std::min(span.a.second, span.b.second);
			const int max_z = std::max(span.a.second, span.b.second);
			bool in_bounds = true;
			for (int x = min_x; x <= max_x && in_bounds; ++x)
				for (int z = min_z; z <= max_z; ++z)
					if (!editor.in_bounds(x, z)) {
						in_bounds = false;
						break;
					}
			if (!in_bounds)
				continue;
			draw_lights(editor, span);
			++placed;
		}
	}
}

void draw_pyramid(WorldEditor &editor, Point at, bool big, std::uint64_t seed)
{
	using namespace block_definitions;
	const int tiers = big ? 5 : 3, r0 = big ? 6 : 4, rise = big ? 4 : 3;
	const auto cells = disc(at, r0);
	const int base = floor_level(editor, cells);
	const int top = 1 + tiers * rise;
	Canvas c(editor, at, {1, 0}, {0, 1}, base);
	for (int y = 1; y <= top + 1; ++y)
		c.log(big ? DARK_OAK_LOG : SPRUCE_LOG, 0, 0, y, 0, 0);
	const std::array<Block, 6> robes{
			RED_WOOL, BLUE_WOOL, GREEN_WOOL, WHITE_WOOL, BROWN_TERRACOTTA, BLACK_WOOL};
	for (int t = 0; t < tiers; ++t) {
		const int r = std::max(2, r0 - t * r0 / tiers);
		const int floor = big && t == 0 ? 0 : t * rise;
		for (const auto &[x, z] : disc(at, r)) {
			const int dx = x - at.first, dz = z - at.second;
			if (!dx && !dz)
				continue;
			const bool rim = dx * dx + dz * dz > (r - 1) * (r - 1) + r - 1;
			if (floor == 0) {
				c.footing(dx, dz, SPRUCE_PLANKS);
				c.force(rim ? DARK_OAK_PLANKS : SPRUCE_PLANKS, dx, dz, 0);
			} else {
				c.prop(rim ? DARK_OAK_SLAB : SPRUCE_SLAB, dx, dz, floor,
						{{"type", "top"}});
			}
		}
		const int p = static_cast<int>(std::lround(r * 0.72));
		for (const auto [dx, dz] : {Point{p, p}, {-p, p}, {p, -p}, {-p, -p}}) {
			for (int y = floor + 1; y < floor + rise; ++y)
				c.put(SPRUCE_FENCE, dx, dz, y);
			c.prop(END_ROD, dx, dz, floor + rise, {{"facing", "up"}});
		}
		for (const auto [dx, dz] : {Point{r, 0}, {-r, 0}, {0, r}, {0, -r}})
			c.prop(END_ROD, dx, dz, floor + 1, {{"facing", "up"}});
		const int n = r >= 4 ? 6 : 4;
		for (int k = 0; k < n; ++k) {
			const double a = 6.283185307179586 * (k + 0.5) / n + t * 0.4;
			const double fr = std::max(1.0, r - 1.5);
			const Point pnt{static_cast<int>(std::lround(std::cos(a) * fr)),
					static_cast<int>(std::lround(std::sin(a) * fr))};
			if ((!pnt.first && !pnt.second) ||
					(std::abs(pnt.first) == p && std::abs(pnt.second) == p))
				continue;
			const auto robe = robes[mix(seed ^ static_cast<std::uint64_t>(t * 16 + k)) %
									robes.size()];
			if (!(big && t == 0) && rise >= 3) {
				c.put(robe, pnt.first, pnt.second, floor + 1);
				c.put(WHITE_TERRACOTTA, pnt.first, pnt.second, floor + 2);
			}
		}
	}
	if (big) {
		for (const auto &[x, z] : disc(at, 3)) {
			const int dx = x - at.first, dz = z - at.second;
			const int d2 = dx * dx + dz * dz;
			if (d2 >= 5 && d2 <= 12) {
				c.put(DARK_OAK_PLANKS, dx, dz, 1);
				if ((dx + 2 * dz) % 3 == 0)
					c.candles(dx, dz, 2, RED_CANDLE, 2);
			}
		}
		for (int u : {1, -1}) {
			c.put(CHAIN_Y, u, 0, rise - 1);
			c.lantern(u, 0, rise - 2, true);
		}
	}
	const int vane = top + 1, blades = big ? 4 : 2;
	for (const auto [sx, sz] : {Point{1, 0}, {-1, 0}, {0, 1}, {0, -1}}) {
		for (int k = 1; k <= blades; ++k)
			c.prop(SPRUCE_SLAB, sx * k, sz * k, vane,
					{{"type", sx + sz > 0 ? "top" : "bottom"}});
		c.put(CHAIN_Y, sx, sz, vane - 1);
	}
	c.put(GOLD_BLOCK, 0, 0, vane + 1);
	c.prop(END_ROD, 0, 0, vane + 2, {{"facing", "up"}});
}

void draw_small(WorldEditor &editor, Point at, int kind, std::uint64_t seed)
{
	using namespace block_definitions;
	const int reach = kind == 0 || kind == 3 ? 0 : (kind == 1 || kind == 2 ? 1 : 3);
	const auto cells = disc(at, reach);
	Canvas c(editor, at, {1, 0}, {0, 1}, floor_level(editor, cells));
	switch (kind) {
	case 0: // Letterbox.
		c.put(RED_CONCRETE, 0, 0, 1);
		c.put(RED_CONCRETE, 0, 0, 2);
		c.prop(DARK_OAK_SLAB, 0, 0, 3, {{"type", "bottom"}});
		break;
	case 1: // Snowman.
		for (const auto [u, v] : {Point{0, 0}, {1, 0}, {-1, 0}, {0, 1}, {0, -1}})
			c.put(SNOW_BLOCK, u, v, 1);
		c.put(SNOW_BLOCK, 0, 0, 2);
		c.put(SNOW_BLOCK, 0, 0, 3);
		c.put(COAL_BLOCK, 0, 0, 4);
		c.put(SPRUCE_FENCE, -1, 0, 2);
		c.put(SPRUCE_FENCE, 1, 0, 2);
		break;
	case 2: // Gift boxes.
		for (int u = -1; u <= 1; ++u)
			for (int v = -1; v <= 1; ++v)
				for (int y = 1; y <= 3; ++y)
					c.put(u == 0 || v == 0 ? YELLOW_WOOL : RED_WOOL, u, v, y);
		break;
	case 3: // Star.
		for (int y = 1; y <= 3; ++y)
			c.put(SPRUCE_FENCE, 0, 0, y);
		c.put(GOLD_BLOCK, 0, 0, 4);
		c.put(SHROOMLIGHT, 0, 0, 5);
		c.put(GOLD_BLOCK, 0, 0, 6);
		c.put(GOLD_BLOCK, -1, 0, 5);
		c.put(GOLD_BLOCK, 1, 0, 5);
		c.prop(END_ROD, 0, 0, 7, {{"facing", "up"}});
		break;
	case 4: // Advent wreath.
		for (int u = -2; u <= 2; ++u)
			for (int v = -2; v <= 2; ++v) {
				const int d = u * u + v * v;
				if (d <= 5)
					c.put(SPRUCE_PLANKS, u, v, 1);
				if (d >= 4 && d <= 5) {
					if (u == 0 || v == 0) {
						c.put(GREEN_WOOL, u, v, 2);
						c.candles(u, v, 3, RED_CANDLE, 1);
					} else {
						c.put(SPRUCE_LEAVES, u, v, 2);
					}
				}
			}
		break;
	case 5: // Bauble.
		for (int y = 1; y <= 3; ++y)
			for (int u = -1; u <= 1; ++u)
				for (int v = -1; v <= 1; ++v)
					if ((std::abs(u) != 1 || std::abs(v) != 1) || y == 2)
						c.put(RED_WOOL, u, v, y);
		c.put(GOLD_BLOCK, 0, 0, 4);
		c.put(CHAIN_Y, 0, 0, 5);
		break;
	case 6: { // Freestanding lit cone.
		constexpr int h = 10;
		for (int y = 1; y <= h; ++y) {
			const double r = 3.2 * (1.0 - double(y - 1) / h) + 0.4;
			const int ri = static_cast<int>(std::ceil(r));
			for (int v = -ri; v <= ri; ++v)
				for (int u = -ri; u <= ri; ++u) {
					const double d = std::sqrt(double(u * u + v * v));
					if (d > r || d <= r - 1.0)
						continue;
					constexpr double tau = 6.28318530717958647692;
					const double turn = std::atan2(double(v), double(u)) / tau + 0.5;
					const double phase = turn + double(y) / 5.0;
					const bool lit = phase - std::floor(phase) < 0.2;
					c.put(lit ? GLOWSTONE : WHITE_STAINED_GLASS, u, v, y);
				}
			if (y % 3 == 1 && r > 1.5)
				c.put(SHROOMLIGHT, 0, 0, y);
		}
		c.put(GOLD_BLOCK, 0, 0, h + 1);
		c.prop(END_ROD, 0, 0, h + 2, {{"facing", "up"}});
		break;
	}
	default: { // Sale enclosure with tiny schematic trees.
		for (int u = -3; u <= 3; ++u)
			for (int v = -2; v <= 2; ++v) {
				if (std::abs(u) == 3 || std::abs(v) == 2) {
					c.fence(SPRUCE_FENCE, u, v, 1);
				} else if ((u + v) % 2 == 0) {
					const int tall =
							2 + mix(seed ^ static_cast<std::uint64_t>(u * 7 + v)) % 2;
					for (int y = 1; y <= tall; ++y)
						c.put(SPRUCE_LEAVES, u, v, y);
				}
			}
		c.lantern(-3, -2, 2, false);
		c.lantern(3, -2, 2, false);
		break;
	}
	}
}

void draw_arch(WorldEditor &editor, Point at, Point right, Point back, int half)
{
	using namespace block_definitions;
	std::vector<Point> cells;
	for (int u = -half; u <= half; ++u)
		cells.push_back(local(at, right, back, u, 0));
	Canvas c(editor, at, right, back, floor_level(editor, cells));
	for (int u = -half; u <= half; ++u)
		c.put(DARK_OAK_PLANKS, u, 0, 1);
	const auto rise = [half](int u) {
		return static_cast<int>(
				std::lround(std::sqrt(double(std::max(0, half * half - u * u)))));
	};
	std::vector<std::pair<int, int>> tops;
	for (int u = -half; u <= half; ++u) {
		const int outer = std::abs(u) == half ? -1 : rise(std::abs(u) + 1);
		for (int y = 2 + std::min(outer + 1, rise(u)); y <= 2 + rise(u); ++y)
			c.put(DARK_OAK_PLANKS, u, 0, y);
		tops.emplace_back(u, 2 + rise(u));
	}
	for (const int u : {-half, half})
		c.put(DARK_OAK_PLANKS, u, 0, 2);
	for (const auto [u, y] : tops)
		if ((u + half) % 2 == 0)
			c.candles(u, 0, y + 1, CANDLE, 1);
	for (const auto [u, y] : {Point{-1, 2}, {0, 2}, {1, 2}, {-1, 3}, {0, 3}, {1, 3},
				 Point{0, 4}, {0, 5}, {-3, 2}, {-3, 3}, {3, 2}, {3, 3}})
		if (std::abs(u) < half - 1 && y < 2 + rise(u) - 1)
			c.put(BLACK_WOOL, u, 0, y);
	if (half >= 4)
		for (const auto [u, y] :
				{Point{-half + 2, 2}, {half - 2, 2}, Point{-half + 2, 3}, {half - 2, 3}})
			c.put(SPRUCE_LEAVES, u, 0, y);
}

void draw_crib(WorldEditor &editor, Point at, Point right, Point back)
{
	using namespace block_definitions;
	constexpr int width = 7, depth = 4;
	const Point origin = local(at, right, back, -(width / 2), 0);
	std::vector<Point> cells;
	for (int u = 0; u < width; ++u)
		for (int v = -1; v < depth; ++v)
			cells.push_back(local(origin, right, back, u, v));
	Canvas c(editor, origin, right, back, floor_level(editor, cells));
	for (int u = 0; u < width; ++u)
		for (int v = 0; v < depth; ++v) {
			c.footing(u, v, SPRUCE_PLANKS);
			c.force(HAY_BALE, u, v, 0);
		}
	const int last = width - 1, rear = depth - 1;
	for (const auto [u, v] : {Point{0, 0}, {last, 0}, {0, rear}, {last, rear}})
		for (int y = 1; y <= 3; ++y)
			c.log(SPRUCE_LOG, u, v, y, 0, 0);
	for (int u = 1; u < last; ++u)
		for (int y = 1; y <= 3; ++y)
			c.put(SPRUCE_PLANKS, u, rear, y);
	for (int v = 1; v < rear; ++v) {
		c.put(SPRUCE_FENCE, 0, v, 1);
		c.put(SPRUCE_FENCE, last, v, 1);
	}
	for (int u = 0; u < width; ++u) {
		c.stairs(SPRUCE_STAIRS, u, -1, 4, 0, 1);
		c.stairs(SPRUCE_STAIRS, u, 0, 5, 0, 1);
		c.prop(SPRUCE_SLAB, u, 1, 6, {{"type", "bottom"}});
		c.stairs(SPRUCE_STAIRS, u, 2, 5, 0, -1);
		c.stairs(SPRUCE_STAIRS, u, rear, 4, 0, -1);
	}
	for (const int u : {0, last})
		for (const auto [v, y] : {Point{0, 4}, {1, 4}, {2, 4}, {1, 5}})
			c.put(SPRUCE_PLANKS, u, v, y);
	const int mid = width / 2;
	c.put(HAY_BALE, mid, 1, 1);
	c.put(WHITE_CARPET, mid, 1, 2);
	c.put(BLUE_WOOL, mid - 1, 1, 1);
	c.put(WHITE_TERRACOTTA, mid - 1, 1, 2);
	c.put(BROWN_TERRACOTTA, mid + 1, 1, 1);
	c.put(WHITE_TERRACOTTA, mid + 1, 1, 2);
	c.put(SPRUCE_FENCE, mid + 1, 0, 1);
	for (int v = 1; v <= 2; ++v) {
		c.put(BROWN_TERRACOTTA, 1, v, 1);
		c.put(GRAY_WOOL, last - 1, v, 1);
	}
	c.put(BROWN_TERRACOTTA, 1, 1, 2);
	c.put(GRAY_WOOL, last - 1, 1, 2);
	c.lantern(mid, 1, 5, true);
	c.put(GLOWSTONE, mid, 1, 8);
	c.prop(END_ROD, mid - 1, 1, 8, {{"facing", c.facing(-1, 0)}});
	c.prop(END_ROD, mid + 1, 1, 8, {{"facing", c.facing(1, 0)}});
	c.prop(END_ROD, mid, 1, 9, {{"facing", "up"}});
	c.put(CHAIN_Y, mid, 1, 7);
}

void draw_rink(WorldEditor &editor, const std::vector<Point> &cells)
{
	using namespace block_definitions;
	if (cells.empty())
		return;
	const std::unordered_set<std::uint64_t> occupied([&] {
		std::unordered_set<std::uint64_t> out;
		for (const auto &[x, z] : cells)
			out.insert((std::uint64_t(std::uint32_t(x)) << 32) | std::uint32_t(z));
		return out;
	}());
	const auto contains = [&](int x, int z) {
		return occupied.contains(
				(std::uint64_t(std::uint32_t(x)) << 32) | std::uint32_t(z));
	};
	const int base = floor_level(editor, cells);
	for (const auto &[x, z] : cells) {
		const bool open_x = !contains(x - 1, z) || !contains(x + 1, z);
		const bool open_z = !contains(x, z - 1) || !contains(x, z + 1);
		for (int y = editor.get_ground_level(x, z) + 1; y < base; ++y)
			editor.set_block_absolute(SPRUCE_PLANKS, x, y, z);
		if (open_x || open_z) {
			editor.set_block_absolute(
					SPRUCE_PLANKS, x, base, z, std::nullopt, std::vector<Block>{});
			if (open_x && open_z) {
				editor.set_block_absolute(SPRUCE_LOG, x, base + 1, z);
				editor.set_block_absolute(SPRUCE_FENCE, x, base + 2, z);
				editor.set_block_with_properties_absolute(
						structure_kit::with_props(LANTERN, {{"hanging", "false"}}), x,
						base + 3, z);
			} else {
				connected_blocks::place_connected(editor, SPRUCE_FENCE, x, base + 1, z);
			}
		} else {
			editor.set_block_absolute(
					PACKED_ICE, x, base, z, std::nullopt, std::vector<Block>{});
		}
	}
}

bool undergrowth(const WorldEditor &editor, int x, int y, int z)
{
	const auto block = editor.get_block_absolute(x, y, z);
	return block && ground_decoration::is_undergrowth(*block);
}

void draw_tree(WorldEditor &editor, int x, int z, int height, std::uint64_t seed)
{
	const int radius = tree_radius(height);
	int base = std::numeric_limits<int>::min();
	for (int dz = -1; dz <= 1; ++dz)
		for (int dx = -1; dx <= 1; ++dx)
			base = std::max(base, editor.get_ground_level(x + dx, z + dz));
	// Do not split a mapped piece across clipped/tiled generation boundaries.
	for (int dz = -radius - 1; dz <= radius + 1; ++dz)
		for (int dx = -radius - 1; dx <= radius + 1; ++dx)
			if (!editor.in_bounds(x + dx, z + dz))
				return;

	const auto put = [&](const Block &block, int dx, int y, int dz) {
		if (undergrowth(editor, x + dx, base + y, z + dz))
			editor.clear_block_absolute(x + dx, base + y, z + dz);
		editor.set_block_absolute(block, x + dx, base + y, z + dz);
	};
	for (int y = 1; y <= height; ++y)
		put(block_definitions::SPRUCE_LOG, 0, y, 0);

	const int low = 2;
	const double span = static_cast<double>(std::max(1, height - low));
	for (int y = low; y < height; ++y) {
		const double t = (y - low) / span;
		const double droop =
				std::array{1.0, 0.86, 0.74}[static_cast<std::size_t>((y - low) % 3)];
		const double reach = (radius + 0.5) * (1.0 - t) * droop + 0.75;
		const int extent = static_cast<int>(std::ceil(reach));
		for (int dz = -extent; dz <= extent; ++dz) {
			for (int dx = -extent; dx <= extent; ++dx) {
				const double distance = std::sqrt(static_cast<double>(dx * dx + dz * dz));
				if (distance > reach || (dx == 0 && dz == 0))
					continue;
				const std::uint64_t h =
						mix(seed ^ mix((std::uint64_t(std::uint32_t(dx)) << 32) ^
										   std::uint32_t(dz) ^ (std::uint64_t(y) << 48)));
				if (distance > reach - 1.2) {
					constexpr double tau = 6.28318530717958647692;
					const double turn = std::atan2(double(dz), double(dx)) / tau + 0.5;
					const double along =
							turn + double(y) / 6.0 - std::floor(turn + double(y) / 6.0);
					if (along < 0.1)
						put(block_definitions::GLOWSTONE, dx, y, dz);
					else if (h % 100 < 4)
						put(block_definitions::RED_WOOL, dx, y, dz);
					else if (h % 100 < 6)
						put(block_definitions::GOLD_BLOCK, dx, y, dz);
					else if (h % 100 < 9)
						put(block_definitions::SHROOMLIGHT, dx, y, dz);
					else
						put(block_definitions::SPRUCE_LEAVES, dx, y, dz);
				} else {
					put(block_definitions::SPRUCE_LEAVES, dx, y, dz);
				}
			}
		}
	}
	put(block_definitions::SPRUCE_LEAVES, 0, height, 0);
	put(block_definitions::GOLD_BLOCK, 0, height + 1, 0);
	put(block_definitions::GLOWSTONE, 0, height + 2, 0);
	put(block_definitions::GOLD_BLOCK, 0, height + 3, 0);
	for (const auto [dx, dz] : {std::pair{1, 0}, {-1, 0}, {0, 1}, {0, -1}})
		put(block_definitions::GOLD_BLOCK, dx, height + 2, dz);
	put(block_definitions::GOLD_BLOCK, 0, height + 4, 0);
}
} // namespace

void place_mapped_features(WorldEditor &editor,
		const std::vector<ProcessedElement> &elements, const Args &args,
		const BuildingFootprintBitmap &building_footprints,
		const CoordinateBitmap &carriageway, const CoordinateBitmap &rail)
{
	if (!christmas_filter::active(args) || args.scale < 0.5)
		return;
	for (const auto &element : elements) {
		const auto mapped_feature = feature_value(element.tags());
		if (element.is_way() &&
				(mapped_feature == "lighting" || mapped_feature == "lights" ||
						mapped_feature == "wire" ||
						mapped_feature == "decorated_house")) {
			const auto &way = element.as_way();
			if (closed_way(way.nodes) && !way.tags.contains("highway"))
				continue;
			const auto spans = light_spans_along(
					way.nodes, building_footprints, std::max(8.0 * args.scale, 4.0), 16);
			for (const auto &span : spans) {
				const int min_x = std::min(span.a.first, span.b.first);
				const int max_x = std::max(span.a.first, span.b.first);
				const int min_z = std::min(span.a.second, span.b.second);
				const int max_z = std::max(span.a.second, span.b.second);
				bool in_bounds = true;
				for (int x = min_x; x <= max_x && in_bounds; ++x)
					for (int z = min_z; z <= max_z; ++z)
						if (!editor.in_bounds(x, z)) {
							in_bounds = false;
							break;
						}
				if (in_bounds)
					draw_lights(editor, span);
			}
			continue;
		}
		if (element.is_way() &&
				(mapped_feature == "market" || mapped_feature == "christmas_market")) {
			const auto &way = element.as_way();
			if (closed_way(way.nodes) &&
					editor.in_bounds(way.nodes.front().x, way.nodes.front().z)) {
				const auto middle = area_layout::interior_point(way.nodes);
				if (middle) {
					const Point at{static_cast<int>(std::llround(middle->first)),
							static_cast<int>(std::llround(middle->second))};
					if (editor.in_bounds(at.first, at.second) &&
							!building_footprints.contains(at.first, at.second)) {
						const auto frame = area_layout::Frame::of(way.nodes);
						const auto axis = frame ? frame->along_axis()
												: (element.id() & 1 ? std::pair{0, 1}
																	: std::pair{1, 0});
						place_market_cluster(editor, building_footprints, carriageway,
								rail, at, axis, &way.nodes);
					}
				}
			}
			continue;
		}
		if (element.is_relation() &&
				(mapped_feature == "market" || mapped_feature == "christmas_market")) {
			std::vector<std::vector<ProcessedNode>> outer_rings, inner_rings;
			for (const auto &member : element.as_relation().members) {
				if (!member.way)
					continue;
				if (member.role == ProcessedMemberRole::Outer)
					outer_rings.push_back(member.way->nodes);
				else if (member.role == ProcessedMemberRole::Inner)
					inner_rings.push_back(member.way->nodes);
			}
			merge_way_segments(outer_rings);
			merge_way_segments(inner_rings);
			std::erase_if(
					outer_rings, [](const auto &ring) { return !closed_way(ring); });
			std::erase_if(
					inner_rings, [](const auto &ring) { return !closed_way(ring); });
			const auto at = feature_spot(element);
			if (at && editor.in_bounds(at->first, at->second) &&
					!building_footprints.contains(at->first, at->second) &&
					!outer_rings.empty()) {
				std::vector<const std::vector<ProcessedNode> *> rings;
				rings.reserve(outer_rings.size() + inner_rings.size());
				for (const auto &ring : outer_rings)
					rings.push_back(&ring);
				for (const auto &ring : inner_rings)
					rings.push_back(&ring);
				const auto frame = area_layout::Frame::of(outer_rings.front());
				const Point axis = frame ? frame->along_axis()
										 : (element.id() & 1 ? Point{0, 1} : Point{1, 0});
				place_market_cluster(
						editor, building_footprints, carriageway, rail, *at, axis, rings);
			}
			continue;
		}
		if (!element.is_node())
			continue;
		const auto &node = element.as_node();
		const auto &feature = mapped_feature;
		if (feature.empty() || !editor.in_bounds(node.x, node.z) ||
				building_footprints.contains(node.x, node.z))
			continue;
		const auto seed = seeded(mix(node.id ^ 0x584d4153ULL));
		const Point at{node.x, node.z};
		if (feature == "market" || feature == "christmas_market") {
			const std::array<Point, 2> axes{{{1, 0}, {0, 1}}};
			const auto &right = axes[seed % axes.size()];
			place_market_cluster(
					editor, building_footprints, carriageway, rail, at, right, nullptr);
			continue;
		}
		if (feature == "tree" || feature == "christmas_tree") {
			const int height = tree_height(node.tags, args.scale);
			const int radius = tree_radius(height) + 1;
			const auto cells = disc(at, radius);
			if (std::none_of(cells.begin(), cells.end(), [&](const auto &p) {
					return building_footprints.contains(p.first, p.second) ||
						   carriageway.contains(p.first, p.second) ||
						   rail.contains(p.first, p.second);
				}))
				draw_tree(editor, node.x, node.z, height, seed);
			continue;
		}
		if (feature == "pyramid" || feature == "pyramide") {
			const bool big = tree_height(node.tags, args.scale) >= 8;
			const int radius = big ? 7 : 5;
			const auto cells = disc(at, radius);
			if (clear_site(editor, building_footprints, carriageway, rail, cells,
						big ? 28 : 16))
				draw_pyramid(editor, at, big, seed);
			continue;
		}
		if (feature == "schwibbogen" || feature == "candle_arch") {
			std::vector<Point> cells;
			for (int u = -6; u <= 6; ++u)
				for (int v = -1; v <= 1; ++v)
					cells.push_back(local(at, {1, 0}, {0, 1}, u, v));
			if (clear_site(editor, building_footprints, carriageway, rail, cells, 12))
				draw_arch(editor, at, {1, 0}, {0, 1}, 6);
			continue;
		}
		if (feature == "crib" || feature == "nativity" || feature == "nativity_scene") {
			std::vector<Point> cells;
			for (int u = -3; u <= 3; ++u)
				for (int v = -2; v <= 3; ++v)
					cells.push_back(local(at, {1, 0}, {0, 1}, u, v));
			if (clear_site(editor, building_footprints, carriageway, rail, cells, 10))
				draw_crib(editor, at, {1, 0}, {0, 1});
			continue;
		}
		if (feature == "ice_rink" || feature == "ice") {
			if (node.tags.get("leisure") == "ice_rink")
				continue;
			const int length = std::max(8, static_cast<int>(18.0 * args.scale));
			const int width = std::max(6, static_cast<int>(11.0 * args.scale));
			for (const auto [l, w] : {Point{length, width}, {width, length},
						 Point{length * 2 / 3, width * 2 / 3},
						 Point{width * 2 / 3, length * 2 / 3}}) {
				std::vector<Point> cells;
				for (int x = at.first - l / 2; x <= at.first + l / 2; ++x)
					for (int z = at.second - w / 2; z <= at.second + w / 2; ++z)
						cells.emplace_back(x, z);
				if (cells.size() >= 24 && clear_site(editor, building_footprints,
												  carriageway, rail, cells, 4)) {
					draw_rink(editor, cells);
					break;
				}
			}
			continue;
		}
		int small = -1;
		if (feature == "santas-letterbox" || feature == "santas_letterbox")
			small = 0;
		else if (feature == "snowman")
			small = 1;
		else if (feature == "giant_gift_box")
			small = 2;
		else if (feature == "star" || feature == "shooting_star")
			small = 3;
		else if (feature == "advent_wreath")
			small = 4;
		else if (feature == "christmas_ball" || feature == "2d_christmas_ball" ||
				 feature == "bauble")
			small = 5;
		else if (feature == "cone" || feature == "lighting" || feature == "lights" ||
				 feature == "wire" || feature == "decorated_house")
			small = 6;
		else if (feature == "tree_shop" ||
				 (feature == "shop" &&
						 node.tags.get("xmas:feature:shop").find("christmas_tree") !=
								 std::string::npos))
			small = 7;
		if (small >= 0) {
			const int radius = small == 0 || small == 3
									   ? 0
									   : (small == 1 || small == 2 || small == 5 ? 1 : 3);
			const auto cells = disc(at, radius);
			if (clear_site(editor, building_footprints, carriageway, rail, cells,
						small == 6 ? 14 : 8))
				draw_small(editor, at, small, seed);
		}
	}
	place_town_hall_trees(editor, elements, args, building_footprints, carriageway, rail);
	place_pedestrian_street_lights(editor, elements, args, building_footprints);
}

} // namespace arnis::element_processing::christmas
