#include "parking_lots.h"

#include "../block_definitions.h"
#include "../bresenham.h"
#include "../element_processing/surfaces.h"
#include "../floodfill_cache.h"
#include "../clipping.h"
#include "../structures/structures.h"
#include "relation_area.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <iomanip>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>

namespace arnis::element_processing::parking_lots
{
namespace
{
constexpr int STALL_WIDTH = 4;
constexpr int STALL_LENGTH = 8;
constexpr int AISLE_WIDTH = 5;
constexpr int ROW_PERIOD = STALL_LENGTH + AISLE_WIDTH;
constexpr int AISLE_CELL = 64;
constexpr double SNAP_COS = 0.9659258262890683; // cos(15 degrees)
constexpr double AISLE_COS = 0.984807753012208; // cos(10 degrees)
constexpr const char *AISLE_TAG = "arnis:parking_aisle";
constexpr const char *GRID_TAG = "arnis:stall_grid";

int floor_div(int value, int divisor)
{
	int q = value / divisor;
	if (value % divisor < 0)
		--q;
	return q;
}

struct Grid
{
	double ox = 0.0;
	double oz = 0.0;
	// Rows run along u; v is the direction a parked car points toward.
	double ux = 1.0;
	double uz = 0.0;
	double vx = 0.0;
	double vz = 1.0;

	std::pair<double, double> local(int x, int z) const
	{
		const double dx = double(x) + .5 - ox;
		const double dz = double(z) + .5 - oz;
		return {dx * ux + dz * uz, dx * vx + dz * vz};
	}
	std::pair<int, int> cell(double a, double b) const
	{
		return {static_cast<int>(std::lround(ox + a * ux + b * vx - .5)),
				static_cast<int>(std::lround(oz + a * uz + b * vz - .5))};
	}
	static std::optional<Grid> for_way(const ProcessedWay &way)
	{
		using Point = std::pair<double, double>;
		std::vector<Point> points;
		points.reserve(way.nodes.size());
		for (const auto &n : way.nodes)
			points.emplace_back(double(n.x) + .5, double(n.z) + .5);
		std::sort(points.begin(), points.end());
		points.erase(std::unique(points.begin(), points.end()), points.end());
		const auto cross = [](Point o, Point a, Point b) {
			return (a.first - o.first) * (b.second - o.second) -
				   (a.second - o.second) * (b.first - o.first);
		};
		std::vector<Point> lower, upper;
		for (const auto &p : points) {
			while (lower.size() >= 2 &&
					cross(lower[lower.size() - 2], lower.back(), p) <= 0)
				lower.pop_back();
			lower.push_back(p);
		}
		for (auto it = points.rbegin(); it != points.rend(); ++it) {
			while (upper.size() >= 2 &&
					cross(upper[upper.size() - 2], upper.back(), *it) <= 0)
				upper.pop_back();
			upper.push_back(*it);
		}
		if (!lower.empty())
			lower.pop_back();
		if (!upper.empty())
			upper.pop_back();
		std::vector<Point> hull = std::move(lower);
		hull.insert(hull.end(), upper.begin(), upper.end());
		if (hull.size() < 3)
			return std::nullopt;

		std::vector<std::pair<int, int>> mapped;
		mapped.reserve(way.nodes.size());
		for (const auto &node : way.nodes)
			if (!clipping::is_invented_node_id(node.id))
				mapped.emplace_back(node.x, node.z);
		std::sort(mapped.begin(), mapped.end());
		mapped.erase(std::unique(mapped.begin(), mapped.end()), mapped.end());
		const auto is_mapped = [&](const Point &p) {
			return std::binary_search(mapped.begin(), mapped.end(),
					std::pair{static_cast<int>(std::floor(p.first)),
							static_cast<int>(std::floor(p.second))});
		};
		const auto span = [&](const Point &direction) {
			std::pair<double, double> bounds{std::numeric_limits<double>::infinity(),
					-std::numeric_limits<double>::infinity()};
			for (const auto &p : hull) {
				const double projection =
						p.first * direction.first + p.second * direction.second;
				bounds.first = std::min(bounds.first, projection);
				bounds.second = std::max(bounds.second, projection);
			}
			return bounds;
		};
		std::optional<Point> long_axis;
		for (const bool along_cut : {false, true}) {
			double best_area = std::numeric_limits<double>::infinity();
			for (std::size_t i = 0; i < hull.size(); ++i) {
				const auto &a = hull[i], &b = hull[(i + 1) % hull.size()];
				const double dx = b.first - a.first, dz = b.second - a.second;
				const double len = std::hypot(dx, dz);
				if (len < 1e-6 || (!along_cut && !is_mapped(a) && !is_mapped(b)))
					continue;
				const Point edge{dx / len, dz / len}, normal{-edge.second, edge.first};
				const auto edge_span = span(edge), normal_span = span(normal);
				const double area = (edge_span.second - edge_span.first) *
									(normal_span.second - normal_span.first);
				if (area < best_area - 1e-6) {
					best_area = area;
					long_axis = edge_span.second - edge_span.first >=
												normal_span.second - normal_span.first
										? edge
										: normal;
				}
			}
			if (long_axis)
				break;
		}
		if (!long_axis)
			return std::nullopt;
		const auto u = axis(long_axis->first, long_axis->second);
		if (!u)
			return world();
		Grid grid = along(*u, {});
		const auto min_u = span(*u).first;
		const Point v{-u->second, u->first};
		const auto min_v = span(v).first;
		return along(*u, {u->first * min_u + v.first * min_v,
								 u->second * min_u + v.second * min_v});
	}
	static Grid world() { return {}; }
	static std::optional<std::pair<double, double>> axis(double ux, double uz)
	{
		const double length = std::hypot(ux, uz);
		if (length <= 1e-12)
			return std::nullopt;
		ux /= length;
		uz /= length;
		const std::pair<double, double> a =
				std::abs(ux) >= std::abs(uz) ? std::pair{std::copysign(1.0, ux), 0.0}
											 : std::pair{0.0, std::copysign(1.0, uz)};
		return ux * a.first + uz * a.second >= SNAP_COS ? std::optional(a) : std::nullopt;
	}
	static Grid along(std::pair<double, double> u, std::pair<double, double> origin)
	{
		const double length = std::hypot(u.first, u.second);
		Grid grid;
		if (length <= 1e-12)
			return grid;
		grid.ox = origin.first;
		grid.oz = origin.second;
		grid.ux = u.first / length;
		grid.uz = u.second / length;
		grid.vx = -grid.uz;
		grid.vz = grid.ux;
		return grid;
	}
	static Grid from_aisle(double ux, double uz, double x, double z)
	{
		const auto snapped = axis(ux, uz);
		if (!snapped)
			return world();
		auto grid = along(*snapped, {x, z});
		const double back = STALL_LENGTH + AISLE_WIDTH / 2.0;
		grid.ox -= grid.vx * back;
		grid.oz -= grid.vz * back;
		return grid;
	}
	Grid on_world_grid() const
	{
		Grid out = *this;
		const double a = ox * ux + oz * uz;
		const double shift = a - std::floor(a / STALL_WIDTH) * STALL_WIDTH;
		out.ox -= shift * ux;
		out.oz -= shift * uz;
		return out;
	}
	bool is_world() const
	{
		return ux == 1.0 && uz == 0.0 && vx == 0.0 && vz == 1.0 && ox == 0.0 && oz == 0.0;
	}
	static std::optional<std::pair<Grid, bool>> layout(const ProcessedWay &way)
	{
		if (const auto raw = way.tags.get(GRID_TAG); !raw.empty()) {
			std::istringstream in(raw);
			double ux, uz, ox, oz, aisle;
			if (in >> ux >> uz >> ox >> oz >> aisle)
				return std::pair{along({ux, uz}, {ox, oz}), aisle != 0.0};
		}
		if (const auto raw = way.tags.get(AISLE_TAG); !raw.empty()) {
			std::istringstream in(raw);
			double ux, uz, x, z;
			if (in >> ux >> uz >> x >> z) {
				auto grid = from_aisle(ux, uz, x, z);
				const bool on_aisles = !grid.is_world();
				return std::pair{grid.on_world_grid(), on_aisles};
			}
		}
		if (const auto grid = for_way(way))
			return std::pair{grid->on_world_grid(), false};
		return std::nullopt;
	}
};

struct AisleSegment
{
	ProcessedNode a, b;
};
struct CellHash
{
	std::size_t operator()(const std::pair<int, int> &p) const noexcept
	{
		const auto v = (std::uint64_t(static_cast<std::uint32_t>(p.first)) << 32) |
					   static_cast<std::uint32_t>(p.second);
		return std::hash<std::uint64_t>{}(v);
	}
};

bool is_closed(const std::vector<ProcessedNode> &nodes)
{
	return nodes.size() >= 4 && nodes.front().x == nodes.back().x &&
		   nodes.front().z == nodes.back().z;
}

bool ring_contains(const std::vector<const ProcessedNode *> &ring, double x, double z)
{
	if (ring.size() < 4)
		return false;
	bool inside = false;
	std::size_t j = ring.size() - 1;
	for (std::size_t i = 0; i < ring.size(); ++i) {
		const double xi = ring[i]->x, zi = ring[i]->z;
		const double xj = ring[j]->x, zj = ring[j]->z;
		if ((zi > z) != (zj > z) && x < (xj - xi) * (z - zi) / (zj - zi) + xi)
			inside = !inside;
		j = i;
	}
	return inside;
}

class AisleIndex
{
	std::vector<AisleSegment> segments_;
	std::unordered_map<std::pair<int, int>, std::vector<std::size_t>, CellHash> cells_;

public:
	explicit AisleIndex(const std::vector<ProcessedElement> &elements)
	{
		for (const auto &element : elements) {
			if (!element.is_way())
				continue;
			const auto &way = element.as_way();
			if (way.tags.get("service") != "parking_aisle" ||
					!way.tags.contains("highway"))
				continue;
			for (std::size_t i = 1; i < way.nodes.size(); ++i) {
				const auto index = segments_.size();
				segments_.push_back({way.nodes[i - 1], way.nodes[i]});
				const auto &a = segments_.back().a;
				const auto &b = segments_.back().b;
				for (int cx = floor_div(std::min(a.x, b.x), AISLE_CELL);
						cx <= floor_div(std::max(a.x, b.x), AISLE_CELL); ++cx)
					for (int cz = floor_div(std::min(a.z, b.z), AISLE_CELL);
							cz <= floor_div(std::max(a.z, b.z), AISLE_CELL); ++cz)
						cells_[{cx, cz}].push_back(index);
			}
		}
	}

	std::optional<std::string> aisle_in(
			const std::vector<std::vector<const ProcessedNode *>> &rings) const
	{
		int x0 = std::numeric_limits<int>::max(), z0 = x0;
		int x1 = std::numeric_limits<int>::min(), z1 = x1;
		for (const auto &ring : rings)
			for (const auto *node : ring) {
				x0 = std::min(x0, node->x);
				z0 = std::min(z0, node->z);
				x1 = std::max(x1, node->x);
				z1 = std::max(z1, node->z);
			}
		if (x0 > x1 || z0 > z1)
			return std::nullopt;
		std::vector<std::size_t> candidates;
		for (int cx = floor_div(x0, AISLE_CELL); cx <= floor_div(x1, AISLE_CELL); ++cx)
			for (int cz = floor_div(z0, AISLE_CELL); cz <= floor_div(z1, AISLE_CELL);
					++cz)
				if (const auto it = cells_.find({cx, cz}); it != cells_.end())
					candidates.insert(
							candidates.end(), it->second.begin(), it->second.end());
		std::sort(candidates.begin(), candidates.end());
		candidates.erase(
				std::unique(candidates.begin(), candidates.end()), candidates.end());
		struct Stretch
		{
			double len;
			std::pair<double, double> u, mid;
			bool mapped;
		};
		std::vector<Stretch> stretches;
		for (const auto i : candidates) {
			const auto &s = segments_[i];
			const double dx = double(s.b.x) - s.a.x, dz = double(s.b.z) - s.a.z;
			const double len = std::hypot(dx, dz);
			if (len < 1.0 ||
					(!((s.a.x >= x0 && s.a.x <= x1 && s.a.z >= z0 && s.a.z <= z1) ||
							(s.b.x >= x0 && s.b.x <= x1 && s.b.z >= z0 && s.b.z <= z1))))
				continue;
			const std::pair<double, double> mid{
					(double(s.a.x) + s.b.x) / 2.0, (double(s.a.z) + s.b.z) / 2.0};
			if (!std::any_of(rings.begin(), rings.end(), [&](const auto &ring) {
					return ring_contains(ring, mid.first, mid.second);
				}))
				continue;
			stretches.push_back({len, {dx / len, dz / len}, mid,
					!clipping::is_invented_node_id(s.a.id) &&
							!clipping::is_invented_node_id(s.b.id)});
		}
		if (stretches.empty())
			return std::nullopt;
		const auto support = [&](const std::pair<double, double> &u) {
			double total = 0.0;
			for (const auto &s : stretches)
				if (std::abs(s.u.first * u.first + s.u.second * u.second) >= AISLE_COS)
					total += s.len;
			return total;
		};
		const Stretch *best = nullptr;
		double best_support = -1.0;
		for (const auto &s : stretches) {
			const double score = support(s.u);
			if (!best || score > best_support ||
					(score == best_support && s.mapped > best->mapped) ||
					(score == best_support && s.mapped == best->mapped &&
							s.len >= best->len)) {
				best = &s;
				best_support = score;
			}
		}
		std::ostringstream out;
		out << std::fixed << std::setprecision(5) << best->u.first << ' '
			<< best->u.second << ' ' << std::setprecision(1) << best->mid.first + .5
			<< ' ' << best->mid.second + .5;
		return out.str();
	}
};

bool is_closed(const ProcessedWay &way)
{
	return way.nodes.size() >= 4 && way.nodes.front().x == way.nodes.back().x &&
		   way.nodes.front().z == way.nodes.back().z;
}
} // namespace

bool is_surface_lot(const tags_t &tags)
{
	return parking_lot_surface(tags);
}

std::size_t orient_parking_lots(std::vector<ProcessedElement> &elements)
{
	const AisleIndex aisles(elements);
	struct Lot
	{
		std::size_t element;
		std::vector<std::vector<const ProcessedNode *>> rings;
	};
	std::vector<Lot> lots;
	for (std::size_t i = 0; i < elements.size(); ++i) {
		auto &element = elements[i];
		Lot lot{i, {}};
		if (element.is_way()) {
			const auto &way = element.as_way();
			if (is_surface_lot(way.tags) && is_closed(way.nodes)) {
				auto &ring = lot.rings.emplace_back();
				for (const auto &node : way.nodes)
					ring.push_back(&node);
			}
		} else if (element.is_relation()) {
			const auto &relation = element.as_relation();
			if (!is_surface_lot(relation.tags))
				continue;
			for (const auto &member : relation.members) {
				if (member.role != ProcessedMemberRole::Outer || !member.way ||
						!is_closed(member.way->nodes))
					continue;
				auto &ring = lot.rings.emplace_back();
				for (const auto &node : member.way->nodes)
					ring.push_back(&node);
			}
		}
		if (!lot.rings.empty())
			lots.push_back(std::move(lot));
	}
	std::vector<std::pair<std::size_t, std::string>> turns;
	for (const auto &lot : lots)
		if (auto aisle = aisles.aisle_in(lot.rings))
			turns.emplace_back(lot.element, std::move(*aisle));
	for (const auto &[index, value] : turns) {
		auto &element = elements[index];
		if (element.is_way())
			element.as_way().tags[AISLE_TAG] = value;
		else if (element.is_relation())
			element.as_relation().tags[AISLE_TAG] = value;
	}
	return turns.size();
}

std::size_t lay_out_whole_lots(std::vector<ProcessedElement> &elements)
{
	const AisleIndex aisles(elements);
	std::size_t laid_out = 0;
	for (auto &element : elements) {
		std::vector<std::vector<const ProcessedNode *>> rings;
		tags_t *tags = nullptr;
		if (element.is_way()) {
			auto &way = element.as_way();
			tags = &way.tags;
			if (is_surface_lot(way.tags) && is_closed(way.nodes)) {
				auto &ring = rings.emplace_back();
				for (const auto &node : way.nodes)
					ring.push_back(&node);
			}
		} else if (element.is_relation()) {
			auto &relation = element.as_relation();
			tags = &relation.tags;
			if (!is_surface_lot(relation.tags))
				continue;
			for (const auto &member : relation.members) {
				if (member.role != ProcessedMemberRole::Outer || !member.way ||
						!is_closed(member.way->nodes))
					continue;
				auto &ring = rings.emplace_back();
				for (const auto &node : member.way->nodes)
					ring.push_back(&node);
			}
		} else {
			continue;
		}
		if (!tags || rings.empty())
			continue;
		std::optional<std::pair<Grid, bool>> layout;
		if (const auto aisle = aisles.aisle_in(rings)) {
			std::istringstream in(*aisle);
			double ux, uz, x, z;
			if (in >> ux >> uz >> x >> z) {
				auto grid = Grid::from_aisle(ux, uz, x, z);
				const bool on_aisles = !grid.is_world();
				layout = std::pair{grid.on_world_grid(), on_aisles};
			}
		}
		if (!layout) {
			ProcessedWay outline;
			outline.tags = *tags;
			for (const auto &ring : rings)
				for (const auto *node : ring)
					outline.nodes.push_back(*node);
			const auto grid = Grid::for_way(outline);
			if (!grid)
				continue;
			layout = std::pair{grid->on_world_grid(), false};
		}
		auto &[grid, on_aisles] = *layout;
		std::ostringstream encoded;
		encoded << std::setprecision(17) << grid.ux << ' ' << grid.uz << ' ' << grid.ox
				<< ' ' << grid.oz << ' ' << (on_aisles ? 1 : 0);
		(*tags)[GRID_TAG] = encoded.str();
		++laid_out;
	}
	return laid_out;
}

void generate_parking_lot(WorldEditor &editor, const ProcessedWay &way, const Args &args,
		const FloodFillCache &fills, const Holes *holes)
{
	if (!is_surface_lot(way.tags) || !is_closed(way))
		return;
	static const std::array<Block, 2> default_surface{
			block_definitions::GRAY_CONCRETE_POWDER, block_definitions::CYAN_TERRACOTTA};
	static const std::array<Block, 3> outline_surface{block_definitions::BLACK_CONCRETE,
			block_definitions::GRAY_CONCRETE_POWDER, block_definitions::CYAN_TERRACOTTA};
	static const std::array<Block, 5> lot_surface{block_definitions::BLACK_CONCRETE,
			block_definitions::GRAY_CONCRETE_POWDER, block_definitions::CYAN_TERRACOTTA,
			block_definitions::GRAY_CONCRETE, block_definitions::POLISHED_ANDESITE};
	std::span<const Block> palette(default_surface);
	if (const auto surface = way.tags.get("surface"); !surface.empty()) {
		const auto mapped = surfaces::get_blocks_for_surface(surface);
		if (!mapped.empty())
			palette = mapped;
	}
	// Keep mapped trunks in an unpainted bed. A reserved bed is excluded from
	// the stall grid below, so neither its marking nor a lamp replaces the tree.
	const bool asphalt =
			std::find(palette.begin(), palette.end(),
					block_definitions::GRAY_CONCRETE_POWDER) != palette.end();
	const auto plant = [&](int x, int z) {
		if (!asphalt)
			return false;
		const auto soil = editor.mapped_tree_bed(x, z);
		if (!soil)
			return false;
		editor.set_block(*soil, x, 0, z, std::nullopt, std::nullopt);
		return true;
	};
	for (std::size_t i = 1; i < way.nodes.size(); ++i) {
		const auto &a = way.nodes[i - 1];
		const auto &b = way.nodes[i];
		for (const auto &[x, y, z] : bresenham_line(a.x, 0, a.z, b.x, 0, b.z)) {
			(void)y;
			if (!in_hole(holes, x, z) && !plant(x, z))
				editor.set_block(surfaces::semirandom_surface(x, z, palette), x, 0, z,
						std::vector<Block>(
								outline_surface.begin(), outline_surface.end()),
						std::nullopt);
		}
	}
	const auto area = fills.get_or_compute(way, args.timeout);
	std::vector<std::pair<int, int>> lot;
	lot.reserve(area->size());
	for (const auto &[x, z] : *area) {
		if (editor.nested_area_owns(x, z) || in_hole(holes, x, z) || plant(x, z))
			continue;
		lot.emplace_back(x, z);
		editor.set_block(surfaces::semirandom_surface(x, z, palette), x, 0, z,
				std::vector<Block>(lot_surface.begin(), lot_surface.end()), std::nullopt);
	}
	if (lot.empty())
		return;
	const auto layout = Grid::layout(way);
	if (!layout)
		return;
	const auto &[grid, on_aisles] = *layout;
	const bool world_grid = grid.is_world();
	for (const auto &[x, z] : lot) {
		const auto [a, b] = grid.local(x, z);
		const auto floor_mod = [](int value, int modulus) {
			const int rem = value % modulus;
			return rem < 0 ? rem + modulus : rem;
		};
		const int across = floor_mod(static_cast<int>(std::floor(a)), STALL_WIDTH);
		const int along = floor_mod(static_cast<int>(std::floor(b)), ROW_PERIOD);
		const bool line = along < STALL_LENGTH ? (across == 0 || along == 0)
											   : along == STALL_LENGTH;
		const bool lanes = !world_grid && editor.on_carriageway(x, z) &&
						   !(on_aisles && along == STALL_LENGTH);
		if (line && !lanes)
			editor.set_block(block_definitions::WHITE_CONCRETE, x, 0, z,
					std::vector<Block>(lot_surface.begin(), lot_surface.end()),
					std::nullopt);
	}
	std::sort(lot.begin(), lot.end());
	const auto contains = [&](int x, int z) {
		return std::binary_search(lot.begin(), lot.end(), std::pair{x, z});
	};
	int min_x = lot.front().first, max_x = min_x;
	int min_z = lot.front().second, max_z = min_z;
	for (const auto &[x, z] : lot) {
		min_x = std::min(min_x, x);
		max_x = std::max(max_x, x);
		min_z = std::min(min_z, z);
		max_z = std::max(max_z, z);
	}
	double u0 = std::numeric_limits<double>::infinity();
	double u1 = -u0;
	double v0 = u0, v1 = -u0;
	for (const auto &[x, z] : lot) {
		const auto [a, b] = grid.local(x, z);
		u0 = std::min(u0, a);
		u1 = std::max(u1, a);
		v0 = std::min(v0, b);
		v1 = std::max(v1, b);
	}
	for (int i = static_cast<int>(std::floor(u0 / STALL_WIDTH));
			i <= static_cast<int>(std::ceil(u1 / STALL_WIDTH)); ++i) {
		for (int j = static_cast<int>(std::floor(v0 / ROW_PERIOD));
				j <= static_cast<int>(std::ceil(v1 / ROW_PERIOD)); ++j) {
			const double a = double(i * STALL_WIDTH), b = double(j * ROW_PERIOD);
			const auto corner = grid.cell(a + .5, b + .5);
			if (i % 3 == 0 && j % 2 == 0 && contains(corner.first, corner.second) &&
					!editor.on_carriageway(corner.first, corner.second)) {
				const int x = corner.first, z = corner.second;
				editor.set_block(block_definitions::SMOOTH_STONE, x, 1, z, std::nullopt,
						std::nullopt);
				editor.set_block(block_definitions::ANDESITE_WALL, x, 2, z, std::nullopt,
						std::nullopt);
				for (int dy = 3; dy <= 5; ++dy)
					editor.set_block(block_definitions::IRON_BARS, x, dy, z, std::nullopt,
							std::nullopt);
				editor.set_block(block_definitions::SEA_LANTERN, x, 6, z, std::nullopt,
						std::nullopt);
				editor.set_block(block_definitions::SMOOTH_STONE_SLAB, x, 7, z,
						std::nullopt, std::nullopt);
			}
			bool bay_inside = true;
			for (int da = 0; bay_inside && da <= STALL_WIDTH; ++da)
				for (int db = 0; db <= STALL_LENGTH; ++db) {
					const auto cell = grid.cell(a + da, b + db);
					if (!contains(cell.first, cell.second) ||
							((da != 0 && da != STALL_WIDTH && db != 0 &&
									 db != STALL_LENGTH) &&
									editor.on_carriageway(cell.first, cell.second))) {
						bay_inside = false;
						break;
					}
				}
			if (bay_inside) {
				const auto center =
						grid.cell(a + STALL_WIDTH / 2.0, b + STALL_LENGTH / 2.0);
				const auto yaw =
						std::atan2(-grid.vx, grid.vz) * 180.0 / 3.14159265358979323846;
				const auto quarter = static_cast<int>(std::lround(yaw / 90.0));
				const auto rot = static_cast<std::uint8_t>((quarter % 4 + 4) % 4);
				structures::car::maybe_place_car(
						editor, center.first, center.second, rot);
			}
		}
	}
}

} // namespace arnis::element_processing::parking_lots
