#include "building_facade.h"

#include "../bresenham.h"
#include "buildings.h"
#include "highways.h"
#include "../deterministic_rng.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <iterator>
#include <limits>
#include <string_view>
#include <unordered_map>

namespace arnis::building_facade
{
void StreetRanks::set_span(TileMap &tiles, int x0, int x1, int z)
{
	if (x1 < x0)
		return;
	for (int x = x0;;) {
		const int last = std::min(x1, x | 63);
		auto &tile = tiles[{x >> 6, z >> 6}];
		const auto count = static_cast<unsigned>(last - x + 1);
		const auto mask = count == 64 ? std::numeric_limits<std::uint64_t>::max()
									  : (std::uint64_t{1} << count) - 1;
		tile.rows[static_cast<std::size_t>(z & 63)] |= mask << (x & 63);
		if (last >= x1 || last == std::numeric_limits<int>::max())
			break;
		x = last + 1;
	}
}

bool StreetRanks::contains(const TileMap &tiles, int x, int z)
{
	const auto it = tiles.find({x >> 6, z >> 6});
	return it != tiles.end() &&
		   ((it->second.rows[static_cast<std::size_t>(z & 63)] >> (x & 63)) & 1U);
}

void StreetRanks::stamp_line(TileMap &tiles, const ProcessedWay &way, int radius)
{
	for (std::size_t i = 1; i < way.nodes.size(); ++i)
		for (const auto &[x, unused_y, z] : bresenham::bresenham_line(way.nodes[i - 1].x,
					 0, way.nodes[i - 1].z, way.nodes[i].x, 0, way.nodes[i].z)) {
			(void)unused_y;
			for (int dz = -radius; dz <= radius; ++dz)
				set_span(tiles, x - radius, x + radius, z + dz);
		}
}

void StreetRanks::fill_ring(TileMap &tiles, const ProcessedWay &way)
{
	stamp_line(tiles, way, 0);
	if (way.nodes.size() < 3)
		return;
	int z0 = std::numeric_limits<int>::max(), z1 = std::numeric_limits<int>::min();
	for (const auto &node : way.nodes) {
		z0 = std::min(z0, node.z);
		z1 = std::max(z1, node.z);
	}
	for (int z = z0; z <= z1; ++z) {
		const double scan = static_cast<double>(z) + 0.5;
		std::vector<double> crossings;
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const auto &a = way.nodes[i - 1];
			const auto &b = way.nodes[i];
			if ((a.z <= scan) == (b.z <= scan))
				continue;
			crossings.push_back(
					a.x + (scan - a.z) * (static_cast<double>(b.x - a.x) / (b.z - a.z)));
		}
		std::sort(crossings.begin(), crossings.end());
		for (std::size_t i = 1; i < crossings.size(); i += 2)
			set_span(tiles, static_cast<int>(std::ceil(crossings[i - 1])),
					static_cast<int>(std::floor(crossings[i])), z);
		if (z == std::numeric_limits<int>::max())
			break;
	}
}

namespace
{
void build_row_run_seeds(StreetRanks &out, const std::vector<ProcessedElement> &elements,
		const XZBBox &xzbbox, double scale, bool one_world);
}

StreetRanks StreetRanks::build(const std::vector<ProcessedElement> &elements,
		const XZBBox &xzbbox, double scale, bool one_world)
{
	StreetRanks out;
	std::unordered_set<std::pair<int, int>, PointHash> candidates;
	std::vector<const ProcessedWay *> ways;
	auto fronting = [](std::string_view highway, const tags_t &tags) {
		if (highway == "trunk" || highway == "trunk_link" || highway == "primary" ||
				highway == "primary_link" || highway == "secondary" ||
				highway == "secondary_link" || highway == "tertiary" ||
				highway == "tertiary_link" || highway == "unclassified" ||
				highway == "residential" || highway == "living_street" ||
				highway == "pedestrian" || highway == "road" || highway == "busway")
			return true;
		if (highway != "footway" && highway != "path" && highway != "cycleway")
			return false;
		for (const auto key : {"footway", "path", "cycleway"})
			if (tags.get(key) == "sidewalk")
				return true;
		return false;
	};
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (way.nodes.size() < 2)
			continue;
		ways.push_back(&way);
		const auto tunnel = way.tags.get("tunnel");
		const auto indoor = way.tags.get("indoor");
		const auto location = way.tags.get("location");
		const auto level = way.tags.get("level");
		bool below = !tunnel.empty() && tunnel != "no";
		below = below || indoor == "yes" || location == "underground" ||
				location == "indoor";
		if (!level.empty()) {
			try {
				below = below || std::stoi(level.substr(0, level.find(';'))) < 0;
			} catch (...) {
			}
		}
		if (below)
			continue;
		const auto highway = way.tags.get("highway");
		const bool square = (way.tags.get("area") == "yes" && highway == "pedestrian") ||
							way.tags.get("place") == "square";
		if (square) {
			fill_ring(out.fronts_, way);
			continue;
		}
		if (highway.empty() || way.tags.get("area") == "yes")
			continue;
		if (highway == "service") {
			candidates.emplace(way.nodes.front().x, way.nodes.front().z);
			candidates.emplace(way.nodes.back().x, way.nodes.back().z);
		}
		const int radius =
				std::max(1, highways::highway_block_range(highway, way.tags, scale));
		if (fronting(highway, way.tags)) {
			stamp_line(out.fronts_, way, radius);
			if (highway == "motorway" || highway == "motorway_link" ||
					highway == "trunk" || highway == "trunk_link" ||
					highway == "primary" || highway == "primary_link")
				stamp_line(out.major_fronts_, way, radius);
		} else if (highway == "service") {
			const auto service = way.tags.get("service");
			if (service == "alley" || service == "driveway" || service == "parking_aisle")
				stamp_line(out.backs_, way, radius);
		}
	}
	std::unordered_map<std::pair<int, int>, unsigned, PointHash> degree;
	for (const auto *way : ways) {
		if (!way->tags.contains("highway"))
			continue;
		for (std::size_t i = 0; i < way->nodes.size(); ++i) {
			const auto &node = way->nodes[i];
			const std::pair point{node.x, node.z};
			if (candidates.contains(point))
				degree[point] += (i == 0 || i + 1 == way->nodes.size()) ? 1U : 2U;
		}
	}
	for (const auto &[point, count] : degree)
		if (count == 1)
			out.drive_ends_[{point.first >> 5, point.second >> 5}].push_back(point);
	build_row_run_seeds(out, elements, xzbbox, scale, one_world);
	return out;
}

std::optional<RowRunInfo> StreetRanks::row_run(std::uint64_t way_id) const
{
	const auto found = row_runs_.find(way_id);
	return found == row_runs_.end() ? std::nullopt
									: std::optional<RowRunInfo>(found->second);
}

std::optional<std::uint64_t> StreetRanks::row_run_seed(std::uint64_t way_id) const
{
	const auto found = row_runs_.find(way_id);
	return found == row_runs_.end() ? std::nullopt
									: std::optional<std::uint64_t>(found->second.run);
}

std::uint8_t StreetRanks::rank(int x, int z) const
{
	if (contains(fronts_, x, z))
		return 1;
	return contains(backs_, x, z) ? 3 : 2;
}

std::vector<std::pair<int, int>> StreetRanks::drive_ends_in(
		int x0, int z0, int x1, int z1) const
{
	std::vector<std::pair<int, int>> out;
	for (int cx = x0 >> 5; cx <= (x1 >> 5); ++cx)
		for (int cz = z0 >> 5; cz <= (z1 >> 5); ++cz)
			if (const auto it = drive_ends_.find({cx, cz}); it != drive_ends_.end())
				for (const auto &point : it->second)
					if (point.first >= x0 && point.first <= x1 && point.second >= z0 &&
							point.second <= z1)
						out.push_back(point);
	return out;
}

namespace
{
using RowPoint = std::pair<double, double>;
using RowCell = std::pair<int, int>;

struct RowFront
{
	const ProcessedWay *way{};
	std::array<double, 4> bbox{};
	std::uint64_t street_seed{};
	RowPoint centre{};
	RowPoint direction{};
	RowRoad road{RowRoad::Local};
	RowFrontage frontage{RowFrontage::Unknown};
};

struct RowStreetSegment
{
	std::size_t street{};
	RowPoint a, b;
	std::array<double, 4> bbox{};
};

RowPoint row_point(const ProcessedNode &node)
{
	return {double(node.x), double(node.z)};
}

RowPoint row_unit(RowPoint a, RowPoint b)
{
	const double dx = b.first - a.first, dz = b.second - a.second;
	const double length = std::hypot(dx, dz);
	return length > 0.0 ? RowPoint{dx / length, dz / length} : RowPoint{0.0, 0.0};
}

double point_segment_distance(RowPoint p, RowPoint a, RowPoint b)
{
	const double dx = b.first - a.first, dz = b.second - a.second;
	const double length2 = dx * dx + dz * dz;
	const double t =
			length2 > 0.0
					? std::clamp(((p.first - a.first) * dx + (p.second - a.second) * dz) /
										 length2,
							  0.0, 1.0)
					: 0.0;
	return std::hypot(p.first - a.first - t * dx, p.second - a.second - t * dz);
}

double segment_distance(RowPoint a, RowPoint b, RowPoint c, RowPoint d)
{
	const auto cross = [](RowPoint o, RowPoint p, RowPoint q) {
		return (p.first - o.first) * (q.second - o.second) -
			   (p.second - o.second) * (q.first - o.first);
	};
	const double d1 = cross(a, b, c), d2 = cross(a, b, d);
	const double d3 = cross(c, d, a), d4 = cross(c, d, b);
	if (d1 * d2 < 0.0 && d3 * d4 < 0.0)
		return 0.0;
	return std::min({point_segment_distance(a, c, d), point_segment_distance(b, c, d),
			point_segment_distance(c, a, b), point_segment_distance(d, a, b)});
}

double ring_distance(const ProcessedWay &a, const ProcessedWay &b)
{
	double best = std::numeric_limits<double>::infinity();
	for (std::size_t i = 1; i < a.nodes.size(); ++i)
		for (std::size_t j = 1; j < b.nodes.size(); ++j)
			best = std::min(best,
					segment_distance(row_point(a.nodes[i - 1]), row_point(a.nodes[i]),
							row_point(b.nodes[j - 1]), row_point(b.nodes[j])));
	return best;
}

std::vector<RowCell> row_cells(const std::array<double, 4> &box, double pad)
{
	const auto cell = [](double value) { return int(std::floor(value / 64.0)); };
	std::vector<RowCell> out;
	for (int x = cell(box[0] - pad); x <= cell(box[2] + pad); ++x)
		for (int z = cell(box[1] - pad); z <= cell(box[3] + pad); ++z)
			out.emplace_back(x, z);
	return out;
}

std::uint64_t row_mix(std::uint64_t a, std::uint64_t b)
{
	auto rng = element_rng(a ^ std::rotl(b, 29) ^ 0x57EE700000000000ULL);
	return rng.random_u64();
}

double ring_area(const ProcessedWay &way)
{
	double twice = 0.0;
	for (std::size_t i = 1; i < way.nodes.size(); ++i)
		twice += double(way.nodes[i - 1].x) * way.nodes[i].z -
				 double(way.nodes[i].x) * way.nodes[i - 1].z;
	return std::abs(twice) * 0.5;
}

RowRoad row_road(const tags_t &tags)
{
	const auto highway = tags.get("highway");
	if (highway == "motorway" || highway == "trunk" || highway == "primary" ||
			highway == "motorway_link" || highway == "trunk_link" ||
			highway == "primary_link")
		return RowRoad::Major;
	if (highway == "secondary" || highway == "secondary_link")
		return RowRoad::Main;
	return RowRoad::Local;
}

RowFrontage row_frontage(const tags_t &tags)
{
	const auto highway = tags.get("highway");
	if (highway == "residential" || highway == "living_street")
		return RowFrontage::Homes;
	if (highway == "trunk" || highway == "trunk_link" || highway == "primary" ||
			highway == "primary_link" || highway == "secondary" ||
			highway == "secondary_link" || highway == "pedestrian")
		return RowFrontage::Main;
	return RowFrontage::Through;
}

void build_row_run_seeds(StreetRanks &out, const std::vector<ProcessedElement> &elements,
		const XZBBox &xzbbox, double scale, bool one_world)
{
	std::vector<const ProcessedWay *> ways;
	std::vector<ProcessedWay> relation_ways;
	for (const auto &element : elements) {
		if (element.is_way()) {
			ways.push_back(&element.as_way());
			continue;
		}
		if (!element.is_relation())
			continue;
		const auto &relation = element.as_relation();
		if (!relation.tags.contains("building"))
			continue;
		auto rings = buildings::facade_outer_rings(relation, xzbbox);
		relation_ways.insert(relation_ways.end(), std::make_move_iterator(rings.begin()),
				std::make_move_iterator(rings.end()));
	}
	for (const auto &way : relation_ways)
		ways.push_back(&way);

	std::vector<const ProcessedWay *> streets;
	for (const auto *way : ways) {
		const auto highway = way->tags.get("highway");
		const auto bridge = way->tags.get("bridge");
		if (way->nodes.size() >= 2 && !highway.empty() && !way->tags.contains("tunnel") &&
				(bridge.empty() || bridge == "no") &&
				(highway == "motorway" || highway == "motorway_link" ||
						highway == "trunk" || highway == "trunk_link" ||
						highway == "primary" || highway == "primary_link" ||
						highway == "secondary" || highway == "secondary_link" ||
						highway == "tertiary" || highway == "tertiary_link" ||
						highway == "unclassified" || highway == "residential" ||
						highway == "living_street" || highway == "pedestrian" ||
						highway == "road"))
			streets.push_back(way);
	}
	std::sort(streets.begin(), streets.end(),
			[](const auto *a, const auto *b) { return a->id < b->id; });
	streets.erase(std::unique(streets.begin(), streets.end()), streets.end());
	if (streets.empty())
		return;

	std::unordered_map<std::string, std::size_t> first_named;
	std::vector<std::size_t> parent(streets.size());
	for (std::size_t i = 0; i < parent.size(); ++i)
		parent[i] = i;
	const auto root = [&](auto &&self, std::size_t i) -> std::size_t {
		if (parent[i] != i)
			parent[i] = self(self, parent[i]);
		return parent[i];
	};
	for (std::size_t i = 0; i < streets.size(); ++i) {
		const auto name = streets[i]->tags.get("name");
		if (name.empty())
			continue;
		const auto [it, inserted] = first_named.emplace(name, i);
		if (!inserted) {
			const auto a = root(root, i), b = root(root, it->second);
			parent[std::max(a, b)] = std::min(a, b);
		}
	}
	std::unordered_map<std::uint64_t, std::vector<std::pair<std::size_t, RowPoint>>> ends;
	for (std::size_t i = 0; i < streets.size(); ++i) {
		const auto *way = streets[i];
		const auto n = way->nodes.size();
		const std::array<std::pair<std::size_t, std::size_t>, 2> endpoints{
				{{0, 1}, {n - 1, n - 2}}};
		for (const auto &[end, next] : endpoints) {
			const auto away =
					row_unit(row_point(way->nodes[end]), row_point(way->nodes[next]));
			ends[way->nodes[end].id].emplace_back(i, away);
		}
	}
	for (const auto &[node_id, meeting] : ends) {
		(void)node_id;
		for (std::size_t i = 0; i < meeting.size(); ++i)
			for (std::size_t j = i + 1; j < meeting.size(); ++j) {
				const auto &[a_index, a] = meeting[i];
				const auto &[b_index, b] = meeting[j];
				if (a_index == b_index ||
						a.first * b.first + a.second * b.second > -0.866)
					continue;
				const auto a_root = root(root, a_index), b_root = root(root, b_index);
				parent[std::max(a_root, b_root)] = std::min(a_root, b_root);
			}
	}
	std::vector<std::uint64_t> street_ids(streets.size());
	std::vector<bool> street_reversed(streets.size());
	const auto overall = [](const ProcessedWay &way) {
		return row_unit(row_point(way.nodes.front()), row_point(way.nodes.back()));
	};
	for (std::size_t i = 0; i < streets.size(); ++i) {
		const auto group = root(root, i);
		street_ids[i] = streets[group]->id;
		const auto a = overall(*streets[i]), b = overall(*streets[group]);
		street_reversed[i] = a.first * b.first + a.second * b.second < 0.0;
	}

	std::vector<RowStreetSegment> segments;
	std::unordered_map<RowCell, std::vector<std::size_t>, PointHash> segment_grid;
	for (std::size_t s = 0; s < streets.size(); ++s) {
		const auto *way = streets[s];
		for (std::size_t i = 1; i < way->nodes.size(); ++i) {
			auto a = row_point(way->nodes[i - 1]), b = row_point(way->nodes[i]);
			if (street_reversed[s])
				std::swap(a, b);
			RowStreetSegment segment{s, a, b,
					{std::min(a.first, b.first), std::min(a.second, b.second),
							std::max(a.first, b.first), std::max(a.second, b.second)}};
			const auto index = segments.size();
			segments.push_back(segment);
			for (const auto cell : row_cells(segment.bbox, 0.0))
				segment_grid[cell].push_back(index);
		}
	}

	std::vector<const ProcessedWay *> buildings;
	for (const auto *way : ways) {
		if (way->nodes.size() < 4 || way->nodes.front().id != way->nodes.back().id ||
				!way->tags.contains("building") || way->tags.contains("building:part") ||
				buildings::is_underground_building(way->tags) ||
				ring_area(*way) < 10.0 * scale * scale ||
				ring_area(*way) > 1500.0 * scale * scale)
			continue;
		buildings.push_back(way);
	}
	std::sort(buildings.begin(), buildings.end(),
			[](const auto *a, const auto *b) { return a->id < b->id; });
	buildings.erase(std::unique(buildings.begin(), buildings.end()), buildings.end());

	std::vector<RowFront> fronts;
	const double reach = 30.0 * scale;
	for (const auto *way : buildings) {
		std::array<double, 4> box{std::numeric_limits<double>::infinity(),
				std::numeric_limits<double>::infinity(),
				-std::numeric_limits<double>::infinity(),
				-std::numeric_limits<double>::infinity()};
		double cx = 0.0, cz = 0.0;
		for (std::size_t i = 0; i + 1 < way->nodes.size(); ++i) {
			const auto p = row_point(way->nodes[i]);
			box[0] = std::min(box[0], p.first);
			box[1] = std::min(box[1], p.second);
			box[2] = std::max(box[2], p.first);
			box[3] = std::max(box[3], p.second);
			cx += p.first / double(way->nodes.size() - 1);
			cz += p.second / double(way->nodes.size() - 1);
		}
		std::unordered_set<std::size_t> near;
		for (const auto cell : row_cells(box, reach))
			if (const auto it = segment_grid.find(cell); it != segment_grid.end())
				near.insert(it->second.begin(), it->second.end());
		double best = std::numeric_limits<double>::infinity();
		std::optional<std::size_t> best_segment;
		for (const auto index : near) {
			const auto &segment = segments[index];
			double distance = std::numeric_limits<double>::infinity();
			for (std::size_t i = 1; i < way->nodes.size(); ++i)
				distance = std::min(distance,
						segment_distance(row_point(way->nodes[i - 1]),
								row_point(way->nodes[i]), segment.a, segment.b));
			if (distance < best ||
					(distance == best && index < best_segment.value_or(index + 1))) {
				best = distance;
				best_segment = index;
			}
		}
		if (!best_segment || best > reach)
			continue;
		const auto &segment = segments[*best_segment];
		const double side =
				(segment.b.first - segment.a.first) * (cz - segment.a.second) -
				(segment.b.second - segment.a.second) * (cx - segment.a.first);
		const auto street = row_mix(street_ids[segment.street], side >= 0.0 ? 1 : 0);
		fronts.push_back({way, box, street, {cx, cz}, row_unit(segment.a, segment.b),
				row_road(streets[segment.street]->tags),
				row_frontage(streets[segment.street]->tags)});
	}
	if (fronts.empty())
		return;
	if (one_world) {
		for (const auto &front : fronts)
			out.set_row_run(front.way->id,
					{std::nullopt, row_mix(front.way->id, 0x501E),
							row_mix(front.way->id, 0xC1), 0, front.road, front.frontage});
		return;
	}

	std::vector<std::size_t> cluster_parent(fronts.size());
	for (std::size_t i = 0; i < cluster_parent.size(); ++i)
		cluster_parent[i] = i;
	const auto cluster_root = [&](auto &&self, std::size_t i) -> std::size_t {
		if (cluster_parent[i] != i)
			cluster_parent[i] = self(self, cluster_parent[i]);
		return cluster_parent[i];
	};
	std::unordered_map<RowCell, std::vector<std::size_t>, PointHash> building_grid;
	for (std::size_t i = 0; i < fronts.size(); ++i)
		for (const auto cell : row_cells(fronts[i].bbox, 0.0))
			building_grid[cell].push_back(i);
	for (std::size_t i = 0; i < fronts.size(); ++i) {
		std::unordered_set<std::size_t> near;
		for (const auto cell : row_cells(fronts[i].bbox, 2.0))
			if (const auto it = building_grid.find(cell); it != building_grid.end())
				near.insert(it->second.begin(), it->second.end());
		for (const auto j : near) {
			if (j <= i || fronts[i].street_seed != fronts[j].street_seed)
				continue;
			const auto &a = fronts[i].bbox;
			const auto &b = fronts[j].bbox;
			if (b[0] > a[2] + 2.0 || a[0] > b[2] + 2.0 || b[1] > a[3] + 2.0 ||
					a[1] > b[3] + 2.0 ||
					ring_distance(*fronts[i].way, *fronts[j].way) > 2.0)
				continue;
			const auto a_root = cluster_root(cluster_root, i);
			const auto b_root = cluster_root(cluster_root, j);
			cluster_parent[std::max(a_root, b_root)] = std::min(a_root, b_root);
		}
	}
	std::unordered_map<std::size_t, std::vector<std::size_t>> clusters;
	for (std::size_t i = 0; i < fronts.size(); ++i)
		clusters[cluster_root(cluster_root, i)].push_back(i);
	for (auto &[unused_root, members] : clusters) {
		(void)unused_root;
		const auto first = *std::min_element(members.begin(), members.end(),
				[&](auto a, auto b) { return fronts[a].way->id < fronts[b].way->id; });
		const auto direction = fronts[first].direction;
		const auto along = [&](std::size_t i) {
			return fronts[i].centre.first * direction.first +
				   fronts[i].centre.second * direction.second;
		};
		std::sort(members.begin(), members.end(), [&](auto a, auto b) {
			const auto aa = along(a), bb = along(b);
			return aa != bb ? aa < bb : fronts[a].way->id < fronts[b].way->id;
		});
		const auto street = fronts[first].street_seed;
		const auto cluster = row_mix(street, fronts[first].way->id ^ 0xC1);
		(void)cluster;
		const std::size_t count = members.size();
		const std::size_t size = (count + (count + 3) / 4 - 1) / ((count + 3) / 4);
		for (std::size_t begin = 0; begin < count; begin += size) {
			const auto end = std::min(count, begin + size);
			auto first_id = std::numeric_limits<std::uint64_t>::max();
			RowRoad road = RowRoad::Local;
			for (std::size_t k = begin; k < end; ++k) {
				first_id = std::min(first_id, fronts[members[k]].way->id);
				road = std::max(road, fronts[members[k]].road);
			}
			const auto run = row_mix(street, first_id);
			for (std::size_t k = begin; k < end; ++k)
				out.set_row_run(fronts[members[k]].way->id,
						{fronts[members[k]].street_seed, run, cluster,
								static_cast<std::uint32_t>(k), road,
								fronts[members[k]].frontage});
		}
	}
}
} // namespace

namespace
{
int sign(int value)
{
	return (value > 0) - (value < 0);
}

int outward_side(const std::vector<ProcessedNode> &nodes)
{
	std::int64_t area2 = 0;
	if (nodes.empty())
		return 1;
	for (std::size_t i = 0; i < nodes.size(); ++i) {
		const auto &a = nodes[i];
		const auto &b = nodes[(i + 1) % nodes.size()];
		area2 += std::int64_t(a.x) * b.z - std::int64_t(b.x) * a.z;
	}
	return area2 > 0 ? -1 : 1;
}

std::pair<int, int> outward_normal(int x1, int z1, int x2, int z2, int outward)
{
	const int dx = x2 - x1, dz = z2 - z1;
	const int raw_x = -dz * outward, raw_z = dx * outward;
	if (!raw_x && !raw_z)
		return {};
	return std::abs(raw_x) >= std::abs(raw_z) ? std::pair{sign(raw_x), 0}
											  : std::pair{0, sign(raw_z)};
}

int setback(double scale)
{
	return std::clamp(int(std::lround(8.0 * scale)), 8, 24);
}

int corner_min_seg_len(double scale)
{
	return std::max(6, static_cast<int>(6.0 * scale));
}

std::optional<CornerPlan> detect_corner(const ProcessedWay &element,
		const std::vector<std::optional<SegmentFacade>> &segments,
		const PointSet &own_cells, const BuildingContext &context, double scale,
		int inset)
{
	if (segments.empty())
		return std::nullopt;
	const int min_len = corner_min_seg_len(scale) - 2 * inset;
	const bool closed = element.nodes.size() > 1 &&
						element.nodes.front().x == element.nodes.back().x &&
						element.nodes.front().z == element.nodes.back().z;
	std::optional<std::pair<int, CornerPlan>> best;
	for (std::size_t i = 0; i < segments.size(); ++i) {
		const std::size_t j = (i + 1) % segments.size();
		if (j < i && !closed)
			continue;
		if (!segments[i] || !segments[j])
			continue;
		const auto &a = *segments[i], &b = *segments[j];
		if (a.facade_class != FacadeClass::Street ||
				b.facade_class != FacadeClass::Street || a.len < min_len ||
				b.len < min_len ||
				a.normal.first * b.normal.first + a.normal.second * b.normal.second !=
						0 ||
				j >= element.nodes.size())
			continue;
		const auto &vertex = element.nodes[j];
		const int dx = vertex.x + (a.normal.first + b.normal.first) * (1 + inset);
		const int dz = vertex.z + (a.normal.second + b.normal.second) * (1 + inset);
		if (own_cells.contains({dx, dz}) || context.building_footprints.contains(dx, dz))
			continue;
		const int score = a.road_dist.value_or(std::numeric_limits<int>::max() / 2) +
						  b.road_dist.value_or(std::numeric_limits<int>::max() / 2);
		if (!best || score < best->first)
			best = std::pair{score, CornerPlan{{vertex.x, vertex.z}, i, j}};
	}
	return best ? std::optional{best->second} : std::nullopt;
}
}

bool ColumnFacade::party_at(int y, int start_y, int cycle) const
{
	if (!party || party_top == std::numeric_limits<int>::max())
		return party;
	cycle = std::max(cycle, 1);
	const int value = party_top - start_y + cycle;
	const int storeys = std::max(0, value / cycle - (value % cycle < 0 ? 1 : 0));
	return y <= start_y + storeys * cycle;
}

bool ColumnFacade::party_throughout() const
{
	return party && party_top == std::numeric_limits<int>::max();
}

std::size_t PointHash::operator()(const std::pair<int, int> &point) const noexcept
{
	const auto x = std::uint64_t(std::uint32_t(point.first));
	const auto z = std::uint64_t(std::uint32_t(point.second));
	return std::hash<std::uint64_t>{}((x << 32) | z);
}

FacadePlan FacadePlan::empty()
{
	return {};
}
bool FacadePlan::is_party(int x, int z) const
{
	return !party_columns_.empty() && party_columns_.contains({x, z});
}
bool FacadePlan::party_throughout(int x, int z) const
{
	return is_party(x, z) && party_top(x, z) == std::numeric_limits<int>::max();
}
bool FacadePlan::party_at(int x, int z, int y, int start_y, int cycle) const
{
	return is_party(x, z) &&
		   ColumnFacade{0, true, party_top(x, z)}.party_at(y, start_y, cycle);
}
int FacadePlan::party_top(int x, int z) const
{
	const auto it = party_tops_.find({x, z});
	return it == party_tops_.end() ? std::numeric_limits<int>::max() : it->second;
}
bool FacadePlan::is_party(int x, int z, int normal_x, int normal_z) const
{
	const auto it = directional_party_columns_.find({x, z});
	return it != directional_party_columns_.end() &&
		   it->second.contains({normal_x, normal_z});
}
bool FacadePlan::is_street(int x, int z) const
{
	return street_columns_.contains({x, z});
}
bool FacadePlan::is_front(int x, int z) const
{
	return front_columns_.contains({x, z});
}
bool FacadePlan::is_balcony_front(int x, int z) const
{
	return sun_columns_.empty() ? is_street(x, z) : sun_columns_.contains({x, z});
}
bool FacadePlan::is_door(int x, int z) const
{
	return !door_columns.empty() && door_columns.contains({x, z});
}
bool FacadePlan::is_door_bay(int x, int z, int normal_x, int normal_z) const
{
	const auto it = door_bay_columns_.find({x, z});
	return it != door_bay_columns_.end() && it->second.contains({normal_x, normal_z});
}
void FacadePlan::mark_door_bay(int x, int z, int normal_x, int normal_z)
{
	door_bay_columns_[{x, z}].emplace(normal_x, normal_z);
}
void FacadePlan::mark_door_column(int x, int z)
{
	door_columns.insert({x, z});
}
void FacadePlan::take_driveway_front(
		const ProcessedWay &element, const BuildingContext &context)
{
	if (!context.streets || segments.empty() ||
			std::any_of(segments.begin(), segments.end(), [](const auto &s) {
				return s &&
					   (s->facade_class == FacadeClass::Party ||
							   (s->facade_class == FacadeClass::Street && s->rank == 1));
			}))
		return;
	constexpr int reach = 3;
	int x0 = std::numeric_limits<int>::max(), z0 = x0;
	int x1 = std::numeric_limits<int>::min(), z1 = x1;
	for (const auto &node : element.nodes) {
		x0 = std::min(x0, node.x);
		z0 = std::min(z0, node.z);
		x1 = std::max(x1, node.x);
		z1 = std::max(z1, node.z);
	}
	std::optional<std::pair<int, std::size_t>> best;
	for (const auto &[px, pz] : context.streets->drive_ends_in(
				 x0 - reach, z0 - reach, x1 + reach, z1 + reach)) {
		for (std::size_t i = 0; i < segments.size() && i + 1 < element.nodes.size();
				++i) {
			if (!segments[i])
				continue;
			const auto &seg = *segments[i];
			const auto &a = element.nodes[i];
			const auto &b = element.nodes[i + 1];
			const int out =
					(px - a.x) * seg.normal.first + (pz - a.z) * seg.normal.second;
			const int tx = b.x - a.x, tz = b.z - a.z;
			const int along = (px - a.x) * tx + (pz - a.z) * tz;
			if (out < 0 || out > reach || along < 0 || along > tx * tx + tz * tz)
				continue;
			if (!best || out < best->first)
				best = std::pair{out, i};
		}
	}
	if (!best)
		return;
	for (std::size_t i = 0; i < segments.size(); ++i) {
		if (!segments[i])
			continue;
		if (i == best->second) {
			segments[i]->facade_class = FacadeClass::Street;
			segments[i]->rank = 2;
			segments[i]->road_dist = best->first;
		} else if (segments[i]->facade_class == FacadeClass::Open ||
				   segments[i]->facade_class == FacadeClass::Street) {
			segments[i]->facade_class = FacadeClass::Rear;
		}
	}
	front_segment = best->second;
	has_any_street = true;
	corner.reset();
	const auto &a = element.nodes[best->second];
	const auto &b = element.nodes[best->second + 1];
	front_columns_.clear();
	for (const auto &[x, unused_y, z] :
			bresenham::bresenham_line(a.x, 0, a.z, b.x, 0, b.z)) {
		(void)unused_y;
		street_columns_.insert({x, z});
		front_columns_.insert({x, z});
	}
}

void FacadePlan::keep_shop_sides(const ProcessedWay &element,
		const std::vector<std::pair<int, int>> &points, int reach)
{
	if (points.empty() || front_columns_.empty())
		return;
	const auto side_of =
			[&](const std::pair<int, int> &point) -> std::optional<std::pair<int, int>> {
		std::optional<std::pair<double, std::pair<int, int>>> best;
		for (std::size_t i = 0; i < segments.size() && i + 1 < element.nodes.size();
				++i) {
			if (!segments[i] || segments[i]->facade_class != FacadeClass::Street)
				continue;
			const auto &seg = *segments[i];
			const auto &a = element.nodes[i];
			const auto &b = element.nodes[i + 1];
			const double tx = static_cast<double>(b.x - a.x);
			const double tz = static_cast<double>(b.z - a.z);
			const double len = std::hypot(tx, tz);
			if (len == 0.0)
				continue;
			const double dx = static_cast<double>(point.first - a.x);
			const double dz = static_cast<double>(point.second - a.z);
			const double out = static_cast<double>(seg.normal.first) * tz -
							   static_cast<double>(seg.normal.second) * tx;
			const double inside = (tx * dz - tz * dx) / len * (out < 0.0 ? -1.0 : 1.0);
			const double along = (dx * tx + dz * tz) / len;
			if (inside < -1.0 || inside > static_cast<double>(reach) || along < 0.0 ||
					along > len)
				continue;
			if (!best || inside < best->first)
				best = std::pair{inside, seg.normal};
		}
		return best ? std::optional{best->second} : std::nullopt;
	};
	const auto front =
			front_segment && *front_segment < segments.size() && segments[*front_segment]
					? std::optional{segments[*front_segment]->normal}
					: std::nullopt;
	PointSet normals;
	for (const auto &point : points)
		if (const auto normal = side_of(point))
			normals.insert(*normal);
		else if (front)
			normals.insert(*front);
	PointSet wall;
	for (std::size_t i = 0; i < segments.size() && i + 1 < element.nodes.size(); ++i) {
		if (!segments[i] || segments[i]->facade_class != FacadeClass::Street ||
				!normals.contains(segments[i]->normal))
			continue;
		const auto &a = element.nodes[i];
		const auto &b = element.nodes[i + 1];
		for (const auto &[x, unused_y, z] :
				bresenham::bresenham_line(a.x, 0, a.z, b.x, 0, b.z)) {
			(void)unused_y;
			wall.insert({x, z});
		}
	}
	const bool overlaps = std::any_of(front_columns_.begin(), front_columns_.end(),
			[&](const auto &cell) { return wall.contains(cell); });
	if (overlaps)
		std::erase_if(
				front_columns_, [&](const auto &cell) { return !wall.contains(cell); });
}

void FacadePlan::add_party_column(int x, int z, int normal_x, int normal_z, int party_top)
{
	party_columns_.insert({x, z});
	auto [top, inserted] = party_tops_.try_emplace({x, z}, party_top);
	if (!inserted)
		top->second = std::max(top->second, party_top);
	directional_party_columns_[{x, z}].insert({normal_x, normal_z});
}
void FacadePlan::add_street_column(int x, int z)
{
	street_columns_.insert({x, z});
}

FacadePlan compute_facade_plan(const ProcessedWay &element,
		const BuildingContext &context, double scale, const PointSet &own_cells)
{
	return compute_stepped_facade_plan(element, context, scale, own_cells, 0);
}

FacadePlan compute_stepped_facade_plan(const ProcessedWay &element,
		const BuildingContext &context, double scale, const PointSet &own_cells,
		int inset)
{
	if (element.nodes.size() < 3)
		return FacadePlan::empty();
	const int outward = outward_side(element.nodes);
	const int setback_max = setback(scale) + inset;
	const int reach = std::max(4, static_cast<int>(std::lround(12.0 * scale)));
	const int gap_max = std::max(1, static_cast<int>(std::lround(2.0 * scale)));
	FacadePlan plan;
	const auto &party_tops = context.party_tops;
	auto alignment_rng = element.id * 0x9E37'79B9'7F4A'7C15ULL;
	const double above_share = double(alignment_rng >> 40) / double(1u << 24);
	const bool opens_above = party_tops && above_share < party_tops->window_share;
	const auto own_walls = party_tops && !element.nodes.empty()
								   ? party_tops->own_walls(element.nodes.front().x,
											 element.nodes.front().z, element.id)
								   : std::nullopt;
	std::vector<std::vector<std::pair<int, int>>> segment_columns;
	for (std::size_t i = 1; i < element.nodes.size(); ++i) {
		const auto &a = element.nodes[i - 1], &b = element.nodes[i];
		const auto normal = outward_normal(a.x, a.z, b.x, b.z, outward);
		if (normal == std::pair<int, int>{}) {
			plan.segments.emplace_back();
			segment_columns.emplace_back();
			continue;
		}
		std::vector<std::pair<int, int>> points;
		for (const auto &[x, y, z] :
				bresenham::bresenham_line(a.x, 0, a.z, b.x, 0, b.z)) {
			(void)y;
			points.emplace_back(x, z);
		}
		std::size_t party_count = 0;
		for (const auto &[x, z] : points) {
			bool party = false;
			int party_top = std::numeric_limits<int>::max();
			std::optional<int> neighbour_top;
			for (int depth = 1; depth <= 2; ++depth) {
				const std::pair candidate{
						x + normal.first * depth, z + normal.second * depth};
				if (context.building_footprints.contains(
							candidate.first, candidate.second) &&
						!own_cells.contains(candidate) &&
						(!party_tops || !party_tops->outbuildings_at(candidate.first,
												candidate.second, element.id, own_walls,
												scale))) {
					party = true;
					if (opens_above && party_tops) {
						const auto top = party_tops->top_at(
								candidate.first, candidate.second, element.id);
						if (top)
							neighbour_top =
									std::max(neighbour_top.value_or(
													 std::numeric_limits<int>::min()),
											*top);
					}
				}
			}
			if (party) {
				if (opens_above && neighbour_top)
					party_top = *neighbour_top;
				plan.add_party_column(x, z, normal.first, normal.second, party_top);
				++party_count;
			}
		}
		std::vector<std::size_t> samples;
		if (points.size() > 24)
			for (std::size_t sample = 0; sample < points.size(); sample += 8)
				samples.push_back(sample);
		else if (!points.empty()) {
			samples = {points.size() / 4, points.size() / 2, points.size() * 3 / 4};
			std::sort(samples.begin(), samples.end());
			samples.erase(std::unique(samples.begin(), samples.end()), samples.end());
		}
		std::array<std::size_t, 4> hits{};
		std::optional<int> road_dist, way_dist;
		std::size_t way_hits = 0;
		for (const auto sample : samples) {
			const auto &[x, z] = points[std::min(sample, points.size() - 1)];
			for (int distance = 1; distance <= setback_max; ++distance) {
				const int px = x + normal.first * distance;
				const int pz = z + normal.second * distance;
				if (context.road_mask.contains(px, pz)) {
					++way_hits;
					way_dist = std::min(way_dist.value_or(distance), distance);
					break;
				}
				if (context.building_footprints.contains(px, pz) &&
						!own_cells.contains({px, pz}))
					break;
			}
			std::optional<int> first;
			int gap = 0;
			std::uint8_t best = 4;
			const int march_end = context.streets ? setback_max + reach : setback_max;
			for (int distance = 1; distance <= march_end; ++distance) {
				const int px = x + normal.first * distance;
				const int pz = z + normal.second * distance;
				if (context.building_footprints.contains(px, pz) &&
						!own_cells.contains({px, pz}))
					break;
				const bool road = context.road_mask.contains(px, pz);
				const bool paved =
						road || (context.streets && context.streets->is_front(px, pz));
				if (paved) {
					if (!first) {
						if (distance > setback_max)
							break;
						first = distance;
					}
					gap = 0;
					best = std::min<std::uint8_t>(
							best, context.streets ? context.streets->rank(px, pz) : 1);
					if (best == 1)
						break;
				} else if (first) {
					if (++gap > gap_max)
						break;
				} else if (distance >= setback_max) {
					break;
				}
			}
			if (first) {
				road_dist = std::min(road_dist.value_or(*first), *first);
				for (std::size_t r = 1; r <= 3; ++r)
					if (best <= r)
						++hits[r];
			}
		}
		const int len = std::max(std::abs(b.x - a.x), std::abs(b.z - a.z));
		const float party_fraction = points.empty()
											 ? 0.0f
											 : static_cast<float>(party_count) /
													   static_cast<float>(points.size());
		const bool party = party_fraction >= 0.5f;
		const auto needed = len < 6 ? std::size_t{1} : (samples.size() + 1) / 2;
		std::uint8_t rank = 0;
		for (std::uint8_t r = 1; r <= 3; ++r)
			if (hits[r] >= needed && road_dist) {
				rank = r;
				break;
			}
		SegmentFacade segment{party ? FacadeClass::Party : FacadeClass::Open,
				rank ? road_dist : std::nullopt, normal,
				{sign(b.x - a.x), sign(b.z - a.z)}, len};
		segment.rank = rank;
		segment.way_dist = way_hits >= needed ? way_dist : std::nullopt;
		plan.segments.push_back(std::move(segment));
		segment_columns.push_back(std::move(points));
	}
	for (std::size_t i = 0; i < plan.segments.size(); ++i) {
		const auto &candidate = plan.segments[i];
		if (!candidate || candidate->facade_class == FacadeClass::Party ||
				!candidate->way_dist)
			continue;
		if (!plan.ridge_front) {
			plan.ridge_front = i;
			continue;
		}
		const auto &best = *plan.segments[*plan.ridge_front];
		if (*candidate->way_dist < *best.way_dist ||
				(*candidate->way_dist == *best.way_dist && candidate->len > best.len))
			plan.ridge_front = i;
	}
	std::unordered_set<std::size_t> door_segments;
	if (context.streets)
		for (std::size_t k = 0; k < element.nodes.size(); ++k) {
			const auto entrance = element.nodes[k].tags.get("entrance");
			if (!entrance || *entrance == "no" || *entrance == "service" ||
					*entrance == "garage" || *entrance == "emergency" ||
					*entrance == "exit" || *entrance == "fire_exit")
				continue;
			for (const auto index : {k ? k - 1 : plan.segments.size(), k})
				if (index < plan.segments.size() && plan.segments[index] &&
						plan.segments[index]->facade_class != FacadeClass::Party)
					door_segments.insert(index);
		}
	const bool reached =
			std::any_of(plan.segments.begin(), plan.segments.end(), [](const auto &s) {
				return s && s->facade_class != FacadeClass::Party && s->rank;
			});
	std::optional<std::uint8_t> best_rank;
	for (std::size_t i = 0; i < plan.segments.size(); ++i) {
		auto &segment = plan.segments[i];
		if (!segment || segment->facade_class == FacadeClass::Party)
			continue;
		const auto rank = reached && door_segments.contains(i) ? 1 : segment->rank;
		if (rank && (!best_rank || rank < *best_rank))
			best_rank = rank;
		segment->rank = rank;
	}
	plan.has_any_street = best_rank.has_value();
	for (auto &segment : plan.segments) {
		if (!segment || segment->facade_class == FacadeClass::Party)
			continue;
		if (best_rank && segment->rank == *best_rank)
			segment->facade_class = FacadeClass::Street;
		else if (segment->facade_class == FacadeClass::Open)
			segment->facade_class = best_rank ? FacadeClass::Rear : FacadeClass::Open;
	}
	for (std::size_t i = 0; i < plan.segments.size(); ++i) {
		const auto &segment = plan.segments[i];
		if (!segment || segment->facade_class == FacadeClass::Party)
			continue;
		for (const auto &[x, z] : segment_columns[i]) {
			if (plan.is_party(x, z))
				continue;
			if (segment->rank)
				plan.add_street_column(x, z);
			if (segment->facade_class == FacadeClass::Street)
				plan.front_columns_.insert({x, z});
		}
	}
	const bool doors_on_street =
			std::any_of(door_segments.begin(), door_segments.end(), [&](std::size_t i) {
				return i < plan.segments.size() && plan.segments[i] &&
					   plan.segments[i]->facade_class == FacadeClass::Street;
			});
	for (std::size_t i = 0; i < plan.segments.size(); ++i) {
		if (!plan.segments[i] || plan.segments[i]->facade_class != FacadeClass::Street)
			continue;
		if (doors_on_street && !door_segments.contains(i))
			continue;
		if (!plan.front_segment) {
			plan.front_segment = i;
			continue;
		}
		const auto &current = *plan.segments[i],
				   &best = *plan.segments[*plan.front_segment];
		if (current.road_dist < best.road_dist ||
				(current.road_dist == best.road_dist && current.len > best.len))
			plan.front_segment = i;
	}
	auto corner_segments = plan.segments;
	for (const auto i : door_segments)
		if (i < corner_segments.size() && corner_segments[i] &&
				corner_segments[i]->rank == 0)
			corner_segments[i]->facade_class = FacadeClass::Rear;
	plan.corner =
			detect_corner(element, corner_segments, own_cells, context, scale, inset);
	return plan;
}
}
