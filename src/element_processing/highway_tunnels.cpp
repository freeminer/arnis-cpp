#include "highway_tunnels.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "../bresenham.h"
#include "../ground_decoration.h"
#include "../strict_parse.h"
#include "../water_depth.h"
#include "../world_editor/floor_state.h"
#include "bridges.h"
#include "buildings.h"
#include "highways.h"
#include "public_space.h"
#include "surfaces.h"
#include "tunnel_grade.h"

#include <map>
#include <numeric>

namespace arnis::highways
{

int highway_block_range(const std::string &highway_type,
		const std::unordered_map<std::string, std::string> &tags, double scale);

namespace
{
constexpr int CEIL_OFFSET = 5, COVER_DROP = 7, RAMP_RUN = 3, LAYER_DROP = 7;
constexpr double ROAD_TUNNEL_GRADE = 0.06;
static_assert(COVER_DROP < water_depth::BORE_ROOM);

int min_road_y()
{
	return world_editor::terrain_floor_y() + 2;
}

int terrain_or_ground(const WorldEditor &editor, int x, int z)
{
	if (const auto terrain = editor.terrain_level(x, z))
		return *terrain;
	return editor.get_ground_level(x, z);
}

Block shell_block(int x, int y, int z)
{
	const uint32_t h = static_cast<uint32_t>(x) * 73856093u +
					   static_cast<uint32_t>(y) * 19349663u +
					   static_cast<uint32_t>(z) * 83492791u;
	return h % 100 < 15	  ? CRACKED_STONE_BRICKS
		   : h % 100 < 18 ? MOSSY_STONE_BRICKS
						  : STONE_BRICKS;
}

bool strictly_inside_ring(const ProcessedWay &area, int x, int z)
{
	if (area.nodes.size() < 4)
		return false;
	bool inside = false;
	for (std::size_t i = 1; i < area.nodes.size(); ++i) {
		const auto &a = area.nodes[i - 1];
		const auto &b = area.nodes[i];
		const long double cross = (static_cast<long double>(x) - a.x) * (b.z - a.z) -
								  (static_cast<long double>(z) - a.z) * (b.x - a.x);
		if (cross == 0 && x >= std::min(a.x, b.x) && x <= std::max(a.x, b.x) &&
				z >= std::min(a.z, b.z) && z <= std::max(a.z, b.z))
			return false;
		if ((a.z > z) != (b.z > z)) {
			const long double crossing_x =
					a.x + static_cast<long double>(z - a.z) * (b.x - a.x) / (b.z - a.z);
			if (x < crossing_x)
				inside = !inside;
		}
	}
	return inside;
}

int half_width(const std::string &type, double scale)
{
	double metres = (type == "motorway" || type == "trunk")					   ? 4.0
					: (type == "primary" || type == "secondary")			   ? 3.0
					: (type == "footway" || type == "path" || type == "steps") ? 1.0
																			   : 2.0;
	return std::max(1, static_cast<int>(std::round(metres * scale)));
}

int highway_half_width(const ProcessedWay &way, double scale)
{
	return highway_block_range(way.tags.get("highway"), way.tags, scale);
}

int layer_extra(const ProcessedWay &way)
{
	const int layer = way.tags.find("layer") != way.tags.end()
							  ? strict_parse::i32(way.tags.at("layer")).value_or(0)
							  : 0;
	return std::clamp(-(static_cast<int64_t>(layer) + 1), int64_t{0}, int64_t{8}) *
		   LAYER_DROP;
}

bool pedestrian_way(const ProcessedWay &way)
{
	const auto type = way.tags.get("highway");
	if (type == "footway" || type == "pedestrian" || type == "steps")
		return true;
	if (auto footway = way.tags.find("footway"); footway != way.tags.end())
		return footway->second != "no";
	return false;
}

std::vector<std::pair<int, int>> way_centerline(const ProcessedWay &way)
{
	std::vector<std::pair<int, int>> points;
	for (size_t i = 1; i < way.nodes.size(); ++i)
		for (auto [x, y, z] : bresenham_line(way.nodes[i - 1].x, 0, way.nodes[i - 1].z,
					 way.nodes[i].x, 0, way.nodes[i].z))
			if (points.empty() || points.back() != std::pair{x, z})
				points.emplace_back(x, z);
	return points;
}

size_t way_bresenham_len(const ProcessedWay &way)
{
	size_t length = 1;
	for (size_t i = 1; i < way.nodes.size(); ++i) {
		const auto dx = static_cast<size_t>(
				std::abs(static_cast<int64_t>(way.nodes[i].x) - way.nodes[i - 1].x));
		const auto dz = static_cast<size_t>(
				std::abs(static_cast<int64_t>(way.nodes[i].z) - way.nodes[i - 1].z));
		length += std::max(dx, dz);
	}
	return length;
}

int footprint_min_terrain(
		const WorldEditor &editor, int x, int z, int radius, int fallback)
{
	int minimum = fallback;
	for (int dx = -radius; dx <= radius; ++dx)
		for (int dz = -radius; dz <= radius; ++dz)
			minimum = std::min(
					minimum, editor.terrain_level(x + dx, z + dz).value_or(fallback));
	return minimum;
}

std::pair<std::vector<int>, std::vector<int>> tunnel_cover_profile(
		const WorldEditor &editor, const std::vector<std::pair<int, int>> &points,
		int wall_offset)
{
	std::vector<int> terrain;
	std::vector<int> cover;
	terrain.reserve(points.size());
	cover.reserve(points.size());
	for (const auto &[x, z] : points)
		terrain.push_back(terrain_or_ground(editor, x, z));
	for (std::size_t i = 0; i < points.size(); ++i)
		cover.push_back(footprint_min_terrain(
				editor, points[i].first, points[i].second, wall_offset, terrain[i]));
	return {std::move(terrain), std::move(cover)};
}

std::vector<PortalFace> portal_faces(const std::vector<std::pair<int, int>> &points,
		const TunnelInternalEndpoints &internal)
{
	std::vector<PortalFace> faces;
	if (points.size() < 2)
		return faces;
	auto face = [&faces](const auto &at, const auto &inner) {
		faces.push_back({at, {(at.first - inner.first > 0) - (at.first - inner.first < 0),
									 (at.second - inner.second > 0) -
											 (at.second - inner.second < 0)}});
	};
	if (!internal.contains(points.front()))
		face(points.front(), points[1]);
	if (!internal.contains(points.back()))
		face(points.back(), points[points.size() - 2]);
	return faces;
}

bool beyond_portal(const std::vector<PortalFace> &faces, int x, int z)
{
	for (const auto &face : faces)
		if ((x - face.at.first) * face.out.first +
						(z - face.at.second) * face.out.second >
				0)
			return true;
	return false;
}

std::vector<PortalFace> faces_near(const std::vector<PortalFace> &faces,
		const std::vector<std::pair<int, int>> &points, std::size_t i, int wall)
{
	if (points.empty())
		return {};
	const auto last = points.size() - 1;
	const auto reach = static_cast<std::size_t>(2 * wall + 2);
	std::vector<PortalFace> nearby;
	nearby.reserve(faces.size());
	for (const auto &face : faces) {
		if (face.at == points.front() && i > reach)
			continue;
		if (face.at == points.back() && last - i > reach)
			continue;
		nearby.push_back(face);
	}
	return nearby;
}

bool tunnel_bore_fits_impl(
		const WorldEditor &editor, const ProcessedWay &way, double scale)
{
	// Match the Rust preflight contract: malformed/non-highway ways must not
	// inherit the default road width and accidentally qualify for a tunnel bore.
	if (!way.tags.contains("highway") || way.nodes.size() < 2)
		return false;
	const auto points = way_centerline(way);
	if (points.size() < 2)
		return false;
	const int wall = highway_block_range(way.tags.get("highway"), way.tags, scale) + 1;
	const auto [terrain, cover] = tunnel_cover_profile(editor, points, wall);
	(void)terrain;
	return std::any_of(cover.begin(), cover.end(),
			[](int y) { return y - min_road_y() >= CEIL_OFFSET + 1; });
}

using TunnelEnd = std::pair<std::size_t, std::size_t>;
using RoadBores = std::unordered_map<std::uint64_t, TunnelRoadBore>;

std::size_t node_step(const ProcessedNode &a, const ProcessedNode &b)
{
	const auto abs_diff = [](int x, int y) {
		const auto delta = static_cast<std::int64_t>(x) - y;
		return static_cast<std::uint64_t>(delta < 0 ? -delta : delta);
	};
	return static_cast<std::size_t>(std::max(abs_diff(a.x, b.x), abs_diff(a.z, b.z)));
}

RoadBores plan_road_tunnels(const std::vector<ProcessedElement> &elements,
		const WorldEditor &editor, const TunnelInternalEndpoints &internal,
		const TunnelPortalMap &portals, double scale, const ::XZBBox *area)
{
	std::vector<const ProcessedWay *> ways;
	for (const auto &element : elements)
		if (element.is_way() && renders_as_highway_tunnel(element.as_way()) &&
				tunnel_bore_fits_impl(editor, element.as_way(), scale))
			ways.push_back(&element.as_way());
	if (ways.empty())
		return {};

	std::vector<std::vector<std::pair<int, int>>> cells;
	cells.reserve(ways.size());
	for (const auto *way : ways)
		cells.push_back(way_centerline(*way));
	std::unordered_map<std::uint64_t, std::vector<TunnelEnd>> ending;
	std::unordered_set<std::uint64_t> through;
	for (std::size_t w = 0; w < ways.size(); ++w) {
		const auto &nodes = ways[w]->nodes;
		const std::size_t last = nodes.size() - 1;
		for (std::size_t k = 0; k < nodes.size(); ++k) {
			if (k == 0 || k == last)
				ending[nodes[k].id].emplace_back(w, k == last ? 1 : 0);
			else
				through.insert(nodes[k].id);
		}
	}
	auto heading = [&](std::size_t w, std::size_t e) {
		const auto &c = cells[w];
		const std::size_t reach = std::min<std::size_t>(6, c.size() - 1);
		const auto from = e == 0 ? c.front() : c.back();
		const auto to = e == 0 ? c[reach] : c[c.size() - 1 - reach];
		return std::pair<double, double>{
				double(to.first - from.first), double(to.second - from.second)};
	};
	std::map<TunnelEnd, TunnelEnd> paired;
	for (const auto &[node, ends] : ending) {
		if (through.contains(node) || ends.size() < 2)
			continue;
		std::optional<std::tuple<double, std::uint64_t, TunnelEnd, TunnelEnd>> best;
		for (std::size_t k = 0; k < ends.size(); ++k)
			for (std::size_t j = k + 1; j < ends.size(); ++j) {
				const auto p = ends[k], q = ends[j];
				if (p.first == q.first)
					continue;
				const auto a = heading(p.first, p.second), b = heading(q.first, q.second);
				const double bend =
						180.0 -
						std::abs(std::atan2(a.first * b.second - a.second * b.first,
								a.first * b.first + a.second * b.second)) *
								180.0 / std::acos(-1.0);
				const auto key = std::tuple{
						bend, std::min(ways[p.first]->id, ways[q.first]->id), p, q};
				if (!best || key < *best)
					best = key;
			}
		if (best && (ends.size() == 2 || std::get<0>(*best) <= 60.0)) {
			const auto p = std::get<2>(*best), q = std::get<3>(*best);
			paired[p] = q;
			paired[q] = p;
		}
	}
	const auto runs = tunnel_grade::chains(
			ways.size(), [&](std::size_t w, std::size_t e) -> std::optional<TunnelEnd> {
				auto it = paired.find({w, e});
				return it == paired.end() ? std::nullopt
										  : std::optional<TunnelEnd>(it->second);
			});
	std::vector<std::pair<std::size_t, std::uint64_t>> sizes;
	std::vector<std::vector<std::uint64_t>> run_nodes;
	for (const auto &run : runs) {
		std::size_t count = 0;
		std::uint64_t least = std::numeric_limits<std::uint64_t>::max();
		std::vector<std::uint64_t> ids;
		for (const auto &[w, reverse] : run) {
			(void)reverse;
			count += cells[w].size();
			least = std::min(least, ways[w]->id);
			for (const auto &node : ways[w]->nodes)
				ids.push_back(node.id);
		}
		sizes.emplace_back(count, least);
		run_nodes.push_back(std::move(ids));
	}
	std::vector<int> wall_off;
	wall_off.reserve(ways.size());
	for (const auto *way : ways)
		wall_off.push_back(
				highway_block_range(way->tags.get("highway"), way->tags, scale) + 1);

	std::unordered_set<std::uint64_t> end_ids;
	for (const auto *way : ways) {
		end_ids.insert(way->nodes.front().id);
		end_ids.insert(way->nodes.back().id);
	}
	std::unordered_map<std::uint64_t, std::unordered_set<std::uint64_t>> meeting;
	std::unordered_set<std::uint64_t> building_nodes;
	auto collect_meetings = [&](const ProcessedWay &way) {
		for (const auto &node : way.nodes)
			if (end_ids.contains(node.id)) {
				meeting[node.id].insert(way.id);
				if (way.tags.contains("building") && way.tags.get("building") != "no" &&
						!buildings::is_underground_building(way.tags))
					building_nodes.insert(node.id);
			}
	};
	for (const auto &element : elements) {
		if (element.is_way())
			collect_meetings(element.as_way());
		else if (element.is_relation())
			for (const auto &member : element.as_relation().members)
				if (member.way)
					collect_meetings(*member.way);
	}
	auto leads_on = [&](const ProcessedNode &node) {
		const auto found = meeting.find(node.id);
		const auto entrance = node.tags.find("entrance");
		return (found != meeting.end() && found->second.size() > 1) ||
			   (entrance != node.tags.end() && entrance->second != "emergency");
	};

	const int floor = min_road_y();
	std::unordered_map<std::uint64_t, int> solved;
	tunnel_grade::Beside beside;
	RoadBores output;
	for (const std::size_t r : tunnel_grade::planning_order(sizes, run_nodes)) {
		const auto &run = runs[r];
		std::vector<std::pair<int, int>> path;
		std::vector<std::size_t> owner;
		struct Piece
		{
			std::size_t way, start;
			bool reverse;
		};
		std::vector<Piece> pieces;
		for (const auto &[w, reverse] : run) {
			auto own = cells[w];
			if (reverse)
				std::reverse(own.begin(), own.end());
			const std::size_t skip =
					!path.empty() && !own.empty() && path.back() == own.front();
			pieces.push_back({w, path.size() - skip, reverse});
			path.insert(path.end(), own.begin() + skip, own.end());
			owner.resize(path.size(), w);
		}
		const std::size_t n = path.size();
		if (n < 2)
			continue;
		auto at = [&](const Piece &piece, std::size_t j) {
			return piece.reverse ? piece.start + cells[piece.way].size() - 1 - j
								 : piece.start + j;
		};
		std::vector<int> cover_drop(n), terrain(n), cover(n);
		std::vector<std::optional<int>> bed(n);
		for (std::size_t i = 0; i < n; ++i) {
			const auto *way = ways[owner[i]];
			cover_drop[i] = COVER_DROP + layer_extra(*way);
			const auto [x, z] = path[i];
			terrain[i] = terrain_or_ground(editor, x, z);
			cover[i] =
					footprint_min_terrain(editor, x, z, wall_off[owner[i]], terrain[i]);
			if (auto b = editor.lowest_carved_bed(x, z, wall_off[owner[i]]);
					b && *b < cover[i])
				bed[i] = *b;
		}
		std::vector<double> ceiling(n), top(n);
		for (std::size_t i = 0; i < n; ++i) {
			ceiling[i] = double(bed[i].value_or(cover[i]) - cover_drop[i]);
			top[i] = double(bed[i] ? ceiling[i] : terrain[i]);
		}
		const std::array<bool, 2> portal{
				!internal.contains(path.front()), !internal.contains(path.back())};
		std::vector<std::optional<int>> pins(n);
		for (const auto &[i, open] : {std::pair<std::size_t, bool>{0, portal[0]},
					 std::pair<std::size_t, bool>{n - 1, portal[1]}})
			if (open)
				pins[i] = std::max(terrain[i] - portals.drop_at(path[i]), floor);
		std::vector<std::pair<std::size_t, int>> held;
		for (const auto &piece : pieces) {
			const auto &way = *ways[piece.way];
			std::size_t j = 0;
			for (std::size_t k = 0; k < way.nodes.size(); ++k) {
				if (k > 0) {
					const auto &a = way.nodes[k - 1];
					const auto &b = way.nodes[k];
					j += node_step(a, b);
				}
				if (auto it = solved.find(way.nodes[k].id); it != solved.end()) {
					const auto i = at(piece, std::min(j, cells[piece.way].size() - 1));
					pins[i] = it->second;
					held.emplace_back(i, it->second);
				}
			}
		}
		auto endpoint_node = [&](std::size_t end) -> const ProcessedNode & {
			const Piece &piece = end == 0 ? pieces.front() : pieces.back();
			const auto &nodes = ways[piece.way]->nodes;
			const bool choose_last = (end == 0) == piece.reverse;
			return choose_last ? nodes.back() : nodes.front();
		};
		for (std::size_t e = 0; e < 2; ++e) {
			const std::size_t i = e == 0 ? 0 : n - 1;
			if (!portal[e] || leads_on(endpoint_node(e)) ||
					std::any_of(held.begin(), held.end(),
							[&](const auto &h) { return h.first == i; }))
				continue;
			std::optional<int> ramp;
			for (const auto &[j, level] : held) {
				const int candidate =
						level +
						static_cast<int>(std::max(i, j) - std::min(i, j)) / RAMP_RUN;
				if (!ramp || candidate < *ramp)
					ramp = candidate;
			}
			if (pins[i] && ramp)
				pins[i] = std::min(*pins[i], *ramp);
		}
		tunnel_grade::pin_area_edges(pins, path, area,
				[&](std::size_t i) { return std::max(cover[i] - cover_drop[i], floor); });
		const int depth = *std::max_element(cover_drop.begin(), cover_drop.end());
		const auto bore = tunnel_grade::Bore::make(
				n, depth, ROAD_TUNNEL_GRADE, 1.0 / RAMP_RUN, floor);
		std::vector<std::optional<double>> fixed;
		fixed.reserve(n);
		for (const auto &pin : pins)
			fixed.push_back(pin ? std::optional<double>(*pin) : std::nullopt);
		auto target = tunnel_grade::grade_line(ceiling, top, fixed, portal, bore);
		const int reach =
				2 * std::accumulate(run.begin(), run.end(), 1,
							[&](int max_wall, const auto &piece) {
								return std::max(max_wall, wall_off[piece.first]);
							});
		const auto shared = beside.pins(path, target, reach, portal);
		if (std::any_of(shared.begin(), shared.end(),
					[](const auto &p) { return p.has_value(); })) {
			for (std::size_t i = 0; i < n; ++i)
				if (!fixed[i] && shared[i])
					fixed[i] = shared[i];
			target = tunnel_grade::grade_line(ceiling, top, fixed, portal, bore);
		}
		std::vector<int> road_y(n);
		for (std::size_t i = 0; i < n; ++i)
			road_y[i] = std::max(
					floor, std::min(terrain[i], static_cast<int>(std::round(target[i]))));
		tunnel_grade::walkable(road_y, pins, 1);
		std::vector<bool> bare(n);
		for (std::size_t i = 0; i < n; ++i)
			bare[i] = cover[i] - road_y[i] < CEIL_OFFSET + 1;
		const auto open =
				tunnel_grade::portal_cuttings(bare, portal, tunnel_grade::CUTTING_GAP);
		std::vector<double> levels;
		levels.reserve(n);
		for (int level : road_y)
			levels.push_back(level);
		beside.add(path, levels);
		for (const auto &piece : pieces) {
			const auto &way = *ways[piece.way];
			std::size_t j = 0;
			for (std::size_t k = 0; k < way.nodes.size(); ++k) {
				if (k > 0) {
					const auto &a = way.nodes[k - 1];
					const auto &b = way.nodes[k];
					j += node_step(a, b);
				}
				solved[way.nodes[k].id] =
						road_y[at(piece, std::min(j, cells[piece.way].size() - 1))];
			}
			const auto len = cells[piece.way].size();
			TunnelRoadBore result;
			result.building = {building_nodes.contains(way.nodes.front().id),
					building_nodes.contains(way.nodes.back().id)};
			result.road_y.reserve(len);
			result.shut.reserve(len);
			for (std::size_t j = 0; j < len; ++j) {
				const auto i = at(piece, j);
				result.road_y.push_back(road_y[i]);
				result.shut.push_back(bare[i] && !open[i]);
			}
			output[way.id] = std::move(result);
		}
	}
	return output;
}

}

bool tunnel_bore_fits(const WorldEditor &editor, const ProcessedWay &way, double scale)
{
	return tunnel_bore_fits_impl(editor, way, scale);
}

void TunnelApproach::push(ApproachClaim claim)
{
	for (auto &slot : claims)
		if (!slot) {
			slot = claim;
			return;
		}
}

int TunnelApproach::offset(int distance_from_start) const
{
	int drop = 0;
	for (const auto &claim : claims)
		if (claim) {
			const int distance = std::abs(distance_from_start - claim->anchor);
			drop = std::max(
					drop, std::min(claim->drop - distance / std::max(1, claim->run),
								  claim->span - distance));
		}
	return -std::max(0, drop);
}

std::optional<TunnelApproach> TunnelPortalMap::approach(std::uint64_t way_id) const
{
	if (auto it = ways_.find(way_id); it != ways_.end())
		return it->second;
	return std::nullopt;
}

int TunnelPortalMap::drop_at(const std::pair<int, int> &point) const
{
	if (auto it = nodes_.find(point); it != nodes_.end())
		return it->second;
	return 0;
}

const TunnelRoadBore *TunnelPortalMap::bore(std::uint64_t way_id) const
{
	if (auto it = bores_.find(way_id); it != bores_.end())
		return &it->second;
	return nullptr;
}

void TunnelPortalMap::plan_bores(const std::vector<ProcessedElement> &elements,
		const WorldEditor &editor, const TunnelInternalEndpoints &internal, double scale,
		const ::XZBBox *area)
{
	bores_ = plan_road_tunnels(elements, editor, internal, *this, scale, area);
}

bool renders_as_highway_tunnel(const ProcessedWay &way)
{
	if (!way.tags.contains("highway") || way.nodes.size() < 2 ||
			way.tags.get("tunnel") != "yes")
		return false;
	if (way.tags.get("indoor") == "yes" || way.tags.get("area") == "yes")
		return false;
	if (below_street_level(way.tags))
		return false;
	const auto type = way.tags.get("highway");
	return type != "street_lamp" && type != "crossing" && type != "bus_stop" &&
		   type != "proposed" && type != "construction" && type != "razed";
}

TunnelInternalEndpoints collect_tunnel_internal_endpoints(
		const std::vector<ProcessedElement> &elements, const XZBBox &xzbbox)
{
	// A branch may join another tunnel in its middle, not just at either end.
	// Rust also keeps clipped endpoints underground: the bore continues beyond
	// the generated bbox and must not ramp back to the surface at its edge.
	std::unordered_map<std::pair<int, int>, std::uint64_t, TunnelPointHash> owner;
	TunnelInternalEndpoints shared;
	std::unordered_map<std::uint64_t, std::vector<const ProcessedNode *>> driveways;
	std::vector<const ProcessedWay *> garages;
	for (const auto &e : elements) {
		if (!e.is_way())
			continue;
		const auto &w = e.as_way();
		if (!renders_as_highway_tunnel(w)) {
			if (w.tags.get("parking") == "underground" && w.nodes.size() >= 4 &&
					w.nodes.front().id == w.nodes.back().id)
				garages.push_back(&w);
			if (w.tags.get("highway") == "service" && w.nodes.size() >= 2) {
				const auto *a = &w.nodes.front();
				const auto *b = &w.nodes.back();
				for (const auto &[entry, end] : {std::pair{a, b}, std::pair{b, a}}) {
					if (!end->tags.contains("entrance") &&
							end->tags.get("amenity") != "parking_entrance")
						driveways[entry->id].push_back(end);
				}
			}
			continue;
		}
		for (const auto &node : w.nodes) {
			const auto point = std::pair{node.x, node.z};
			auto [it, inserted] = owner.emplace(point, w.id);
			if (!inserted && it->second != w.id)
				shared.insert(point);
		}
	}

	// Underground garage driveways end inside the mapped garage outline. Keep
	// those ends at tunnel depth so the ramp does not cut through its roof.
	TunnelInternalEndpoints parking_ends;
	if (!driveways.empty()) {
		for (const auto *garage : garages) {
			bool has_driveway = false;
			for (const auto &node : garage->nodes) {
				const auto found = driveways.find(node.id);
				if (found == driveways.end())
					continue;
				has_driveway = true;
				for (const auto *end : found->second)
					if (strictly_inside_ring(*garage, end->x, end->z))
						parking_ends.emplace(end->x, end->z);
			}
			if (!has_driveway)
				continue;
		}
	}
	// A surface highway continuing from the driveway takes precedence over the
	// garage endpoint, matching the Rust planner's public-network rule.
	if (!parking_ends.empty()) {
		for (const auto &e : elements) {
			if (!e.is_way() || !e.as_way().tags.contains("highway"))
				continue;
			for (const auto &node : e.as_way().nodes)
				parking_ends.erase({node.x, node.z});
		}
	}
	TunnelInternalEndpoints result;
	for (const auto &e : elements) {
		if (!e.is_way() || !renders_as_highway_tunnel(e.as_way()))
			continue;
		const auto &w = e.as_way();
		for (const auto *node : {&w.nodes.front(), &w.nodes.back()}) {
			const auto point = std::pair{node->x, node->z};
			const bool at_edge =
					node->x <= xzbbox.min_x() + 1 || node->x >= xzbbox.max_x() - 1 ||
					node->z <= xzbbox.min_z() + 1 || node->z >= xzbbox.max_z() - 1;
			if (at_edge || shared.contains(point))
				result.insert(point);
		}
	}
	result.insert(parking_ends.begin(), parking_ends.end());
	return result;
}

TunnelPortalMap collect_tunnel_portals(const std::vector<ProcessedElement> &elements,
		const WorldEditor &editor, const bridges::BridgeStructureMap &bridges,
		const TunnelInternalEndpoints &internal, double scale)
{
	std::vector<const ProcessedWay *> tunnels;
	std::vector<const ProcessedWay *> surface;
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (!way.tags.contains("highway") || way.nodes.size() < 2)
			continue;
		if (renders_as_highway_tunnel(way)) {
			if (tunnel_bore_fits_impl(editor, way, scale))
				tunnels.push_back(&way);
		} else if (surface_highway_type(way)) {
			surface.push_back(&way);
		}
	}
	TunnelPortalMap portals;
	if (tunnels.empty())
		return portals;

	TunnelInternalEndpoints portal_nodes;
	for (const auto *way : tunnels)
		for (const auto *node : {&way->nodes.front(), &way->nodes.back()}) {
			const std::pair point{node->x, node->z};
			if (!internal.contains(point))
				portal_nodes.insert(point);
		}
	portals.open_ends_ = portal_nodes;

	std::unordered_map<std::pair<int, int>, std::vector<size_t>, TunnelPointHash> ends;
	for (size_t i = 0; i < surface.size(); ++i)
		for (const auto *node : {&surface[i]->nodes.front(), &surface[i]->nodes.back()})
			ends[{node->x, node->z}].push_back(i);

	for (const auto *tunnel : tunnels) {
		const int wanted = COVER_DROP + layer_extra(*tunnel);
		const bool tunnel_pedestrian = pedestrian_way(*tunnel);
		for (const auto *node : {&tunnel->nodes.front(), &tunnel->nodes.back()}) {
			const std::pair portal{node->x, node->z};
			if (internal.contains(portal) || portals.nodes_.contains(portal))
				continue;
			const int portal_ground =
					terrain_or_ground(editor, portal.first, portal.second);
			const int headroom = portal_ground - min_road_y();
			const int wanted_here = std::min(wanted, headroom);
			if (wanted_here <= 0)
				continue;

			const int budget = wanted_here * RAMP_RUN;
			std::unordered_set<std::uint64_t> taken;
			using ChainCell = std::tuple<size_t, bool, int>;
			std::vector<std::vector<ChainCell>> branches;
			auto eligible_at = [&](const std::pair<int, int> &at) {
				std::vector<size_t> eligible;
				auto found = ends.find(at);
				if (found == ends.end())
					return eligible;
				for (const size_t index : found->second) {
					const auto &candidate = *surface[index];
					if (taken.contains(candidate.id) ||
							bridges::is_bridge_way(candidate) ||
							bridges.lookup_member(candidate.id) ||
							bridges.lookup_ramp(candidate.id) ||
							pedestrian_way(candidate) != tunnel_pedestrian)
						continue;
					if (auto claimed = portals.ways_.find(candidate.id);
							claimed != portals.ways_.end() && claimed->second.full())
						continue;
					eligible.push_back(index);
				}
				return eligible;
			};

			for (const size_t first : eligible_at(portal)) {
				if (taken.contains(surface[first]->id))
					continue;
				std::vector<ChainCell> chain;
				size_t index = first;
				auto at = portal;
				int distance = 0;
				while (true) {
					const auto &candidate = *surface[index];
					const bool at_start = std::pair{candidate.nodes.front().x,
												  candidate.nodes.front().z} == at;
					chain.emplace_back(index, at_start, distance);
					taken.insert(candidate.id);
					distance += static_cast<int>(way_bresenham_len(candidate) - 1);
					const auto &far_n =
							at_start ? candidate.nodes.back() : candidate.nodes.front();
					at = {far_n.x, far_n.z};
					if (distance >= budget || chain.size() >= 8 ||
							portal_nodes.contains(at))
						break;
					const auto next = eligible_at(at);
					if (next.size() != 1)
						break;
					index = next.front();
				}
				branches.push_back(std::move(chain));
			}

			if (branches.empty())
				continue;
			int available = std::numeric_limits<int>::max();
			for (const auto &branch : branches) {
				if (branch.empty()) {
					available = 0;
					break;
				}
				const auto [index, at_start, distance] = branch.back();
				(void)at_start;
				available = std::min(available,
						distance +
								static_cast<int>(way_bresenham_len(*surface[index]) - 1));
			}
			int drop = std::min(wanted_here, available);
			// A bridge's last row reaches beyond its endpoint by half the deck
			// width. A short connector can therefore be entirely on the deck; only
			// the remaining clear length is available for descending to the bore.
			for (const auto &branch : branches) {
				if (branch.empty())
					continue;
				const auto [index, at_start, distance] = branch.back();
				const auto &way = *surface[index];
				const auto &end = at_start ? way.nodes.back() : way.nodes.front();
				const std::pair tip{end.x, end.z};
				const auto landing = bridges.landing_y(tip.first, tip.second);
				if (!landing)
					continue;
				const int branch_distance =
						distance + static_cast<int>(way_bresenham_len(way) - 1);
				const auto junction = ends.find(tip);
				if (junction == ends.end())
					continue;
				for (const auto other_index : junction->second) {
					const auto &deck = *surface[other_index];
					if (!bridges.lookup_member(deck.id))
						continue;
					const auto deck_highway = surface_highway_type(deck);
					if (!deck_highway || !is_carriageway(*deck_highway))
						continue;
					const int deck_half =
							highway_block_range(*deck_highway, deck.tags, scale);
					const int remaining = std::max(0, branch_distance - deck_half);
					drop = std::min(drop, portal_ground - *landing + remaining);
				}
			}
			if (drop <= 0)
				continue;
			const int run = std::clamp(available / drop, 1, RAMP_RUN);
			for (const auto &branch : branches)
				for (const auto &[index, at_start, distance] : branch) {
					const auto &candidate = *surface[index];
					const int last = static_cast<int>(way_bresenham_len(candidate) - 1);
					const int anchor = at_start ? -distance : last + distance;
					int span = drop * run;
					if (distance == 0 && last >= span && run > 1 &&
							candidate.tags.get("highway") == "service" &&
							element_processing::public_space::at_grade(candidate)) {
						const int half =
								highway_block_range("service", candidate.tags, scale);
						int t = 0;
						for (std::size_t k = 1; k + 1 < candidate.nodes.size(); ++k) {
							const auto &a = candidate.nodes[k - 1];
							const auto &node = candidate.nodes[k];
							t += std::max(std::abs(node.x - a.x), std::abs(node.z - a.z));
							const int room = std::abs(t - anchor) - half;
							if (room >= span || room <= drop + half)
								continue;
							const auto junction = ends.find({node.x, node.z});
							if (junction == ends.end())
								continue;
							const bool service_or_track_arm = std::any_of(
									junction->second.begin(), junction->second.end(),
									[&](std::size_t arm_index) {
										const auto &arm = *surface[arm_index];
										const auto type = arm.tags.get("highway");
										return arm.id != candidate.id &&
											   (type == "track" || type == "service") &&
											   element_processing::public_space::at_grade(
													   arm) &&
											   (arm.nodes.front().id == node.id ||
													   arm.nodes.back().id == node.id);
									});
							if (service_or_track_arm)
								span = room;
						}
					}
					portals.ways_[candidate.id].push({anchor, drop, run, span});
				}
			portals.nodes_[portal] = drop;
		}
	}
	return portals;
}

CoordinateBitmap collect_tunnel_footprint(const std::vector<ProcessedElement> &elements,
		const WorldEditor &editor, const TunnelInternalEndpoints &internal,
		const XZBBox &xzbbox, double scale)
{
	CoordinateBitmap result(xzbbox);
	for (const auto &e : elements) {
		if (!e.is_way() || !renders_as_highway_tunnel(e.as_way()))
			continue;
		const auto &way = e.as_way();
		const int wall = highway_half_width(way, scale) + 1;
		const auto points = way_centerline(way);
		if (!tunnel_bore_fits_impl(editor, way, scale))
			continue;
		const auto faces = portal_faces(points, internal);
		for (std::size_t i = 0; i < points.size(); ++i) {
			const auto [x, z] = points[i];
			const auto nearby_faces = faces_near(faces, points, i, wall);
			for (int dx = -wall; dx <= wall; ++dx)
				for (int dz = -wall; dz <= wall; ++dz)
					if (!beyond_portal(nearby_faces, x + dx, z + dz))
						result.set(x + dx, z + dz);
		}
	}
	return result;
}

bool generate_highway_tunnel_shell(WorldEditor &editor, const ProcessedWay &way,
		const Args &args, const TunnelInternalEndpoints &internal,
		const TunnelPortalMap &portals, std::vector<HighwayTunnelCell> &cells)
{
	if (!renders_as_highway_tunnel(way))
		return false;
	const auto pts = way_centerline(way);
	if (pts.size() < 2)
		return false;
	const int hw = highway_half_width(way, args.scale);
	const int wall = hw + 1;
	const auto [terrain, cover] = tunnel_cover_profile(editor, pts, wall);
	const size_t last = pts.size() - 1;
	std::string type = way.tags.get("highway");
	if (type.empty())
		type = "road";
	if (std::none_of(cover.begin(), cover.end(),
				[](int y) { return y - min_road_y() >= CEIL_OFFSET + 1; }))
		return false;
	RoadBores lone;
	const TunnelRoadBore *bore = portals.bore(way.id);
	if (!bore) {
		lone = plan_road_tunnels(
				{ProcessedElement(way)}, editor, internal, portals, args.scale, nullptr);
		if (auto it = lone.find(way.id); it != lone.end())
			bore = &it->second;
	}
	if (!bore || bore->road_y.size() != pts.size() || bore->shut.size() != pts.size())
		return false;
	const auto &road = bore->road_y;
	std::vector<bool> covered(road.size());
	for (std::size_t i = 0; i < road.size(); ++i)
		covered[i] = bore->shut[i] || cover[i] - road[i] >= CEIL_OFFSET + 1;
	const auto portal_faces_all = portal_faces(pts, internal);
	static const std::vector<Block> path_default{DIRT_PATH};
	static const std::vector<Block> pedestrian_default{GRAY_CONCRETE};
	static const std::vector<Block> road_default{GRAY_CONCRETE_POWDER, CYAN_TERRACOTTA};
	const auto &defaults = type == "path" ? path_default
						   : (type == "footway" || type == "pedestrian" ||
									 type == "service" || type == "steps")
								   ? pedestrian_default
								   : road_default;
	auto palette = way.tags.get("highway") == "cycleway" ? surfaces::cycleway_palette(way)
														 : std::span<const Block>{};
	if (palette.empty())
		palette = surfaces::get_blocks_for_surface_way(way, defaults);
	for (size_t i = 0; i < pts.size(); ++i) {
		auto [x, z] = pts[i];
		const auto faces = faces_near(portal_faces_all, pts, i, wall);
		const int ry = road[i], ty = terrain[i];
		const bool cell_covered = covered[i];
		int carve_top = ry + CEIL_OFFSET - 1;
		if (!cell_covered) {
			carve_top = ty;
			const size_t lo = i > static_cast<size_t>(hw) ? i - hw : 0;
			const size_t hi = std::min(last, i + static_cast<size_t>(hw));
			for (size_t j = lo; j <= hi; ++j)
				if (covered[j])
					carve_top = std::min(carve_top, road[j] + CEIL_OFFSET - 1);
		}
		const int top = cell_covered ? ry + CEIL_OFFSET : carve_top;
		for (int dx = -wall; dx <= wall; ++dx) {
			for (int dz = -wall; dz <= wall; ++dz) {
				if (beyond_portal(faces, x + dx, z + dz))
					continue;
				const int column_terrain =
						editor.terrain_level(x + dx, z + dz).value_or(terrain[i]);
				const bool carries_road = std::abs(dx) <= hw && std::abs(dz) <= hw;
				const int column_top =
						bore->shut[i] ? top
						: carries_road
								? std::max(ry - 1, std::min(top, column_terrain - 1))
								: std::min(top, column_terrain - 1);
				if (column_top < ry - 1)
					continue;
				for (int y = ry - 1; y <= column_top; ++y) {
					const bool edge = std::abs(dx) == wall || std::abs(dz) == wall ||
									  (cell_covered && y == ry + CEIL_OFFSET);
					editor.set_block_absolute(
							edge ? shell_block(x + dx, y, z + dz) : STONE_BRICKS, x + dx,
							y, z + dz);
				}
			}
		}
		cells.push_back(HighwayTunnelCell{.x = x,
				.z = z,
				.road_y = ry,
				.half_width = hw,
				.carve_top = carve_top,
				.covered = cell_covered,
				.light = cell_covered && i % 8 == 0,
				.palette = palette,
				.faces = faces});
	}
	return true;
}

std::vector<TunnelLight> carve_highway_tunnel_interior(
		WorldEditor &editor, const std::vector<HighwayTunnelCell> &cells)
{
	const std::vector<Block> carve{STONE_BRICKS, CRACKED_STONE_BRICKS, MOSSY_STONE_BRICKS,
			STONE, WATER, GRAY_CONCRETE_POWDER, CYAN_TERRACOTTA, GRAY_CONCRETE,
			BLACK_CONCRETE, LIGHT_GRAY_CONCRETE, WHITE_CONCRETE, YELLOW_CONCRETE,
			GRASS_BLOCK, DIRT, COARSE_DIRT, PODZOL, MUD, CLAY, SAND, SANDSTONE, GRAVEL,
			ANDESITE, COBBLESTONE, TUFF, DEEPSLATE, SNOW_BLOCK,
			// All seven Rust snow-layer depths are represented by the same Luanti
			// node ID in C++; its `layers` property carries the depth.
			SNOW_LAYER, MOSS_BLOCK, FARMLAND};
	const std::vector<Block> road_wl{AIR, STONE, STONE_BRICKS, CRACKED_STONE_BRICKS,
			MOSSY_STONE_BRICKS, WATER, SEA_LANTERN};
	const auto self_supporting_paving = [](const Block &surface) -> std::optional<Block> {
		if (surface == GRAY_CONCRETE_POWDER)
			return CYAN_TERRACOTTA;
		if (surface == LIGHT_GRAY_CONCRETE_POWDER || surface == GRAVEL)
			return ANDESITE;
		return std::nullopt;
	};
	const auto is_rail = [](const Block &block) {
		static const std::vector<Block> rails = [] {
			std::vector<Block> out{RAIL, POWERED_RAIL, RAIL_NORTH_SOUTH, RAIL_EAST_WEST,
					RAIL_ASCENDING_EAST, RAIL_ASCENDING_WEST, RAIL_ASCENDING_NORTH,
					RAIL_ASCENDING_SOUTH, RAIL_NORTH_EAST, RAIL_NORTH_WEST,
					RAIL_SOUTH_EAST, RAIL_SOUTH_WEST, ADV_RAIL_NORTH_SOUTH,
					ADV_RAIL_EAST_WEST, ADV_RAIL_DIAGONAL_NE_SW, ADV_RAIL_DIAGONAL_NW_SE,
					ADV_RAIL_STRAIGHT_0, ADV_RAIL_STRAIGHT_30, ADV_RAIL_STRAIGHT_45,
					ADV_RAIL_STRAIGHT_60, ADV_RAIL_CURVE_0, ADV_RAIL_CURVE_30,
					ADV_RAIL_CURVE_45, ADV_RAIL_CURVE_60, ADV_RAIL_SLOPE_UP,
					ADV_RAIL_SLOPE_DOWN};
			out.insert(out.end(), ADV_RAIL_SWITCH_LEFT_STRAIGHT.begin(),
					ADV_RAIL_SWITCH_LEFT_STRAIGHT.end());
			out.insert(out.end(), ADV_RAIL_SWITCH_RIGHT_STRAIGHT.begin(),
					ADV_RAIL_SWITCH_RIGHT_STRAIGHT.end());
			out.insert(out.end(), ADV_RAIL_Y_TURNOUT.begin(), ADV_RAIL_Y_TURNOUT.end());
			out.insert(out.end(), ADV_RAIL_THREE_WAY_STRAIGHT.begin(),
					ADV_RAIL_THREE_WAY_STRAIGHT.end());
			out.insert(out.end(), ADV_RAIL_PERP_CROSSING.begin(),
					ADV_RAIL_PERP_CROSSING.end());
			out.insert(out.end(), ADV_RAIL_90_PLUS_CROSSING.begin(),
					ADV_RAIL_90_PLUS_CROSSING.end());
			out.insert(out.end(), ADV_RAIL_DIAGONAL_CROSSING.begin(),
					ADV_RAIL_DIAGONAL_CROSSING.end());
			out.insert(out.end(), ADV_RAIL_GENTLE_SLOPE.begin(),
					ADV_RAIL_GENTLE_SLOPE.end());
			out.insert(out.end(), ADV_RAIL_DIAGONAL_SLOPE.begin(),
					ADV_RAIL_DIAGONAL_SLOPE.end());
			return out;
		}();
		return std::find(rails.begin(), rails.end(), block) != rails.end();
	};
	std::vector<std::tuple<int, int, int>> preserved_tracks;
	for (const auto &c : cells) {
		for (int dx = -c.half_width; dx <= c.half_width; ++dx)
			for (int dz = -c.half_width; dz <= c.half_width; ++dz)
				if (!beyond_portal(c.faces, c.x + dx, c.z + dz)) {
					const int x = c.x + dx, z = c.z + dz;
					const int top = c.covered
											? c.carve_top
											: std::min(c.carve_top,
													  editor.terrain_level(x, z).value_or(
															  c.carve_top));
					for (int y = c.road_y + 1; y <= top; ++y)
						editor.set_block_absolute(AIR, x, y, z, carve, std::nullopt);
					// Preserve exposed road paving where the bore opened the support column.
					if (!editor.block_exists_absolute(x, top, z)) {
						const auto above = editor.get_block_absolute(x, top + 1, z);
						if (top >= c.road_y + 4 && above && is_rail(*above)) {
							preserved_tracks.emplace_back(x, top, z);
							continue;
						}
						if (above && ground_decoration::is_undergrowth(*above)) {
							editor.set_block_absolute(AIR, x, top + 1, z, std::nullopt,
									std::vector<Block>{});
							editor.set_block_absolute(AIR, x, top + 2, z,
									std::vector<Block>(
											ground_decoration::stacked_plant_parts()),
									std::nullopt);
						} else if (above && top > c.road_y) {
							if (const auto solid = self_supporting_paving(*above))
								editor.set_block_absolute(*solid, x, top + 1, z,
										std::nullopt, std::vector<Block>{*above});
						}
					}
				}
	}
	for (const auto &c : cells)
		for (int dx = -c.half_width; dx <= c.half_width; ++dx)
			for (int dz = -c.half_width; dz <= c.half_width; ++dz)
				if (!beyond_portal(c.faces, c.x + dx, c.z + dz)) {
					const int x = c.x + dx, z = c.z + dz;
					Block surf = surfaces::semirandom_surface(x, z, c.palette);
					if (const auto solid = self_supporting_paving(surf)) {
						const auto below = editor.get_block_absolute(x, c.road_y - 1, z);
						if (!below || *below == AIR || *below == WATER || *below == LIGHT)
							surf = *solid;
					}
					editor.set_block_absolute(
							surf, x, c.road_y, z, road_wl, std::nullopt);
				}
	for (const auto &[x, y, z] : preserved_tracks) {
		const auto above = editor.get_block_absolute(x, y + 1, z);
		bool clear_below = true;
		for (int h = y - 3; h <= y; ++h)
			clear_below = clear_below && !editor.block_exists_absolute(x, h, z);
		if (above && is_rail(*above) && clear_below)
			editor.set_block_absolute(ANDESITE, x, y, z);
	}
	std::vector<TunnelLight> lights;
	for (const auto &c : cells)
		if (c.light)
			lights.push_back({c.x, c.z, c.road_y + 3, c.road_y + CEIL_OFFSET + 2});
	return lights;
}

void hang_tunnel_lights(WorldEditor &editor, const std::vector<TunnelLight> &lights)
{
	const std::optional<std::vector<Block>> lantern{std::vector<Block>{SEA_LANTERN}};
	for (const auto &light : lights) {
		if (!editor.owns(light.x, light.z))
			continue;
		std::optional<int> roof;
		for (int y = light.lo; y <= light.hi; ++y)
			if (editor.block_exists_absolute(light.x, y, light.z)) {
				roof = y;
				break;
			}
		if (roof && !editor.check_for_block_absolute(light.x, *roof, light.z, lantern))
			editor.set_block_absolute(SEA_LANTERN, light.x, *roof - 1, light.z);
	}
}

void light_tunnels(WorldEditor &editor, const std::vector<TunnelLight> &lights,
		bool post_apocalyptic)
{
	if (!post_apocalyptic)
		hang_tunnel_lights(editor, lights);
}
}
