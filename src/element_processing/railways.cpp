#include <vector>
#include <tuple>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <optional>
#include <cmath>
#include <algorithm>
#include <array>
#include <limits>
#include <numeric>
#include <set>

using std::array;
using std::get;
using std::nullopt;
using std::optional;
using std::pair;
using std::string;
using std::tuple;
using std::unordered_map;
using std::vector;

#include "../bresenham.h"
#include "../floodfill_cache.h"
#include "../ground_decoration.h"
#include "../water_depth.h"
#include "../world_editor/floor_state.h"
#include "../world_editor/common.h"
#include "../strict_parse.h"
#include "../../../arnis_adapter.h"
#include "bridge_styles.h"
#include "connected_blocks.h"
#include "bridges.h"
#include "advtrains.h"
#include "highway_tunnels.h"
#include "stations.h"
#include "tunnel_grade.h"
#include "rail_track.h"
#undef stoi
namespace arnis
{

namespace railways
{

const std::size_t CATENARY_MAST_INTERVAL = 16;
const int CATENARY_MAST_OFFSET = 3;
const int CATENARY_WIRE_HEIGHT = 6;
const int RAIL_BRIDGE_FLAT_CLEARANCE = 4;
const int RAIL_BRIDGE_DIP_THRESHOLD = 4;
const std::size_t RAIL_BRIDGE_RAMP_MIN = 8;
const std::size_t RAIL_BRIDGE_RAMP_MAX = 30;
const float RAIL_BRIDGE_RAMP_FRACTION = 0.25f;
const int RAIL_DECK_HALF_WIDTH = 2;
const int RAIL_DECK_GAP_FILL = 4;
constexpr int RAIL_ABUTMENT_MAX_HEIGHT = 3;
const int WALL_RADIUS = 2;
const int AIR_RADIUS = 1;
constexpr int INTERIOR_HEIGHT = RAIL_TUNNEL_INTERIOR_HEIGHT;
const std::size_t LIGHT_INTERVAL = 8;
static_assert(RAIL_TUNNEL_DEPTH + INTERIOR_HEIGHT < water_depth::BORE_ROOM);

static const optional<vector<Block>> &rail_clear_variants()
{
	static const optional<vector<Block>> variants{vector<Block>{OAK_LEAVES, BIRCH_LEAVES,
			SPRUCE_LEAVES, DARK_OAK_LEAVES, JUNGLE_LEAVES, ACACIA_LEAVES, CHERRY_LEAVES,
			MANGROVE_LEAVES, AZALEA_LEAVES, FLOWERING_AZALEA_LEAVES}};
	return variants;
}

const std::unordered_set<std::string> &rail_track_types()
{
	static const std::unordered_set<std::string> types{"rail", "light_rail", "subway",
			"tram", "narrow_gauge", "monorail", "funicular", "miniature", "preserved",
			"disused"};
	return types;
}

Block rail_tunnel_shell_block(int x, int y, int z)
{
	uint32_t h = static_cast<uint32_t>(x) * 73856093u +
				 static_cast<uint32_t>(y) * 19349663u +
				 static_cast<uint32_t>(z) * 83492791u;
	const uint32_t v = h % 100u;
	if (v < 15)
		return CRACKED_STONE_BRICKS;
	if (v < 18)
		return MOSSY_STONE_BRICKS;
	return STONE_BRICKS;
}

using RailPortalFace = highways::PortalFace;

static array<optional<RailPortalFace>, 2> rail_portal_faces(
		const vector<pair<int, int>> &cells, const array<TrackEnd, 2> &ends)
{
	array<optional<RailPortalFace>, 2> faces{};
	if (cells.size() < 2)
		return faces;
	const std::size_t inner_offset =
			std::min<std::size_t>(2 * WALL_RADIUS, cells.size() - 1);
	for (std::size_t e = 0; e < 2; ++e) {
		const std::size_t at_index = e == 0 ? 0 : cells.size() - 1;
		const std::size_t inner_index =
				e == 0 ? inner_offset : cells.size() - 1 - inner_offset;
		const auto at = cells[at_index];
		const auto inner = cells[inner_index];
		if (!ends[e].meets_surface || at == inner)
			continue;
		const auto sign = [](int value) { return (value > 0) - (value < 0); };
		faces[e] = RailPortalFace{
				at, {sign(at.first - inner.first), sign(at.second - inner.second)}};
	}
	return faces;
}

static array<optional<RailPortalFace>, 2> rail_faces_near(
		const array<optional<RailPortalFace>, 2> &faces, std::size_t i, std::size_t last)
{
	const std::size_t reach = 2 * WALL_RADIUS + 2;
	return {i <= reach ? faces[0] : nullopt, last - i <= reach ? faces[1] : nullopt};
}

static bool rail_beyond_portal(
		const array<optional<RailPortalFace>, 2> &faces, int x, int z)
{
	for (const auto &face : faces)
		if (face && (x - face->at.first) * face->out.first +
									(z - face->at.second) * face->out.second >
							0)
			return true;
	return false;
}

// --- Helper functions translated from Rust ---

vector<tuple<int, int, int>> smooth_diagonal_rails(
		const vector<tuple<int, int, int>> &points)
{
	vector<tuple<int, int, int>> smoothed;
	smoothed.reserve(points.size() * 2);

	for (size_t i = 0; i < points.size(); ++i) {
		auto current = points[i];
		smoothed.push_back(current);

		if (i + 1 >= points.size())
			continue;

		auto next = points[i + 1];
		int x1 = get<0>(current);
		int y1 = get<1>(current);
		int z1 = get<2>(current);
		int x2 = get<0>(next);
		int z2 = get<2>(next);

		// If points are diagonally adjacent
		if (std::abs(x2 - x1) == 1 && std::abs(z2 - z1) == 1) {
			optional<tuple<int, int, int>> look_ahead =
					(i + 2 < points.size())
							? optional<tuple<int, int, int>>(points[i + 2])
							: nullopt;
			optional<tuple<int, int, int>> look_behind =
					(i > 0) ? optional<tuple<int, int, int>>(points[i - 1]) : nullopt;

			tuple<int, int, int> intermediate;
			if (look_behind) {
				int prev_x = get<0>(*look_behind);
				//int prev_z = get<2>(*look_behind);
				if (prev_x == x1) {
					// Coming from vertical, keep x constant
					intermediate = {x1, y1, z2};
				} else {
					// Coming from horizontal, keep z constant
					intermediate = {x2, y1, z1};
				}
			} else if (look_ahead) {
				int next_x = get<0>(*look_ahead);
				if (next_x == x2) {
					// Going to vertical, keep x constant
					intermediate = {x2, y1, z1};
				} else {
					// Going to horizontal, keep z constant
					intermediate = {x1, y1, z2};
				}
			} else {
				// Default to horizontal first if no context
				intermediate = {x2, y1, z1};
			}

			smoothed.push_back(intermediate);
		}
	}

	return smoothed;
}

Block determine_rail_direction(const pair<int, int> &current,
		const optional<pair<int, int>> &prev, const optional<pair<int, int>> &next)
{
	int x = current.first;
	int z = current.second;

	if (prev && next) {
		int px = prev->first;
		int pz = prev->second;
		int nx = next->first;
		int nz = next->second;

		if (px == nx) {
			return RAIL_NORTH_SOUTH;
		} else if (pz == nz) {
			return RAIL_EAST_WEST;
		} else {
			pair<int, int> from_prev = {px - x, pz - z};
			pair<int, int> to_next = {nx - x, nz - z};

			// East to North or North to East
			if ((from_prev == pair<int, int>{-1, 0} &&
						to_next == pair<int, int>{0, -1}) ||
					(from_prev == pair<int, int>{0, -1} &&
							to_next == pair<int, int>{-1, 0})) {
				return RAIL_NORTH_WEST;
			}
			// West to North or North to West
			if ((from_prev == pair<int, int>{1, 0} && to_next == pair<int, int>{0, -1}) ||
					(from_prev == pair<int, int>{0, -1} &&
							to_next == pair<int, int>{1, 0})) {
				return RAIL_NORTH_EAST;
			}
			// East to South or South to East
			if ((from_prev == pair<int, int>{-1, 0} && to_next == pair<int, int>{0, 1}) ||
					(from_prev == pair<int, int>{0, 1} &&
							to_next == pair<int, int>{-1, 0})) {
				return RAIL_SOUTH_WEST;
			}
			// West to South or South to West
			if ((from_prev == pair<int, int>{1, 0} && to_next == pair<int, int>{0, 1}) ||
					(from_prev == pair<int, int>{0, 1} &&
							to_next == pair<int, int>{1, 0})) {
				return RAIL_SOUTH_EAST;
			}

			if (std::abs(px - x) > std::abs(pz - z)) {
				return RAIL_EAST_WEST;
			} else {
				return RAIL_NORTH_SOUTH;
			}
		}
	} else if (prev || next) {
		pair<int, int> p = prev ? *prev : *next;
		int px = p.first;
		int pz = p.second;

		if (px == x) {
			return RAIL_NORTH_SOUTH;
		} else if (pz == z) {
			return RAIL_EAST_WEST;
		} else {
			return RAIL_NORTH_SOUTH;
		}
	} else {
		return RAIL_NORTH_SOUTH;
	}
}

Block ascending_toward(const pair<int, int> &from, const pair<int, int> &to)
{
	int dx = to.first - from.first;
	int dz = to.second - from.second;
	if (std::abs(dx) >= std::abs(dz)) {
		return dx > 0 ? RAIL_ASCENDING_EAST : RAIL_ASCENDING_WEST;
	}
	return dz < 0 ? RAIL_ASCENDING_NORTH : RAIL_ASCENDING_SOUTH;
}

Block determine_rail_with_slope(const pair<int, int> &current,
		const optional<pair<int, int>> &prev, const optional<pair<int, int>> &next,
		int prev_ground, int current_ground, int next_ground)
{
	if (next_ground > current_ground && next)
		return ascending_toward(current, *next);
	if (prev_ground > current_ground && prev)
		return ascending_toward(current, *prev);
	return determine_rail_direction(current, prev, next);
}

bool catenary_wanted(const ProcessedWay &way);
vector<pair<int, int>> build_connected_centerline(const ProcessedWay &way);

bool is_rail_bridge(const ProcessedWay &way)
{
	if (way.tags.get("indoor") == "yes")
		return false;
	auto it = way.tags.find("bridge");
	return it != way.tags.end() && it->second != "no";
}

bool wants_rail_tunnel(const ProcessedWay &way)
{
	const auto tunnel = way.tags.get("tunnel");
	if (tunnel == "yes")
		return true;
	const bool is_subway =
			way.tags.get("railway") == "subway" || way.tags.get("subway") == "yes";
	return is_subway && tunnel != "no" && !is_rail_bridge(way);
}

bool renders_as_rail_tunnel(const ProcessedWay &way)
{
	const auto railway = way.tags.get("railway");
	return way.nodes.size() >= 2 && rail_track_types().contains(railway) &&
		   way.tags.get("area") != "yes" && wants_rail_tunnel(way);
}

bool is_at_grade_track(const ProcessedWay &way)
{
	const auto railway = way.tags.get("railway");
	return way.nodes.size() >= 2 && rail_track_types().contains(railway) &&
		   way.tags.get("area") != "yes" && !is_rail_bridge(way) &&
		   !wants_rail_tunnel(way);
}

std::optional<TrackLevel> level_in(const ProcessedWay &way, const RailJoins &joins)
{
	return joins.has_laid_levels() ? joins.laid_level(way.id) : track_level(way);
}

std::unordered_map<std::uint64_t, TrackLevel> laid_levels(
		const std::vector<ProcessedElement> &elements, const WorldEditor &editor,
		const cartesian::XZBBox &area, double scale)
{
	std::unordered_map<std::uint64_t, TrackLevel> laid;
	std::vector<const ProcessedWay *> tunnels;
	std::unordered_set<std::uint64_t> open_nodes;
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		const auto level = track_level(way);
		if (!level)
			continue;
		if (*level == TrackLevel::Tunnel) {
			tunnels.push_back(&way);
		} else {
			laid.emplace(way.id, TrackLevel::Surface);
			for (const auto &node : way.nodes)
				open_nodes.insert(node.id);
		}
	}
	const auto connected_runs = [](const std::vector<const ProcessedWay *> &ways) {
		std::vector<std::size_t> parent(ways.size());
		std::iota(parent.begin(), parent.end(), 0);
		const auto find = [&](std::size_t i, auto &&self) -> std::size_t {
			if (parent[i] != i)
				parent[i] = self(parent[i], self);
			return parent[i];
		};
		std::unordered_map<std::uint64_t, std::size_t> first;
		for (std::size_t i = 0; i < ways.size(); ++i)
			for (const auto &node : ways[i]->nodes) {
				const auto [it, inserted] = first.emplace(node.id, i);
				if (inserted)
					continue;
				auto a = find(i, find), b = find(it->second, find);
				if (a != b)
					parent[std::max(a, b)] = std::min(a, b);
			}
		std::unordered_map<std::size_t, std::vector<std::size_t>> grouped;
		for (std::size_t i = 0; i < ways.size(); ++i)
			grouped[find(i, find)].push_back(i);
		std::vector<std::vector<std::size_t>> runs;
		for (auto &[root, run] : grouped) {
			(void)root;
			runs.push_back(std::move(run));
		}
		std::sort(runs.begin(), runs.end());
		return runs;
	};
	const auto bore_fits = [&](const ProcessedWay &way) {
		const int roof = world_editor::min_y() + 1 + INTERIOR_HEIGHT + 1;
		const auto cells = track_cells(way);
		return std::any_of(cells.cells.begin(), cells.cells.end(), [&](const auto &cell) {
			for (int dx = -WALL_RADIUS; dx <= WALL_RADIUS; ++dx)
				for (int dz = -WALL_RADIUS; dz <= WALL_RADIUS; ++dz) {
					const int x = cell.first + dx, z = cell.second + dz;
					const int terrain = editor.terrain_level(x, z).value_or(
							editor.get_ground_level(x, z));
					if (terrain <= roof)
						return false;
				}
			return true;
		});
	};
	const auto mapped_under_ground = [](const ProcessedWay &way) {
		const bool open =
				(way.tags.contains("cutting") && way.tags.get("cutting") != "no") ||
				(way.tags.contains("embankment") && way.tags.get("embankment") != "no");
		const auto depth = stations::depth_key(way.tags);
		return !open && (way.tags.get("tunnel") == "yes" ||
								way.tags.get("location") == "underground" ||
								(depth && *depth < 0));
	};

	std::vector<const ProcessedWay *> cramped;
	for (const auto &run : connected_runs(tunnels)) {
		if (std::any_of(run.begin(), run.end(),
					[&](std::size_t i) { return bore_fits(*tunnels[i]); })) {
			for (const auto i : run)
				laid.emplace(tunnels[i]->id, TrackLevel::Tunnel);
			continue;
		}
		for (const auto i : run) {
			const auto *way = tunnels[i];
			if (mapped_under_ground(*way)) {
				cramped.push_back(way);
			} else {
				laid.emplace(way->id, TrackLevel::Surface);
				for (const auto &node : way->nodes)
					open_nodes.insert(node.id);
			}
		}
	}
	constexpr double UNDERPASS_MAX_M = 256.0;
	for (const auto &run : connected_runs(cramped)) {
		std::unordered_map<std::uint64_t, std::size_t> uses;
		std::vector<std::uint64_t> ends;
		std::set<std::pair<int, int>> cells;
		bool nodes_valid = true;
		for (const auto i : run) {
			const auto *way = cramped[i];
			if (way->nodes.empty()) {
				nodes_valid = false;
				continue;
			}
			for (const auto &node : way->nodes)
				++uses[node.id];
			ends.push_back(way->nodes.front().id);
			ends.push_back(way->nodes.back().id);
			for (const auto &cell : track_cells(*way).cells)
				cells.insert(cell);
		}
		ends.erase(std::remove_if(ends.begin(), ends.end(),
						   [&](std::uint64_t id) { return uses[id] != 1; }),
				ends.end());
		const bool endpoints_open = std::all_of(ends.begin(), ends.end(),
				[&](std::uint64_t id) { return open_nodes.contains(id); });
		const bool inside_area =
				std::all_of(cells.begin(), cells.end(), [&](const auto &cell) {
					return area.contains(cartesian::XZPoint{cell.first, cell.second});
				});
		const bool underpass = nodes_valid && ends.size() >= 2 && endpoints_open &&
							   double(cells.size()) <= UNDERPASS_MAX_M * scale &&
							   inside_area;
		if (underpass)
			for (const auto i : run)
				laid.emplace(cramped[i]->id, TrackLevel::Surface);
	}
	return laid;
}

bool renders_as_rail_bridge(const ProcessedWay &way)
{
	auto it = way.tags.find("railway");
	if (it == way.tags.end() || way.nodes.size() < 2 || !is_rail_bridge(way))
		return false;
	const string &railway_type = it->second;
	const vector<string> skip_types = {
			"proposed", "abandoned", "construction", "razed", "turntable"};
	for (const auto &skip : skip_types) {
		if (railway_type == skip)
			return false;
	}
	return !wants_rail_tunnel(way);
}

CoordinateBitmap collect_at_grade_rail_mask(
		const vector<ProcessedElement> &elements, const XZBBox &xzbbox)
{
	bool has_catenary = false;
	for (const auto &element : elements)
		if (element.is_way() && catenary_wanted(element.as_way())) {
			has_catenary = true;
			break;
		}
	if (!has_catenary)
		return CoordinateBitmap::new_empty();
	CoordinateBitmap mask(xzbbox);
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (way.nodes.size() < 2 || way.tags.get("railway") != "rail" ||
				is_rail_bridge(way) || way.tags.get("tunnel") == "yes" ||
				way.tags.get("subway") == "yes" || way.tags.get("railway") == "subway")
			continue;
		for (const auto &[x, z] : build_connected_centerline(way))
			mask.set(x, z);
	}
	return mask;
}

bool catenary_wanted(const ProcessedWay &way)
{
	if (way.tags.get("railway") != "rail")
		return false;
	const auto electrified = way.tags.get("electrified");
	if (electrified == "contact_line")
		return true;
	return electrified == "yes" &&
		   (way.tags.get("usage") == "main" || way.tags.get("usage") == "branch");
}

vector<pair<int, int>> build_smoothed_centerline(const ProcessedWay &way)
{
	vector<pair<int, int>> out;
	for (size_t i = 1; i < way.nodes.size(); ++i) {
		auto line = smooth_diagonal_rails(bresenham_line(way.nodes[i - 1].x, 0,
				way.nodes[i - 1].z, way.nodes[i].x, 0, way.nodes[i].z));
		for (const auto &[x, y, z] : line)
			if (out.empty() || out.back() != pair<int, int>{x, z})
				out.emplace_back(x, z);
	}
	return out;
}

CoordinateBitmap collect_rail_bed(
		const vector<ProcessedElement> &elements, const XZBBox &xzbbox, int reach)
{
	CoordinateBitmap bed(xzbbox);
	if (reach < 0)
		return bed;
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (!is_at_grade_track(way))
			continue;
		for (const auto &[x, z] : build_smoothed_centerline(way))
			for (int dx = -reach; dx <= reach; ++dx)
				for (int dz = -reach; dz <= reach; ++dz)
					bed.set(x + dx, z + dz);
	}
	return bed;
}

vector<int> rail_bridge_profile(
		const vector<int> &terrain, int level, bool start_internal, bool end_internal)
{
	if (terrain.empty())
		return {};
	const std::size_t total = terrain.size();
	const std::size_t last = total - 1;
	std::size_t needed = 0;
	if (!start_internal)
		needed = std::max<std::size_t>(
				needed, static_cast<std::size_t>(std::max(0, level - terrain.front())));
	if (!end_internal)
		needed = std::max<std::size_t>(
				needed, static_cast<std::size_t>(std::max(0, level - terrain.back())));
	++needed;
	const auto raw = static_cast<std::size_t>(total * RAIL_BRIDGE_RAMP_FRACTION);
	const auto ramp =
			std::max(needed, std::clamp(raw, RAIL_BRIDGE_RAMP_MIN, RAIL_BRIDGE_RAMP_MAX));
	const float denom = static_cast<float>(std::max<std::size_t>(1, ramp - 1));
	vector<int> ys;
	ys.reserve(total);
	for (std::size_t i = 0; i < total; ++i) {
		const float start_t = std::min(1.0f, static_cast<float>(i) / denom);
		const float end_t = std::min(1.0f, static_cast<float>(last - i) / denom);
		const int from_start =
				start_internal
						? level
						: static_cast<int>(std::round(
								  terrain.front() + (level - terrain.front()) * start_t));
		const int from_end =
				end_internal
						? level
						: static_cast<int>(std::round(
								  terrain.back() + (level - terrain.back()) * end_t));
		ys.push_back(std::max(std::min(from_start, from_end), terrain[i]));
	}
	return ys;
}

// BridgeStructureMap samples its profile on the smoothed OSM centerline. The
// optional Advtrains renderer may insert additional connection samples; carry
// the same physical profile onto that path instead of silently reverting to a
// terrain-only ramp when the vector lengths differ.
static vector<int> resample_rail_profile(const vector<pair<int, int>> &source_points,
		const vector<int> &source_ys, const vector<pair<int, int>> &target_points)
{
	if (source_points.empty() || source_points.size() != source_ys.size() ||
			target_points.empty())
		return {};
	if (source_points.size() == 1)
		return vector<int>(target_points.size(), source_ys.front());

	const auto distances = [](const vector<pair<int, int>> &points) {
		vector<double> cumulative(points.size(), 0.0);
		for (size_t i = 1; i < points.size(); ++i) {
			const double dx = points[i].first - points[i - 1].first;
			const double dz = points[i].second - points[i - 1].second;
			cumulative[i] = cumulative[i - 1] + std::hypot(dx, dz);
		}
		return cumulative;
	};
	const auto source_distance = distances(source_points);
	const auto target_distance = distances(target_points);
	const double source_length = source_distance.back();
	const double target_length = target_distance.back();
	vector<int> result;
	result.reserve(target_points.size());
	for (const double distance : target_distance) {
		const double wanted =
				target_length > 0.0 ? distance * source_length / target_length : 0.0;
		const auto upper =
				std::lower_bound(source_distance.begin(), source_distance.end(), wanted);
		if (upper == source_distance.begin()) {
			result.push_back(source_ys.front());
			continue;
		}
		if (upper == source_distance.end()) {
			result.push_back(source_ys.back());
			continue;
		}
		const size_t hi = static_cast<size_t>(upper - source_distance.begin());
		const size_t lo = hi - 1;
		const double span = source_distance[hi] - source_distance[lo];
		const double t = span > 0.0 ? (wanted - source_distance[lo]) / span : 0.0;
		result.push_back(static_cast<int>(
				std::lround(source_ys[lo] + (source_ys[hi] - source_ys[lo]) * t)));
	}
	return result;
}

namespace
{
enum class RailDeckSideKind
{
	Open,
	Joined,
	Closed,
};

struct RailDeckSide
{
	RailDeckSideKind kind = RailDeckSideKind::Open;
	float joined_reach = 0.0f;
	float reach() const
	{
		return kind == RailDeckSideKind::Joined
					   ? std::max(joined_reach, RAIL_DECK_HALF_WIDTH - 0.5f)
					   : RAIL_DECK_HALF_WIDTH - 0.5f;
	}
	bool operator==(RailDeckSideKind other) const { return kind == other; }
};

constexpr int RAIL_DECK_MAX_STEP = 2;
constexpr float RAIL_HEADING_REACH = 4.0f;

RailDeckSide probe_rail_deck_side(const bridges::BridgeSurfaceMap &surface,
		std::uint64_t way_id, pair<int, int> point, int y, pair<float, float> out)
{
	for (const auto &[cx, cz] : connected_blocks::cross_cells(point.first, point.second,
				 out, 1, 2 * RAIL_DECK_HALF_WIDTH + 1 + RAIL_DECK_GAP_FILL)) {
		const auto track = surface.rail_track_at(cx, cz);
		if (!track || track->first == way_id)
			continue;
		const float distance =
				(cx - point.first) * out.first + (cz - point.second) * out.second;
		if (track->second == y)
			return {RailDeckSideKind::Joined, distance - RAIL_DECK_HALF_WIDTH + 0.5f};
		if (std::abs(track->second - y) <= RAIL_DECK_MAX_STEP)
			return {RailDeckSideKind::Joined, distance / 2.0f + 0.25f};
		break;
	}
	for (const auto &[cx, cz] : connected_blocks::cross_cells(point.first, point.second,
				 out, RAIL_DECK_HALF_WIDTH, RAIL_DECK_HALF_WIDTH + 1))
		if (surface.deck_near(cx, cz, y, 1))
			return {RailDeckSideKind::Closed, 0.0f};
	return {};
}

pair<float, float> centerline_perp(const vector<pair<int, int>> &points, size_t i)
{
	const auto &prev = points[i > static_cast<size_t>(RAIL_HEADING_REACH)
									  ? i - static_cast<size_t>(RAIL_HEADING_REACH)
									  : 0];
	const auto &next = points[std::min(
			points.size() - 1, i + static_cast<size_t>(RAIL_HEADING_REACH))];
	const float dx = static_cast<float>(next.first - prev.first);
	const float dz = static_cast<float>(next.second - prev.second);
	const float length = std::max(std::hypot(dx, dz), 1.0e-6f);
	return {-dz / length, dx / length};
}

struct RailDeckLayout
{
	vector<pair<float, float>> perps;
	vector<array<RailDeckSide, 2>> sides;
	vector<array<vector<pair<int, int>>, 2>> curbs;
	vector<pair<pair<int, int>, size_t>> ballast;
};

RailDeckLayout rail_deck_layout(const bridges::BridgeSurfaceMap &surface,
		std::uint64_t way_id, const vector<pair<int, int>> &points, const vector<int> &ys)
{
	RailDeckLayout layout;
	if (points.empty())
		return layout;
	layout.perps.reserve(points.size());
	layout.sides.reserve(points.size());
	for (size_t i = 0; i < points.size(); ++i) {
		const auto perp = centerline_perp(points, i);
		layout.perps.push_back(perp);
		layout.sides.push_back(
				{probe_rail_deck_side(surface, way_id, points[i], ys[i], perp),
						probe_rail_deck_side(surface, way_id, points[i], ys[i],
								{-perp.first, -perp.second})});
	}
	array<optional<pair<int, int>>, 2> previous{};
	for (size_t i = 0; i < points.size(); ++i) {
		array<vector<pair<int, int>>, 2> row;
		const auto &[x, z] = points[i];
		const auto &[px, pz] = layout.perps[i];
		const float edge_dist =
				(RAIL_DECK_HALF_WIDTH - 1) * (std::abs(px) + std::abs(pz)) + 1.0f;
		for (size_t side = 0; side < 2; ++side) {
			if (!(layout.sides[i][side] == RailDeckSideKind::Open)) {
				previous[side].reset();
				continue;
			}
			const float sign = side == 0 ? 1.0f : -1.0f;
			const pair<int, int> cell{
					static_cast<int>(std::lround(x + px * sign * edge_dist)),
					static_cast<int>(std::lround(z + pz * sign * edge_dist))};
			row[side] = previous[side] && *previous[side] != cell
								? connected_blocks::stair_steps(*previous[side], cell)
								: vector<pair<int, int>>{cell};
			previous[side] = cell;
		}
		layout.curbs.push_back(std::move(row));
	}

	// Assign each ballast/gap cell to its nearest centerline sample. Keeping one sample
	// per cell makes the first centerline sample win equal-distance overlaps.
	struct CellHash
	{
		size_t operator()(const pair<int, int> &cell) const noexcept
		{
			// Rust uses FnvHashMap here; hash the i32 pair in its little-endian byte form.
			uint64_t hash = 14695981039346656037ull;
			for (const int coordinate : {cell.first, cell.second}) {
				const auto bits = static_cast<uint32_t>(coordinate);
				for (unsigned shift = 0; shift < 32; shift += 8) {
					hash ^= (bits >> shift) & 0xffu;
					hash *= 1099511628211ull;
				}
			}
			return static_cast<size_t>(hash);
		}
	};
	std::unordered_map<pair<int, int>, pair<int, size_t>, CellHash> nearest;
	for (size_t i = 0; i < points.size(); ++i) {
		const int radius = static_cast<int>(std::ceil(
				std::max(layout.sides[i][0].reach(), layout.sides[i][1].reach())));
		const auto &[x, z] = points[i];
		for (int dx = -radius; dx <= radius; ++dx)
			for (int dz = -radius; dz <= radius; ++dz) {
				const int d2 = dx * dx + dz * dz;
				if (!d2)
					continue;
				auto [it, inserted] = nearest.emplace(pair{x + dx, z + dz}, pair{d2, i});
				if (!inserted && d2 < it->second.first)
					it->second = {d2, i};
			}
	}
	for (const auto &[cell, sample] : nearest) {
		const size_t i = sample.second;
		const auto &[x, z] = points[i];
		const auto &[px, pz] = layout.perps[i];
		const float dx = static_cast<float>(cell.first - x);
		const float dz = static_cast<float>(cell.second - z);
		const float across = dx * px + dz * pz;
		const float along = dx * pz - dz * px;
		if ((i == 0 || i + 1 == points.size()) && std::abs(along) >= 0.75f)
			continue;
		const size_t side = across < 0.0f ? 1 : 0;
		if (std::abs(across) <= layout.sides[i][side].reach())
			layout.ballast.emplace_back(cell, i);
	}
	return layout;
}

void place_bridge_catenary(WorldEditor &editor, const vector<pair<int, int>> &points,
		const vector<int> &ys, const RailDeckLayout &layout)
{
	for (size_t i = 0; i < points.size(); ++i) {
		const auto &[x, z] = points[i];
		const auto &before = points[i ? i - 1 : i];
		const auto &after = points[std::min(i + 1, points.size() - 1)];
		const int dx = after.first - before.first;
		const int wire_y = ys[i] + CATENARY_WIRE_HEIGHT;
		const Block wire = dx != 0 ? CHAIN_X : CHAIN_Z;
		editor.set_block_absolute(wire, x, wire_y, z, nullopt, nullopt);
		if (i % CATENARY_MAST_INTERVAL != 0)
			continue;
		const auto open = std::find_if(layout.sides[i].begin(), layout.sides[i].end(),
				[](const RailDeckSide &side) { return side == RailDeckSideKind::Open; });
		if (open == layout.sides[i].end())
			continue;
		const std::size_t side = static_cast<std::size_t>(open - layout.sides[i].begin());
		const float sign = side == 0 ? 1.0f : -1.0f;
		const auto &[px, pz] = layout.perps[i];
		const float ox = px * sign, oz = pz * sign;
		const float edge_dist =
				(RAIL_DECK_HALF_WIDTH - 1) * (std::abs(ox) + std::abs(oz)) + 1.0f;
		const pair<int, int> mast{static_cast<int>(std::lround(x + ox * edge_dist)),
				static_cast<int>(std::lround(z + oz * edge_dist))};
		for (int y = ys[i] + 1; y <= wire_y; ++y)
			connected_blocks::place_connected(
					editor, COBBLESTONE_WALL, mast.first, y, mast.second);
		const Block arm = std::abs(ox) >= std::abs(oz) ? CHAIN_X : CHAIN_Z;
		vector<pair<int, int>> line;
		for (const auto &[lx, ly, lz] :
				bresenham_line(x, 0, z, mast.first, 0, mast.second)) {
			(void)ly;
			line.emplace_back(lx, lz);
		}
		line = connected_blocks::four_connected_line(line);
		for (const auto &[ax, az] : line)
			if (pair<int, int>{ax, az} != pair<int, int>{x, z} &&
					pair<int, int>{ax, az} != mast)
				editor.set_block_absolute(arm, ax, wire_y, az, nullopt, nullopt);
	}
}
} // namespace

vector<pair<pair<int, int>, int>> rail_deck_footprint(
		const bridges::BridgeSurfaceMap &surface, const ProcessedWay &way,
		const vector<int> &ys)
{
	auto points = build_smoothed_centerline(way);
	points.resize(std::min(points.size(), ys.size()));
	const auto count = points.size();
	if (!count)
		return {};
	vector<int> heights(ys.begin(), ys.begin() + count);
	const auto layout = rail_deck_layout(surface, way.id, points, heights);
	vector<pair<pair<int, int>, int>> result;
	result.reserve(count + layout.ballast.size() + count * 2);
	for (size_t i = 0; i < count; ++i)
		result.emplace_back(points[i], heights[i]);
	for (size_t i = 0; i < count; ++i)
		for (const auto &side : layout.curbs[i])
			for (const auto &cell : side)
				result.emplace_back(cell, heights[i]);
	for (const auto &[cell, i] : layout.ballast)
		result.emplace_back(cell, heights[i]);
	return result;
}

#if 0 // Legacy implementation moved to advtrains.cpp.
// Advtrains uses sixteen connection directions. Odd directions advance two
// cells on one axis and one on the other; this is why treating every raster
// cell as an independently rotated straight rail cannot produce a connected
// line. Generate a path whose heading changes by at most one connection unit
// per step, so every transition is representable by dtrack_st or dtrack_cr.
constexpr std::array<pair<int, int>, 16> ADV_DIR_VECTORS{{
		{0, 1}, {1, 2}, {1, 1}, {2, 1}, {1, 0}, {2, -1}, {1, -1}, {1, -2},
		{0, -1}, {-1, -2}, {-1, -1}, {-2, -1}, {-1, 0}, {-2, 1}, {-1, 1},
		{-1, 2}}};

int circular_delta(int from, int to)
{
	int delta = (to - from + 16) % 16;
	if (delta > 8)
		delta -= 16;
	return delta;
}

int closest_adv_direction(int dx, int dz)
{
	if (!dx && !dz)
		return 0;
	const double length = std::hypot(static_cast<double>(dx), static_cast<double>(dz));
	int best = 0;
	double best_dot = -std::numeric_limits<double>::infinity();
	for (int direction = 0; direction < 16; ++direction) {
		const auto &[vx, vz] = ADV_DIR_VECTORS[direction];
		const double dot = (dx * vx + dz * vz) /
				(length * std::hypot(static_cast<double>(vx), static_cast<double>(vz)));
		if (dot > best_dot) {
			best_dot = dot;
			best = direction;
		}
	}
	return best;
}

optional<int> adv_direction_between(const pair<int, int> &from, const pair<int, int> &to)
{
	const pair<int, int> delta{to.first - from.first, to.second - from.second};
	for (int direction = 0; direction < 16; ++direction)
		if (ADV_DIR_VECTORS[direction] == delta)
			return direction;
	return nullopt;
}

vector<pair<int, int>> build_advtrains_centerline(const ProcessedWay &way)
{
	vector<pair<int, int>> out;
	if (way.nodes.empty())
		return out;
	pair<int, int> current{way.nodes.front().x, way.nodes.front().z};
	out.push_back(current);
	optional<int> heading;

	for (std::size_t target_index = 1; target_index < way.nodes.size(); ++target_index) {
		const pair<int, int> target{
				way.nodes[target_index].x, way.nodes[target_index].z};
		const bool final_target = target_index + 1 == way.nodes.size();
		const std::size_t max_steps = 64 +
				static_cast<std::size_t>(std::abs(target.first - current.first) +
						std::abs(target.second - current.second)) * 8;
		for (std::size_t step = 0; step < max_steps; ++step) {
			const int dx = target.first - current.first;
			const int dz = target.second - current.second;
			const int distance2 = dx * dx + dz * dz;
			if (distance2 == 0 || (!final_target && distance2 <= 4) ||
					(final_target && distance2 <= 1))
				break;

			const int desired = closest_adv_direction(dx, dz);
			int chosen = desired;
			if (heading) {
				const int turn = circular_delta(*heading, desired);
				chosen = (*heading + (turn > 0 ? 1 : turn < 0 ? -1 : 0) + 16) % 16;
			}
			const auto &[vx, vz] = ADV_DIR_VECTORS[chosen];
			current = {current.first + vx, current.second + vz};
			if (out.back() != current)
				out.push_back(current);
			heading = chosen;
		}
	}
	return out;
}
#endif

vector<pair<int, int>> build_connected_centerline(const ProcessedWay &way)
{
	return advtrains::available() ? advtrains::build_centerline(way)
								  : build_smoothed_centerline(way);
}

#if 0 // Legacy implementation moved to advtrains.cpp.
bool unordered_connections_match(int a, int b, int c, int d)
{
	return (a == c && b == d) || (a == d && b == c);
}

optional<Block> advtrains_rail_for_connections(int first, int second)
{
	const std::array<Block, 4> straights{{ADV_RAIL_STRAIGHT_0,
			ADV_RAIL_STRAIGHT_30, ADV_RAIL_STRAIGHT_45, ADV_RAIL_STRAIGHT_60}};
	const std::array<Block, 4> curves{{ADV_RAIL_CURVE_0, ADV_RAIL_CURVE_30,
			ADV_RAIL_CURVE_45, ADV_RAIL_CURVE_60}};
	for (int suffix = 0; suffix < 4; ++suffix)
		for (int param2 = 0; param2 < 4; ++param2) {
			const int base = (suffix + param2 * 4) % 16;
			if (unordered_connections_match(first, second, base, (base + 8) % 16)) {
				Block rail = straights[suffix];
				rail.setParam2(param2);
				return rail;
			}
			if (unordered_connections_match(first, second, base, (base + 7) % 16)) {
				Block rail = curves[suffix];
				rail.setParam2(param2);
				return rail;
			}
		}
	return nullopt;
}
#endif

optional<Block> connected_advtrains_rail(
		const vector<pair<int, int>> &line, std::size_t index)
{
	return advtrains::connected_rail(line, index);
}

// Advtrains' slope nodes join elevations differing by exactly one node.  Keep
// the generated rail formation within that constraint instead of flattening a
// whole OSM way at its highest terrain sample.
optional<Block> advtrains_slope_rail(
		const vector<pair<int, int>> &line, const vector<int> &heights, std::size_t index)
{
	return advtrains::slope_rail(line, heights, index);
}

void add_tunnel_footprint(const std::vector<ProcessedElement> &elements,
		const RailJoins &joins, const XZBBox &xzbbox, CoordinateBitmap &footprint)
{
	bool has_tunnel = false;
	for (const auto &element : elements)
		if (element.is_way()) {
			const auto &way = element.as_way();
			if (level_in(way, joins) == TrackLevel::Tunnel) {
				has_tunnel = true;
				break;
			}
		}
	if (!has_tunnel)
		return;
	if (footprint.is_empty())
		footprint = CoordinateBitmap(xzbbox);
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (level_in(way, joins) != TrackLevel::Tunnel)
			continue;
		for (const auto &[x, z] : build_connected_centerline(way))
			for (int dx = -WALL_RADIUS; dx <= WALL_RADIUS; ++dx)
				for (int dz = -WALL_RADIUS; dz <= WALL_RADIUS; ++dz)
					footprint.set(x + dx, z + dz);
	}
}

bool mast_base_clear(int cx, int cz, int dx, int dz, const CoordinateBitmap &roads,
		const CoordinateBitmap &buildings, const CoordinateBitmap &rails)
{
	const int x = cx + dx * CATENARY_MAST_OFFSET, z = cz + dz * CATENARY_MAST_OFFSET;
	if (roads.contains(x, z) || buildings.contains(x, z))
		return false;
	for (int d = 1; d <= CATENARY_MAST_OFFSET + 2; ++d)
		if (rails.contains(cx + dx * d, cz + dz * d))
			return false;
	return true;
}

void generate_catenary(WorldEditor &editor, const vector<pair<int, int>> &points,
		const CoordinateBitmap &roads, const CoordinateBitmap &buildings,
		const CoordinateBitmap &rails)
{
	if (points.size() < 2)
		return;
	for (size_t i = 0; i < points.size(); ++i) {
		const auto &[cx, cz] = points[i];
		const auto [tx, tz] = i + 1 < points.size()
									  ? pair<int, int>{points[i + 1].first - cx,
												points[i + 1].second - cz}
									  : pair<int, int>{cx - points[i - 1].first,
												cz - points[i - 1].second};
		const int dx = (tx > 0) - (tx < 0), dz = (tz > 0) - (tz < 0);
		const int wire_y = editor.get_ground_level(cx, cz) + CATENARY_WIRE_HEIGHT;
		editor.set_block_absolute(
				dx ? CHAIN_X : CHAIN_Z, cx, wire_y, cz, nullopt, nullopt);
		if (i % CATENARY_MAST_INTERVAL)
			continue;
		int sx = -dz, sz = dx;
		const auto clear_side = [&](int side_x, int side_z) {
			const int mast_x = cx + side_x * CATENARY_MAST_OFFSET;
			const int mast_z = cz + side_z * CATENARY_MAST_OFFSET;
			return mast_base_clear(cx, cz, side_x, side_z, roads, buildings, rails) &&
				   !editor.station_on_platform(mast_x, mast_z);
		};
		if (!clear_side(sx, sz)) {
			sx = -sx;
			sz = -sz;
			if (!clear_side(sx, sz))
				continue;
		}
		const int mx = cx + sx * CATENARY_MAST_OFFSET,
				  mz = cz + sz * CATENARY_MAST_OFFSET;
		const int ground = editor.get_ground_level(mx, mz);
		editor.set_block_absolute(GRAY_CONCRETE, mx, ground, mz, nullopt, nullopt);
		for (int y = ground + 1; y <= wire_y; ++y)
			editor.set_block_absolute(COBBLESTONE_WALL, mx, y, mz, nullopt, nullopt);
		for (int d = 1; d < CATENARY_MAST_OFFSET; ++d)
			editor.set_block_absolute(sx ? CHAIN_X : CHAIN_Z, cx + sx * d, wire_y,
					cz + sz * d, nullopt, nullopt);
	}
}

// --- Main generation functions ---

void generate_at_grade_rail(WorldEditor &editor, const ProcessedWay &element,
		const RailJoins &rail_joins, const bridges::BridgeStructureMap &bridge_structures)
{
	// fm: Native rails must follow their routed plan in the initial pass too.
	if (advtrains::available()) {
		advtrains::place_at_grade(editor, element);
		return;
	}
	const auto joined_ends = rail_joins.ends(element.id);
	// Keep the terrain-aware Rust rail profile for the cart backend.
	// ===
	const auto cells = build_smoothed_centerline(element);
	if (cells.empty())
		return;
	std::vector<int> ground;
	ground.reserve(cells.size());
	for (const auto &[x, z] : cells)
		ground.push_back(editor.get_ground_level(x, z));
	struct Held
	{
		enum Kind
		{
			Free,
			Road,
			Fixed
		} kind = Free;
		int y = 0;
	};
	static const std::vector<Block> rail_blocks{RAIL, RAIL_NORTH_SOUTH, RAIL_EAST_WEST,
			RAIL_ASCENDING_EAST, RAIL_ASCENDING_WEST, RAIL_ASCENDING_NORTH,
			RAIL_ASCENDING_SOUTH, RAIL_NORTH_EAST, RAIL_NORTH_WEST, RAIL_SOUTH_EAST,
			RAIL_SOUTH_WEST};
	std::vector<Held> held;
	held.reserve(cells.size());
	for (std::size_t i = 0; i < cells.size(); ++i) {
		const auto [x, z] = cells[i];
		const int g = ground[i];
		const auto rail_at = [&](int y) {
			const auto block = editor.get_block_absolute(x, y, z);
			return block &&
				   std::any_of(rail_blocks.begin(), rail_blocks.end(),
						   [&](const auto &rail) { return rail.id() == block->id(); });
		};
		if (const auto road = editor.surface_override(x, z)) {
			if (rail_at(*road + 1))
				held.push_back({Held::Fixed, *road});
			else if (rail_at(*road))
				held.push_back({Held::Fixed, *road - 1});
			else
				held.push_back({Held::Road, *road});
		} else if (editor.get_block_absolute(x, g, z)) {
			held.push_back({Held::Fixed, g});
		} else {
			held.push_back({Held::Free, 0});
		}
	}
	std::vector<std::optional<int>> pins(cells.size());
	const auto deck_y = [&](std::uint64_t way,
								std::ptrdiff_t cell) -> std::optional<int> {
		const auto *deck = bridge_structures.rail_deck(way);
		if (!deck || deck->ys.empty())
			return std::nullopt;
		if (cell < 0)
			return deck->kind == bridges::RailDeckKind::Carried
						   ? std::optional(deck->ys.back())
						   : std::nullopt;
		const auto index = static_cast<std::size_t>(cell);
		if (index < deck->ys.size())
			return deck->ys[index];
		if (deck->kind == bridges::RailDeckKind::Carried)
			return deck->ys.back();
		return std::nullopt;
	};
	for (std::size_t e = 0; e < 2; ++e) {
		const auto &end = joined_ends[e];
		if (!end.shared)
			continue;
		const std::size_t at = e == 0 ? 0 : cells.size() - 1;
		int level = ground[at];
		if (end.into) {
			const auto &[other_id, cell, direction] = *end.into;
			if (const auto y = deck_y(
						other_id, static_cast<std::ptrdiff_t>(cell) + direction))
				level = *y;
		}
		const std::size_t adjacent = e == 0 ? std::min<std::size_t>(1, cells.size() - 1)
											: (cells.size() > 1 ? cells.size() - 2 : 0);
		if (!pins[at])
			pins[at] = level;
		if (!pins[adjacent])
			pins[adjacent] = level;
	}
	// Neighboring One World areas may smooth the same clipped rail differently.
	// Pin both cells at their shared boundary to the lower cell's terrain level.
	for (const auto crossing : rail_joins.edge_crossings(cells)) {
		const auto lower =
				cells[crossing[0]] < cells[crossing[1]] ? crossing[0] : crossing[1];
		const int level = ground[lower];
		for (const auto i : crossing)
			if (!pins[i])
				pins[i] = level;
	}
	// Tracks alongside a station platform follow its fitted deck height rather
	// than the independent terrain profile, matching Rust's StationIndex pin.
	for (std::size_t i = 0; i < cells.size(); ++i)
		if (const auto bed = editor.station_track_bed(
					element.id, cells[i].first, cells[i].second))
			pins[i] = *bed;
	const auto straight = straight_cells(cells,
			joined_ends[0].beyond.empty() ? std::nullopt
										  : std::optional(joined_ends[0].beyond.front()),
			joined_ends[1].beyond.empty() ? std::nullopt
										  : std::optional(joined_ends[1].beyond.front()));
	const auto beds = rail_profile(
			straight,
			[&](std::size_t i) {
				switch (held[i].kind) {
				case Held::Fixed:
					return std::pair{held[i].y, held[i].y};
				case Held::Road:
					return std::pair{held[i].y - 1, held[i].y + 1};
				case Held::Free:
					if (pins[i])
						return std::pair{*pins[i], *pins[i]};
					return std::pair{ground[i] - 10, ground[i] + 10};
				}
				return std::pair{ground[i], ground[i]};
			},
			[&](std::size_t i, int y) {
				return held[i].kind == Held::Road
							   ? 4.0 * std::abs(y - held[i].y)
							   : static_cast<double>(std::abs(y - ground[i]));
			},
			2.5);
	const auto beyond = [&](const TrackEnd &end, int own) {
		if (end.beyond.empty())
			return std::optional<std::tuple<std::pair<int, int>, int>>{};
		int y = own;
		if (end.into) {
			const auto &[way, cell, direction] = *end.into;
			if (const auto deck_height =
							deck_y(way, static_cast<std::ptrdiff_t>(cell) + direction))
				y = *deck_height;
		}
		return std::optional(std::tuple{end.beyond.front(), y});
	};
	const auto before = beyond(joined_ends[0], beds.front());
	const auto after = beyond(joined_ends[1], beds.back());
	const auto vanilla_rails = rail_shapes(cells, beds, before, after);
	for (std::size_t i = 0; i < cells.size(); ++i) {
		const auto [x, z] = cells[i];
		// fm: The native backend returned above; never mix rail families per cell.
		const auto rail = vanilla_rails[i];
		// ===
		const bool lays =
				!(i == 0 && joined_ends[0].shared && !joined_ends[0].owns) &&
				!(i + 1 == cells.size() && joined_ends[1].shared && !joined_ends[1].owns);
		if (held[i].kind == Held::Road && beds[i] < held[i].y) {
			if (lays)
				editor.set_block_absolute(rail, x, held[i].y, z, nullopt,
						std::optional<std::vector<Block>>{std::vector<Block>{}});
			editor.register_rail(element.id, x, z, held[i].y);
			continue;
		}
		if (held[i].kind == Held::Free) {
			editor.register_road_surface_y(x, z, beds[i]);
			editor.set_block_absolute(GRAVEL, x, beds[i], z, nullopt, nullopt);
		} else if (held[i].kind == Held::Road && beds[i] > held[i].y) {
			const auto surface =
					editor.get_block_absolute(x, held[i].y, z).value_or(GRAVEL);
			editor.set_block_absolute(surface, x, beds[i], z, nullopt, nullopt);
		} else {
			editor.set_block_absolute(GRAVEL, x, beds[i], z, nullopt, nullopt);
		}
		if (lays)
			editor.set_block_absolute(
					rail, x, beds[i] + 1, z, rail_clear_variants(), nullopt);
		editor.register_rail(element.id, x, z, beds[i] + 1);
	}
}

void generate_rail_bridge(WorldEditor &editor, const ProcessedWay &way,
		const bridge_styles::BridgeOutlineIndex &bridge_outlines,
		const bridges::BridgeStructureMap &bridge_structures,
		const bridges::BridgeSurfaceMap &bridge_surface, const RailJoins &rail_joins)
{
	if (way.nodes.size() < 2)
		return;
	const auto *plan = advtrains::get_plan(way);
	const auto *rail_deck = bridge_structures.rail_deck(way.id);
	if (!rail_deck)
		return;

	const bridge_styles::BridgeStyle style =
			bridge_styles::resolve_bridge_style_with_outline(way, bridge_outlines);

	vector<pair<int, int>> all_points = build_connected_centerline(way);
	if (all_points.empty())
		return;
	const auto ends = rail_joins.ends(way.id);
	const auto beyond_state = [&](const TrackEnd &end,
									  int own_y) -> optional<pair<pair<int, int>, int>> {
		if (end.beyond.empty())
			return nullopt;
		int y = own_y;
		if (end.into) {
			const auto &[other_id, cell, direction] = *end.into;
			if (const auto *other = bridge_structures.rail_deck(other_id)) {
				const auto index = static_cast<std::ptrdiff_t>(cell) + direction;
				if (index >= 0 && static_cast<std::size_t>(index) < other->ys.size())
					y = other->ys[static_cast<std::size_t>(index)];
			}
		}
		return std::pair{end.beyond.front(), y};
	};

	// Rust skips structural supports for track carried by a road deck and follows
	// that deck's sampled profile exactly.
	if (rail_deck->kind == bridges::RailDeckKind::Carried) {
		// fm: Road-carried native tracks also use the routed cells and heights.
		const auto carried_path = plan ? plan->line : build_smoothed_centerline(way);
		// ===
		for (std::size_t i = 0; i < carried_path.size(); ++i) {
			const auto &[x, z] = carried_path[i];
			// fm: The native plan owns the rail profile, including bridge joins.
			const int y = plan ? plan->heights[i]
						  : rail_deck->ys.empty()
								  ? editor.get_ground_level(x, z)
								  : rail_deck->ys[std::min(i, rail_deck->ys.size() - 1)];
			// ===
			const auto before = i == 0 ? beyond_state(ends[0], y) : std::nullopt;
			const auto after = i + 1 == carried_path.size() ? beyond_state(ends[1], y)
															: std::nullopt;
			const optional<pair<int, int>> prev =
					i		 ? optional<pair<int, int>>(carried_path[i - 1])
					: before ? optional<pair<int, int>>(before->first)
							 : nullopt;
			const optional<pair<int, int>> next =
					i + 1 < carried_path.size()
							? optional<pair<int, int>>(carried_path[i + 1])
					: after ? optional<pair<int, int>>(after->first)
							: nullopt;
			const int prev_y = i && i - 1 < rail_deck->ys.size() ? rail_deck->ys[i - 1]
							   : before							 ? before->second
																 : y;
			const int next_y = i + 1 < rail_deck->ys.size() ? rail_deck->ys[i + 1]
							   : after						? after->second
															: y;
			// fm: Keep native connection shapes instead of cart fallback rails.
			const Block rail_block = plan ? plan->rails[i]
										  : determine_rail_with_slope({x, z}, prev, next,
													prev_y, y, next_y);
			// ===
			editor.set_block_absolute(GRAVEL, x, y, z, nullopt, nullopt);
			if (!((i == 0 && ends[0].shared && !ends[0].owns) ||
						(i + 1 == carried_path.size() && ends[1].shared &&
								!ends[1].owns)))
				editor.set_block_absolute(
						rail_block, x, y + 1, z, rail_clear_variants(), nullopt);
			editor.register_rail(way.id, x, z, y + 1);
		}
		return;
	}
	// Rust bounds its own-deck layout by both the sampled centerline and the
	// deck profile. Keep the same bound here: profiles may be shortened by the
	// bridge pre-scan (for example where adjacent track segments were merged).
	if (rail_deck->ys.empty())
		return;
	// fm: The cart deck profile can have fewer samples than the native route.
	if (!plan && all_points.size() > rail_deck->ys.size())
		all_points.resize(rail_deck->ys.size());
	// ===
	if (all_points.empty())
		return;

	vector<int> terrain_ys;
	terrain_ys.reserve(all_points.size());
	int max_y = std::numeric_limits<int>::min();
	int min_y = std::numeric_limits<int>::max();
	for (const auto &[bx, bz] : all_points) {
		int y = editor.get_ground_level(bx, bz);
		terrain_ys.push_back(y);
		max_y = std::max(max_y, y);
		min_y = std::min(min_y, y);
	}

	const int flat_clearance =
			style == bridge_styles::BridgeStyle::Arch
					? std::max(RAIL_BRIDGE_FLAT_CLEARANCE, bridges::ARCH_MIN_CLEARANCE)
					: RAIL_BRIDGE_FLAT_CLEARANCE;
	int deck_y =
			(max_y - min_y) < RAIL_BRIDGE_DIP_THRESHOLD ? max_y + flat_clearance : max_y;
	if (const auto *rail_deck = bridge_structures.rail_deck(way.id);
			rail_deck && rail_deck->kind == bridges::RailDeckKind::Level)
		deck_y = rail_deck->level_y;
	const std::size_t total = all_points.size();
	const std::size_t last_idx = total - 1;
	const int start_ground = terrain_ys.front();
	const int end_ground = terrain_ys.back();
	// The structure pre-scan already resolved shared endpoints for this rail
	// deck; use its profile metadata rather than repeating a global endpoint scan.
	const bool start_internal = !rail_deck->start_is_boundary;
	const bool end_internal = !rail_deck->end_is_boundary;

	std::size_t needed = 0;
	if (!start_internal)
		needed = std::max<std::size_t>(needed, std::max(0, deck_y - start_ground));
	if (!end_internal)
		needed = std::max<std::size_t>(needed, std::max(0, deck_y - end_ground));
	needed += 1;
	const std::size_t raw_ramp =
			static_cast<std::size_t>(total * RAIL_BRIDGE_RAMP_FRACTION);
	const std::size_t ramp_length = std::max(
			needed, std::clamp(raw_ramp, RAIL_BRIDGE_RAMP_MIN, RAIL_BRIDGE_RAMP_MAX));
	const float denom = static_cast<float>(std::max<std::size_t>(1, ramp_length - 1));

	vector<int> bridge_ys;
	bridge_ys.reserve(total);
	for (std::size_t tds = 0; tds < total; ++tds) {
		const int start_ramp_y =
				start_internal ? deck_y
							   : static_cast<int>(std::round(
										 start_ground +
										 (deck_y - start_ground) *
												 std::min(1.0f, static_cast<float>(tds) /
																		denom)));
		const std::size_t dist_from_end = last_idx > tds ? last_idx - tds : 0;
		const int end_ramp_y =
				end_internal ? deck_y
							 : static_cast<int>(std::round(
									   end_ground +
									   (deck_y - end_ground) *
											   std::min(1.0f,
													   static_cast<float>(dist_from_end) /
															   denom)));
		bridge_ys.push_back(
				std::max(std::min(start_ramp_y, end_ramp_y), terrain_ys[tds]));
	}
	const auto *own_rail_deck = rail_deck;
	if (!plan && own_rail_deck->kind == bridges::RailDeckKind::Level) {
		const auto profile_points = build_smoothed_centerline(way);
		const auto profile =
				resample_rail_profile(profile_points, own_rail_deck->ys, all_points);
		if (profile.size() == bridge_ys.size())
			for (std::size_t i = 0; i < bridge_ys.size(); ++i)
				bridge_ys[i] = std::max(profile[i], terrain_ys[i]);
	}
	if (plan) {
		if (plan->heights.size() == bridge_ys.size())
			bridge_ys = plan->heights;
	}

	const Block foundation_block = bridge_styles::foundation_block(style);
	vector<bridge_styles::BridgePathSample> bridge_path;
	bridge_path.reserve(total);
	const bool start_is_boundary = own_rail_deck->start_is_boundary;
	const bool end_is_boundary = own_rail_deck->end_is_boundary;
	for (std::size_t i = 0; i < total; ++i) {
		const auto &[bx, bz] = all_points[i];
		const int y = bridge_ys[i];
		const auto before = i == 0 ? beyond_state(ends[0], y) : std::nullopt;
		const auto after = i + 1 == total ? beyond_state(ends[1], y) : std::nullopt;
		optional<pair<int, int>> prev_xz =
				i > 0	 ? optional<pair<int, int>>(all_points[i - 1])
				: before ? optional<pair<int, int>>(before->first)
						 : nullopt;
		optional<pair<int, int>> next_xz =
				i + 1 < total ? optional<pair<int, int>>(all_points[i + 1])
				: after		  ? optional<pair<int, int>>(after->first)
							  : nullopt;
		const int prev_y = i > 0 ? bridge_ys[i - 1] : before ? before->second : y;
		const int next_y = i + 1 < total ? bridge_ys[i + 1] : after ? after->second : y;
		const Block rail_block =
				plan ? plan->rails[i]
					 : connected_advtrains_rail(all_points, i)
								.value_or(determine_rail_with_slope(
										{bx, bz}, prev_xz, next_xz, prev_y, y, next_y));

		editor.set_block_absolute(foundation_block, bx, y - 1, bz, nullopt, nullopt);
		editor.set_block_absolute(
				(i % 4) == 0 ? OAK_LOG : GRAVEL, bx, y, bz, nullopt, nullopt);
		if (!((i == 0 && ends[0].shared && !ends[0].owns) ||
					(i + 1 == total && ends[1].shared && !ends[1].owns)))
			editor.set_block_absolute(
					rail_block, bx, y + 1, bz, rail_clear_variants(), nullopt);
		editor.register_rail(way.id, bx, bz, y + 1);

		const pair<int, int> p_prev = prev_xz.value_or(pair<int, int>{bx, bz});
		const pair<int, int> p_next = next_xz.value_or(pair<int, int>{bx, bz});
		const float dxp = static_cast<float>(p_next.first - p_prev.first);
		const float dzp = static_cast<float>(p_next.second - p_prev.second);
		const float mag = std::max(std::sqrt(dxp * dxp + dzp * dzp), 1.0e-6f);
		bridge_path.push_back({bx, y, bz, -dzp / mag, dxp / mag});
	}

	// Rust lays a broad deck around level rail bridges, filling the ballast and
	// gap between adjacent tracks and adding curbs only on exposed edges. Keep
	// carried tracks on the road-bridge path above: that structure owns their deck.
	const bool has_own_deck = rail_deck->kind == bridges::RailDeckKind::Level;
	std::optional<std::array<bool, 2>> rail_open_sides;
	if (has_own_deck) {
		const auto layout =
				rail_deck_layout(bridge_surface, way.id, all_points, bridge_ys);
		std::vector<std::pair<std::pair<int, int>, std::size_t>> support_cells;
		support_cells.reserve(total + layout.ballast.size() + total * 2);
		for (std::size_t i = 0; i < total; ++i)
			support_cells.emplace_back(all_points[i], i);
		const auto open_share = [&](std::size_t side) {
			return static_cast<std::size_t>(std::count_if(
					layout.sides.begin(), layout.sides.end(), [&](const auto &row) {
						return row[side] == RailDeckSideKind::Open;
					}));
		};
		rail_open_sides = std::array<bool, 2>{
				open_share(0) * 2 >= total, open_share(1) * 2 >= total};
		if (catenary_wanted(way))
			place_bridge_catenary(editor, all_points, bridge_ys, layout);
		std::size_t hung_samples = 0;
		for (std::size_t i = 0; i < total && i < rail_deck->hung.size(); ++i)
			hung_samples += rail_deck->hung[i];
		const bool under_cables = hung_samples * 4 >= total;
		if (!under_cables)
			bridge_styles::decorate_rail_bridge_above_deck(editor, style, bridge_path,
					RAIL_DECK_HALF_WIDTH - 1, *rail_open_sides, start_is_boundary,
					end_is_boundary);
		const Block slab = bridge_styles::rail_foundation_block(style);
		const Block ballast =
				style == bridge_styles::BridgeStyle::Boardwalk ? OAK_PLANKS : GRAVEL;
		const Block curb =
				style == bridge_styles::BridgeStyle::Boardwalk ||
								style == bridge_styles::BridgeStyle::Truss ||
								style == bridge_styles::BridgeStyle::Covered ||
								style == bridge_styles::BridgeStyle::Arch
						? (style == bridge_styles::BridgeStyle::Boardwalk ? OAK_PLANKS
																		  : STONE_BRICKS)
						: STONE_BRICKS;
		std::optional<Block> railing;
		if (style == bridge_styles::BridgeStyle::Boardwalk)
			railing = OAK_FENCE;
		else if (style == bridge_styles::BridgeStyle::Arch)
			railing = STONE_BRICK_WALL;
		else if (style != bridge_styles::BridgeStyle::Truss &&
				 style != bridge_styles::BridgeStyle::Covered)
			railing = IRON_BARS;
		auto other_track = [&](int x, int z, int y) {
			const auto other = bridge_surface.rail_track_at(x, z);
			return other && other->first != way.id && other->second >= y - 3 &&
				   other->second <= y + 2;
		};
		const auto place_deck_column = [&](int x, int z, int y, const Block &top) {
			if (other_track(x, z, y))
				return;
			editor.set_block_absolute(top, x, y, z, nullopt, nullopt);
			editor.set_block_absolute(slab, x, y - 1, z, nullopt, nullopt);
			const int ground = editor.get_ground_level(x, z);
			if (y - ground <= RAIL_ABUTMENT_MAX_HEIGHT &&
					!bridge_surface.support_blocked(x, z, y))
				for (int fy = ground + 1; fy < y - 1; ++fy)
					editor.set_block_absolute(slab, x, fy, z, nullopt, nullopt);
		};
		array<optional<pair<pair<int, int>, int>>, 2> previous_tops{};
		for (std::size_t i = 0; i < total; ++i) {
			const int y = bridge_ys[i];
			for (std::size_t side = 0; side < 2; ++side) {
				const auto &run = layout.curbs[i][side];
				if (run.empty())
					previous_tops[side].reset();
				for (const auto &[cx, cz] : run) {
					if (other_track(cx, cz, y))
						continue;
					const int ground = editor.get_ground_level(cx, cz);
					place_deck_column(cx, cz, y, curb);
					if (y - 2 > ground && style != bridge_styles::BridgeStyle::Boardwalk)
						editor.set_block_absolute(slab, cx, y - 2, cz, nullopt, nullopt);
					support_cells.emplace_back(std::pair{cx, cz}, i);
					const bool by_platform = editor.station_on_platform(cx, cz) ||
											 editor.station_on_platform(cx + 1, cz) ||
											 editor.station_on_platform(cx - 1, cz) ||
											 editor.station_on_platform(cx, cz + 1) ||
											 editor.station_on_platform(cx, cz - 1);
					if (!railing || y - ground < 2 || by_platform) {
						previous_tops[side].reset();
						continue;
					}
					const int top = y + 1;
					connected_blocks::place_connected(editor, *railing, cx, top, cz);
					if (previous_tops[side]) {
						const auto &prev = *previous_tops[side];
						const auto &[px, pz] = prev.first;
						const bool adjacent = std::abs(px - cx) + std::abs(pz - cz) == 1;
						if (adjacent && prev.second == top - 1)
							connected_blocks::place_connected(
									editor, *railing, px, top, pz);
						else if (adjacent && prev.second == top + 1)
							connected_blocks::place_connected(
									editor, *railing, cx, prev.second, cz);
					}
					previous_tops[side] = std::pair{std::pair{cx, cz}, top};
				}
			}
		}
		for (const auto &[cell, sample] : layout.ballast) {
			if (other_track(cell.first, cell.second, bridge_ys[sample]))
				continue;
			place_deck_column(cell.first, cell.second, bridge_ys[sample], ballast);
			support_cells.emplace_back(cell, sample);
		}
		const bool arch_room = [&] {
			for (std::size_t i = 0; i < total; ++i)
				if (bridge_ys[i] - editor.get_ground_level(
										   all_points[i].first, all_points[i].second) >=
						bridges::ARCH_MIN_CLEARANCE)
					return true;
			return false;
		}();
		const auto support = style == bridge_styles::BridgeStyle::Arch && !arch_room
									 ? bridge_styles::BridgeStyle::Beam
									 : style;
		if (support == bridge_styles::BridgeStyle::Arch) {
			for (const auto &[cell, i] : support_cells) {
				const auto &[cx, cz] = cell;
				if (bridge_surface.support_blocked(cx, cz, bridge_ys[i]))
					continue;
				const auto &[bx, bz] = all_points[i];
				bridge_styles::place_arch_below_deck(editor, cx, bridge_ys[i], cz,
						editor.get_ground_level(bx, bz), i, total, true,
						cx == bx && cz == bz);
			}
		}
		const bool cables_carry_deck =
				!under_cables && !bridge_styles::default_pylons(support, total,
										 start_is_boundary, end_is_boundary)
										  .empty();
		const std::size_t pier_interval =
				cables_carry_deck
						? 0
						: bridge_styles::pillar_interval(support, RAIL_DECK_HALF_WIDTH);
		if (!cables_carry_deck && pier_interval > 0)
			for (std::size_t i = 0; i < total; ++i) {
				const auto &[x, z] = all_points[i];
				const auto perp = layout.perps[i];
				const bool along_x = std::abs(perp.second) >= std::abs(perp.first);
				const auto axis = [along_x](const std::pair<int, int> &point) {
					return along_x ? point.first : point.second;
				};
				const int axis_coordinate = axis(all_points[i]);
				const int interval = static_cast<int>(pier_interval);
				const int grid_remainder =
						((axis_coordinate % interval) + interval) % interval;
				if (grid_remainder != 0 ||
						(i < rail_deck->hung.size() && rail_deck->hung[i]) ||
						(i > 0 && axis(all_points[i - 1]) == axis(all_points[i])))
					continue;
				if (support == bridge_styles::BridgeStyle::Boardwalk) {
					bridge_styles::place_pier_bent(editor, bridge_surface, support, x, z,
							bridge_ys[i], perp, RAIL_DECK_HALF_WIDTH);
					continue;
				}
				for (const auto &[px, pz] :
						connected_blocks::cross_cells(x, z, perp, -1, 1))
					if (!bridge_surface.support_blocked(px, pz, bridge_ys[i]))
						bridge_styles::place_pillar(
								editor, px, bridge_ys[i] - 1, pz, STONE_BRICKS, true);
			}
	}
	if (!rail_open_sides)
		bridge_styles::decorate_bridge_above_deck(editor, style, bridge_surface,
				bridge_path, 0, start_is_boundary, end_is_boundary);
}

void clear_rail_gauge(WorldEditor &editor, const CoordinateBitmap &building_footprints)
{
	static const std::vector<Block> leaves{OAK_LEAVES, BIRCH_LEAVES, SPRUCE_LEAVES,
			DARK_OAK_LEAVES, JUNGLE_LEAVES, ACACIA_LEAVES, CHERRY_LEAVES, MANGROVE_LEAVES,
			AZALEA_LEAVES, FLOWERING_AZALEA_LEAVES};
	std::vector<Block> leaves_and_wood = leaves;
	const auto &wood = ground_decoration::wood_blocks();
	leaves_and_wood.insert(leaves_and_wood.end(), wood.begin(), wood.end());
	const std::optional<std::vector<Block>> leaf_whitelist{leaves};
	const std::optional<std::vector<Block>> branch_whitelist{leaves_and_wood};
	static const std::array known_rails{RAIL, RAIL_NORTH_SOUTH, RAIL_EAST_WEST,
			RAIL_ASCENDING_EAST, RAIL_ASCENDING_WEST, RAIL_ASCENDING_NORTH,
			RAIL_ASCENDING_SOUTH, RAIL_NORTH_EAST, RAIL_NORTH_WEST, RAIL_SOUTH_EAST,
			RAIL_SOUTH_WEST};
	for (const auto &[x, z, y] : editor.take_laid_rails()) {
		for (int dx = -1; dx <= 1; ++dx) {
			for (int dz = -1; dz <= 1; ++dz) {
				if (building_footprints.contains(x + dx, z + dz))
					continue;
				for (int dy = 0; dy <= CATENARY_WIRE_HEIGHT - 1; ++dy) {
					// Wood immediately under another rail is its deck sleeper, not a
					// branch in this track's gauge. Leave it while clearing leaves.
					bool sleeper = false;
					if (dy > 0) {
						const auto above =
								editor.get_block_absolute(x + dx, y + dy + 1, z + dz);
						if (above) {
							sleeper = std::find(known_rails.begin(), known_rails.end(),
											  *above) != known_rails.end();
							if (!sleeper) {
								const auto name = editor.block_name(*above);
								sleeper = name && name->ends_with("rail");
							}
						}
					}
					const auto &replace =
							dy == 0 || sleeper ? leaf_whitelist : branch_whitelist;
					editor.set_block_absolute(
							AIR, x + dx, y + dy, z + dz, replace, std::nullopt);
				}
			}
		}
	}
}

std::unordered_map<std::uint64_t, TunnelBore> plan_rail_tunnels(
		const std::vector<ProcessedElement> &elements, const WorldEditor &editor,
		const RailJoins &joins)
{
	struct Track
	{
		const ProcessedWay *way;
		TrackCells raster;
	};
	std::vector<Track> tracks;
	for (const auto &element : elements)
		if (element.is_way() && level_in(element.as_way(), joins) == TrackLevel::Tunnel) {
			auto raster = track_cells(element.as_way());
			if (!raster.cells.empty())
				tracks.push_back({&element.as_way(), std::move(raster)});
		}
	std::unordered_map<std::uint64_t, std::size_t> by_id;
	std::vector<std::array<TrackEnd, 2>> track_ends;
	track_ends.reserve(tracks.size());
	for (std::size_t i = 0; i < tracks.size(); ++i) {
		by_id.emplace(tracks[i].way->id, i);
		track_ends.push_back(joins.ends(tracks[i].way->id));
	}
	const auto ends = [&](std::size_t i) -> const std::array<TrackEnd, 2> & {
		return track_ends[i];
	};
	const auto last = [&](std::size_t i) { return tracks[i].raster.cells.size() - 1; };
	const auto partner =
			[&](std::size_t i,
					std::size_t e) -> std::optional<std::pair<std::size_t, std::size_t>> {
		const auto &edge = ends(i)[e];
		if (!edge.into)
			return std::nullopt;
		const auto [other_id, at, direction] = *edge.into;
		const auto found = by_id.find(other_id);
		if (found == by_id.end())
			return std::nullopt;
		const auto o = found->second;
		const std::size_t oe = direction == 1 && at == 0		  ? 0
							   : direction == -1 && at == last(o) ? 1
																  : 2;
		if (oe > 1)
			return std::nullopt;
		const auto back_at = e == 0 ? std::size_t{0} : last(i);
		const int back_dir = e == 0 ? 1 : -1;
		const auto opposite = ends(o)[oe].into;
		if (!opposite || std::get<0>(*opposite) != tracks[i].way->id ||
				std::get<1>(*opposite) != back_at || std::get<2>(*opposite) != back_dir)
			return std::nullopt;
		return std::pair{o, oe};
	};
	const auto runs = tunnel_grade::chains(tracks.size(), partner);
	std::vector<std::pair<std::size_t, std::uint64_t>> run_sizes;
	std::vector<std::vector<std::uint64_t>> run_nodes;
	for (const auto &run : runs) {
		std::size_t cells = 0;
		std::uint64_t id = std::numeric_limits<std::uint64_t>::max();
		std::vector<std::uint64_t> nodes;
		for (const auto &[i, backwards] : run) {
			(void)backwards;
			cells += tracks[i].raster.cells.size();
			id = std::min(id, tracks[i].way->id);
			for (const auto &node : tracks[i].way->nodes)
				nodes.push_back(node.id);
		}
		run_sizes.emplace_back(cells, id);
		run_nodes.push_back(std::move(nodes));
	}
	std::unordered_map<std::uint64_t, int> solved;
	tunnel_grade::Beside beside;
	std::unordered_map<std::uint64_t, TunnelBore> result;
	for (const auto ri : tunnel_grade::planning_order(run_sizes, run_nodes)) {
		struct Piece
		{
			std::size_t track, start;
			bool backwards;
		};
		std::vector<std::pair<int, int>> path;
		std::vector<Piece> pieces;
		for (const auto &[i, backwards] : runs[ri]) {
			auto own = tracks[i].raster.cells;
			if (backwards)
				std::reverse(own.begin(), own.end());
			const bool overlap =
					!path.empty() && !own.empty() && path.back() == own.front();
			pieces.push_back(
					{i, path.size() - static_cast<std::size_t>(overlap), backwards});
			path.insert(path.end(), own.begin() + static_cast<std::ptrdiff_t>(overlap),
					own.end());
		}
		const std::size_t n = path.size();
		if (n == 0)
			continue;
		const auto at = [&](const Piece &piece, std::size_t j) {
			return piece.start + (piece.backwards ? last(piece.track) - j : j);
		};
		const auto first = pieces.front(), final = pieces.back();
		const std::array<const TrackEnd *, 2> outer{
				&ends(first.track)[first.backwards ? 1 : 0],
				&ends(final.track)[final.backwards ? 0 : 1]};
		const int depth = RAIL_TUNNEL_FLOOR_DEPTH;
		const int lowest = tunnel_grade::lowest_floor();
		std::vector<int> ground(n), low_ground(n);
		std::vector<std::optional<int>> bed(n), pins(n);
		for (std::size_t i = 0; i < n; ++i) {
			const auto [x, z] = path[i];
			ground[i] = editor.get_ground_level(x, z);
			low_ground[i] = ground[i];
			for (int dx = -WALL_RADIUS; dx <= WALL_RADIUS; ++dx)
				for (int dz = -WALL_RADIUS; dz <= WALL_RADIUS; ++dz)
					low_ground[i] = std::min(
							low_ground[i], editor.get_ground_level(x + dx, z + dz));
			bed[i] = editor.lowest_carved_bed(x, z, WALL_RADIUS);
			if (bed[i] && *bed[i] >= ground[i])
				bed[i].reset();
		}
		const std::array<bool, 2> portal{
				outer[0]->meets_surface, outer[1]->meets_surface};
		for (std::size_t e = 0; e < 2; ++e) {
			if (!portal[e])
				continue;
			const auto i = e == 0 ? std::size_t{0} : n - 1;
			int level = ground[i];
			if (outer[e]->into)
				level = editor.station_track_bed(std::get<0>(*outer[e]->into),
									  path[i].first, path[i].second)
								.value_or(level);
			level = std::max(level, lowest);
			// Rust only pins a portal when it is also a shared junction; otherwise
			// grade_line's portal constraints shape the approach without forcing it
			// to the surface at the endpoint.
			if (outer[e]->shared) {
				const auto adjacent = e == 0 ? std::min<std::size_t>(1, n - 1)
											 : n - 1 - std::min<std::size_t>(1, n - 1);
				if (!pins[i])
					pins[i] = level;
				if (!pins[adjacent])
					pins[adjacent] = level;
			}
		}
		for (const auto &piece : pieces) {
			const auto &way = *tracks[piece.track].way;
			const auto &way_ends = ends(piece.track);
			for (std::size_t e = 0; e < 2; ++e) {
				const auto j = e == 0 ? std::size_t{0} : last(piece.track);
				const auto i = at(piece, j);
				if (way_ends[e].shared && !way_ends[e].meets_surface)
					if (const auto joint = editor.station_tunnel_joint_floor(
								path[i].first, path[i].second))
						for (const auto k :
								{i == 0 ? i : i - 1, i, std::min(i + 1, n - 1)})
							if (!pins[k])
								pins[k] = std::max(*joint, lowest);
			}
			for (std::size_t j = 0; j < way.nodes.size() &&
									j < tracks[piece.track].raster.node_cells.size();
					++j)
				if (const auto it = solved.find(way.nodes[j].id); it != solved.end()) {
					const auto i = at(piece, tracks[piece.track].raster.node_cells[j]);
					pins[i] = it->second;
					if (i == 0 || i + 1 == n)
						pins[i == 0 ? std::min<std::size_t>(1, n - 1)
									: n - std::min<std::size_t>(2, n)] = it->second;
				}
		}
		for (const auto crossing : joins.edge_crossings(path)) {
			const auto lower =
					path[crossing[0]] < path[crossing[1]] ? crossing[0] : crossing[1];
			const int level = std::max(ground[lower] - depth, lowest);
			for (const auto i : crossing)
				if (!pins[i])
					pins[i] = level;
		}
		for (const auto &piece : pieces) {
			const auto id = tracks[piece.track].way->id;
			for (std::size_t j = 0; j < tracks[piece.track].raster.cells.size(); ++j) {
				const auto [x, z] = tracks[piece.track].raster.cells[j];
				if (const auto station = editor.station_tunnel_pin(id, x, z))
					pins[at(piece, j)] = station->first;
			}
		}
		std::vector<double> ceiling(n), top(n);
		std::vector<std::optional<double>> fixed(n);
		for (std::size_t i = 0; i < n; ++i) {
			ceiling[i] = std::min(bed[i].value_or(low_ground[i]), low_ground[i]) - depth;
			top[i] = bed[i] ? ceiling[i] : ground[i];
			if (pins[i])
				fixed[i] = *pins[i];
		}
		const auto bore = tunnel_grade::Bore::make(n, depth, 0.04, 0.25, lowest);
		const auto target = tunnel_grade::grade_line(ceiling, top, fixed, portal, bore);
		const auto shared = beside.pins(path, target, 2 * WALL_RADIUS, portal);
		std::vector<double> adjusted = target;
		if (std::any_of(shared.begin(), shared.end(),
					[](const auto &v) { return v.has_value(); })) {
			for (std::size_t i = 0; i < n; ++i)
				if (!fixed[i] && shared[i])
					fixed[i] = shared[i];
			adjusted = tunnel_grade::grade_line(ceiling, top, fixed, portal, bore);
		}
		const auto straight = straight_cells(path,
				outer[0]->beyond.empty() ? std::nullopt
										 : std::optional(outer[0]->beyond.front()),
				outer[1]->beyond.empty() ? std::nullopt
										 : std::optional(outer[1]->beyond.front()));
		const auto floors = rail_profile(
				straight,
				[&](std::size_t i) {
					if (pins[i])
						return std::pair{*pins[i], *pins[i]};
					const int aim = static_cast<int>(std::lround(adjusted[i]));
					const int hi = std::max(std::min(ground[i], aim + 10), lowest);
					return std::pair{std::min(std::max(aim - 10, lowest), hi), hi};
				},
				[&](std::size_t i, int y) {
					return std::abs(static_cast<double>(y) - adjusted[i]);
				},
				2.5);
		std::vector<bool> bare(n), open;
		for (std::size_t i = 0; i < n; ++i)
			bare[i] = floors[i] + INTERIOR_HEIGHT + 1 >= low_ground[i];
		open = tunnel_grade::portal_cuttings(bare, portal, tunnel_grade::CUTTING_GAP);
		std::vector<double> levels(floors.begin(), floors.end());
		beside.add(path, levels);
		for (const auto &piece : pieces) {
			const auto i = piece.track;
			const auto &way = *tracks[i].way;
			for (std::size_t j = 0;
					j < way.nodes.size() && j < tracks[i].raster.node_cells.size(); ++j)
				solved[way.nodes[j].id] =
						floors[at(piece, tracks[i].raster.node_cells[j])];
			const auto past = [&](std::size_t e) -> std::optional<int> {
				const auto end_i = at(piece, e == 0 ? 0 : last(i));
				const bool before = (e == 0) != piece.backwards;
				if (before)
					return end_i > 0 ? std::optional<int>(floors[end_i - 1])
									 : std::nullopt;
				return end_i + 1 < n ? std::optional<int>(floors[end_i + 1])
									 : std::nullopt;
			};
			TunnelBore planned;
			planned.floors.reserve(last(i) + 1);
			planned.open.reserve(last(i) + 1);
			planned.shut.reserve(last(i) + 1);
			for (std::size_t j = 0; j <= last(i); ++j) {
				const auto k = at(piece, j);
				planned.floors.push_back(floors[k]);
				planned.open.push_back(open[k]);
				planned.shut.push_back(bare[k] && !open[k]);
			}
			planned.beyond = {past(0), past(1)};
			result.emplace(way.id, std::move(planned));
		}
	}
	return result;
}

void generate_rail_tunnel_shell(WorldEditor &editor, const ProcessedWay &element,
		vector<tuple<int, int, int, bool>> &rail_tunnel_points,
		const RailJoins &rail_joins)
{
	if (!ADVTRAINS_AVAILABLE) {
		const auto track_raster = track_cells(element);
		const auto &cells = track_raster.cells;
		const std::size_t n = cells.size();
		if (n == 0)
			return;
		const auto ends = rail_joins.ends(element.id);
		std::unordered_map<std::uint64_t, TunnelBore> local_tunnels;
		const TunnelBore *network_bore = rail_joins.tunnel(element.id);
		if (!network_bore || network_bore->floors.size() != n ||
				network_bore->open.size() != n || network_bore->shut.size() != n) {
			local_tunnels =
					plan_rail_tunnels({ProcessedElement(element)}, editor, rail_joins);
			if (const auto found = local_tunnels.find(element.id);
					found != local_tunnels.end())
				network_bore = &found->second;
		}
		if (!network_bore || network_bore->floors.size() != n ||
				network_bore->open.size() != n || network_bore->shut.size() != n)
			return;
		const auto &floors = network_bore->floors;
		const auto &portal_open = network_bore->open;
		const auto &shut = network_bore->shut;
		std::vector<std::optional<std::pair<int, bool>>> station_pins(n);
		for (std::size_t i = 0; i < n; ++i) {
			const auto [x, z] = cells[i];
			station_pins[i] = editor.station_tunnel_pin(element.id, x, z);
		}
		std::optional<std::tuple<std::pair<int, int>, int>> before;
		if (!ends[0].beyond.empty())
			before = std::tuple{ends[0].beyond.front(),
					network_bore->beyond[0].value_or(floors.front())};
		std::optional<std::tuple<std::pair<int, int>, int>> after;
		if (!ends[1].beyond.empty())
			after = std::tuple{ends[1].beyond.front(),
					network_bore->beyond[1].value_or(floors.back())};
		const auto shapes = rail_shapes(cells, floors, before, after);
		const auto faces = rail_portal_faces(cells, ends);
		for (std::size_t i = 0; i < n; ++i) {
			const auto [x, z] = cells[i];
			const int floor_y = floors[i];
			if (station_pins[i] && station_pins[i]->second)
				continue;
			const int ceil_y = floor_y + INTERIOR_HEIGHT + 1;
			rail_tunnel_points.emplace_back(x, z, floor_y, i % LIGHT_INTERVAL == 0);
			if (floor_y <= world_editor::min_y())
				continue;
			const auto near_ = rail_faces_near(faces, i, n - 1);
			for (int dx = -WALL_RADIUS; dx <= WALL_RADIUS; ++dx)
				for (int dz = -WALL_RADIUS; dz <= WALL_RADIUS; ++dz) {
					if (rail_beyond_portal(near_, x + dx, z + dz))
						continue;
					const int top = editor.get_ground_level(x + dx, z + dz);
					for (int y = floor_y; y <= ceil_y; ++y) {
						const bool shell = std::abs(dx) == WALL_RADIUS ||
										   std::abs(dz) == WALL_RADIUS || y == ceil_y;
						const bool cutting =
								portal_open[i] || (!shut[i] && ceil_y >= top);
						if (shell && cutting && y > floor_y && y >= top)
							continue;
						const Block block =
								y == floor_y ? POLISHED_DEEPSLATE
								: shell		 ? rail_tunnel_shell_block(x + dx, y, z + dz)
											 : STONE_BRICKS;
						editor.set_block_absolute(
								block, x + dx, y, z + dz, nullopt, nullopt);
					}
				}
		}
		const auto &bore_shell = water_depth::bore_shell();
		const std::optional<std::vector<Block>> replace(
				std::vector<Block>(bore_shell.begin(), bore_shell.end()));
		for (std::size_t i = 0; i < n; ++i) {
			if (station_pins[i] && station_pins[i]->second)
				continue;
			if (floors[i] <= world_editor::min_y())
				continue;
			const auto [x, z] = cells[i];
			editor.set_block_absolute(POLISHED_DEEPSLATE, x, floors[i], z,
					std::optional<std::vector<Block>>{*replace}, nullopt);
			const bool lays = !(i == 0 && ends[0].shared && !ends[0].owns) &&
							  !(i + 1 == n && ends[1].shared && !ends[1].owns);
			if (lays)
				editor.set_block_absolute(shapes[i], x, floors[i] + 1, z,
						std::optional<std::vector<Block>>{*replace}, nullopt);
			editor.register_buried_rail(element.id, x, z, floors[i] + 1);
		}
		return;
	}
	const auto *plan = advtrains::get_plan(element);
	std::size_t recorded = 0;
	optional<pair<int, int>> last_recorded;
	const auto record_point = [&](int x, int z, int floor_y) {
		if (last_recorded == pair<int, int>{x, z})
			return;
		rail_tunnel_points.emplace_back(x, z, floor_y, recorded % LIGHT_INTERVAL == 0);
		++recorded;
		last_recorded = pair<int, int>{x, z};
	};
	// Rust builds subway shells one OSM segment at a time. Keep that same
	// previous/next context at shared nodes in the non-Advtrains path; the
	// connected Advtrains centerline below intentionally uses its network path.
	if (!ADVTRAINS_AVAILABLE) {
		for (std::size_t i = 1; i < element.nodes.size(); ++i) {
			const auto &prev_node = element.nodes[i - 1];
			const auto &cur_node = element.nodes[i];
			const auto points = bresenham_line(
					prev_node.x, 0, prev_node.z, cur_node.x, 0, cur_node.z);
			const auto smoothed_segment = smooth_diagonal_rails(points);
			for (std::size_t j = 0; j < smoothed_segment.size(); ++j) {
				const auto [bx, unused_y, bz] = smoothed_segment[j];
				(void)unused_y;
				const int ground_y = editor.get_ground_level(bx, bz);
				const pos_t ceil_y = ground_y - RAIL_TUNNEL_DEPTH;
				const pos_t floor_y = ceil_y - INTERIOR_HEIGHT - 1;
				record_point(bx, bz, floor_y);
				if (floor_y <= world_editor::min_y())
					continue;

				const int prev_ground =
						j > 0 ? editor.get_ground_level(
										std::get<0>(smoothed_segment[j - 1]),
										std::get<2>(smoothed_segment[j - 1]))
							  : ground_y;
				const int next_ground =
						j + 1 < smoothed_segment.size()
								? editor.get_ground_level(
										  std::get<0>(smoothed_segment[j + 1]),
										  std::get<2>(smoothed_segment[j + 1]))
								: ground_y;
				for (int dx = -WALL_RADIUS; dx <= WALL_RADIUS; ++dx)
					for (int dz = -WALL_RADIUS; dz <= WALL_RADIUS; ++dz)
						for (int y = floor_y; y <= ceil_y; ++y) {
							const bool wall_or_ceiling = std::abs(dx) == WALL_RADIUS ||
														 std::abs(dz) == WALL_RADIUS ||
														 y == ceil_y;
							const Block block =
									y == floor_y ? POLISHED_DEEPSLATE
									: wall_or_ceiling
											? rail_tunnel_shell_block(bx + dx, y, bz + dz)
											: STONE_BRICKS;
							editor.set_block_absolute(
									block, bx + dx, y, bz + dz, nullopt, nullopt);
						}

				const optional<pair<int, int>> prev =
						j > 0 ? optional<pair<int, int>>{pair<int, int>{
										std::get<0>(smoothed_segment[j - 1]),
										std::get<2>(smoothed_segment[j - 1])}}
							  : nullopt;
				const optional<pair<int, int>> next =
						j + 1 < smoothed_segment.size()
								? optional<pair<int, int>>{pair<int, int>{
										  std::get<0>(smoothed_segment[j + 1]),
										  std::get<2>(smoothed_segment[j + 1])}}
								: nullopt;
				const Block rail_block = determine_rail_with_slope(
						{bx, bz}, prev, next, prev_ground, ground_y, next_ground);
				editor.set_block_absolute(rail_block, bx, floor_y + 1, bz,
						std::optional<std::vector<Block>>(
								{STONE_BRICKS, CRACKED_STONE_BRICKS, MOSSY_STONE_BRICKS}),
						std::nullopt);
				editor.register_buried_rail(element.id, bx, bz, floor_y + 1);
			}
		}
		return;
	}
	const auto smoothed = build_connected_centerline(element);
	std::vector<int> station_profile;
	std::vector<std::optional<std::pair<int, bool>>> station_pins(smoothed.size());
	std::vector<bool> station_portal_open(smoothed.size(), false);
	std::vector<bool> station_shut(smoothed.size(), false);
	const auto station_ends = rail_joins.ends(element.id);
	std::optional<int> station_pin_low;
	for (std::size_t j = 0; j < smoothed.size(); ++j) {
		station_pins[j] = editor.station_tunnel_pin(
				element.id, smoothed[j].first, smoothed[j].second);
		if (station_pins[j])
			station_pin_low = station_pin_low
									  ? std::min(*station_pin_low, station_pins[j]->first)
									  : station_pins[j]->first;
	}
	if (station_pin_low && smoothed.size() >= 2) {
		const auto &ends = station_ends;
		const int depth = RAIL_TUNNEL_FLOOR_DEPTH;
		const int lowest = tunnel_grade::lowest_floor();
		std::vector<int> ground(smoothed.size()), surface(smoothed.size()),
				deep(smoothed.size()), low_ground(smoothed.size());
		std::vector<std::optional<int>> carved_bed(smoothed.size());
		std::vector<std::optional<int>> pins(smoothed.size());
		for (std::size_t j = 0; j < smoothed.size(); ++j) {
			ground[j] = editor.get_ground_level(smoothed[j].first, smoothed[j].second);
			low_ground[j] = ground[j];
			for (int dx = -WALL_RADIUS; dx <= WALL_RADIUS; ++dx)
				for (int dz = -WALL_RADIUS; dz <= WALL_RADIUS; ++dz)
					low_ground[j] = std::min(
							low_ground[j], editor.get_ground_level(smoothed[j].first + dx,
												   smoothed[j].second + dz));
			carved_bed[j] = editor.lowest_carved_bed(
					smoothed[j].first, smoothed[j].second, WALL_RADIUS);
			if (carved_bed[j] && *carved_bed[j] >= ground[j])
				carved_bed[j].reset();
			const int bed = carved_bed[j].value_or(low_ground[j]);
			surface[j] = std::min(low_ground[j], bed);
			deep[j] = surface[j] - depth;
		}
		for (std::size_t e = 0; e < 2; ++e) {
			const auto &end = ends[e];
			const std::size_t at = e == 0 ? 0 : smoothed.size() - 1;
			int level = end.meets_surface ? ground[at] : deep[at];
			if (!end.meets_surface) {
				const auto [x, z] = smoothed[at];
				if (const auto joint = editor.station_tunnel_joint_floor(x, z);
						joint && *joint < deep[at]) {
					level = *joint;
				}
			}
			if (end.shared) {
				const std::size_t next = e == 0 ? 1 : smoothed.size() - 2;
				pins[at] = std::max(level, lowest);
				pins[next] = std::max(level, lowest);
			}
		}
		for (const auto crossing : rail_joins.edge_crossings(smoothed)) {
			const auto lower = smoothed[crossing[0]] < smoothed[crossing[1]]
									   ? crossing[0]
									   : crossing[1];
			const int level = std::max(ground[lower] - depth, lowest);
			for (const auto i : crossing)
				if (!pins[i])
					pins[i] = level;
		}
		for (std::size_t j = 0; j < station_pins.size(); ++j)
			if (station_pins[j])
				pins[j] = station_pins[j]->first;
		const std::array<bool, 2> portal{ends[0].meets_surface, ends[1].meets_surface};
		std::vector<std::optional<double>> fixed(smoothed.size());
		std::vector<double> ceiling(smoothed.size()), top(smoothed.size());
		for (std::size_t j = 0; j < smoothed.size(); ++j) {
			ceiling[j] = deep[j];
			top[j] = carved_bed[j] ? ceiling[j] : ground[j];
			if (pins[j])
				fixed[j] = *pins[j];
		}
		const auto bore =
				tunnel_grade::Bore::make(smoothed.size(), depth, 0.04, 0.25, lowest);
		const auto target = tunnel_grade::grade_line(ceiling, top, fixed, portal, bore);
		const auto straight = straight_cells(smoothed,
				ends[0].beyond.empty() ? std::nullopt
									   : std::optional(ends[0].beyond.front()),
				ends[1].beyond.empty() ? std::nullopt
									   : std::optional(ends[1].beyond.front()));
		station_profile = rail_profile(
				straight,
				[&](std::size_t j) {
					if (pins[j])
						return std::pair{*pins[j], *pins[j]};
					const int aim = static_cast<int>(std::lround(target[j]));
					const int hi = std::max(std::min(ground[j], aim + 10), lowest);
					return std::pair{std::min(std::max(aim - 10, lowest), hi), hi};
				},
				[&](std::size_t j, int y) {
					return std::abs(static_cast<double>(y) - target[j]);
				},
				2.5);
	}
	// Preserve Rust's bore-state distinction for station-pinned/Advtrains tunnels:
	// only portal-connected bare stretches become cuttings; an isolated bare
	// stretch remains shut beneath its natural cover.
	if (smoothed.size() >= 2) {
		std::vector<bool> bare(smoothed.size(), false);
		for (std::size_t j = 0; j < smoothed.size(); ++j) {
			const auto [x, z] = smoothed[j];
			const pos_t floor_y = station_profile.empty()
										  ? (plan ? plan->heights[j]
												  : editor.get_ground_level(x,
															z) - RAIL_TUNNEL_FLOOR_DEPTH)
										  : station_profile[j];
			int low_ground = editor.get_ground_level(x, z);
			for (int dx = -WALL_RADIUS; dx <= WALL_RADIUS; ++dx)
				for (int dz = -WALL_RADIUS; dz <= WALL_RADIUS; ++dz)
					low_ground =
							std::min(low_ground, editor.get_ground_level(x + dx, z + dz));
			bare[j] = floor_y + INTERIOR_HEIGHT + 1 >= low_ground;
		}
		const std::array<bool, 2> portal{
				station_ends[0].meets_surface, station_ends[1].meets_surface};
		station_portal_open =
				tunnel_grade::portal_cuttings(bare, portal, tunnel_grade::CUTTING_GAP);
		for (std::size_t j = 0; j < bare.size(); ++j)
			station_shut[j] = bare[j] && !station_portal_open[j];
	}
	const auto station_faces = rail_portal_faces(smoothed, station_ends);
	for (size_t j = 0; j < smoothed.size(); ++j) {
		int bx = smoothed[j].first;
		int bz = smoothed[j].second;
		// Station halls own their complete bore; a second rail-tunnel shell here
		// would overwrite the hall envelope and can close its openings.
		if (station_pins[j] && station_pins[j]->second)
			continue;
		const int ground_y = editor.get_ground_level(bx, bz);
		pos_t floor_y =
				station_profile.empty()
						? (plan ? plan->heights[j] : ground_y - RAIL_TUNNEL_FLOOR_DEPTH)
						: station_profile[j];
		record_point(bx, bz, floor_y);
		const pos_t ceil_y = floor_y + INTERIOR_HEIGHT + 1;
		if (floor_y <= world_editor::min_y())
			continue;
		if (ADVTRAINS_AVAILABLE)
			advtrains::tunnel_floors.emplace_back(bx, floor_y, bz);
		const auto near_ = rail_faces_near(station_faces, j, smoothed.size() - 1);

		const int prev_ground = j > 0 ? editor.get_ground_level(smoothed[j - 1].first,
												smoothed[j - 1].second)
									  : ground_y;
		const int next_ground = j + 1 < smoothed.size()
										? editor.get_ground_level(smoothed[j + 1].first,
												  smoothed[j + 1].second)
										: ground_y;

		for (int dx = -WALL_RADIUS; dx <= WALL_RADIUS; ++dx) {
			for (int dz = -WALL_RADIUS; dz <= WALL_RADIUS; ++dz) {
				if (rail_beyond_portal(near_, bx + dx, bz + dz))
					continue;
				const int top = editor.get_ground_level(bx + dx, bz + dz);
				for (int y = floor_y; y <= ceil_y; ++y) {
					const bool wall_or_ceiling =
							dx == -WALL_RADIUS || dx == WALL_RADIUS ||
							dz == -WALL_RADIUS || dz == WALL_RADIUS || y == ceil_y;
					const bool cutting =
							station_portal_open[j] || (!station_shut[j] && ceil_y >= top);
					if (cutting && wall_or_ceiling && y > floor_y && y >= top)
						continue;
					Block block =
							y == floor_y ? POLISHED_DEEPSLATE
										 : (wall_or_ceiling ? rail_tunnel_shell_block(
																	  bx + dx, y, bz + dz)
															: STONE_BRICKS);
					editor.set_block_absolute(
							block, bx + dx, y, bz + dz, nullopt, nullopt);
				}
			}
		}

		optional<pair<int, int>> prev_xz =
				j > 0 ? optional<pair<int, int>>(smoothed[j - 1]) : nullopt;
		optional<pair<int, int>> next_xz =
				j + 1 < smoothed.size() ? optional<pair<int, int>>(smoothed[j + 1])
										: nullopt;
		const Block rail_block =
				plan ? plan->rails[j]
					 : connected_advtrains_rail(smoothed, j)
								.value_or(determine_rail_with_slope({bx, bz}, prev_xz,
										next_xz, prev_ground, ground_y, next_ground));
		editor.set_block_absolute(rail_block, bx, floor_y + 1, bz,
				std::optional<std::vector<Block>>(
						{STONE_BRICKS, CRACKED_STONE_BRICKS, MOSSY_STONE_BRICKS}),
				std::optional<std::vector<Block>>());
		editor.register_buried_rail(element.id, bx, bz, floor_y + 1);
	}
}

std::vector<highways::TunnelLight> carve_rail_tunnel_interior(
		WorldEditor &editor, const vector<tuple<int, int, int, bool>> &rail_tunnel_points)
{
	const std::optional<std::vector<Block>> carve_whitelist(std::vector<Block>{
			STONE_BRICKS, CRACKED_STONE_BRICKS, MOSSY_STONE_BRICKS, STONE});
	std::vector<v3pos_t> floors;
	std::vector<highways::TunnelLight> lights;
	std::unordered_map<std::uint64_t, bool> lantern_points;
	lantern_points.reserve(rail_tunnel_points.size());
	for (const auto &[x, z, floor_y, lantern] : rail_tunnel_points) {
		(void)floor_y;
		const auto key = (std::uint64_t(static_cast<std::uint32_t>(x)) << 32) |
						 static_cast<std::uint32_t>(z);
		lantern_points[key] = lantern_points[key] || lantern;
	}
	if (ADVTRAINS_AVAILABLE) {
		floors = advtrains::tunnel_floors;
	} else {
		for (const auto &[x, z, floor_y, lantern] : rail_tunnel_points) {
			(void)lantern;
			floors.emplace_back(x, floor_y, z);
		}
	}
	std::unordered_set<std::uint64_t> carved_points;
	carved_points.reserve(floors.size());
	for (std::size_t idx = 0; idx < floors.size(); ++idx) {
		const auto &p = floors[idx];
		const pos_t bx = p.X, bz = p.Z, floor_y = p.Y;
		const pos_t ceil_y = floor_y + INTERIOR_HEIGHT + 1;
		const auto key =
				(std::uint64_t(static_cast<std::uint32_t>(bx)) << 32) | std::uint32_t(bz);
		const bool first = carved_points.insert(key).second;
		const auto lantern_it = lantern_points.find(key);
		const bool lantern = lantern_it != lantern_points.end() && lantern_it->second;
		if (!first && !lantern)
			continue;
		if (floor_y <= world_editor::min_y())
			continue;
		if (first) {
			for (int dx = -AIR_RADIUS; dx <= AIR_RADIUS; ++dx) {
				for (int dz = -AIR_RADIUS; dz <= AIR_RADIUS; ++dz) {
					for (int y = floor_y + 1; y < ceil_y; ++y) {
						if (dx == 0 && dz == 0 && y == floor_y + 1)
							continue;
						editor.set_block_absolute(AIR, bx + dx, y, bz + dz,
								carve_whitelist, std::optional<std::vector<Block>>());
					}
				}
			}
		}
		if (lantern)
			lights.push_back({bx, bz, floor_y + 3, ceil_y + 1});
	}
	return lights;
}

void generate_railways(WorldEditor &editor, const ProcessedWay &element,
		vector<tuple<int, int, int, bool>> &rail_tunnel_points,
		const bridge_styles::BridgeOutlineIndex &bridge_outlines,
		const CoordinateBitmap &road_mask, const CoordinateBitmap &building_footprints,
		const CoordinateBitmap &rail_mask,
		const bridges::BridgeStructureMap &bridge_structures,
		const bridges::BridgeSurfaceMap &bridge_surface, const RailJoins &rail_joins)
{
	// Match Rust's track_level gate before interpreting bridge/tunnel tags. Without
	// this, non-track railway features (for example platforms or signals carrying
	// bridge=yes) could fall through into at-grade or bridge track generation.
	const auto level = level_in(element, rail_joins);
	if (!level)
		return;
	const bool surfaced = track_level(element) == TrackLevel::Tunnel;

	auto it = element.tags.find("railway");
	if (it == element.tags.end())
		return;

	const string &railway_type = it->second;
	// fm: Track completion belongs to the editor, including parallel workers.
	if (ADVTRAINS_AVAILABLE && rail_track_types().contains(railway_type) &&
			element.tags.get("area") != "yes")
		advtrains::mark_generated(element, editor);
	// ===
	if (*level == TrackLevel::Tunnel) {
		generate_rail_tunnel_shell(editor, element, rail_tunnel_points, rail_joins);
		return;
	}

	const vector<string> skip_types = {
			"proposed", "abandoned", "construction", "razed", "turntable"};
	for (const auto &s : skip_types) {
		if (railway_type == s)
			return;
	}
	if (element.nodes.size() < 2)
		return;
	if (is_rail_bridge(element) && !surfaced) {
		generate_rail_bridge(editor, element, bridge_outlines, bridge_structures,
				bridge_surface, rail_joins);
	} else {
		generate_at_grade_rail(editor, element, rail_joins, bridge_structures);
		if (catenary_wanted(element) && !surfaced) {
			// fm: Follow the selected backend's track, including native rerouting.
			const auto points = build_connected_centerline(element);
			// ===
			if (points.size() >= 2)
				generate_catenary(
						editor, points, road_mask, building_footprints, rail_mask);
		}
	}
}

void generate_railways(WorldEditor &editor, const ProcessedWay &element)
{
	const std::vector<ProcessedElement> elements{ProcessedElement(element)};
	const auto joins = RailJoins::build(elements, track_level);
	if (ADVTRAINS_AVAILABLE)
		advtrains::prepare_network(elements, editor);
	vector<tuple<int, int, int, bool>> rail_tunnel_points;
	bridge_styles::BridgeOutlineIndex bridge_outlines;
	CoordinateBitmap empty = CoordinateBitmap::new_empty();
	bridges::BridgeStructureMap bridge_structures;
	bridges::BridgeSurfaceMap bridge_surface;
	generate_railways(editor, element, rail_tunnel_points, bridge_outlines, empty, empty,
			empty, bridge_structures, bridge_surface, joins);
	if (!rail_tunnel_points.empty())
		carve_rail_tunnel_interior(editor, rail_tunnel_points);
	advtrains::finish_network(editor);
}

void generate_roller_coaster(WorldEditor &editor, const ProcessedWay &element)
{
	auto it = element.tags.find("roller_coaster");
	if (it == element.tags.end())
		return;

	if (it->second != "track")
		return;

	// Skip indoor
	if (auto it_indoor = element.tags.find("indoor");
			it_indoor != element.tags.end() && it_indoor->second == "yes") {
		return;
	}

	// Skip negative layer
	if (auto it_layer = element.tags.find("layer"); it_layer != element.tags.end()) {
		if (const auto layer_value = strict_parse::i32(it_layer->second);
				layer_value && *layer_value < 0)
			return;
	}

	const int elevation_height = 4; // 4 blocks in the air
	const int pillar_interval = 6;	// supports every 6 blocks

	if (element.nodes.size() < 2)
		return;

	for (size_t i = 1; i < element.nodes.size(); ++i) {
		XZ prev_node = element.nodes[i - 1].xz();
		XZ cur_node = element.nodes[i].xz();

		auto points =
				bresenham_line(prev_node.x, 0, prev_node.z, cur_node.x, 0, cur_node.z);
		auto smoothed_points = smooth_diagonal_rails(points);

		for (size_t j = 0; j < smoothed_points.size(); ++j) {
			int bx = get<0>(smoothed_points[j]);
			//int by = get<1>(smoothed_points[j]);
			int bz = get<2>(smoothed_points[j]);

			// Foundation at elevation_height
			editor.set_block(IRON_BLOCK, bx, elevation_height, bz, nullopt, nullopt);

			optional<pair<int, int>> prev_opt = nullopt;
			optional<pair<int, int>> next_opt = nullopt;

			if (j > 0) {
				int px = get<0>(smoothed_points[j - 1]);
				int pz = get<2>(smoothed_points[j - 1]);
				prev_opt = pair<int, int>{px, pz};
			}
			if (j + 1 < smoothed_points.size()) {
				int nx = get<0>(smoothed_points[j + 1]);
				int nz = get<2>(smoothed_points[j + 1]);
				next_opt = pair<int, int>{nx, nz};
			}

			Block rail_block = determine_rail_direction({bx, bz}, prev_opt, next_opt);
			// Place rail on top of foundation
			editor.set_block(rail_block, bx, elevation_height + 1, bz, nullopt, nullopt);

			// Place support pillars every pillar_interval blocks
			if ((bx % pillar_interval) == 0 && (bz % pillar_interval) == 0) {
				for (int y = 1; y < elevation_height; ++y) {
					editor.set_block(IRON_BLOCK, bx, y, bz, nullopt, nullopt);
				}
			}
		}
	}
}

}
}
