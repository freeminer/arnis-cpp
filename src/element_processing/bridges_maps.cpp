#include "bridges.h"
#include "bridge_towers.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <deque>
#include <functional>
#include <string>
#include <limits>
#include <numbers>
#include <optional>
#include <queue>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "../bresenham.h"
#include "../clipping.h"
#include "../rust_numeric.h"
#include "../strict_parse.h"
#include "bridge_modules.h"
#include "bridge_decks.h"
#include "highways.h"
#include "rail_track.h"
#include "road_markings.h"
#include "public_space.h"

namespace arnis::railways
{
bool is_at_grade_track(const ProcessedWay &way);
}

namespace arnis::bridges
{

namespace
{
constexpr int LAYER_HEIGHT_STEP = 6;
constexpr int FLAT_TERRAIN_DIP_THRESHOLD = 4;
constexpr float SHORT_BRIDGE_LENGTH_BLOCKS = 40.0f;
constexpr float ARCH_MIN_SPAN_BLOCKS = 30.0f;
constexpr int BRIDGE_NAME_FUSE_DISTANCE_BLOCKS = 200;
constexpr float DUAL_CARRIAGEWAY_MAX_DISTANCE_BLOCKS = 12.0f;
constexpr float DUAL_CARRIAGEWAY_HEADING_TOLERANCE_DEG = 20.0f;
constexpr int TOWER_PASS_MARGIN = 12;
constexpr double MAPPED_TOWER_APPROACH_REACH_M = 1500.0;
constexpr float SIDE_DECK_EDGE_GAP_BLOCKS = 2.0f;
constexpr int ROAD_HEADROOM = 6;
constexpr int PATH_HEADROOM = 5;
constexpr int RAIL_HEADROOM = 8;
constexpr int RIVER_HEADROOM = 4;
constexpr int STREAM_HEADROOM = 2;
constexpr int LANDING_LIFT = 2;
constexpr std::size_t ROAD_BEYOND_CELLS = 3;
constexpr int STACKED_DECK_HEADROOM = 6;
constexpr int LOWER_DECK_GAP = STACKED_DECK_HEADROOM - 1;
constexpr int DECK_STRUCTURE_DEPTH = 2;
constexpr int OBSTACLE_GRID_CELL = 64;
constexpr int RAIL_ON_DECK_REACH = 2;
constexpr float EDGE_MAX_FAN = 2.0f * std::numbers::pi_v<float> / 3.0f;
constexpr float EDGE_ROAD_MARGIN = std::numbers::pi_v<float> / 4.0f;

struct RoadOut
{
	std::pair<float, float> dir;
	bool at_grade = true;
	bool vehicular = true;
};

using DeckCell = std::pair<std::size_t, std::size_t>;

struct DeckCellHash
{
	std::size_t operator()(const DeckCell &cell) const noexcept
	{
		const auto a = std::hash<std::size_t>{}(cell.first);
		const auto b = std::hash<std::size_t>{}(cell.second);
		return a ^ (b + 0x9e3779b9u + (a << 6) + (a >> 2));
	}
};

struct DeckHold
{
	std::size_t member = 0;
	std::size_t cell = 0;
	int y = 0;
};

struct DeckCoordHash
{
	std::size_t operator()(const std::pair<int, int> &p) const noexcept
	{
		return std::hash<long long>()((static_cast<long long>(p.first) << 32) ^
									  static_cast<unsigned long long>(p.second));
	}
};

void settle_deck(std::vector<std::vector<int>> &ys,
		const std::vector<std::vector<std::pair<int, int>>> &cells,
		const std::vector<std::vector<int>> &needs, const std::vector<bool> &live,
		const std::vector<DeckHold> &input_holds)
{
	std::vector<std::size_t> lengths;
	lengths.reserve(ys.size());
	for (const auto &profile : ys)
		lengths.push_back(profile.size());
	std::unordered_map<std::pair<int, int>, std::vector<DeckCell>, DeckCoordHash> at;
	for (std::size_t m = 0; m < cells.size(); ++m) {
		if (!live[m])
			continue;
		for (std::size_t i = 0; i < std::min(cells[m].size(), lengths[m]); ++i)
			at[cells[m][i]].emplace_back(m, i);
	}
	const auto neighbours = [&](DeckCell cell) {
		std::vector<std::pair<DeckCell, int>> out;
		if (const auto it = at.find(cells[cell.first][cell.second]); it != at.end())
			for (const auto &other : it->second)
				if (other != cell)
					out.emplace_back(other, 0);
		if (cell.second > 0)
			out.push_back({{cell.first, cell.second - 1}, 1});
		if (cell.second + 1 < lengths[cell.first])
			out.push_back({{cell.first, cell.second + 1}, 1});
		return out;
	};
	struct Around
	{
		std::unordered_map<DeckCell, int, DeckCellHash> distance;
		std::unordered_map<DeckCell, DeckCell, DeckCellHash> previous;
	};
	const auto around = [&](DeckCell from, int reach) {
		Around result;
		std::deque<DeckCell> queue{from};
		result.distance.emplace(from, 0);
		while (!queue.empty()) {
			const auto cell = queue.front();
			queue.pop_front();
			const int distance = result.distance.at(cell);
			for (const auto &[next, weight] : neighbours(cell)) {
				const int candidate = distance + weight;
				const auto old = result.distance.find(next);
				if (candidate > reach ||
						(old != result.distance.end() && old->second <= candidate))
					continue;
				result.distance[next] = candidate;
				result.previous[next] = cell;
				if (weight == 0)
					queue.push_front(next);
				else
					queue.push_back(next);
			}
		}
		return result;
	};
	std::unordered_map<std::pair<int, int>, DeckHold, DeckCoordHash> hold_at;
	for (const auto &hold : input_holds) {
		if (hold.member >= cells.size() || hold.cell >= cells[hold.member].size())
			continue;
		const auto spot = cells[hold.member][hold.cell];
		auto [it, inserted] = hold_at.try_emplace(spot, hold);
		if (!inserted && hold.y < it->second.y)
			it->second = hold;
	}
	std::vector<DeckHold> holds;
	for (const auto &[spot, hold] : hold_at) {
		(void)spot;
		holds.push_back(hold);
	}
	std::sort(holds.begin(), holds.end(), [](const auto &a, const auto &b) {
		return std::tie(a.member, a.cell) < std::tie(b.member, b.cell);
	});
	const auto ease_length = [&](std::size_t member) {
		return static_cast<int>(
				std::clamp(static_cast<float>(lengths[member]) * 0.35f, 15.0f, 50.0f));
	};
	std::vector<Around> reached;
	reached.reserve(holds.size());
	for (const auto &hold : holds)
		reached.push_back(around({hold.member, hold.cell}, 2 * ease_length(hold.member)));
	const auto profile = ys;
	for (std::size_t k = 0; k < holds.size(); ++k) {
		const auto &hold = holds[k];
		if (std::abs(profile[hold.member][hold.cell] - hold.y) <= 1) {
			ys[hold.member][hold.cell] = hold.y;
			continue;
		}
		const bool down = profile[hold.member][hold.cell] > hold.y;
		const auto &distance = reached[k].distance;
		int next_hold_distance = std::numeric_limits<int>::max();
		for (std::size_t other = 0; other < holds.size(); ++other) {
			if (other == k)
				continue;
			if (const auto it = distance.find({holds[other].member, holds[other].cell});
					it != distance.end() && it->second > 3)
				next_hold_distance = std::min(next_hold_distance, it->second);
		}
		const int len =
				std::max(1, std::min(ease_length(hold.member),
									next_hold_distance == std::numeric_limits<int>::max()
											? ease_length(hold.member)
											: next_hold_distance / 2));
		int far_ = 0;
		for (const auto &[cell, d] : distance)
			if (d <= len)
				far_ = std::max(far_, d);
		if (far_ <= 0)
			continue;
		std::optional<int> rim;
		for (const auto &[cell, d] : distance) {
			if (d != far_)
				continue;
			const int y = profile[cell.first][cell.second];
			rim = rim ? (down ? std::max(*rim, y) : std::min(*rim, y)) : y;
		}
		const int level = rim.value_or(hold.y);
		for (const auto &[cell, d] : distance) {
			if (d > far_)
				continue;
			const float t = static_cast<float>(d) / static_cast<float>(far_);
			const int ramp = rust_numeric::round_i32(hold.y + (level - hold.y) * t);
			auto &y = ys[cell.first][cell.second];
			y = down ? std::min(y, ramp) : std::max(y, ramp);
		}
	}
	for (std::size_t k = 0; k < holds.size(); ++k) {
		const auto &a = holds[k];
		const auto &around_a = reached[k];
		for (std::size_t j = k + 1; j < holds.size(); ++j) {
			const auto &b = holds[j];
			const DeckCell b_cell{b.member, b.cell};
			const auto span_it = around_a.distance.find(b_cell);
			if (span_it == around_a.distance.end() || span_it->second < 2)
				continue;
			const int span = span_it->second;
			std::vector<DeckCell> path{b_cell};
			while (true) {
				const auto it = around_a.previous.find(path.back());
				if (it == around_a.previous.end())
					break;
				path.push_back(it->second);
			}
			const auto line_y = [&](DeckCell cell) {
				const int d = around_a.distance.at(cell);
				return static_cast<float>(a.y) +
					   (b.y - a.y) * static_cast<float>(d) / static_cast<float>(span);
			};
			const bool clear = std::all_of(path.begin(), path.end(), [&](DeckCell cell) {
				return static_cast<float>(needs[cell.first][cell.second]) <=
					   line_y(cell) + 1.0f;
			});
			if (!clear)
				continue;
			for (const auto cell : path) {
				const int y = std::max(rust_numeric::round_i32(line_y(cell)),
						needs[cell.first][cell.second]);
				ys[cell.first][cell.second] = std::min(ys[cell.first][cell.second], y);
			}
		}
	}
	std::vector<std::vector<int>> cap(ys.size());
	using HeapEntry = std::tuple<int, std::size_t, std::size_t>;
	std::priority_queue<HeapEntry, std::vector<HeapEntry>, std::greater<>> lower_heap;
	for (std::size_t m = 0; m < ys.size(); ++m)
		cap[m].assign(ys[m].size(), std::numeric_limits<int>::max());
	for (const auto &hold : holds) {
		if (hold.member >= cap.size() || hold.cell >= cap[hold.member].size())
			continue;
		cap[hold.member][hold.cell] = hold.y;
		lower_heap.emplace(hold.y, hold.member, hold.cell);
	}
	while (!lower_heap.empty()) {
		const auto [y, m, i] = lower_heap.top();
		lower_heap.pop();
		if (y > cap[m][i])
			continue;
		for (const auto &[next, weight] : neighbours({m, i})) {
			if (y + weight >= cap[next.first][next.second])
				continue;
			cap[next.first][next.second] = y + weight;
			lower_heap.emplace(y + weight, next.first, next.second);
		}
	}
	std::vector<std::vector<int>> lift(ys.size());
	std::priority_queue<HeapEntry> upper_heap;
	for (std::size_t m = 0; m < ys.size(); ++m) {
		lift[m].resize(ys[m].size());
		if (!live[m])
			continue;
		for (std::size_t i = 0; i < ys[m].size(); ++i) {
			lift[m][i] = std::min(ys[m][i], cap[m][i]);
			upper_heap.emplace(lift[m][i], m, i);
		}
	}
	while (!upper_heap.empty()) {
		const auto [y, m, i] = upper_heap.top();
		upper_heap.pop();
		if (y < lift[m][i])
			continue;
		for (const auto &[next, weight] : neighbours({m, i})) {
			if (y - weight <= lift[next.first][next.second])
				continue;
			lift[next.first][next.second] = y - weight;
			upper_heap.emplace(y - weight, next.first, next.second);
		}
	}
	for (std::size_t m = 0; m < ys.size(); ++m)
		if (live[m])
			ys[m] = std::move(lift[m]);
}

struct XZPairHash
{
	std::size_t operator()(const std::pair<int, int> &p) const noexcept
	{
		return std::hash<long long>()((static_cast<long long>(p.first) << 32) ^
									  static_cast<unsigned long long>(p.second));
	}
};

int effective_layer(const ProcessedWay &way);
int highway_block_range(const ProcessedWay &way, double scale);
bool is_non_vehicular_bridge_highway(const ProcessedWay &way);

struct GradeSegment
{
	float ax = 0.0f;
	float az = 0.0f;
	float bx = 0.0f;
	float bz = 0.0f;
	float reach = 0.0f;
	int headroom = 0;
	bool must_clear = false;
	std::size_t way = 0;
};

int div_euclid(int value, int divisor)
{
	int quotient = value / divisor;
	if (value % divisor < 0)
		--quotient;
	return quotient;
}

std::int64_t dist2(std::pair<int, int> a, std::pair<int, int> b)
{
	const auto dx = static_cast<std::int64_t>(a.first) - b.first;
	const auto dz = static_cast<std::int64_t>(a.second) - b.second;
	return dx * dx + dz * dz;
}

std::optional<std::tuple<int, int, bool>> grade_obstacle(
		const ProcessedWay &way, double scale)
{
	if (way.nodes.size() < 2 || way.tags.get("area") == "yes" ||
			way.tags.get("indoor") == "yes")
		return std::nullopt;
	const auto highway = way.tags.get("highway");
	if (!highway.empty()) {
		const auto level = way.tags.get("level");
		const auto parsed_level = strict_parse::i32(level);
		const bool below_ground =
				way.tags.get("tunnel") == "yes" || (parsed_level && *parsed_level < 0);
		const auto excluded = highway == "street_lamp" || highway == "crossing" ||
							  highway == "bus_stop" || highway == "proposed" ||
							  highway == "construction" || highway == "razed" ||
							  highway == "abandoned" || highway == "elevator" ||
							  highway == "platform" || highway == "corridor";
		if (is_bridge_way(way) || below_ground || effective_layer(way) > 0 || excluded)
			return std::nullopt;
		const bool path = is_non_vehicular_bridge_highway(way) || highway == "track";
		const int headroom = path ? PATH_HEADROOM : ROAD_HEADROOM;
		return std::tuple{highway_block_range(way, scale), headroom, !path};
	}

	const auto railway = way.tags.get("railway");
	if (railways::is_at_grade_track(way)) {
		const bool must_clear = railway != "miniature";
		const int headroom = railway == "tram" ? ROAD_HEADROOM
							 : must_clear	   ? RAIL_HEADROOM
											   : PATH_HEADROOM;
		return std::tuple{1, headroom, must_clear};
	}
	return std::nullopt;
}

std::optional<int> waterway_clearance(const ProcessedWay &way)
{
	if (way.nodes.size() < 2 || way.tags.get("area") == "yes")
		return std::nullopt;
	const auto tunnel = way.tags.get("tunnel");
	if (!tunnel.empty() && tunnel != "no")
		return std::nullopt;
	const auto waterway = way.tags.get("waterway");
	if (waterway == "river" || waterway == "canal")
		return RIVER_HEADROOM;
	if (waterway == "stream")
		return STREAM_HEADROOM;
	return std::nullopt;
}

float point_segment_distance(float px, float pz, const GradeSegment &segment)
{
	const float dx = segment.bx - segment.ax;
	const float dz = segment.bz - segment.az;
	const float length_squared = dx * dx + dz * dz;
	const float t =
			length_squared > 0.0f
					? std::clamp(((px - segment.ax) * dx + (pz - segment.az) * dz) /
										 length_squared,
							  0.0f, 1.0f)
					: 0.0f;
	const float ox = px - (segment.ax + t * dx);
	const float oz = pz - (segment.az + t * dz);
	return std::sqrt(ox * ox + oz * oz);
}

bool crosses_segment(float hx, float hz, const GradeSegment &segment)
{
	const float sx = segment.bx - segment.ax;
	const float sz = segment.bz - segment.az;
	const float norms = std::sqrt(hx * hx + hz * hz) * std::sqrt(sx * sx + sz * sz);
	return norms <= 0.0f || std::abs(hx * sx + hz * sz) / norms < 0.866f;
}

struct GradeObstacleIndex
{
	std::vector<const ProcessedWay *> ways;
	std::vector<GradeSegment> segments;
	std::unordered_map<std::pair<int, int>, std::vector<std::size_t>, XZPairHash> buckets;

	void build(const std::vector<ProcessedElement> &elements, double scale, int min_x,
			int min_z, int max_x, int max_z)
	{
		for (const auto &element : elements) {
			if (!element.is_way())
				continue;
			const auto &way = element.as_way();
			const auto obstacle = grade_obstacle(way, scale);
			const auto water_clearance = waterway_clearance(way);
			if (!obstacle && !water_clearance)
				continue;
			const int half_width = obstacle ? std::get<0>(*obstacle) : 0;
			const float reach = static_cast<float>(half_width) + 0.5f;
			const int padding = half_width + 1;
			const int headroom = obstacle ? std::get<1>(*obstacle) : *water_clearance;
			const bool must_clear = obstacle && std::get<2>(*obstacle);
			std::optional<std::size_t> way_index;
			for (std::size_t i = 1; i < way.nodes.size(); ++i) {
				const auto &a = way.nodes[i - 1];
				const auto &b = way.nodes[i];
				const int x0 = std::min(a.x, b.x) - padding;
				const int x1 = std::max(a.x, b.x) + padding;
				const int z0 = std::min(a.z, b.z) - padding;
				const int z1 = std::max(a.z, b.z) + padding;
				if (x1 < min_x || x0 > max_x || z1 < min_z || z0 > max_z)
					continue;
				if (!way_index) {
					ways.push_back(&way);
					way_index = ways.size() - 1;
				}
				const auto segment_index = segments.size();
				segments.push_back({static_cast<float>(a.x), static_cast<float>(a.z),
						static_cast<float>(b.x), static_cast<float>(b.z), reach, headroom,
						must_clear, *way_index});
				for (int bx = div_euclid(x0, OBSTACLE_GRID_CELL);
						bx <= div_euclid(x1, OBSTACLE_GRID_CELL); ++bx) {
					for (int bz = div_euclid(z0, OBSTACLE_GRID_CELL);
							bz <= div_euclid(z1, OBSTACLE_GRID_CELL); ++bz)
						buckets[{bx, bz}].push_back(segment_index);
				}
			}
		}
	}

	const std::vector<std::size_t> *at(int x, int z) const
	{
		const auto it = buckets.find(
				{div_euclid(x, OBSTACLE_GRID_CELL), div_euclid(z, OBSTACLE_GRID_CELL)});
		return it == buckets.end() ? nullptr : &it->second;
	}
};

class UnionFind
{
public:
	explicit UnionFind(std::size_t n) : parent_(n), rank_(n, 0)
	{
		for (std::size_t i = 0; i < n; ++i)
			parent_[i] = i;
	}

	std::size_t find(std::size_t i)
	{
		while (parent_[i] != i) {
			parent_[i] = parent_[parent_[i]];
			i = parent_[i];
		}
		return i;
	}

	void unite(std::size_t a, std::size_t b)
	{
		const auto ra = find(a);
		const auto rb = find(b);
		if (ra == rb)
			return;
		if (rank_[ra] < rank_[rb]) {
			parent_[ra] = rb;
		} else if (rank_[ra] > rank_[rb]) {
			parent_[rb] = ra;
		} else {
			parent_[rb] = ra;
			++rank_[ra];
		}
	}

private:
	std::vector<std::size_t> parent_;
	std::vector<unsigned char> rank_;
};

int effective_layer(const ProcessedWay &way)
{
	const auto it = way.tags.find("layer");
	if (it == way.tags.end())
		return is_bridge_way(way) ? 1 : 0;
	return std::max(
			0, strict_parse::i32(it->second).value_or(is_bridge_way(way) ? 1 : 0));
}

int highway_block_range(const ProcessedWay &way, double scale)
{
	const auto highway = way.tags.find("highway");
	return arnis::highways::highway_block_range(
			highway == way.tags.end() ? "" : highway->second, way.tags, scale);
}

bool is_ramp_candidate(const ProcessedWay &way)
{
	if (is_bridge_way(way))
		return false;
	if (way.tags.get("indoor") == "yes")
		return false;
	if (const auto it = way.tags.find("embankment");
			it != way.tags.end() && it->second != "no")
		return true;
	if (way.tags.get("man_made") == "embankment")
		return true;
	const auto layer = strict_parse::i32(way.tags.get("layer"));
	return layer && *layer >= 1;
}

std::size_t way_length_blocks(const ProcessedWay &way)
{
	std::size_t total = 0;
	for (std::size_t i = 1; i < way.nodes.size(); ++i) {
		const auto &a = way.nodes[i - 1];
		const auto &b = way.nodes[i];
		const float dx = static_cast<float>(b.x - a.x);
		const float dz = static_cast<float>(b.z - a.z);
		total += static_cast<std::size_t>(std::sqrt(dx * dx + dz * dz));
	}
	return total;
}

std::array<int, 4> way_bbox(const ProcessedWay &way)
{
	std::array<int, 4> bounds{std::numeric_limits<int>::max(),
			std::numeric_limits<int>::max(), std::numeric_limits<int>::lowest(),
			std::numeric_limits<int>::lowest()};
	for (const auto &node : way.nodes) {
		bounds[0] = std::min(bounds[0], node.x);
		bounds[1] = std::min(bounds[1], node.z);
		bounds[2] = std::max(bounds[2], node.x);
		bounds[3] = std::max(bounds[3], node.z);
	}
	return bounds;
}

bool bboxes_touch(const std::array<int, 4> &a, const std::array<int, 4> &b, int margin)
{
	return a[0] - margin <= b[2] && b[0] - margin <= a[2] && a[1] - margin <= b[3] &&
		   b[1] - margin <= a[3];
}

bool is_non_vehicular_bridge_highway(const ProcessedWay &way)
{
	const auto highway = way.tags.get("highway");
	return highway == "footway" || highway == "pedestrian" || highway == "path" ||
		   highway == "cycleway" || highway == "bridleway" || highway == "steps";
}

bool meets_a_deck(const ProcessedWay &way)
{
	const auto highway = way.tags.get("highway");
	const auto tunnel = way.tags.get("tunnel");
	const auto indoor = way.tags.get("indoor");
	const bool excluded = highway == "steps" || highway == "elevator" ||
						  highway == "corridor" || highway == "platform" ||
						  highway == "construction" || highway == "proposed" ||
						  highway == "abandoned" || highway == "razed";
	return !excluded && (tunnel.empty() || tunnel == "no") &&
		   (indoor.empty() || indoor == "no");
}

std::optional<int> road_level_beyond(const WorldEditor &editor, const ProcessedWay &road,
		const std::pair<int, int> &endpoint,
		const highways::HighwayConnectivity &connectivity, double scale)
{
	const auto profile = highways::road_profile(editor, road,
			highway_block_range(road, scale), connectivity,
			[](int, int) -> std::optional<int> { return std::nullopt; });
	if (profile.empty())
		return std::nullopt;
	const std::size_t last = profile.size() - 1;
	const bool at_start = road.nodes.front().x == endpoint.first &&
						  road.nodes.front().z == endpoint.second;
	const std::size_t offset = std::min(ROAD_BEYOND_CELLS, last);
	return profile[at_start ? offset : last - offset];
}

std::vector<std::pair<float, float>> leaving_dirs(
		const std::vector<ProcessedNode> &nodes, std::size_t k)
{
	std::vector<std::pair<float, float>> result;
	if (k >= nodes.size())
		return result;
	const auto first_clear = [&](int direction) {
		std::optional<std::pair<float, float>> last;
		for (auto i = static_cast<std::int64_t>(k) + direction;
				i >= 0 && i < static_cast<std::int64_t>(nodes.size()); i += direction) {
			const float dx = static_cast<float>(nodes[i].x - nodes[k].x);
			const float dz = static_cast<float>(nodes[i].z - nodes[k].z);
			const float length = std::hypot(dx, dz);
			if (length <= 0.0f)
				continue;
			last = std::pair{dx / length, dz / length};
			if (length >= 3.0f)
				break;
		}
		return last;
	};
	const auto forward = first_clear(1);
	const auto backward = first_clear(-1);
	if (forward)
		result.push_back(*forward);
	if (backward)
		result.push_back(*backward);
	return result;
}

std::optional<std::pair<BridgeRampInfo::Fork, std::uint64_t>> ramp_fork_at(
		const ProcessedWay &way, std::size_t start,
		const std::vector<const ProcessedWay *> &others, double scale)
{
	const auto flow = [](const ProcessedWay &candidate,
							  std::size_t edge) -> std::optional<int> {
		const auto type = highways::surface_highway_type(candidate);
		if (!type || !highways::is_carriageway(*type))
			return std::nullopt;
		const int sign = road_markings::oneway_sign(*type, candidate.tags);
		if (sign == 0)
			return std::nullopt;
		return edge == 0 ? sign : -sign;
	};
	if (start >= way.nodes.size())
		return std::nullopt;
	const auto direction = flow(way, start);
	const auto directions = leaving_dirs(way.nodes, start);
	if (!direction || directions.empty())
		return std::nullopt;
	const auto [dx, dz] = directions.front();
	const int half = highway_block_range(way, scale);
	const float length = static_cast<float>(way_length_blocks(way));
	std::optional<std::pair<BridgeRampInfo::Fork, std::uint64_t>> found;
	for (const auto *other : others) {
		if (!other || other->nodes.size() != 2 ||
				!element_processing::public_space::at_grade(*other))
			continue;
		const auto &foot = way.nodes[start];
		const std::size_t edge = static_cast<std::size_t>(
				other->nodes[0].x != foot.x || other->nodes[0].z != foot.z);
		const float other_length = static_cast<float>(way_length_blocks(*other));
		const int other_half = highway_block_range(*other, scale);
		const auto other_flow = flow(*other, edge);
		if (other->nodes[edge].id != foot.id || !other_flow ||
				*other_flow != *direction || other_length < length || other_half < half ||
				other_length > length + static_cast<float>(half + 1) ||
				other_length > 4.0f * static_cast<float>(2 * half + 1))
			continue;
		const auto arms = leaving_dirs(other->nodes, edge);
		if (arms.empty())
			continue;
		const auto [ux, uz] = arms.front();
		if (dx * ux + dz * uz < 0.5f ||
				std::abs(dx * uz - dz * ux) * length < static_cast<float>(half + 1))
			continue;
		const float norm = std::hypot(ux - dx, uz - dz);
		if (norm <= 0.0f)
			continue;
		BridgeRampInfo::Fork fork;
		fork.foot = {foot.x, foot.z};
		fork.normal = {(ux - dx) / norm, (uz - dz) / norm};
		fork.ramp = {dx, dz};
		fork.road = {ux, uz};
		fork.length = length;
		fork.half = static_cast<float>(other_half) + 0.5f;
		if (found)
			return std::nullopt; // Fork geometry must have one unambiguous arm.
		found = std::pair{fork, other->id};
	}
	return found;
}

bool leaves_outside(const std::vector<std::pair<float, float>> &decks,
		const std::vector<std::pair<float, float>> &roads)
{
	if (decks.empty())
		return false;
	constexpr float tau = 2.0f * std::numbers::pi_v<float>;
	std::vector<float> angles;
	angles.reserve(decks.size());
	for (const auto &[x, z] : decks)
		angles.push_back(std::atan2(z, x));
	std::sort(angles.begin(), angles.end());
	float from = angles.front();
	float gap = -1.0f;
	for (std::size_t i = 0; i < angles.size(); ++i) {
		const float next = i + 1 < angles.size() ? angles[i + 1] : angles.front() + tau;
		if (next - angles[i] > gap) {
			from = angles[i];
			gap = next - angles[i];
		}
	}
	if (tau - gap > EDGE_MAX_FAN)
		return false;
	return std::any_of(roads.begin(), roads.end(), [&](const auto &road) {
		float offset = std::fmod(std::atan2(road.second, road.first) - from, tau);
		if (offset < 0.0f)
			offset += tau;
		return offset >= EDGE_ROAD_MARGIN && offset <= gap - EDGE_ROAD_MARGIN;
	});
}

std::vector<std::pair<float, float>> coverage_samples(const ProcessedWay &way)
{
	if (way.nodes.size() < 2) {
		std::vector<std::pair<float, float>> points;
		for (const auto &node : way.nodes)
			points.emplace_back(static_cast<float>(node.x), static_cast<float>(node.z));
		return points;
	}
	std::vector<float> cumulative(way.nodes.size(), 0.0f);
	for (std::size_t i = 1; i < way.nodes.size(); ++i) {
		const float dx = static_cast<float>(way.nodes[i].x - way.nodes[i - 1].x);
		const float dz = static_cast<float>(way.nodes[i].z - way.nodes[i - 1].z);
		cumulative[i] = cumulative[i - 1] + std::sqrt(dx * dx + dz * dz);
	}
	std::vector<std::pair<float, float>> points;
	points.reserve(5);
	for (const float fraction : {0.0f, 0.25f, 0.5f, 0.75f, 1.0f}) {
		const float target = cumulative.back() * fraction;
		std::size_t segment = 0;
		while (segment + 1 < cumulative.size() - 1 && cumulative[segment + 1] < target)
			++segment;
		const float length =
				std::max(1e-6f, cumulative[segment + 1] - cumulative[segment]);
		const float t = std::clamp((target - cumulative[segment]) / length, 0.0f, 1.0f);
		const auto &a = way.nodes[segment];
		const auto &b = way.nodes[segment + 1];
		points.emplace_back(a.x + t * static_cast<float>(b.x - a.x),
				a.z + t * static_cast<float>(b.z - a.z));
	}
	return points;
}

bool is_monotonic(const std::vector<float> &values, float tolerance)
{
	if (values.size() < 2)
		return true;
	const bool rising = values.back() >= values.front();
	float extreme = values.front();
	for (const float value : values) {
		if (rising) {
			if (value < extreme - tolerance)
				return false;
			extreme = std::max(extreme, value);
		} else {
			if (value > extreme + tolerance)
				return false;
			extreme = std::min(extreme, value);
		}
	}
	return true;
}

std::vector<std::pair<float, float>> upper_hull(
		std::vector<std::pair<float, float>> points)
{
	std::sort(points.begin(), points.end(), [](const auto &a, const auto &b) {
		return a.first < b.first || (a.first == b.first && a.second > b.second);
	});
	std::vector<std::pair<float, float>> hull;
	for (const auto &point : points) {
		if (!hull.empty() && std::abs(hull.back().first - point.first) < 1e-4f)
			continue;
		while (hull.size() >= 2) {
			const auto &origin = hull[hull.size() - 2];
			const auto &last = hull.back();
			const float cross =
					(last.first - origin.first) * (point.second - origin.second) -
					(last.second - origin.second) * (point.first - origin.first);
			if (cross >= 0.0f)
				hull.pop_back();
			else
				break;
		}
		hull.push_back(point);
	}
	return hull;
}

float hull_at(const std::vector<std::pair<float, float>> &hull, float u)
{
	if (hull.empty())
		return 0.0f;
	if (hull.size() == 1 || u <= hull.front().first)
		return hull.front().second;
	if (u >= hull.back().first)
		return hull.back().second;
	const auto upper = std::upper_bound(hull.begin(), hull.end(), u,
			[](float value, const auto &point) { return value < point.first; });
	const auto &b = *upper;
	const auto &a = *(upper - 1);
	return a.second +
		   (b.second - a.second) * (u - a.first) / std::max(1e-6f, b.first - a.first);
}

float lateral_offset_to_way(float px, float pz, const ProcessedWay &way)
{
	float best = std::numeric_limits<float>::max();
	for (std::size_t i = 1; i < way.nodes.size(); ++i) {
		const float ax = static_cast<float>(way.nodes[i - 1].x);
		const float az = static_cast<float>(way.nodes[i - 1].z);
		const float dx = static_cast<float>(way.nodes[i].x - way.nodes[i - 1].x);
		const float dz = static_cast<float>(way.nodes[i].z - way.nodes[i - 1].z);
		const float length_squared = dx * dx + dz * dz;
		const float t =
				length_squared > 0.0f
						? std::clamp(((px - ax) * dx + (pz - az) * dz) / length_squared,
								  0.0f, 1.0f)
						: 0.0f;
		const float ox = px - (ax + t * dx);
		const float oz = pz - (az + t * dz);
		best = std::min(best, std::sqrt(ox * ox + oz * oz));
	}
	return best;
}

std::pair<int, int> centroid(const ProcessedWay &way)
{
	if (way.nodes.empty())
		return {0, 0};
	long long sx = 0;
	long long sz = 0;
	for (const auto &node : way.nodes) {
		sx += node.x;
		sz += node.z;
	}
	const auto n = static_cast<long long>(way.nodes.size());
	return {static_cast<int>(sx / n), static_cast<int>(sz / n)};
}

} // namespace

std::vector<std::pair<int, int>> way_cells(const ProcessedWay &way)
{
	std::vector<std::pair<int, int>> cells;
	for (std::size_t segment = 1; segment < way.nodes.size(); ++segment) {
		const auto points = bresenham_line(way.nodes[segment - 1].x, 0,
				way.nodes[segment - 1].z, way.nodes[segment].x, 0, way.nodes[segment].z);
		const std::size_t skip = segment > 1 ? 1 : 0;
		for (std::size_t i = skip; i < points.size(); ++i)
			cells.emplace_back(std::get<0>(points[i]), std::get<2>(points[i]));
	}
	return cells;
}

namespace
{

std::optional<float> heading_deg(const ProcessedWay &way)
{
	if (way.nodes.size() < 2)
		return std::nullopt;
	const auto &s = way.nodes.front();
	const auto &e = way.nodes.back();
	const float dx = static_cast<float>(e.x - s.x);
	const float dz = static_cast<float>(e.z - s.z);
	if (dx == 0.0f && dz == 0.0f)
		return std::nullopt;
	constexpr float pi = 3.14159265358979323846f;
	return std::atan2(dz, dx) * 180.0f / pi;
}

bool headings_parallel(const ProcessedWay &a, const ProcessedWay &b)
{
	const auto ha = heading_deg(a);
	const auto hb = heading_deg(b);
	if (!ha || !hb)
		return false;
	float diff = std::fmod(std::abs(*ha - *hb), 360.0f);
	if (diff > 180.0f)
		diff = 360.0f - diff;
	return diff <= DUAL_CARRIAGEWAY_HEADING_TOLERANCE_DEG ||
		   std::abs(180.0f - diff) <= DUAL_CARRIAGEWAY_HEADING_TOLERANCE_DEG;
}

bool rails_side_by_side(const ProcessedWay &a, const ProcessedWay &b)
{
	if (effective_layer(a) != effective_layer(b) || !headings_parallel(a, b))
		return false;
	const ProcessedWay *short_way = &a;
	const ProcessedWay *long_way = &b;
	if (way_length_blocks(a) > way_length_blocks(b))
		std::swap(short_way, long_way);
	const auto samples = coverage_samples(*short_way);
	if (samples.empty())
		return false;
	const float reach = static_cast<float>(2 * railways::RAIL_DECK_HALF_WIDTH + 1 +
										   railways::RAIL_DECK_GAP_FILL) +
						0.5f;
	const auto alongside =
			std::count_if(samples.begin(), samples.end(), [&](const auto &p) {
				return lateral_offset_to_way(p.first, p.second, *long_way) <= reach;
			});
	return alongside * 2 > static_cast<std::ptrdiff_t>(samples.size());
}

// Parallel bridge ways form one structure when their sampled footprints run
// alongside each other. Across layers, require the actual deck edges to touch;
// on the same layer, allow the wider tolerance used for split carriageways.
bool side_by_side(const ProcessedWay &a, const ProcessedWay &b, double scale)
{
	if (!heading_deg(a) || !heading_deg(b) || !headings_parallel(a, b))
		return false;
	const bool same_layer = effective_layer(a) == effective_layer(b);
	const float touching = static_cast<float>((highway_block_range(a, scale) +
											   highway_block_range(b, scale) + 1)) +
						   SIDE_DECK_EDGE_GAP_BLOCKS;
	const float max_distance =
			same_layer ? std::max(touching, DUAL_CARRIAGEWAY_MAX_DISTANCE_BLOCKS)
					   : touching;
	const ProcessedWay *short_way = &a;
	const ProcessedWay *long_way = &b;
	if (way_length_blocks(a) > way_length_blocks(b))
		std::swap(short_way, long_way);
	const auto samples = coverage_samples(*short_way);
	if (samples.empty())
		return false;
	float offset_sum = 0.0f;
	std::size_t alongside = 0;
	for (const auto &[x, z] : samples) {
		const float offset = lateral_offset_to_way(x, z, *long_way);
		offset_sum += offset;
		if (offset <= max_distance)
			++alongside;
	}
	if (same_layer)
		return alongside * 2 > samples.size();
	const float mean = offset_sum / static_cast<float>(samples.size());
	return alongside == samples.size() && mean >= 1.5f;
}

std::optional<int> decide_internal_ramp(const std::pair<int, int> &xz, int deck_y,
		const std::unordered_map<std::pair<int, int>, std::size_t, XZPairHash>
				&node_members,
		const std::unordered_map<std::pair<int, int>, bool, XZPairHash>
				&boundary_with_external_ramp,
		const WorldEditor &editor)
{
	const auto count_it = node_members.find(xz);
	if (count_it != node_members.end() && count_it->second > 1)
		return std::nullopt;
	const auto ramp_it = boundary_with_external_ramp.find(xz);
	if (ramp_it != boundary_with_external_ramp.end() && ramp_it->second)
		return std::nullopt;
	const int ground_y = editor.get_ground_level(xz.first, xz.second);
	return deck_y > ground_y ? std::optional<int>(ground_y) : std::nullopt;
}

bridge_styles::BridgeStyle majority_style(const std::vector<std::size_t> &group_indices,
		const std::vector<const ProcessedWay *> &bridge_ways,
		const bridge_styles::BridgeOutlineIndex &outlines)
{
	std::unordered_map<bridge_styles::BridgeStyle, std::size_t> counts;
	for (const auto &idx : group_indices) {
		const auto style = bridge_styles::resolve_bridge_style_with_outline(
				*bridge_ways[idx], outlines);
		++counts[style];
	}
	const bridge_styles::BridgeStyle priority[] = {
			bridge_styles::BridgeStyle::Suspension,
			bridge_styles::BridgeStyle::CableStayed,
			bridge_styles::BridgeStyle::Arch,
			bridge_styles::BridgeStyle::Truss,
			bridge_styles::BridgeStyle::Covered,
			bridge_styles::BridgeStyle::Boardwalk,
			bridge_styles::BridgeStyle::Beam,
	};
	bridge_styles::BridgeStyle best = bridge_styles::BridgeStyle::Beam;
	std::size_t best_count = 0;
	for (const auto &style : priority) {
		const auto count = counts[style];
		if (count > best_count) {
			best = style;
			best_count = count;
		}
	}
	return best;
}

bool past_way_end(float px, float pz, const ProcessedWay &way)
{
	const auto past = [](float x, float z, const ProcessedNode &end, auto begin,
							  auto finish) {
		const auto inward = std::find_if(begin, finish,
				[&](const auto &node) { return node.x != end.x || node.z != end.z; });
		if (inward == finish)
			return false;
		const float dx = static_cast<float>(end.x - inward->x);
		const float dz = static_cast<float>(end.z - inward->z);
		return ((x - end.x) * dx + (z - end.z) * dz) / std::hypot(dx, dz) > 1.0f;
	};
	if (way.nodes.empty())
		return false;
	return past(px, pz, way.nodes.front(), way.nodes.begin(), way.nodes.end()) ||
		   past(px, pz, way.nodes.back(), way.nodes.rbegin(), way.nodes.rend());
}

bool continues_past(const ProcessedWay &way, const ProcessedWay &other)
{
	if (way.nodes.empty() || other.nodes.empty())
		return false;
	const auto &a = way.nodes.front();
	const auto &b = way.nodes.back();
	for (const auto &[joint, far_] : {std::pair{&a, &b}, std::pair{&b, &a}}) {
		if (!std::any_of(other.nodes.begin(), other.nodes.end(), [&](const auto &end) {
				return end.x == joint->x && end.z == joint->z;
			}))
			continue;
		if (past_way_end(far_->x, far_->z, other))
			return true;
	}
	return false;
}

constexpr float RAMP_RUN_PER_BLOCK = 8.0f;

std::vector<int> ramp_profile(
		const std::vector<int> &ground, int deck_y, bool bridge_side_at_start)
{
	if (ground.empty())
		return {};
	const int foot = bridge_side_at_start ? ground.back() : ground.front();
	const float last = static_cast<float>(std::max<std::size_t>(1, ground.size() - 1));
	const float fall = std::max((deck_y - foot) / last, 1.0f / RAMP_RUN_PER_BLOCK);
	std::vector<int> ys;
	ys.reserve(ground.size());
	for (std::size_t i = 0; i < ground.size(); ++i) {
		const auto from_deck = bridge_side_at_start ? i : ground.size() - 1 - i;
		const int grade =
				rust_numeric::round_i32(deck_y - fall * static_cast<float>(from_deck));
		ys.push_back(std::max(grade, ground[i]));
	}
	return ys;
}
}

bool is_bridge_way(const ProcessedWay &way)
{
	if (way.tags.get("indoor") == "yes")
		return false;
	if (way.tags.get("aeroway") == "jet_bridge")
		return false;
	const auto it = way.tags.find("bridge");
	return it != way.tags.end() && it->second != "no";
}

int BridgeMemberInfo::y_at(
		std::size_t tds, std::size_t total_bresenham, std::size_t ramp_length) const
{
	if (!ys.empty())
		return ys[std::min(tds, ys.size() - 1)];
	if (total_bresenham == 0)
		return deck_y;
	const auto last_idx = total_bresenham - 1;
	const float denom = static_cast<float>(std::max<std::size_t>(1, ramp_length - 1));
	if (start_internal_ramp && tds < ramp_length) {
		const float t = std::min(1.0f, static_cast<float>(tds) / denom);
		return rust_numeric::round_i32(
				*start_internal_ramp + (deck_y - *start_internal_ramp) * t);
	}
	const auto dist_from_end = last_idx > tds ? last_idx - tds : 0;
	if (end_internal_ramp && dist_from_end < ramp_length) {
		const float t = std::min(1.0f, static_cast<float>(dist_from_end) / denom);
		return rust_numeric::round_i32(
				*end_internal_ramp + (deck_y - *end_internal_ramp) * t);
	}
	return deck_y;
}

int BridgeMemberInfo::drive_y_at(std::size_t tds) const
{
	if (!carried_ys.empty())
		return carried_ys[std::min(tds, carried_ys.size() - 1)];
	const std::size_t cells = std::max<std::size_t>(tds + 1, ys.size());
	return y_at(tds, cells, cells);
}

int BridgeRampInfo::y_at(std::size_t tds) const
{
	return ys.empty() ? 0 : ys[std::min(tds, ys.size() - 1)];
}

bool BridgeRampInfo::beside_road(int x, int z) const
{
	if (!fork)
		return false;
	const float dx = static_cast<float>(x - fork->foot.first);
	const float dz = static_cast<float>(z - fork->foot.second);
	const float along = dx * fork->road.first + dz * fork->road.second;
	const float across = std::abs(dx * fork->road.second - dz * fork->road.first);
	const float side = dx * fork->normal.first + dz * fork->normal.second;
	const float ramp_distance = std::abs(dx * fork->ramp.second - dz * fork->ramp.first);
	return along > 0.0f && along <= fork->length + fork->half && across <= fork->half &&
		   side >= -0.5f && ramp_distance > 0.5f;
}

float BridgeRampInfo::rail_distance(int x, int z, float px, float pz, float full) const
{
	if (!fork)
		return full;
	const float dot = fork->normal.first * px + fork->normal.second * pz;
	if (dot <= 0.0f)
		return full;
	const float dx = static_cast<float>(x - fork->foot.first);
	const float dz = static_cast<float>(z - fork->foot.second);
	const float side = dx * fork->normal.first + dz * fork->normal.second;
	return std::clamp(-side / dot, 0.0f, full);
}

bool BridgeRampInfo::blocks_lane(int x, int z) const
{
	if (!fork)
		return false;
	const float dx = static_cast<float>(x - fork->foot.first);
	const float dz = static_cast<float>(z - fork->foot.second);
	const float across = std::abs(dx * fork->road.second - dz * fork->road.first);
	const float ramp_distance = std::abs(dx * fork->ramp.second - dz * fork->ramp.first);
	return across < 1.25f || ramp_distance < 1.25f;
}

BridgeStructureMap BridgeStructureMap::build(
		const std::vector<ProcessedElement> &elements, const WorldEditor &editor,
		double scale)
{
	const auto outlines = bridge_styles::BridgeOutlineIndex::build(elements);
	return build(elements, editor, outlines, scale);
}

BridgeStructureMap BridgeStructureMap::build(
		const std::vector<ProcessedElement> &elements, const WorldEditor &editor,
		const bridge_styles::BridgeOutlineIndex &outlines, double scale)
{
	const auto connectivity = highways::build_highway_connectivity_map(elements, scale);
	return build(elements, editor, connectivity, outlines, scale);
}

BridgeStructureMap BridgeStructureMap::build(
		const std::vector<ProcessedElement> &elements, const WorldEditor &editor,
		const highways::HighwayConnectivity &connectivity,
		const bridge_styles::BridgeOutlineIndex &outlines, double scale)
{
	BridgeStructureMap result;
	const auto mapped_supports = bridge_towers::collect(elements, editor, scale);
	std::vector<const ProcessedWay *> bridge_ways;
	std::vector<const ProcessedWay *> other_highway_ways;
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (way.nodes.size() < 2 || !way.tags.contains("highway"))
			continue;
		if (is_bridge_way(way))
			bridge_ways.push_back(&way);
		else
			other_highway_ways.push_back(&way);
	}
	std::unordered_set<std::string> mapped_tower_bridge_names;
	if (!mapped_supports.towers.empty()) {
		for (const auto *way : bridge_ways) {
			const auto reach = static_cast<std::int64_t>(
					highway_block_range(*way, scale) + TOWER_PASS_MARGIN);
			const auto reach_squared = reach * reach;
			const auto cells = way_cells(*way);
			const bool passes_mapped_tower =
					std::any_of(cells.begin(), cells.end(), [&](const auto &cell) {
						return std::any_of(mapped_supports.towers.begin(),
								mapped_supports.towers.end(), [&](const auto &tower) {
									return dist2(cell, {tower.x, tower.z}) <=
										   reach_squared;
								});
					});
			if (!passes_mapped_tower)
				continue;
			for (const char *key : {"bridge:name", "name"}) {
				const auto name = way->tags.get(key);
				if (!name.empty())
					mapped_tower_bridge_names.insert(name);
			}
		}
	}
	std::unordered_map<std::pair<int, int>, std::vector<std::size_t>, XZPairHash>
			node_to_bridge_indices;
	for (std::size_t i = 0; i < bridge_ways.size(); ++i) {
		const auto &way = *bridge_ways[i];
		const auto &start = way.nodes.front();
		const auto &end = way.nodes.back();
		node_to_bridge_indices[{start.x, start.z}].push_back(i);
		if (end.x != start.x || end.z != start.z)
			node_to_bridge_indices[{end.x, end.z}].push_back(i);
	}

	UnionFind uf(bridge_ways.size());

	for (const auto &entry : node_to_bridge_indices) {
		const auto &indices = entry.second;
		if (indices.size() < 2)
			continue;
		std::unordered_map<int, std::vector<std::size_t>> by_layer;
		for (const auto &idx : indices)
			by_layer[effective_layer(*bridge_ways[idx])].push_back(idx);
		for (const auto &layer_entry : by_layer) {
			const auto &group = layer_entry.second;
			if (group.size() < 2)
				continue;
			for (std::size_t i = 1; i < group.size(); ++i)
				uf.unite(group.front(), group[i]);
		}
	}

	std::unordered_map<std::string, std::vector<std::size_t>> by_name;
	for (std::size_t i = 0; i < bridge_ways.size(); ++i) {
		const auto name = bridge_ways[i]->tags.get("bridge:name");
		if (!name.empty())
			by_name[name].push_back(i);
	}
	for (const auto &entry : by_name) {
		const auto &group = entry.second;
		if (group.size() < 2)
			continue;
		std::vector<std::pair<int, int>> centroids;
		centroids.reserve(group.size());
		for (const auto &idx : group)
			centroids.push_back(centroid(*bridge_ways[idx]));
		for (std::size_t i = 0; i < group.size(); ++i) {
			for (std::size_t j = i + 1; j < group.size(); ++j) {
				const auto a = group[i];
				const auto b = group[j];
				if (effective_layer(*bridge_ways[a]) != effective_layer(*bridge_ways[b]))
					continue;
				if (std::abs(centroids[i].first - centroids[j].first) <=
								BRIDGE_NAME_FUSE_DISTANCE_BLOCKS &&
						std::abs(centroids[i].second - centroids[j].second) <=
								BRIDGE_NAME_FUSE_DISTANCE_BLOCKS) {
					uf.unite(a, b);
				}
			}
		}
	}

	// Step 3: group parallel decks by their sampled footprints. Rust handles
	// ordinary carriageways, sidewalks, and touching decks across layers here;
	// the previous C++ midpoint/oneway-only heuristic missed the latter cases.
	std::vector<std::array<int, 4>> bridge_bounds;
	bridge_bounds.reserve(bridge_ways.size());
	for (const auto *way : bridge_ways)
		bridge_bounds.push_back(way_bbox(*way));
	for (std::size_t a = 0; a < bridge_ways.size(); ++a) {
		for (std::size_t b = a + 1; b < bridge_ways.size(); ++b) {
			if (uf.find(a) == uf.find(b))
				continue;
			const int reach_a = highway_block_range(*bridge_ways[a], scale) + 1;
			const int reach_b = highway_block_range(*bridge_ways[b], scale) + 1;
			const int margin = static_cast<int>(std::ceil(
									   std::max(static_cast<float>(reach_a + reach_b),
											   DUAL_CARRIAGEWAY_MAX_DISTANCE_BLOCKS))) +
							   2;
			if (!bboxes_touch(bridge_bounds[a], bridge_bounds[b], margin))
				continue;
			if (side_by_side(*bridge_ways[a], *bridge_ways[b], scale))
				uf.unite(a, b);
		}
	}

	std::unordered_map<std::size_t, std::vector<std::size_t>> groups;
	for (std::size_t i = 0; i < bridge_ways.size(); ++i)
		groups[uf.find(i)].push_back(i);
	std::vector<std::vector<std::size_t>> ordered_groups;
	ordered_groups.reserve(groups.size());
	for (auto &entry : groups)
		ordered_groups.push_back(std::move(entry.second));
	const auto group_layer = [&](const std::vector<std::size_t> &group) {
		int layer = 0;
		for (const auto idx : group)
			layer = std::max(layer, effective_layer(*bridge_ways[idx]));
		return layer;
	};
	std::sort(ordered_groups.begin(), ordered_groups.end(),
			[&](const auto &a, const auto &b) {
				const int layer_a = group_layer(a);
				const int layer_b = group_layer(b);
				return layer_a != layer_b ? layer_a < layer_b : a.front() < b.front();
			});

	std::unordered_map<std::pair<int, int>, std::vector<std::size_t>, XZPairHash>
			node_to_other_highways;
	for (std::size_t i = 0; i < other_highway_ways.size(); ++i) {
		const auto &way = *other_highway_ways[i];
		const auto &start = way.nodes.front();
		const auto &end = way.nodes.back();
		node_to_other_highways[{start.x, start.z}].push_back(i);
		if (end.x != start.x || end.z != start.z)
			node_to_other_highways[{end.x, end.z}].push_back(i);
	}
	std::unordered_map<std::pair<int, int>, std::vector<RoadOut>, XZPairHash> roads_out;
	for (const auto *way : other_highway_ways) {
		if (!meets_a_deck(*way))
			continue;
		const bool at_grade = !is_ramp_candidate(*way);
		const bool vehicular = !is_non_vehicular_bridge_highway(*way);
		for (std::size_t k = 0; k < way->nodes.size(); ++k) {
			const auto &node = way->nodes[k];
			const std::pair<int, int> xz{node.x, node.z};
			if (!node_to_bridge_indices.contains(xz))
				continue;
			for (const auto &dir : leaving_dirs(way->nodes, k))
				roads_out[xz].push_back({dir, at_grade, vehicular});
		}
	}
	int bounds_min_x = std::numeric_limits<int>::max();
	int bounds_min_z = std::numeric_limits<int>::max();
	int bounds_max_x = std::numeric_limits<int>::lowest();
	int bounds_max_z = std::numeric_limits<int>::lowest();
	for (const auto *way : bridge_ways) {
		for (const auto &node : way->nodes) {
			bounds_min_x = std::min(bounds_min_x, node.x);
			bounds_min_z = std::min(bounds_min_z, node.z);
			bounds_max_x = std::max(bounds_max_x, node.x);
			bounds_max_z = std::max(bounds_max_z, node.z);
		}
	}
	GradeObstacleIndex obstacles;
	if (!bridge_ways.empty())
		obstacles.build(
				elements, scale, bounds_min_x, bounds_min_z, bounds_max_x, bounds_max_z);
	std::unordered_map<std::pair<int, int>, std::pair<int, int>, XZPairHash>
			resolved_decks;
	std::unordered_map<std::pair<int, int>, int, XZPairHash> resolved_joints;

	std::unordered_set<std::uint64_t> claimed_ramp_ways;

	for (const auto &group_indices : ordered_groups) {
		const auto structure_id =
				static_cast<std::size_t>(&group_indices - ordered_groups.data());
		const auto group_style = majority_style(group_indices, bridge_ways, outlines);
		std::vector<const ProcessedWay *> group_ways;
		group_ways.reserve(group_indices.size());
		for (const auto idx : group_indices)
			group_ways.push_back(bridge_ways[idx]);
		const auto deck_design = bridge_decks::pick(group_style, group_ways);
		const bool lit = std::any_of(group_ways.begin(), group_ways.end(),
				[](const ProcessedWay *way) { return way->tags.get("lit") == "yes"; });
		std::unordered_map<std::pair<int, int>, std::size_t, XZPairHash> endpoint_counts;
		std::unordered_map<std::pair<int, int>, std::size_t, XZPairHash> node_members;
		std::unordered_set<std::pair<int, int>, XZPairHash> cut_ends;
		for (const auto &idx : group_indices) {
			const auto &way = *bridge_ways[idx];
			const auto &s = way.nodes.front();
			const auto &e = way.nodes.back();
			++endpoint_counts[{s.x, s.z}];
			if (e.x != s.x || e.z != s.z)
				++endpoint_counts[{e.x, e.z}];
			if (clipping::is_invented_node_id(s.id))
				cut_ends.emplace(s.x, s.z);
			if (clipping::is_invented_node_id(e.id))
				cut_ends.emplace(e.x, e.z);
			std::unordered_set<std::pair<int, int>, XZPairHash> seen_nodes;
			for (const auto &node : way.nodes)
				seen_nodes.emplace(node.x, node.z);
			for (const auto &xz : seen_nodes)
				++node_members[xz];
		}
		const auto is_boundary = [&](const std::pair<int, int> &xz) {
			const auto it = node_members.find(xz);
			return it == node_members.end() || it->second <= 1;
		};
		std::unordered_set<std::pair<int, int>, XZPairHash> fork_landings;
		std::unordered_set<std::pair<int, int>, XZPairHash> fork_raised;
		for (const auto idx : group_indices) {
			const auto &way = *bridge_ways[idx];
			for (const auto *node : {&way.nodes.front(), &way.nodes.back()}) {
				const std::pair<int, int> xz{node->x, node->z};
				const auto roads_it = roads_out.find(xz);
				if (is_boundary(xz) || roads_it == roads_out.end())
					continue;
				std::vector<std::pair<float, float>> deck_dirs;
				bool vehicular_deck = false;
				for (const auto member_idx : group_indices) {
					const auto &member = *bridge_ways[member_idx];
					for (std::size_t k = 0; k < member.nodes.size(); ++k) {
						if (member.nodes[k].x != xz.first ||
								member.nodes[k].z != xz.second)
							continue;
						const auto dirs = leaving_dirs(member.nodes, k);
						deck_dirs.insert(deck_dirs.end(), dirs.begin(), dirs.end());
						vehicular_deck = vehicular_deck ||
										 !is_non_vehicular_bridge_highway(member);
					}
				}
				const auto leaves = [&](bool at_grade) {
					std::vector<std::pair<float, float>> road_dirs;
					for (const auto &road : roads_it->second)
						if (road.at_grade == at_grade &&
								(road.vehicular || !vehicular_deck))
							road_dirs.push_back(road.dir);
					return leaves_outside(deck_dirs, road_dirs);
				};
				if (leaves(true))
					fork_landings.insert(xz);
				if (leaves(false))
					fork_raised.insert(xz);
			}
			const auto is_edge = [&](const std::pair<int, int> &xz) {
				return is_boundary(xz) || fork_landings.contains(xz) ||
					   fork_raised.contains(xz);
			};

			int max_layer = 0;
			for (const auto &idx : group_indices) {
				const auto &way = *bridge_ways[idx];
				const auto it = way.tags.find("layer");
				if (it == way.tags.end())
					continue;
				if (const auto layer = strict_parse::i32(it->second))
					max_layer = std::max(max_layer, std::max(0, *layer));
			}

			std::unordered_map<std::size_t, std::vector<std::pair<int, int>>> paths;
			std::unordered_map<std::size_t, std::vector<int>> path_terrain;
			int terrain_min = std::numeric_limits<int>::max();
			int terrain_max = std::numeric_limits<int>::lowest();
			for (const auto &idx : group_indices) {
				auto &path = paths[idx];
				path = way_cells(*bridge_ways[idx]);
				auto &terrain = path_terrain[idx];
				terrain.reserve(path.size());
				for (const auto &[x, z] : path) {
					const int y = editor.get_ground_level(x, z);
					terrain.push_back(y);
					terrain_min = std::min(terrain_min, y);
					terrain_max = std::max(terrain_max, y);
				}
			}
			if (terrain_min == std::numeric_limits<int>::max())
				continue;
			int dip = terrain_max - terrain_min;
			std::size_t total_length = 0;
			for (const auto &idx : group_indices)
				total_length += way_length_blocks(*bridge_ways[idx]);
			const auto &asset_root = editor.get_schematic_asset_root();
			const auto member_range = [&](std::size_t idx) {
				return highway_block_range(*bridge_ways[idx], scale);
			};
			const bool group_has_vehicular_member = std::any_of(
					group_indices.begin(), group_indices.end(), [&](std::size_t idx) {
						return !is_non_vehicular_bridge_highway(*bridge_ways[idx]);
					});
			const bool structure_has_module =
					group_style == bridge_styles::BridgeStyle::Beam &&
					group_has_vehicular_member &&
					std::any_of(group_indices.begin(), group_indices.end(),
							[&](std::size_t idx) {
								return bridge_modules::pick_module_index(
										member_range(idx), total_length, asset_root)
										.has_value();
							});

			// A wide modular deck replaces fully contained parallel members. Keep the
			// decision in the structure map so rendering, support placement, and the
			// prescanned bridge surface all agree on which way owns the deck.
			std::unordered_set<std::uint64_t> covered_ids;
			std::unordered_set<std::uint64_t> widened_ids;
			std::unordered_map<std::size_t, std::size_t> cover_of;
			if (structure_has_module && group_indices.size() > 1) {
				auto order = group_indices;
				std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
					return member_range(a) != member_range(b)
								   ? member_range(a) > member_range(b)
						   : way_length_blocks(*bridge_ways[a]) !=
										   way_length_blocks(*bridge_ways[b])
								   ? way_length_blocks(*bridge_ways[a]) >
											 way_length_blocks(*bridge_ways[b])
								   : bridge_ways[a]->id < bridge_ways[b]->id;
				});
				for (const auto idx : order) {
					const auto &way = *bridge_ways[idx];
					for (const auto wider_idx : order) {
						const auto &wider = *bridge_ways[wider_idx];
						if (wider.id == way.id || covered_ids.contains(wider.id))
							continue;
						const int wider_range = member_range(wider_idx);
						const int range = member_range(idx);
						const auto wider_length = way_length_blocks(wider);
						const auto length = way_length_blocks(way);
						const bool is_wider =
								wider_range > range ||
								(wider_range == range &&
										(wider_length > length ||
												(wider_length == length &&
														wider.id < way.id)));
						if (!is_wider || length > wider_length + 30 ||
								!headings_parallel(way, wider))
							continue;
						const auto module_idx = bridge_modules::pick_module_index(
								wider_range, total_length, asset_root);
						const int deck_half = module_idx
													  ? bridge_modules::module_half_width(
																*module_idx, asset_root)
													  : 0;
						float threshold = static_cast<float>(std::max(0, deck_half - 2));
						if (wider_range == range)
							threshold = std::min(
									threshold, DUAL_CARRIAGEWAY_MAX_DISTANCE_BLOCKS);
						const auto samples = coverage_samples(way);
						const bool covered =
								!samples.empty() && !continues_past(way, wider) &&
								std::all_of(samples.begin(), samples.end(),
										[&](const auto &point) {
											return lateral_offset_to_way(point.first,
														   point.second,
														   wider) <= threshold;
										});
						if (!covered)
							continue;
						covered_ids.insert(way.id);
						cover_of.try_emplace(idx, wider_idx);
						if (wider_range == range)
							widened_ids.insert(wider.id);
					}
				}
			}
			int deck_y = terrain_max;

			// Derive a shared longitudinal deck profile for the whole bridge group.
			// A single max-endpoint height makes long bridges float over ridges and
			// bury into terrain; the upper hull preserves terrain clearance while
			// keeping the profile continuous across connected members.
			std::unordered_map<std::size_t, std::vector<float>> path_axis;
			std::vector<std::pair<int, int>> profile_ends;
			for (const auto idx : group_indices) {
				if (covered_ids.contains(bridge_ways[idx]->id))
					continue;
				const auto &way = *bridge_ways[idx];
				const auto &path = paths[idx];
				if (path.empty())
					continue;
				profile_ends.emplace_back(way.nodes.front().x, way.nodes.front().z);
				profile_ends.emplace_back(way.nodes.back().x, way.nodes.back().z);
				path_axis[idx].reserve(path.size());
			}
			std::pair<int, int> axis_start{0, 0};
			std::pair<int, int> axis_end{0, 0};
			std::int64_t axis_distance_squared = 0;
			for (std::size_t a = 0; a < profile_ends.size(); ++a) {
				for (std::size_t b = a + 1; b < profile_ends.size(); ++b) {
					const std::int64_t distance = dist2(profile_ends[b], profile_ends[a]);
					if (distance > axis_distance_squared) {
						axis_distance_squared = distance;
						axis_start = profile_ends[a];
						axis_end = profile_ends[b];
					}
				}
			}
			const float axis_length =
					std::sqrt(static_cast<float>(axis_distance_squared));
			float axis_dx =
					axis_length > 0.0f
							? static_cast<float>(axis_end.first - axis_start.first) /
									  axis_length
							: 0.0f;
			float axis_dz =
					axis_length > 0.0f
							? static_cast<float>(axis_end.second - axis_start.second) /
									  axis_length
							: 0.0f;
			// Use the signed mean heading of the members, aligned to the far-end
			// chord. The chord alone skews a shared axis when a group has parallel
			// carriageways or a long diagonal member beside its main route.
			float heading_x = 0.0f;
			float heading_z = 0.0f;
			const float chord_x = static_cast<float>(axis_end.first - axis_start.first);
			const float chord_z = static_cast<float>(axis_end.second - axis_start.second);
			for (const auto idx : group_indices) {
				const auto &member = *bridge_ways[idx];
				if (member.nodes.size() < 2)
					continue;
				float dx = static_cast<float>(
						member.nodes.back().x - member.nodes.front().x);
				float dz = static_cast<float>(
						member.nodes.back().z - member.nodes.front().z);
				if (dx * chord_x + dz * chord_z < 0.0f) {
					dx = -dx;
					dz = -dz;
				}
				heading_x += dx;
				heading_z += dz;
			}
			const float heading_length = std::hypot(heading_x, heading_z);
			if (heading_length > 0.0f &&
					heading_x * chord_x + heading_z * chord_z > 0.0f) {
				axis_dx = heading_x / heading_length;
				axis_dz = heading_z / heading_length;
			}
			bool follows_axis = axis_length >= 1.0f;
			for (auto &[idx, path] : paths) {
				if (covered_ids.contains(bridge_ways[idx]->id))
					continue;
				auto &us = path_axis[idx];
				us.reserve(path.size());
				for (const auto &[x, z] : path)
					us.push_back((x - axis_start.first) * axis_dx +
								 (z - axis_start.second) * axis_dz);
				follows_axis = follows_axis && is_monotonic(us, 2.0f);
			}
			float min_u = std::numeric_limits<float>::max();
			float max_u = std::numeric_limits<float>::lowest();
			for (const auto &[idx, values] : path_axis) {
				(void)idx;
				for (const float u : values) {
					min_u = std::min(min_u, u);
					max_u = std::max(max_u, u);
				}
			}
			const float span = std::max(0.0f, max_u - min_u);
			std::size_t longest_member = 0;
			for (const auto idx : group_indices)
				longest_member =
						std::max(longest_member, way_length_blocks(*bridge_ways[idx]));
			const bool short_deck = std::max(span, static_cast<float>(longest_member)) <
									SHORT_BRIDGE_LENGTH_BLOCKS;
			std::unordered_set<std::uint64_t> cable_carriers;
			std::vector<std::pair<int, int>> cable_pylons;
			std::vector<std::pair<int, int>> mapped_cable_pylons;
			if (group_style == bridge_styles::BridgeStyle::Suspension ||
					group_style == bridge_styles::BridgeStyle::CableStayed) {
				if (group_style == bridge_styles::BridgeStyle::Suspension &&
						follows_axis) {
					int group_half_width = 0;
					for (const auto index : group_indices)
						group_half_width = std::max(group_half_width,
								highway_block_range(*bridge_ways[index], scale));
					const auto reach = static_cast<std::int64_t>(
							group_half_width + TOWER_PASS_MARGIN);
					const auto reach_squared = reach * reach;
					for (const auto &tower : mapped_supports.towers) {
						const bool close = std::any_of(group_indices.begin(),
								group_indices.end(), [&](std::size_t index) {
									return std::any_of(paths[index].begin(),
											paths[index].end(), [&](const auto &point) {
												return dist2(point, {tower.x, tower.z}) <=
													   reach_squared;
											});
								});
						if (close) {
							cable_pylons.emplace_back(tower.x, tower.z);
							mapped_cable_pylons.emplace_back(tower.x, tower.z);
						}
					}
					if (mapped_cable_pylons.size() < 2) {
						cable_pylons.clear();
						mapped_cable_pylons.clear();
					}
				}
				bool approach_of_mapped_tower = false;
				if (cable_pylons.empty() && !mapped_tower_bridge_names.empty() &&
						!mapped_supports.towers.empty()) {
					bool has_mapped_tower_name = false;
					for (const auto idx : group_indices) {
						const auto &way = *bridge_ways[idx];
						for (const char *key : {"bridge:name", "name"}) {
							const auto name = way.tags.get(key);
							if (!name.empty() &&
									mapped_tower_bridge_names.contains(name)) {
								has_mapped_tower_name = true;
								break;
							}
						}
						if (has_mapped_tower_name)
							break;
					}
					if (has_mapped_tower_name) {
						const auto reach = static_cast<std::int64_t>(
								MAPPED_TOWER_APPROACH_REACH_M * scale);
						const auto reach_squared = reach * reach;
						approach_of_mapped_tower = std::any_of(group_indices.begin(),
								group_indices.end(), [&](std::size_t idx) {
									return std::any_of(paths[idx].begin(),
											paths[idx].end(), [&](const auto &cell) {
												return std::any_of(
														mapped_supports.towers.begin(),
														mapped_supports.towers.end(),
														[&](const auto &tower) {
															return dist2(cell,
																		   {tower.x,
																				   tower.z}) <=
																   reach_squared;
														});
											});
								});
					}
				}
				std::optional<std::size_t> main_idx;
				for (const auto idx : group_indices) {
					if (covered_ids.contains(bridge_ways[idx]->id))
						continue;
					if (!main_idx ||
							way_length_blocks(*bridge_ways[idx]) >
									way_length_blocks(*bridge_ways[*main_idx]) ||
							(way_length_blocks(*bridge_ways[idx]) ==
											way_length_blocks(*bridge_ways[*main_idx]) &&
									bridge_ways[idx]->id < bridge_ways[*main_idx]->id))
						main_idx = idx;
				}
				if (main_idx && cable_pylons.empty() && !approach_of_mapped_tower) {
					const auto &main_path = paths[*main_idx];
					for (const auto point : bridge_styles::default_pylons(
								 group_style, main_path.size(), true, true))
						if (point < main_path.size())
							cable_pylons.push_back(main_path[point]);
				}
				if (main_idx && !cable_pylons.empty()) {
					const auto &main_way = *bridge_ways[*main_idx];
					const auto main_length = way_length_blocks(main_way);
					for (const auto idx : group_indices) {
						const auto &way = *bridge_ways[idx];
						if (idx == *main_idx ||
								(!covered_ids.contains(way.id) &&
										way_length_blocks(way) * 10 >= main_length * 6 &&
										bridge_styles::resolve_bridge_style_with_outline(
												way, outlines) == group_style &&
										headings_parallel(way, main_way)))
							cable_carriers.insert(way.id);
					}
				}
			}

			std::vector<std::pair<float, float>> profile_requirements;
			std::vector<float> profile_anchors;
			std::vector<std::pair<float, int>> profile_anchor_levels;
			std::vector<float> profile_free_ends;
			std::vector<std::pair<std::size_t, std::size_t>> profile_free_end_cells;
			std::unordered_set<std::pair<int, int>, XZPairHash> profile_nonterrain_ends;
			if (group_style == bridge_styles::BridgeStyle::Suspension &&
					mapped_cable_pylons.size() >= 2) {
				for (const auto &tower : mapped_supports.towers) {
					if (std::find(mapped_cable_pylons.begin(), mapped_cable_pylons.end(),
								std::pair{tower.x, tower.z}) == mapped_cable_pylons.end())
						continue;
					const float u = (tower.x - axis_start.first) * axis_dx +
									(tower.z - axis_start.second) * axis_dz;
					profile_requirements.emplace_back(
							u, static_cast<float>(tower.portal_y()));
				}
			}
			std::unordered_set<std::pair<int, int>, XZPairHash> group_nodes;
			for (const auto idx : group_indices) {
				for (const auto &node : bridge_ways[idx]->nodes)
					group_nodes.emplace(node.x, node.z);
			}
			std::unordered_set<std::pair<int, int>, XZPairHash> covered_boundaries;
			for (const auto idx : group_indices) {
				if (!covered_ids.contains(bridge_ways[idx]->id))
					continue;
				const auto &way = *bridge_ways[idx];
				for (const auto *node : {&way.nodes.front(), &way.nodes.back()}) {
					const std::pair<int, int> xz{node->x, node->z};
					if (is_boundary(xz))
						covered_boundaries.insert(xz);
				}
			}
			struct PendingRamp
			{
				const ProcessedWay *way = nullptr;
				bool bridge_side_at_start = false;
				std::pair<int, int> endpoint{};
				std::vector<int> ground;
				int cap = std::numeric_limits<int>::max();
			};
			std::vector<PendingRamp> pending_ramps;
			std::unordered_set<std::pair<int, int>, XZPairHash> external_ramp_ends;
			std::unordered_set<std::pair<int, int>, XZPairHash> linked_ends;
			for (const auto idx : group_indices) {
				const auto &way = *bridge_ways[idx];
				for (const auto *node : {&way.nodes.front(), &way.nodes.back()}) {
					const std::pair<int, int> xz{node->x, node->z};
					if (!is_edge(xz) || covered_boundaries.contains(xz))
						continue;
					const auto other = node_to_other_highways.find(xz);
					if (other == node_to_other_highways.end())
						continue;
					for (const auto candidate_idx : other->second) {
						const auto &candidate = *other_highway_ways[candidate_idx];
						if (!is_ramp_candidate(candidate) ||
								claimed_ramp_ways.contains(candidate.id))
							continue;
						const bool at_start = candidate.nodes.front().x == xz.first &&
											  candidate.nodes.front().z == xz.second;
						const auto &far_ = at_start ? candidate.nodes.back()
													: candidate.nodes.front();
						const std::pair<int, int> far_xz{far_.x, far_.z};
						if (node_to_bridge_indices.contains(far_xz)) {
							linked_ends.insert(xz);
							continue;
						}
						const auto highway = candidate.tags.get("highway");
						auto ground = highways::road_profile(editor, candidate,
								highways::highway_block_range(
										highway, candidate.tags, scale),
								connectivity, [&](int x, int z) -> std::optional<int> {
									if (!connectivity.is_shared(x, z))
										return std::nullopt;
									return highways::junction_level(editor, x, z);
								});
						if (ground.empty())
							continue;
						const int foot = at_start ? ground.back() : ground.front();
						const int cap = foot + static_cast<int>(ground.size()) - 1;
						pending_ramps.push_back(
								{&candidate, at_start, xz, std::move(ground), cap});
						claimed_ramp_ways.insert(candidate.id);
						external_ramp_ends.insert(xz);
					}
				}
			}
			const auto joins_external_bridge = [&](const std::pair<int, int> &xz) {
				const auto members = node_to_bridge_indices.find(xz);
				return members != node_to_bridge_indices.end() &&
					   std::any_of(members->second.begin(), members->second.end(),
							   [&](std::size_t member) {
								   return std::find(group_indices.begin(),
												  group_indices.end(),
												  member) == group_indices.end();
							   });
			};
			const auto anchors_end = [&](const std::pair<int, int> &xz) {
				return (is_boundary(xz) || fork_landings.contains(xz)) &&
					   !cut_ends.contains(xz) && !covered_boundaries.contains(xz) &&
					   !external_ramp_ends.contains(xz) && !linked_ends.contains(xz) &&
					   !joins_external_bridge(xz);
			};
			// At-grade roads that meet a landing share one junction height with the
			// bridge. Apply it before deriving the bridge's longitudinal profile,
			// matching the Rust terrain/anchor pass.
			for (const auto idx : group_indices) {
				if (covered_ids.contains(bridge_ways[idx]->id))
					continue;
				auto &terrain = path_terrain[idx];
				if (terrain.empty())
					continue;
				const auto &way = *bridge_ways[idx];
				const std::array<std::pair<std::pair<int, int>, std::size_t>, 2> ends{
						{{{way.nodes.front().x, way.nodes.front().z}, 0},
								{{way.nodes.back().x, way.nodes.back().z},
										terrain.size() - 1}}};
				for (const auto &[xz, cell] : ends) {
					if (cell < terrain.size() && anchors_end(xz) &&
							connectivity.is_shared(xz.first, xz.second)) {
						const int junction =
								highways::junction_level(editor, xz.first, xz.second);
						std::optional<int> beyond;
						if (const auto roads = node_to_other_highways.find(xz);
								roads != node_to_other_highways.end())
							for (const auto road_index : roads->second) {
								const auto &road = *other_highway_ways[road_index];
								if (is_ramp_candidate(road) || !meets_a_deck(road))
									continue;
								if (const auto level = road_level_beyond(
											editor, road, xz, connectivity, scale))
									beyond = beyond ? std::max(*beyond, *level) : *level;
							}
						const int landing =
								beyond ? std::max(junction,
												 std::min(*beyond,
														 junction + LANDING_LIFT))
									   : junction;
						terrain[cell] = landing;
						const auto [it, inserted] =
								result.landings_.try_emplace(xz, landing);
						if (!inserted)
							it->second = std::max(it->second, landing);
					}
				}
			}
			terrain_min = std::numeric_limits<int>::max();
			terrain_max = std::numeric_limits<int>::lowest();
			for (const auto &[idx, terrain] : path_terrain) {
				(void)idx;
				for (const int y : terrain) {
					terrain_min = std::min(terrain_min, y);
					terrain_max = std::max(terrain_max, y);
				}
			}
			dip = terrain_max - terrain_min;
			deck_y = terrain_max;
			for (const auto idx : group_indices) {
				if (covered_ids.contains(bridge_ways[idx]->id))
					continue;
				const auto &us = path_axis[idx];
				const auto collect_endpoint = [&](const ProcessedNode &node, float u,
													  std::size_t cell) {
					const std::pair<int, int> xz{node.x, node.z};
					const auto count = node_members.find(xz);
					const bool boundary =
							count == node_members.end() || count->second <= 1;
					bool joins_other_bridge = false;
					if (const auto members = node_to_bridge_indices.find(xz);
							members != node_to_bridge_indices.end()) {
						joins_other_bridge = std::any_of(members->second.begin(),
								members->second.end(), [&](std::size_t other) {
									return std::find(group_indices.begin(),
												   group_indices.end(),
												   other) == group_indices.end();
								});
					}
					if (joins_other_bridge) {
						profile_nonterrain_ends.insert(xz);
						if (const auto joint = resolved_joints.find(xz);
								joint != resolved_joints.end()) {
							profile_anchors.push_back(u);
							profile_anchor_levels.emplace_back(u, joint->second);
							profile_requirements.emplace_back(
									u, static_cast<float>(joint->second));
						} else {
							profile_free_ends.push_back(u);
							profile_free_end_cells.emplace_back(idx, cell);
						}
						return;
					}
					// A clipped bridge endpoint is only the edge of this generation area,
					// not a real landing on the terrain. Keep it as a free deck end so
					// the longitudinal profile carries on across the seam.
					if (cut_ends.contains(xz)) {
						profile_nonterrain_ends.insert(xz);
						profile_free_ends.push_back(u);
						profile_free_end_cells.emplace_back(idx, cell);
						return;
					}
					if (const auto landing = result.landings_.find(xz);
							landing != result.landings_.end()) {
						profile_anchors.push_back(u);
						profile_anchor_levels.emplace_back(u, landing->second);
						profile_requirements.emplace_back(
								u, static_cast<float>(landing->second));
						return;
					}
					const bool has_external_ramp = external_ramp_ends.contains(xz);
					if (boundary && !has_external_ramp) {
						profile_anchors.push_back(u);
						const auto terrain = path_terrain.find(idx);
						int y = editor.get_ground_level(node.x, node.z);
						if (terrain != path_terrain.end() &&
								cell < terrain->second.size())
							y = terrain->second[cell];
						profile_anchor_levels.emplace_back(u, y);
					} else if (boundary && has_external_ramp) {
						profile_nonterrain_ends.insert(xz);
						profile_free_ends.push_back(u);
						profile_free_end_cells.emplace_back(idx, cell);
					}
				};
				collect_endpoint(bridge_ways[idx]->nodes.front(), us.front(), 0);
				collect_endpoint(
						bridge_ways[idx]->nodes.back(), us.back(), us.size() - 1);
			}
			auto reachable = [&](float u) {
				float limit = std::numeric_limits<float>::infinity();
				for (const auto &[anchor_u, anchor_y] : profile_anchor_levels)
					limit = std::min(limit, anchor_y + std::abs(u - anchor_u));
				return limit;
			};
			int profile_level = terrain_max;
			int raised_top = terrain_max;
			for (const auto &[anchor_u, anchor_y] : profile_anchor_levels) {
				(void)anchor_u;
				raised_top = std::max(raised_top, anchor_y);
			}
			std::unordered_map<std::size_t, std::vector<int>> path_needs;
			std::unordered_map<std::size_t, bool> connected_obstacles;
			for (const auto idx : group_indices) {
				if (covered_ids.contains(bridge_ways[idx]->id))
					continue;
				const auto &path = paths[idx];
				const auto &us = path_axis[idx];
				const auto &terrain = path_terrain[idx];
				auto &needs = path_needs[idx];
				needs = terrain;
				const int layer = effective_layer(*bridge_ways[idx]);
				for (std::size_t i = 0; i < path.size(); ++i) {
					const auto &[x, z] = path[i];
					const int ground = terrain[i];
					profile_requirements.emplace_back(us[i], ground);
					int need = ground;
					const auto &[px, pz] = path[i == 0 ? 0 : i - 1];
					const auto &[nx, nz] = path[std::min(i + 1, path.size() - 1)];
					const float heading_x = static_cast<float>(nx - px);
					const float heading_z = static_cast<float>(nz - pz);
					if (const auto *nearby = obstacles.at(x, z)) {
						for (const auto segment_index : *nearby) {
							const auto &segment = obstacles.segments[segment_index];
							if ((short_deck && !segment.must_clear) ||
									point_segment_distance(static_cast<float>(x),
											static_cast<float>(z),
											segment) > segment.reach ||
									!crosses_segment(heading_x, heading_z, segment))
								continue;
							const auto [touch_it, inserted] =
									connected_obstacles.try_emplace(segment.way, false);
							if (inserted) {
								const auto *other = obstacles.ways[segment.way];
								touch_it->second = std::any_of(other->nodes.begin(),
										other->nodes.end(), [&](const auto &node) {
											return group_nodes.contains({node.x, node.z});
										});
							}
							if (!touch_it->second)
								need = std::max(need, ground + segment.headroom);
						}
					}
					if (const auto lower = resolved_decks.find({x, z});
							lower != resolved_decks.end() && lower->second.second < layer)
						need = std::max(
								need, lower->second.first + STACKED_DECK_HEADROOM);
					if (need > ground) {
						profile_level = std::max(profile_level, need);
						const float capped = std::max(static_cast<float>(ground),
								std::min(static_cast<float>(need), reachable(us[i])));
						profile_requirements.emplace_back(us[i], capped);
						needs[i] = std::max(needs[i], rust_numeric::round_i32(capped));
						raised_top =
								std::max(raised_top, rust_numeric::round_i32(capped));
					}
				}
			}
			const bool has_boundary_endpoint = std::any_of(
					group_indices.begin(), group_indices.end(), [&](std::size_t idx) {
						const auto &way = *bridge_ways[idx];
						return is_edge({way.nodes.front().x, way.nodes.front().z}) ||
							   is_edge({way.nodes.back().x, way.nodes.back().z});
					});
			const bool flat = has_boundary_endpoint && dip < FLAT_TERRAIN_DIP_THRESHOLD;
			int profile_clearance =
					flat && !short_deck ? max_layer * LAYER_HEIGHT_STEP : 0;
			if (flat && group_style == bridge_styles::BridgeStyle::Arch &&
					span >= ARCH_MIN_SPAN_BLOCKS)
				profile_clearance =
						std::max(profile_clearance, bridges::ARCH_MIN_CLEARANCE);
			profile_level = std::max(profile_level, terrain_max + profile_clearance);
			if (profile_clearance > 0) {
				raised_top = std::max(raised_top, profile_level);
				const float ramp =
						std::min(std::clamp(span * 0.35f, 15.0f, 50.0f), span / 2.0f);
				bool placed_plateau = false;
				for (const auto &[idx, values] : path_axis) {
					if (covered_ids.contains(bridge_ways[idx]->id))
						continue;
					for (std::size_t i = 0; i < values.size(); ++i) {
						const float u = values[i];
						if (std::all_of(profile_anchors.begin(), profile_anchors.end(),
									[&](float anchor) {
										return std::abs(u - anchor) >= ramp;
									})) {
							profile_requirements.emplace_back(u, profile_level);
							path_needs[idx][i] =
									std::max(path_needs[idx][i], profile_level);
							placed_plateau = true;
						}
					}
				}
				if (!placed_plateau)
					profile_requirements.emplace_back(
							(min_u + max_u) * 0.5f, profile_level);
			}
			for (const float u : profile_free_ends)
				profile_requirements.emplace_back(u, raised_top);
			for (const auto &[idx, cell] : profile_free_end_cells) {
				if (const auto needs = path_needs.find(idx);
						needs != path_needs.end() && cell < needs->second.size())
					needs->second[cell] = std::max(needs->second[cell], raised_top);
			}
			const auto profile_hull =
					follows_axis ? upper_hull(std::move(profile_requirements))
								 : std::vector<std::pair<float, float>>{};
			std::shared_ptr<const bridge_towers::CableSpan> mapped_cable_span;
			if (group_style == bridge_styles::BridgeStyle::Suspension && follows_axis &&
					mapped_cable_pylons.size() >= 2) {
				std::vector<const bridge_towers::MappedTower *> towers;
				for (const auto &tower : mapped_supports.towers) {
					if (std::find(mapped_cable_pylons.begin(), mapped_cable_pylons.end(),
								std::pair{tower.x, tower.z}) != mapped_cable_pylons.end())
						towers.push_back(&tower);
				}
				std::sort(
						towers.begin(), towers.end(), [&](const auto *a, const auto *b) {
							const float ua = (a->x - axis_start.first) * axis_dx +
											 (a->z - axis_start.second) * axis_dz;
							const float ub = (b->x - axis_start.first) * axis_dx +
											 (b->z - axis_start.second) * axis_dz;
							return ua < ub;
						});
				if (towers.size() >= 2) {
					std::vector<std::pair<float, int>> saddles;
					saddles.reserve(towers.size());
					for (const auto *tower : towers) {
						const float u = (tower->x - axis_start.first) * axis_dx +
										(tower->z - axis_start.second) * axis_dz;
						saddles.emplace_back(
								u, tower->top_y - bridge_towers::SADDLE_BELOW_TOP);
					}
					const float main_length =
							(saddles.back().first - saddles.front().first) /
							static_cast<float>(saddles.size() - 1);
					const std::int64_t pier_reach = static_cast<std::int64_t>(
							bridge_towers::SIDE_PIER_REACH_M * scale);
					const std::int64_t pier_reach_squared = pier_reach * pier_reach;
					const auto near_path = [&](int x, int z) {
						for (const auto idx : group_indices)
							for (const auto &point : paths[idx]) {
								if (dist2(point, {x, z}) <= pier_reach_squared)
									return true;
							}
						return false;
					};
					std::vector<float> pier_us;
					for (const auto &[x, z] : mapped_supports.minor)
						if (near_path(x, z))
							pier_us.push_back((x - axis_start.first) * axis_dx +
											  (z - axis_start.second) * axis_dz);
					const auto side_end = [&](float tower_u, float direction) {
						std::optional<float> nearest;
						for (const float u : pier_us) {
							const float distance = (u - tower_u) * direction;
							if (distance < 0.15f * main_length ||
									distance > 0.6f * main_length)
								continue;
							if (!nearest || distance < *nearest)
								nearest = distance;
						}
						return tower_u +
							   direction *
									   nearest.value_or(bridge_towers::DEFAULT_SIDE_SPAN *
														main_length);
					};
					float min_u = std::numeric_limits<float>::max();
					float max_u = std::numeric_limits<float>::lowest();
					for (const auto &[idx, values] : path_axis) {
						(void)idx;
						for (const float u : values) {
							min_u = std::min(min_u, u);
							max_u = std::max(max_u, u);
						}
					}
					const std::pair<float, float> anchors{
							std::max(side_end(saddles.front().first, -1.0f), min_u),
							std::min(side_end(saddles.back().first, 1.0f), max_u)};
					const auto deck_at = [&](float u) {
						return rust_numeric::round_i32(hull_at(profile_hull, u));
					};
					if (auto span = bridge_towers::make_cable_span(axis_start.first,
								axis_start.second, axis_dx, axis_dz, saddles, anchors,
								deck_at, towers.front()->paint, scale))
						mapped_cable_span =
								std::make_shared<const bridge_towers::CableSpan>(
										std::move(*span));
				}
				if (mapped_cable_span) {
					cable_carriers.clear();
					for (const auto idx : group_indices) {
						if (covered_ids.contains(bridge_ways[idx]->id))
							continue;
						if (std::any_of(paths[idx].begin(), paths[idx].end(),
									[&](const auto &point) {
										return mapped_cable_span->suspends(
												point.first, point.second);
									}))
							cable_carriers.insert(bridge_ways[idx]->id);
					}
				}
			}
			deck_y = profile_level;
			std::unordered_map<std::size_t, std::vector<int>> member_profiles;
			for (const auto &[idx, path] : paths) {
				if (covered_ids.contains(bridge_ways[idx]->id))
					continue;
				auto &ys = member_profiles[idx];
				const auto &us = path_axis[idx];
				const auto &terrain = path_terrain[idx];
				ys.reserve(path.size());
				for (std::size_t i = 0; i < path.size(); ++i) {
					const int y = follows_axis ? rust_numeric::round_i32(
														 hull_at(profile_hull, us[i]))
											   : profile_level;
					ys.push_back(std::max(y, terrain[i]));
				}
			}
			// Match Rust's per-member endpoint ramps: bridge profiles meet terrain
			// gradually at exposed ends, while joints and tagged ramp connections keep
			// their independently resolved deck height.
			for (const auto idx : group_indices) {
				if (covered_ids.contains(bridge_ways[idx]->id))
					continue;
				auto profile = member_profiles.find(idx);
				if (profile == member_profiles.end())
					continue;
				auto &ys = profile->second;
				const auto &terrain = path_terrain[idx];
				const std::size_t total = ys.size();
				if (total < 2)
					continue;
				const auto &way = *bridge_ways[idx];
				const std::pair<int, int> start{way.nodes.front().x, way.nodes.front().z};
				const std::pair<int, int> end{way.nodes.back().x, way.nodes.back().z};
				const auto boundary = [&](const auto &xz) {
					const auto it = endpoint_counts.find(xz);
					const bool natural_boundary = it != endpoint_counts.end() &&
												  it->second == 1 && is_boundary(xz);
					const bool landing = fork_landings.contains(xz);
					const bool raised_only = fork_raised.contains(xz) && !landing;
					return (natural_boundary || landing) && !raised_only &&
						   !profile_nonterrain_ends.contains(xz);
				};
				const int ground_start = terrain.front();
				const int ground_end = terrain.back();
				const bool ramp_start = boundary(start) && ys.front() > ground_start + 1;
				const bool ramp_end = boundary(end) && ys.back() > ground_end + 1;
				if (!ramp_start && !ramp_end) {
					for (std::size_t i = 0; i < total; ++i)
						ys[i] = std::max(ys[i], terrain[i]);
					continue;
				}
				const std::size_t cap = ramp_start && ramp_end
												? std::max<std::size_t>(total / 2, 1)
												: total - 1;
				const std::size_t ramp_len = std::clamp<std::size_t>(
						static_cast<std::size_t>(std::clamp(
								static_cast<float>(total) * 0.35f, 15.0f, 50.0f)),
						1, cap);
				if (ramp_start) {
					const int top = ys[ramp_len];
					for (std::size_t k = 0; k < ramp_len; ++k) {
						const float t = static_cast<float>(k) / ramp_len;
						const int ramp_y = rust_numeric::round_i32(
								ground_start + (top - ground_start) * t);
						ys[k] = std::min(ys[k], ramp_y);
					}
				}
				if (ramp_end) {
					const int top = ys[total - 1 - ramp_len];
					for (std::size_t k = 0; k < ramp_len; ++k) {
						const float t = static_cast<float>(k) / ramp_len;
						const int ramp_y = rust_numeric::round_i32(
								ground_end + (top - ground_end) * t);
						ys[total - 1 - k] = std::min(ys[total - 1 - k], ramp_y);
					}
				}
				for (std::size_t i = 0; i < total; ++i)
					ys[i] = std::max(ys[i], terrain[i]);
			}
			// Ease shared bridge profiles to their ground/joint holds, and propagate
			// grade limits across coincident members of the same deck.
			std::vector<std::vector<std::pair<int, int>>> deck_cells;
			std::vector<std::vector<int>> deck_profiles, deck_needs;
			std::vector<bool> deck_live;
			std::vector<DeckHold> deck_holds;
			deck_cells.reserve(group_indices.size());
			deck_profiles.reserve(group_indices.size());
			deck_needs.reserve(group_indices.size());
			deck_live.reserve(group_indices.size());
			for (std::size_t m = 0; m < group_indices.size(); ++m) {
				const auto idx = group_indices[m];
				const auto &path = paths[idx];
				const auto &terrain = path_terrain[idx];
				deck_cells.push_back(path);
				deck_live.push_back(!covered_ids.contains(bridge_ways[idx]->id));
				const auto profile = member_profiles.find(idx);
				deck_profiles.push_back(profile == member_profiles.end()
												? std::vector<int>{}
												: profile->second);
				const auto needs = path_needs.find(idx);
				deck_needs.push_back(needs == path_needs.end() ? terrain : needs->second);
				if (!deck_live.back() || deck_profiles.back().empty())
					continue;
				const auto &way = *bridge_ways[idx];
				for (const auto &[xz, cell] : {std::pair{std::pair{way.nodes.front().x,
																way.nodes.front().z},
													  std::size_t{0}},
							 std::pair{std::pair{way.nodes.back().x, way.nodes.back().z},
									 deck_profiles.back().size() - 1}}) {
					const auto endpoint = endpoint_counts.find(xz);
					const bool natural_boundary = endpoint != endpoint_counts.end() &&
												  endpoint->second == 1 &&
												  is_boundary(xz);
					const bool landing = fork_landings.contains(xz);
					const bool raised_only = fork_raised.contains(xz) && !landing;
					const bool anchor = (natural_boundary || landing) && !raised_only &&
										!cut_ends.contains(xz) &&
										!profile_nonterrain_ends.contains(xz);
					if (anchor) {
						int y = terrain[cell];
						if (connectivity.is_shared(xz.first, xz.second))
							y = highways::junction_level(editor, xz.first, xz.second);
						deck_needs.back()[cell] = y;
						deck_holds.push_back({m, cell, y});
					} else if (const auto joint = resolved_joints.find(xz);
							   joint != resolved_joints.end()) {
						deck_needs.back()[cell] =
								std::max(deck_needs.back()[cell], joint->second);
						deck_holds.push_back({m, cell, joint->second});
					}
				}
			}
			// A covered carriageway that meets an at-grade road still needs to
			// bring its owning deck down to the shared junction height. Otherwise
			// the visible deck can bridge across a road fork while the covered
			// member is suppressed from rendering.
			for (const auto idx : group_indices) {
				if (!covered_ids.contains(bridge_ways[idx]->id))
					continue;
				const auto &way = *bridge_ways[idx];
				if (is_non_vehicular_bridge_highway(way))
					continue;
				const auto owner = cover_of.find(idx);
				if (owner == cover_of.end())
					continue;
				const auto owner_slot = std::find(
						group_indices.begin(), group_indices.end(), owner->second);
				if (owner_slot == group_indices.end())
					continue;
				const auto m =
						static_cast<std::size_t>(owner_slot - group_indices.begin());
				if (deck_profiles[m].empty())
					continue;
				for (const auto *node : {&way.nodes.front(), &way.nodes.back()}) {
					const std::pair<int, int> xz{node->x, node->z};
					const auto roads = roads_out.find(xz);
					const bool on_grade =
							roads != roads_out.end() &&
							std::any_of(roads->second.begin(), roads->second.end(),
									[&](const RoadOut &road) {
										return road.at_grade && road.vehicular;
									}) &&
							std::all_of(roads->second.begin(), roads->second.end(),
									[&](const RoadOut &road) { return road.at_grade; });
					if (!on_grade || !(is_boundary(xz) || fork_landings.contains(xz)) ||
							external_ramp_ends.contains(xz) || joins_external_bridge(xz))
						continue;
					std::size_t nearest = 0;
					for (std::size_t i = 1; i < deck_cells[m].size(); ++i)
						if (dist2(deck_cells[m][i], xz) <
								dist2(deck_cells[m][nearest], xz))
							nearest = i;
					const bool already_held = std::any_of(deck_holds.begin(),
							deck_holds.end(), [&](const DeckHold &hold) {
								return hold.member == m && hold.cell == nearest;
							});
					if (already_held)
						continue;
					const int y = highways::junction_level(editor, xz.first, xz.second);
					deck_needs[m][nearest] = y;
					deck_holds.push_back({m, nearest, y});
				}
			}
			for (const auto &ramp : pending_ramps) {
				if (resolved_joints.contains(ramp.endpoint))
					continue;
				for (std::size_t m = 0; m < group_indices.size(); ++m) {
					const auto idx = group_indices[m];
					if (!deck_live[m] || deck_profiles[m].empty())
						continue;
					const auto &way = *bridge_ways[idx];
					std::optional<std::size_t> cell;
					if (way.nodes.front().x == ramp.endpoint.first &&
							way.nodes.front().z == ramp.endpoint.second)
						cell = 0;
					else if (way.nodes.back().x == ramp.endpoint.first &&
							 way.nodes.back().z == ramp.endpoint.second)
						cell = deck_profiles[m].size() - 1;
					if (!cell)
						continue;
					const int hold = std::min(deck_profiles[m][*cell], ramp.cap);
					deck_needs[m][*cell] = hold;
					deck_holds.push_back({m, *cell, hold});
					break;
				}
			}
			for (const auto &hold : deck_holds)
				if (hold.member < deck_needs.size() &&
						hold.cell < deck_needs[hold.member].size())
					deck_needs[hold.member][hold.cell] = hold.y;
			settle_deck(deck_profiles, deck_cells, deck_needs, deck_live, deck_holds);
			for (std::size_t m = 0; m < group_indices.size(); ++m) {
				if (!deck_live[m])
					continue;
				const auto &terrain = path_terrain[group_indices[m]];
				for (std::size_t i = 0; i < deck_profiles[m].size(); ++i)
					deck_profiles[m][i] = std::max(deck_profiles[m][i], terrain[i]);
				member_profiles[group_indices[m]] = std::move(deck_profiles[m]);
			}
			for (const auto idx : group_indices) {
				if (covered_ids.contains(bridge_ways[idx]->id))
					continue;
				const auto profile = member_profiles.find(idx);
				if (profile == member_profiles.end() || profile->second.empty())
					continue;
				const auto &way = *bridge_ways[idx];
				for (std::size_t endpoint = 0; endpoint < 2; ++endpoint) {
					const auto &node =
							endpoint == 0 ? way.nodes.front() : way.nodes.back();
					const std::pair<int, int> xz{node.x, node.z};
					const auto count = endpoint_counts.find(xz);
					if (count == endpoint_counts.end() || count->second != 1)
						continue;
					const int y = endpoint == 0 ? profile->second.front()
												: profile->second.back();
					auto [joint, inserted] = resolved_joints.try_emplace(xz, y);
					if (!inserted)
						joint->second = std::max(joint->second, y);
				}
			}
			for (const auto idx : group_indices) {
				if (covered_ids.contains(bridge_ways[idx]->id))
					continue;
				const auto profile = member_profiles.find(idx);
				if (profile == member_profiles.end())
					continue;
				const auto &path = paths[idx];
				const int layer = effective_layer(*bridge_ways[idx]);
				const bool member_has_module =
						structure_has_module &&
						!is_non_vehicular_bridge_highway(*bridge_ways[idx]);
				int half_width = highway_block_range(*bridge_ways[idx], scale);
				if (member_has_module) {
					const int width =
							member_range(idx) +
							(widened_ids.contains(bridge_ways[idx]->id) ? 1 : 0);
					if (const auto module_idx = bridge_modules::pick_module_index(
								width, total_length, asset_root))
						half_width = bridge_modules::module_half_width(
								*module_idx, asset_root);
				}
				for (std::size_t i = 0; i < path.size(); ++i) {
					const int y = profile->second[i];
					for (int dx = -half_width; dx <= half_width; ++dx) {
						for (int dz = -half_width; dz <= half_width; ++dz) {
							const auto key =
									std::pair{path[i].first + dx, path[i].second + dz};
							auto [it, inserted] =
									resolved_decks.try_emplace(key, y, layer);
							if (!inserted && y > it->second.first)
								it->second = {y, layer};
						}
					}
				}
			}

			std::unordered_map<std::pair<int, int>, bool, XZPairHash>
					boundary_with_external_ramp;
			for (const auto &entry : endpoint_counts)
				boundary_with_external_ramp[entry.first] =
						external_ramp_ends.contains(entry.first);
			for (const auto &ramp : pending_ramps) {
				int ramp_deck_y = deck_y;
				for (const auto idx : group_indices) {
					const auto *member = bridge_ways[idx];
					const auto profile = member_profiles.find(idx);
					if (profile == member_profiles.end() || profile->second.empty())
						continue;
					if (member->nodes.front().x == ramp.endpoint.first &&
							member->nodes.front().z == ramp.endpoint.second) {
						ramp_deck_y = profile->second.front();
						break;
					}
					if (member->nodes.back().x == ramp.endpoint.first &&
							member->nodes.back().z == ramp.endpoint.second) {
						ramp_deck_y = profile->second.back();
						break;
					}
				}
				BridgeRampInfo info;
				info.ys =
						ramp_profile(ramp.ground, ramp_deck_y, ramp.bridge_side_at_start);
				result.ramps_.emplace(ramp.way->id, std::move(info));
			}

			for (const auto &idx : group_indices) {
				const auto &way = *bridge_ways[idx];
				const auto &s = way.nodes.front();
				const auto &e = way.nodes.back();
				BridgeMemberInfo info;
				info.deck_y = deck_y;
				info.structure_id = structure_id;
				info.style = group_style;
				info.deck_design = deck_design;
				info.lit = lit;
				if (follows_axis)
					info.structure_axis = std::make_pair(
							std::make_pair(static_cast<float>(axis_start.first),
									static_cast<float>(axis_start.second)),
							std::make_pair(axis_dx, axis_dz));
				info.start_is_group_boundary = is_edge({s.x, s.z});
				info.end_is_group_boundary = is_edge({e.x, e.z});
				info.start_internal_ramp = decide_internal_ramp({s.x, s.z}, deck_y,
						node_members, boundary_with_external_ramp, editor);
				info.end_internal_ramp = decide_internal_ramp({e.x, e.z}, deck_y,
						node_members, boundary_with_external_ramp, editor);
				info.covered_by_wider = covered_ids.contains(way.id);
				if (cable_carriers.contains(way.id))
					info.cable_pylons = cable_pylons;
				if (cable_carriers.contains(way.id))
					info.cable_span = mapped_cable_span;
				if (const auto profile = member_profiles.find(idx);
						profile != member_profiles.end())
					info.ys = profile->second;
				if (const auto owner = cover_of.find(idx); owner != cover_of.end()) {
					const auto profile = member_profiles.find(owner->second);
					const auto cells = paths.find(idx);
					const auto carrying = paths.find(owner->second);
					if (profile != member_profiles.end() && cells != paths.end() &&
							carrying != paths.end() && !carrying->second.empty()) {
						for (const auto &cell : cells->second) {
							std::size_t nearest = 0;
							for (std::size_t i = 1; i < carrying->second.size(); ++i)
								if (dist2(carrying->second[i], cell) <
										dist2(carrying->second[nearest], cell))
									nearest = i;
							if (nearest < profile->second.size())
								info.carried_ys.push_back(profile->second[nearest]);
						}
					}
				}
				if (structure_has_module && !info.covered_by_wider &&
						!is_non_vehicular_bridge_highway(way)) {
					const int width =
							member_range(idx) + (widened_ids.contains(way.id) ? 1 : 0);
					info.module_idx = bridge_modules::pick_module_index(
							width, total_length, asset_root);
					if (info.module_idx)
						info.module_half_width = bridge_modules::module_half_width(
								*info.module_idx, asset_root);
				}
				result.members_.emplace(way.id, info);
			}
		}
	}

	// A raised road linking the ends of two resolved bridge decks carries the
	// shared deck levels across the gap instead of being terrain-following.
	for (const auto *way : other_highway_ways) {
		if (!is_ramp_candidate(*way) || claimed_ramp_ways.contains(way->id) ||
				result.ramps_.contains(way->id) || way->nodes.size() < 2)
			continue;
		const auto &start = way->nodes.front();
		const auto &end = way->nodes.back();
		const auto y_start = resolved_joints.find({start.x, start.z});
		const auto y_end = resolved_joints.find({end.x, end.z});
		if (y_start == resolved_joints.end() || y_end == resolved_joints.end())
			continue;
		const auto cells = way_cells(*way);
		if (cells.empty())
			continue;
		BridgeRampInfo link;
		link.ys.reserve(cells.size());
		const auto last = cells.size() - 1;
		for (std::size_t i = 0; i < cells.size(); ++i) {
			const double t = static_cast<double>(i) / std::max<std::size_t>(1, last);
			link.ys.push_back(rust_numeric::round_i32(
					static_cast<double>(y_start->second) +
					static_cast<double>(y_end->second - y_start->second) * t));
		}
		result.ramps_.emplace(way->id, std::move(link));
	}

	// A one-way ramp can meet a same-flow road at an unambiguous short fork.
	// Keep both arm IDs so car planning can center their lanes and follow the
	// ramp all the way down to the shared foot instead of stopping above it.
	for (const auto *way : other_highway_ways) {
		const auto ramp = result.ramps_.find(way->id);
		if (ramp == result.ramps_.end() || ramp->second.ys.size() < 2 ||
				std::abs(ramp->second.ys.front() - ramp->second.ys.back()) < 2 ||
				way->nodes.size() != 2)
			continue;
		const std::size_t start = static_cast<std::size_t>(
				ramp->second.ys.back() < ramp->second.ys.front());
		const auto &foot = way->nodes[start];
		const std::pair<int, int> foot_xz{foot.x, foot.z};
		if (node_to_bridge_indices.contains(foot_xz))
			continue;
		const auto attached = node_to_other_highways.find(foot_xz);
		if (attached == node_to_other_highways.end())
			continue;
		std::vector<const ProcessedWay *> others;
		for (const auto candidate_idx : attached->second) {
			const auto *candidate = other_highway_ways[candidate_idx];
			if (candidate->id != way->id && !result.ramps_.contains(candidate->id))
				others.push_back(candidate);
		}
		if (const auto fork = ramp_fork_at(*way, start, others, scale)) {
			ramp->second.fork = fork->first;
			result.fork_arms_[way->id] = way->nodes[start].id;
			result.fork_arms_[fork->second] = std::nullopt;
		}
	}

	// Plan rail decks after road bridge profiles are resolved. This mirrors Rust's
	// carried-track detection and shared level for connected rail viaducts.
	std::vector<const ProcessedWay *> rail_bridge_ways;
	for (const auto &element : elements)
		if (element.is_way() && railways::renders_as_rail_bridge(element.as_way()))
			rail_bridge_ways.push_back(&element.as_way());
	if (!rail_bridge_ways.empty()) {
		std::unordered_map<std::pair<int, int>, std::vector<std::size_t>, XZPairHash>
				rail_endpoints;
		int min_x = std::numeric_limits<int>::max();
		int min_z = std::numeric_limits<int>::max();
		int max_x = std::numeric_limits<int>::lowest();
		int max_z = std::numeric_limits<int>::lowest();
		for (std::size_t i = 0; i < rail_bridge_ways.size(); ++i) {
			const auto &way = *rail_bridge_ways[i];
			const auto &start = way.nodes.front();
			const auto &end = way.nodes.back();
			rail_endpoints[{start.x, start.z}].push_back(i);
			if (start.x != end.x || start.z != end.z)
				rail_endpoints[{end.x, end.z}].push_back(i);
			for (const auto &node : way.nodes) {
				min_x = std::min(min_x, node.x);
				min_z = std::min(min_z, node.z);
				max_x = std::max(max_x, node.x);
				max_z = std::max(max_z, node.z);
			}
		}
		GradeObstacleIndex rail_obstacles;
		rail_obstacles.build(elements, scale, min_x, min_z, max_x, max_z);
		UnionFind rail_uf(rail_bridge_ways.size());
		for (const auto &[endpoint, indices] : rail_endpoints) {
			(void)endpoint;
			std::unordered_map<int, std::vector<std::size_t>> by_layer;
			for (const auto index : indices)
				by_layer[effective_layer(*rail_bridge_ways[index])].push_back(index);
			for (const auto &[layer, group] : by_layer) {
				(void)layer;
				for (std::size_t i = 1; i < group.size(); ++i)
					rail_uf.unite(group.front(), group[i]);
			}
		}
		std::unordered_set<std::uint64_t> carried_ids;
		for (const auto *way : rail_bridge_ways) {
			const auto path = railways::build_smoothed_centerline(*way);
			if (path.empty())
				continue;
			const int layer = effective_layer(*way);
			std::vector<std::optional<int>> road_y(path.size());
			std::size_t carried = 0;
			for (std::size_t i = 0; i < path.size(); ++i) {
				int best_distance = std::numeric_limits<int>::max();
				for (int dx = -2; dx <= 2; ++dx)
					for (int dz = -2; dz <= 2; ++dz) {
						auto deck = resolved_decks.find(
								{path[i].first + dx, path[i].second + dz});
						const int distance = std::abs(dx) + std::abs(dz);
						if (deck != resolved_decks.end() &&
								deck->second.second == layer &&
								distance < best_distance) {
							best_distance = distance;
							road_y[i] = deck->second.first;
						}
					}
				carried += road_y[i].has_value();
			}
			if (carried * 10 < path.size() * 9)
				continue;
			for (std::size_t i = 1; i < road_y.size(); ++i)
				if (!road_y[i])
					road_y[i] = road_y[i - 1];
			for (std::size_t i = road_y.size(); i-- > 1;)
				if (!road_y[i - 1])
					road_y[i - 1] = road_y[i];
			RailDeckInfo info;
			info.kind = RailDeckKind::Carried;
			info.ys.reserve(path.size());
			for (std::size_t i = 0; i < path.size(); ++i)
				info.ys.push_back(std::max(road_y[i].value_or(0),
						editor.get_ground_level(path[i].first, path[i].second)));
			result.rail_decks_[way->id] = std::move(info);
			carried_ids.insert(way->id);
		}
		// Nearby parallel tracks on the same layer share a rail deck even when
		// their OSM ways do not meet at a common endpoint. Carried tracks keep
		// the road deck profile and must not merge into a rail-only group.
		std::vector<std::array<int, 4>> rail_bboxes;
		rail_bboxes.reserve(rail_bridge_ways.size());
		for (const auto *way : rail_bridge_ways)
			rail_bboxes.push_back(way_bbox(*way));
		const int side_by_side_margin =
				static_cast<int>(std::ceil(2 * railways::RAIL_DECK_HALF_WIDTH + 1 +
										   railways::RAIL_DECK_GAP_FILL + 0.5f));
		for (std::size_t a = 0; a < rail_bridge_ways.size(); ++a) {
			if (carried_ids.contains(rail_bridge_ways[a]->id))
				continue;
			for (std::size_t b = a + 1; b < rail_bridge_ways.size(); ++b) {
				if (carried_ids.contains(rail_bridge_ways[b]->id) ||
						rail_uf.find(a) == rail_uf.find(b) ||
						!bboxes_touch(
								rail_bboxes[a], rail_bboxes[b], side_by_side_margin) ||
						!rails_side_by_side(*rail_bridge_ways[a], *rail_bridge_ways[b]))
					continue;
				rail_uf.unite(a, b);
			}
		}

		std::unordered_map<std::size_t, std::vector<std::size_t>> rail_groups;
		for (std::size_t i = 0; i < rail_bridge_ways.size(); ++i)
			if (!carried_ids.contains(rail_bridge_ways[i]->id))
				rail_groups[rail_uf.find(i)].push_back(i);
		for (const auto &[root, group] : rail_groups) {
			(void)root;
			int terrain_min = std::numeric_limits<int>::max();
			int terrain_max = std::numeric_limits<int>::lowest();
			int floor_y = std::numeric_limits<int>::lowest();
			int layer = 0;
			bool arch = false;
			for (const auto index : group) {
				const auto &way = *rail_bridge_ways[index];
				layer = std::max(layer, effective_layer(way));
				arch = arch || bridge_styles::resolve_bridge_style_with_outline(
									   way, outlines) == bridge_styles::BridgeStyle::Arch;
				std::unordered_set<std::pair<int, int>, XZPairHash> own_nodes;
				for (const auto &node : way.nodes)
					own_nodes.insert({node.x, node.z});
				const auto path = railways::build_smoothed_centerline(way);
				for (std::size_t p = 0; p < path.size(); ++p) {
					const auto &[x, z] = path[p];
					const int ground = editor.get_ground_level(x, z);
					terrain_min = std::min(terrain_min, ground);
					terrain_max = std::max(terrain_max, ground);
					if (const auto lower = resolved_decks.find({x, z});
							lower != resolved_decks.end() &&
							lower->second.second < effective_layer(way))
						floor_y = std::max(
								floor_y, lower->second.first + STACKED_DECK_HEADROOM);
					if (const auto *nearby = rail_obstacles.at(x, z)) {
						const auto &[px, pz] = path[p == 0 ? p : p - 1];
						const auto &[nx, nz] = path[std::min(p + 1, path.size() - 1)];
						const float hx = static_cast<float>(nx - px);
						const float hz = static_cast<float>(nz - pz);
						for (const auto segment_index : *nearby) {
							const auto &segment = rail_obstacles.segments[segment_index];
							if (point_segment_distance(static_cast<float>(x),
										static_cast<float>(z), segment) > segment.reach ||
									!crosses_segment(hx, hz, segment))
								continue;
							const auto *obstacle_way = rail_obstacles.ways[segment.way];
							if (std::any_of(obstacle_way->nodes.begin(),
										obstacle_way->nodes.end(), [&](const auto &node) {
											return own_nodes.contains({node.x, node.z});
										}))
								continue;
							floor_y = std::max(floor_y, ground + segment.headroom);
						}
					}
				}
			}
			if (terrain_max == std::numeric_limits<int>::lowest())
				continue;
			int clearance = railways::RAIL_BRIDGE_FLAT_CLEARANCE +
							std::max(0, layer - 1) * LAYER_HEIGHT_STEP;
			if (arch)
				clearance = std::max(clearance, ARCH_MIN_CLEARANCE);
			const int deck_y =
					terrain_max - terrain_min < railways::RAIL_BRIDGE_DIP_THRESHOLD
							? terrain_max + clearance
							: terrain_max;
			for (const auto index : group) {
				const auto &way = *rail_bridge_ways[index];
				const auto path = railways::build_smoothed_centerline(way);
				std::vector<int> terrain;
				terrain.reserve(path.size());
				for (const auto &[x, z] : path)
					terrain.push_back(editor.get_ground_level(x, z));
				const auto &start = way.nodes.front();
				const auto &end = way.nodes.back();
				const auto start_members = rail_endpoints.find({start.x, start.z});
				const auto end_members = rail_endpoints.find({end.x, end.z});
				const bool start_internal = start_members != rail_endpoints.end() &&
											start_members->second.size() > 1;
				const bool end_internal = end_members != rail_endpoints.end() &&
										  end_members->second.size() > 1;
				RailDeckInfo info;
				info.kind = RailDeckKind::Level;
				info.level_y = std::max(deck_y, floor_y);
				info.start_is_boundary = !start_internal;
				info.end_is_boundary = !end_internal;
				info.ys = railways::fit_rail_deck(path, terrain,
						railways::rail_bridge_profile(
								terrain, info.level_y, start_internal, end_internal),
						{start_internal, end_internal});
				result.rail_decks_[way.id] = std::move(info);
			}
		}
		// A mapped suspension cable carries a nearby railway deck too. Mark the
		// same local road-deck footprint Rust uses, then let the rail renderer
		// omit supports which would collide with the cables above it.
		std::unordered_map<std::pair<int, int>, int, XZPairHash> hung_decks;
		for (const auto &element : elements) {
			if (!element.is_way())
				continue;
			const auto &way = element.as_way();
			const auto member = result.members_.find(way.id);
			if (member == result.members_.end() || !member->second.cable_span ||
					member->second.ys.empty())
				continue;
			const auto cells = way_cells(way);
			const auto count = std::min(cells.size(), member->second.ys.size());
			const int half = highway_block_range(way, scale);
			for (std::size_t i = 0; i < count; ++i) {
				const auto [x, z] = cells[i];
				if (!member->second.cable_span->suspends(x, z))
					continue;
				for (int dx = -half; dx <= half; ++dx)
					for (int dz = -half; dz <= half; ++dz) {
						auto [it, inserted] = hung_decks.try_emplace(
								std::pair{x + dx, z + dz}, member->second.ys[i]);
						if (!inserted)
							it->second = std::max(it->second, member->second.ys[i]);
					}
			}
		}
		for (const auto *way : rail_bridge_ways) {
			auto deck = result.rail_decks_.find(way->id);
			if (deck == result.rail_decks_.end() || deck->second.ys.empty())
				continue;
			const auto cells = railways::build_smoothed_centerline(*way);
			const auto count = std::min(cells.size(), deck->second.ys.size());
			deck->second.hung.assign(deck->second.ys.size(), false);
			for (std::size_t i = 0; i < count; ++i) {
				const auto [x, z] = cells[i];
				const int y = deck->second.ys[i];
				for (int dx = -RAIL_ON_DECK_REACH;
						dx <= RAIL_ON_DECK_REACH && !deck->second.hung[i]; ++dx)
					for (int dz = -RAIL_ON_DECK_REACH; dz <= RAIL_ON_DECK_REACH; ++dz) {
						const auto found = hung_decks.find({x + dx, z + dz});
						if (found != hung_decks.end() && found->second >= y - 1) {
							deck->second.hung[i] = true;
							break;
						}
					}
			}
		}
	}
	return result;
}

const BridgeMemberInfo *BridgeStructureMap::lookup_member(std::uint64_t way_id) const
{
	auto it = members_.find(way_id);
	return it == members_.end() ? nullptr : &it->second;
}

const BridgeRampInfo *BridgeStructureMap::lookup_ramp(std::uint64_t way_id) const
{
	auto it = ramps_.find(way_id);
	return it == ramps_.end() ? nullptr : &it->second;
}

const RailDeckInfo *BridgeStructureMap::rail_deck(std::uint64_t way_id) const
{
	auto it = rail_decks_.find(way_id);
	return it == rail_decks_.end() ? nullptr : &it->second;
}

std::optional<int> BridgeStructureMap::landing_y(int x, int z) const
{
	const auto it = landings_.find({x, z});
	return it == landings_.end() ? std::nullopt : std::optional<int>(it->second);
}

BridgeSurfaceMap BridgeSurfaceMap::build(const std::vector<ProcessedElement> &elements,
		const BridgeStructureMap &structures, double scale, const WorldEditor *editor)
{
	BridgeSurfaceMap result;
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (way.nodes.size() < 2 || !way.tags.contains("highway"))
			continue;
		const auto *info = structures.lookup_member(way.id);
		const auto *ramp = structures.lookup_ramp(way.id);
		if (!info && !ramp)
			continue;
		if (info && info->covered_by_wider)
			continue;
		const int block_range = info && info->module_idx
										? info->module_half_width
										: highway_block_range(way, scale);

		std::size_t total_bresenham = 1;
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const auto &a = way.nodes[i - 1];
			const auto &b = way.nodes[i];
			total_bresenham += static_cast<std::size_t>(
					std::max(std::abs(b.x - a.x), std::abs(b.z - a.z)));
		}
		const std::size_t raw_ramp = static_cast<std::size_t>(
				std::clamp(static_cast<float>(total_bresenham) * 0.35f, 15.0f, 50.0f));
		const std::size_t internal_ramp_length = std::clamp<std::size_t>(
				raw_ramp, 1, std::max<std::size_t>(1, total_bresenham / 2));

		std::size_t tds = 0;
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const auto &prev = way.nodes[i - 1];
			const auto &cur = way.nodes[i];
			const auto points = bresenham_line(prev.x, 0, prev.z, cur.x, 0, cur.z);
			const std::size_t skip_first = i == 1 ? 0 : 1;
			for (std::size_t point_idx = skip_first; point_idx < points.size();
					++point_idx) {
				const auto &p = points[point_idx];
				const int x = std::get<0>(p);
				const int z = std::get<2>(p);
				const int cell_y =
						info ? info->y_at(tds, total_bresenham, internal_ramp_length)
							 : ramp->y_at(tds);
				for (int dx = -block_range; dx <= block_range; ++dx) {
					for (int dz = -block_range; dz <= block_range; ++dz) {
						const std::pair<int, int> cell{x + dx, z + dz};
						auto existing = result.deck_y_.find(cell);
						if (existing == result.deck_y_.end())
							result.deck_y_.emplace(cell, cell_y);
						else
							existing->second = std::max(existing->second, cell_y);
						auto low = result.deck_low_y_.find(cell);
						if (low == result.deck_low_y_.end())
							result.deck_low_y_.emplace(cell, cell_y);
						else
							low->second = std::min(low->second, cell_y);
					}
				}
				++tds;
			}
		}
	}
	// Rail viaducts are narrower than road decks. Preserve their centerline
	// identity for joined-deck layout and their profile in the shelter map.
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		const auto *rail = structures.rail_deck(way.id);
		if (!rail || rail->kind != RailDeckKind::Level)
			continue;
		const auto path = railways::build_smoothed_centerline(way);
		for (std::size_t i = 0; i < path.size(); ++i) {
			const auto &[x, z] = path[i];
			const int y = rail->ys.empty() ? rail->level_y
										   : rail->ys[std::min(i, rail->ys.size() - 1)];
			result.rail_tracks_.try_emplace({x, z}, way.id, y);
		}
	}
	// Use the exact deck layout (curbs and joined-track ballast included) for
	// shelter detection and support collision checks, rather than approximating
	// every rail bridge with a 3x3 patch around its centerline.
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		const auto *rail = structures.rail_deck(way.id);
		if (!rail || rail->kind != RailDeckKind::Level)
			continue;
		std::vector<int> heights = rail->ys;
		if (heights.empty()) {
			heights.assign(
					railways::build_smoothed_centerline(way).size(), rail->level_y);
		}
		for (const auto &[cell, y] :
				railways::rail_deck_footprint(result, way, heights)) {
			auto [it, inserted] = result.rail_deck_y_.try_emplace(cell, y);
			if (!inserted)
				it->second = std::min(it->second, y);
		}
	}
	// Mark at-grade roads/tracks below a raised deck, including the whole road
	// footprint and a one-cell shoulder. Match Rust's coarse spatial prefilter
	// and grade-obstacle eligibility: tunnels, elevated ways, pedestrian
	// features, and approach ramps are not support blockers.
	std::unordered_set<std::pair<int, int>, XZPairHash> deck_buckets;
	for (const auto &entry : result.deck_y_)
		deck_buckets.emplace(div_euclid(entry.first.first, OBSTACLE_GRID_CELL),
				div_euclid(entry.first.second, OBSTACLE_GRID_CELL));
	for (const auto &entry : result.rail_deck_y_)
		deck_buckets.emplace(div_euclid(entry.first.first, OBSTACLE_GRID_CELL),
				div_euclid(entry.first.second, OBSTACLE_GRID_CELL));
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (structures.lookup_ramp(way.id))
			continue;
		const auto obstacle = grade_obstacle(way, scale);
		if (!obstacle)
			continue;
		const int reach = std::get<0>(*obstacle) + 1;
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const auto &a = way.nodes[i - 1];
			const auto &b = way.nodes[i];
			const int x0 = std::min(a.x, b.x) - reach;
			const int x1 = std::max(a.x, b.x) + reach;
			const int z0 = std::min(a.z, b.z) - reach;
			const int z1 = std::max(a.z, b.z) + reach;
			bool near_deck = false;
			for (int bx = div_euclid(x0, OBSTACLE_GRID_CELL);
					bx <= div_euclid(x1, OBSTACLE_GRID_CELL) && !near_deck; ++bx)
				for (int bz = div_euclid(z0, OBSTACLE_GRID_CELL);
						bz <= div_euclid(z1, OBSTACLE_GRID_CELL); ++bz)
					if (deck_buckets.contains({bx, bz})) {
						near_deck = true;
						break;
					}
			if (!near_deck)
				continue;
			const auto points = bresenham_line(way.nodes[i - 1].x, 0, way.nodes[i - 1].z,
					way.nodes[i].x, 0, way.nodes[i].z);
			for (const auto &p : points) {
				for (int dx = -reach; dx <= reach; ++dx)
					for (int dz = -reach; dz <= reach; ++dz) {
						const std::pair<int, int> cell{
								std::get<0>(p) + dx, std::get<2>(p) + dz};
						if (result.deck_y_.contains(cell) ||
								result.rail_deck_y_.contains(cell))
							result.grade_crossings_.insert(cell);
					}
			}
		}
	}
	if (editor) {
		auto parts = bridge_decks::plan(elements, structures, result, *editor, scale);
		std::unordered_map<std::uint64_t, std::shared_ptr<const bridge_decks::DeckParts>>
				shared_parts;
		shared_parts.reserve(parts.size());
		for (auto &[way_id, deck_parts] : parts) {
			for (const auto &[x, z, y] : deck_parts.rails)
				result.railings_.try_emplace({x, z}, y);
			for (const auto &[x, z, y] : deck_parts.lamps)
				result.railings_.try_emplace({x, z}, y);
			shared_parts.emplace(way_id, std::make_shared<const bridge_decks::DeckParts>(
												 std::move(deck_parts)));
		}
		result.set_deck_parts(std::move(shared_parts));
	}
	return result;
}

std::optional<int> BridgeSurfaceMap::deck_y_at(int x, int z) const
{
	const auto it = deck_y_.find({x, z});
	return it == deck_y_.end() ? std::nullopt : std::optional<int>(it->second);
}

std::optional<std::pair<int, int>> BridgeSurfaceMap::lane_span_at(int x, int z) const
{
	if (fills_.contains({x, z}))
		return std::nullopt;
	const auto high = deck_y_.find({x, z});
	const auto low = deck_low_y_.find({x, z});
	if (high == deck_y_.end() || low == deck_low_y_.end())
		return std::nullopt;
	return std::pair{low->second, high->second};
}

std::optional<int> BridgeSurfaceMap::rail_deck_at(int x, int z) const
{
	const auto it = rail_deck_y_.find({x, z});
	return it == rail_deck_y_.end() ? std::nullopt : std::optional<int>(it->second);
}

std::optional<int> BridgeSurfaceMap::curb_at(int x, int z) const
{
	const auto it = railings_.find({x, z});
	return it == railings_.end() ? std::nullopt : std::optional<int>(it->second);
}

std::optional<int> BridgeSurfaceMap::fill_at(int x, int z) const
{
	if (!fills_.contains({x, z}))
		return std::nullopt;
	return deck_y_at(x, z);
}

std::optional<std::pair<std::pair<int, int>, int>> BridgeSurfaceMap::nearest_deck_cell(
		int x, int z, int radius) const
{
	std::optional<std::tuple<int, std::pair<int, int>, int>> best;
	for (int dx = -radius; dx <= radius; ++dx) {
		for (int dz = -radius; dz <= radius; ++dz) {
			const std::pair<int, int> cell{x + dx, z + dz};
			const int distance = dx * dx + dz * dz;
			if (const auto it = deck_y_.find(cell);
					it != deck_y_.end() && (!best || distance < std::get<0>(*best)))
				best = std::tuple{distance, cell, it->second};
		}
	}
	if (!best)
		return std::nullopt;
	return std::pair{std::get<1>(*best), std::get<2>(*best)};
}

std::optional<std::pair<std::pair<int, int>, int>> BridgeSurfaceMap::nearest_railing(
		int x, int z, int radius) const
{
	std::optional<std::tuple<int, std::pair<int, int>, int>> best;
	for (int dx = -radius; dx <= radius; ++dx)
		for (int dz = -radius; dz <= radius; ++dz) {
			const std::pair<int, int> cell{x + dx, z + dz};
			const int distance = dx * dx + dz * dz;
			if (const auto it = railings_.find(cell);
					it != railings_.end() && (!best || distance < std::get<0>(*best)))
				best = std::tuple{distance, cell, it->second};
		}
	if (!best)
		return std::nullopt;
	return std::pair{std::get<1>(*best), std::get<2>(*best)};
}

std::optional<int> BridgeSurfaceMap::nearby_deck_y(int x, int z, int radius) const
{
	if (auto direct = deck_y_at(x, z))
		return direct;
	std::optional<int> found;
	// Rust scans the complete neighborhood and returns its highest deck. A
	// nearest-ring early return can select a lower deck when parallel or stacked
	// bridge footprints overlap the search area.
	for (int dx = -radius; dx <= radius; ++dx) {
		for (int dz = -radius; dz <= radius; ++dz) {
			if (dx == 0 && dz == 0)
				continue;
			if (auto y = deck_y_at(x + dx, z + dz))
				found = found ? std::max(*found, *y) : *y;
		}
	}
	return found;
}

bool BridgeSurfaceMap::deck_near(int x, int z, int y, int tolerance) const
{
	const auto high = deck_y_.find({x, z});
	const auto low = deck_low_y_.find({x, z});
	return high != deck_y_.end() && low != deck_low_y_.end() &&
		   low->second <= y + tolerance && high->second >= y - tolerance;
}

bool BridgeSurfaceMap::rail_deck_near(int x, int z, int y, int tolerance) const
{
	const auto it = rail_deck_y_.find({x, z});
	return it != rail_deck_y_.end() && std::abs(it->second - y) <= tolerance;
}

const bridge_decks::DeckParts *BridgeSurfaceMap::parts_of(std::uint64_t way_id) const
{
	const auto it = deck_parts_.find(way_id);
	return it == deck_parts_.end() ? nullptr : it->second.get();
}

void BridgeSurfaceMap::set_deck_parts(
		std::unordered_map<std::uint64_t, std::shared_ptr<const bridge_decks::DeckParts>>
				parts)
{
	deck_parts_ = std::move(parts);
	fills_.clear();
	for (const auto &[_, deck] : deck_parts_) {
		if (!deck)
			continue;
		for (const auto &[x, z, y] : deck->fills) {
			(void)y;
			// Rust marks only uncovered cells as fill. Preserve real road lanes
			// where another deck part overlaps the planned gap between decks.
			if (!deck_y_.contains({x, z}))
				fills_.emplace(x, z);
		}
	}
}

std::optional<std::pair<std::uint64_t, int>> BridgeSurfaceMap::rail_track_at(
		int x, int z) const
{
	const auto it = rail_tracks_.find({x, z});
	return it == rail_tracks_.end()
				   ? std::nullopt
				   : std::optional<std::pair<std::uint64_t, int>>(it->second);
}

bool BridgeSurfaceMap::support_blocked(int x, int z, int deck_y) const
{
	if (grade_crossings_.contains({x, z}))
		return true;
	const auto lower = deck_low_y_.find({x, z});
	const auto rail = rail_deck_y_.find({x, z});
	const auto is_lower = [deck_y](int y) { return y <= deck_y - LOWER_DECK_GAP; };
	return (lower != deck_low_y_.end() && is_lower(lower->second)) ||
		   (rail != rail_deck_y_.end() && is_lower(rail->second));
}

std::optional<int> BridgeSurfaceMap::supported_top(
		const WorldEditor &editor, int x, int z, int radius) const
{
	int low = std::numeric_limits<int>::max();
	int high = std::numeric_limits<int>::min();
	for (int dx = -radius; dx <= radius; ++dx)
		for (int dz = -radius; dz <= radius; ++dz) {
			if (const auto it = deck_low_y_.find({x + dx, z + dz});
					it != deck_low_y_.end()) {
				low = std::min(low, it->second);
				high = std::max(high, deck_y_.at({x + dx, z + dz}));
			}
		}
	if (low > high)
		return std::nullopt;
	return editor.highest_block_between(x, z, low - DECK_STRUCTURE_DEPTH, high);
}

bool BridgeSurfaceMap::deck_clears(int x, int z, int water_y) const
{
	const auto deck = deck_low_y_.find({x, z});
	return deck != deck_low_y_.end() && deck->second - DECK_STRUCTURE_DEPTH > water_y;
}

bool BridgeSurfaceMap::over_grade_way(int x, int z) const
{
	return grade_crossings_.contains({x, z});
}
}
