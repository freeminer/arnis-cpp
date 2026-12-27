#include "fm_street_grid.h"

#include "element_processing/bridges.h"
#include "element_processing/highways.h"
#include "element_processing/rail_track.h"
#include "bresenham.h"
#include "strict_parse.h"

#include <algorithm>
#include <array>
#include <climits>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <unordered_map>
#include <unordered_set>

namespace arnis::fm_street_grid
{
namespace
{
constexpr int ALONG_PER_BLOCK_ACROSS = 6;
constexpr int MIN_STRETCH = 6;
constexpr int ALONG_PER_DRIFT = 20;
constexpr int REACH = 6;
constexpr std::size_t RAIL_ALONG = 4;

struct Point
{
	int x;
	int z;
	bool operator==(const Point &) const = default;
};

struct PointHash
{
	std::size_t operator()(const Point &p) const noexcept
	{
		const auto x = static_cast<std::uint64_t>(static_cast<std::uint32_t>(p.x));
		const auto z = static_cast<std::uint64_t>(static_cast<std::uint32_t>(p.z));
		return std::hash<std::uint64_t>{}((x << 32) | z);
	}
};

struct NodeKey
{
	std::uint64_t id;
	int x;
	int z;
	bool operator==(const NodeKey &) const = default;
};

struct NodeKeyHash
{
	std::size_t operator()(const NodeKey &key) const noexcept
	{
		auto h = std::hash<std::uint64_t>{}(key.id);
		h ^= std::hash<std::uint32_t>{}(static_cast<std::uint32_t>(key.x)) + 0x9e3779b9U +
			 (h << 6) + (h >> 2);
		h ^= std::hash<std::uint32_t>{}(static_cast<std::uint32_t>(key.z)) + 0x9e3779b9U +
			 (h << 6) + (h >> 2);
		return h;
	}
};

struct Segment
{
	std::array<std::size_t, 2> ends;
	int len;
};

enum class Role
{
	Straightened,
	Pins,
	Ignored
};

std::optional<std::string_view> tag(const tags_t &tags, std::string_view key)
{
	const auto it = tags.find(std::string(key));
	return it == tags.end() ? std::nullopt : std::optional<std::string_view>(it->second);
}

bool zero_or_missing(const tags_t &tags, std::string_view key)
{
	const auto value = tag(tags, key);
	if (!value)
		return true;
	auto text = *value;
	while (!text.empty() && std::isspace(static_cast<unsigned char>(text.front())))
		text.remove_prefix(1);
	while (!text.empty() && std::isspace(static_cast<unsigned char>(text.back())))
		text.remove_suffix(1);
	const auto parsed = strict_parse::f64(text);
	return parsed && *parsed == 0.0;
}

bool no_or_missing(const tags_t &tags, std::string_view key)
{
	const auto value = tag(tags, key);
	return !value || *value == "no";
}

Role role(const ProcessedWay &way)
{
	const auto highway = tag(way.tags, "highway");
	if (!highway)
		return Role::Pins;
	if (*highway == "proposed" || *highway == "construction" || *highway == "abandoned" ||
			*highway == "razed" || *highway == "disused" || *highway == "planned")
		return Role::Ignored;
	const bool closed =
			way.nodes.size() > 2 && way.nodes.front().id == way.nodes.back().id;
	const bool excluded_highway = *highway == "platform" || *highway == "rest_area" ||
								  *highway == "services" || *highway == "elevator" ||
								  *highway == "corridor";
	const bool drawn =
			highways::surface_highway_type(way).has_value() && !excluded_highway &&
			!(closed && *highway == "pedestrian") && !bridges::is_bridge_way(way) &&
			no_or_missing(way.tags, "tunnel") && no_or_missing(way.tags, "covered") &&
			no_or_missing(way.tags, "indoor") && zero_or_missing(way.tags, "layer") &&
			zero_or_missing(way.tags, "level");
	return drawn ? Role::Straightened : Role::Pins;
}

bool is_rail(const ProcessedWay &way)
{
	const auto rail = tag(way.tags, "railway");
	if (!rail || (tag(way.tags, "tunnel") && *tag(way.tags, "tunnel") != "no"))
		return false;
	return *rail == "rail" || *rail == "light_rail" || *rail == "tram" ||
		   *rail == "narrow_gauge" || *rail == "preserved" || *rail == "funicular" ||
		   (*rail == "subway" && railways::is_at_grade_track(way));
}

std::unordered_set<Point, PointHash> rail_cells(
		const std::vector<ProcessedElement> &elements)
{
	std::unordered_set<Point, PointHash> cells;
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (!is_rail(way))
			continue;
		for (std::size_t i = 1; i < way.nodes.size(); ++i)
			for (const auto &[x, unused_y, z] : bresenham_line(way.nodes[i - 1].x, 0,
						 way.nodes[i - 1].z, way.nodes[i].x, 0, way.nodes[i].z)) {
				(void)unused_y;
				cells.insert({x, z});
			}
	}
	return cells;
}

std::optional<int> axis(int dx, int dz)
{
	const auto along = [](int a, int b) {
		return (b == 0 && a >= 2) || (b == 1 && a >= ALONG_PER_BLOCK_ACROSS);
	};
	if (along(dx, dz))
		return 0;
	if (along(dz, dx))
		return 1;
	return std::nullopt;
}

bool kept_by(const ProcessedNode &a, const ProcessedNode &b,
		const std::function<bool(int, int)> &near_water,
		const std::unordered_set<Point, PointHash> &rails)
{
	const bool along_x = std::abs(b.x - a.x) > std::abs(b.z - a.z);
	const int sx = along_x ? 0 : 1;
	const int sz = along_x ? 1 : 0;
	std::size_t by_rail = 0;
	for (const auto &[x, unused_y, z] : bresenham_line(a.x, 0, a.z, b.x, 0, b.z)) {
		(void)unused_y;
		for (int k = -REACH; k <= REACH; ++k) {
			const int px = x + k * sx;
			const int pz = z + k * sz;
			if (near_water(px, pz))
				return true;
			if (!rails.empty() && rails.contains({px, pz})) {
				if (++by_rail >= RAIL_ALONG)
					return true;
				break;
			}
		}
	}
	return false;
}

template <typename Join>
std::vector<std::size_t> groups(const std::vector<Segment> &segments, Join joins)
{
	std::vector<std::size_t> parent(segments.size());
	for (std::size_t i = 0; i < parent.size(); ++i)
		parent[i] = i;
	const auto find = [&](auto &&self, std::size_t i) -> std::size_t {
		if (parent[i] != i)
			parent[i] = self(self, parent[i]);
		return parent[i];
	};
	std::unordered_map<std::size_t, std::size_t> first;
	for (std::size_t s = 0; s < segments.size(); ++s) {
		for (const auto e : segments[s].ends) {
			if (!joins(e))
				continue;
			const auto [it, inserted] = first.emplace(e, s);
			if (inserted)
				continue;
			const auto a = find(find, it->second);
			const auto b = find(find, s);
			parent[std::max(a, b)] = std::min(a, b);
		}
	}
	std::vector<std::size_t> out(segments.size());
	for (std::size_t s = 0; s < segments.size(); ++s)
		out[s] = find(find, s);
	return out;
}

std::optional<int> line_within(
		const std::unordered_map<int, int> &on, const std::unordered_set<int> &fixed)
{
	if (on.empty() || fixed.size() > 1)
		return std::nullopt;
	auto [lo, hi] = std::minmax_element(on.begin(), on.end(),
			[](const auto &a, const auto &b) { return a.first < b.first; });
	if (!fixed.empty()) {
		const int line = *fixed.begin();
		return lo->first >= line - 1 && hi->first <= line + 1 ? std::optional<int>(line)
															  : std::nullopt;
	}
	if (hi->first - lo->first == 0)
		return lo->first;
	if (hi->first - lo->first == 1)
		return hi->second > lo->second ? hi->first : lo->first;
	if (hi->first - lo->first == 2)
		return lo->first + 1;
	return std::nullopt;
}
} // namespace

std::size_t straighten_streets(std::vector<ProcessedElement> &elements,
		const std::function<bool(int, int)> &near_water)
{
	std::unordered_map<NodeKey, std::size_t, NodeKeyHash> index;
	std::vector<NodeKey> keys;
	std::array<std::vector<Segment>, 2> segments;
	std::vector<std::array<std::uint32_t, 2>> ends;
	std::vector<std::size_t> kept;
	const auto rails = rail_cells(elements);
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (role(way) != Role::Straightened)
			continue;
		const bool cars =
				tag(way.tags, "highway") &&
				highways::is_carriageway(std::string(*tag(way.tags, "highway")));
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const auto &a = way.nodes[i - 1];
			const auto &b = way.nodes[i];
			const auto get_node = [&](const ProcessedNode &node) {
				const NodeKey key{node.id, node.x, node.z};
				const auto [it, inserted] = index.emplace(key, keys.size());
				if (inserted) {
					keys.push_back(key);
					ends.push_back({0, 0});
				}
				return it->second;
			};
			const std::array<std::size_t, 2> at{get_node(a), get_node(b)};
			for (const auto e : at)
				++ends[e][cars ? 1 : 0];
			const int dx = std::abs(b.x - a.x);
			const int dz = std::abs(b.z - a.z);
			if (const auto along = axis(dx, dz)) {
				if (kept_by(a, b, near_water, rails))
					kept.insert(kept.end(), at.begin(), at.end());
				segments[*along].push_back({at, std::max(dx, dz)});
			}
		}
	}
	if (keys.empty())
		return 0;
	std::vector<bool> pinned(keys.size(), false);
	for (const auto e : kept)
		pinned[e] = true;
	const auto pin = [&](const ProcessedNode &node) {
		const auto it = index.find({node.id, node.x, node.z});
		if (it != index.end())
			pinned[it->second] = true;
	};
	for (const auto &element : elements) {
		if (element.is_way()) {
			const auto &way = element.as_way();
			if (role(way) == Role::Pins)
				for (const auto &node : way.nodes)
					pin(node);
		} else if (element.is_relation()) {
			for (const auto &member : element.as_relation().members)
				for (const auto &node : member.way->nodes)
					pin(node);
		}
	}
	std::vector<std::array<std::optional<int>, 2>> lines(keys.size());
	for (std::size_t axis_index = 0; axis_index < segments.size(); ++axis_index) {
		const auto &segs = segments[axis_index];
		const auto across = [&](std::size_t e) {
			return axis_index == 0 ? keys[e].z : keys[e].x;
		};
		const auto along = [&](std::size_t e) {
			return axis_index == 0 ? keys[e].x : keys[e].z;
		};
		std::unordered_map<std::size_t, std::array<std::uint32_t, 2>> sides;
		for (const auto &seg : segs)
			for (std::size_t i = 0; i < 2; ++i) {
				const auto e = seg.ends[i];
				const auto side = along(seg.ends[1 - i]) > along(e) ? 1U : 0U;
				++sides[e][side];
			}
		const auto fork = [&](std::size_t e) {
			const auto it = sides.find(e);
			return it != sides.end() && (it->second[0] > 1 || it->second[1] > 1);
		};
		const auto joint = [&](std::size_t e) {
			return pinned[e] || ends[e][0] >= 3 || ends[e][1] >= 3 || fork(e);
		};
		const auto street = groups(segs, [&](std::size_t e) { return !fork(e); });
		const auto stretch = groups(segs, [&](std::size_t e) { return !joint(e); });
		struct StreetAccum
		{
			std::unordered_map<int, int> on;
			std::array<int, 4> extent{INT_MAX, INT_MIN, INT_MAX, INT_MIN};
		};
		struct StretchAccum
		{
			std::array<std::unordered_map<int, int>, 2> by_place;
			int len{0};
		};
		std::unordered_map<std::size_t, StreetAccum> on_street;
		std::unordered_map<std::size_t, StretchAccum> on_stretch;
		std::unordered_map<std::size_t, std::unordered_set<int>> fixed_street;
		std::unordered_map<std::size_t, std::unordered_set<int>> fixed_stretch;
		for (std::size_t s = 0; s < segs.size(); ++s) {
			auto &sa = on_street[street[s]];
			auto &ta = on_stretch[stretch[s]];
			for (const auto e : segs[s].ends) {
				if (pinned[e]) {
					fixed_street[street[s]].insert(across(e));
					fixed_stretch[stretch[s]].insert(across(e));
				}
				sa.on[across(e)] += segs[s].len;
				sa.extent = {std::min(sa.extent[0], along(e)),
						std::max(sa.extent[1], along(e)),
						std::min(sa.extent[2], across(e)),
						std::max(sa.extent[3], across(e))};
				ta.by_place[joint(e) ? 0 : 1][across(e)] += segs[s].len;
			}
			ta.len += segs[s].len;
		}
		enum class Fit
		{
			Line,
			Stretches,
			Slanted
		};
		struct StreetFit
		{
			Fit fit;
			int line{0};
		};
		std::unordered_map<std::size_t, StreetFit> fits;
		for (const auto &[root, values] : on_street) {
			if (const auto line = line_within(values.on, fixed_street[root])) {
				fits.emplace(root, StreetFit{Fit::Line, *line});
			} else if ((values.extent[3] - values.extent[2]) * ALONG_PER_DRIFT >
					   values.extent[1] - values.extent[0]) {
				fits.emplace(root, StreetFit{Fit::Slanted, 0});
			} else {
				fits.emplace(root, StreetFit{Fit::Stretches, 0});
			}
		}
		std::unordered_map<std::size_t, std::pair<int, int>> stretch_line;
		for (std::size_t s = 0; s < segs.size(); ++s) {
			const auto &by_place = on_stretch[stretch[s]].by_place;
			const auto len = on_stretch[stretch[s]].len;
			std::optional<int> line;
			const auto fit = fits[street[s]].fit;
			if (fit == Fit::Line) {
				line = fits[street[s]].line;
			} else if (fit == Fit::Stretches && len >= MIN_STRETCH) {
				line = line_within(by_place[1].empty() ? by_place[0] : by_place[1],
						fixed_stretch[stretch[s]]);
			}
			if (line)
				stretch_line[stretch[s]] = {*line, len};
		}
		std::unordered_map<std::size_t, std::pair<int, int>> joint_line;
		for (std::size_t s = 0; s < segs.size(); ++s) {
			const auto it = stretch_line.find(stretch[s]);
			if (it == stretch_line.end())
				continue;
			for (const auto e : segs[s].ends) {
				if (!joint(e) || pinned[e])
					continue;
				auto [at, inserted] = joint_line.emplace(e, it->second);
				if (!inserted && std::pair{it->second.second, -it->second.first} >
										 std::pair{at->second.second, -at->second.first})
					at->second = it->second;
			}
		}
		for (std::size_t s = 0; s < segs.size(); ++s) {
			const auto it = stretch_line.find(stretch[s]);
			if (it == stretch_line.end())
				continue;
			for (const auto e : segs[s].ends) {
				if (!joint(e))
					lines[e][axis_index] = it->second.first;
				else if (const auto jt = joint_line.find(e); jt != joint_line.end())
					lines[e][axis_index] = jt->second.first;
			}
		}
	}
	std::unordered_map<NodeKey, std::array<std::optional<int>, 2>, NodeKeyHash> moves;
	for (std::size_t i = 0; i < keys.size(); ++i) {
		const auto &line = lines[i];
		if ((line[0] && *line[0] != keys[i].z) || (line[1] && *line[1] != keys[i].x))
			moves.emplace(keys[i], std::array{line[1], line[0]});
	}
	const auto shift = [&](ProcessedNode &node) {
		const auto it = moves.find({node.id, node.x, node.z});
		if (it == moves.end())
			return;
		if (it->second[0])
			node.x = *it->second[0];
		if (it->second[1])
			node.z = *it->second[1];
	};
	for (auto &element : elements) {
		if (element.is_node()) {
			shift(std::get<ProcessedNode>(static_cast<variant_t &>(element)));
		} else if (element.is_way()) {
			for (auto &node : element.as_way().nodes)
				shift(node);
		}
	}
	return moves.size();
}

} // namespace arnis::fm_street_grid
