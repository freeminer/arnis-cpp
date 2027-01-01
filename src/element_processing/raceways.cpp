#include "raceways.h"

#include "../bresenham.h"
#include "../floodfill_cache.h"
#include "../strict_parse.h"
#include "../unicode_text.h"
#include "highways.h"
#include "road_markings.h"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <map>
#include <numbers>
#include <string_view>
#include <tuple>
#include <unordered_set>
#include <utility>

namespace arnis::raceways
{
namespace
{
enum class Discipline
{
	Circuit,
	Kart,
	Dirt,
	Model,
	Unknown
};

Discipline discipline(const Tags &tags)
{
	const auto found = tags.find("sport");
	if (found == tags.end())
		return Discipline::Unknown;
	const auto &sport = found->second;
	for (std::size_t begin = 0; begin <= sport.size();) {
		const auto sep = sport.find(';', begin);
		const auto end = sep == std::string::npos ? sport.size() : sep;
		const std::string_view item(sport.data() + begin, end - begin);
		const auto [a, b] = unicode_text::trim_whitespace(item);
		const auto name = item.substr(a, b - a);
		if (name == "motor" || name == "motorsport" || name == "motor_racing" ||
				name == "motorcycle_racing" || name == "auto_racing" ||
				name == "drag_racing")
			return Discipline::Circuit;
		if (name == "karting" || name == "kart" || name == "go_kart" || name == "go-kart")
			return Discipline::Kart;
		if (name == "motocross" || name == "enduro" || name == "supercross" ||
				name == "speedway" || name == "bmx" || name == "dirt_bike")
			return Discipline::Dirt;
		if (name == "rc_car" || name == "model" || name == "model_car" ||
				name == "modelrace" || name == "rc")
			return Discipline::Model;
		if (sep == std::string::npos)
			break;
		begin = sep + 1;
	}
	return Discipline::Unknown;
}
}

int default_half_width(const Tags &tags)
{
	int half = 5;
	switch (discipline(tags)) {
	case Discipline::Circuit:
		half = 6;
		break;
	case Discipline::Kart:
		half = 4;
		break;
	case Discipline::Dirt:
		half = 3;
		break;
	case Discipline::Model:
		half = 1;
		break;
	case Discipline::Unknown:
		break;
	}
	return is_pit_lane(tags) ? (half + 1) / 2 : half;
}

std::span<const Block> unsurfaced_palette(const Tags &tags)
{
	static const Block dirt[]{COARSE_DIRT, DIRT};
	return discipline(tags) == Discipline::Dirt ? std::span<const Block>(dirt)
												: std::span<const Block>{};
}

std::optional<Block> track_area_block(const Tags &tags)
{
	const auto area = tags.find("area"), type = tags.find("type");
	if ((area == tags.end() || area->second != "yes") &&
			(type == tags.end() || type->second != "multipolygon"))
		return std::nullopt;
	switch (discipline(tags)) {
	case Discipline::Circuit:
	case Discipline::Kart:
	case Discipline::Model:
		return GRAY_CONCRETE_POWDER;
	case Discipline::Dirt:
		return COARSE_DIRT;
	case Discipline::Unknown:
		return std::nullopt;
	}
	return std::nullopt;
}

int deck(const Tags &tags)
{
	const auto layer_tag = tags.find("layer"), bridge = tags.find("bridge");
	const int layer = std::max(0,
			layer_tag == tags.end() ? 0
									: strict_parse::i32(layer_tag->second).value_or(0));
	return bridge != tags.end() && bridge->second != "no" ? std::max(1, layer) : layer;
}

bool is_paved(const Tags &tags)
{
	const auto it = tags.find("surface");
	if (it == tags.end())
		return discipline(tags) != Discipline::Dirt;
	const auto &surface = it->second;
	return surface == "asphalt" || surface == "paved" || surface == "concrete" ||
		   surface == "concrete:plates" || surface == "concrete:lanes" ||
		   surface == "cement" || surface == "chipseal" || surface == "bitmac";
}

bool is_pit_lane(const Tags &tags)
{
	const auto it = tags.find("raceway");
	return it != tags.end() && (it->second == "pitlane" || it->second == "pit_lane" ||
									   it->second == "pit-lane" || it->second == "pit" ||
									   it->second == "pits");
}

namespace
{
const std::string *tag(const tags_t &tags, std::string_view key);
bool tag_is(const tags_t &tags, std::string_view key, std::string_view value);
bool paved_at_grade(const ProcessedWay &way);
}

struct Runoff::Impl
{
	std::vector<CoordinateBitmap> runs;
	std::unordered_map<std::uint64_t, std::vector<std::size_t>> bins;
};

namespace
{
int chunk32(int value)
{
	return value >= 0 ? value / 32 : (value - 31) / 32;
}

std::uint64_t chunk_key(int x, int z)
{
	return (std::uint64_t(static_cast<std::uint32_t>(x)) << 32) |
		   static_cast<std::uint32_t>(z);
}
}

Runoff Runoff::build(const std::vector<ProcessedElement> &elements, const ::XZBBox &world,
		double scale)
{
	auto result = std::make_shared<Impl>();
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (!tag_is(way.tags, "highway", "raceway") || way.nodes.size() < 2)
			continue;
		const auto *raceway = tag(way.tags, "raceway");
		const bool pit = is_pit_lane(way.tags);
		const auto *sport = tag(way.tags, "sport");
		if (!paved_at_grade(way) ||
				(raceway && (*raceway == "karting" || *raceway == "kart")) ||
				(sport && discipline(way.tags) != Discipline::Circuit))
			continue;
		const int half = highways::highway_block_range("raceway", way.tags, scale);
		const int radius =
				pit ? half + std::clamp(static_cast<int>(std::lround(2.0 * scale)), 1, 2)
					: half + std::min(half, 6);
		if (radius <= 0)
			continue;
		std::vector<std::pair<int, int>> line;
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const auto &a = way.nodes[i - 1];
			const auto &b = way.nodes[i];
			const auto segment = bresenham::bresenham_line(a.x, 0, a.z, b.x, 0, b.z);
			for (std::size_t k = i == 1 ? 0 : 1; k < segment.size(); ++k)
				line.emplace_back(std::get<0>(segment[k]), std::get<2>(segment[k]));
		}
		for (std::size_t begin = 0; begin < line.size(); begin += 128) {
			const auto end = std::min(line.size(), begin + 128);
			int x0 = line[begin].first, x1 = x0;
			int z0 = line[begin].second, z1 = z0;
			for (auto i = begin + 1; i < end; ++i) {
				x0 = std::min(x0, line[i].first);
				x1 = std::max(x1, line[i].first);
				z0 = std::min(z0, line[i].second);
				z1 = std::max(z1, line[i].second);
			}
			const int min_x = std::max(x0 - radius, world.min_x());
			const int min_z = std::max(z0 - radius, world.min_z());
			const int max_x = std::min(x1 + radius, world.max_x());
			const int max_z = std::min(z1 + radius, world.max_z());
			if (min_x > max_x || min_z > max_z)
				continue;
			CoordinateBitmap mask(XZBBox(min_x, min_z, max_x, max_z));
			for (auto i = begin; i < end; ++i) {
				const auto [x, z] = line[i];
				for (int dz = -radius; dz <= radius; ++dz)
					for (int dx = -radius; dx <= radius; ++dx)
						if (dx * dx + dz * dz <= radius * radius + radius &&
								world.contains(x + dx, z + dz))
							mask.set(x + dx, z + dz);
			}
			const auto run_index = result->runs.size();
			result->runs.push_back(std::move(mask));
			for (int cx = chunk32(std::max(x0 - radius, world.min_x()));
					cx <= chunk32(std::min(x1 + radius, world.max_x())); ++cx)
				for (int cz = chunk32(std::max(z0 - radius, world.min_z()));
						cz <= chunk32(std::min(z1 + radius, world.max_z())); ++cz)
					result->bins[chunk_key(cx, cz)].push_back(run_index);
		}
	}
	return result->runs.empty() ? Runoff{} : Runoff(std::move(result));
}

bool Runoff::contains(int x, int z) const
{
	if (!impl_)
		return false;
	const auto found = impl_->bins.find(chunk_key(chunk32(x), chunk32(z)));
	return found != impl_->bins.end() &&
		   std::any_of(found->second.begin(), found->second.end(),
				   [&](std::size_t i) { return impl_->runs[i].contains(x, z); });
}

bool Runoff::empty() const
{
	return !impl_ || impl_->runs.empty();
}

namespace
{
constexpr float CURVE_WINDOW_M = 16.0f;
constexpr float INNER_KERB_RADIUS_M = 90.0f;
constexpr float MIN_KERB_M = 6.0f;

const std::string *tag(const tags_t &tags, std::string_view key)
{
	const auto it = tags.find(std::string(key));
	return it == tags.end() ? nullptr : &it->second;
}

bool tag_is(const tags_t &tags, std::string_view key, std::string_view value)
{
	const auto *v = tag(tags, key);
	return v && *v == value;
}

bool at_surface(const ProcessedWay &way)
{
	const auto *level = tag(way.tags, "level");
	const auto parsed_level = level ? strict_parse::i32(*level) : std::optional<int>{};
	const auto *tunnel = tag(way.tags, "tunnel");
	return tag_is(way.tags, "highway", "raceway") && way.nodes.size() >= 2 &&
		   !tag_is(way.tags, "area", "yes") && !tag_is(way.tags, "indoor", "yes") &&
		   (!tunnel || *tunnel == "no") && (!parsed_level || *parsed_level >= 0);
}

bool paved_at_grade(const ProcessedWay &way)
{
	const auto *bridge = tag(way.tags, "bridge");
	const auto *layer = tag(way.tags, "layer");
	const auto *level = tag(way.tags, "level");
	return at_surface(way) && is_paved(way.tags) && !tag(way.tags, "service") &&
		   !tag_is(way.tags, "location", "indoor") && (!bridge || *bridge == "no") &&
		   (!layer || *layer == "0") && (!level || *level == "0");
}

std::optional<bool> car_sport(const tags_t &tags)
{
	const auto *raceway = tag(tags, "raceway");
	if (raceway &&
			(*raceway == "karting" || *raceway == "kart" || *raceway == "drag_strip"))
		return false;
	const auto *sport = tag(tags, "sport");
	if (!sport)
		return std::nullopt;
	bool found = false;
	std::size_t begin = 0;
	while (begin <= sport->size()) {
		const auto sep = sport->find(';', begin);
		const auto end = sep == std::string::npos ? sport->size() : sep;
		const auto [a, b] = unicode_text::trim_whitespace(
				std::string_view(sport->data() + begin, end - begin));
		const auto value = std::string_view(*sport).substr(begin + a, b - a);
		found = true;
		if (value != "motor" && value != "motorsport" && value != "motor_racing" &&
				value != "auto_racing")
			return false;
		if (sep == std::string::npos)
			break;
		begin = sep + 1;
	}
	return found;
}

struct GridTrack
{
	const ProcessedWay *way{};
	int half{};
};

struct GridCell
{
	int x{}, z{};
	float s{}, tx{1.0f}, tz{};
	int track{};
	std::int8_t kerb{};
};

struct GridChain
{
	std::vector<GridCell> cells;
	float length{};
	bool closed{};
};

struct GridLine
{
	std::vector<std::pair<float, float>> points;
	std::vector<float> cumulative{0.0f};
	bool closed{};
	float length() const { return cumulative.empty() ? 0.0f : cumulative.back(); }
	std::pair<float, float> at(float s) const
	{
		const float len = length();
		if (closed && len > 0.0f) {
			s = std::fmod(s, len);
			if (s < 0.0f)
				s += len;
		} else {
			s = std::clamp(s, 0.0f, len);
		}
		auto it = std::upper_bound(cumulative.begin(), cumulative.end(), s);
		std::size_t i =
				std::clamp<std::size_t>(it - cumulative.begin(), 1, points.size() - 1);
		const auto [ax, az] = points[i - 1];
		const auto [bx, bz] = points[i];
		const float span = cumulative[i] - cumulative[i - 1];
		const float f = span > 0.0f ? (s - cumulative[i - 1]) / span : 0.0f;
		return {ax + (bx - ax) * f, az + (bz - az) * f};
	}
};

float cross2(std::pair<float, float> a, std::pair<float, float> b)
{
	return a.first * b.second - a.second * b.first;
}

std::vector<std::vector<std::pair<std::size_t, bool>>> join_tracks(
		const std::vector<GridTrack> &tracks)
{
	std::unordered_map<std::uint64_t, std::vector<std::size_t>> ends;
	for (std::size_t i = 0; i < tracks.size(); ++i) {
		const auto &nodes = tracks[i].way->nodes;
		if (nodes.front().id != nodes.back().id) {
			ends[nodes.front().id].push_back(i);
			ends[nodes.back().id].push_back(i);
		}
	}
	std::vector<bool> visited(tracks.size());
	std::vector<std::vector<std::pair<std::size_t, bool>>> result;
	for (std::size_t i = 0; i < tracks.size(); ++i) {
		if (visited[i])
			continue;
		visited[i] = true;
		std::deque<std::pair<std::size_t, bool>> chain{{i, false}};
		const auto first = [&](std::size_t j) { return tracks[j].way->nodes.front().id; };
		const auto last = [&](std::size_t j) { return tracks[j].way->nodes.back().id; };
		const auto next = [&](std::uint64_t node) -> std::optional<std::size_t> {
			auto it = ends.find(node);
			if (it == ends.end() || it->second.size() != 2)
				return std::nullopt;
			for (auto j : it->second)
				if (!visited[j])
					return j;
			return std::nullopt;
		};
		if (first(i) != last(i)) {
			auto tail = last(i);
			while (const auto j = next(tail)) {
				visited[*j] = true;
				const bool reversed = last(*j) == tail;
				tail = reversed ? first(*j) : last(*j);
				chain.emplace_back(*j, reversed);
			}
			auto head = first(i);
			while (const auto j = next(head)) {
				visited[*j] = true;
				const bool reversed = first(*j) == head;
				head = reversed ? last(*j) : first(*j);
				chain.emplace_front(*j, reversed);
			}
		}
		result.emplace_back(chain.begin(), chain.end());
	}
	return result;
}

GridChain build_grid_chain(const std::vector<GridTrack> &tracks,
		const std::vector<std::pair<std::size_t, bool>> &run, float scale)
{
	std::vector<const ProcessedNode *> nodes;
	std::vector<std::size_t> owner;
	for (const auto &[index, reversed] : run) {
		const auto &way_nodes = tracks[index].way->nodes;
		if (reversed) {
			for (std::size_t k = way_nodes.size(); k-- > 0;) {
				if (!nodes.empty() && k == way_nodes.size() - 1)
					continue;
				nodes.push_back(&way_nodes[k]);
				owner.push_back(index);
			}
		} else {
			for (std::size_t k = 0; k < way_nodes.size(); ++k) {
				if (!nodes.empty() && k == 0)
					continue;
				nodes.push_back(&way_nodes[k]);
				owner.push_back(index);
			}
		}
	}
	GridLine line;
	line.closed = nodes.size() > 3 && nodes.front()->id == nodes.back()->id;
	for (const auto *node : nodes)
		line.points.emplace_back(
				static_cast<float>(node->x), static_cast<float>(node->z));
	for (std::size_t i = 1; i < line.points.size(); ++i) {
		const auto [ax, az] = line.points[i - 1];
		const auto [bx, bz] = line.points[i];
		line.cumulative.push_back(line.cumulative.back() + std::hypot(bx - ax, bz - az));
	}
	GridChain chain;
	chain.closed = line.closed;
	chain.length = line.length();
	for (std::size_t k = 0; k + 1 < nodes.size(); ++k) {
		const auto points = bresenham::bresenham_line(
				nodes[k]->x, 0, nodes[k]->z, nodes[k + 1]->x, 0, nodes[k + 1]->z);
		const float denominator =
				static_cast<float>(std::max<std::size_t>(points.size() - 1, 1));
		const float segment = line.cumulative[k + 1] - line.cumulative[k];
		for (std::size_t j = k > 0 ? 1 : 0; j < points.size(); ++j) {
			const auto &[x, y, z] = points[j];
			(void)y;
			chain.cells.push_back({x, z,
					line.cumulative[k] + segment * static_cast<float>(j) / denominator,
					1.0f, 0.0f, static_cast<int>(owner[k + 1]), 0});
		}
	}
	const float window = std::max(CURVE_WINDOW_M * scale, 4.0f);
	const float inner = 1.0f / (INNER_KERB_RADIUS_M * scale);
	std::vector<std::int8_t> side(chain.cells.size());
	for (std::size_t i = 0; i < chain.cells.size(); ++i) {
		auto &cell = chain.cells[i];
		const auto p = line.at(cell.s), ahead = line.at(cell.s + 2.0f),
				   behind = line.at(cell.s - 2.0f);
		float dx = ahead.first - behind.first, dz = ahead.second - behind.second;
		const float length = std::hypot(dx, dz);
		if (length > 1e-6f) {
			cell.tx = dx / length;
			cell.tz = dz / length;
		}
		if (!tracks[cell.track].way ||
				(!line.closed && (cell.s < window * 0.75f ||
										 line.length() - cell.s < window * 0.75f)))
			continue;
		const auto a = line.at(cell.s - window), b = line.at(cell.s + window);
		const std::pair<float, float> d1{p.first - a.first, p.second - a.second};
		const std::pair<float, float> d2{b.first - p.first, b.second - p.second};
		const float l1 = std::hypot(d1.first, d1.second),
					l2 = std::hypot(d2.first, d2.second);
		if (l1 < 1.0f || l2 < 1.0f)
			continue;
		const float turn =
				std::atan2(cross2(d1, d2), d1.first * d2.first + d1.second * d2.second);
		const float curvature = std::abs(turn) / ((l1 + l2) * 0.5f);
		if (curvature > inner) {
			side[i] = turn > 0.0f ? 1 : -1;
		}
	}
	const auto min_run = static_cast<std::size_t>(std::max(MIN_KERB_M * scale, 3.0f));
	const auto drop_short = [&](std::vector<std::int8_t> &flags) {
		std::size_t start = 0;
		if (line.closed) {
			auto zero = std::find(flags.begin(), flags.end(), 0);
			if (zero == flags.end())
				return;
			start = static_cast<std::size_t>(zero - flags.begin());
		}
		std::size_t k = 0;
		while (k < flags.size()) {
			const auto value = flags[(start + k) % flags.size()];
			std::size_t len = 1;
			while (k + len < flags.size() &&
					flags[(start + k + len) % flags.size()] == value)
				++len;
			if (value != 0 && len < min_run)
				for (std::size_t j = k; j < k + len; ++j)
					flags[(start + j) % flags.size()] = 0;
			k += len;
		}
	};
	drop_short(side);
	for (std::size_t i = 0; i < chain.cells.size(); ++i)
		chain.cells[i].kerb = side[i];
	return chain;
}

struct GridCandidate
{
	std::tuple<int, int, std::uint32_t> score{0, 0, 0};
	std::vector<GridSpot> spots;
};

} // namespace

std::vector<GridSpot> starting_grid(const std::vector<ProcessedElement> &elements,
		double scale, const ::XZBBox &world)
{
	std::vector<const ProcessedWay *> ways;
	std::vector<const ProcessedNode *> starts;
	for (const auto &element : elements) {
		if (element.is_way()) {
			const auto &way = element.as_way();
			if (tag_is(way.tags, "highway", "raceway") && way.nodes.size() >= 2)
				ways.push_back(&way);
		} else if (element.is_node()) {
			const auto &node = element.as_node();
			const auto *value = tag(node.tags, "raceway");
			if (value && (*value == "start-finish" || *value == "start_finish" ||
								 *value == "start" || *value == "finish" ||
								 *value == "startline" || *value == "start_line" ||
								 *value == "start/finish" || *value == "finish_line"))
				starts.push_back(&node);
		}
	}
	if (ways.empty())
		return {};
	std::sort(ways.begin(), ways.end(),
			[](const auto *a, const auto *b) { return a->id < b->id; });
	std::unordered_map<std::uint64_t, std::vector<std::size_t>> touching;
	for (std::size_t i = 0; i < ways.size(); ++i)
		for (const auto &node : ways[i]->nodes)
			touching[node.id].push_back(i);
	std::vector<bool> seen(ways.size());
	std::vector<GridSpot> result;
	const float size = static_cast<float>(std::clamp(scale, 0.4, 3.0));
	for (std::size_t seed = 0; seed < ways.size(); ++seed) {
		if (seen[seed])
			continue;
		std::vector<GridTrack> tracks, pits;
		bool has_pit = false;
		std::optional<bool> allows_cars;
		std::vector<std::size_t> todo{seed};
		while (!todo.empty()) {
			const auto i = todo.back();
			todo.pop_back();
			if (seen[i])
				continue;
			seen[i] = true;
			for (const auto &node : ways[i]->nodes) {
				if (const auto it = touching.find(node.id); it != touching.end()) {
					todo.insert(todo.end(), it->second.begin(), it->second.end());
					touching.erase(it);
				}
			}
			const bool pit = is_pit_lane(ways[i]->tags);
			has_pit |= pit;
			if (const auto sport = car_sport(ways[i]->tags)) {
				if (!*sport) {
					if (!allows_cars)
						allows_cars = false;
					continue;
				}
				allows_cars = true;
			}
			const auto *raceway = tag(ways[i]->tags, "raceway");
			const auto *access = tag(ways[i]->tags, "access");
			const auto *vehicle = tag(ways[i]->tags, "vehicle");
			const auto *motor_vehicle = tag(ways[i]->tags, "motor_vehicle");
			const auto *motorcar = tag(ways[i]->tags, "motorcar");
			const int half =
					highways::highway_block_range("raceway", ways[i]->tags, scale);
			const float minimum = 2.0f * size + (pit ? 1.0f : 1.5f);
			if (paved_at_grade(*ways[i]) && (!access || *access != "no") &&
					(!vehicle || *vehicle != "no") &&
					(!motor_vehicle || *motor_vehicle != "no") &&
					(!motorcar || *motorcar != "no") &&
					(!raceway || (*raceway != "karting" && *raceway != "kart" &&
										 *raceway != "drag_strip")) &&
					static_cast<float>(half) >= std::max(3.0f, minimum))
				(pit ? pits : tracks).push_back({ways[i], half});
		}
		if (allows_cars == false)
			continue;
		const auto &selected = has_pit ? pits : tracks;
		GridCandidate best;
		for (auto run : join_tracks(selected)) {
			std::vector<int> signs;
			for (const auto &[index, reversed] : run) {
				int sign =
						road_markings::oneway_sign("raceway", selected[index].way->tags);
				if (reversed)
					sign = -sign;
				if (sign)
					signs.push_back(sign);
			}
			const int sign = signs.empty() ? 1 : signs.front();
			if (std::any_of(
						signs.begin(), signs.end(), [sign](int s) { return s != sign; }))
				continue;
			if (sign < 0) {
				std::reverse(run.begin(), run.end());
				for (auto &[index, reversed] : run) {
					(void)index;
					reversed = !reversed;
				}
			}
			auto chain = build_grid_chain(selected, run, static_cast<float>(scale));
			auto &cells = chain.cells;
			if (chain.closed) {
				if (!cells.empty())
					cells.pop_back();
				const auto corner = std::find_if(cells.begin(), cells.end(),
						[](const auto &c) { return c.kerb != 0; });
				if (corner != cells.end()) {
					std::rotate(cells.begin(), corner, cells.end());
					const float origin = cells.front().s;
					for (auto &cell : cells)
						if (cell.s < origin)
							cell.s += chain.length;
				}
			}
			const auto clear = [&](const GridCell &c) {
				const int r = selected[c.track].half / 2 +
							  static_cast<int>(std::ceil(3.0f * size)) + 1;
				for (const int dx : {-r, r})
					for (const int dz : {-r, r})
						if (!world.contains(c.x + dx, c.z + dz))
							return false;
				return c.kerb == 0;
			};
			std::size_t at = 0;
			while (at < cells.size()) {
				const auto first = at++;
				if (!clear(cells[first]))
					continue;
				while (at < cells.size() && clear(cells[at]) &&
						cells[first].tx * cells[at].tx + cells[first].tz * cells[at].tz >
								0.98f)
					++at;
				const float length = cells[at - 1].s - cells[first].s;
				const bool pit = is_pit_lane(selected[cells[first].track].way->tags);
				const float spacing = std::max(pit ? 9.0f * size : 6.0f * size, 4.0f);
				const float margin = std::ceil(3.0f * size) + 1.0f;
				if (length < 2.0f * spacing + margin)
					continue;
				std::optional<std::tuple<int, int, std::uint32_t>> mark_score;
				float start = 0.0f;
				if (!pit) {
					for (std::size_t k = first; k < at; ++k)
						for (const auto *node : starts) {
							const int dx = cells[k].x - node->x,
									  dz = cells[k].z - node->z;
							if (std::max(std::abs(dx), std::abs(dz)) >
									selected[cells[k].track].half + 2)
								continue;
							const bool finish =
									tag_is(node->tags, "raceway", "finish") ||
									tag_is(node->tags, "raceway", "finish_line");
							const auto score =
									std::tuple{finish ? 1 : 2, -(dx * dx + dz * dz),
											static_cast<std::uint32_t>(length)};
							if (!mark_score || score > *mark_score) {
								mark_score = score;
								start = cells[k].s;
							}
						}
				}
				const auto unmarked =
						std::tuple{0, 0, static_cast<std::uint32_t>(length)};
				auto score = unmarked;
				std::size_t count = 0;
				if (mark_score) {
					score = *mark_score;
					count = 6;
				} else if (pit) {
					count = std::min<std::size_t>(
							static_cast<std::size_t>(length / spacing) - 1, 6);
					start = cells[first].s +
							(length + static_cast<float>(count + 1) * spacing) * 0.5f;
				} else if (length >= 20.0f * spacing) {
					start = cells[first].s + length * 0.55f;
					count = 4;
				} else {
					continue;
				}
				if (score <= best.score)
					continue;
				std::vector<GridSpot> spots;
				for (std::size_t slot = 0; slot < count; ++slot) {
					const float s = start - spacing * static_cast<float>(slot + 1);
					if (s < cells[first].s + margin)
						break;
					auto it = std::lower_bound(cells.begin() + first, cells.begin() + at,
							s, [](const auto &c, float value) { return c.s < value; });
					if (it == cells.begin() + at)
						continue;
					if (it != cells.begin() + first && s - (it - 1)->s < it->s - s)
						--it;
					const auto &cell = *it;
					const float side = pit || slot % 2 == 0 ? 1.0f : -1.0f;
					const float offset = side * selected[cell.track].half * 0.5f;
					spots.push_back({selected[cell.track].way->id,
							cell.x - static_cast<int>(std::lround(cell.tz * offset)),
							cell.z + static_cast<int>(std::lround(cell.tx * offset)),
							std::atan2(-static_cast<double>(cell.tx),
									static_cast<double>(cell.tz)) *
									180.0 / std::numbers::pi,
							slot});
				}
				if (spots.size() >= 2) {
					best.score = score;
					best.spots = std::move(spots);
				}
				if (has_pit) {
					result.insert(result.end(), best.spots.begin(), best.spots.end());
					best = GridCandidate{};
				}
			}
		}
		result.insert(result.end(), best.spots.begin(), best.spots.end());
	}
	return result;
}
} // namespace arnis::raceways
