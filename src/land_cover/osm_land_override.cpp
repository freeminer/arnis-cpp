#include "osm_land_override.h"

#include "../../arnis_adapter.h"
#include "../bresenham.h"
#include "../clipping.h"
#include "../element_processing/bridges.h"
#include "../element_processing/way_segments.h"
#include "../element_processing/waterways.h"
#include "../element_processing/swimming_pools.h"
#include "../overture.h"
#include "../strict_parse.h"
#include "../unicode_text.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iostream>
#include <iterator>
#include <limits>
#include <numbers>
#include <string_view>
#include <tuple>
#include <unordered_map>

namespace arnis::highways
{
int highway_block_range(const std::string &highway_type,
		const std::unordered_map<std::string, std::string> &tags, double scale);
bool area_under_ground(const tags_t &tags);
}

namespace arnis::land_cover
{
namespace
{
bool bit(const std::vector<std::uint64_t> &mask, std::size_t index)
{
	return (mask[index >> 6] >> (index & 63)) & 1U;
}

void set_bit(std::vector<std::uint64_t> &mask, std::size_t index)
{
	mask[index >> 6] |= std::uint64_t{1} << (index & 63);
}

int band_cells(double cells_per_meter)
{
	if (!std::isfinite(cells_per_meter) || cells_per_meter <= 0.0)
		return 1;
	return std::clamp(static_cast<int>(std::lround(15.0 * cells_per_meter)), 1, 64);
}

bool enabled_tag(const tags_t &tags, const char *key)
{
	const auto it = tags.find(key);
	return it != tags.end() && it->second != "no" && it->second != "0" &&
		   it->second != "false";
}

bool is_water_area_way(const tags_t &tags)
{
	const auto natural = tags.get("natural"), landuse = tags.get("landuse"),
			   waterway = tags.get("waterway");
	return natural == "water" || landuse == "reservoir" || waterway == "dock" ||
		   waterway == "riverbank" || enabled_tag(tags, "water");
}

bool is_water_area_relation(const tags_t &tags)
{
	const auto natural = tags.get("natural"), landuse = tags.get("landuse"),
			   waterway = tags.get("waterway");
	return natural == "water" || natural == "bay" || landuse == "reservoir" ||
		   waterway == "dock" || waterway == "riverbank" || enabled_tag(tags, "water");
}

bool is_extra_water_area(const tags_t &tags)
{
	return tags.get("leisure") == "marina" || tags.get("amenity") == "fountain" ||
		   tags.get("natural") == "bay" || tags.get("landuse") == "basin";
}

bool building(const tags_t &tags);
bool is_unmapped_land_area(const tags_t &tags);

bool is_dock(const tags_t &tags)
{
	return tags.get("waterway") == "dock" && !tags.contains("natural");
}

bool is_fountain(const tags_t &tags)
{
	return tags.get("amenity") == "fountain";
}

bool is_deck(const tags_t &tags)
{
	const auto surface = tags.get("surface");
	if (surface == "wood" || surface == "metal" || surface == "metal_grid")
		return true;
	const auto layer = tags.get("layer");
	const auto parsed = strict_parse::f64(layer);
	return parsed && std::isfinite(*parsed) && *parsed > 0.0;
}

bool is_highway_area(const tags_t &tags)
{
	const auto highway = tags.get("highway");
	return tags.contains("highway") && highway != "construction" &&
		   highway != "proposed" &&
		   (tags.get("area") == "yes" || tags.get("type") == "multipolygon");
}

bool is_deck_structure(const tags_t &tags);

bool is_paved_square(const tags_t &tags)
{
	const auto highway = tags.get("highway");
	const bool square =
			tags.get("place") == "square" ||
			((highway == "pedestrian" || highway == "footway") && is_highway_area(tags));
	const auto landuse = tags.get("landuse");
	const bool green = tags.contains("leisure") || tags.contains("natural") ||
					   landuse == "grass" || landuse == "meadow" ||
					   landuse == "village_green" || landuse == "recreation_ground" ||
					   landuse == "forest";
	const auto surface = tags.get("surface");
	const bool unpaved = surface == "unpaved" || surface == "gravel" ||
						 surface == "fine_gravel" || surface == "compacted" ||
						 surface == "pebblestone" || surface == "dirt" ||
						 surface == "earth" || surface == "ground" || surface == "soil" ||
						 surface == "mud" || surface == "sand" || surface == "grass" ||
						 surface == "woodchips";
	return square && !green && is_unmapped_land_area(tags) && !is_deck(tags) && !unpaved;
}

bool is_bridge_area(const tags_t &tags)
{
	const auto bridge = tags.get("bridge");
	return tags.get("man_made") == "bridge" ||
		   (tags.contains("bridge") && bridge != "no" &&
				   (tags.get("area") == "yes" || tags.get("type") == "multipolygon" ||
						   tags.contains("area:highway")));
}

bool covers_square(const tags_t &tags)
{
	const auto natural = tags.get("natural");
	return is_fountain(tags) || is_bridge_area(tags) || natural == "bay" ||
		   natural == "beach" || natural == "sand" || tags.get("landuse") == "basin" ||
		   (is_deck_structure(tags) && tags.get("area") != "no");
}

bool is_water_point(const tags_t &tags)
{
	return tags.get("amenity") == "fountain" || tags.get("natural") == "water";
}

bool is_dry_pitch(const tags_t &tags)
{
	const auto leisure = tags.get("leisure");
	if (leisure != "pitch" && !(leisure == "track" && tags.get("area") == "yes"))
		return false;
	if (tags.get("surface") == "water")
		return false;
	const auto sport = tags.get("sport");
	const std::string_view sport_view(sport);
	for (const auto *wet : {"swimming", "water_polo", "diving", "canoe", "rowing",
				 "surfing", "water_ski", "scuba_diving"}) {
		for (std::size_t start = 0; start <= sport_view.size();) {
			const auto end = sport_view.find(';', start);
			auto token = sport_view.substr(start,
					end == std::string_view::npos ? std::string_view::npos : end - start);
			const auto [first, last] = unicode_text::trim_whitespace(token);
			token = token.substr(first, last - first);
			if (token == wet)
				return false;
			if (end == std::string_view::npos)
				break;
			start = end + 1;
		}
	}
	return true;
}

bool is_unmapped_land_area(const tags_t &tags)
{
	if (tags.contains("bridge") || tags.contains("man_made") ||
			highways::area_under_ground(tags))
		return false;
	const auto kind = tags.get("building");
	if (!kind.empty() && building(tags)) {
		const auto above_ground = [&](const char *key) {
			const auto it = tags.find(key);
			if (it == tags.end())
				return false;
			std::string_view value(it->second);
			const auto [trim_begin, trim_end] = unicode_text::trim_whitespace(value);
			value = value.substr(trim_begin, trim_end - trim_begin);
			while (!value.empty() && value.back() == 'm')
				value.remove_suffix(1);
			const auto [number_begin, number_end] = unicode_text::trim_whitespace(value);
			value = value.substr(number_begin, number_end - number_begin);
			const auto parsed = strict_parse::f64(value);
			return parsed && std::isfinite(*parsed) && *parsed > 0.0;
		};
		if (above_ground("min_level") || above_ground("building:min_level") ||
				above_ground("min_height"))
			return false;
		return kind != "roof" && kind != "canopy" && kind != "carport" &&
			   kind != "houseboat" && kind != "boathouse" && kind != "bridge";
	}
	if (tags.contains("building:part"))
		return false;
	const auto highway = tags.get("highway");
	const bool highway_area =
			tags.contains("highway") && highway != "construction" &&
			highway != "proposed" &&
			(tags.get("area") == "yes" || tags.get("type") == "multipolygon");
	const bool road = tags.contains("area:highway") || highway_area;
	const bool parking =
			tags.get("amenity") == "parking" && tags.get("parking") != "underground";
	return road || parking || tags.get("place") == "square" || is_dry_pitch(tags);
}

bool is_deck_structure(const tags_t &tags)
{
	// Quays are solid land in the Rust mapped-land pass; other over-water
	// structures (including floating features) must not prove that water is land.
	return is_over_water_structure(tags) && tags.get("man_made") != "quay";
}

bool building(const tags_t &tags)
{
	return tags.get("source") != "garden_detail" &&
		   (enabled_tag(tags, "building") || tags.contains("building:part"));
}

std::optional<int> over_water_half_width_impl(const ProcessedWay &way, double scale)
{
	const auto man_made = way.tags.get("man_made");
	const bool structure = man_made == "pier" || man_made == "breakwater" ||
						   man_made == "groyne" || man_made == "dolphin" ||
						   man_made == "quay" || bridges::is_bridge_way(way) ||
						   way.tags.get("floating") == "yes";
	if (!structure)
		return std::nullopt;
	const auto highway = way.tags.get("highway");
	if (!way.tags.contains("highway"))
		return 2;
	return std::max(2, arnis::highways::highway_block_range(highway, way.tags, scale));
}

std::optional<int> land_line_half_width(const ProcessedWay &way, double scale)
{
	if (enabled_tag(way.tags, "tunnel") || way.tags.get("area") == "yes" ||
			way.tags.contains("man_made"))
		return std::nullopt;
	const auto highway = way.tags.get("highway");
	if (way.tags.contains("highway")) {
		if (highway == "proposed" || highway == "construction" || highway == "raceway")
			return std::nullopt;
		return std::max(
				0, arnis::highways::highway_block_range(highway, way.tags, scale));
	}
	const auto railway = way.tags.get("railway");
	if ((railway == "rail" || railway == "light_rail" || railway == "tram" ||
				railway == "subway" || railway == "narrow_gauge" ||
				railway == "monorail") &&
			way.tags.get("location") != "underground")
		return 1;
	return std::nullopt;
}

bool closed(const std::vector<ProcessedNode> &nodes)
{
	if (nodes.size() < 3)
		return false;
	const auto &a = nodes.front(), &b = nodes.back();
	return a.id == b.id || (std::abs(static_cast<std::int64_t>(a.x) - b.x) <= 1 &&
								   std::abs(static_cast<std::int64_t>(a.z) - b.z) <= 1);
}

struct GridMap
{
	int min_x, min_z;
	double sx, sz;
	std::size_t width, height;
	double ox = 0.0, oz = 0.0;
	double gx(int value) const { return (value - min_x) * sx - ox; }
	double gz(int value) const { return (value - min_z) * sz - oz; }
	int x(int value) const { return int(std::lround(gx(value))); }
	int z(int value) const { return int(std::lround(gz(value))); }
};

std::vector<std::vector<ProcessedNode>> relation_rings(
		const ProcessedRelation &relation, const XZBBox &bbox)
{
	std::vector<std::vector<ProcessedNode>> outer, inner;
	for (const auto &member : relation.members) {
		if (!member.way || member.way->nodes.size() < 2)
			continue;
		if (member.role == ProcessedMemberRole::Outer)
			outer.push_back(member.way->nodes);
		else if (member.role == ProcessedMemberRole::Inner)
			inner.push_back(member.way->nodes);
	}
	merge_way_segments(outer);
	merge_way_segments(inner);
	std::vector<std::vector<ProcessedNode>> result;
	const auto append_closed_clipped = [&](const auto &rings) {
		for (const auto &ring : rings) {
			if (!closed(ring))
				continue;
			if (auto clipped = clipping::clip_water_ring_to_bbox(ring, bbox))
				result.push_back(std::move(*clipped));
		}
	};
	append_closed_clipped(outer);
	append_closed_clipped(inner);
	return result;
}

void stamp_line(std::vector<std::uint64_t> &mask, const std::vector<ProcessedNode> &nodes,
		int half_width, const GridMap &map, const XZBBox &bbox)
{
	half_width = std::clamp(half_width, 0, waterways::MAX_WATERWAY_WIDTH);
	for (std::size_t i = 1; i < nodes.size(); ++i) {
		const auto &a = nodes[i - 1];
		const auto &b = nodes[i];
		if (std::int64_t(std::max(a.x, b.x)) + half_width < bbox.min_x() ||
				std::int64_t(std::min(a.x, b.x)) - half_width > bbox.max_x() ||
				std::int64_t(std::max(a.z, b.z)) + half_width < bbox.min_z() ||
				std::int64_t(std::min(a.z, b.z)) - half_width > bbox.max_z())
			continue;
		for (const auto &[x, y, z] :
				bresenham::bresenham_line(a.x, 0, a.z, b.x, 0, b.z)) {
			(void)y;
			for (int dz = -half_width; dz <= half_width; ++dz)
				for (int dx = -half_width; dx <= half_width; ++dx) {
					const auto wx = std::int64_t(x) + dx;
					const auto wz = std::int64_t(z) + dz;
					if (wx < std::numeric_limits<int>::min() ||
							wx > std::numeric_limits<int>::max() ||
							wz < std::numeric_limits<int>::min() ||
							wz > std::numeric_limits<int>::max())
						continue;
					const int gx = map.x(static_cast<int>(wx));
					const int gz = map.z(static_cast<int>(wz));
					if (gx >= 0 && gz >= 0 && gx < int(map.width) && gz < int(map.height))
						set_bit(mask, std::size_t(gz) * map.width + gx);
				}
		}
	}
}

void fill_rings(std::vector<std::uint64_t> &mask,
		const std::vector<std::vector<ProcessedNode>> &rings, const GridMap &map)
{
	// Match Rust's half-open scanline fill exactly. Sampling crossings at integer
	// rows with an `az > z` predicate shifts edges that land on grid rows and can
	// change which land-cover cells are considered inside an OSM water/building
	// ring. Collect only rows touched by each non-horizontal edge, then fill the
	// inclusive horizontal span for each paired crossing.
	std::vector<std::vector<double>> rows(map.height);
	for (const auto &nodes : rings) {
		if (!closed(nodes))
			continue;
		for (std::size_t i = 0; i < nodes.size(); ++i) {
			const auto &a = nodes[i];
			const auto &b = nodes[(i + 1) % nodes.size()];
			const double ay = map.gz(a.z);
			const double by = map.gz(b.z);
			if (ay == by)
				continue;
			const double ax = map.gx(a.x);
			const double bx = map.gx(b.x);
			const double y_lo = std::min(ay, by);
			const double y_hi = std::max(ay, by);
			const auto z_start = static_cast<std::int64_t>(std::ceil(y_lo));
			const auto z_end =
					std::min<std::int64_t>(static_cast<std::int64_t>(std::ceil(y_hi)),
							static_cast<std::int64_t>(map.height));
			for (auto z = std::max<std::int64_t>(0, z_start); z < z_end; ++z) {
				const double t = (static_cast<double>(z) - ay) / (by - ay);
				rows[static_cast<std::size_t>(z)].push_back(ax + t * (bx - ax));
			}
		}
	}
	for (std::size_t z = 0; z < rows.size(); ++z) {
		auto &crossings = rows[z];
		std::sort(crossings.begin(), crossings.end());
		for (std::size_t i = 0; i + 1 < crossings.size(); i += 2) {
			const auto begin = std::max<std::int64_t>(
					0, static_cast<std::int64_t>(std::ceil(crossings[i])));
			const auto end =
					std::min<std::int64_t>(static_cast<std::int64_t>(map.width) - 1,
							static_cast<std::int64_t>(std::floor(crossings[i + 1])));
			for (auto x = begin; x <= end; ++x)
				set_bit(mask, z * map.width + static_cast<std::size_t>(x));
		}
	}
}

void fill_ring(std::vector<std::uint64_t> &mask, const std::vector<ProcessedNode> &ring,
		const GridMap &map)
{
	fill_rings(mask, std::vector<std::vector<ProcessedNode>>{ring}, map);
}

std::vector<std::uint64_t> water_bits(const LandCoverData &data)
{
	const auto count = data.width * data.height;
	std::vector<std::uint64_t> bits((count + 63) / 64);
	for (std::size_t z = 0; z < data.height; ++z)
		for (std::size_t x = 0; x < data.width; ++x)
			if (data.grid[z][x] == LC_WATER)
				set_bit(bits, z * data.width + x);
	return bits;
}

template <typename F>
void for_neighbours(std::size_t index, std::size_t width, std::size_t height, F &&fn)
{
	const auto x = index % width, z = index / width;
	if (x > 0)
		fn(index - 1);
	if (x + 1 < width)
		fn(index + 1);
	if (z > 0)
		fn(index - width);
	if (z + 1 < height)
		fn(index + width);
}

void assign_nearest_land(LandCoverData &data, const std::vector<std::size_t> &cells,
		const std::vector<std::uint64_t> &dropped)
{
	const auto width = data.width, height = data.height;
	std::vector<std::size_t> queue;
	queue.reserve(cells.size());
	std::vector<std::uint64_t> pending = dropped;
	for (const auto i : cells) {
		std::optional<std::size_t> source;
		for_neighbours(i, width, height, [&](std::size_t j) {
			if (source || bit(dropped, j))
				return;
			const auto cls = data.grid[j / width][j % width];
			if (cls != 0 && cls != LC_WATER)
				source = j;
		});
		if (source) {
			data.grid[i / width][i % width] = data.grid[*source / width][*source % width];
			pending[i >> 6] &= ~(std::uint64_t{1} << (i & 63));
			queue.push_back(i);
		}
	}
	for (std::size_t head = 0; head < queue.size(); ++head) {
		const auto i = queue[head];
		const auto cls = data.grid[i / width][i % width];
		for_neighbours(i, width, height, [&](std::size_t j) {
			if (!bit(pending, j))
				return;
			data.grid[j / width][j % width] = cls;
			pending[j >> 6] &= ~(std::uint64_t{1} << (j & 63));
			queue.push_back(j);
		});
	}
	for (const auto i : cells)
		if (bit(pending, i))
			data.grid[i / width][i % width] = LC_BUILT_UP;
	for (const auto i : cells) {
		const std::size_t word = i >> 6;
		const std::uint64_t mask = std::uint64_t{1} << (i & 63);
		if (word < data.inland_water_bits.size())
			data.inland_water_bits[word] &= ~mask;
	}
}

struct BasinBounds
{
	std::size_t x0, z0, x1, z1;
};

class PatchTiles
{
public:
	explicit PatchTiles(const std::vector<BasinBounds> &patches, std::size_t width,
			std::size_t height) :
			cols_((width + TILE - 1) / TILE), rows_((height + TILE - 1) / TILE),
			sums_((cols_ + 1) * (rows_ + 1))
	{
		for (const auto &patch : patches)
			for (auto tz = patch.z0 / TILE; tz <= patch.z1 / TILE; ++tz)
				for (auto tx = patch.x0 / TILE; tx <= patch.x1 / TILE; ++tx)
					sums_[(tz + 1) * (cols_ + 1) + tx + 1] = 1;
		for (std::size_t tz = 1; tz <= rows_; ++tz)
			for (std::size_t tx = 1; tx <= cols_; ++tx) {
				const auto i = tz * (cols_ + 1) + tx;
				sums_[i] += sums_[i - 1] + sums_[i - cols_ - 1] - sums_[i - cols_ - 2];
			}
	}

	bool near(const GridMap &map, const std::vector<ProcessedNode> &nodes, int half) const
	{
		if (nodes.empty() || cols_ == 0 || rows_ == 0)
			return false;
		int min_x = nodes.front().x, max_x = min_x;
		int min_z = nodes.front().z, max_z = min_z;
		for (const auto &node : nodes) {
			min_x = std::min(min_x, node.x);
			max_x = std::max(max_x, node.x);
			min_z = std::min(min_z, node.z);
			max_z = std::max(max_z, node.z);
		}
		return near_bounds(map, min_x, min_z, max_x, max_z, half);
	}

	bool near_bounds(const GridMap &map, int min_x, int min_z, int max_x, int max_z,
			int half) const
	{
		if (cols_ == 0 || rows_ == 0)
			return false;
		half = std::max(0, half);
		const auto saturating = [half](int value, bool subtract) {
			const auto v = static_cast<std::int64_t>(value) +
						   (subtract ? -static_cast<std::int64_t>(half)
									 : static_cast<std::int64_t>(half));
			return static_cast<int>(std::clamp<std::int64_t>(
					v, std::numeric_limits<int>::min(), std::numeric_limits<int>::max()));
		};
		const double lo_x = std::floor(map.gx(saturating(min_x, true))) - 1.0;
		const double lo_z = std::floor(map.gz(saturating(min_z, true))) - 1.0;
		const double hi_x = std::ceil(map.gx(saturating(max_x, false))) + 1.0;
		const double hi_z = std::ceil(map.gz(saturating(max_z, false))) + 1.0;
		const double tx0_raw = std::floor(lo_x / static_cast<double>(TILE));
		const double tz0_raw = std::floor(lo_z / static_cast<double>(TILE));
		const double tx1_raw = std::floor(hi_x / static_cast<double>(TILE));
		const double tz1_raw = std::floor(hi_z / static_cast<double>(TILE));
		if (tx0_raw > static_cast<double>(cols_ - 1) ||
				tz0_raw > static_cast<double>(rows_ - 1) || tx1_raw < 0.0 ||
				tz1_raw < 0.0)
			return false;
		const auto tx0 = static_cast<std::size_t>(std::max(0.0, tx0_raw));
		const auto tz0 = static_cast<std::size_t>(std::max(0.0, tz0_raw));
		const auto tx1 = static_cast<std::size_t>(
				std::min(static_cast<double>(cols_ - 1), tx1_raw));
		const auto tz1 = static_cast<std::size_t>(
				std::min(static_cast<double>(rows_ - 1), tz1_raw));
		if (tx0 > tx1 || tz0 > tz1)
			return false;
		const auto at = [&](std::size_t x, std::size_t z) {
			return sums_[z * (cols_ + 1) + x];
		};
		return at(tx1 + 1, tz1 + 1) + at(tx0, tz0) > at(tx0, tz1 + 1) + at(tx1 + 1, tz0);
	}

	bool near(const GridMap &map,
			const std::vector<std::vector<ProcessedNode>> &rings) const
	{
		int min_x = std::numeric_limits<int>::max();
		int min_z = min_x;
		int max_x = std::numeric_limits<int>::min();
		int max_z = max_x;
		for (const auto &ring : rings)
			for (const auto &node : ring) {
				min_x = std::min(min_x, node.x);
				min_z = std::min(min_z, node.z);
				max_x = std::max(max_x, node.x);
				max_z = std::max(max_z, node.z);
			}
		if (min_x > max_x)
			return false;
		return near_bounds(map, min_x, min_z, max_x, max_z, 0);
	}

private:
	static constexpr std::size_t TILE = 64;
	std::size_t cols_;
	std::size_t rows_;
	std::vector<std::uint32_t> sums_;
};

void refill_basin_heights(std::vector<std::vector<float>> &heights,
		const std::vector<std::vector<std::uint8_t>> &grid,
		const std::vector<std::uint8_t> &unknown, std::size_t width, std::size_t height,
		std::size_t taper_cells)
{
	constexpr int MAX_RELAX_ROUNDS = 2000;
	constexpr float RELAX_TOLERANCE = 0.01f;
	if (width == 0 || height == 0)
		return;
	const auto count = width * height;
	if (unknown.size() < count || grid.size() < height || heights.size() < height ||
			std::any_of(grid.begin(), grid.begin() + height,
					[&](const auto &row) { return row.size() < width; }) ||
			std::any_of(heights.begin(), heights.begin() + height,
					[&](const auto &row) { return row.size() < width; }))
		return;
	const auto visit_neighbours = [=](std::size_t i, const auto &visit) {
		const auto x = i % width, z = i / width;
		// Keep the same deterministic east, west, south, north order as Rust.
		if (x + 1 < width)
			visit(i + 1);
		if (x > 0)
			visit(i - 1);
		if (z + 1 < height)
			visit(i + width);
		if (z > 0)
			visit(i - width);
	};
	const auto known = [&](std::size_t i) {
		return !unknown[i] && grid[i / width][i % width] != LC_WATER &&
			   std::isfinite(heights[i / width][i % width]);
	};
	std::vector<std::uint8_t> seen(count, 0), filled(count, 0);
	std::vector<std::size_t> patch, order;
	std::deque<std::pair<std::size_t, std::size_t>> queue;
	std::vector<float> before;
	patch.reserve(width * height / 16);
	order.reserve(width * height / 16);
	before.reserve(width * height / 16);
	for (std::size_t start = 0; start < count; ++start) {
		if (!unknown[start] || seen[start])
			continue;
		patch.clear();
		seen[start] = 1;
		patch.push_back(start);
		for (std::size_t head = 0; head < patch.size(); ++head)
			visit_neighbours(patch[head], [&](std::size_t j) {
				if (unknown[j] && !seen[j]) {
					seen[j] = 1;
					patch.push_back(j);
				}
			});

		order.clear();
		before.clear();
		queue.clear();
		for (const auto i : patch) {
			float sum = 0.0f, neighbours = 0.0f;
			visit_neighbours(i, [&](std::size_t j) {
				if (known(j)) {
					sum += heights[j / width][j % width];
					neighbours += 1.0f;
				}
			});
			if (neighbours == 0.0f)
				continue;
			before.push_back(heights[i / width][i % width]);
			heights[i / width][i % width] = sum / neighbours;
			filled[i] = 1;
			order.push_back(i);
			queue.emplace_back(i, 1);
		}
		std::size_t depth = 1;
		while (!queue.empty()) {
			const auto [i, d] = queue.front();
			queue.pop_front();
			depth = std::max(depth, d);
			visit_neighbours(i, [&](std::size_t j) {
				if (unknown[j] && !filled[j]) {
					filled[j] = 1;
					order.push_back(j);
					before.push_back(heights[j / width][j % width]);
					heights[j / width][j % width] = heights[i / width][i % width];
					queue.emplace_back(j, d + 1);
				}
			});
		}
		if (order.empty())
			continue;

		struct Side
		{
			bool refilled;
			std::uint32_t slot;
			float fixed;
		};
		std::unordered_map<std::size_t, std::uint32_t> slot;
		slot.reserve(order.size());
		for (std::size_t k = 0; k < order.size(); ++k)
			slot.emplace(order[k], static_cast<std::uint32_t>(k));
		std::vector<std::size_t> starts;
		std::vector<Side> sides;
		starts.reserve(order.size() + 1);
		for (const auto i : order) {
			starts.push_back(sides.size());
			visit_neighbours(i, [&](std::size_t j) {
				if (filled[j])
					sides.push_back({true, slot.at(j), 0.0f});
				else if (known(j))
					sides.push_back({false, 0, heights[j / width][j % width]});
			});
		}
		starts.push_back(sides.size());
		std::vector<float> surface;
		surface.reserve(order.size());
		for (const auto i : order)
			surface.push_back(heights[i / width][i % width]);
		const float omega = std::clamp(
				2.0f / (1.0f + std::sin(static_cast<float>(std::numbers::pi) /
										(2.0f * static_cast<float>(depth) + 2.0f))),
				1.0f, 1.95f);
		for (int pass = 0; pass < MAX_RELAX_ROUNDS; ++pass) {
			float largest = 0.0f;
			for (std::size_t k = 0; k < surface.size(); ++k) {
				float sum = 0.0f, neighbours = 0.0f;
				for (std::size_t j = starts[k]; j < starts[k + 1]; ++j) {
					const auto &side = sides[j];
					sum += side.refilled ? surface[side.slot] : side.fixed;
					neighbours += 1.0f;
				}
				if (neighbours == 0.0f)
					continue;
				const float step = omega * (sum / neighbours - surface[k]);
				surface[k] += step;
				largest = std::max(largest, std::abs(step));
			}
			if (largest < RELAX_TOLERANCE)
				break;
		}
		for (std::size_t k = 0; k < order.size(); ++k)
			heights[order[k] / width][order[k] % width] = surface[k];
		const float taper = static_cast<float>(std::max<std::size_t>(1, taper_cells));
		for (std::size_t k = 0; k < order.size(); ++k) {
			const auto i = order[k], x = i % width, z = i / width;
			const auto edge = std::min({x, z, width - 1 - x, height - 1 - z});
			const float weight = std::min(1.0f, static_cast<float>(edge) / taper);
			auto &value = heights[z][x];
			value = before[k] + weight * (value - before[k]);
		}
	}
}

void refill_dropped_heights(std::vector<std::vector<float>> &heights,
		const std::vector<std::vector<std::uint8_t>> &grid,
		const std::vector<std::uint64_t> &was_water,
		const std::vector<std::uint64_t> &dropped,
		const std::vector<BasinBounds> &regions, std::size_t width, std::size_t height,
		double cells_per_meter, double blocks_per_meter)
{
	if (heights.size() < height || grid.size() < height ||
			std::any_of(heights.begin(), heights.begin() + height,
					[&](const auto &row) { return row.size() < width; }) ||
			std::any_of(grid.begin(), grid.begin() + height,
					[&](const auto &row) { return row.size() < width; }))
		return;
	const auto count = width * height;
	const auto reach =
			static_cast<std::size_t>(std::clamp(std::lround(25.0 * cells_per_meter), 0L,
					static_cast<long>(std::numeric_limits<std::uint16_t>::max() - 1)));
	const float cliff = static_cast<float>(15.0 * blocks_per_meter);
	std::vector<std::uint8_t> unknown(count, 0);
	for (std::size_t i = 0; i < count; ++i)
		unknown[i] = bit(dropped, i);
	for (const auto &region : regions) {
		const auto pad = 2 * reach + 2;
		const auto x0 = region.x0 > pad ? region.x0 - pad : 0;
		const auto z0 = region.z0 > pad ? region.z0 - pad : 0;
		const auto x1 = std::min(width - 1, region.x1 + pad);
		const auto z1 = std::min(height - 1, region.z1 + pad);
		const auto ww = x1 - x0 + 1, wh = z1 - z0 + 1;
		const auto local = [=](std::size_t x, std::size_t z) {
			return (z - z0) * ww + x - x0;
		};
		std::vector<std::uint16_t> distance(
				ww * wh, std::numeric_limits<std::uint16_t>::max());
		std::vector<float> level(ww * wh, 0.0f);
		std::vector<std::uint8_t> by_dropped(ww * wh, 0);
		std::deque<std::size_t> queue;
		for (std::size_t z = z0; z <= z1; ++z)
			for (std::size_t x = x0; x <= x1; ++x) {
				const auto i = z * width + x;
				if (!bit(was_water, i))
					continue;
				const auto k = local(x, z);
				distance[k] = 0;
				level[k] = heights[z][x];
				by_dropped[k] = bit(dropped, i);
				queue.push_back(k);
			}
		while (!queue.empty()) {
			const auto k = queue.front();
			queue.pop_front();
			if (distance[k] >= reach)
				continue;
			for_neighbours(k, ww, wh, [&](std::size_t j) {
				if (distance[j] != std::numeric_limits<std::uint16_t>::max())
					return;
				distance[j] = distance[k] + 1;
				level[j] = level[k];
				by_dropped[j] = by_dropped[k];
				queue.push_back(j);
			});
		}
		const auto inner_pad = reach;
		const auto ix0 = region.x0 > inner_pad ? region.x0 - inner_pad : 0;
		const auto iz0 = region.z0 > inner_pad ? region.z0 - inner_pad : 0;
		const auto ix1 = std::min(width - 1, region.x1 + inner_pad);
		const auto iz1 = std::min(height - 1, region.z1 + inner_pad);
		for (std::size_t z = iz0; z <= iz1; ++z)
			for (std::size_t x = ix0; x <= ix1; ++x) {
				const auto k = local(x, z), i = z * width + x;
				const float h = heights[z][x];
				if (distance[k] > 0 && distance[k] <= reach && by_dropped[k] &&
						std::isfinite(h) && h - level[k] <= cliff)
					unknown[i] = 1;
			}
	}
	refill_basin_heights(heights, grid, unknown, width, height, reach);
}

void pool_changes(const LandCoverData &data,
		const std::vector<std::vector<ProcessedNode>> &rings, const GridMap &map,
		const std::vector<std::uint64_t> &water_area,
		const std::vector<std::uint64_t> &water_line,
		std::vector<std::tuple<std::size_t, std::size_t, std::uint8_t>> &changes)
{
	constexpr std::size_t max_window_cells = 1U << 20;
	double min_x = std::numeric_limits<double>::max();
	double max_x = std::numeric_limits<double>::lowest();
	double min_z = std::numeric_limits<double>::max();
	double max_z = std::numeric_limits<double>::lowest();
	for (const auto &ring : rings)
		for (const auto &node : ring) {
			min_x = std::min(min_x, map.gx(node.x));
			max_x = std::max(max_x, map.gx(node.x));
			min_z = std::min(min_z, map.gz(node.z));
			max_z = std::max(max_z, map.gz(node.z));
		}
	if (min_x > max_x)
		return;
	const auto margin = std::max<std::int64_t>(
								1, static_cast<std::int64_t>(
										   std::ceil(2.0 * std::max(map.sx, map.sz)))) +
						1;
	// Match Rust's window clipping: lower bounds are only clamped at zero,
	// while upper bounds are only clamped at the far edge. Clamping both ends
	// into the grid would turn an entirely out-of-bounds pool into a one-cell
	// window along the border.
	const auto x0 = std::max<std::int64_t>(
			static_cast<std::int64_t>(std::floor(min_x)) - margin, 0);
	const auto z0 = std::max<std::int64_t>(
			static_cast<std::int64_t>(std::floor(min_z)) - margin, 0);
	const auto x1 = std::max<std::int64_t>(
			std::min<std::int64_t>(static_cast<std::int64_t>(std::ceil(max_x)) + margin,
					static_cast<std::int64_t>(map.width) - 1),
			0);
	const auto z1 = std::max<std::int64_t>(
			std::min<std::int64_t>(static_cast<std::int64_t>(std::ceil(max_z)) + margin,
					static_cast<std::int64_t>(map.height) - 1),
			0);
	if (x0 > x1 || z0 > z1)
		return;
	const auto width = static_cast<std::size_t>(x1 - x0 + 1);
	const auto height = static_cast<std::size_t>(z1 - z0 + 1);
	if (width > max_window_cells / height)
		return;
	GridMap window = map;
	window.width = width;
	window.height = height;
	window.ox = static_cast<double>(x0);
	window.oz = static_cast<double>(z0);
	std::vector<std::uint64_t> inside((width * height + 63) / 64);
	fill_rings(inside, rings, window);
	const auto m = static_cast<std::size_t>(margin);
	std::vector<std::uint8_t> row_hit(width * height, 0), near_inside(width * height, 0);
	for (std::size_t z = 0; z < height; ++z)
		for (std::size_t x = 0; x < width; ++x) {
			const auto first = x > m ? x - m : 0;
			const auto last = std::min(width - 1, x + m);
			for (std::size_t ix = first; ix <= last; ++ix)
				if (bit(inside, z * width + ix)) {
					row_hit[z * width + x] = 1;
					break;
				}
		}
	for (std::size_t z = 0; z < height; ++z)
		for (std::size_t x = 0; x < width; ++x) {
			const auto first = z > m ? z - m : 0;
			const auto last = std::min(height - 1, z + m);
			for (std::size_t iz = first; iz <= last; ++iz)
				if (row_hit[iz * width + x]) {
					near_inside[z * width + x] = 1;
					break;
				}
		}
	const int radius = static_cast<int>(
			std::min<std::size_t>((std::max(width, height) / 2 + m + 2), 64));
	for (std::size_t z = 0; z < height; ++z)
		for (std::size_t x = 0; x < width; ++x) {
			if (!near_inside[z * width + x])
				continue;
			const auto gx = static_cast<std::size_t>(x0) + x;
			const auto gz = static_cast<std::size_t>(z0) + z;
			const auto index = gz * map.width + gx;
			if (data.grid[gz][gx] != LC_WATER || bit(water_area, index) ||
					bit(water_line, index))
				continue;
			const auto cls =
					nearest_land_class(data.grid, map.width, map.height, gx, gz, radius)
							.value_or(LC_BUILT_UP);
			changes.emplace_back(gx, gz, cls);
		}
}

std::vector<std::uint64_t> dilate(const std::vector<std::uint64_t> &seeds,
		const std::vector<std::vector<std::uint8_t>> &grid, std::size_t width,
		std::size_t height, int distance, bool through_water)
{
	const std::size_t count = width * height;
	std::vector<std::uint64_t> seen = seeds, out((count + 63) / 64);
	std::vector<std::uint32_t> frontier;
	frontier.reserve(std::min(count, width * 2 + height * 2));
	constexpr std::array<std::pair<int, int>, 4> neighbours{
			{{-1, 0}, {1, 0}, {0, -1}, {0, 1}}};
	const auto is_passable = [&](std::size_t index) {
		return (grid[index / width][index % width] == LC_WATER) == through_water;
	};
	for (std::size_t index = 0; index < count; ++index) {
		if (!bit(seeds, index))
			continue;
		const int x = index % width, z = index / width;
		bool touches_passable = false;
		for (const auto &[dx, dz] : neighbours) {
			const int nx = x + dx, nz = z + dz;
			if (nx >= 0 && nz >= 0 && nx < int(width) && nz < int(height) &&
					is_passable(std::size_t(nz) * width + nx)) {
				touches_passable = true;
				break;
			}
		}
		if (touches_passable)
			frontier.push_back(static_cast<std::uint32_t>(index));
	}
	std::vector<std::uint32_t> next_frontier;
	for (int step = 0; step < std::max(0, distance) && !frontier.empty(); ++step) {
		next_frontier.clear();
		for (const auto index32 : frontier) {
			const auto index = static_cast<std::size_t>(index32);
			const int x = index % width, z = index / width;
			for (const auto &[dx, dz] : neighbours) {
				const int nx = x + dx, nz = z + dz;
				if (nx < 0 || nz < 0 || nx >= int(width) || nz >= int(height))
					continue;
				const auto neighbor = std::size_t(nz) * width + nx;
				if (bit(seen, neighbor) || !is_passable(neighbor))
					continue;
				set_bit(seen, neighbor);
				set_bit(out, neighbor);
				next_frontier.push_back(static_cast<std::uint32_t>(neighbor));
			}
		}
		frontier.swap(next_frontier);
	}
	return out;
}

std::vector<std::uint64_t> dilate(const std::vector<std::uint64_t> &seeds,
		const std::vector<std::uint64_t> &pass, std::size_t width, std::size_t height,
		int distance)
{
	const auto count = width * height;
	std::vector<std::uint64_t> seen = seeds, out((count + 63) / 64);
	std::vector<std::size_t> frontier, next;
	constexpr std::array<std::pair<int, int>, 4> neighbours{
			{{-1, 0}, {1, 0}, {0, -1}, {0, 1}}};
	for (std::size_t i = 0; i < count; ++i) {
		if (!bit(seeds, i))
			continue;
		const auto x = static_cast<int>(i % width);
		const auto z = static_cast<int>(i / width);
		for (const auto &[dx, dz] : neighbours) {
			const int nx = x + dx, nz = z + dz;
			if (nx >= 0 && nz >= 0 && nx < static_cast<int>(width) &&
					nz < static_cast<int>(height) &&
					bit(pass, std::size_t(nz) * width + nx)) {
				frontier.push_back(i);
				break;
			}
		}
	}
	for (int step = 0; step < std::max(0, distance) && !frontier.empty(); ++step) {
		next.clear();
		for (const auto i : frontier) {
			const int x = static_cast<int>(i % width), z = static_cast<int>(i / width);
			for (const auto &[dx, dz] : neighbours) {
				const int nx = x + dx, nz = z + dz;
				if (nx < 0 || nz < 0 || nx >= static_cast<int>(width) ||
						nz >= static_cast<int>(height))
					continue;
				const auto j = std::size_t(nz) * width + nx;
				if (bit(seen, j) || !bit(pass, j))
					continue;
				set_bit(seen, j);
				set_bit(out, j);
				next.push_back(j);
			}
		}
		frontier.swap(next);
	}
	return out;
}

bool on_edge(const ProcessedNode &node, const XZBBox &bbox)
{
	return node.x == bbox.min_x() || node.x == bbox.max_x() || node.z == bbox.min_z() ||
		   node.z == bbox.max_z();
}

bool runs_along_edge(const ProcessedNode &a, const ProcessedNode &b, const XZBBox &bbox)
{
	return (a.x == b.x && (a.x == bbox.min_x() || a.x == bbox.max_x())) ||
		   (a.z == b.z && (a.z == bbox.min_z() || a.z == bbox.max_z()));
}

std::vector<std::vector<ProcessedNode>> square_rings(
		const ProcessedElement &element, const XZBBox &bbox)
{
	if (element.is_way()) {
		const auto &way = element.as_way();
		if (is_paved_square(way.tags) && closed(way.nodes))
			if (auto ring = clipping::clip_water_ring_to_bbox(way.nodes, bbox))
				return {std::move(*ring)};
	} else if (element.is_relation() && is_paved_square(element.as_relation().tags)) {
		return relation_rings(element.as_relation(), bbox);
	}
	return {};
}

void fill_closed_bits(std::vector<std::uint64_t> &bits, const ProcessedWay &way,
		const GridMap &map, const XZBBox &bbox)
{
	if (!closed(way.nodes))
		return;
	if (auto ring = clipping::clip_water_ring_to_bbox(way.nodes, bbox))
		fill_ring(bits, *ring, map);
}

std::vector<std::uint64_t> mapped_water_areas(
		const std::vector<ProcessedElement> &elements, const GridMap &map,
		const XZBBox &bbox)
{
	std::vector<std::uint64_t> water((map.width * map.height + 63) / 64);
	for (const auto &element : elements) {
		if (element.is_way() && is_water_area_way(element.as_way().tags))
			fill_closed_bits(water, element.as_way(), map, bbox);
		else if (element.is_relation() &&
				 is_water_area_relation(element.as_relation().tags))
			fill_rings(water, relation_rings(element.as_relation(), bbox), map);
	}
	return water;
}

std::optional<std::vector<std::uint64_t>> paved_squares(
		const std::vector<ProcessedElement> &elements, const GridMap &map,
		const XZBBox &bbox, double scale, int band)
{
	const auto words = (map.width * map.height + 63) / 64;
	std::vector<std::uint64_t> squares(words), doubtful(words);
	bool found_any = false;
	std::vector<const ProcessedElement *> found;
	for (const auto &element : elements) {
		auto rings = square_rings(element, bbox);
		if (rings.empty())
			continue;
		found_any = true;
		found.push_back(&element);
		fill_rings(squares, rings, map);
		for (const auto &ring : rings) {
			stamp_line(squares, ring, 0, map, bbox);
			for (std::size_t i = 1; i < ring.size(); ++i)
				if (runs_along_edge(ring[i - 1], ring[i], bbox))
					stamp_line(doubtful, {ring[i - 1], ring[i]}, 0, map, bbox);
		}
	}
	if (!found_any)
		return std::nullopt;
	auto decks = mapped_water_areas(elements, map, bbox);
	std::vector<std::uint64_t> deck_lines(words);
	for (const auto &element : elements) {
		if (element.is_way()) {
			const auto &way = element.as_way();
			if (covers_square(way.tags) && closed(way.nodes)) {
				fill_closed_bits(decks, way, map, bbox);
				stamp_line(doubtful, way.nodes, 0, map, bbox);
			}
		} else if (element.is_relation() && covers_square(element.as_relation().tags)) {
			auto rings = relation_rings(element.as_relation(), bbox);
			fill_rings(decks, rings, map);
			for (const auto &ring : rings)
				stamp_line(doubtful, ring, 0, map, bbox);
		}
	}
	// Line decks wholly or mostly within a square mask the square over their width.
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (!over_water_half_width(way, 1.0) || way.tags.get("man_made") == "quay" ||
				way.nodes.size() < 2)
			continue;
		const auto inside = [&](int x, int z) {
			const int gx = map.x(x), gz = map.z(z);
			return gx >= 0 && gz >= 0 && gx < static_cast<int>(map.width) &&
				   gz < static_cast<int>(map.height) &&
				   bit(squares, std::size_t(gz) * map.width + gx);
		};
		const auto runs_off_edge = [&](const ProcessedNode &node) {
			return on_edge(node, bbox) && !inside(node.x, node.z);
		};
		if (runs_off_edge(way.nodes.front()) || runs_off_edge(way.nodes.back()))
			continue;
		std::size_t total = 0, in_square = 0;
		for (std::size_t i = 1; i < way.nodes.size(); ++i)
			for (const auto &[x, y, z] : bresenham::bresenham_line(way.nodes[i - 1].x, 0,
						 way.nodes[i - 1].z, way.nodes[i].x, 0, way.nodes[i].z)) {
				(void)y;
				++total;
				in_square += inside(x, z);
			}
		if (in_square == 0 || in_square * 2 < total)
			continue;
		stamp_line(deck_lines, way.nodes, over_water_half_width(way, scale).value_or(2),
				map, bbox);
	}
	if (std::any_of(
				deck_lines.begin(), deck_lines.end(), [](auto w) { return w != 0; })) {
		const auto around = dilate(deck_lines, squares, map.width, map.height, band);
		for (std::size_t i = 0; i < words; ++i)
			decks[i] |= deck_lines[i] | around[i];
	}
	for (std::size_t i = 0; i < words; ++i)
		squares[i] &= ~decks[i];
	if (std::any_of(doubtful.begin(), doubtful.end(), [](auto w) { return w != 0; })) {
		std::vector<std::uint64_t> inside(words);
		for (const auto *element : found)
			fill_rings(inside, square_rings(*element, bbox), map);
		for (std::size_t i = 0; i < words; ++i)
			inside[i] &= ~decks[i];
		const auto beside = dilate(inside, squares, map.width, map.height, 1);
		for (std::size_t i = 0; i < words; ++i)
			squares[i] &= ~doubtful[i] | inside[i] | beside[i];
	}
	return squares;
}

void pave_bare_ground(LandCoverData &data, const std::vector<std::uint64_t> &squares)
{
	for (std::size_t z = 0; z < data.height; ++z)
		for (std::size_t x = 0; x < data.width; ++x)
			if (data.grid[z][x] == LC_BARE && bit(squares, z * data.width + x))
				data.grid[z][x] = LC_BUILT_UP;
}

}

bool is_over_water_structure(const tags_t &tags)
{
	const auto man_made = tags.get("man_made");
	return man_made == "pier" || man_made == "breakwater" || man_made == "groyne" ||
		   man_made == "dolphin" || man_made == "quay" || tags.get("floating") == "yes";
}

std::optional<int> over_water_half_width(const ProcessedWay &way, double scale)
{
	return over_water_half_width_impl(way, scale);
}

void apply_osm_land_override(LandCoverData &data, std::size_t world_width,
		std::size_t world_height, const std::vector<ProcessedElement> &elements,
		const XZBBox &bbox, double scale, std::optional<int> channel_width_cap,
		const CoordinateBitmap *roads_at_grade, std::vector<std::vector<float>> *terrain,
		double blocks_per_meter)
{
	if (data.width < 2 || data.height < 2 || world_width < 2 || world_height < 2)
		return;
	const std::size_t count = data.width * data.height;
	GridMap map{bbox.min_x(), bbox.min_z(), double(data.width - 1) / (world_width - 1),
			double(data.height - 1) / (world_height - 1), data.width, data.height};
	const int band = band_cells(data.cells_per_meter);
	auto squares = paved_squares(elements, map, bbox, scale, band);
	if (squares)
		pave_bare_ground(data, *squares);
	const auto original_water = water_bits(data);
	if (std::none_of(original_water.begin(), original_water.end(),
				[](std::uint64_t w) { return w != 0; }))
		return;
	std::vector<std::uint64_t> water_area((count + 63) / 64),
			water_line((count + 63) / 64), land((count + 63) / 64),
			over_water((count + 63) / 64);
	std::vector<std::uint64_t> enclosed(squares ? (count + 63) / 64 : 0);
	std::vector<std::vector<std::vector<ProcessedNode>>> pools;
	bool any_area = false;
	bool any_land = squares.has_value();
	for (const auto &element : elements) {
		if (element.is_relation()) {
			const auto &relation = element.as_relation();
			if (swimming_pools::is_swimming_pool(relation.tags)) {
				auto rings = relation_rings(relation, bbox);
				if (!rings.empty())
					pools.push_back(std::move(rings));
				continue;
			}
			if (squares && is_extra_water_area(relation.tags))
				fill_rings(enclosed, relation_rings(relation, bbox), map);
			std::vector<std::uint64_t> *target = nullptr;
			if (is_dock(relation.tags)) {
				target = &water_line;
			} else if (is_water_area_relation(relation.tags)) {
				any_area = true;
				target = &water_area;
			} else if (is_deck_structure(relation.tags) || is_fountain(relation.tags)) {
				target = &over_water;
			} else if (building(relation.tags) || is_unmapped_land_area(relation.tags)) {
				any_land = true;
				target = &land;
			}
			if (target) {
				fill_rings(*target, relation_rings(relation, bbox), map);
			}
			continue;
		}
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (way.nodes.size() < 2)
			continue;
		if (const auto half_width = over_water_half_width(way, scale)) {
			stamp_line(over_water, way.nodes, *half_width, map, bbox);
			if (closed(way.nodes))
				if (auto ring = clipping::clip_water_ring_to_bbox(way.nodes, bbox))
					fill_ring(over_water, *ring, map);
			continue;
		}
		if (squares && is_extra_water_area(way.tags))
			fill_closed_bits(enclosed, way, map, bbox);
		if (is_fountain(way.tags))
			fill_closed_bits(over_water, way, map, bbox);
		if (is_water_area_way(way.tags)) {
			if (closed(way.nodes))
				if (auto ring = clipping::clip_water_ring_to_bbox(way.nodes, bbox)) {
					fill_ring(water_area, *ring, map);
					any_area = true;
				}
			continue;
		}
		const auto waterway = way.tags.get("waterway");
		if (way.tags.contains("waterway")) {
			if (waterways::is_channel_waterway(waterway) &&
					!waterways::is_underground_waterway(way.tags)) {
				const int width = waterways::capped_waterway_width(
						waterway, way.tags, scale, channel_width_cap);
				waterways::channel_cells(
						way.nodes, width, roads_at_grade, bbox, [&](int x, int z) {
							const int gx = map.x(x), gz = map.z(z);
							if (gx >= 0 && gz >= 0 && gx < int(map.width) &&
									gz < int(map.height))
								set_bit(water_line, std::size_t(gz) * map.width + gx);
						});
			}
			continue;
		}
		if (const auto half_width = land_line_half_width(way, scale)) {
			stamp_line(land, way.nodes, *half_width, map, bbox);
			if (is_unmapped_land_area(way.tags) && !is_deck(way.tags))
				fill_closed_bits(land, way, map, bbox);
			any_land = true;
			continue;
		}
		if ((building(way.tags) || is_unmapped_land_area(way.tags)) &&
				closed(way.nodes)) {
			fill_closed_bits(land, way, map, bbox);
			any_land = true;
		} else if (swimming_pools::is_swimming_pool(way.tags) && closed(way.nodes)) {
			if (auto ring = clipping::clip_water_ring_to_bbox(way.nodes, bbox))
				pools.push_back({std::move(*ring)});
		}
	}
	if (!any_area && !any_land && pools.empty())
		return;
	std::vector<std::tuple<std::size_t, std::size_t, std::uint8_t>> changes;
	std::vector<std::size_t> paved;
	if (any_area || any_land) {
		for (std::size_t i = 0; i < land.size(); ++i)
			land[i] &= ~over_water[i];
		// Rust drops this temporary immediately after merging it. Keep its full
		// raster allocation out of the peak while the shoreline masks are built.
		std::vector<std::uint64_t>().swap(over_water);
		std::vector<std::uint64_t> land_seed((count + 63) / 64);
		for (std::size_t i = 0; i < count; ++i)
			if (!bit(original_water, i))
				set_bit(land_seed, i);
		const double raw_band = 15.0 * data.cells_per_meter;
		const int band =
				!std::isfinite(data.cells_per_meter) || data.cells_per_meter <= 0.0 ? 1
				: raw_band >= 64.0													? 64
								   : std::max(1, static_cast<int>(std::lround(raw_band)));
		const auto rim =
				dilate(land_seed, data.grid, data.width, data.height, band, true);
		const auto square_reach = squares ? dilate(land_seed, data.grid, data.width,
													data.height, 2 * band, true)
										  : std::vector<std::uint64_t>((count + 63) / 64);
		const auto past_outline = any_area
										  ? dilate(water_area, data.grid, data.width,
													data.height, band, true)
										  : std::vector<std::uint64_t>((count + 63) / 64);
		for (std::size_t word = 0; word < (count + 63) / 64; ++word) {
			const auto mapped = water_area[word] | water_line[word];
			const auto on_square =
					squares ? (*squares)[word] &
									  (rim[word] | (square_reach[word] & ~enclosed[word]))
							: std::uint64_t{0};
			std::uint64_t cells =
					~mapped &
					(on_square | (rim[word] & (past_outline[word] | land[word])));
			while (cells != 0) {
				const auto offset = static_cast<std::size_t>(std::countr_zero(cells));
				const auto i = word * 64 + offset;
				cells &= cells - 1;
				if (i >= count)
					continue;
				const auto x = i % data.width, z = i / data.width;
				if ((on_square >> offset) & 1U) {
					changes.emplace_back(x, z, LC_BUILT_UP);
					paved.push_back(i);
				} else if (const auto cls = nearest_land_class(
								   data.grid, data.width, data.height, x, z, band + 2)) {
					changes.emplace_back(x, z, *cls);
				}
			}
		}
	}
	for (const auto &rings : pools)
		pool_changes(data, rings, map, water_area, water_line, changes);
	if (changes.empty())
		return;
	for (const auto &[x, z, cls] : changes)
		data.grid[z][x] = cls;
	if (terrain && !paved.empty() && terrain->size() >= data.height &&
			std::all_of(terrain->begin(), terrain->begin() + data.height,
					[&](const auto &row) { return row.size() >= data.width; })) {
		std::vector<std::uint64_t> changed((count + 63) / 64), seeds((count + 63) / 64);
		for (const auto &[x, z, cls] : changes) {
			(void)cls;
			set_bit(changed, z * data.width + x);
		}
		for (const auto i : paved)
			set_bit(seeds, i);
		const auto around = dilate(seeds, changed, data.width, data.height, 2 * band);
		std::vector<std::size_t> refill_cells = std::move(paved);
		for (std::size_t i = 0; i < count; ++i)
			if (bit(around, i))
				refill_cells.push_back(i);
		std::vector<std::uint64_t> dropped((count + 63) / 64);
		BasinBounds bounds{data.width - 1, data.height - 1, 0, 0};
		std::vector<float> original;
		original.reserve(refill_cells.size());
		for (const auto i : refill_cells) {
			set_bit(dropped, i);
			bounds.x0 = std::min(bounds.x0, i % data.width);
			bounds.x1 = std::max(bounds.x1, i % data.width);
			bounds.z0 = std::min(bounds.z0, i / data.width);
			bounds.z1 = std::max(bounds.z1, i / data.width);
			original.push_back((*terrain)[i / data.width][i % data.width]);
		}
		refill_dropped_heights(*terrain, data.grid, original_water, dropped,
				std::vector<BasinBounds>{bounds}, data.width, data.height,
				data.cells_per_meter, blocks_per_meter);
		const float quay_cap = static_cast<float>(8.0 * blocks_per_meter);
		for (std::size_t k = 0; k < refill_cells.size(); ++k) {
			const auto i = refill_cells[k];
			if (bit(original_water, i) && std::isfinite(original[k])) {
				auto &height = (*terrain)[i / data.width][i % data.width];
				height = std::min(height, original[k] + quay_cap);
			}
		}
	}
	if (!changes.empty()) {
		std::cerr << "OSM land override: " << changes.size()
				  << " cells reclassified from ESA water to land\n";
		data.water_distance = compute_water_distance(data.grid, data.width, data.height);
		data.invalidate_water_blend_grid();
	}
}

std::size_t drop_unmapped_water(LandCoverData &data,
		std::vector<std::vector<float>> *terrain, std::size_t world_width,
		std::size_t world_height, const std::vector<ProcessedElement> &elements,
		const XZBBox &bbox, double scale, double blocks_per_meter,
		std::optional<int> channel_width_cap, const CoordinateBitmap *roads_at_grade)
{
	const auto width = data.width, height = data.height;
	if (width < 2 || height < 2 || world_width < 2 || world_height < 2 ||
			data.grid.size() < height ||
			std::any_of(data.grid.begin(), data.grid.begin() + height,
					[&](const auto &row) { return row.size() < width; }))
		return 0;
	const auto water = water_bits(data);
	if (std::none_of(water.begin(), water.end(), [](std::uint64_t w) { return w != 0; }))
		return 0;
	const auto count = width * height;
	const GridMap map{bbox.min_x(), bbox.min_z(), double(width - 1) / (world_width - 1),
			double(height - 1) / (world_height - 1), width, height};
	std::vector<std::uint64_t> areas(water.size()), channels(water.size()),
			land(water.size()), over_water(water.size());
	for (const auto &element : elements) {
		if (overture::OVERTURE_ID_HIGH_BIT & element.id())
			continue;
		if (element.is_node()) {
			const auto &node = element.as_node();
			if (is_water_point(node.tags)) {
				const int gx = map.x(node.x), gz = map.z(node.z);
				if (gx >= 0 && gz >= 0 && gx < int(width) && gz < int(height))
					set_bit(areas, std::size_t(gz) * width + gx);
			}
			continue;
		}
		if (element.is_relation()) {
			const auto &relation = element.as_relation();
			if (is_water_area_relation(relation.tags) ||
					is_extra_water_area(relation.tags))
				fill_rings(areas, relation_rings(relation, bbox), map);
			continue;
		}
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (way.nodes.size() < 2)
			continue;
		if (const auto half = over_water_half_width(way, scale)) {
			stamp_line(over_water, way.nodes, *half, map, bbox);
			if (closed(way.nodes))
				if (auto ring = clipping::clip_water_ring_to_bbox(way.nodes, bbox))
					fill_ring(over_water, *ring, map);
			continue;
		}
		if (is_water_area_way(way.tags) || is_extra_water_area(way.tags)) {
			if (closed(way.nodes))
				if (auto ring = clipping::clip_water_ring_to_bbox(way.nodes, bbox))
					fill_ring(areas, *ring, map);
			continue;
		}
		const auto waterway = way.tags.get("waterway");
		if (way.tags.contains("waterway")) {
			if (waterways::is_channel_waterway(waterway) &&
					!waterways::is_underground_waterway(way.tags)) {
				const auto w = waterways::capped_waterway_width(
						waterway, way.tags, scale, channel_width_cap);
				waterways::channel_cells(
						way.nodes, w, roads_at_grade, bbox, [&](int x, int z) {
							const int gx = map.x(x), gz = map.z(z);
							if (gx >= 0 && gz >= 0 && gx < int(width) && gz < int(height))
								set_bit(channels, std::size_t(gz) * width + gx);
						});
			}
			continue;
		}
	}
	const int band = band_cells(data.cells_per_meter);
	const auto near_area = dilate(areas, data.grid, width, height, band, true);
	const auto near_channel = dilate(channels, data.grid, width, height, band, true);
	std::vector<std::uint64_t> unmapped(water.size());
	for (std::size_t i = 0; i < water.size(); ++i)
		unmapped[i] =
				water[i] & ~(areas[i] | near_area[i] | channels[i] | near_channel[i]);
	const double cell_m2 = data.cells_per_meter * data.cells_per_meter;
	if (!std::isfinite(cell_m2) || cell_m2 <= 0.0)
		return 0;
	const auto raw_max_cells = 50000.0 * cell_m2;
	const std::size_t max_cells =
			raw_max_cells >= double(count)
					? count
					: static_cast<std::size_t>(std::max(0.0, raw_max_cells));
	std::vector<std::uint64_t> seen(unmapped.size());
	struct Candidate
	{
		std::size_t start;
		BasinBounds bounds;
	};
	std::vector<Candidate> candidates;
	std::vector<std::size_t> stack;
	const auto open = [&](std::size_t i) { return bit(unmapped, i) && !bit(seen, i); };
	for (std::size_t start = 0; start < count; ++start) {
		if (!open(start))
			continue;
		const auto sx = start % width, sz = start / width;
		BasinBounds bounds{sx, sz, sx, sz};
		std::size_t component_cells = 0;
		bool keep = true;
		stack.push_back(start);
		while (!stack.empty()) {
			const auto seed = stack.back();
			stack.pop_back();
			if (!open(seed))
				continue;
			const auto z = seed / width, row = z * width;
			std::size_t x0 = seed % width, x1 = x0;
			while (x0 > 0 && open(row + x0 - 1))
				--x0;
			while (x1 + 1 < width && open(row + x1 + 1))
				++x1;
			for (std::size_t x = x0; x <= x1; ++x)
				set_bit(seen, row + x);
			component_cells += x1 - x0 + 1;
			if (keep) {
				const bool edge = x0 == 0 || x1 + 1 == width || z == 0 || z + 1 == height;
				bool channel_edge = false;
				if (!edge) {
					channel_edge =
							bit(channels, row + x0 - 1) || bit(channels, row + x1 + 1);
					for (auto x = x0; !channel_edge && x <= x1; ++x)
						channel_edge = bit(channels, row - width + x) ||
									   bit(channels, row + width + x);
				}
				keep = !edge && !channel_edge && component_cells <= max_cells;
				bounds.x0 = std::min(bounds.x0, x0);
				bounds.x1 = std::max(bounds.x1, x1);
				bounds.z0 = std::min(bounds.z0, z);
				bounds.z1 = std::max(bounds.z1, z);
			}
			for (const auto nz : {z > 0 ? z - 1 : height, z + 1}) {
				if (nz >= height)
					continue;
				const auto next_row = nz * width;
				for (std::size_t x = x0; x <= x1;) {
					if (!open(next_row + x)) {
						++x;
						continue;
					}
					stack.push_back(next_row + x);
					while (x <= x1 && open(next_row + x))
						++x;
				}
			}
		}
		if (keep)
			candidates.push_back({start, bounds});
	}
	if (candidates.empty())
		return 0;
	std::vector<BasinBounds> patch_bounds;
	patch_bounds.reserve(candidates.size());
	for (const auto &candidate : candidates)
		patch_bounds.push_back(candidate.bounds);
	const PatchTiles near(patch_bounds, width, height);
	for (const auto &element : elements) {
		if (overture::OVERTURE_ID_HIGH_BIT & element.id())
			continue;
		if (element.is_relation()) {
			const auto &relation = element.as_relation();
			if (!is_deck_structure(relation.tags) &&
					!is_unmapped_land_area(relation.tags))
				continue;
			auto rings = relation_rings(relation, bbox);
			if (!near.near(map, rings))
				continue;
			fill_rings(is_deck_structure(relation.tags) ? over_water : land, rings, map);
			continue;
		}
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (way.nodes.size() < 2 || over_water_half_width(way, scale))
			continue;
		const auto half = land_line_half_width(way, scale);
		if (half) {
			if (!near.near(map, way.nodes, *half))
				continue;
			stamp_line(land, way.nodes, *half, map, bbox);
		} else if (!is_unmapped_land_area(way.tags) || !near.near(map, way.nodes, 0)) {
			continue;
		}
		if (is_unmapped_land_area(way.tags) && closed(way.nodes))
			if (auto ring = clipping::clip_water_ring_to_bbox(way.nodes, bbox))
				fill_ring(land, *ring, map);
	}
	for (std::size_t i = 0; i < land.size(); ++i)
		land[i] &= ~over_water[i];
	std::vector<std::size_t> dropped, queue;
	std::vector<BasinBounds> regions;
	for (const auto &candidate : candidates) {
		queue.clear();
		queue.push_back(candidate.start);
		seen[candidate.start >> 6] &= ~(std::uint64_t{1} << (candidate.start & 63));
		std::size_t land_cells = 0;
		for (std::size_t head = 0; head < queue.size(); ++head) {
			const auto i = queue[head];
			land_cells += bit(land, i);
			for_neighbours(i, width, height, [&](std::size_t j) {
				if (bit(unmapped, j) && bit(seen, j)) {
					seen[j >> 6] &= ~(std::uint64_t{1} << (j & 63));
					queue.push_back(j);
				}
			});
		}
		const double required_share = queue.size() / cell_m2 > 5000.0 ? 0.5 : 0.3;
		if (!queue.empty() &&
				static_cast<double>(land_cells) / queue.size() >= required_share) {
			dropped.insert(dropped.end(), queue.begin(), queue.end());
			regions.push_back(candidate.bounds);
		}
	}
	if (dropped.empty())
		return 0;
	std::vector<std::uint64_t> dropped_bits(water.size());
	for (const auto i : dropped)
		set_bit(dropped_bits, i);
	assign_nearest_land(data, dropped, dropped_bits);
	for (const auto i : dropped)
		data.clear_inland_water(i % width, i / width);
	if (terrain)
		refill_dropped_heights(*terrain, data.grid, water, dropped_bits, regions, width,
				height, data.cells_per_meter, blocks_per_meter);
	water_distance_after_drop(data.grid, data.water_distance, width, dropped);
	data.invalidate_water_blend_grid();
	std::cerr << "Unmapped water: returned " << dropped.size()
			  << " cells under mapped OSM land to land\n";
	return dropped.size();
}

std::size_t level_walled_basins(LandCoverData &data,
		std::vector<std::vector<float>> &terrain, std::size_t terrain_width,
		std::size_t terrain_height, std::size_t world_width, std::size_t world_height,
		double blocks_per_meter, const std::vector<ProcessedElement> &elements,
		const XZBBox &bbox,
		const std::function<bool(const std::string &, std::uint64_t)> &built)
{
	const auto width = data.width, height = data.height;
	if (width < 2 || height < 2 || world_width < 2 || world_height < 2 ||
			terrain_width < width || terrain_height < height || terrain.size() < height ||
			std::any_of(terrain.begin(), terrain.begin() + height,
					[&](const auto &row) { return row.size() < width; }))
		return 0;
	const auto count = width * height;
	const GridMap map{bbox.min_x(), bbox.min_z(), double(width - 1) / (world_width - 1),
			double(height - 1) / (world_height - 1), width, height};
	std::vector<std::uint64_t> inside((count + 63) / 64);
	for (const auto &element : elements) {
		const auto &tags = element.tags();
		if ((tags.get("amenity") != "fountain" && tags.get("natural") != "water") ||
				!built(std::string(element.kind()), element.id()))
			continue;
		if (element.is_way()) {
			const auto &way = element.as_way();
			if (closed(way.nodes))
				if (auto ring = clipping::clip_water_ring_to_bbox(way.nodes, bbox))
					fill_ring(inside, *ring, map);
		} else if (element.is_relation()) {
			fill_rings(inside, relation_rings(element.as_relation(), bbox), map);
		}
	}
	if (std::none_of(
				inside.begin(), inside.end(), [](std::uint64_t w) { return w != 0; }))
		return 0;
	const auto water = water_bits(data);
	const int band = band_cells(data.cells_per_meter);
	const auto near = dilate(inside, data.grid, width, height, band, true);
	const auto by_basin = [&](std::size_t i) { return bit(inside, i) || bit(near, i); };
	const double cell_m2 = data.cells_per_meter * data.cells_per_meter;
	if (!std::isfinite(cell_m2) || cell_m2 <= 0.0)
		return 0;
	const auto max_cells = static_cast<std::size_t>(50000.0 * cell_m2);
	std::vector<std::uint64_t> seen((count + 63) / 64), basin(seen.size());
	std::vector<std::vector<std::size_t>> parts;
	std::vector<std::size_t> queue;
	for (std::size_t start = 0; start < count; ++start) {
		if (!bit(inside, start) || !bit(water, start) || bit(seen, start))
			continue;
		queue.clear();
		queue.push_back(start);
		set_bit(seen, start);
		bool touches_edge = false;
		std::size_t beyond = 0;
		for (std::size_t head = 0; head < queue.size(); ++head) {
			const auto i = queue[head], x = i % width, z = i / width;
			touches_edge |= x == 0 || z == 0 || x + 1 == width || z + 1 == height;
			beyond += !by_basin(i);
			for_neighbours(i, width, height, [&](std::size_t j) {
				if (bit(water, j) && !bit(seen, j)) {
					set_bit(seen, j);
					queue.push_back(j);
				}
			});
		}
		if (touches_edge || beyond * 20 > queue.size() || queue.size() > max_cells)
			continue;
		for (const auto i : queue)
			set_bit(basin, i);
		parts.push_back(queue);
	}
	if (parts.empty())
		return 0;

	constexpr double coastal_pull_m = 25.0;
	constexpr double max_pull_drop_m = 15.0;
	const auto reach = static_cast<std::size_t>(
			std::clamp(std::lround(coastal_pull_m * data.cells_per_meter), 0L,
					static_cast<long>(std::numeric_limits<std::uint16_t>::max() - 1)));
	const float cliff = static_cast<float>(max_pull_drop_m * blocks_per_meter);
	for (const auto &part : parts) {
		std::vector<std::uint8_t> unknown(count, 0), own(count, 0);
		std::size_t x0 = width - 1, z0 = height - 1, x1 = 0, z1 = 0;
		for (const auto i : part) {
			unknown[i] = own[i] = 1;
			x0 = std::min(x0, i % width);
			x1 = std::max(x1, i % width);
			z0 = std::min(z0, i / width);
			z1 = std::max(z1, i / width);
		}
		// Include the land the coastal-water pass pulled down, but only when the
		// nearest original water source was in this basin and within its pull reach.
		const auto pad = reach + 2;
		const auto wx0 = x0 > pad ? x0 - pad : 0, wz0 = z0 > pad ? z0 - pad : 0;
		const auto wx1 = std::min(width - 1, x1 + pad),
				   wz1 = std::min(height - 1, z1 + pad);
		const auto ww = wx1 - wx0 + 1, wh = wz1 - wz0 + 1;
		std::vector<std::uint16_t> distance(
				ww * wh, std::numeric_limits<std::uint16_t>::max());
		std::vector<std::uint8_t> basin_source(ww * wh, 0);
		std::vector<float> source_level(ww * wh, 0.0f);
		std::deque<std::size_t> frontier;
		const auto local = [=](std::size_t x, std::size_t z) {
			return (z - wz0) * ww + x - wx0;
		};
		for (std::size_t z = wz0; z <= wz1; ++z)
			for (std::size_t x = wx0; x <= wx1; ++x) {
				const auto i = z * width + x;
				if (!bit(water, i))
					continue;
				const auto k = local(x, z);
				distance[k] = 0;
				basin_source[k] = own[i];
				source_level[k] = terrain[z][x];
				frontier.push_back(k);
			}
		while (!frontier.empty()) {
			const auto k = frontier.front();
			frontier.pop_front();
			if (distance[k] >= reach)
				continue;
			for_neighbours(k, ww, wh, [&](std::size_t j) {
				if (distance[j] != std::numeric_limits<std::uint16_t>::max())
					return;
				distance[j] = distance[k] + 1;
				basin_source[j] = basin_source[k];
				source_level[j] = source_level[k];
				frontier.push_back(j);
			});
		}
		for (std::size_t z = wz0; z <= wz1; ++z)
			for (std::size_t x = wx0; x <= wx1; ++x) {
				const auto k = local(x, z), i = z * width + x;
				if (!own[i] && bit(water, i))
					continue;
				if (distance[k] > 0 && distance[k] <= reach && basin_source[k] &&
						std::isfinite(terrain[z][x]) &&
						terrain[z][x] - source_level[k] <= cliff &&
						data.grid[z][x] != LC_WATER)
					unknown[i] = 1;
			}
		refill_basin_heights(terrain, data.grid, unknown, width, height, reach);

		const std::size_t rim = static_cast<std::size_t>(
				std::max(0.0, std::round(6.0 * data.cells_per_meter)));
		if (reach <= rim)
			continue;
		const std::size_t ring = std::max<std::size_t>(1, rim);
		const auto pad2 = reach + ring;
		const auto ax0 = x0 > pad2 ? x0 - pad2 : 0, az0 = z0 > pad2 ? z0 - pad2 : 0;
		const auto ax1 = std::min(width - 1, x1 + pad2),
				   az1 = std::min(height - 1, z1 + pad2);
		const auto aw = ax1 - ax0 + 1, ah = az1 - az0 + 1;
		std::vector<std::uint16_t> dist(
				aw * ah, std::numeric_limits<std::uint16_t>::max());
		std::deque<std::size_t> q;
		const auto slot = [=](std::size_t x, std::size_t z) {
			return (z - az0) * aw + x - ax0;
		};
		for (std::size_t z = az0; z <= az1; ++z)
			for (std::size_t x = ax0; x <= ax1; ++x)
				if (own[z * width + x] || bit(inside, z * width + x)) {
					dist[slot(x, z)] = 0;
					q.push_back(slot(x, z));
				}
		while (!q.empty()) {
			const auto k = q.front();
			q.pop_front();
			if (dist[k] >= reach + ring)
				continue;
			const auto x = ax0 + k % aw, z = az0 + k / aw;
			const auto visit = [&](std::size_t nx, std::size_t nz) {
				const auto j = slot(nx, nz);
				if (dist[j] == std::numeric_limits<std::uint16_t>::max()) {
					dist[j] = dist[k] + 1;
					q.push_back(j);
				}
			};
			if (x > ax0)
				visit(x - 1, z);
			if (x < ax1)
				visit(x + 1, z);
			if (z > az0)
				visit(x, z - 1);
			if (z < az1)
				visit(x, z + 1);
		}
		std::vector<float> rim_heights;
		for (std::size_t z = az0; z <= az1; ++z)
			for (std::size_t x = ax0; x <= ax1; ++x) {
				const auto d = dist[slot(x, z)];
				if (d > reach && d <= reach + ring && data.grid[z][x] != LC_WATER &&
						std::isfinite(terrain[z][x]))
					rim_heights.push_back(terrain[z][x]);
			}
		float level = 0.0f;
		if (!rim_heights.empty()) {
			auto mid = rim_heights.begin() + rim_heights.size() / 2;
			std::nth_element(rim_heights.begin(), mid, rim_heights.end());
			level = *mid;
		} else {
			for (const auto i : part)
				level += terrain[i / width][i % width];
			level /= static_cast<float>(part.size());
		}
		if (!std::isfinite(level))
			continue;
		for (std::size_t z = az0; z <= az1; ++z)
			for (std::size_t x = ax0; x <= ax1; ++x) {
				const auto d = dist[slot(x, z)];
				if (d > reach || (!own[z * width + x] && data.grid[z][x] == LC_WATER))
					continue;
				auto &h = terrain[z][x];
				if (!std::isfinite(h) || std::abs(h - level) > cliff)
					continue;
				const float blend =
						d <= rim ? 1.0f
								 : (reach > rim ? float(reach - d) / float(reach - rim)
												: 0.0f);
				const auto edge = std::min({x, z, width - 1 - x, height - 1 - z});
				const float edge_weight = std::min(
						1.0f, float(edge) / float(std::max<std::size_t>(1, reach)));
				h += blend * edge_weight * (level - h);
			}
	}
	std::vector<std::size_t> stray;
	for (std::size_t i = 0; i < count; ++i)
		if (bit(basin, i) && !bit(inside, i))
			stray.push_back(i);
	if (!stray.empty()) {
		std::vector<std::uint64_t> stray_bits((count + 63) / 64);
		for (const auto i : stray)
			set_bit(stray_bits, i);
		assign_nearest_land(data, stray, stray_bits);
		for (const auto i : stray)
			data.clear_inland_water(i % width, i / width);
		water_distance_after_drop(data.grid, data.water_distance, width, stray);
	}
	data.invalidate_water_blend_grid();
	std::size_t cells = 0;
	for (const auto &part : parts)
		cells += part.size();
	std::cerr << "Walled basins: leveled " << parts.size()
			  << " bundled-landmark basin(s) (" << cells << " water cells)\n";
	return cells;
}
}
