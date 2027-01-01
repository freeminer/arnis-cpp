#include "building_suppression.h"

#include "data_processing.h"
#include "element_processing/attractions.h"
#include "element_processing/buildings.h"
#include "mapillary/geometry.h"
#include "osm_parser.h"
#include "overture.h"
#include "strict_parse.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <iomanip>
#include <limits>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace arnis
{
namespace
{
constexpr double GRID_CELL_DEGREES = 0.0005;
constexpr double MIN_PART_COVERAGE = 0.5;
constexpr double COVERAGE_ROW_M = 2.0;
constexpr std::size_t COVERAGE_ROWS = 48;
constexpr std::size_t MAX_COVERAGE_ROWS = 2048;
constexpr std::uint64_t RELATION_SEED_BIT = std::uint64_t{1} << 63;
constexpr double PI = 3.14159265358979323846;

struct GeoPoint
{
	double lat;
	double lon;
};

bool tag_is(const tags_t &tags, const char *key, const char *value)
{
	const auto it = tags.find(key);
	return it != tags.end() && it->second == value;
}

bool is_building_part(const tags_t &tags)
{
	const auto it = tags.find("building:part");
	if (it == tags.end())
		return false;
	constexpr std::string_view no = "no";
	return !std::equal(it->second.begin(), it->second.end(), no.begin(), no.end(),
			[](unsigned char a, unsigned char b) {
				return std::tolower(a) == std::tolower(b);
			});
}

std::string normalized_role(std::string role)
{
	const auto first = role.find_first_not_of(" \t\r\n");
	if (first == std::string::npos)
		return {};
	const auto last = role.find_last_not_of(" \t\r\n");
	role = role.substr(first, last - first + 1);
	std::transform(role.begin(), role.end(), role.begin(),
			[](unsigned char c) { return static_cast<char>(std::tolower(c)); });
	return role;
}

std::vector<GeoPoint> geo_ring(const ProcessedWay &way)
{
	std::vector<GeoPoint> points;
	points.reserve(way.nodes.size());
	for (const auto &node : way.nodes)
		if (std::isfinite(node.latitude) && std::isfinite(node.longitude))
			points.push_back({node.latitude, node.longitude});
	return points;
}

double ring_area(const std::vector<GeoPoint> &ring)
{
	if (ring.size() < 3)
		return 0;
	const double lon_scale = std::cos(ring.front().lat * PI / 180.0);
	double area = 0;
	for (std::size_t i = 0; i < ring.size(); ++i) {
		const auto &a = ring[i];
		const auto &b = ring[(i + 1) % ring.size()];
		area += (a.lon * b.lat - b.lon * a.lat) * lon_scale;
	}
	return std::abs(area * 0.5);
}

bool point_in_ring(double lat, double lon, const std::vector<GeoPoint> &ring)
{
	if (ring.size() < 3)
		return false;
	bool inside = false;
	std::size_t j = ring.size() - 1;
	for (std::size_t i = 0; i < ring.size(); ++i) {
		const auto &a = ring[i];
		const auto &b = ring[j];
		if ((a.lat > lat) != (b.lat > lat) &&
				lon < (b.lon - a.lon) * (lat - a.lat) / (b.lat - a.lat) + a.lon)
			inside = !inside;
		j = i;
	}
	return inside;
}

struct GeoBounds
{
	double south = std::numeric_limits<double>::infinity();
	double west = std::numeric_limits<double>::infinity();
	double north = -std::numeric_limits<double>::infinity();
	double east = -std::numeric_limits<double>::infinity();
};

GeoBounds bounds_of(const std::vector<std::vector<GeoPoint>> &rings)
{
	GeoBounds bounds;
	for (const auto &ring : rings)
		for (const auto &point : ring) {
			bounds.south = std::min(bounds.south, point.lat);
			bounds.west = std::min(bounds.west, point.lon);
			bounds.north = std::max(bounds.north, point.lat);
			bounds.east = std::max(bounds.east, point.lon);
		}
	return bounds;
}

using Span = std::pair<double, double>;

void row_spans(const std::vector<GeoPoint> &ring, double latitude,
		std::vector<double> &crossings, std::vector<Span> &out)
{
	crossings.clear();
	if (ring.empty())
		return;
	GeoPoint previous = ring.back();
	for (const auto &point : ring) {
		if ((point.lat > latitude) != (previous.lat > latitude))
			crossings.push_back((previous.lon - point.lon) * (latitude - point.lat) /
										(previous.lat - point.lat) +
								point.lon);
		previous = point;
	}
	std::sort(crossings.begin(), crossings.end());
	for (std::size_t i = 0; i + 1 < crossings.size(); i += 2)
		out.emplace_back(crossings[i], crossings[i + 1]);
}

void merge_spans(std::vector<Span> &spans)
{
	std::sort(spans.begin(), spans.end());
	std::size_t kept = 0;
	for (const auto span : spans) {
		if (kept && span.first <= spans[kept - 1].second)
			spans[kept - 1].second = std::max(spans[kept - 1].second, span.second);
		else
			spans[kept++] = span;
	}
	spans.resize(kept);
}

double span_overlap(const std::vector<Span> &a, const std::vector<Span> &b)
{
	std::size_t i = 0, j = 0;
	double shared = 0;
	while (i < a.size() && j < b.size()) {
		shared += std::max(0.0,
				std::min(a[i].second, b[j].second) - std::max(a[i].first, b[j].first));
		if (a[i].second < b[j].second)
			++i;
		else
			++j;
	}
	return shared;
}

// Measure geometric coverage rather than adding gross part areas: stacked floors
// and overlapping parts must not make sparse outlines disappear.
bool parts_cover(const std::vector<std::vector<GeoPoint>> &outline,
		const std::vector<std::vector<GeoPoint>> &parts)
{
	double outline_area = 0, part_area = 0;
	for (const auto &ring : outline)
		outline_area += ring_area(ring);
	for (const auto &ring : parts)
		part_area += ring_area(ring);
	if (!(outline_area > 0) || part_area < MIN_PART_COVERAGE * outline_area)
		return false;
	const auto bounds = bounds_of(outline);
	if (!(bounds.south < bounds.north && bounds.west < bounds.east))
		return false;
	const auto rows = std::clamp<std::size_t>(
			static_cast<std::size_t>(std::ceil(
					(bounds.north - bounds.south) * 111'320.0 / COVERAGE_ROW_M)),
			COVERAGE_ROWS, MAX_COVERAGE_ROWS);
	double total = 0, covered = 0;
	std::vector<double> crossings;
	std::vector<Span> ground, over;
	for (std::size_t row = 0; row < rows; ++row) {
		const double latitude =
				bounds.south + (row + 0.5) * (bounds.north - bounds.south) / rows;
		ground.clear();
		for (const auto &ring : outline)
			row_spans(ring, latitude, crossings, ground);
		merge_spans(ground);
		if (ground.empty())
			continue;
		over.clear();
		for (const auto &part : parts)
			row_spans(part, latitude, crossings, over);
		merge_spans(over);
		for (const auto &span : ground)
			total += span.second - span.first;
		covered += span_overlap(ground, over);
	}
	return total > 0 && covered / total >= MIN_PART_COVERAGE;
}

using GridCell = std::pair<std::int64_t, std::int64_t>;
GridCell grid_cell(double lat, double lon)
{
	return {static_cast<std::int64_t>(std::floor(lat / GRID_CELL_DEGREES)),
			static_cast<std::int64_t>(std::floor(lon / GRID_CELL_DEGREES))};
}

struct Outline
{
	const ProcessedWay *way;
	std::vector<GeoPoint> ring;
	double area;
};

struct RelationFootprint
{
	std::uint64_t id;
	std::vector<std::vector<GeoPoint>> rings;
	std::vector<std::vector<GeoPoint>> holes;
	double area;
	double center_lat;
	double center_lon;
	std::uint64_t seed = 0;
	bool ground = true;
	std::optional<std::uint64_t> way;
	bool listed_part = false;
};

std::vector<std::vector<GeoPoint>> relation_rings(const ProcessedRelation &relation,
		const std::unordered_map<std::uint64_t, const ProcessedWay *> &source_ways,
		bool inner = false)
{
	std::unordered_map<std::uint64_t, GeoPoint> node_coordinates;
	std::vector<std::vector<std::uint64_t>> open;
	auto way_refs = [](const ProcessedWay &way) {
		std::vector<std::uint64_t> refs;
		if (!way.source_node_refs.empty())
			return way.source_node_refs;
		refs.reserve(way.nodes.size());
		for (const auto &node : way.nodes)
			refs.push_back(node.id);
		return refs;
	};
	auto add_segment = [&](std::uint64_t id) {
		const auto way = source_ways.find(id);
		if (way == source_ways.end())
			return;
		auto refs = way_refs(*way->second);
		if (refs.size() < 2)
			return;
		for (const auto &node : way->second->nodes)
			if (std::isfinite(node.latitude) && std::isfinite(node.longitude))
				node_coordinates.emplace(
						node.id, GeoPoint{node.latitude, node.longitude});
		open.push_back(std::move(refs));
	};
	if (!relation.source_members.empty()) {
		// Rust evaluates suppression from the original OSM records, before relation
		// members are clipped for rendering. Keep outer/outline and inner rings
		// separate so courtyard parts do not get attributed to the enclosing block.
		for (const auto &member : relation.source_members) {
			const auto role = normalized_role(member.role);
			if (member.type != "way" ||
					(inner ? role != "inner" : (role != "outer" && role != "outline")))
				continue;
			add_segment(member.id);
		}
	} else {
		for (const auto &member : relation.members)
			if (member.role ==
					(inner ? ProcessedMemberRole::Inner : ProcessedMemberRole::Outer)) {
				const auto refs = way_refs(*member.way);
				if (refs.size() >= 2) {
					for (const auto &node : member.way->nodes)
						if (std::isfinite(node.latitude) && std::isfinite(node.longitude))
							node_coordinates.emplace(
									node.id, GeoPoint{node.latitude, node.longitude});
					open.push_back(refs);
				}
			}
	}
	std::vector<std::vector<GeoPoint>> result;
	while (!open.empty()) {
		auto ring_ids = std::move(open.back());
		open.pop_back();
		while (ring_ids.size() >= 2 && ring_ids.front() != ring_ids.back()) {
			const auto head = ring_ids.front();
			const auto tail = ring_ids.back();
			auto found = std::find_if(open.begin(), open.end(), [&](const auto &segment) {
				return segment.front() == tail || segment.back() == tail ||
					   segment.front() == head || segment.back() == head;
			});
			if (found == open.end())
				break;
			auto segment = std::move(*found);
			const auto first = segment.front();
			const auto last = segment.back();
			if (first == tail) {
				ring_ids.insert(
						ring_ids.end(), std::next(segment.begin()), segment.end());
			} else if (last == tail) {
				std::reverse(segment.begin(), segment.end());
				ring_ids.insert(
						ring_ids.end(), std::next(segment.begin()), segment.end());
			} else if (last == head) {
				segment.pop_back();
				segment.insert(segment.end(), ring_ids.begin(), ring_ids.end());
				ring_ids = std::move(segment);
			} else {
				std::reverse(segment.begin(), segment.end());
				segment.pop_back();
				segment.insert(segment.end(), ring_ids.begin(), ring_ids.end());
				ring_ids = std::move(segment);
			}
			// Rust Vec::swap_remove keeps the same candidate ordering while
			// replacing the removed segment with the last remaining segment.
			if (found + 1 != open.end())
				*found = std::move(open.back());
			open.pop_back();
		}
		if (ring_ids.size() < 4 || ring_ids.front() != ring_ids.back())
			continue;
		std::vector<GeoPoint> ring_points;
		ring_points.reserve(ring_ids.size());
		for (const auto id : ring_ids) {
			// Rust's stitch_rings uses filter_map over node_ll: unavailable
			// coordinates drop only that vertex, not the whole closed ring.
			if (const auto node = node_coordinates.find(id);
					node != node_coordinates.end())
				ring_points.push_back(node->second);
		}
		if (ring_points.size() >= 4)
			result.push_back(std::move(ring_points));
	}
	return result;
}

} // namespace

PreparedBuildingData prepare_building_data(const std::vector<ProcessedElement> &elements)
{
	PreparedBuildingData out;
	std::unordered_map<std::uint64_t, const ProcessedWay *> ways;
	std::vector<const ProcessedWay *> ordered_ways;
	std::vector<const ProcessedRelation *> building_relations;
	std::vector<const ProcessedRelation *> relations;
	for (const auto &element : elements) {
		if (element.is_way()) {
			const auto [it, inserted] =
					ways.emplace(element.as_way().id, &element.as_way());
			if (inserted)
				ordered_ways.push_back(it->second);
		} else if (element.is_relation()) {
			relations.push_back(&element.as_relation());
			if (tag_is(element.as_relation().tags, "type", "building"))
				building_relations.push_back(&element.as_relation());
		}
	}
	std::unordered_map<std::uint64_t, const tags_t *> multipolygon_owners;
	for (const auto &element : elements) {
		if (!element.is_relation())
			continue;
		const auto &owner = element.as_relation();
		if (!tag_is(owner.tags, "type", "multipolygon") ||
				!owner.tags.contains("building"))
			continue;
		if (!owner.source_members.empty()) {
			for (const auto &member : owner.source_members)
				if (member.type == "way" &&
						(normalized_role(member.role) == "outer" ||
								normalized_role(member.role) == "outline"))
					multipolygon_owners.try_emplace(member.id, &owner.tags);
		} else {
			for (const auto &member : owner.members)
				if (member.role == ProcessedMemberRole::Outer)
					multipolygon_owners.try_emplace(member.way->id, &owner.tags);
		}
	}
	std::unordered_set<std::uint64_t> tagged_parts;
	std::unordered_map<std::uint64_t, double> way_heights;
	for (const auto *way : ordered_ways) {
		if (is_building_part(way->tags))
			tagged_parts.insert(way->id);
		if (const auto height = way->tags.find("height"); height != way->tags.end())
			if (const auto metres = mapillary::geodesy::parse_length_m(height->second))
				way_heights.emplace(way->id, *metres);
	}

	// Building relation members are prepared in geographic space. The relation
	// owns a stable seed; packed facade/year/housing metadata do not change it.
	std::unordered_set<std::uint64_t> relation_ways;
	for (const auto *relation : building_relations) {
		if (!relation->source_members.empty()) {
			for (const auto &member : relation->source_members)
				if (member.type == "way")
					relation_ways.insert(member.id);
		} else {
			for (const auto &member : relation->members)
				relation_ways.insert(member.way->id);
		}
	}
	// The membership pass owns part relations explicitly listed by a
	// type=building relation. Do not let the spatial fallback reclassify one
	// from a different enclosing outline (notably a residential outline).
	std::unordered_set<std::uint64_t> listed_relation_parts;
	for (const auto *relation : building_relations)
		for (const auto &member : relation->source_members)
			if (member.type == "relation" && normalized_role(member.role) == "part")
				listed_relation_parts.insert(member.id);
	for (const auto *relation : building_relations) {
		const tags_t *owner_tags = nullptr;
		const auto find_owner = [&](std::uint64_t id) {
			if (const auto it = multipolygon_owners.find(id);
					it != multipolygon_owners.end())
				owner_tags = it->second;
		};
		if (!relation->source_members.empty()) {
			for (const auto &member : relation->source_members) {
				if (member.type == "way" &&
						(normalized_role(member.role) == "outer" ||
								normalized_role(member.role) == "outline")) {
					find_owner(member.id);
					if (owner_tags)
						break;
				}
			}
		} else {
			for (const auto &member : relation->members) {
				if (member.role == ProcessedMemberRole::Outer) {
					find_owner(member.way->id);
					if (owner_tags)
						break;
				}
			}
		}
		auto hint = [&] {
			auto value = osm_parser::building_style_hint(relation->tags);
			if (value == osm_parser::StyleHint::None) {
				if (!relation->source_members.empty()) {
					for (const auto &member : relation->source_members) {
						if (member.type != "way")
							continue;
						auto it = ways.find(member.id);
						if (it != ways.end()) {
							value = osm_parser::building_style_hint(it->second->tags);
							if (value != osm_parser::StyleHint::None)
								break;
						}
					}
				} else {
					for (const auto &member : relation->members) {
						value = osm_parser::building_style_hint(member.way->tags);
						if (value != osm_parser::StyleHint::None)
							break;
					}
				}
			}
			return value;
		}();
		if (hint == osm_parser::StyleHint::None && owner_tags)
			hint = osm_parser::building_style_hint(*owner_tags);
		std::vector<std::vector<GeoPoint>> part_rings;
		std::optional<double> tallest_part;
		bool has_part = false;
		bool has_relation_part = false;
		std::vector<ProcessedMemberRef> fallback_refs;
		const auto &refs = relation->source_members;
		if (refs.empty())
			for (const auto &member : relation->members)
				fallback_refs.push_back({"way", member.way->id,
						member.role == ProcessedMemberRole::Part	? "part"
						: member.role == ProcessedMemberRole::Inner ? "inner"
																	: "outer"});
		const auto &source_refs = refs.empty() ? fallback_refs : refs;
		auto relation_year = osm_parser::building_year_for_parts(relation->tags);
		bool housing = osm_parser::is_housing_type(relation->tags);
		if (!relation_year || !housing) {
			for (const auto &member : source_refs) {
				if ((normalized_role(member.role) != "outer" &&
							normalized_role(member.role) != "outline") ||
						member.type != "way")
					continue;
				const auto way = ways.find(member.id);
				if (way == ways.end())
					continue;
				if (!relation_year)
					relation_year =
							osm_parser::building_year_for_parts(way->second->tags);
				if (!housing)
					housing = osm_parser::is_housing_type(way->second->tags);
				if (relation_year && housing)
					break;
			}
		}
		if (owner_tags) {
			if (!relation_year)
				relation_year = osm_parser::building_year_for_parts(*owner_tags);
			housing = housing || osm_parser::is_housing_type(*owner_tags);
		}
		const auto group_seed = osm_parser::seed_with_metadata(
				RELATION_SEED_BIT | relation->id, hint, relation_year, housing);
		for (const auto &member : source_refs) {
			if (normalized_role(member.role) != "part" ||
					(member.type != "way" && member.type != "relation"))
				continue;
			has_part = true;
			if (member.type == "relation") {
				has_relation_part = true;
				out.relation_part_groups[member.id] = group_seed;
				continue;
			}
			out.part_groups[member.id] = group_seed;
			const auto way = ways.find(member.id);
			if (way != ways.end()) {
				if (const auto height = way_heights.find(member.id);
						height != way_heights.end())
					tallest_part = tallest_part ? std::max(*tallest_part, height->second)
												: height->second;
				if (osm_parser::part_covers_ground(way->second->tags))
					part_rings.push_back(geo_ring(*way->second));
			}
		}
		if (!has_part)
			continue;
		for (const auto &member : source_refs) {
			const auto role = normalized_role(member.role);
			if ((role != "outer" && role != "outline") ||
					(member.type != "way" && member.type != "relation"))
				continue;
			if (member.type == "way" && !has_relation_part) {
				const auto way = ways.find(member.id);
				if (way != ways.end()) {
					if (tagged_parts.contains(member.id)) {
						const auto outline_height = way_heights.find(member.id);
						const bool podium = outline_height == way_heights.end() ||
											!tallest_part ||
											outline_height->second < *tallest_part;
						if (podium) {
							out.part_groups[member.id] = group_seed;
							continue;
						}
					}
					const std::vector<std::vector<GeoPoint>> outline{
							geo_ring(*way->second)};
					if (ring_area(outline.front()) > 0 &&
							!parts_cover(outline, part_rings))
						continue;
				}
			}
			out.outline_suppression.emplace(member.type, member.id);
		}
	}

	// Match Rust's relation-less S3DB pass: only closed way footprints qualify;
	// candidate outlines are indexed by geographic cells to keep lookup bounded.
	std::vector<Outline> outlines;
	std::vector<const ProcessedWay *> parts;
	for (const auto *way : ordered_ways) {
		const auto id = way->id;
		const auto &refs = way->source_node_refs;
		const bool closed =
				refs.empty() ? way->nodes.size() >= 4 &&
									   way->nodes.front().id == way->nodes.back().id
							 : refs.size() >= 4 && refs.front() == refs.back();
		if (relation_ways.contains(id) || !closed)
			continue;
		const bool part = is_building_part(way->tags);
		if (!part && !way->tags.contains("building"))
			continue;
		if (part) {
			parts.push_back(way);
			continue;
		}
		auto ring = geo_ring(*way);
		const auto area = ring_area(ring);
		if (area > 0)
			outlines.push_back({way, std::move(ring), area});
	}
	std::map<GridCell, std::vector<std::size_t>> grid;
	for (std::size_t i = 0; i < outlines.size(); ++i) {
		const auto &ring = outlines[i].ring;
		if (ring.empty())
			continue;
		double min_lat = ring.front().lat, max_lat = min_lat;
		double min_lon = ring.front().lon, max_lon = min_lon;
		for (const auto &point : ring) {
			min_lat = std::min(min_lat, point.lat);
			max_lat = std::max(max_lat, point.lat);
			min_lon = std::min(min_lon, point.lon);
			max_lon = std::max(max_lon, point.lon);
		}
		const auto [lat0, lon0] = grid_cell(min_lat, min_lon);
		const auto [lat1, lon1] = grid_cell(max_lat, max_lon);
		for (auto lat = lat0; lat <= lat1; ++lat)
			for (auto lon = lon0; lon <= lon1; ++lon)
				grid[{lat, lon}].push_back(i);
	}
	std::vector<std::vector<std::vector<GeoPoint>>> covered(outlines.size());
	for (const auto *part : parts) {
		auto ring = geo_ring(*part);
		if (ring_area(ring) <= 0 || ring.empty())
			continue;
		double lat = 0, lon = 0;
		for (const auto &point : ring) {
			lat += point.lat;
			lon += point.lon;
		}
		lat /= ring.size();
		lon /= ring.size();
		const auto candidates = grid.find(grid_cell(lat, lon));
		if (candidates == grid.end())
			continue;
		std::optional<std::size_t> best;
		for (auto index : candidates->second) {
			if (!point_in_ring(lat, lon, outlines[index].ring))
				continue;
			if (osm_parser::part_covers_ground(part->tags))
				covered[index].push_back(ring);
			if (!best || std::pair{outlines[index].area, outlines[index].way->id} <
								 std::pair{outlines[*best].area, outlines[*best].way->id})
				best = index;
		}
		if (best) {
			auto hint = osm_parser::building_style_hint(outlines[*best].way->tags);
			if (hint == osm_parser::StyleHint::None)
				hint = osm_parser::building_style_hint(part->tags);
			out.part_groups[part->id] =
					osm_parser::seed_with_metadata(outlines[*best].way->id, hint,
							osm_parser::building_year_for_parts(outlines[*best].way->tags)
									? osm_parser::building_year_for_parts(
											  outlines[*best].way->tags)
									: osm_parser::building_year_for_parts(part->tags),
							osm_parser::is_housing_type(outlines[*best].way->tags));
		}
	}
	for (std::size_t i = 0; i < outlines.size(); ++i)
		if (parts_cover({outlines[i].ring}, covered[i]))
			out.outline_suppression.emplace("way", outlines[i].way->id);
	// Relations whose boundaries are split over member ways need stitched rings. Also
	// include closed building:part ways: Rust's spatial pass treats both sources alike,
	// excludes courtyard holes, and assigns a way to its smallest containing outline.
	std::vector<RelationFootprint> relation_outlines, relation_parts;
	for (const auto &element : elements) {
		if (!element.is_relation())
			continue;
		const auto &relation = element.as_relation();
		const auto type = relation.tags.get("type");
		if (type != "multipolygon" && type != "building")
			continue;
		const bool part = is_building_part(relation.tags);
		const bool outline = !part && relation.tags.contains("building");
		if (!part && !outline)
			continue;
		auto rings = relation_rings(relation, ways);
		auto holes = outline ? relation_rings(relation, ways, true)
							 : std::vector<std::vector<GeoPoint>>{};
		double area = 0, lat_sum = 0, lon_sum = 0;
		std::size_t count = 0;
		for (const auto &ring : rings) {
			area += ring_area(ring);
			for (const auto &point : ring) {
				lat_sum += point.lat;
				lon_sum += point.lon;
				++count;
			}
		}
		if (area <= 0 || count == 0)
			continue;
		RelationFootprint footprint{relation.id, std::move(rings), std::move(holes), area,
				lat_sum / static_cast<double>(count),
				lon_sum / static_cast<double>(count),
				outline ? osm_parser::seed_with_metadata(RELATION_SEED_BIT | relation.id,
								  osm_parser::building_style_hint(relation.tags),
								  osm_parser::building_year_for_parts(relation.tags),
								  osm_parser::is_housing_type(relation.tags))
						: 0,
				osm_parser::part_covers_ground(relation.tags), std::nullopt,
				part && listed_relation_parts.contains(relation.id)};
		(outline ? relation_outlines : relation_parts).push_back(std::move(footprint));
	}
	for (const auto *way : ordered_ways) {
		if (!is_building_part(way->tags) || buildings::is_underground_building(way->tags))
			continue;
		const auto &refs = way->source_node_refs;
		const bool closed =
				refs.empty() ? way->nodes.size() >= 4 &&
									   way->nodes.front().id == way->nodes.back().id
							 : refs.size() >= 4 && refs.front() == refs.back();
		if (!closed)
			continue;
		auto ring = geo_ring(*way);
		const double area = ring_area(ring);
		if (area <= 0 || ring.empty())
			continue;
		double lat = 0, lon = 0;
		for (const auto &point : ring) {
			lat += point.lat;
			lon += point.lon;
		}
		lat /= ring.size();
		lon /= ring.size();
		relation_parts.push_back({way->id, {std::move(ring)}, {}, area, lat, lon, 0,
				osm_parser::part_covers_ground(way->tags), way->id});
	}
	std::map<GridCell, std::vector<std::size_t>> relation_grid;
	for (std::size_t i = 0; i < relation_outlines.size(); ++i) {
		const auto &outline = relation_outlines[i];
		double min_lat = std::numeric_limits<double>::infinity();
		double min_lon = std::numeric_limits<double>::infinity();
		double max_lat = -std::numeric_limits<double>::infinity();
		double max_lon = -std::numeric_limits<double>::infinity();
		for (const auto &ring : outline.rings)
			for (const auto &point : ring) {
				min_lat = std::min(min_lat, point.lat);
				min_lon = std::min(min_lon, point.lon);
				max_lat = std::max(max_lat, point.lat);
				max_lon = std::max(max_lon, point.lon);
			}
		if (!std::isfinite(min_lat) || !std::isfinite(min_lon) ||
				!std::isfinite(max_lat) || !std::isfinite(max_lon))
			continue;
		const auto [lat0, lon0] = grid_cell(min_lat, min_lon);
		const auto [lat1, lon1] = grid_cell(max_lat, max_lon);
		for (auto lat = lat0; lat <= lat1; ++lat)
			for (auto lon = lon0; lon <= lon1; ++lon)
				relation_grid[{lat, lon}].push_back(i);
	}
	std::vector<std::vector<std::vector<GeoPoint>>> relation_coverage(
			relation_outlines.size());
	for (const auto &part : relation_parts) {
		const auto candidates =
				relation_grid.find(grid_cell(part.center_lat, part.center_lon));
		if (candidates == relation_grid.end())
			continue;
		std::optional<std::size_t> best;
		for (const auto i : candidates->second) {
			const auto &outline = relation_outlines[i];
			if (!std::any_of(outline.rings.begin(), outline.rings.end(),
						[&](const auto &ring) {
							return point_in_ring(part.center_lat, part.center_lon, ring);
						}))
				continue;
			if (part.way && std::any_of(outline.holes.begin(), outline.holes.end(),
									[&](const auto &ring) {
										return point_in_ring(
												part.center_lat, part.center_lon, ring);
									}))
				continue;
			if (part.ground)
				relation_coverage[i].insert(
						relation_coverage[i].end(), part.rings.begin(), part.rings.end());
			if (!best || std::pair{outline.area, outline.id} <
								 std::pair{relation_outlines[*best].area,
										 relation_outlines[*best].id})
				best = i;
		}
		if (best) {
			const auto &outline = relation_outlines[*best];
			if (part.way) {
				out.part_groups.try_emplace(*part.way, outline.seed);
			} else if (!part.listed_part) {
				out.relation_part_groups.try_emplace(part.id, outline.seed);
			}
		}
	}
	for (std::size_t i = 0; i < relation_outlines.size(); ++i)
		if (parts_cover(relation_outlines[i].rings, relation_coverage[i]))
			out.suppressed_relations.insert(relation_outlines[i].id);

	// Rust's osm_parser::suppress_ride_parts runs before ways are clipped into
	// chunk views. Keep that ownership here in the shared prepared data so every
	// chunk sees the same complete attraction and building-part geometry.
	std::vector<const ProcessedWay *> ride_ways;
	for (const auto *way : ordered_ways) {
		if (attractions::replaces_parts(way->tags)) {
			out.outline_suppression.erase({"way", way->id});
			ride_ways.push_back(way);
		}
	}
	// Match Rust's early return: most areas have no rides, so avoid a second scan
	// and a temporary list of every building part in those areas.
	if (!ride_ways.empty()) {
		std::vector<const ProcessedWay *> ride_parts;
		for (const auto *way : ordered_ways)
			if (is_building_part(way->tags) && !attractions::claims(way->tags))
				ride_parts.push_back(way);
		// Rust returns when the area has no candidate parts, before copying any
		// ride rings into geographic outlines. Keep that cheap path for areas with
		// attractions but no buildings.
		if (!ride_parts.empty()) {
			std::vector<std::vector<GeoPoint>> ride_outlines;
			ride_outlines.reserve(ride_ways.size());
			for (const auto *way : ride_ways) {
				auto ring = geo_ring(*way);
				if (ring.size() >= 4)
					ride_outlines.push_back(std::move(ring));
			}
			for (const auto *way : ride_parts) {
				const auto ring = geo_ring(*way);
				if (ring.empty())
					continue;
				double latitude = 0.0, longitude = 0.0;
				for (const auto &point : ring) {
					latitude += point.lat;
					longitude += point.lon;
				}
				latitude /= static_cast<double>(ring.size());
				longitude /= static_cast<double>(ring.size());
				for (const auto &outline : ride_outlines)
					if (point_in_ring(latitude, longitude, outline)) {
						out.outline_suppression.emplace("way", way->id);
						break;
					}
			}
		}
	}

	// Port Rust's PartInheritance pass: relation tags, relation outlines, and
	// multipolygon owners all contribute to the group's building identity,
	// fabric, facade material and colour before feature-specific processing.
	static constexpr std::array<std::string_view, 9> identity_keys{"building", "amenity",
			"historic", "castle_type", "heritage", "wikidata", "tourism", "ruins",
			"abandoned"};
	static constexpr std::array<std::string_view, 10> fabric_keys{"roof:colour",
			"roof:material", "building:architecture", "architecture", "building:use",
			"ruins:building", "abandoned:building", "disused:building",
			"construction:building", "construction"};
	static constexpr std::array<std::string_view, 2> colour_keys{
			"building:colour", "colour"};
	static constexpr std::array<std::string_view, 4> material_keys{"building:material",
			"building:facade:material", "facade:material", "building:cladding"};
	static constexpr std::array<std::string_view, 3> glass_keys{
			"building:material", "building:facade:material", "facade:material"};
	const auto normalized = [](std::string value) {
		std::string result;
		for (unsigned char c : value)
			if (!std::isspace(c) && c != '_' && c != '-')
				result.push_back(static_cast<char>(std::tolower(c)));
		return result;
	};
	const auto tag_value = [](const tags_t &tags,
								   std::string_view key) -> const std::string * {
		const auto it = tags.find(std::string(key));
		return it != tags.end() &&
							   !std::all_of(it->second.begin(), it->second.end(),
									   [](unsigned char c) { return std::isspace(c); })
					   ? &it->second
					   : nullptr;
	};
	const auto any_key = [](const tags_t &tags, auto keys) {
		return std::any_of(keys.begin(), keys.end(),
				[&](std::string_view key) { return tags.contains(std::string(key)); });
	};
	const auto any_nonempty = [&](const tags_t &tags, auto keys) {
		return std::any_of(keys.begin(), keys.end(),
				[&](std::string_view key) { return tag_value(tags, key) != nullptr; });
	};
	std::unordered_set<std::uint64_t> groups;
	for (const auto &[_, seed] : out.part_groups)
		groups.insert(osm_parser::group_key(seed));
	for (const auto &[_, seed] : out.relation_part_groups)
		groups.insert(osm_parser::group_key(seed));
	std::unordered_map<std::uint64_t, std::vector<const tags_t *>> sources;
	std::unordered_map<std::uint64_t, const tags_t *> multipolygons;
	std::unordered_map<std::uint64_t, const tags_t *> ring_owners;
	for (const auto *relation : relations) {
		if (!tag_is(relation->tags, "type", "multipolygon") ||
				!relation->tags.contains("building"))
			continue;
		multipolygons.emplace(relation->id, &relation->tags);
		const auto add_owner = [&](const ProcessedMemberRef &member) {
			const auto role = normalized_role(member.role);
			if (member.type == "way" && (role == "outline" || role == "outer"))
				ring_owners.try_emplace(member.id, &relation->tags);
		};
		for (const auto &member : relation->source_members)
			add_owner(member);
		if (relation->source_members.empty())
			for (const auto &member : relation->members)
				if (member.role == ProcessedMemberRole::Outer && member.way)
					ring_owners.try_emplace(member.way->id, &relation->tags);
	}
	std::unordered_map<std::uint64_t, std::vector<std::uint64_t>> outline_groups;
	std::vector<std::pair<std::uint64_t, std::uint64_t>> ordered_outlines;
	for (const auto *relation : relations) {
		const auto group = osm_parser::group_key(RELATION_SEED_BIT | relation->id);
		if (!groups.contains(group))
			continue;
		sources[group].push_back(&relation->tags);
		for (const auto &member : relation->source_members) {
			const auto role = normalized_role(member.role);
			if (role != "outline" && role != "outer")
				continue;
			if (member.type == "way") {
				outline_groups[member.id].push_back(group);
				ordered_outlines.emplace_back(group, member.id);
			} else if (member.type == "relation") {
				if (const auto owner = multipolygons.find(member.id);
						owner != multipolygons.end())
					sources[group].push_back(owner->second);
			}
		}
		if (relation->source_members.empty())
			for (const auto &member : relation->members)
				if (member.role == ProcessedMemberRole::Outer && member.way) {
					outline_groups[member.way->id].push_back(group);
					ordered_outlines.emplace_back(group, member.way->id);
				}
	}
	for (const auto *way : ordered_ways) {
		if (groups.contains(osm_parser::group_key(way->id)))
			sources[osm_parser::group_key(way->id)].push_back(&way->tags);
		if (const auto found = outline_groups.find(way->id);
				found != outline_groups.end())
			for (const auto group : found->second)
				sources[group].push_back(&way->tags);
	}
	for (const auto &[group, way_id] : ordered_outlines)
		if (const auto owner = ring_owners.find(way_id); owner != ring_owners.end())
			sources[group].push_back(owner->second);

	const auto inherited_for = [&](const std::vector<const tags_t *> &sets) {
		// Build the exact additions/overrides Rust's Inherited::apply makes for a
		// particular part. The caller applies them over that part's own tags.
		tags_t delta;
		const auto first = [&](std::string_view key) -> const std::string * {
			for (const auto *set : sets)
				if (const auto *value = tag_value(*set, key))
					return value;
			return nullptr;
		};
		const std::string *kind = nullptr;
		for (const auto *set : sets) {
			if (const auto *value = tag_value(*set, "building")) {
				const auto v = normalized(*value);
				if (v != "yes" && v != "no") {
					kind = value;
					break;
				}
			}
		}
		for (const auto key : identity_keys) {
			const auto *value = key == "building" ? kind : first(key);
			if (value)
				delta.emplace("arnis:outline:" + std::string(key), *value);
		}
		if (kind && (*kind == "church" || *kind == "cathedral" || *kind == "chapel")) {
			for (const auto *set : sets) {
				const auto height =
						mapillary::geodesy::parse_length_m(set->get("height"));
				const auto rise =
						mapillary::geodesy::parse_length_m(set->get("roof:height"));
				if (height && rise && std::isfinite(*height) &&
						std::abs(*height) <= 1000.0 && *rise > 0.0 && *rise <= 1000.0 &&
						*height - *rise > 0.0) {
					std::ostringstream eaves;
					eaves.precision(12);
					eaves << (*height - *rise);
					delta.emplace("arnis:outline:nave_eaves", eaves.str());
					break;
				}
			}
		}
		for (const auto key : fabric_keys)
			if (const auto *value = first(key))
				delta.emplace(std::string(key), *value);

		const tags_t *material_set = nullptr;
		for (const auto *set : sets)
			if (any_nonempty(*set, material_keys)) {
				material_set = set;
				break;
			}
		bool glass = false;
		if (material_set) {
			for (const auto key : glass_keys)
				if (const auto *value = tag_value(*material_set, key)) {
					const auto v = normalized(*value);
					glass = v == "glass" || v == "mirror";
					break;
				}
		}
		if (material_set && !glass)
			for (const auto key : material_keys)
				if (const auto *value = tag_value(*material_set, key))
					delta.emplace(std::string(key), *value);
		const tags_t *colour_set = nullptr;
		for (const auto *set : sets)
			if (any_nonempty(*set, colour_keys) ||
					(set->contains("building:facade:colour") &&
							!set->contains("colour"))) {
				colour_set = set;
				break;
			}
		if (colour_set) {
			for (const auto key : colour_keys)
				if (const auto *value = tag_value(*colour_set, key))
					delta.emplace(std::string(key), *value);
			if (!delta.contains("building:colour") && !colour_set->contains("colour"))
				if (const auto *value = tag_value(*colour_set, "building:facade:colour"))
					delta.emplace("building:colour", *value);
		}
		return std::pair{std::move(delta), glass};
	};
	std::unordered_map<std::uint64_t, tags_t> inherited_by_group;
	std::unordered_map<std::uint64_t, bool> glass_by_group;
	for (auto &[group, source_sets] : sources) {
		if (source_sets.empty())
			continue;
		auto [tags, glass] = inherited_for(source_sets);
		inherited_by_group.emplace(group, std::move(tags));
		glass_by_group.emplace(group, glass);
	}
	const auto material_signature = [&](const tags_t &tags) {
		for (const auto key : material_keys)
			if (const auto *value = tag_value(tags, key))
				return normalized(*value);
		return std::string{};
	};
	const auto apply_inherited = [&](std::uint64_t seed, tags_t &tags) {
		const auto group = osm_parser::group_key(seed);
		const auto found = inherited_by_group.find(group);
		if (found == inherited_by_group.end())
			return;
		const auto &inherited = found->second;
		const auto inherited_kind = inherited.find("arnis:outline:building");
		const auto part_kind = normalized(tags.get("building:part"));
		if (part_kind == "yes" && inherited_kind != inherited.end()) {
			const auto v = normalized(inherited_kind->second);
			static const std::unordered_set<std::string> not_handed_down{
					"stadium", "grandstand", "bleachers", "tribune", "roof"};
			if (!not_handed_down.contains(v)) {
				tags.insert_or_assign("building:part", inherited_kind->second);
				tags.insert_or_assign("arnis:part_kind_taken", "yes");
			}
		}
		const bool own_material = any_key(tags, material_keys);
		if (!any_key(tags, colour_keys)) {
			bool takes_colour = false;
			if (glass_by_group[group]) {
				for (const auto key : glass_keys)
					if (const auto *value = tag_value(tags, key)) {
						const auto v = normalized(*value);
						takes_colour = v == "glass" || v == "mirror";
						break;
					}
			} else {
				takes_colour = !own_material ||
							   material_signature(tags) == material_signature(inherited);
			}
			if (takes_colour)
				for (const auto key : colour_keys)
					if (const auto *value = tag_value(inherited, key))
						tags.try_emplace(std::string(key), *value);
		}
		if (!own_material)
			for (const auto key : material_keys)
				if (const auto *value = tag_value(inherited, key))
					tags.try_emplace(std::string(key), *value);
		const bool own_roof =
				tags.contains("roof:colour") || tags.contains("roof:material");
		for (const auto &[key, value] : inherited) {
			if (key.rfind("arnis:outline:", 0) == 0)
				tags.try_emplace(key, value);
			else if (key == "roof:colour" || key == "roof:material") {
				if (!own_roof)
					tags.try_emplace(key, value);
			} else if (key != "building" && key != "building:material" &&
					   key != "building:facade:material" && key != "facade:material" &&
					   key != "building:cladding" && key != "building:colour" &&
					   key != "colour")
				tags.try_emplace(key, value);
		}
	};
	for (const auto *way : ordered_ways) {
		const auto seed = out.part_groups.find(way->id);
		if (seed == out.part_groups.end())
			continue;
		auto tags = way->tags;
		apply_inherited(seed->second, tags);
		for (const auto &[key, value] : tags)
			if (const auto found = way->tags.find(key);
					found == way->tags.end() || found->second != value)
				out.inherited_way_tags[way->id].emplace(key, value);
	}
	for (const auto *relation : relations) {
		const auto seed = out.relation_part_groups.find(relation->id);
		if (seed == out.relation_part_groups.end())
			continue;
		auto tags = relation->tags;
		apply_inherited(seed->second, tags);
		for (const auto &[key, value] : tags)
			if (const auto found = relation->tags.find(key);
					found == relation->tags.end() || found->second != value)
				out.inherited_relation_tags[relation->id].emplace(key, value);
	}
	out.inherited_facade_tags = out.inherited_way_tags;

	return out;
}

void apply_part_inheritance(
		std::vector<ProcessedElement> &elements, const PreparedBuildingData &prepared)
{
	for (auto &element : elements) {
		const tags_t *inherited = nullptr;
		if (element.is_way()) {
			const auto found = prepared.inherited_way_tags.find(element.as_way().id);
			if (found != prepared.inherited_way_tags.end())
				inherited = &found->second;
		} else if (element.is_relation()) {
			const auto found =
					prepared.inherited_relation_tags.find(element.as_relation().id);
			if (found != prepared.inherited_relation_tags.end())
				inherited = &found->second;
		}
		if (!element.is_way() && !element.is_relation())
			continue;
		auto &tags =
				element.is_way() ? element.as_way().tags : element.as_relation().tags;
		const bool building_element =
				tags.contains("building") || tags.contains("building:part") ||
				(element.is_relation() && tags.get("type") == "building");
		if (building_element && !tags.contains("building:colour") &&
				!tags.contains("colour")) {
			if (const auto found = tags.find("building:facade:colour");
					found != tags.end()) {
				tags.emplace("building:colour", found->second);
				tags.erase(found);
			}
		}
		if (!inherited)
			continue;
		for (const auto &[key, value] : *inherited)
			tags.insert_or_assign(key, value);
	}
}

void lower_outlines_under_parts(
		std::vector<ProcessedElement> &elements, const PreparedBuildingData &prepared)
{
	constexpr double PODIUM_PART_SHARE = 0.25;
	constexpr double MINOR_PART_SHARE = 0.05;
	constexpr double PART_FIT = 1.25;
	constexpr std::string_view PARTS_TOP_TAG = "arnis:parts_top";
	if (prepared.part_groups.empty())
		return;

	std::vector<ProcessedWay *> ordered_ways;
	std::unordered_set<std::uint64_t> seen_way_ids;
	std::vector<ProcessedRelation *> building_relations;
	for (auto &element : elements) {
		if (element.is_way()) {
			auto *way = &std::get<ProcessedWay>(static_cast<variant_t &>(element));
			if (seen_way_ids.insert(way->id).second)
				ordered_ways.push_back(way);
		} else if (element.is_relation() &&
				   tag_is(element.as_relation().tags, "type", "building")) {
			building_relations.push_back(
					&std::get<ProcessedRelation>(static_cast<variant_t &>(element)));
		}
	}
	const auto closed = [](const ProcessedWay &way) {
		const auto &refs = way.source_node_refs;
		return !refs.empty() ? refs.size() >= 4 && refs.front() == refs.back()
							 : way.nodes.size() >= 4 &&
									   way.nodes.front().id == way.nodes.back().id;
	};
	struct Outline
	{
		ProcessedWay *way;
		std::vector<GeoPoint> ring;
		double area;
	};
	std::vector<Outline> outlines;
	std::unordered_map<std::uint64_t, std::vector<std::size_t>> by_group;
	std::unordered_map<std::uint64_t, std::size_t> by_id;
	for (auto *way : ordered_ways) {
		if ((way->id & overture::OVERTURE_ID_HIGH_BIT) != 0 || !closed(*way) ||
				buildings::is_underground_building(way->tags) ||
				!way->tags.contains("building") || way->tags.get("building") == "no" ||
				prepared.outline_suppression.contains({"way", way->id}))
			continue;
		auto ring = geo_ring(*way);
		const auto area = ring_area(ring);
		if (area <= 0.0)
			continue;
		const auto index = outlines.size();
		outlines.push_back({way, std::move(ring), area});
		by_group[osm_parser::group_key(way->id)].push_back(index);
		by_id.emplace(way->id, index);
	}
	if (outlines.empty())
		return;
	for (const auto *relation : building_relations) {
		const auto group = osm_parser::group_key(RELATION_SEED_BIT | relation->id);
		const auto add = [&](std::uint64_t id) {
			if (const auto found = by_id.find(id); found != by_id.end())
				by_group[group].push_back(found->second);
		};
		if (!relation->source_members.empty()) {
			for (const auto &member : relation->source_members)
				if (member.type == "way" &&
						(normalized_role(member.role) == "outer" ||
								normalized_role(member.role) == "outline"))
					add(member.id);
		} else {
			for (const auto &member : relation->members)
				if (member.role == ProcessedMemberRole::Outer && member.way)
					add(member.way->id);
		}
	}

	const auto number = [](const tags_t &tags,
								std::string_view key) -> std::optional<double> {
		const auto found = tags.find(std::string(key));
		if (found == tags.end())
			return std::nullopt;
		const auto [first, last] =
				mapillary::geodesy::trim_rust_whitespace(found->second);
		if (first == last)
			return std::nullopt;
		return strict_parse::f64(
				std::string_view(found->second).substr(first, last - first));
	};
	const auto storey_height = [](const tags_t &tags) {
		return osm_parser::is_housing_type(tags) ? 3.0 : 4.0;
	};
	const auto storeys_to_metres = [](double storeys, double storey) {
		return storeys * storey + 2.0;
	};
	const auto mapped_top = [&](const tags_t &tags,
									double storey) -> std::optional<double> {
		auto top = mapillary::geodesy::parse_length_m(tags.get("height"));
		if (!top)
			if (const auto levels = number(tags, "building:levels"))
				top = storeys_to_metres(*levels, storey);
		if (!top || !std::isfinite(*top) || *top <= 0.0)
			return std::nullopt;
		return top;
	};
	const auto format_metres = [](double value) {
		std::ostringstream stream;
		stream << std::fixed << std::setprecision(1) << value;
		return stream.str();
	};
	struct Part
	{
		std::vector<GeoPoint> ring;
		double area;
		std::optional<double> top;
		double base;
	};
	std::unordered_map<std::size_t, std::vector<Part>> parts_by_outline;
	for (auto *way : ordered_ways) {
		if ((way->id & overture::OVERTURE_ID_HIGH_BIT) != 0 ||
				!is_building_part(way->tags) || !closed(*way) ||
				buildings::is_underground_building(way->tags))
			continue;
		const auto group = prepared.part_groups.find(way->id);
		if (group == prepared.part_groups.end())
			continue;
		const auto candidates = by_group.find(osm_parser::group_key(group->second));
		if (candidates == by_group.end() || candidates->second.empty())
			continue;
		if (osm_parser::open_roof_part(way->tags))
			continue;
		auto ring = geo_ring(*way);
		const auto area = ring_area(ring);
		if (area <= 0.0 || ring.empty())
			continue;
		double lat = 0.0, lon = 0.0;
		for (const auto &point : ring) {
			lat += point.lat;
			lon += point.lon;
		}
		lat /= static_cast<double>(ring.size());
		lon /= static_cast<double>(ring.size());
		std::optional<std::size_t> best;
		for (const auto index : candidates->second) {
			if (candidates->second.size() != 1 &&
					!point_in_ring(lat, lon, outlines[index].ring))
				continue;
			if (!best || outlines[index].area < outlines[*best].area)
				best = index;
		}
		if (!best)
			continue;
		const auto &outline = *outlines[*best].way;
		const double storey = storey_height(outline.tags);
		auto base = mapillary::geodesy::parse_length_m(way->tags.get("min_height"));
		if (!base)
			if (const auto level = mapillary::geodesy::parse_length_m(
						way->tags.get("building:min_level"));
					level && *level > 0.0)
				base = storeys_to_metres(*level, storey);
		if (!base || !std::isfinite(*base) || *base <= 0.0)
			base = 0.0;
		parts_by_outline[*best].push_back(
				{std::move(ring), area, mapped_top(way->tags, storey), *base});
	}

	for (auto &[index, parts] : parts_by_outline) {
		auto &outline = *outlines[index].way;
		const double area = outlines[index].area;
		const double storey = storey_height(outline.tags);
		const auto own_top = mapped_top(outline.tags, storey);
		const auto share = [&](const Part &part) { return part.area / area; };
		const auto on_it = [&](const Part &part) {
			return part.base > 0.0 && share(part) <= PART_FIT;
		};
		std::optional<double> podium;
		std::vector<std::vector<GeoPoint>> raised;
		for (const auto &part : parts) {
			if (!on_it(part))
				continue;
			raised.push_back(part.ring);
			if (share(part) >= PODIUM_PART_SHARE && (!podium || part.base < *podium))
				podium = part.base;
		}
		if (podium && parts_cover({outlines[index].ring}, raised) &&
				(!own_top || *own_top > *podium)) {
			for (const auto *key :
					{"building:levels", "roof:height", "roof:levels", "roof:angle"})
				outline.tags.erase(key);
			outline.tags["height"] = format_metres(*podium);
			outline.tags["roof:shape"] = "flat";
			outline.tags.erase(std::string(PARTS_TOP_TAG));
			continue;
		}
		std::optional<double> parts_top;
		for (const auto &part : parts)
			if (share(part) >= MINOR_PART_SHARE && part.top &&
					(!parts_top || *part.top > *parts_top))
				parts_top = part.top;
		if (!own_top && parts_top)
			outline.tags[std::string(PARTS_TOP_TAG)] = format_metres(*parts_top);
	}
}
} // namespace arnis
