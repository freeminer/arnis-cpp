#pragma once

#include "../osm_parser.h"
#include "../strict_parse.h"
#include "raceways.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <utility>
#include <vector>
#include <string_view>
#include <string>

namespace arnis::element_processing
{

enum class RelationArea
{
	Building,
	Pool,
	Parking,
	Water,
	Golf,
	Leisure,
	Grounds,
	Natural,
	Landuse,
	ManMade,
};

inline bool landuse_paints_ground(const tags_t &tags)
{
	const auto it = tags.find("landuse");
	return it == tags.end() ||
		   (it->second != "residential" && it->second != "commercial" &&
				   it->second != "education" && it->second != "religious");
}

inline bool parking_lot_surface(const tags_t &tags)
{
	if (tags.get("amenity") != "parking" || tags.contains("building"))
		return false;
	const auto parking = tags.get("parking");
	if (parking == "underground" || parking == "multi-storey" || parking == "rooftop")
		return false;
	const auto location = tags.get("location");
	if (location == "underground" || location == "roof" || location == "rooftop")
		return false;
	for (const auto key : {"layer", "level"}) {
		const auto value = tags.get(key);
		if (value.empty())
			continue;
		if (strict_parse::i32(value).value_or(0) < 0)
			return false;
	}
	return true;
}

inline std::optional<RelationArea> relation_area(const tags_t &tags)
{
	if (tags.contains("building") || tags.contains("building:part") ||
			(tags.contains("type") && tags.at("type") == "building"))
		return RelationArea::Building;
	if (tags.get("leisure") == "swimming_pool")
		return RelationArea::Pool;
	if (tags.contains("water") ||
			(tags.contains("natural") &&
					(tags.at("natural") == "water" || tags.at("natural") == "bay")))
		return RelationArea::Water;
	if (tags.contains("golf") &&
			(tags.at("golf") == "green" || tags.at("golf") == "fairway" ||
					tags.at("golf") == "tee" || tags.at("golf") == "rough" ||
					tags.at("golf") == "bunker" || tags.at("golf") == "driving_range") &&
			!tags.contains("building") && !tags.contains("building:part") &&
			!tags.contains("highway") && !tags.contains("water") &&
			tags.get("natural") != "water" && tags.get("natural") != "wetland")
		return RelationArea::Golf;
	const auto tourism = tags.get("tourism");
	if (tourism == "camp_site" || tourism == "caravan_site" ||
			(!tags.contains("landuse") && (tags.get("amenity") == "grave_yard" ||
												  tags.get("cemetery") == "sector")))
		return RelationArea::Grounds;
	if (tags.contains("natural"))
		return RelationArea::Natural;
	if (tags.contains("landuse"))
		return RelationArea::Landuse;
	if (tags.get("leisure") == "park")
		return RelationArea::Leisure;
	if (tags.get("leisure") == "track" && raceways::track_area_block(tags))
		return RelationArea::Leisure;
	if (tags.contains("man_made"))
		return RelationArea::ManMade;
	if (parking_lot_surface(tags))
		return RelationArea::Parking;
	return std::nullopt;
}

inline bool relation_area_fills_members(RelationArea area, const tags_t &tags)
{
	switch (area) {
	case RelationArea::Natural:
	case RelationArea::Pool:
	case RelationArea::Golf:
	case RelationArea::Leisure:
	case RelationArea::Grounds:
	case RelationArea::Parking:
		return true;
	case RelationArea::Landuse:
		return landuse_paints_ground(tags);
	case RelationArea::ManMade:
		return tags.contains("man_made") &&
			   (tags.at("man_made") == "pier" || tags.at("man_made") == "breakwater" ||
					   tags.at("man_made") == "groyne");
	case RelationArea::Building:
	case RelationArea::Water:
		return false;
	}
	return false;
}

// Whether the relation is rendered as an area, either by water processing or by
// painting its outer members. Keep this alongside Rust's RelationArea::draws_area
// so parser suppression and generation agree on which multipolygons own their rings.
inline bool relation_area_draws_area(RelationArea area, const tags_t &tags)
{
	return area == RelationArea::Water || relation_area_fills_members(area, tags);
}

using RingGroup = std::pair<std::vector<std::size_t>, std::vector<std::size_t>>;

namespace detail
{
using RingBounds = std::array<std::int32_t, 4>; // min x, min z, max x, max z

template <typename Ring, typename XZ>
inline std::optional<RingBounds> ring_bounds(const Ring &ring, const XZ &xz)
{
	if (ring.empty())
		return std::nullopt;
	const auto [first_x, first_z] = xz(ring.front());
	RingBounds out{first_x, first_z, first_x, first_z};
	for (const auto &point : ring) {
		const auto [x, z] = xz(point);
		out[0] = std::min(out[0], x);
		out[1] = std::min(out[1], z);
		out[2] = std::max(out[2], x);
		out[3] = std::max(out[3], z);
	}
	return out;
}

template <typename Ring>
inline std::optional<RingBounds> ring_bounds(const Ring &ring)
{
	return ring_bounds(ring, [](const auto &point) {
		return std::pair<std::int32_t, std::int32_t>{point.x, point.z};
	});
}

template <typename Ring, typename Around, typename XZ>
inline bool vertices_inside(const Ring &ring, const RingBounds &ring_bounds,
		const Around &around, const RingBounds &around_bounds, const XZ &xz)
{
	if (around.size() < 3 ||
			std::int64_t(ring_bounds[0]) < std::int64_t(around_bounds[0]) - 1 ||
			std::int64_t(ring_bounds[1]) < std::int64_t(around_bounds[1]) - 1 ||
			std::int64_t(ring_bounds[2]) > std::int64_t(around_bounds[2]) + 1 ||
			std::int64_t(ring_bounds[3]) > std::int64_t(around_bounds[3]) + 1)
		return false;
	std::size_t inside = 0, outside = 0;
	for (const auto &point : ring) {
		const auto [point_x, point_z] = xz(point);
		bool hit = false;
		bool on_edge = false;
		for (std::size_t i = 0, j = around.size() - 1; i < around.size(); j = i++) {
			const auto &a = around[j];
			const auto &b = around[i];
			const auto [ax, az] = xz(a);
			const auto [bx, bz] = xz(b);
			// Widen before subtraction as well as multiplication. World coordinates
			// may exceed the safe range for a 32-bit cross product.
			const std::int64_t cross =
					(std::int64_t(bx) - ax) * (std::int64_t(point_z) - az) -
					(std::int64_t(bz) - az) * (std::int64_t(point_x) - ax);
			if (cross == 0 && point_x >= std::min(ax, bx) &&
					point_x <= std::max(ax, bx) && point_z >= std::min(az, bz) &&
					point_z <= std::max(az, bz)) {
				on_edge = true;
				break;
			}
			if ((az > point_z) != (bz > point_z) &&
					double(point_x) < (double(bx) - ax) * (double(point_z) - az) /
													  (double(bz) - az) +
											  ax)
				hit = !hit;
		}
		if (!on_edge) {
			if (hit)
				++inside;
			else
				++outside;
		}
	}
	return inside > outside;
}

template <typename Ring, typename Around>
inline bool vertices_inside(const Ring &ring, const RingBounds &ring_bounds,
		const Around &around, const RingBounds &around_bounds)
{
	return vertices_inside(
			ring, ring_bounds, around, around_bounds, [](const auto &point) {
				return std::pair<std::int32_t, std::int32_t>{point.x, point.z};
			});
}
} // namespace detail

template <typename Ring, typename Around, typename XZ>
inline bool mostly_inside(const Ring &ring, const Around &around, const XZ &xz)
{
	const auto ring_bounds = detail::ring_bounds(ring, xz);
	const auto around_bounds = detail::ring_bounds(around, xz);
	return ring_bounds && around_bounds &&
		   detail::vertices_inside(ring, *ring_bounds, around, *around_bounds, xz);
}

template <typename Ring, typename Around>
inline bool mostly_inside(const Ring &ring, const Around &around)
{
	return mostly_inside(ring, around, [](const auto &point) {
		return std::pair<std::int32_t, std::int32_t>{point.x, point.z};
	});
}

// Public concrete overload for parser and test callers. Keeping this explicit
// avoids relying on template lookup through aggregate/header include order.
inline bool mostly_inside(
		const std::vector<ProcessedNode> &ring, const std::vector<ProcessedNode> &around)
{
	return mostly_inside(ring, around, [](const ProcessedNode &point) {
		return std::pair<std::int32_t, std::int32_t>{point.x, point.z};
	});
}

// Assign each inner ring only to the outer ring(s) it cuts. This preserves islands
// nested inside holes instead of subtracting a lake's hole from the island itself.
template <typename OuterRing, typename InnerRing>
inline std::vector<RingGroup> hole_groups(
		const std::vector<OuterRing> &outers, const std::vector<InnerRing> &inners)
{
	std::vector<std::optional<detail::RingBounds>> inner_bounds;
	inner_bounds.reserve(inners.size());
	for (const auto &inner : inners)
		inner_bounds.push_back(detail::ring_bounds(inner));
	std::vector<RingGroup> groups;
	for (std::size_t o = 0; o < outers.size(); ++o) {
		const auto outer_bounds = detail::ring_bounds(outers[o]);
		std::vector<std::size_t> cutting;
		for (std::size_t i = 0; i < inners.size(); ++i) {
			const auto &inner_bound = inner_bounds[i];
			if (!outer_bounds || !inner_bound ||
					!detail::vertices_inside(
							outers[o], *outer_bounds, inners[i], *inner_bound))
				cutting.push_back(i);
		}
		auto found = std::find_if(groups.begin(), groups.end(),
				[&](const auto &group) { return group.second == cutting; });
		if (found == groups.end())
			groups.emplace_back(std::vector<std::size_t>{o}, std::move(cutting));
		else
			found->first.push_back(o);
	}
	return groups;
}

template <typename OuterRing, typename InnerRing>
inline std::vector<std::vector<std::size_t>> holes_by_outer(
		const std::vector<OuterRing> &outers, const std::vector<InnerRing> &inners)
{
	std::vector<std::vector<std::size_t>> result(outers.size());
	for (auto &group : hole_groups(outers, inners))
		for (const auto outer : group.first)
			result[outer] = group.second;
	return result;
}

} // namespace arnis::element_processing
