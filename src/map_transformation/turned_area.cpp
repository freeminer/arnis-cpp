#include "turned_area.h"

#include "../clipping.h"
#include "../coordinate_system/transformation.h"
#include "../element_processing/fm_pistes.h"
#include "../fm_xz_bbox_shape.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace arnis::map_transformation::turned_area
{
namespace
{
constexpr double MARGIN_BLOCKS = 3.0;

int centred_start(int lo, int hi, int length)
{
	return static_cast<int>(
			std::llround((static_cast<double>(lo) + hi - (length - 1)) / 2.0));
}

bool element_touches(const ProcessedElement &element, const cartesian::XZBBox &area)
{
	int min_x = std::numeric_limits<int>::max();
	int min_z = std::numeric_limits<int>::max();
	int max_x = std::numeric_limits<int>::min();
	int max_z = std::numeric_limits<int>::min();
	bool found = false;
	auto add = [&](const ProcessedNode &node) {
		found = true;
		min_x = std::min(min_x, node.x);
		min_z = std::min(min_z, node.z);
		max_x = std::max(max_x, node.x);
		max_z = std::max(max_z, node.z);
	};
	if (element.is_node()) {
		add(element.as_node());
	} else if (element.is_way()) {
		for (const auto &node : element.as_way().nodes)
			add(node);
	} else {
		for (const auto &member : element.as_relation().members)
			if (member.way)
				for (const auto &node : member.way->nodes)
					add(node);
	}
	return found && area.touches_rect(min_x, min_z, max_x, max_z);
}
} // namespace

std::optional<TurnedArea> TurnedArea::create(const geographic::LLBBox &selection,
		double requested_angle, const projection::ProjectionSpec &spec,
		std::string *error)
{
	auto fail = [&](const char *message) -> std::optional<TurnedArea> {
		if (error)
			*error = message;
		return std::nullopt;
	};
	if (!std::isfinite(requested_angle))
		return fail("the turn angle is not finite");
	const double angle = std::clamp(requested_angle, -90.0, 90.0);
	try {
		const auto [transformer, frame] = spec.transformer(selection);
		const auto w64 = std::int64_t(frame.max().x) - frame.min().x + 1;
		const auto h64 = std::int64_t(frame.max().z) - frame.min().z + 1;
		if (w64 < 2 || h64 < 2 || w64 > std::numeric_limits<int>::max() ||
				h64 > std::numeric_limits<int>::max())
			return fail("the selection is too small to turn");
		const auto w = static_cast<int>(w64);
		const auto h = static_cast<int>(h64);
		const std::pair<int, int> size =
				std::abs(angle) > 45.0 ? std::pair{h, w} : std::pair{w, h};
		const auto centre =
				geographic::LLPoint((selection.min().lat() + selection.max().lat()) / 2.0,
						(selection.min().lng() + selection.max().lng()) / 2.0);
		const auto [cx, cz] = transformer.transform_point_f64(centre);
		const double radians = angle * std::numbers::pi / 180.0;
		const double s = std::sin(radians), c = std::cos(radians);
		const double hw = size.first / 2.0, hh = size.second / 2.0;
		auto back = [&](double dx, double dz) {
			return transformer.untransform_point_f64(
					cx + dx * c + dz * s, cz - dx * s + dz * c);
		};
		std::array<geographic::LLPoint, 4> corners{
				back(-hw, -hh), back(hw, -hh), back(hw, hh), back(-hw, hh)};
		const double reach_x = hw * std::abs(c) + hh * std::abs(s) + MARGIN_BLOCKS;
		const double reach_z = hw * std::abs(s) + hh * std::abs(c) + MARGIN_BLOCKS;
		const auto nw = transformer.untransform_point_f64(cx - reach_x, cz - reach_z);
		const auto se = transformer.untransform_point_f64(cx + reach_x, cz + reach_z);
		TurnedArea result{angle, size,
				geographic::LLBBox(se.lat(), nw.lng(), nw.lat(), se.lng()),
				std::move(corners)};
		if (error)
			error->clear();
		return result;
	} catch (const std::exception &e) {
		if (error)
			*error = e.what();
		return std::nullopt;
	}
}

std::optional<cartesian::XZBBoxRect> TurnedArea::world_rect(
		const cartesian::XZBBox &frame, std::string *error) const
{
	try {
		const int x = centred_start(frame.min_x(), frame.max_x(), size.first);
		const int z = centred_start(frame.min_z(), frame.max_z(), size.second);
		if (std::int64_t(x) + size.first - 1 > std::numeric_limits<int>::max() ||
				std::int64_t(z) + size.second - 1 > std::numeric_limits<int>::max()) {
			if (error)
				*error = "turned world bounds overflow the coordinate range";
			return std::nullopt;
		}
		if (error)
			error->clear();
		return cartesian::XZBBoxRect({x, z}, {x + size.first - 1, z + size.second - 1});
	} catch (const std::exception &e) {
		if (error)
			*error = e.what();
		return std::nullopt;
	}
}

std::optional<cartesian::XZBBox> TurnedArea::outline(
		const cartesian::XZBBox &frame, std::string *error) const
{
	const auto rect = world_rect(frame, error);
	if (!rect)
		return std::nullopt;
	const double cx = (static_cast<double>(frame.min_x()) + frame.max_x()) / 2.0;
	const double cz = (static_cast<double>(frame.min_z()) + frame.max_z()) / 2.0;
	const double radians = angle * std::numbers::pi / 180.0;
	const double s = std::sin(radians), c = std::cos(radians);
	auto back = [&](double x, double z) {
		const double dx = x - 0.5 - cx, dz = z - 0.5 - cz;
		return XZBBoxShape::Point{cx + dx * c + dz * s + 0.5, cz - dx * s + dz * c + 0.5};
	};
	const double x0 = rect->min().x, z0 = rect->min().z;
	const double x1 = static_cast<double>(rect->max().x) + 1.0;
	const double z1 = static_cast<double>(rect->max().z) + 1.0;
	XZBBoxShape::Ring ring{
			back(x0, z0), back(x1, z0), back(x1, z1), back(x0, z1), back(x0, z0)};
	XZBBoxShape::Polygons polygons{{std::move(ring)}};
	auto shape = XZBBoxShape::create(frame.bounding_rect(), std::move(polygons), error);
	if (!shape)
		return std::nullopt;
	if (error)
		error->clear();
	return frame.with_outline(std::make_shared<const XZBBoxShape>(std::move(*shape)));
}

void keep_inside(std::vector<ProcessedElement> &elements, const cartesian::XZBBox &area)
{
	std::erase_if(elements, [&](const ProcessedElement &element) {
		return !element_touches(element, area);
	});
}

std::vector<ProcessedElement> clip_to_world(
		const std::vector<ProcessedElement> &elements, const cartesian::XZBBox &world)
{
	::XZBBox bounds(world.min_x(), world.min_z(), world.max_x(), world.max_z());
	auto inside = [&](const ProcessedNode &node) {
		return world.contains(cartesian::XZPoint{node.x, node.z});
	};
	auto keeps_members_whole = [](const tags_t &tags) {
		const bool water = tags.contains("water") || tags.get("natural") == "water" ||
						   tags.get("natural") == "bay" || tags.get("waterway") == "dock";
		const bool building_multipolygon =
				(tags.contains("building") || tags.contains("building:part")) &&
				tags.get("type") == "multipolygon";
		return water || building_multipolygon;
	};
	std::vector<ProcessedElement> result;
	result.reserve(elements.size());
	for (const auto &element : elements) {
		if (element.is_node()) {
			if (inside(element.as_node()))
				result.emplace_back(element.as_node());
			continue;
		}
		if (element.is_way()) {
			auto way = element.as_way();
			const bool all_inside =
					std::all_of(way.nodes.begin(), way.nodes.end(), inside);
			if (!all_inside) {
				std::optional<std::array<std::pair<int, int>, 2>> lift_ends;
				if (way.nodes.size() >= 2 &&
						way.nodes.front().id != way.nodes.back().id &&
						way.tags.contains("aerialway")) {
					lift_ends = std::array<std::pair<int, int>, 2>{
							{{way.nodes.front().x, way.nodes.front().z},
									{way.nodes.back().x, way.nodes.back().z}}};
				}
				if (auto piste = element_processing::pistes::recut_line(
							way.tags, way.nodes, bounds)) {
					way.nodes = std::move(piste->first);
					if (piste->second)
						way.tags.insert_or_assign(
								piste->second->first, piste->second->second);
				} else {
					way.nodes = clipping::clip_way_to_bbox(way.nodes, bounds);
				}
				if (lift_ends)
					clipping::mark_cut_ends(way.nodes, *lift_ends, way.id);
			}
			if (!way.nodes.empty())
				result.emplace_back(std::move(way));
			continue;
		}
		auto relation = element.as_relation();
		if (!keeps_members_whole(relation.tags)) {
			std::vector<ProcessedMember> members;
			members.reserve(relation.members.size());
			for (const auto &member : relation.members) {
				if (!member.way)
					continue;
				auto way = *member.way;
				if (!std::all_of(way.nodes.begin(), way.nodes.end(), inside))
					way.nodes = clipping::clip_way_to_bbox(way.nodes, bounds);
				if (!way.nodes.empty())
					members.emplace_back(std::move(way), member.role);
			}
			relation.members = std::move(members);
		}
		if (keeps_members_whole(relation.tags) || !relation.members.empty())
			result.emplace_back(std::move(relation));
	}
	return result;
}

std::pair<int, int> spawn_in(
		const cartesian::XZBBoxRect &world, std::optional<std::pair<int, int>> spot)
{
	const auto min = world.min(), max = world.max();
	const auto [x, z] = spot.value_or(std::pair{min.x + 4, min.z + 4});
	return {std::clamp(x, min.x, max.x), std::clamp(z, min.z, max.z)};
}

} // namespace arnis::map_transformation::turned_area
