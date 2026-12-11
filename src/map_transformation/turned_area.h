#pragma once

#include "../coordinate_system/geographic/llbbox.h"
#include "../coordinate_system/cartesian/xzbbox/xzbbox_enum.h"
#include "../projection/projection_spec.h"
#include "../../../arnis_adapter.h"
#include <array>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace arnis::map_transformation::turned_area
{
/// Turned selection geometry: a rectangular world laid onto a rotated selection.
struct TurnedArea
{
	double angle = 0.0;
	std::pair<int, int> size{};
	geographic::LLBBox data_bbox;
	std::array<geographic::LLPoint, 4> corners;

	static std::optional<TurnedArea> create(const geographic::LLBBox &selection,
			double angle, const projection::ProjectionSpec &spec,
			std::string *error = nullptr);
	std::optional<cartesian::XZBBoxRect> world_rect(
			const cartesian::XZBBox &frame, std::string *error = nullptr) const;
	std::optional<cartesian::XZBBox> outline(
			const cartesian::XZBBox &frame, std::string *error = nullptr) const;
};

/// Keep only elements whose projected extent touches the rectangle.
void keep_inside(std::vector<ProcessedElement> &elements, const cartesian::XZBBox &area);

/// Cut already-rotated elements to the world's rectangular or polygonal footprint.
std::vector<ProcessedElement> clip_to_world(
		const std::vector<ProcessedElement> &elements, const cartesian::XZBBox &world);

std::pair<int, int> spawn_in(const cartesian::XZBBoxRect &world,
		std::optional<std::pair<int, int>> spot = std::nullopt);

} // namespace arnis::map_transformation::turned_area
