#pragma once

#include <utility>
#include <vector>
#include <string>
#include <optional>
#include <string_view>

#include "../../floodfill_cache.h"
#include "../operator.h"

namespace arnis::map_transformation::rotate
{

void rotate_world(double angle_degrees, std::vector<ProcessedElement> &elements,
		cartesian::XZBBox &xzbbox);
void rotate_world(double angle_degrees, std::vector<ProcessedElement> &elements,
		cartesian::XZBBox &xzbbox, Ground &ground);
/// Rotate OSM and ground, placing the resulting ground on `onto` when supplied.
void rotate_world_onto(double angle_degrees, std::vector<ProcessedElement> &elements,
		cartesian::XZBBox &xzbbox, Ground &ground,
		std::optional<cartesian::XZBBoxRect> onto);

struct Rotator : map_transformation::Operator
{
	double angle_degrees = 0.0;
	std::string repr() const override
	{
		return "rotate " + std::to_string(angle_degrees) + "°";
	}
	void operate(std::vector<ProcessedElement> &, cartesian::XZBBox &, Ground &) override;
};

std::pair<int, int> rotate_xz_point(
		int x, int z, double angle_degrees, const cartesian::XZBBox &xzbbox);
std::optional<double> compass_bearing_degrees(std::string_view value);

// Compatibility name retained for existing C++ callers; Rust's API names this
// overload rotate_world(..., ground).
void rotate_world_with_ground(double angle_degrees,
		std::vector<ProcessedElement> &elements, cartesian::XZBBox &xzbbox,
		Ground &ground, std::optional<cartesian::XZBBoxRect> onto = std::nullopt);

}
