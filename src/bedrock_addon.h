#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>
#include "vehicle_models.h"
#include "element_processing/fm_police.h"

namespace arnis::highways::cars
{
class CarNetwork;
}
namespace arnis::trains
{
class TrainRouteNetwork;
}
namespace arnis::element_processing::plane_bodies
{
enum class Airframe : std::uint8_t;
}

namespace arnis::bedrock_addon
{

enum class Fleet : std::uint8_t
{
	Car,
	Train,
	Plane
};

constexpr std::string_view family(Fleet fleet) noexcept
{
	switch (fleet) {
	case Fleet::Car:
		return "arnis_car";
	case Fleet::Train:
	case Fleet::Plane:
		return "arnis_train";
	}
	return "arnis_car";
}

enum class Lamp : std::uint8_t
{
	Off,
	On,
	Brake
};

struct Shape
{
	std::string block;
	std::array<float, 3> size{};
	std::array<float, 3> corner{};
	float tilt{};
	Lamp lamp{Lamp::Off};
};

struct Body
{
	std::string name;
	Fleet fleet{Fleet::Car};
	vehicle_models::Look look;
	double size{1.0};
	struct Ride
	{
		double ahead{};
		double up{};
		double width{};
		double height{};
		std::optional<double> camera_radius;
	};
	std::optional<Ride> ride;
	struct Part
	{
		std::string key;
		vehicle_models::Look look;
		std::string shown;
	};
	std::vector<Part> parts;
};

inline constexpr std::array<std::string_view, 3> PART_KEYS{"bar_off", "bar_a", "bar_b"};

struct Pack
{
	std::string id;
	std::string folder;
	std::vector<std::pair<std::string, std::vector<std::uint8_t>>> files;
};

struct Addon
{
	Pack behavior;
	Pack resources;
};

std::pair<Body::Ride, nlohmann::json> pilot(
		element_processing::plane_bodies::Airframe frame, double size);

// Return the complete per-world Bedrock behavior/resource-pack descriptors,
// or no add-on if there are no cars or scheduled train services. The host
// decides how to persist or consume the returned files.
std::optional<Addon> vehicles(const ::arnis::highways::cars::CarNetwork *cars,
		const ::arnis::trains::TrainRouteNetwork *trains,
		const std::function<std::optional<int>(std::uint64_t, int, int)> &rail_y,
		const std::optional<element_processing::fm_police::Chase> &chase = std::nullopt);

// The behavior-pack script keeps large numeric lists compact until a vehicle
// needs them, matching the Rust add-on's wire representation.
template <typename Range>
std::string list(const Range &values)
{
	std::ostringstream out;
	bool first = true;
	for (const auto &value : values) {
		if (!first)
			out << ',';
		first = false;
		out << value;
	}
	return out.str();
}

} // namespace arnis::bedrock_addon
