#include "cars.h"

#include "../rust_numeric.h"
#include "../datapack/mod.h"
#include "highways.h"
#include "road_markings.h"
#include "road_width.h"
#include "traffic_lights.h"
#include "fm_police.h"
#include "fm_driving.h"
#include "train_bodies.h"
#include "../vehicle_models.h"
#include "../clipping.h"
#include "../strict_parse.h"
#include "../unicode_text.h"
#include "../../../arnis_world_editor.h"

#include <algorithm>
#include <array>
#include <bit>
#include <charconv>
#include <cmath>
#include <iomanip>
#include <iterator>
#include <limits>
#include <map>
#include <numbers>
#include <numeric>
#include <sstream>
#include <span>
#include <set>
#include <stdexcept>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

namespace arnis::highways::cars
{
namespace
{
constexpr double MAX_SPAN = 24.0;
constexpr std::size_t MAX_CARS = 1500;
constexpr std::size_t MAX_NEAR = 120;
constexpr double SPOT_CELL = 64.0;
constexpr std::size_t LANES_PER_LINE = 256;
constexpr std::size_t SPOT_CELLS_PER_LINE = 256;
constexpr double STOP_BACK = 0.5;
constexpr double LINE_GAP = 1.0;
constexpr double LINE_REACH = 40.0;
constexpr double JUNCTION_KMH = 25.0;
constexpr double LANE_END_KMH = 32.0;
constexpr double LANE_END_REACH = 10.0;
constexpr double U_TURN_KMH = 12.0;
constexpr double U_TURN_RADIUS_M = 3.0;
constexpr double STUB_M = 25.0;
constexpr double SCRAP_M = 100.0;
constexpr double EDGE_REACH = 3.0;
constexpr double MIN_LEG = 2.0;
constexpr double ENTRY_TURN_DEG = 135.0;
constexpr double SHARP_DEG = 100.0;
constexpr double SHORT_LANE = 3.0;
constexpr double MERGE_GAP = 8.0;
constexpr double CROSSING_REACH = 40.0;
constexpr double LIMIT_SHARE = 0.92;
constexpr double ACCEL_MPS2 = 2.5;
constexpr std::array<std::tuple<double, double, int>, 4> LOOK{
		{{3.0, 1.7, 3}, {6.0, 1.7, 3}, {10.0, 2.0, 2}, {14.5, 2.5, 1}}};
constexpr double LONG_EXTRA = 2.7;
constexpr double CLOSE_AHEAD = 0.7, CLOSE_ROUND = 0.65;
constexpr double LONG_CLOSE_AHEAD = 2.7, LONG_CLOSE_ROUND = 1.4;
constexpr double STACKED = 1.2;
constexpr double SAME_WAY_DEG = 67.5;
constexpr double GATE_SPARE = 0.5;
constexpr std::uint8_t STOP_GROUP = 3;
constexpr std::pair<double, double> CROSSING_AT{3.0, 1.7};
constexpr double RIDER_EYE_OVER_SEAT = 1.02;
constexpr double CAR_HALF_WIDTH = 0.9;
constexpr int MIN_LANE_WIDTH = 3;
constexpr std::size_t MAX_LANES = 4;
constexpr double NARROW_LANE_OFFSET = 0.5;
constexpr double ONCOMING_OFFSET = 1.0;
constexpr std::array<double, 3> PLAYER_AT{3.0, 6.0, 2.0};
constexpr int GIVE_WAY_STEPS = 30;
constexpr std::array<int, 2> PACE{880, 1120};
constexpr std::array<std::pair<VehicleKind, std::uint32_t>, 9> KINDS{
		{{VehicleKind::Sedan, 30}, {VehicleKind::Hatchback, 20}, {VehicleKind::Suv, 16},
				{VehicleKind::Estate, 10}, {VehicleKind::City, 6}, {VehicleKind::Van, 8},
				{VehicleKind::Pickup, 4}, {VehicleKind::Truck, 3},
				{VehicleKind::Bus, 3}}};
constexpr std::array<std::pair<std::string_view, std::uint32_t>, 8> CAR_COLOURS{
		{{"minecraft:white_concrete", 24}, {"minecraft:black_concrete", 20},
				{"minecraft:gray_concrete", 17}, {"minecraft:light_gray_concrete", 14},
				{"minecraft:blue_concrete", 9}, {"minecraft:red_concrete", 8},
				{"minecraft:cyan_concrete", 4}, {"minecraft:green_concrete", 4}}};
constexpr std::array<std::pair<std::string_view, std::uint32_t>, 3> VAN_COLOURS{
		{{"minecraft:white_concrete", 70}, {"minecraft:light_gray_concrete", 20},
				{"minecraft:gray_concrete", 10}}};
constexpr std::array<std::pair<std::string_view, std::uint32_t>, 5> PICKUP_COLOURS{
		{{"minecraft:white_concrete", 25}, {"minecraft:black_concrete", 25},
				{"minecraft:red_concrete", 20}, {"minecraft:blue_concrete", 20},
				{"minecraft:green_concrete", 10}}};
constexpr std::array<std::pair<std::string_view, std::uint32_t>, 3> TRUCK_COLOURS{
		{{"minecraft:white_concrete", 50}, {"minecraft:red_concrete", 30},
				{"minecraft:blue_concrete", 20}}};
constexpr std::array<std::pair<std::string_view, std::uint32_t>, 2> BUS_COLOURS{
		{{"minecraft:red_concrete", 50}, {"minecraft:white_concrete", 50}}};
constexpr std::array<std::pair<std::string_view, std::uint32_t>, 8> PARK_CAR_COLOURS{
		{{"minecraft:white_concrete", 24}, {"minecraft:black_concrete", 20},
				{"minecraft:gray_concrete", 17}, {"minecraft:light_gray_concrete", 14},
				{"minecraft:blue_concrete", 9}, {"minecraft:red_concrete", 8},
				{"minecraft:cyan_concrete", 4}, {"minecraft:green_concrete", 4}}};
constexpr std::array<std::pair<std::string_view, std::uint32_t>, 3> PARK_VAN_COLOURS{
		{{"minecraft:white_concrete", 70}, {"minecraft:light_gray_concrete", 20},
				{"minecraft:gray_concrete", 10}}};
constexpr std::array<std::pair<std::string_view, std::uint32_t>, 5> PARK_PICKUP_COLOURS{
		{{"minecraft:white_concrete", 30}, {"minecraft:black_concrete", 25},
				{"minecraft:gray_concrete", 20}, {"minecraft:red_concrete", 15},
				{"minecraft:blue_concrete", 10}}};

struct ParkKind
{
	std::string_view model;
	std::uint32_t weight;
};
constexpr std::array<ParkKind, 7> PARK_KINDS{
		{{"car_sedan", 30}, {"car_hatchback", 20}, {"car_suv", 16}, {"car_estate", 10},
				{"car_city", 6}, {"car_van", 8}, {"car_pickup", 4}}};

std::uint32_t pick_weight(const ParkKind &choice)
{
	return choice.weight;
}

template <typename T>
std::uint32_t pick_weight(const std::pair<T, std::uint32_t> &choice)
{
	return choice.second;
}

std::span<const std::pair<std::string_view, std::uint32_t>> park_colours(
		std::string_view model)
{
	if (model == "car_van")
		return PARK_VAN_COLOURS;
	if (model == "car_pickup")
		return PARK_PICKUP_COLOURS;
	return PARK_CAR_COLOURS;
}

template <typename Choices>
auto weighted_pick(const Choices &choices, std::uint64_t roll)
{
	std::uint64_t total = 0;
	for (const auto &choice : choices)
		total += pick_weight(choice);
	std::uint64_t at = total ? roll % total : 0;
	for (const auto &choice : choices) {
		const auto weight = pick_weight(choice);
		if (at < weight)
			return choice;
		at -= weight;
	}
	return choices.front();
}

std::optional<std::pair<double, double>> unit(double x, double z);

struct Path
{
	std::vector<std::pair<double, double>> points;
	std::vector<double> at;

	double length() const { return at.empty() ? 0.0 : at.back(); }
	std::pair<double, double> point_at(double distance) const
	{
		if (points.empty())
			return {};
		if (points.size() == 1)
			return points.front();
		distance = std::clamp(distance, 0.0, length());
		const auto it = std::lower_bound(at.begin(), at.end(), distance);
		;
		const auto k = std::clamp<std::size_t>(
				static_cast<std::size_t>(it - at.begin()), 1, points.size() - 1);
		const auto &[ax, az] = points[k - 1];
		const auto &[bx, bz] = points[k];
		const double span = at[k] - at[k - 1];
		const double t = span > 0.0 ? (distance - at[k - 1]) / span : 0.0;
		return {ax + (bx - ax) * t, az + (bz - az) * t};
	}
	std::optional<std::tuple<double, double, double>> project(
			std::pair<double, double> p) const
	{
		std::optional<std::tuple<double, double, double>> best;
		for (std::size_t k = 0; k + 1 < points.size(); ++k) {
			const auto [ax, az] = points[k];
			const auto [bx, bz] = points[k + 1];
			const double dx = bx - ax, dz = bz - az;
			const double len = std::hypot(dx, dz);
			if (len <= 1e-9)
				continue;
			const double ux = dx / len, uz = dz / len;
			const double t =
					std::clamp((p.first - ax) * ux + (p.second - az) * uz, 0.0, len);
			const double qx = ax + ux * t, qz = az + uz * t;
			const double off = std::hypot(p.first - qx, p.second - qz);
			if (!best || off < std::get<2>(*best)) {
				const double right = (p.first - qx) * -uz + (p.second - qz) * ux;
				best = std::tuple{at[k] + t, right, off};
			}
		}
		if (best && std::get<0>(*best) > 0.0 && std::get<0>(*best) < length())
			return best;
		return std::nullopt;
	}
	std::optional<double> painted_line(const std::vector<road_markings::StopLine> &lines,
			std::pair<double, double> from_node, double reach, double off) const
	{
		const auto [from, node] = from_node;
		const auto [nx, nz] = point_at(node);
		std::optional<double> selected;
		for (const auto &line : lines) {
			if (std::hypot(line.x + 0.5 - nx, line.z + 0.5 - nz) > reach + off + 1.0)
				continue;
			const auto projection = project({line.x + 0.5, line.z + 0.5});
			if (!projection)
				continue;
			const auto [s, right, aside] = *projection;
			if (aside > off || s < std::max(node - reach, from) || s > node + 1.0)
				continue;
			const auto [ax, az] = point_at(s - 0.5);
			const auto [bx, bz] = point_at(s + 0.5);
			const auto along = unit(bx - ax, bz - az);
			if (!along)
				continue;
			const double dot = along->first * line.dir_x + along->second * line.dir_z;
			if (std::abs(dot) < 0.7)
				continue;
			const double right_sign = right > 0.0 ? 1.0 : (right < 0.0 ? -1.0 : 0.0);
			const double lane_side = dot > 0.0 ? -right_sign : right_sign;
			if (line.side != 0 && lane_side != static_cast<double>(line.side))
				continue;
			if (!selected || s > *selected)
				selected = s;
		}
		return selected;
	}
	double bend(std::size_t k) const
	{
		if (k == 0 || k + 1 >= points.size())
			return 0.0;
		const auto unit = [](double x,
								  double z) -> std::optional<std::pair<double, double>> {
			const double n = std::hypot(x, z);
			if (n <= 1e-9)
				return std::nullopt;
			return std::pair{x / n, z / n};
		};
		const auto a = unit(points[k].first - points[k - 1].first,
				points[k].second - points[k - 1].second);
		const auto b = unit(points[k + 1].first - points[k].first,
				points[k + 1].second - points[k].second);
		if (!a || !b)
			return 0.0;
		return std::acos(std::clamp(
					   a->first * b->first + a->second * b->second, -1.0, 1.0)) *
			   180.0 / std::numbers::pi;
	}
};

struct Piece
{
	const ProcessedWay *way{};
	std::vector<const ProcessedNode *> nodes;
	int half{};
	int lanes{};
	int oneway{};
};

struct Lane
{
	std::size_t piece{};
	std::vector<const ProcessedNode *> nodes;
	std::optional<std::size_t> reverse;
	bool two_way{};
	bool backward{};
	double offset{};
	std::size_t count{};
};

struct ForkApproach
{
	std::size_t other{};
	std::pair<double, double> normal;
};

struct Mark
{
	double distance{};
	std::optional<std::uint8_t> stop;
	std::optional<std::int32_t> cap;
	std::optional<std::uint8_t> holds;
};

struct Reach
{
	double stub;
	double scrap;
	double turn_round;
};

std::int32_t step_speed(double kmh, double scale)
{
	const double rounded = std::round(kmh / 3.6 * 0.1 * scale * 1000.0);
	if (std::isnan(rounded))
		return 0;
	if (rounded >= std::numeric_limits<std::int32_t>::max())
		return std::numeric_limits<std::int32_t>::max();
	if (rounded <= std::numeric_limits<std::int32_t>::min())
		return std::numeric_limits<std::int32_t>::min();
	return static_cast<std::int32_t>(rounded);
}

std::optional<double> parse_maxspeed(const std::string &raw)
{
	const auto [begin, end] = unicode_text::trim_whitespace(raw);
	std::string value = raw.substr(begin, end - begin);
	std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
		return static_cast<char>(c >= 'A' && c <= 'Z' ? c + ('a' - 'A') : c);
	});
	if (value.ends_with("mph")) {
		value.resize(value.size() - 3);
		const auto [mph_begin, mph_end] = unicode_text::trim_whitespace(value);
		value = value.substr(mph_begin, mph_end - mph_begin);
		if (const auto mph = strict_parse::f64(value))
			return *mph * 1.609;
		return std::nullopt;
	}
	if (const auto kmh = strict_parse::f64(value); kmh && *kmh > 0.0)
		return *kmh;
	if (value.find("zone") != std::string::npos) {
		std::string digits;
		std::copy_if(value.begin(), value.end(), std::back_inserter(digits),
				[](unsigned char c) { return c >= '0' && c <= '9'; });
		if (const auto zone_speed = strict_parse::f64(digits))
			return *zone_speed;
	}
	const auto colon = value.rfind(':');
	const auto zone = value.substr(colon == std::string::npos ? 0 : colon + 1);
	if (zone == "walk" || zone == "living_street")
		return 10.0;
	if (zone == "urban")
		return 50.0;
	if (zone == "rural")
		return 90.0;
	if (zone == "trunk")
		return 100.0;
	if (zone == "motorway")
		return 120.0;
	if (zone == "none")
		return 130.0;
	return std::nullopt;
}

double limit_kmh(const std::string &highway, const tags_t &tags)
{
	if (const auto it = tags.find("maxspeed"); it != tags.end())
		if (const auto posted = parse_maxspeed(it->second);
				posted && *posted >= 1.0 && *posted <= 300.0)
			return *posted;
	if (highway == "motorway")
		return 110.0;
	if (highway == "trunk")
		return 80.0;
	if (highway == "motorway_link" || highway == "trunk_link")
		return 60.0;
	if (highway == "primary" || highway == "secondary" || highway == "tertiary")
		return 50.0;
	if (highway == "primary_link" || highway == "secondary_link" ||
			highway == "tertiary_link" || highway == "unclassified" || highway == "road")
		return 40.0;
	if (highway == "residential")
		return 30.0;
	if (highway == "service")
		return 20.0;
	if (highway == "living_street")
		return 10.0;
	return 30.0;
}

double density(const std::string &highway)
{
	if (highway == "motorway" || highway == "trunk" || highway == "motorway_link" ||
			highway == "trunk_link")
		return 1.0 / 40.0;
	if (highway == "primary" || highway == "secondary" || highway == "primary_link" ||
			highway == "secondary_link")
		return 1.0 / 25.0;
	if (highway == "tertiary" || highway == "tertiary_link")
		return 1.0 / 40.0;
	if (highway == "unclassified" || highway == "road")
		return 1.0 / 80.0;
	if (highway == "residential")
		return 1.0 / 100.0;
	if (highway == "service")
		return 1.0 / 250.0;
	return 1.0 / 300.0;
}

bool drivable_impl(const tags_t &tags)
{
	const auto get = [&](const char *key) -> std::string_view {
		const auto it = tags.find(key);
		return it == tags.end() ? std::string_view{} : std::string_view(it->second);
	};
	const auto has_non_no_value = [&](const char *key) {
		const auto it = tags.find(key);
		return it != tags.end() && it->second != "no";
	};
	const auto highway = get("highway");
	if (highway.empty() || !is_vehicular(std::string(highway)) || highway == "busway" ||
			get("area") == "yes" || get("indoor") == "yes")
		return false;
	const bool bridge = has_non_no_value("bridge");
	int layer_value = 0;
	if (const auto it = tags.find("layer"); it != tags.end() && !it->second.empty()) {
		const auto *begin = it->second.data();
		const auto *end = begin + it->second.size();
		if (*begin == '+')
			++begin;
		const auto [parsed_end, error] = std::from_chars(begin, end, layer_value);
		if (begin == end || error != std::errc{} || parsed_end != end)
			layer_value = 0;
	}
	if (has_non_no_value("tunnel") || (layer_value != 0 && !bridge))
		return false;
	for (const auto *key : {"access", "vehicle", "motor_vehicle", "motorcar"}) {
		const auto value = get(key);
		if (value == "no" || value == "private")
			return false;
	}
	const auto service = get("service");
	return service != "parking_aisle" && service != "driveway";
}

std::optional<std::pair<double, double>> unit(double x, double z)
{
	const double len = std::hypot(x, z);
	if (len <= 1e-9)
		return std::nullopt;
	return std::pair{x / len, z / len};
}

Path make_path(std::vector<std::pair<double, double>> points)
{
	Path path;
	path.points = std::move(points);
	if (path.points.empty())
		return path;
	path.at.reserve(path.points.size());
	path.at.push_back(0.0);
	for (std::size_t i = 1; i < path.points.size(); ++i) {
		const auto &[ax, az] = path.points[i - 1];
		const auto &[bx, bz] = path.points[i];
		path.at.push_back(path.at.back() + std::hypot(bx - ax, bz - az));
	}
	return path;
}

std::vector<std::pair<double, double>> lane_line(
		const std::vector<const ProcessedNode *> &nodes, double offset, bool left)
{
	std::vector<std::pair<double, double>> centre;
	centre.reserve(nodes.size());
	for (const auto *node : nodes)
		centre.emplace_back(node->x + 0.5, node->z + 0.5);
	const auto direction = [&](std::size_t a, std::size_t b) {
		return unit(
				centre[b].first - centre[a].first, centre[b].second - centre[a].second);
	};
	std::vector<std::pair<double, double>> result;
	result.reserve(centre.size());
	const auto far_ = [&](std::size_t a, std::size_t b) {
		return std::hypot(centre[b].first - centre[a].first,
					   centre[b].second - centre[a].second) >= MIN_LEG;
	};
	for (std::size_t k = 0; k < centre.size(); ++k) {
		std::optional<std::pair<double, double>> into, out;
		for (std::size_t j = k; j > 0 && !into; --j)
			if (far_(j - 1, k))
				into = direction(j - 1, k);
		for (std::size_t j = k + 1; j < centre.size() && !out; ++j)
			if (far_(k, j))
				out = direction(k, j);
		const auto near_ = [&]() -> std::optional<std::pair<double, double>> {
			if (k > 0)
				if (auto d = direction(k - 1, k))
					return d;
			if (k + 1 < centre.size())
				return direction(k, k + 1);
			return std::nullopt;
		};
		std::pair<double, double> d{1.0, 0.0};
		if (into && out)
			d = unit(into->first + out->first, into->second + out->second).value_or(*out);
		else if (into)
			d = *into;
		else if (out)
			d = *out;
		else if (const auto fallback = near_())
			d = *fallback;
		const std::pair<double, double> side =
				left ? std::pair{d.second, -d.first} : std::pair{-d.second, d.first};
		result.emplace_back(centre[k].first + side.first * offset,
				centre[k].second + side.second * offset);
	}
	return result;
}

std::vector<std::pair<double, double>> fitted_lane_line(
		const std::vector<const ProcessedNode *> &nodes, double offset, double floor,
		bool drives_on_left, const std::function<bool(int, int)> &built)
{
	if (std::abs(offset) <= floor)
		return lane_line(nodes, offset, drives_on_left);
	const double sign = offset < 0 ? -1.0 : 1.0;
	std::vector<double> offsets{std::abs(offset)};
	while (offsets.back() > floor)
		offsets.push_back(std::max(offsets.back() - 0.5, floor));
	std::vector<std::vector<std::pair<double, double>>> lines, edges;
	for (const double distance : offsets) {
		lines.push_back(lane_line(nodes, sign * distance, drives_on_left));
		edges.push_back(
				lane_line(nodes, sign * (distance + CAR_HALF_WIDTH), drives_on_left));
	}
	const auto clear = [&](const auto &a, const auto &b) {
		const auto steps = std::max<std::size_t>(
				static_cast<std::size_t>(
						std::ceil(std::hypot(b.first - a.first, b.second - a.second))),
				1);
		for (std::size_t i = 0; i <= steps; ++i) {
			const double t = static_cast<double>(i) / steps;
			if (built(static_cast<int>(std::floor(a.first + (b.first - a.first) * t)),
						static_cast<int>(
								std::floor(a.second + (b.second - a.second) * t))))
				return false;
		}
		return true;
	};
	std::vector<std::pair<double, double>> result;
	result.reserve(nodes.size());
	for (std::size_t k = 0; k < nodes.size(); ++k) {
		const std::size_t begin = k > 0 ? k - 1 : 0;
		const std::size_t end = std::min(k + 1, nodes.size() - 1);
		std::size_t fit = 0;
		for (; fit + 1 < edges.size(); ++fit) {
			bool fits = true;
			for (std::size_t i = begin; i < end && fits; ++i)
				fits = clear(edges[fit][i], edges[fit][i + 1]);
			if (fits)
				break;
		}
		result.push_back(lines[fit][k]);
	}
	return result;
}

std::optional<std::size_t> positive_count(const crate::tags_t &tags, const char *key)
{
	const auto it = tags.find(key);
	if (it == tags.end())
		return std::nullopt;
	std::size_t value = 0;
	const auto [end, error] = std::from_chars(
			it->second.data(), it->second.data() + it->second.size(), value);
	if (error != std::errc{} || end != it->second.data() + it->second.size() ||
			value == 0)
		return std::nullopt;
	return value;
}

std::pair<std::size_t, std::size_t> lanes_each_way(
		const ProcessedWay &way, int half, int oneway)
{
	const std::string highway = way.tags.get("highway");
	const std::size_t total =
			positive_count(way.tags, "lanes")
					.value_or(road_markings::is_roundabout(way.tags)
									  ? 1
									  : std::max(1, highway_default_lanes(highway)));
	if (oneway != 0) {
		const auto n = std::min({total,
				std::max<std::size_t>(1, (2 * half + 1) / MIN_LANE_WIDTH), MAX_LANES});
		return oneway > 0 ? std::pair{n, std::size_t(0)} : std::pair{std::size_t(0), n};
	}
	const auto room = std::max<std::size_t>(1, half / MIN_LANE_WIDTH);
	const auto fit = [&](std::size_t n) {
		return std::clamp(n, std::size_t(1), std::min(room, MAX_LANES));
	};
	return {fit(positive_count(way.tags, "lanes:forward").value_or((total + 1) / 2)),
			fit(positive_count(way.tags, "lanes:backward").value_or(total / 2))};
}

double lane_floor(int half, double offset, std::size_t count, bool two_way)
{
	double beside = 0;
	if (count > 1 && two_way)
		beside = std::abs(offset) - MIN_LANE_WIDTH + 2.0 * CAR_HALF_WIDTH;
	else if (count > 1) {
		const double spacing = double(2 * half + 1) / count;
		beside = std::max(
				std::abs(offset) - spacing + 2.0 * CAR_HALF_WIDTH, CAR_HALF_WIDTH);
	}
	return std::max({beside, two_way ? ONCOMING_OFFSET : 0.0, NARROW_LANE_OFFSET});
}

double lane_offset(int half, std::size_t count, std::size_t k, bool two_way)
{
	const double share = (k + 0.5) / std::max<std::size_t>(count, 1);
	if (!two_way)
		return -(2 * half + 1) / 2.0 + (2 * half + 1) * share;
	if (count <= 1)
		return std::max((half + 1.0) / 2.0, 1.0);
	return 0.5 + half * share;
}

struct RoadRef
{
	const ProcessedWay *way{};
	int half{};
	int oneway{};
};

std::optional<std::int32_t> lower(
		std::optional<std::int32_t> a, std::optional<std::int32_t> b);
void refine(double a, double b, const std::function<double(double)> &y_at, unsigned depth,
		std::vector<Mark> &out);
void tidy(Segment &segment, double radius);
void pace(Segment &segment);
void link(std::vector<Segment> &segments, const std::vector<Lane> &lanes,
		const ::XZBBox &world, const std::function<std::int32_t(double)> &speed_at,
		Reach reach);
std::vector<Car> place_cars(const std::vector<Segment> &segments, double scale);
std::map<std::pair<int, int>, std::vector<std::pair<std::size_t, std::size_t>>> spots(
		const std::vector<Segment> &segments, double scale);

} // namespace

std::optional<double> middle_clearance(const ProcessedWay &way, int half, double scale)
{
	const auto highway = way.tags.get("highway");
	if (road_markings::oneway_sign(highway, way.tags) != 0)
		return std::nullopt;
	half = std::min(half, road_width::road_halves(highway, way.tags, scale).lanes);
	const auto [forward, backward] = lanes_each_way(way, half, 0);
	const auto inner = [&](std::size_t count) {
		return lane_offset(half, count, 0, true);
	};
	return std::min(inner(forward), inner(backward)) - CAR_HALF_WIDTH;
}

bool drivable(const tags_t &tags)
{
	return drivable_impl(tags);
}

CarNetwork CarNetwork::build(const std::vector<ProcessedElement> &elements, double scale,
		bool drives_on_left, bool stop_at_signals, const ::XZBBox &world,
		const std::function<int(const ProcessedWay &, int, int)> &surface_y,
		const std::function<bool(int, int)> &built,
		const element_processing::level_crossings::BreakMap *crossings,
		const SignalIndex *heads, const road_markings::RoadMarkingIndex *painted,
		const std::unordered_map<std::uint64_t, std::optional<std::uint64_t>> *fork_arms)
{
	std::vector<RoadRef> roads;
	std::vector<std::pair<const ProcessedWay *, std::pair<int, int>>> found_roads;
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (way.nodes.size() < 2 || !drivable(way.tags))
			continue;
		const auto highway_it = way.tags.find("highway");
		if (highway_it == way.tags.end())
			continue;
		const int half = highway_block_range(highway_it->second, way.tags, scale);
		const int oneway = road_markings::oneway_sign(highway_it->second, way.tags);
		found_roads.emplace_back(&way, std::pair{half, oneway});
	}
	const auto clipped_roads = clipping::cut_ways_to_outline(found_roads, world);
	roads.reserve(clipped_roads.size());
	for (const auto &clipped : clipped_roads) {
		const auto &way = clipped.way();
		if (way.nodes.size() >= 2)
			roads.push_back({&way, clipped.value.first, clipped.value.second});
	}

	std::vector<std::pair<const ProcessedWay *, int>> junction_roads;
	junction_roads.reserve(roads.size());
	for (const auto &road : roads)
		junction_roads.emplace_back(road.way, road.half);
	const auto junctions = Junctions::build(junction_roads, scale);
	const auto is_junction = [&](std::uint64_t id) { return junctions.is_junction(id); };
	const double car_size = std::clamp(scale, 0.4, 3.0);
	std::unordered_map<std::uint64_t, int> lanes_reach;
	for (const auto &road : roads) {
		const auto highway = road.way->tags.get("highway");
		const int lanes = std::min(
				road_width::road_halves(highway, road.way->tags, scale).lanes, road.half);
		for (const auto &node : road.way->nodes)
			lanes_reach[node.id] = std::max(lanes_reach[node.id], lanes);
	}

	std::vector<Piece> pieces;
	for (const auto &road : roads) {
		const auto &nodes = road.way->nodes;
		std::size_t start = 0;
		for (std::size_t k = 1; k < nodes.size(); ++k) {
			const bool crossing =
					crossings && crossings->contains({road.way->id, nodes[k].id});
			if (k + 1 == nodes.size() || is_junction(nodes[k].id) || crossing) {
				const auto highway = road.way->tags.get("highway");
				const int lane_half = std::min(
						road_width::road_halves(highway, road.way->tags, scale).lanes,
						road.half);
				Piece piece{road.way, {}, road.half, lane_half, road.oneway};
				piece.nodes.reserve(k - start + 1);
				for (std::size_t i = start; i <= k; ++i)
					piece.nodes.push_back(&nodes[i]);
				pieces.push_back(std::move(piece));
				start = k;
			}
		}
	}

	std::vector<Lane> lanes;
	for (std::size_t p = 0; p < pieces.size(); ++p) {
		const auto &piece = pieces[p];
		const bool two_way = piece.oneway == 0;
		const int lane_half =
				fork_arms && fork_arms->contains(piece.way->id) ? 0 : piece.lanes;
		const auto [along, against] = lanes_each_way(*piece.way, lane_half, piece.oneway);
		const std::size_t first = lanes.size();
		for (const auto &[count, backward] :
				{std::pair{along, false}, std::pair{against, true}}) {
			auto nodes = piece.nodes;
			if (backward)
				std::reverse(nodes.begin(), nodes.end());
			for (std::size_t k = 0; k < count; ++k)
				lanes.push_back({p, nodes, std::nullopt, two_way, backward,
						lane_offset(piece.lanes, count, k, two_way), count});
		}
		if (two_way) {
			for (std::size_t k = 0; k < along; ++k)
				lanes[first + k].reverse = first + along + std::min(k, against - 1);
			for (std::size_t k = 0; k < against; ++k)
				lanes[first + along + k].reverse = first + std::min(k, along - 1);
		}
	}

	std::unordered_map<std::size_t, ForkApproach> joins;
	std::unordered_set<std::uint64_t> merges;
	if (fork_arms && !fork_arms->empty()) {
		std::unordered_map<std::uint64_t, std::vector<std::size_t>> ends;
		for (std::size_t i = 0; i < lanes.size(); ++i) {
			const auto way = pieces[lanes[i].piece].way->id;
			if (lanes[i].nodes.size() == 2 && fork_arms->contains(way) &&
					!(crossings && crossings->contains({way, lanes[i].nodes[1]->id})))
				ends[lanes[i].nodes[1]->id].push_back(i);
		}
		for (const auto &[id, pair] : ends) {
			if (pair.size() != 2)
				continue;
			const auto foot = [&](std::size_t lane) -> std::optional<std::uint64_t> {
				return fork_arms->at(pieces[lanes[lane].piece].way->id);
			};
			const auto a_foot = foot(pair[0]);
			const auto b_foot = foot(pair[1]);
			if (!((a_foot && !b_foot && *a_foot == id) ||
						(!a_foot && b_foot && *b_foot == id)))
				continue;
			for (const auto [lane_idx, other_idx] :
					{std::pair{pair[0], pair[1]}, std::pair{pair[1], pair[0]}}) {
				const auto *p = lanes[lane_idx].nodes[0];
				const auto *q = lanes[lane_idx].nodes[1];
				const auto *r = lanes[other_idx].nodes[0];
				const auto normal = unit(p->z - q->z, q->x - p->x);
				if (!normal)
					continue;
				const double sign = (normal->first * (p->x - r->x) +
											normal->second * (p->z - r->z)) > 0.0
											? 1.0
									: (normal->first * (p->x - r->x) +
											  normal->second * (p->z - r->z)) < 0.0
											? -1.0
											: 0.0;
				joins[lane_idx] = {
						other_idx, {normal->first * sign, normal->second * sign}};
			}
		}
		std::unordered_set<std::uint64_t> entries;
		for (const auto &lane : lanes) {
			const auto way = pieces[lane.piece].way->id;
			if (fork_arms->contains(way) && !lane.nodes.empty() &&
					!(crossings && crossings->contains({way, lane.nodes.front()->id})))
				entries.insert(lane.nodes.front()->id);
		}
		for (const auto &lane : lanes) {
			const auto way = pieces[lane.piece].way->id;
			if (lane.count <= 1 || lane.two_way || lane.nodes.empty())
				continue;
			const auto id = lane.nodes.back()->id;
			if (entries.contains(id) && !is_junction(id) &&
					!(crossings && crossings->contains({way, id})))
				merges.insert(id);
		}
	}

	const double upstream = std::max(UPSTREAM_M * scale, 6.0);
	std::vector<road_markings::StopLine> stop_lines;
	if (painted) {
		for (const auto &road : roads)
			if (const auto *lines = painted->stop_lines(road.way->id))
				stop_lines.insert(stop_lines.end(), lines->begin(), lines->end());
	}
	std::vector<Segment> segments;
	segments.reserve(lanes.size());
	for (const auto &lane : lanes) {
		const auto &piece = pieces[lane.piece];
		const auto &way = *piece.way;
		const auto highway_it = way.tags.find("highway");
		if (highway_it == way.tags.end()) {
			Segment empty;
			empty.reverse = lane.reverse;
			segments.push_back(std::move(empty));
			continue;
		}
		const auto &highway = highway_it->second;
		const auto speed = step_speed(limit_kmh(highway, way.tags) * LIMIT_SHARE, scale);
		const auto capped = [&](double kmh) -> std::optional<std::int32_t> {
			const auto cap = step_speed(kmh, scale);
			return cap < speed ? std::optional<std::int32_t>(cap) : std::nullopt;
		};
		auto line = ::arnis::highways::cars::fitted_lane_line(lane.nodes, lane.offset,
				lane_floor(piece.lanes, lane.offset, lane.count, lane.two_way),
				drives_on_left, built);
		if (const auto join = joins.find(static_cast<std::size_t>(&lane - lanes.data()));
				join != joins.end() && line.size() >= 2) {
			const auto [nx, nz] = join->second.normal;
			const double offset =
					std::min(0.5 * MIN_LANE_WIDTH * car_size, piece.lanes * 0.5);
			const auto shifted = [&](const std::pair<double, double> &p, double amount) {
				return std::pair{p.first + amount * nx, p.second + amount * nz};
			};
			const auto clear = [&](std::pair<double, double> a,
									   std::pair<double, double> b) {
				const auto steps = std::max<std::size_t>(
						static_cast<std::size_t>(std::ceil(
								std::hypot(b.first - a.first, b.second - a.second))),
						1);
				for (std::size_t step = 0; step <= steps; ++step) {
					const double t = static_cast<double>(step) / steps;
					const int x = static_cast<int>(
							std::floor(a.first + (b.first - a.first) * t));
					const int z = static_cast<int>(
							std::floor(a.second + (b.second - a.second) * t));
					if (!world.contains(x, z) || built(x, z))
						return false;
				}
				return true;
			};
			const auto target = shifted(line[1], offset);
			if (clear(line[0], target) &&
					clear(shifted(line[0], CAR_HALF_WIDTH * car_size),
							shifted(target, CAR_HALF_WIDTH * car_size)))
				line[1] = target;
		}
		const Path path = make_path(std::move(line));
		if (lane.nodes.empty()) {
			Segment empty;
			empty.reverse = lane.reverse;
			segments.push_back(std::move(empty));
			continue;
		}
		const auto first_id = lane.nodes.front()->id;
		const auto *end_node = lane.nodes.back();
		const auto last_id = end_node->id;
		const bool edge =
				clipping::is_invented_node_id(last_id) ||
				end_node->x - world.min_x() < 3 || world.max_x() - end_node->x < 3 ||
				end_node->z - world.min_z() < 3 || world.max_z() - end_node->z < 3;
		const auto arm_count = junctions.arms(last_id);
		const bool turns_back = lane.reverse.has_value() && arm_count <= 1 && !edge;
		const auto trim = [&](std::uint64_t id) {
			if (!is_junction(id))
				return 0.0;
			const auto reach = lanes_reach.find(id);
			return (reach == lanes_reach.end() ? 1 : reach->second) + 1.0;
		};
		const auto crossing_at = [&](std::uint64_t id)
				-> const element_processing::level_crossings::Break * {
			if (!crossings)
				return nullptr;
			const auto found = crossings->find({way.id, id});
			return found == crossings->end() ? nullptr : &found->second;
		};
		const auto *leaves = crossing_at(first_id);
		const auto *meets = crossing_at(last_id);
		const bool forward = !lane.backward;
		const auto y_at = [&](double s) {
			const auto [x, z] = path.point_at(s);
			return static_cast<double>(surface_y(way, static_cast<int>(std::floor(x)),
											   static_cast<int>(std::floor(z))) +
									   1);
		};
		double from = trim(first_id), to = path.length() - trim(last_id);
		if (leaves)
			from = std::max(from, leaves->exit(forward));
		if (meets) {
			constexpr double CARS_FRONT_M = 2.65; // longest ordinary car's half-length
			to = std::min(
					to, path.length() - meets->stop(forward) - CARS_FRONT_M * car_size);
			if (!leaves) {
				constexpr double LONG_FRONT_M = 5.0; // longest bus half-length
				const double room = (LONG_FRONT_M - CARS_FRONT_M + 1.0) * car_size;
				from = std::max(0.0, std::min(from, to - room));
			}
		}
		if (fork_arms) {
			const auto fork = fork_arms->find(way.id);
			if (fork != fork_arms->end() && fork->second) {
				if (*fork->second == first_id && !leaves &&
						std::abs(surface_y(way, lane.nodes.front()->x,
										 lane.nodes.front()->z) -
								 surface_y(way, lane.nodes[1]->x, lane.nodes[1]->z)) > 1)
					from = 0.0;
				if (*fork->second == last_id && !meets &&
						std::abs(surface_y(way, lane.nodes.back()->x,
										 lane.nodes.back()->z) -
								 surface_y(way, lane.nodes[lane.nodes.size() - 2]->x,
										 lane.nodes[lane.nodes.size() - 2]->z)) > 1)
					to = path.length();
			}
		}
		const bool merging = merges.contains(last_id);
		const double converge = 0.5 * MERGE_GAP * car_size;
		if (merging) {
			const double wait = std::max(to - converge, from + SHORT_LANE);
			if (wait < to && std::abs(y_at(wait) - y_at(to)) <= 1.0)
				to = wait;
		}
		if (to - from < 2.0) {
			const double mid = std::clamp((from + to) / 2.0, 0.0, path.length());
			from = std::max(mid - 1.0, 0.0);
			to = std::min(mid + 1.0, path.length());
		}
		std::vector<Mark> marks{
				{from, std::nullopt,
						is_junction(first_id) || leaves ? capped(JUNCTION_KMH)
														: std::nullopt},
				{to, std::nullopt,
						(is_junction(last_id) || turns_back || meets)
								? capped(LANE_END_KMH)
								: std::nullopt}};
		if ((is_junction(last_id) || turns_back || meets || merging) &&
				to - from > LANE_END_REACH + 2.0)
			marks.push_back({to - LANE_END_REACH, std::nullopt, std::nullopt});
		const bool merge_entry =
				fork_arms && merges.contains(first_id) && fork_arms->contains(way.id);
		if (merge_entry && from + converge < to)
			marks.push_back({from + converge, std::nullopt, std::nullopt});
		if (meets) {
			constexpr double CARS_FRONT_M = 2.65;
			constexpr double LONG_FRONT_M = 5.0;
			const double front = to + CARS_FRONT_M * car_size;
			marks.push_back({std::clamp(front - CARS_FRONT_M * car_size, from, to), 3,
					std::nullopt, 1});
			marks.push_back({std::clamp(front - LONG_FRONT_M * car_size, from, to), 3,
					std::nullopt, 2});
		}
		for (std::size_t k = 1; k + 1 < path.points.size(); ++k) {
			const double s = path.at[k];
			if (s <= from || s >= to)
				continue;
			const double bend = path.bend(k);
			marks.push_back({s, std::nullopt,
					bend > 25.0 ? capped(std::max(70.0 - 0.6 * bend, 12.0))
								: std::nullopt});
		}
		if (stop_at_signals) {
			std::vector<ProcessedNode> along;
			along.reserve(lane.nodes.size());
			for (const auto *node : lane.nodes)
				along.push_back(*node);
			const bool forward_way = piece.nodes.front()->id == first_id;
			for (std::size_t k = 1; k < lane.nodes.size(); ++k) {
				const auto *node = lane.nodes[k];
				if (!is_signal(node->tags))
					continue;
				const auto dir_it = node->tags.find("traffic_signals:direction");
				const auto dir = dir_it == node->tags.end()
										 ? std::string_view{}
										 : std::string_view(dir_it->second);
				const bool held = dir == "forward"	  ? forward_way
								  : dir == "backward" ? !forward_way
													  : true;
				if (!held || signal_upstream(along, k, -1, upstream) ||
						(lane.two_way && junctions.passed(along, k, -1)))
					continue;
				const auto heading = unit(
						node->x - lane.nodes[k - 1]->x, node->z - lane.nodes[k - 1]->z)
											 .value_or(std::pair{1.0, 0.0});
				const std::pair<double, double> at{node->x + 0.5, node->z + 0.5};
				if (heads && !heads->shows(at, {-heading.first, -heading.second}, scale))
					continue;
				const std::uint8_t group =
						group_of(heading.first, heading.second) == 'a' ? 1 : 2;
				const auto painted_at = path.painted_line(stop_lines, {from, path.at[k]},
						LINE_REACH * std::max(scale, 0.5), piece.half + 1.0);
				const double front =
						painted_at ? *painted_at - LINE_GAP * std::max(scale, 0.5)
								   : (k + 1 == lane.nodes.size()
													 ? to
													 : path.at[k] -
															   STOP_BACK * std::max(scale,
																				   0.5));
				constexpr double CARS_FRONT_M = 2.65;
				constexpr double LONG_FRONT_M = 5.0;
				marks.push_back({std::clamp(front - CARS_FRONT_M * car_size, from, to),
						group, std::nullopt, 1});
				marks.push_back({std::clamp(front - LONG_FRONT_M * car_size, from, to),
						group, std::nullopt, 2});
			}
		}
		std::stable_sort(marks.begin(), marks.end(),
				[](const Mark &a, const Mark &b) { return a.distance < b.distance; });
		std::vector<Mark> merged;
		for (const auto &mark : marks) {
			const bool different_stop_groups = !merged.empty() && merged.back().stop &&
											   mark.stop &&
											   merged.back().stop != mark.stop;
			if (!merged.empty() && mark.distance - merged.back().distance < 0.5 &&
					!different_stop_groups) {
				if (!merged.back().stop)
					merged.back().stop = mark.stop;
				if (!merged.back().holds)
					merged.back().holds = mark.holds;
				else if (mark.holds && merged.back().holds != mark.holds)
					merged.back().holds.reset();
				merged.back().cap = lower(merged.back().cap, mark.cap);
			} else {
				merged.push_back(mark);
			}
		}
		std::vector<Mark> stations;
		for (const auto &mark : merged) {
			if (!stations.empty())
				refine(stations.back().distance, mark.distance, y_at, 0, stations);
			stations.push_back(mark);
		}
		Segment segment;
		segment.way = way.id;
		segment.reverse = lane.reverse;
		if (meets)
			segment.crossing = meets->crossing;
		segment.into_junction = is_junction(last_id) || meets;
		segment.merge_entry = merge_entry;
		segment.turns_back = turns_back;
		segment.speed = speed;
		segment.density = density(highway) * 2.0 / (lane.count + 1.0);
		for (const auto &station : stations) {
			const auto [x, z] = path.point_at(station.distance);
			const int ix = static_cast<int>(std::floor(x));
			const int iz = static_cast<int>(std::floor(z));
			if (!world.contains(ix, iz))
				continue;
			segment.points.push_back({std::round(x * 10.0) / 10.0, y_at(station.distance),
					std::round(z * 10.0) / 10.0, station.stop, station.cap,
					station.holds});
			segment.arcs.push_back(station.distance);
		}
		segments.push_back(std::move(segment));
	}

	const double vehicle_size = car_size;
	for (auto &segment : segments)
		tidy(segment, U_TURN_RADIUS_M * vehicle_size);
	link(segments, lanes, world, [scale](double kmh) { return step_speed(kmh, scale); },
			{STUB_M * scale, SCRAP_M * scale, U_TURN_RADIUS_M * vehicle_size});
	for (const auto &[index, join] : joins) {
		if (index >= segments.size() || join.other >= segments.size() ||
				segments[index].next.size() < 2)
			continue;
		const auto allowed = [&](const Turn &turn) {
			const auto &other = segments[join.other].next;
			if (std::none_of(other.begin(), other.end(), [&](const Turn &candidate) {
					return candidate.lane == turn.lane;
				}))
				return true;
			if (turn.lane >= segments.size())
				return true;
			const auto &points = segments[turn.lane].points;
			if (turn.entry + 1 >= points.size())
				return true;
			const auto direction = unit(points[turn.entry + 1].x - points[turn.entry].x,
					points[turn.entry + 1].z - points[turn.entry].z);
			return !direction || join.normal.first * direction->first +
												 join.normal.second * direction->second >=
										 -std::numbers::sqrt2 / 2.0;
		};
		auto &turns = segments[index].next;
		if (std::any_of(turns.begin(), turns.end(), allowed))
			turns.erase(std::remove_if(turns.begin(), turns.end(),
								[&](const Turn &turn) { return !allowed(turn); }),
					turns.end());
	}
	for (auto &segment : segments)
		pace(segment);
	CarNetwork result;
	result.cars_ = place_cars(segments, scale);
	for (const auto &spot : raceways::starting_grid(elements, scale, world)) {
		const auto way_it = std::find_if(elements.begin(), elements.end(),
				[&](const auto &e) { return e.is_way() && e.as_way().id == spot.way; });
		if (way_it == elements.end())
			continue;
		const auto &way = way_it->as_way();
		const bool formula = spot.slot % 2 == 0;
		const std::array<std::string_view, 3> formula_colours{"minecraft:red_concrete",
				"minecraft:cyan_concrete", "minecraft:yellow_concrete"};
		const std::array<std::string_view, 3> gt_colours{"minecraft:blue_concrete",
				"minecraft:orange_concrete", "minecraft:green_concrete"};
		const auto &colours = formula ? formula_colours : gt_colours;
		const std::string colour(colours[(spot.slot / 2) % colours.size()]);
		const std::string model = formula ? "car_formula" : "car_gt";
		const double x = static_cast<double>(spot.x) + 0.5;
		const double z = static_cast<double>(spot.z) + 0.5;
		const int y = surface_y(way, spot.x, spot.z);
		const double car_size = std::clamp(scale, 0.4, 3.0);
		const double radians = spot.yaw * std::numbers::pi / 180.0;
		const double sin = std::sin(radians), cos = std::cos(radians);
		const double length = formula ? 5.25 : 4.75;
		bool clear = true;
		for (const double longitudinal : {-0.45, 0.0, 0.45}) {
			for (const double lateral : {-0.4, 0.0, 0.4}) {
				const int bx = static_cast<int>(std::floor(
						x +
						(lateral * 2.0 * cos - longitudinal * length * sin) * car_size));
				const int bz = static_cast<int>(std::floor(
						z +
						(lateral * 2.0 * sin + longitudinal * length * cos) * car_size));
				if (!world.contains(bx, bz) || built(bx, bz) ||
						surface_y(way, bx, bz) != y) {
					clear = false;
					break;
				}
			}
			if (!clear)
				break;
		}
		if (clear)
			result.grid_cars_.push_back({spot.way, y + 1, x, z, spot.yaw, model, colour});
	}
	for (std::size_t i = 0; i < result.cars_.size(); ++i)
		result.by_way_[segments[result.cars_[i].segment].way].push_back(i);
	result.segments_ = std::move(segments);
	result.spots_ = spots(result.segments_, scale);
	result.size_ = std::clamp(scale, 0.4, 3.0);
	result.scale_ = scale;
	return result;
}

const std::vector<std::size_t> &CarNetwork::cars_for_way(std::uint64_t way) const
{
	static const std::vector<std::size_t> empty;
	const auto it = by_way_.find(way);
	return it == by_way_.end() ? empty : it->second;
}

arnis::element_processing::fm_police::Roads CarNetwork::police_roads() const
{
	arnis::element_processing::fm_police::Roads roads;
	roads.pre.resize(segments_.size());
	roads.len.reserve(segments_.size());
	roads.rev.reserve(segments_.size());
	for (std::size_t i = 0; i < segments_.size(); ++i) {
		const auto &segment = segments_[i];
		const double length =
				segment.arcs.empty() ? 0.0 : segment.arcs.back() - segment.arcs.front();
		const double rounded = std::round(length);
		const auto bounded =
				std::clamp(rounded, double(std::numeric_limits<std::int32_t>::min()),
						double(std::numeric_limits<std::int32_t>::max()));
		roads.len.push_back(std::max(1, static_cast<std::int32_t>(bounded)));
		roads.rev.push_back(segment.reverse);
		for (const auto &turn : segment.next) {
			if (turn.lane < roads.pre.size())
				roads.pre[turn.lane].push_back(i);
		}
	}
	for (auto &pre : roads.pre) {
		std::sort(pre.begin(), pre.end());
		pre.erase(std::unique(pre.begin(), pre.end()), pre.end());
	}
	return roads;
}

arnis::element_processing::fm_police::JavaSetup CarNetwork::police_setup(
		const arnis::element_processing::fm_police::Chase &chase) const
{
	using namespace arnis::element_processing::fm_police;
	constexpr double REFUGE_ROAD = 80.0;
	const auto road = [this](double x, double z) -> std::optional<std::array<double, 3>> {
		const Waypoint *best = nullptr;
		double best_distance = std::numeric_limits<double>::infinity();
		for (const auto &segment : segments_) {
			if (!segment.carries_cars())
				continue;
			for (const auto &point : segment.points) {
				const double distance = std::hypot(point.x - x, point.z - z);
				if (distance <= REFUGE_ROAD && distance < best_distance) {
					best = &point;
					best_distance = distance;
				}
			}
		}
		if (!best)
			return std::nullopt;
		return std::array<double, 3>{
				datapack::macro_coord(best->x), best->y, datapack::macro_coord(best->z)};
	};

	JavaSetup setup;
	setup.size = size_;
	setup.scale = scale_;
	setup.geometry = java_geometry(size_);
	setup.refuges = pick_refuges(chase.on_map, chase.spawn, road);
	setup.roads = police_roads();
	return setup;
}

namespace
{
std::optional<std::int32_t> lower(
		std::optional<std::int32_t> a, std::optional<std::int32_t> b)
{
	if (a && b)
		return std::min(*a, *b);
	return a ? a : b;
}

void refine(double a, double b, const std::function<double(double)> &y_at, unsigned depth,
		std::vector<Mark> &out)
{
	if (depth >= 6 || b - a < 3.0)
		return;
	const auto pieces = static_cast<std::size_t>(std::ceil((b - a) / MAX_SPAN));
	if (pieces > 1) {
		const double step = (b - a) / pieces;
		for (std::size_t j = 0; j < pieces; ++j) {
			const double end = a + step * (j + 1);
			refine(end - step, end, y_at, depth + 1, out);
			if (j + 1 < pieces)
				out.push_back({end, std::nullopt, std::nullopt});
		}
		return;
	}
	const double mid = (a + b) * 0.5;
	if (std::abs(y_at(mid) - (y_at(a) + y_at(b)) * 0.5) >= 1.0) {
		refine(a, mid, y_at, depth + 1, out);
		out.push_back({mid, std::nullopt, std::nullopt});
		refine(mid, b, y_at, depth + 1, out);
	}
}

std::vector<std::tuple<double, double, double>> curve(std::pair<double, double> from,
		std::pair<double, double> c1, std::pair<double, double> c2,
		std::pair<double, double> to)
{
	constexpr std::size_t FINE = 128;
	const auto at = [&](double t) {
		const double u = 1.0 - t;
		const auto bezier = [&](double p0, double p1, double p2, double p3) {
			return u * u * u * p0 + 3.0 * u * u * t * p1 + 3.0 * u * t * t * p2 +
				   t * t * t * p3;
		};
		return std::pair{bezier(from.first, c1.first, c2.first, to.first),
				bezier(from.second, c1.second, c2.second, to.second)};
	};
	const auto gap = [](auto p, auto q) {
		return std::hypot(p.first - q.first, p.second - q.second);
	};
	std::vector<std::tuple<double, double, double>> out;
	auto last = from;
	auto was = from;
	std::optional<std::pair<double, double>> heading;
	double turned = 0.0, run = 0.0;
	for (std::size_t k = 1; k < FINE; ++k) {
		const double t = static_cast<double>(k) / FINE;
		const auto p = at(t);
		run += gap(p, was);
		if (const auto h = unit(p.first - was.first, p.second - was.second)) {
			if (heading)
				turned += std::acos(std::clamp(
								  heading->first * h->first + heading->second * h->second,
								  -1.0, 1.0)) *
						  180.0 / std::numbers::pi;
			heading = h;
		}
		was = p;
		if ((turned >= 25.0 || run >= 4.0) && gap(p, last) >= 0.5 && gap(p, to) >= 0.5) {
			out.emplace_back(p.first, p.second, t);
			last = p;
			turned = run = 0.0;
		}
	}
	return out;
}

std::tuple<double, double, double> turn_round_shape(double gap, double radius)
{
	const double r = std::max(radius, gap / 2.0);
	const double swing = r - gap / 2.0;
	const double run = swing > 0.25 ? std::max(3.0 * swing, 1.5) : 0.0;
	return {r, swing, run};
}

double turn_round_reach(double gap, double radius)
{
	const auto [r, swing, run] = turn_round_shape(gap, radius);
	(void)swing;
	return run + r;
}

std::vector<std::tuple<double, double, double>> turn_round(std::pair<double, double> a,
		std::pair<double, double> h, std::pair<double, double> meet, double radius)
{
	const double across =
			(meet.first - a.first) * -h.second + (meet.second - a.second) * h.first;
	const std::pair<double, double> n =
			across >= 0.0 ? std::pair{-h.second, h.first} : std::pair{h.second, -h.first};
	const double gap = std::abs(across);
	const auto [r, swing, run] = turn_round_shape(gap, radius);
	const auto at = [&](double along, double side) {
		return std::pair{a.first + h.first * along + n.first * side,
				a.second + h.second * along + n.second * side};
	};
	const auto bend = [](auto from, auto c1, auto c2, auto to) {
		return curve(from, c1, c2, to);
	};
	std::vector<std::pair<double, double>> path{a};
	if (run > 0.0) {
		auto first = bend(a, at(run / 2.0, 0.0), at(run / 2.0, -swing), at(run, -swing));
		for (const auto &[x, z, _] : first)
			path.emplace_back(x, z);
	}
	for (int k = 0; k <= 8; ++k) {
		const double t = std::numbers::pi * k / 8.0;
		path.push_back(at(run + r * std::sin(t), gap / 2.0 - r * std::cos(t)));
	}
	if (run > 0.0) {
		auto last = bend(at(run, gap + swing), at(run / 2.0, gap + swing),
				at(run / 2.0, gap), at(0.0, gap));
		for (const auto &[x, z, _] : last)
			path.emplace_back(x, z);
	}
	path.push_back(meet);
	path.erase(std::unique(path.begin(), path.end(),
					   [](const auto &p, const auto &q) {
						   return std::hypot(p.first - q.first, p.second - q.second) <
								  0.5;
					   }),
			path.end());
	double total = 0.0;
	for (std::size_t k = 1; k < path.size(); ++k)
		total += std::hypot(
				path[k].first - path[k - 1].first, path[k].second - path[k - 1].second);
	double along = 0.0;
	std::vector<std::tuple<double, double, double>> result;
	for (std::size_t k = 1; k + 1 < path.size(); ++k) {
		along += std::hypot(
				path[k].first - path[k - 1].first, path[k].second - path[k - 1].second);
		result.emplace_back(path[k].first, path[k].second, along / std::max(total, 1e-9));
	}
	return result;
}

void tidy(Segment &segment, double radius)
{
	const auto dir = [](const Waypoint &p, const Waypoint &q) {
		return unit(q.x - p.x, q.z - p.z);
	};
	const auto gap = [](const Waypoint &p, const Waypoint &q) {
		return std::hypot(q.x - p.x, q.z - p.z);
	};
	const auto turn = [&](std::size_t k) {
		if (k == 0 || k + 1 >= segment.points.size())
			return 180.0;
		const auto a = dir(segment.points[k - 1], segment.points[k]);
		const auto b = dir(segment.points[k], segment.points[k + 1]);
		if (!a || !b)
			return 180.0;
		return std::acos(std::clamp(
					   a->first * b->first + a->second * b->second, -1.0, 1.0)) *
			   180.0 / std::numbers::pi;
	};
	for (;;) {
		std::optional<std::size_t> remove;
		for (std::size_t k = 1; k + 1 < segment.points.size(); ++k)
			if (!segment.points[k].stop && turn(k) > 120.0 &&
					std::min(gap(segment.points[k - 1], segment.points[k]),
							gap(segment.points[k], segment.points[k + 1])) < 3.0) {
				remove = k;
				break;
			}
		if (!remove)
			break;
		const auto gone = segment.points[*remove];
		segment.points.erase(segment.points.begin() + *remove);
		segment.arcs.erase(segment.arcs.begin() + *remove);
		segment.points[*remove].cap = lower(segment.points[*remove].cap, gone.cap);
	}
	const auto old = std::move(segment.points);
	const auto old_arcs = std::move(segment.arcs);
	segment.points.clear();
	segment.arcs.clear();
	for (std::size_t k = 0; k < old.size(); ++k) {
		const auto p = old[k];
		const double s = k < old_arcs.size() ? old_arcs[k] : 0.0;
		std::optional<
				std::tuple<std::pair<double, double>, std::pair<double, double>, double>>
				corner;
		if (k > 0 && k + 1 < old.size() && !p.stop) {
			const auto a = dir(old[k - 1], p);
			const auto b = dir(p, old[k + 1]);
			if (a && b) {
				double d = std::min(
						0.45 * std::min(gap(old[k - 1], p), gap(p, old[k + 1])), 3.0);
				const bool hairpin = turn(k) > 150.0;
				if (hairpin) {
					const double legs = std::min(gap(old[k - 1], p), gap(p, old[k + 1]));
					d = std::max(d,
							std::min(0.45 * legs, turn_round_reach(0.0, radius) - 1.0));
				}
				if (turn(k) > 40.0 && d >= 0.5)
					corner = std::tuple{*a, *b, d};
			}
		}
		if (!corner) {
			segment.points.push_back(p);
			segment.arcs.push_back(s);
			continue;
		}
		const auto &[a, b, d] = *corner;
		const std::pair from{p.x - a.first * d, p.z - a.second * d};
		const std::pair to{p.x + b.first * d, p.z + b.second * d};
		const bool hairpin = turn(k) > 150.0;
		std::vector<std::tuple<double, double, double>> points{
				{from.first, from.second, 0.0}};
		if (!hairpin) {
			const double r = d * 2.0 / 3.0;
			const std::pair c1{from.first + a.first * r, from.second + a.second * r};
			const std::pair c2{to.first - b.first * r, to.second - b.second * r};
			auto mid = curve(from, c1, c2, to);
			points.insert(points.end(), mid.begin(), mid.end());
		} else {
			const double across = std::abs((to.first - from.first) * -a.second +
										   (to.second - from.second) * a.first);
			double r = radius;
			while (r > 0.5 && turn_round_reach(across, r) > d + 1.0)
				r -= 0.25;
			auto around = turn_round(from, a, to, r);
			points.insert(points.end(), around.begin(), around.end());
		}
		points.emplace_back(to.first, to.second, 1.0);
		for (const auto &[x, z, t] : points) {
			segment.points.push_back({std::round(x * 10.0) / 10.0, p.y,
					std::round(z * 10.0) / 10.0, p.stop, p.cap, p.holds});
			segment.arcs.push_back(s + d * (2.0 * t - 1.0));
		}
	}
}

void pace(Segment &segment)
{
	for (std::size_t k = 2; k < segment.points.size(); ++k) {
		const auto &a = segment.points[k - 2];
		const auto &b = segment.points[k - 1];
		const auto &c = segment.points[k];
		const auto into = unit(b.x - a.x, b.z - a.z);
		const auto out = unit(c.x - b.x, c.z - b.z);
		if (!into || !out ||
				into->first * out->first + into->second * out->second >
						std::cos(30.0 * std::numbers::pi / 180.0))
			continue;
		const auto room =
				static_cast<std::int32_t>(std::hypot(c.x - b.x, c.z - b.z) * 950.0);
		const auto cap = std::max(room, 100);
		if (cap < segment.speed)
			segment.points[k].cap = lower(segment.points[k].cap, cap);
	}
}

std::uint64_t hash(std::uint64_t a, std::uint64_t b)
{
	std::uint64_t h = a * 0x9E3779B97F4A7C15ULL ^ b * 0xC2B2AE3D27D4EB4FULL;
	h ^= h >> 29;
	h *= 0xBF58476D1CE4E5B9ULL;
	return h ^ (h >> 32);
}

template <typename T, std::size_t N>
T pick(const std::array<std::pair<T, std::uint32_t>, N> &choices, std::uint64_t roll)
{
	std::uint32_t total = 0;
	for (const auto &choice : choices)
		total += choice.second;
	std::uint32_t at = static_cast<std::uint32_t>(roll % total);
	for (const auto &choice : choices) {
		if (at < choice.second)
			return choice.first;
		at -= choice.second;
	}
	return choices.front().first;
}

bool usable(const Segment &segment)
{
	return segment.points.size() >= 2;
}

enum class Light
{
	None,
	Head,
	Tail
};

struct ModelPart
{
	std::string block;
	std::array<float, 3> size{};
	std::array<float, 3> corner{};
	Light light{Light::None};
};

std::vector<ModelPart> body_parts(VehicleKind kind, const std::string &colour)
{
	float length, width, axle, wheel, lights;
	switch (kind) {
	case VehicleKind::Sedan:
		length = 4.6f;
		width = 1.82f;
		axle = 0.95f;
		wheel = 0.64f;
		lights = 0.66f;
		break;
	case VehicleKind::Hatchback:
		length = 4.0f;
		width = 1.76f;
		axle = 0.75f;
		wheel = 0.62f;
		lights = 0.68f;
		break;
	case VehicleKind::Estate:
		length = 4.7f;
		width = 1.8f;
		axle = 1.0f;
		wheel = 0.64f;
		lights = 0.68f;
		break;
	case VehicleKind::Suv:
		length = 4.5f;
		width = 1.86f;
		axle = 0.95f;
		wheel = 0.74f;
		lights = 0.78f;
		break;
	case VehicleKind::City:
		length = 3.6f;
		width = 1.65f;
		axle = 0.7f;
		wheel = 0.6f;
		lights = 0.66f;
		break;
	case VehicleKind::Van:
		length = 4.9f;
		width = 1.95f;
		axle = 0.85f;
		wheel = 0.68f;
		lights = 0.75f;
		break;
	case VehicleKind::Pickup:
		length = 5.3f;
		width = 1.95f;
		axle = 1.0f;
		wheel = 0.74f;
		lights = 0.78f;
		break;
	case VehicleKind::Truck:
		length = 7.6f;
		width = 2.4f;
		axle = 1.25f;
		wheel = 0.95f;
		lights = 0.8f;
		break;
	case VehicleKind::Bus:
		length = 10.0f;
		width = 2.5f;
		axle = 2.2f;
		wheel = 0.98f;
		lights = 0.8f;
		break;
	}
	const auto part = [](std::string block, std::array<float, 3> size,
							  std::array<float, 3> corner, Light light = Light::None) {
		return ModelPart{std::move(block), size, corner, light};
	};
	const auto wheels = [&](float z) {
		return part("minecraft:black_concrete", {width + 0.08f, wheel, wheel},
				{-(width + 0.08f) / 2.0f, 0.0f, z - wheel / 2.0f});
	};
	const auto lamp = [&](const char *block, float z, Light light) {
		return part(block, {width - 0.3f, 0.13f, 0.04f},
				{-(width - 0.3f) / 2.0f, lights, z}, light);
	};
	const auto plate = [&](float z) {
		return part("minecraft:white_concrete", {0.52f, 0.11f, 0.02f},
				{-0.26f, lights - 0.2f, z});
	};
	std::vector<ModelPart> out{wheels(length / 2.0f - axle),
			wheels(-length / 2.0f + axle),
			lamp("minecraft:white_concrete", length / 2.0f, Light::Head),
			lamp("minecraft:red_concrete", -length / 2.0f - 0.04f, Light::Tail),
			plate(length / 2.0f), plate(-length / 2.0f - 0.02f)};
	if (kind == VehicleKind::Sedan || kind == VehicleKind::Estate ||
			kind == VehicleKind::Suv || kind == VehicleKind::City) {
		const float body_height = kind == VehicleKind::Suv ? 0.95f : 0.72f;
		const float roof_height = kind == VehicleKind::Suv ? 1.68f : 1.43f;
		const float cabin_length = kind == VehicleKind::City ? 1.85f : 2.3f;
		const float cabin_z = kind == VehicleKind::Estate ? -1.15f
							  : kind == VehicleKind::City ? -1.05f
														  : -1.3f;
		out.push_back(part(colour, {width, body_height, length},
				{-width / 2.0f, 0.22f, -length / 2.0f}));
		out.push_back(part("minecraft:tinted_glass", {width - 0.2f, 0.52f, cabin_length},
				{-(width - 0.2f) / 2.0f, body_height + 0.12f, cabin_z}));
		out.push_back(part(colour, {width - 0.18f, 0.07f, cabin_length - 0.3f},
				{-(width - 0.18f) / 2.0f, roof_height, cabin_z + 0.1f}));
	} else if (kind == VehicleKind::Hatchback) {
		out.push_back(part(
				colour, {width, 0.72f, length}, {-width / 2.0f, 0.22f, -length / 2.0f}));
		out.push_back(part("minecraft:tinted_glass", {width - 0.18f, 0.56f, 2.3f},
				{-(width - 0.18f) / 2.0f, 0.94f, -1.78f}));
		out.push_back(part(colour, {width - 0.16f, 0.07f, 2.1f},
				{-(width - 0.16f) / 2.0f, 1.47f, -1.72f}));
	} else if (kind == VehicleKind::Van) {
		out.push_back(part(
				colour, {width, 1.5f, length}, {-width / 2.0f, 0.3f, -length / 2.0f}));
		out.push_back(part("minecraft:tinted_glass", {width + 0.04f, 0.55f, 1.0f},
				{-(width + 0.04f) / 2.0f, 1.15f, length / 2.0f - 0.98f}));
	} else if (kind == VehicleKind::Pickup) {
		out.push_back(part(
				colour, {width, 0.62f, length}, {-width / 2.0f, 0.36f, -length / 2.0f}));
		out.push_back(part("minecraft:tinted_glass", {width - 0.2f, 0.56f, 2.1f},
				{-(width - 0.2f) / 2.0f, 0.98f, -0.4f}));
		out.push_back(part(colour, {width - 0.18f, 0.07f, 1.9f},
				{-(width - 0.18f) / 2.0f, 1.54f, -0.3f}));
	} else if (kind == VehicleKind::Truck) {
		out.push_back(part(colour, {width, 1.95f, 1.95f},
				{-width / 2.0f, 0.55f, length / 2.0f - 1.95f}));
		out.push_back(part("minecraft:tinted_glass", {width + 0.04f, 0.62f, 0.95f},
				{-(width + 0.04f) / 2.0f, 1.65f, length / 2.0f - 0.93f}));
		out.push_back(part("minecraft:light_gray_concrete", {width + 0.06f, 2.4f, 5.5f},
				{-(width + 0.06f) / 2.0f, 0.85f, -length / 2.0f}));
	} else if (kind == VehicleKind::Bus) {
		out.push_back(part(
				colour, {width, 2.55f, length}, {-width / 2.0f, 0.35f, -length / 2.0f}));
		out.push_back(
				part("minecraft:tinted_glass", {width + 0.04f, 0.95f, length - 0.28f},
						{-(width + 0.04f) / 2.0f, 1.5f, -length / 2.0f + 0.3f}));
	}
	std::vector<train_bodies::Part> boxes;
	boxes.reserve(out.size());
	for (const auto &part : out)
		boxes.push_back(
				{part.block, part.size, part.corner, 0.0f, part.light != Light::None});
	train_bodies::apart(boxes);
	for (std::size_t i = 0; i < out.size(); ++i) {
		out[i].size = boxes[i].size;
		out[i].corner = boxes[i].corner;
	}
	return out;
}

const char *kind_name(VehicleKind kind)
{
	switch (kind) {
	case VehicleKind::Sedan:
		return "sedan";
	case VehicleKind::Hatchback:
		return "hatchback";
	case VehicleKind::Estate:
		return "estate";
	case VehicleKind::Suv:
		return "suv";
	case VehicleKind::City:
		return "city";
	case VehicleKind::Van:
		return "van";
	case VehicleKind::Pickup:
		return "pickup";
	case VehicleKind::Truck:
		return "truck";
	case VehicleKind::Bus:
		return "bus";
	}
	return "sedan";
}

std::string_view vehicle_model_name(VehicleKind kind)
{
	switch (kind) {
	case VehicleKind::Sedan:
		return "car_sedan";
	case VehicleKind::Hatchback:
		return "car_hatchback";
	case VehicleKind::Estate:
		return "car_estate";
	case VehicleKind::Suv:
		return "car_suv";
	case VehicleKind::City:
		return "car_city";
	case VehicleKind::Van:
		return "car_van";
	case VehicleKind::Pickup:
		return "car_pickup";
	case VehicleKind::Truck:
		return "car_truck";
	case VehicleKind::Bus:
		return "car_bus";
	}
	return "car_sedan";
}

std::optional<VehicleKind> vehicle_kind_for_model(std::string_view model)
{
	for (const auto &[kind, weight] : KINDS) {
		(void)weight;
		if (kind != VehicleKind::Truck && kind != VehicleKind::Bus &&
				vehicle_model_name(kind) == model)
			return kind;
	}
	return std::nullopt;
}

std::span<const std::pair<std::string_view, std::uint32_t>> vehicle_colours(
		VehicleKind kind)
{
	switch (kind) {
	case VehicleKind::Van:
		return VAN_COLOURS;
	case VehicleKind::Pickup:
		return PICKUP_COLOURS;
	case VehicleKind::Truck:
		return TRUCK_COLOURS;
	case VehicleKind::Bus:
		return BUS_COLOURS;
	default:
		return CAR_COLOURS;
	}
}

std::string_view vehicle_colour(VehicleKind kind, std::uint64_t roll)
{
	const auto colours = vehicle_colours(kind);
	std::uint32_t total = 0;
	for (const auto &choice : colours)
		total += choice.second;
	auto at = static_cast<std::uint32_t>(roll % total);
	for (const auto &choice : colours) {
		if (at < choice.second)
			return choice.first;
		at -= choice.second;
	}
	return colours.front().first;
}

bool is_long(VehicleKind kind)
{
	return kind == VehicleKind::Truck || kind == VehicleKind::Bus;
}

std::pair<double, double> driving_size(VehicleKind kind)
{
	switch (kind) {
	case VehicleKind::Sedan:
		return {4.6, 1.82};
	case VehicleKind::Hatchback:
		return {4.0, 1.76};
	case VehicleKind::Estate:
		return {4.7, 1.8};
	case VehicleKind::Suv:
		return {4.5, 1.86};
	case VehicleKind::City:
		return {3.6, 1.65};
	case VehicleKind::Van:
		return {4.9, 1.95};
	case VehicleKind::Pickup:
		return {5.3, 1.95};
	case VehicleKind::Truck:
		return {7.6, 2.4};
	case VehicleKind::Bus:
		return {10.0, 2.5};
	}
	return {4.6, 1.82};
}

std::pair<double, double> seat(VehicleKind kind)
{
	switch (kind) {
	case VehicleKind::Sedan:
		return {0.4, 1.15};
	case VehicleKind::Hatchback:
		return {0.1, 1.2};
	case VehicleKind::Estate:
		return {0.3, 1.15};
	case VehicleKind::Suv:
		return {0.25, 1.35};
	case VehicleKind::City:
		return {0.05, 1.2};
	case VehicleKind::Van:
		return {1.25, 1.42};
	case VehicleKind::Pickup:
		return {0.95, 1.28};
	case VehicleKind::Truck:
		return {2.7, 1.95};
	case VehicleKind::Bus:
		return {3.9, 2.0};
	}
	return {0.4, 1.15};
}

std::pair<float, float> hitbox(VehicleKind kind)
{
	switch (kind) {
	case VehicleKind::Sedan:
		return {2.4f, 1.45f};
	case VehicleKind::Hatchback:
		return {2.4f, 1.5f};
	case VehicleKind::Estate:
		return {2.4f, 1.5f};
	case VehicleKind::Suv:
		return {2.5f, 1.7f};
	case VehicleKind::City:
		return {2.4f, 1.5f};
	case VehicleKind::Van:
		return {2.6f, 1.8f};
	case VehicleKind::Pickup:
		return {2.6f, 1.6f};
	case VehicleKind::Truck:
		return {3.0f, 2.7f};
	case VehicleKind::Bus:
		return {3.0f, 2.6f};
	}
	return {2.4f, 1.45f};
}

std::string colour_name(std::string_view block)
{
	constexpr std::string_view prefix = "minecraft:";
	constexpr std::string_view suffix = "_concrete";
	if (block.starts_with(prefix))
		block.remove_prefix(prefix.size());
	if (block.ends_with(suffix))
		block.remove_suffix(suffix.size());
	return std::string(block);
}

std::string body_name(VehicleKind kind, std::string_view colour)
{
	return std::string("car_") + kind_name(kind) + "_" + colour_name(colour);
}

std::vector<std::pair<VehicleKind, std::string_view>> all_bodies()
{
	std::vector<std::pair<VehicleKind, std::string_view>> out;
	out.reserve((CAR_COLOURS.size() * 2) + VAN_COLOURS.size());
	for (const auto &[kind, _] : KINDS) {
		for (const auto &[colour, weight] : vehicle_colours(kind)) {
			(void)weight;
			out.emplace_back(kind, colour);
		}
	}
	return out;
}

std::vector<std::string> respawn_colours(
		const std::span<const std::pair<std::string_view, std::uint32_t>> &colours)
{
	std::vector<std::string> out;
	for (const auto &[colour, weight] : colours)
		for (std::uint32_t i = 0; i < (weight + 3) / 4; ++i)
			out.push_back(colour_name(colour));
	return out;
}

template <typename Range>
std::string comma_list(const Range &values)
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

std::optional<std::pair<std::size_t, double>> entry(
		const std::vector<Waypoint> &from, const std::vector<Waypoint> &to)
{
	if (from.size() < 2 || to.empty())
		return std::nullopt;
	const auto &end = from.back();
	std::optional<std::pair<double, double>> heading;
	for (std::size_t k = from.size() - 1; k > 0 && !heading; --k)
		heading = unit(end.x - from[k - 1].x, end.z - from[k - 1].z);
	if (!heading)
		return std::nullopt;
	const auto turn = [](auto a, auto b) {
		return std::acos(std::clamp(a.first * b.first + a.second * b.second, -1.0, 1.0)) *
			   180.0 / std::numbers::pi;
	};
	const auto fits =
			[&](std::size_t e,
					double room) -> std::optional<std::pair<std::size_t, double>> {
		const double dx = to[e].x - end.x, dz = to[e].z - end.z;
		const double length = std::hypot(dx, dz);
		const auto leg =
				length >= room && length <= CROSSING_REACH ? unit(dx, dz) : std::nullopt;
		if (!leg)
			return std::nullopt;
		const double onto = turn(*heading, *leg);
		double on = 0.0;
		if (e + 1 < to.size())
			if (const auto next = unit(to[e + 1].x - to[e].x, to[e + 1].z - to[e].z))
				on = turn(*leg, *next);
		if (onto < 90.0 && on <= 90.0 && onto + on <= ENTRY_TURN_DEG)
			return std::pair{e, onto + on};
		return std::nullopt;
	};
	for (double room : {1.0, 0.0})
		for (std::size_t e = 0; e < to.size(); ++e)
			if (const auto result = fits(e, room))
				return result;
	return std::nullopt;
}

bool bend_into(std::vector<Segment> &segments, std::size_t i, std::size_t j,
		const ::XZBBox &world, double turn_radius,
		const std::function<std::int32_t(double)> &speed_at)
{
	if (i >= segments.size() || j >= segments.size())
		return false;
	const auto &segment = segments[i];
	if (segment.points.size() < 2 || segments[j].points.empty())
		return false;
	const auto a = segment.points.back();
	std::optional<std::pair<double, double>> heading;
	for (std::size_t k = segment.points.size() - 1; k > 0 && !heading; --k)
		heading = unit(a.x - segment.points[k - 1].x, a.z - segment.points[k - 1].z);
	if (!heading)
		return false;
	const auto &to = segments[j].points;
	const auto along = [&](std::size_t k) -> std::optional<std::pair<double, double>> {
		if (to.size() < 2)
			return std::nullopt;
		const std::size_t p = k + 1 < to.size() ? k : k - 1;
		return unit(to[p + 1].x - to[p].x, to[p + 1].z - to[p].z);
	};
	const auto first_out = along(0);
	if (!first_out)
		return false;
	const double turn = std::acos(std::clamp(heading->first * first_out->first +
													 heading->second * first_out->second,
								-1.0, 1.0)) *
						180.0 / std::numbers::pi;
	std::optional<std::pair<std::size_t, double>> keep;
	std::optional<std::uint8_t> held_stop;
	std::optional<std::uint8_t> held_holds;
	Waypoint start = a;
	auto start_heading = *heading;
	if (turn > 150.0) {
		const auto &b = to.front();
		const double gap =
				std::abs((b.x - a.x) * -heading->second + (b.z - a.z) * heading->first);
		const double first = segment.arcs.empty() ? 0.0 : segment.arcs.front();
		const double last = segment.arcs.empty() ? 0.0 : segment.arcs.back();
		const double shift = std::clamp(turn_round_reach(gap, turn_radius) - 1.0, 0.0,
				std::max(last - first - 0.5, 0.0));
		const double at = last - shift;
		auto arc_it = std::lower_bound(segment.arcs.begin(), segment.arcs.end(), at);
		std::size_t k = static_cast<std::size_t>(arc_it - segment.arcs.begin());
		k = std::clamp<std::size_t>(k, 1, segment.points.size() - 1);
		const auto &p = segment.points[k - 1];
		const auto &q = segment.points[k];
		const double span = segment.arcs[k] - segment.arcs[k - 1];
		const double t = span > 0.0
								 ? std::clamp((at - segment.arcs[k - 1]) / span, 0.0, 1.0)
								 : 1.0;
		start = {p.x + (q.x - p.x) * t, p.y + (q.y - p.y) * t, p.z + (q.z - p.z) * t,
				std::nullopt, q.cap};
		if (const auto h = unit(q.x - p.x, q.z - p.z))
			start_heading = *h;
		keep = std::pair{k, at};
		for (std::size_t n = k; n < segment.points.size(); ++n)
			if (segment.points[n].stop) {
				held_stop = segment.points[n].stop;
				held_holds = segment.points[n].holds;
				break;
			}
	}
	Waypoint meet;
	std::pair<double, double> out;
	bool onto_meet = false;
	if (turn > 150.0) {
		const auto &b = to.front();
		const double back = std::clamp(
				(b.x - start.x) * first_out->first + (b.z - start.z) * first_out->second,
				0.0, 30.0);
		meet = {b.x - first_out->first * back, b.y, b.z - first_out->second * back,
				std::nullopt, std::nullopt};
		out = *first_out;
		onto_meet = back > 0.5;
	} else {
		std::size_t k = to.size() - 1;
		for (std::size_t candidate = 0; candidate < to.size(); ++candidate) {
			const double dx = to[candidate].x - start.x, dz = to[candidate].z - start.z;
			const auto direction = along(candidate);
			if (std::hypot(dx, dz) >= 3.0 && direction &&
					dx * direction->first + dz * direction->second > 0.0) {
				k = candidate;
				break;
			}
		}
		const auto direction = along(k);
		if (!direction)
			return false;
		meet = to[k];
		out = *direction;
	}
	const auto raw_cap = speed_at(std::max(70.0 - 0.6 * turn, U_TURN_KMH));
	const std::optional<std::int32_t> cap =
			raw_cap < segment.speed ? std::optional<std::int32_t>(raw_cap) : std::nullopt;
	std::vector<std::tuple<double, double, double>> points;
	if (turn > 150.0) {
		points = turn_round(
				{start.x, start.z}, start_heading, {meet.x, meet.z}, turn_radius);
	} else {
		const double reach = std::clamp(
				std::hypot(meet.x - start.x, meet.z - start.z) * 2.0 / 3.0, 1.0, 5.0);
		points = curve({start.x, start.z},
				{start.x + start_heading.first * reach,
						start.z + start_heading.second * reach},
				{meet.x - out.first * reach, meet.z - out.second * reach},
				{meet.x, meet.z});
	}
	if (onto_meet)
		points.emplace_back(meet.x, meet.z, 1.0);
	if (keep)
		points.insert(points.begin(), {start.x, start.z, 0.0});
	double arc = keep ? keep->second : (segment.arcs.empty() ? 0.0 : segment.arcs.back());
	std::pair<double, double> previous{start.x, start.z};
	std::vector<std::pair<Waypoint, double>> added;
	for (const auto &[x, z, t] : points) {
		if (!world.contains(static_cast<std::int32_t>(std::floor(x)),
					static_cast<std::int32_t>(std::floor(z))))
			return false;
		arc += std::hypot(x - previous.first, z - previous.second);
		previous = {x, z};
		added.push_back({{std::round(x * 10.0) / 10.0, start.y + (meet.y - start.y) * t,
								 std::round(z * 10.0) / 10.0, std::nullopt, cap},
				arc});
	}
	if (!added.empty()) {
		added.front().first.stop = held_stop;
		added.front().first.holds = held_holds;
	}
	auto &result = segments[i];
	if (keep) {
		result.points.resize(keep->first);
		result.arcs.resize(keep->first);
	}
	for (const auto &[point, distance] : added) {
		result.points.push_back(point);
		result.arcs.push_back(distance);
	}
	return true;
}

void link(std::vector<Segment> &segments, const std::vector<Lane> &lanes,
		const ::XZBBox &world, const std::function<std::int32_t(double)> &speed_at,
		Reach reach)
{
	std::unordered_map<std::uint64_t, std::vector<std::size_t>> starting;
	for (std::size_t i = 0; i < lanes.size() && i < segments.size(); ++i)
		if (usable(segments[i]) && !lanes[i].nodes.empty())
			starting[lanes[i].nodes.front()->id].push_back(i);
	std::vector<std::vector<std::size_t>> ways_on(lanes.size());
	const auto goes_back = [&](std::size_t i, std::size_t j) {
		return lanes[i].piece == lanes[j].piece && lanes[i].backward != lanes[j].backward;
	};
	const auto keep_to_nearest = [&](std::size_t i, std::vector<std::size_t> next) {
		const auto &end = segments[i].points.back();
		const auto gap = [&](std::size_t j) {
			if (segments[j].points.empty())
				return std::numeric_limits<double>::max();
			const auto &start = segments[j].points.front();
			return std::hypot(start.x - end.x, start.z - end.z);
		};
		std::stable_sort(next.begin(), next.end(),
				[&](std::size_t a, std::size_t b) { return gap(a) < gap(b); });
		std::set<std::pair<std::size_t, bool>> seen;
		next.erase(std::remove_if(next.begin(), next.end(),
						   [&](std::size_t j) {
							   return !seen.emplace(lanes[j].piece, lanes[j].backward)
											   .second;
						   }),
				next.end());
		return next;
	};
	for (std::size_t i = 0; i < lanes.size() && i < segments.size(); ++i) {
		const auto &lane = lanes[i];
		if (lane.nodes.empty() || !usable(segments[i]))
			continue;
		const auto found = starting.find(lane.nodes.back()->id);
		if (found != starting.end()) {
			std::vector<std::size_t> next;
			for (const auto j : found->second)
				if (!goes_back(i, j))
					next.push_back(j);
			ways_on[i] = keep_to_nearest(i, std::move(next));
		}
		if (ways_on[i].empty() && segments[i].turns_back && lane.reverse &&
				*lane.reverse < segments.size() && usable(segments[*lane.reverse]))
			ways_on[i].push_back(*lane.reverse);
	}
	const auto lane_length = [](const Segment &segment) {
		return segment.arcs.empty() ? 0.0 : segment.arcs.back() - segment.arcs.front();
	};
	for (auto &segment : segments)
		segment.stub = segment.turns_back && lane_length(segment) < reach.stub;
	std::vector<bool> short_lane(segments.size());
	for (std::size_t i = 0; i < segments.size(); ++i) {
		const auto &arcs = segments[i].arcs;
		short_lane[i] =
				(arcs.empty() ? 0.0 : arcs.back()) - (arcs.empty() ? 0.0 : arcs.front()) <
				SHORT_LANE;
	}
	for (std::size_t i = 0; i < lanes.size() && i < segments.size(); ++i) {
		std::vector<std::size_t> next;
		bool through_short = false;
		std::vector<std::pair<std::size_t, unsigned>> todo;
		for (const auto &j : ways_on[i])
			todo.emplace_back(j, 0);
		while (!todo.empty()) {
			const auto [j, depth] = todo.back();
			todo.pop_back();
			if (j >= segments.size())
				continue;
			if (short_lane[j] && depth < 3 && !ways_on[j].empty()) {
				through_short = true;
				for (const auto &k : ways_on[j])
					if (k != i && !goes_back(i, k))
						todo.emplace_back(k, depth + 1);
			} else if (std::find(next.begin(), next.end(), j) == next.end()) {
				next.push_back(j);
			}
		}
		if (std::any_of(next.begin(), next.end(),
					[&](auto j) { return j < segments.size() && !segments[j].stub; }))
			next.erase(std::remove_if(next.begin(), next.end(),
							   [&](auto j) {
								   return j < segments.size() && segments[j].stub;
							   }),
					next.end());
		std::vector<std::pair<std::size_t, std::optional<std::pair<std::size_t, double>>>>
				entries;
		for (const auto &j : next)
			entries.emplace_back(j, entry(segments[i].points, segments[j].points));
		std::vector<std::pair<std::size_t, std::size_t>> forward;
		for (const auto &[j, e] : entries)
			if (e)
				forward.emplace_back(j, e->first);
		std::vector<std::pair<std::size_t, std::size_t>> turns;
		if (entries.size() == 1 &&
				(!entries[0].second || entries[0].second->second > SHARP_DEG)) {
			const auto j = entries[0].first;
			if (bend_into(segments, i, j, world, reach.turn_round, speed_at)) {
				const auto e = entry(segments[i].points, segments[j].points);
				turns.emplace_back(j, e ? e->first : 0);
			} else {
				turns = forward;
			}
		} else if (forward.empty()) {
			// If every exit is too sharp to enter, curve onto the gentlest rather
			// than making the vehicle turn in place at the junction.
			std::optional<std::size_t> gentlest;
			double gentlest_angle = std::numeric_limits<double>::infinity();
			const auto heading = [](const std::vector<Waypoint> &points) {
				for (std::size_t k = points.size(); k > 1; --k)
					if (const auto d = unit(points[k - 1].x - points[k - 2].x,
								points[k - 1].z - points[k - 2].z))
						return d;
				return std::optional<std::pair<double, double>>{};
			};
			const auto incoming = heading(segments[i].points);
			for (const auto j : next) {
				if (j >= segments.size())
					continue;
				const auto outgoing = heading(segments[j].points);
				if (!incoming || !outgoing)
					continue;
				const double angle =
						std::acos(std::clamp(incoming->first * outgoing->first +
													 incoming->second * outgoing->second,
								-1.0, 1.0));
				if (angle < gentlest_angle) {
					gentlest = j;
					gentlest_angle = angle;
				}
			}
			if (gentlest && bend_into(segments, i, *gentlest, world, reach.turn_round,
									speed_at)) {
				const auto e = entry(segments[i].points, segments[*gentlest].points);
				turns.emplace_back(*gentlest, e ? e->first : 0);
			} else {
				for (const auto &[j, e] : entries)
					turns.emplace_back(j, 0);
			}
		} else {
			turns = forward;
		}
		const auto end =
				segments[i].points.empty() ? nullptr : &segments[i].points.back();
		for (const auto &[j, e] : turns) {
			const auto target = j < segments.size() && e < segments[j].points.size()
										? &segments[j].points[e]
										: nullptr;
			const bool crossing =
					(segments[i].into_junction || through_short) && end && target &&
					std::hypot(target->x - end->x, target->z - end->z) <= CROSSING_REACH;
			segments[i].next.push_back({j, e, crossing});
		}
	}

	// Drop disconnected, tiny road systems unless they reach the area edge and
	// therefore continue into roads outside the generated footprint.
	std::vector<std::size_t> root(segments.size());
	for (std::size_t i = 0; i < root.size(); ++i)
		root[i] = i;
	const auto find_root = [&](std::size_t k, auto &&self) -> std::size_t {
		if (root[k] != k)
			root[k] = self(root[k], self);
		return root[k];
	};
	for (std::size_t i = 0; i < segments.size(); ++i)
		for (const auto &turn : segments[i].next)
			if (turn.lane < segments.size()) {
				const auto a = find_root(i, find_root);
				const auto b = find_root(turn.lane, find_root);
				root[a] = b;
			}
	std::unordered_map<std::size_t, double> network_length;
	std::unordered_set<std::size_t> open_networks;
	const auto near_edge = [](double value, int lo, int hi) {
		return value < static_cast<double>(lo) + EDGE_REACH ||
			   value > static_cast<double>(hi + 1) - EDGE_REACH;
	};
	const int outline_reach = static_cast<int>(std::ceil(EDGE_REACH));
	for (std::size_t i = 0; i < segments.size(); ++i) {
		const auto network = find_root(i, find_root);
		network_length[network] += lane_length(segments[i]);
		if (segments[i].points.empty())
			continue;
		const auto at_edge = [&](const Waypoint &p) {
			const int x = static_cast<int>(std::floor(p.x));
			const int z = static_cast<int>(std::floor(p.z));
			const bool off_outline =
					world.outline() && !world.covers(x - outline_reach, z - outline_reach,
											   x + outline_reach, z + outline_reach);
			return near_edge(p.x, world.min_x(), world.max_x()) ||
				   near_edge(p.z, world.min_z(), world.max_z()) || off_outline;
		};
		if (at_edge(segments[i].points.front()) || at_edge(segments[i].points.back()))
			open_networks.insert(network);
	}
	for (std::size_t i = 0; i < segments.size(); ++i) {
		const auto network = find_root(i, find_root);
		if (!open_networks.contains(network) &&
				network_length[network] < 2.0 * reach.scrap)
			segments[i].next.clear();
	}
}

std::vector<Car> place_cars(const std::vector<Segment> &segments, double scale)
{
	if (!(scale > 0.0) || !std::isfinite(scale))
		return {};
	const auto length = [](const Segment &s) {
		return s.arcs.empty() ? 0.0 : s.arcs.back() - s.arcs.front();
	};
	double wanted = 0.0;
	for (const auto &segment : segments)
		if (segment.carries_cars())
			wanted += length(segment) / scale * segment.density;
	const double thin = wanted > MAX_CARS ? static_cast<double>(MAX_CARS) / wanted : 1.0;
	std::vector<Car> cars;
	cars.reserve(std::min<std::size_t>(MAX_CARS, static_cast<std::size_t>(wanted + 1.0)));
	double owed = 0.5;
	for (std::size_t i = 0; i < segments.size(); ++i) {
		const auto &segment = segments[i];
		if (!segment.carries_cars())
			continue;
		const double len = length(segment);
		owed += len / scale * segment.density * thin;
		const auto count = static_cast<std::size_t>(std::floor(owed));
		owed -= count;
		for (std::size_t j = 0; j < count; ++j) {
			if (cars.size() >= MAX_CARS)
				return cars;
			const double distance = segment.arcs.front() + len * (j + 0.5) / count;
			const auto it =
					std::upper_bound(segment.arcs.begin(), segment.arcs.end(), distance);
			const auto target = std::clamp<std::size_t>(
					static_cast<std::size_t>(it - segment.arcs.begin()), 1,
					segment.points.size() - 1);
			const auto &a = segment.points[target - 1];
			const auto &b = segment.points[target];
			const double span = segment.arcs[target] - segment.arcs[target - 1];
			const double t =
					span > 0.0 ? std::clamp((distance - segment.arcs[target - 1]) / span,
										 0.0, 1.0)
							   : 0.0;
			const auto roll = hash(i, j);
			const VehicleKind kind = pick(KINDS, roll);
			const std::string_view colour = vehicle_colour(kind, roll >> 16);
			cars.push_back({i, target,
					{a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t},
					kind, std::string(colour),
					static_cast<std::int32_t>(
							PACE[0] + ((roll >> 40) % static_cast<std::uint64_t>(
															  PACE[1] - PACE[0] + 1)))});
		}
	}
	return cars;
}
std::map<std::pair<int, int>, std::vector<std::pair<std::size_t, std::size_t>>> spots(
		const std::vector<Segment> &segments, double scale)
{
	std::map<std::pair<int, int>, std::vector<std::pair<std::size_t, std::size_t>>> grid;
	double owed = 0.5;
	for (std::size_t i = 0; i < segments.size(); ++i) {
		const auto &segment = segments[i];
		if (!segment.carries_cars() || segment.arcs.empty())
			continue;
		const double first = segment.arcs.front();
		const double length = segment.arcs.back() - first;
		owed += length / scale * segment.density;
		if (owed < 0.0 || !std::isfinite(owed))
			continue;
		const auto count = static_cast<std::size_t>(std::floor(owed));
		owed -= count;
		std::optional<std::size_t> previous;
		for (std::size_t j = 0; j < count; ++j) {
			const double s = first + length * (j + 0.5) / count;
			const auto point =
					std::clamp<std::size_t>(std::upper_bound(segment.arcs.begin(),
													segment.arcs.end(), s) -
													segment.arcs.begin(),
							1, segment.points.size() - 1) -
					1;
			if (previous == point)
				continue;
			previous = point;
			const auto &p = segment.points[point];
			grid[{static_cast<int>(std::floor(p.x / SPOT_CELL)),
						 static_cast<int>(std::floor(p.z / SPOT_CELL))}]
					.emplace_back(i, point);
		}
	}
	return grid;
}

} // namespace

bool CarNetwork::has_parked_cars() const
{
	if (!grid_cars_.empty())
		return true;
	std::lock_guard lock(bedrock_parking_->mutex);
	return !bedrock_parking_->cars.empty();
}

void CarNetwork::park(world_editor::WorldEditor &editor, int x, int y, int z, double yaw,
		std::uint64_t seed, int max_height) const
{
	const double headroom = max_height == std::numeric_limits<int>::max()
									? std::numeric_limits<double>::max()
									: static_cast<double>(max_height) - 0.1;
	const auto look = parked_look(seed >> 8, headroom);
	if (!look)
		return;
	const auto unit = [seed](unsigned shift) {
		return static_cast<double>((seed >> shift) & 0xffu) / 255.0 - 0.5;
	};
	const double flip = ((seed >> 16) & 1u) == 0 ? 0.0 : 180.0;
	const double parked_yaw = yaw + flip + unit(40) * 5.0;
	const double px = static_cast<double>(x) + 0.5 + unit(48) * 0.3;
	const double pz = static_cast<double>(z) + 0.5 + unit(56) * 0.3;
	if (editor.format() == 1) {
		std::lock_guard lock(bedrock_parking_->mutex);
		bedrock_parking_->cars.push_back(
				{px, pz, parked_yaw, y, look->model, look->colours[0]});
		return;
	}
	auto nbt = vehicle_models::display_nbt(
			look->model, vehicle_models::parked_item_model(*look), 1.0, false);
	nbt["Rotation"] = nlohmann::json::array({parked_yaw, 0.0});
	const auto kind =
			look->model.starts_with("car_") ? look->model.substr(4) : look->model;
	nbt["Tags"] = nlohmann::json::array({"arnis.parked", "arnis.bay_" + kind,
			std::string("arnis.paint_") + colour_name(look->colours[0]),
			"arnis.car.full"});
	nbt["view_range"] = 2.0;
	editor.add_entity_exact(
			"minecraft:item_display", px, y, pz, 0x5041524b, std::move(nbt));
}

std::vector<vehicle_models::Look> parked_looks()
{
	std::vector<vehicle_models::Look> result;
	for (const auto &kind : PARK_KINDS)
		for (const auto &[colour, weight] : park_colours(kind.model)) {
			(void)weight;
			result.push_back(vehicle_models::Look::plain(
					std::string(kind.model), colour_name(colour), std::string(colour)));
		}
	return result;
}

std::vector<vehicle_models::Look> java_looks()
{
	std::vector<vehicle_models::Look> result;
	for (const auto &[kind, weight] : KINDS) {
		(void)weight;
		for (const auto &[colour, colour_weight] : vehicle_colours(kind)) {
			(void)colour_weight;
			result.push_back(
					vehicle_models::Look::plain(std::string(vehicle_model_name(kind)),
							colour_name(colour), std::string(colour)));
		}
	}
	return result;
}

std::vector<vehicle_models::Look> CarNetwork::parked_looks() const
{
	// Parked vehicles are selected by stable coordinate hashes during structure
	// placement, so include the complete palette even if this extract has no grid.
	auto result = ::arnis::highways::cars::parked_looks();
	if (!grid_cars_.empty()) {
		for (const auto &[model, colours] :
				std::array<std::pair<std::string_view, std::array<std::string_view, 3>>,
						2>{{{"car_formula",
									{"minecraft:red_concrete", "minecraft:cyan_concrete",
											"minecraft:yellow_concrete"}},
						{"car_gt",
								{"minecraft:blue_concrete", "minecraft:orange_concrete",
										"minecraft:green_concrete"}}}})
			for (const auto colour : colours)
				result.push_back(vehicle_models::Look::plain(
						std::string(model), colour_name(colour), std::string(colour)));
	}
	return result;
}

std::optional<vehicle_models::Look> parked_look(std::uint64_t seed, double headroom)
{
	std::vector<ParkKind> fitting;
	for (const auto &kind : PARK_KINDS) {
		const auto &model = vehicle_models::model(kind.model);
		if (!model.id.empty() && model.parked && model.top_m() <= headroom)
			fitting.push_back(kind);
	}
	if (fitting.empty())
		return std::nullopt;
	const auto kind = weighted_pick(fitting, seed);
	const auto colour = weighted_pick(park_colours(kind.model), seed >> 24);
	return vehicle_models::Look::plain(std::string(kind.model), colour_name(colour.first),
			std::string(colour.first));
}

std::vector<std::pair<std::string, std::string>> CarNetwork::datapack_functions(
		bool walkers) const
{
	std::vector<std::pair<std::string, std::string>> out;
	std::ostringstream storage;
	storage << "scoreboard players set #accel arnis "
			<< std::max(1, rust_numeric::round_i32(ACCEL_MPS2 * .01 * scale_ * 1000.0))
			<< "\nscoreboard players set #near_cap arnis.car " << MAX_NEAR
			<< "\nscoreboard players set #spot_cell arnis.car "
			<< rust_numeric::round_i32(SPOT_CELL)
			<< "\ndata modify storage arnis:cars seg set value []\n";
	const auto colour_list = [](const auto &colours) {
		std::string result;
		for (const auto &[colour, weight] : colours) {
			for (std::uint32_t i = 0; i < (weight + 3) / 4; ++i) {
				if (!result.empty())
					result += ',';
				result += '\"' + std::string(colour) + '\"';
			}
		}
		return result;
	};
	storage << "data modify storage arnis:cars colours set value {";
	for (std::size_t i = 0; i < KINDS.size(); ++i) {
		if (i)
			storage << ',';
		const auto &[kind, weight] = KINDS[i];
		(void)weight;
		storage << kind_name(kind) << ":[" << colour_list(vehicle_colours(kind)) << ']';
	}
	storage << "}\n" << std::fixed;
	const auto gate_metadata = [this](const Turn &turn) {
		std::string result;
		if (turn.lane >= segments_.size())
			return result;
		const auto &lane = segments_[turn.lane];
		if (turn.entry >= lane.points.size() || turn.entry >= lane.arcs.size())
			return result;
		const auto &entry = lane.points[turn.entry];
		std::optional<std::pair<double, double>> heading;
		for (std::size_t i = turn.entry + 1; i < lane.points.size() && !heading; ++i)
			heading = unit(lane.points[i].x - entry.x, lane.points[i].z - entry.z);
		for (std::size_t i = turn.entry; i > 0 && !heading; --i)
			heading =
					unit(entry.x - lane.points[i - 1].x, entry.z - lane.points[i - 1].z);
		if (heading) {
			const double yaw = -std::atan2(heading->first, heading->second) * 180.0 /
							   std::numbers::pi;
			const auto wrap = [](double angle) {
				return std::fmod(angle + 540.0, 360.0) - 180.0;
			};
			std::ostringstream value;
			value << ",gr:" << std::fixed << std::setprecision(1) << yaw << "f,gy:\""
				  << wrap(yaw - SAME_WAY_DEG) << ".." << wrap(yaw + SAME_WAY_DEG) << '\"';
			result += value.str();
			if (turn.entry > 0)
				result += ",gb:1b";
		}
		const auto reaches = [](bool long_vehicle) {
			double length = 0.0;
			for (const auto &[kind, weight] : KINDS) {
				(void)weight;
				if (is_long(kind) == long_vehicle)
					length = std::max(length, driving_size(kind).first);
			}
			return length * 0.5;
		};
		for (const auto &[field, long_vehicle] :
				{std::pair{"gc", false}, std::pair{"gl", true}}) {
			const double room = (reaches(long_vehicle) + GATE_SPARE) * size_;
			const double from = lane.arcs[turn.entry];
			for (std::size_t i = turn.entry;
					i < lane.points.size() && i < lane.arcs.size(); ++i) {
				if (lane.arcs[i] - from >= room)
					break;
				const auto &point = lane.points[i];
				if (!point.stop ||
						(point.holds && ((long_vehicle && *point.holds == 1) ||
												(!long_vehicle && *point.holds == 2))))
					continue;
				result += "," + std::string(field) + ":" + std::to_string(*point.stop) +
						  "b";
				if (*point.stop == STOP_GROUP && lane.crossing &&
						result.find(",gx:") == std::string::npos)
					result += ",gx:" + std::to_string(*lane.crossing);
				break;
			}
		}
		return result;
	};
	for (std::size_t begin = 0; begin < segments_.size(); begin += LANES_PER_LINE) {
		const auto end = std::min(segments_.size(), begin + LANES_PER_LINE);
		storage << "data modify storage arnis:cars batch set value [";
		for (std::size_t index = begin; index < end; ++index) {
			const auto &segment = segments_[index];
			if (index != begin)
				storage << ',';
			storage << "{p:[";
			for (std::size_t i = 0; i < segment.points.size(); ++i) {
				const auto &point = segment.points[i];
				if (i)
					storage << ',';
				storage << "{x:" << std::setprecision(2)
						<< ::arnis::datapack::macro_coord(point.x)
						<< "d,y:" << std::setprecision(1) << point.y
						<< "d,z:" << std::setprecision(2)
						<< ::arnis::datapack::macro_coord(point.z);
				if (point.stop)
					storage << ",g:" << static_cast<unsigned>(*point.stop) << 'b';
				if (point.stop == 3 && segment.crossing)
					storage << ",lx:" << *segment.crossing;
				if (point.holds)
					storage << ",k:" << static_cast<unsigned>(*point.holds) << 'b';
				if (point.cap)
					storage << ",m:" << *point.cap;
				storage << '}';
			}
			storage << "],n:[";
			for (std::size_t i = 0; i < segment.next.size(); ++i) {
				const auto &turn = segment.next[i];
				if (i)
					storage << ',';
				storage << "{s:" << turn.lane << ",i:" << turn.entry;
				if (turn.lane < segments_.size()) {
					const auto &next = segments_[turn.lane];
					if (next.merge_entry)
						storage << ",j:2b,gk:1b" << gate_metadata(turn);
					else if (turn.crossing) {
						storage << ",j:1b";
						if (segment.crossing)
							storage << ",gk:1b";
						storage << gate_metadata(turn);
					}
				}
				storage << '}';
			}
			storage << "],v:" << segment.speed << '}';
		}
		storage << "]\ndata modify storage arnis:cars seg append from storage arnis:cars batch[]\n";
	}
	storage << "data remove storage arnis:cars batch\ndata modify storage arnis:cars grid set value {}\n";
	std::size_t batch_index = 0;
	std::ostringstream cells;
	bool open_cell = false;
	for (const auto &[cell, spots] : spots_) {
		if (batch_index && batch_index % SPOT_CELLS_PER_LINE == 0) {
			storage << cells.str() << "}\n";
			cells.str("");
			open_cell = false;
		}
		if (!open_cell) {
			cells << "data modify storage arnis:cars grid merge value {";
			open_cell = true;
		} else {
			cells << ',';
		}
		cells << '"' << cell.first << '_' << cell.second << "\":[";
		for (std::size_t i = 0; i < spots.size(); ++i) {
			if (i)
				cells << ',';
			cells << "[I;" << spots[i].first << ',' << spots[i].second << ']';
		}
		cells << ']';
		++batch_index;
	}
	if (open_cell)
		storage << cells.str() << "}\n";
	out.emplace_back("data/arnis/function/cars/network.mcfunction", storage.str());

	const auto distance = [this](double metres) {
		std::ostringstream value;
		value << std::fixed << std::setprecision(2) << metres * size_;
		return value.str();
	};
	const auto half_length = [](bool long_vehicle) {
		double length = 0.0;
		for (const auto &[kind, weight] : KINDS) {
			(void)weight;
			if (is_long(kind) == long_vehicle)
				length = std::max(length, driving_size(kind).first);
		}
		return length * 0.5;
	};
	const double gate_round = std::get<1>(LOOK.front());
	double gate_furthest = 0.0;
	std::ostringstream gate_queue;
	gate_queue
			<< "# Room past the junction ahead for this whole car, short of anyone standing there?\n"
			<< "# Looked for along the lane out of it, from where this car joins it, among the cars\n"
			<< "# gate_at marked.\n";
	for (const bool own_long : {false, true}) {
		for (const bool held_long : {false, true}) {
			const std::string tag = held_long ? "tag=arnis.car.way,tag=arnis.car.long"
											  : "tag=arnis.car.way";
			const std::string who =
					own_long ? "tag=arnis.car.long" : "tag=!arnis.car.long";
			const double own = half_length(own_long);
			const double held = half_length(held_long);
			const double on = 2.0 * own + held + GATE_SPARE;
			const double back = own + held;
			for (const auto &[reach, sign, only] : {std::tuple{on, "", ""},
						 std::tuple{back, "-", "if data entity @s data{gb:1b} "}}) {
				for (double at = gate_round; at - gate_round < reach;
						at += 2.0 * gate_round) {
					gate_queue << "execute " << only << "if entity @s[" << who
							   << "] positioned ^ ^ ^" << sign << distance(at)
							   << " if entity @e[type=marker," << tag << ",distance=.."
							   << distance(gate_round)
							   << "] run return run function arnis:cars/gated\n";
					gate_furthest = std::max(gate_furthest, at + gate_round);
				}
			}
		}
	}
	out.emplace_back("data/arnis/function/cars/gate_queue.mcfunction", gate_queue.str());
	const std::string gate_reach = distance(gate_furthest);
	const bool has_merges = std::any_of(segments_.begin(), segments_.end(),
			[](const Segment &segment) { return segment.merge_entry; });
	std::ostringstream gate_at;
	if (has_merges)
		gate_at << "$execute if data entity @s data{j:2b} positioned $(x) $(y) $(z) if entity "
				<< "@e[type=marker,tag=arnis.car,tag=!arnis.car.gate,tag=!arnis.car.driven,tag=!arnis.car.parked,distance=.."
				<< distance(MERGE_GAP)
				<< ",nbt={data:{s:$(s)}}] run return run function arnis:cars/gated\n";
	gate_at << "# The cars standing about the lane out of the junction and heading its way, this one\n"
			<< "# left out: those gate_queue looks for.\n"
			<< "$execute positioned $(x) $(y) $(z) as @e[type=marker,tag=arnis.car.still,distance=.."
			<< gate_reach << ",y_rotation=$(gy)] run tag @s add arnis.car.way\n"
			<< "tag @s remove arnis.car.way\n";
	if (has_merges)
		gate_at << "$execute if data entity @s data{j:2b} positioned $(x) $(y) $(z) run tag "
				<< "@e[type=marker,tag=arnis.car.way,tag=arnis.car.gate,tag=!arnis.car.driven,tag=!arnis.car.parked,distance=.."
				<< gate_reach << ",nbt={data:{s:$(s),j:2b}}] remove arnis.car.way\n";
	gate_at << "$execute positioned $(x) $(y) $(z) rotated $(gr) 0 run function arnis:cars/gate_queue\n"
			<< "$execute positioned $(x) $(y) $(z) run tag @e[type=marker,tag=arnis.car.way,distance=.."
			<< gate_reach << "] remove arnis.car.way\n";
	out.emplace_back("data/arnis/function/cars/gate_at.mcfunction", gate_at.str());
	std::ostringstream dispatch;
	dispatch
			<< "# Close traffic and cars on the same spot are handled before the look-ahead.\n"
			<< "execute rotated as @s positioned ^ ^ ^" << distance(CLOSE_AHEAD)
			<< " if entity @e[type=marker,tag=arnis.car,distance=.."
			<< distance(CLOSE_ROUND)
			<< "] run return run scoreboard players set #ahead arnis.car 3\n"
			<< "execute if entity @s[tag=arnis.car.long] rotated as @s positioned ^ ^ ^"
			<< distance(LONG_CLOSE_AHEAD)
			<< " if entity @e[type=marker,tag=arnis.car,distance=.."
			<< distance(LONG_CLOSE_ROUND)
			<< "] run return run scoreboard players set #ahead arnis.car 3\n"
			<< "execute rotated as @s as @e[type=marker,tag=arnis.car,distance=.."
			<< distance(STACKED)
			<< "] if score @s arnis.car < #id arnis.car positioned ^ ^ ^-"
			<< distance(CLOSE_AHEAD) << " unless entity @s[distance=.."
			<< distance(CLOSE_ROUND)
			<< "] run return run scoreboard players set #ahead arnis.car 3\n"
			<< "execute store result score #h arnis.car run data get entity @s Rotation[0]\n"
			<< "scoreboard players add #h arnis.car 202\n"
			<< "scoreboard players operation #h arnis.car /= #45 arnis\n"
			<< "scoreboard players operation #h arnis.car %= #8 arnis\n";
	for (int heading = 0; heading < 8; ++heading) {
		dispatch << "execute if score #h arnis.car matches " << heading
				 << " unless entity @s[tag=arnis.car.long] run function arnis:cars/look/h"
				 << heading << "\nexecute if score #h arnis.car matches " << heading
				 << " if entity @s[tag=arnis.car.long] run function arnis:cars/look/l"
				 << heading << '\n';
		const double centre = heading * 45.0 - 180.0;
		const auto wrap = [](double angle) {
			return std::fmod(angle + 540.0, 360.0) - 180.0;
		};
		std::ostringstream range;
		range << std::fixed << std::setprecision(1) << wrap(centre - SAME_WAY_DEG) << ".."
			  << wrap(centre + SAME_WAY_DEG);
		const auto ahead = [&](double at, double radius, const char *tag) {
			std::ostringstream line;
			line << "execute rotated as @s positioned ^ ^ ^" << distance(at)
				 << " if entity @e[type=marker,tag=" << tag << ",distance=.."
				 << distance(radius) << ",y_rotation=" << range.str() << ']';
			return line.str();
		};
		for (const auto &[name, own] :
				{std::pair{'h', 0.0}, std::pair{'l', LONG_EXTRA}}) {
			double reach = 0;
			for (const auto &[at, radius, close] : LOOK)
				reach = std::max(reach, at + own + LONG_EXTRA + radius);
			std::ostringstream look;
			look << "# Buses and trucks need more room than cars.\n"
				 << "scoreboard players set #longs arnis.car 0\n"
				 << "execute if entity @e[type=marker,tag=arnis.car.long,distance=.."
				 << distance(reach)
				 << "] run scoreboard players set #longs arnis.car 1\n";
			for (std::size_t i = 0; i < LOOK.size(); ++i) {
				const auto &[at, radius, close] = LOOK[i];
				for (int part = 0; part < 2; ++part) {
					const bool large = part == 1;
					if (large && own == 0.0)
						continue;
					const auto line = ahead(at + own + (large ? LONG_EXTRA : 0.0), radius,
							large ? "arnis.car.long" : "arnis.car");
					look << "execute if score #longs arnis.car matches 1 "
						 << line.substr(std::string("execute ").size());
					look << (i + 1 < LOOK.size() ? " return run " : " run ")
						 << "scoreboard players set #ahead arnis.car " << close << '\n';
				}
			}
			out.emplace_back("data/arnis/function/cars/look/" + std::string(1, name) +
									 std::to_string(heading) + ".mcfunction",
					look.str());
		}
	}
	out.emplace_back("data/arnis/function/cars/look.mcfunction", dispatch.str());
	std::ostringstream clear;
	clear << "# Give way at junctions, yet allow a deadlock to unwind.\n"
		  << "scoreboard players set #yield arnis.car 0\n"
		  << "execute if score #jam arnis.car matches 1 run scoreboard players set #yield arnis.car 1\n"
		  << "execute if score #t arnis.car matches 1.. if entity @s[tag=!arnis.car.long] rotated as @s positioned ^ ^ ^"
		  << distance(CROSSING_AT.first)
		  << " if entity @e[type=marker,tag=arnis.car,tag=!arnis.car.held,distance=.."
		  << distance(CROSSING_AT.second)
		  << "] run scoreboard players set #yield arnis.car 1\n"
		  << "execute if score #t arnis.car matches 1.. if entity @s[tag=arnis.car.long] rotated as @s positioned ^ ^ ^"
		  << distance(CROSSING_AT.first + LONG_EXTRA)
		  << " if entity @e[type=marker,tag=arnis.car,tag=!arnis.car.held,distance=.."
		  << distance(CROSSING_AT.second)
		  << "] run scoreboard players set #yield arnis.car 1\n"
		  << "execute if score #yield arnis.car matches 0 run scoreboard players set #w arnis.car 0\n"
		  << "execute if score #yield arnis.car matches 1 run scoreboard players add #w arnis.car 1\n"
		  << "scoreboard players operation #lim arnis.car = #id arnis.car\n"
		  << "scoreboard players operation #lim arnis.car %= #32 arnis\n"
		  << "scoreboard players add #lim arnis.car " << GIVE_WAY_STEPS << '\n'
		  << "execute if score #yield arnis.car matches 1 if score #w arnis.car <= #lim arnis.car run scoreboard players set #t arnis.car 0\n";
	for (const auto &[condition, extra] :
			{std::pair{"tag=!arnis.car.long", 0.0}, {"tag=arnis.car.long", LONG_EXTRA}})
		for (std::size_t i = 0; i < 2; ++i)
			clear << "execute if entity @s[" << condition
				  << "] rotated as @s positioned ^ ^ ^" << distance(PLAYER_AT[i] + extra)
				  << " if entity @a[gamemode=!spectator,tag=!arnis.riding,distance=.."
				  << distance(PLAYER_AT[2])
				  << "] run scoreboard players set #t arnis.car 0\n";
	if (walkers) {
		const auto near_ = distance(PLAYER_AT[0]);
		const auto far_ = distance(PLAYER_AT[1]);
		const auto long_near = distance(PLAYER_AT[0] + LONG_EXTRA);
		const auto long_far = distance(PLAYER_AT[1] + LONG_EXTRA);
		const auto radius = distance(1.2);
		for (const auto &[condition, front, rear] :
				{std::tuple{"tag=!arnis.car.long", near_, far_},
						std::tuple{"tag=arnis.car.long", long_near, long_far}})
			clear << "# Yield to a pedestrian crossing the road, not one walking beside it.\n"
				  << "execute if entity @s[" << condition
				  << "] rotated as @s positioned ^ ^ ^" << front
				  << " if entity @e[tag=arnis.walker,distance=.." << radius
				  << "] run scoreboard players set #t arnis.car 0\n"
				  << "execute if entity @s[" << condition
				  << "] rotated as @s positioned ^ ^ ^" << rear
				  << " if entity @e[tag=arnis.walker,distance=.." << radius
				  << "] run scoreboard players set #t arnis.car 0\n";
	}
	out.emplace_back("data/arnis/function/cars/clear.mcfunction", clear.str());
	std::ostringstream ease;
	ease << "# Brake smoothly at a red signal.\n"
		 << "$execute if entity @s[x=$(x),y=$(y),z=$(z),distance=.." << distance(16.0)
		 << "] run scoreboard players operation #t arnis.car < #q50 arnis.car\n"
		 << "$execute if entity @s[x=$(x),y=$(y),z=$(z),distance=.." << distance(6.0)
		 << "] run scoreboard players operation #t arnis.car < #q25 arnis.car\n"
		 << "$execute if entity @s[x=$(x),y=$(y),z=$(z),distance=..0.05] run scoreboard players set #t arnis.car 0\n";
	out.emplace_back("data/arnis/function/cars/ease.mcfunction", ease.str());

	const float size = static_cast<float>(size_);
	for (const auto &[kind, weight] : KINDS) {
		(void)weight;
		const char *name = kind_name(kind);
		for (const char *prefix : {"", "ov121/"}) {
			std::ostringstream body;
			const auto [width, height] = hitbox(kind);
			body << "$summon interaction $(x) $(y) $(z) {Tags:[\"arnis.car.part\",\"arnis.k_"
				 << name << "\"],width:" << std::fixed << std::setprecision(2)
				 << width * size << "f,height:" << height * size << "f}\n"
				 << std::setprecision(3);
			const auto model = vehicle_model_name(kind);
			const auto item = vehicle_models::item_model_named(model, "$(colour)");
			body << "$execute positioned $(x) $(y) $(z) run summon item_display ~ ~"
				 << vehicle_models::LIFT << " ~ {"
				 << vehicle_models::display_snbt(model, item, size_, false,
							vehicle_models::LIFT,
							",Tags:[\"arnis.car.part\",\"arnis.car.lift\"],teleport_duration:2,view_range:3f")
				 << "}\n"
				 << "$summon item_display $(x) $(y) $(z) {"
				 << vehicle_models::display_snbt(model,
							vehicle_models::brake_item_model(model), size_, false, 0.0,
							",Tags:[\"arnis.car.part\",\"arnis.car.tail\"],teleport_duration:2,view_range:3f,brightness:{sky:7,block:7}")
				 << "}\n";
			out.emplace_back(std::string(prefix) + "data/arnis/function/cars/body/" +
									 name + ".mcfunction",
					body.str());
		}
	}
	if (size_ != 1.0) {
		for (const auto &park_kind : PARK_KINDS) {
			const auto kind = vehicle_kind_for_model(park_kind.model);
			if (!kind)
				continue;
			const std::string name = "park_" + std::string(kind_name(*kind));
			const auto [width, height] = hitbox(*kind);
			for (const char *prefix : {"", "ov121/"}) {
				std::ostringstream body;
				const auto model = park_kind.model;
				const auto item = vehicle_models::item_model_named(model, "$(colour)");
				body << "$summon interaction $(x) $(y) $(z) {Tags:[\"arnis.car.part\",\"arnis.k_"
					 << name << "\"],width:" << std::fixed << std::setprecision(2)
					 << width << "f,height:" << height << "f}\n"
					 << "$execute positioned $(x) $(y) $(z) run summon item_display ~ ~"
					 << vehicle_models::LIFT << " ~ {"
					 << vehicle_models::display_snbt(model, item, 1.0, false,
								vehicle_models::LIFT,
								",Tags:[\"arnis.car.part\",\"arnis.car.lift\"],teleport_duration:2,view_range:3f")
					 << "}\n$summon item_display $(x) $(y) $(z) {"
					 << vehicle_models::display_snbt(model,
								vehicle_models::brake_item_model(model), 1.0, false, 0.0,
								",Tags:[\"arnis.car.part\",\"arnis.car.tail\"],teleport_duration:2,view_range:3f,brightness:{sky:7,block:7}")
					 << "}\n";
				out.emplace_back(std::string(prefix) + "data/arnis/function/cars/body/" +
										 name + ".mcfunction",
						body.str());
			}
		}
	}
	if (!grid_cars_.empty()) {
		for (const auto &[name, model, width, height] :
				{std::tuple{"formula", "car_formula", 2.7, 1.15},
						std::tuple{"gt", "car_gt", 2.5, 1.35}}) {
			for (const char *prefix : {"", "ov121/"}) {
				std::ostringstream body;
				body << "$summon interaction $(x) $(y) $(z) {Tags:[\"arnis.car.part\",\"arnis.k_"
					 << name << "\"],width:" << std::fixed << std::setprecision(2)
					 << width * size << "f,height:" << height * size << "f}\n"
					 << std::setprecision(3);
				const auto item = vehicle_models::item_model_named(model, "$(colour)");
				body << "$execute positioned $(x) $(y) $(z) run summon item_display ~ ~"
					 << vehicle_models::LIFT << " ~ {"
					 << vehicle_models::display_snbt(model, item, size_, false,
								vehicle_models::LIFT,
								",Tags:[\"arnis.car.part\",\"arnis.car.lift\"],teleport_duration:2,view_range:3f")
					 << "}\n$summon item_display $(x) $(y) $(z) {"
					 << vehicle_models::display_snbt(model,
								vehicle_models::brake_item_model(model), size_, false,
								0.0,
								",Tags:[\"arnis.car.part\",\"arnis.car.tail\"],teleport_duration:2,view_range:3f,brightness:{sky:7,block:7}")
					 << "}\n";
				out.emplace_back(std::string(prefix) + "data/arnis/function/cars/body/" +
										 name + ".mcfunction",
						body.str());
			}
		}
		std::ostringstream near;
		near << "execute if entity @e[type=interaction,tag=arnis.bay,distance=..0.02] run return 0\n"
			 << "execute if entity @s[tag=arnis.bay_formula] run summon interaction ~ ~ ~ {Tags:[\"arnis.bay\"],width:"
			 << std::fixed << std::setprecision(2) << 2.7 * size
			 << "f,height:" << 1.15 * size
			 << "f}\nexecute if entity @s[tag=arnis.bay_gt] run summon interaction ~ ~ ~ {Tags:[\"arnis.bay\"],width:"
			 << 2.5 * size << "f,height:" << 1.35 * size << "f}\n";
		out.emplace_back(
				"data/arnis/function/cars/wheel/race_near.mcfunction", near.str());
		std::ostringstream lookup;
		lookup << "data remove storage arnis:cars spawn\n";
		for (const auto &[kind, colours] : {
					 std::pair{"formula",
							 std::array<std::string_view, 3>{
									 {"minecraft:red_concrete", "minecraft:cyan_concrete",
											 "minecraft:yellow_concrete"}}},
					 std::pair{"gt",
							 std::array<std::string_view, 3>{{"minecraft:blue_concrete",
									 "minecraft:orange_concrete",
									 "minecraft:green_concrete"}}}}) {
			for (std::size_t k = 0; k < colours.size(); ++k)
				lookup << "execute if entity @s[tag=arnis.bay_" << kind
					   << ",tag=arnis.paint_" << colour_name(colours[k])
					   << "] run data modify storage arnis:cars spawn set value {kind:\""
					   << kind << "\",body:\"" << kind << "\",k:" << k << ",race:1b}\n";
		}
		out.emplace_back(
				"data/arnis/function/cars/wheel/race_lookup.mcfunction", lookup.str());
	}
	std::ostringstream bay_near;
	bay_near
			<< "execute if entity @e[type=interaction,tag=arnis.bay,distance=..0.02] run return 0\n";
	std::ostringstream bay_lookup;
	bay_lookup << "data remove storage arnis:cars spawn\n";
	auto add_bay = [&](std::string_view kind_name_, std::string_view body_name,
						   float width, float height, double body_size,
						   std::span<const std::pair<std::string_view, std::uint32_t>>
								   colours,
						   bool racing) {
		bay_near << "execute if entity @s[tag=arnis.bay_" << kind_name_
				 << "] run summon interaction ~ ~ ~ {Tags:[\"arnis.bay\"],width:"
				 << std::fixed << std::setprecision(2) << width * body_size
				 << "f,height:" << height * body_size << "f}\n";
		const auto palette = respawn_colours(colours);
		for (const auto &[colour, weight] : colours) {
			(void)weight;
			const auto it =
					std::find(palette.begin(), palette.end(), std::string(colour));
			if (it == palette.end())
				continue;
			bay_lookup << "execute if entity @s[tag=arnis.bay_" << kind_name_
					   << ",tag=arnis.paint_" << colour_name(colour)
					   << "] run data modify storage arnis:cars spawn set value {kind:\""
					   << kind_name_ << "\",body:\"" << body_name
					   << "\",k:" << static_cast<std::size_t>(it - palette.begin())
					   << ",race:" << (racing ? 1 : 0) << "b}\n";
		}
	};
	for (const auto &park_kind : PARK_KINDS) {
		const auto kind = vehicle_kind_for_model(park_kind.model);
		if (!kind)
			continue;
		const std::string name = kind_name(*kind);
		const std::string body = size_ == 1.0 ? name : "park_" + name;
		const auto [width, height] = hitbox(*kind);
		add_bay(name, body, width, height, size_ == 1.0 ? size_ : 1.0,
				park_colours(park_kind.model), false);
	}
	if (!grid_cars_.empty()) {
		const std::array<std::pair<std::string_view, std::uint32_t>, 3> formula_colours{
				{{"minecraft:red_concrete", 1}, {"minecraft:cyan_concrete", 1},
						{"minecraft:yellow_concrete", 1}}};
		const std::array<std::pair<std::string_view, std::uint32_t>, 3> gt_colours{
				{{"minecraft:blue_concrete", 1}, {"minecraft:orange_concrete", 1},
						{"minecraft:green_concrete", 1}}};
		add_bay("formula", "formula", 2.7f, 1.15f, size_, formula_colours, true);
		add_bay("gt", "gt", 2.5f, 1.35f, size_, gt_colours, true);
	}
	out.emplace_back("data/arnis/function/cars/wheel/near.mcfunction", bay_near.str());
	out.emplace_back(
			"data/arnis/function/cars/wheel/lookup.mcfunction", bay_lookup.str());
	return out;
}

std::vector<std::pair<std::string, std::string>> CarNetwork::driving_functions(
		bool police) const
{
	std::vector<::arnis::element_processing::fm_driving::Body> bodies;
	bodies.reserve(KINDS.size());
	for (const auto &[kind, weight] : KINDS) {
		(void)weight;
		const auto [length, width] = driving_size(kind);
		const auto radius = is_long(kind) ? 1.2 * length : std::max(1.05 * length, 4.0);
		bodies.push_back({kind_name(kind), length, width, radius});
	}
	if (!grid_cars_.empty()) {
		bodies.push_back({"formula", 5.25, 2.0, std::max(1.05 * 5.25, 4.0)});
		bodies.push_back({"gt", 4.75, 2.0, std::max(1.05 * 4.75, 4.0)});
	}
	return ::arnis::element_processing::fm_driving::pack_files(
			bodies, size_, scale_, police);
}

std::pair<std::string, std::string> CarNetwork::kind_function() const
{
	const auto total = std::accumulate(KINDS.begin(), KINDS.end(), 0u,
			[](std::uint32_t sum, const auto &choice) { return sum + choice.second; });
	std::ostringstream text;
	text << "execute store result score #r arnis.car run random value 0.." << total - 1
		 << '\n';
	std::uint32_t from = 0;
	for (const auto &[kind, weight] : KINDS) {
		text << "execute if score #r arnis.car matches " << from << ".."
			 << from + weight - 1
			 << " run data modify storage arnis:cars spawn merge value {kind:\""
			 << kind_name(kind) << "\",long:" << (is_long(kind) ? 1 : 0) << "b}\n";
		from += weight;
	}
	return {"data/arnis/function/cars/respawn_kind.mcfunction", text.str()};
}

std::pair<std::string, std::string> CarNetwork::seat_function() const
{
	std::ostringstream text;
	for (const auto &[kind, weight] : KINDS) {
		(void)weight;
		const auto &[ahead, eye] = seat(kind);
		text << "execute if entity @s[tag=arnis.k_" << kind_name(kind)
			 << "] run data modify storage arnis:cars seat set value {f:" << std::fixed
			 << std::setprecision(2) << ahead * size_
			 << "d,u:" << std::max(eye * size_ - RIDER_EYE_OVER_SEAT, 0.0) << "d}\n";
	}
	if (size_ != 1.0) {
		for (const auto &park_kind : PARK_KINDS) {
			const auto kind = vehicle_kind_for_model(park_kind.model);
			if (!kind)
				continue;
			const auto [ahead, eye] = seat(*kind);
			text << "execute if entity @s[tag=arnis.k_park_" << kind_name(*kind)
				 << "] run data modify storage arnis:cars seat set value {f:"
				 << std::fixed << std::setprecision(2) << ahead
				 << "d,u:" << std::max(eye - RIDER_EYE_OVER_SEAT, 0.0) << "d}\n";
		}
	}
	if (!grid_cars_.empty()) {
		for (const auto &[name, ahead, eye] :
				{std::tuple{"formula", 0.1, 1.02}, std::tuple{"gt", 0.1, 1.05}})
			text << "execute if entity @s[tag=arnis.k_" << name
				 << "] run data modify storage arnis:cars seat set value {f:"
				 << std::fixed << std::setprecision(2) << ahead * size_
				 << "d,u:" << std::max(eye * size_ - RIDER_EYE_OVER_SEAT, 0.0) << "d}\n";
	}
	return {"data/arnis/function/cars/seat_kind.mcfunction", text.str()};
}

std::string CarNetwork::storage_function() const
{
	const auto functions = datapack_functions();
	const auto found =
			std::find_if(functions.begin(), functions.end(), [](const auto &entry) {
				return entry.first == "data/arnis/function/cars/network.mcfunction";
			});
	return found == functions.end() ? std::string{} : found->second;
}

std::vector<std::pair<std::string, std::string>> CarNetwork::look_functions(
		bool walkers) const
{
	std::vector<std::pair<std::string, std::string>> result;
	for (auto &entry : datapack_functions(walkers))
		if (entry.first == "data/arnis/function/cars/look.mcfunction" ||
				entry.first.starts_with("data/arnis/function/cars/look/"))
			result.push_back(std::move(entry));
	return result;
}

std::vector<std::pair<std::string, std::string>> CarNetwork::body_functions() const
{
	std::vector<std::pair<std::string, std::string>> result;
	for (auto &entry : datapack_functions())
		if (entry.first.starts_with("data/arnis/function/cars/body/"))
			result.push_back(std::move(entry));
	return result;
}

void CarNetwork::place_way(world_editor::WorldEditor &editor, std::uint64_t way) const
{
	for (const auto &car : grid_cars_) {
		const int x = static_cast<int>(std::floor(car.x));
		const int z = static_cast<int>(std::floor(car.z));
		if (car.way != way || !editor.in_bounds(x, z) || !editor.owns(x, z))
			continue;
		const auto look = vehicle_models::Look::plain(
				car.model, colour_name(car.colour), car.colour);
		auto nbt = vehicle_models::display_nbt(
				car.model, vehicle_models::parked_item_model(look), size_, false);
		nbt["Rotation"] = nlohmann::json::array({car.yaw, 0.0});
		nbt["Tags"] = nlohmann::json::array({"arnis.parked",
				car.model == "car_formula" ? "arnis.bay_formula" : "arnis.bay_gt",
				std::string("arnis.paint_") + colour_name(car.colour)});
		nbt["view_range"] = 2.0;
		const auto seed = static_cast<std::int64_t>(
				(car.way * 0x9e3779b97f4a7c15ULL) ^
				(static_cast<std::uint64_t>(car.y) << 32) ^
				static_cast<std::uint64_t>(x) ^ (static_cast<std::uint64_t>(z) << 16));
		editor.add_entity_exact(
				"minecraft:item_display", car.x, car.y, car.z, seed, std::move(nbt));
	}
	for (const auto car_index : cars_for_way(way)) {
		if (car_index >= cars_.size())
			continue;
		const auto &car = cars_[car_index];
		if (car.segment >= segments_.size())
			continue;
		const auto &segment = segments_[car.segment];
		if (car.target >= segment.points.size())
			continue;
		const auto &target = segment.points[car.target];
		const double x = car.position[0], y = car.position[1], z = car.position[2];
		const float yaw = static_cast<float>(
				std::atan2(-(target.x - x), target.z - z) * 180.0 / std::numbers::pi);
		const int speed = segment.speed * car.pace / 1000;
		const nlohmann::json rotation = {yaw, 0.0f};
		nlohmann::json data = {{"s", static_cast<std::int32_t>(car.segment)},
				{"i", static_cast<std::int32_t>(car.target)},
				{"x", ::arnis::datapack::macro_coord(target.x)}, {"y", target.y},
				{"z", ::arnis::datapack::macro_coord(target.z)}, {"v", speed},
				{"c", target.cap ? std::min(*target.cap, speed) : speed}, {"p", car.pace},
				{"w", 0}, {"q", 0}, {"b", 0}};
		if (target.stop)
			data["g"] = *target.stop;
		if (target.stop == 3 && segment.crossing)
			data["lx"] = *segment.crossing;
		if (target.holds)
			data["k"] = *target.holds;
		if (target.cap)
			data["m"] = *target.cap;
		nlohmann::json tags = {"arnis.car"};
		if (is_long(car.kind))
			tags.push_back("arnis.car.long");
		const std::int64_t seed = static_cast<std::int64_t>(car_index) * 32;
		editor.add_entity_exact("minecraft:marker", x, y, z, seed,
				{{"data", std::move(data)}, {"Tags", std::move(tags)},
						{"Rotation", rotation}});
		const float scale = static_cast<float>(size_);
		const auto [width, height] = hitbox(car.kind);
		editor.add_entity_exact("minecraft:interaction", x, y, z, seed + 31,
				{{"width", width * scale}, {"height", height * scale},
						{"Tags", {"arnis.car.part",
										 std::string("arnis.k_") + kind_name(car.kind)}},
						{"Rotation", rotation}});
		const auto model = vehicle_model_name(car.kind);
		const auto look = vehicle_models::Look::plain(
				std::string(model), colour_name(car.colour), car.colour);
		auto body = vehicle_models::display_nbt(model, vehicle_models::item_model(look),
				scale_, false, vehicle_models::LIFT);
		body["Tags"] = {"arnis.car.part", "arnis.car.lift"};
		body["teleport_duration"] = 2;
		body["view_range"] = 3.0f;
		body["Rotation"] = rotation;
		editor.add_entity_exact(
				"minecraft:item_display", x, y, z, seed + 1, std::move(body));
		auto brake = vehicle_models::display_nbt(
				model, vehicle_models::brake_item_model(model), scale_, false, 0.0);
		brake["Tags"] = {"arnis.car.part", "arnis.car.tail"};
		brake["teleport_duration"] = 2;
		brake["view_range"] = 3.0f;
		brake["Rotation"] = rotation;
		brake["brightness"] = {{"sky", 7}, {"block", 7}};
		editor.add_entity_exact(
				"minecraft:item_display", x, y, z, seed + 2, std::move(brake));
	}
}

nlohmann::json CarNetwork::bedrock_data() const
{
	const auto tenths = [](double value) {
		return static_cast<std::int64_t>(std::llround(value * 10.0));
	};
	nlohmann::json lanes = nlohmann::json::array();
	for (const auto &segment : segments_) {
		std::vector<std::int64_t> points;
		points.reserve(segment.points.size() * 3);
		std::array<std::int64_t, 3> previous{};
		for (const auto &point : segment.points) {
			const std::array<std::int64_t, 3> at{
					tenths(point.x), tenths(point.y), tenths(point.z)};
			for (std::size_t axis = 0; axis < at.size(); ++axis)
				points.push_back(at[axis] - previous[axis]);
			previous = at;
		}
		std::vector<std::size_t> turns;
		turns.reserve(segment.next.size() * 3);
		for (const auto &turn : segment.next) {
			turns.push_back(turn.lane);
			turns.push_back(turn.entry);
			turns.push_back(turn.crossing ? 1 : 0);
		}
		nlohmann::json lane{{"p", comma_list(points)}, {"n", comma_list(turns)},
				{"v", segment.speed}};
		if (segment.merge_entry)
			lane["merge"] = MERGE_GAP * size_;
		std::vector<int> caps;
		for (std::size_t i = 0; i < segment.points.size(); ++i) {
			if (segment.points[i].cap) {
				caps.push_back(static_cast<int>(i));
				caps.push_back(*segment.points[i].cap);
			}
		}
		if (!caps.empty())
			lane["m"] = comma_list(caps);
		lanes.push_back(std::move(lane));
	}

	const auto bodies = all_bodies();
	nlohmann::json body_names = nlohmann::json::array();
	for (const auto &[kind, colour] : bodies)
		body_names.push_back(body_name(kind, colour));
	nlohmann::json start = nlohmann::json::array();
	for (const auto &car : cars_) {
		const auto it = std::find_if(bodies.begin(), bodies.end(), [&](const auto &body) {
			return body.first == car.kind && body.second == car.colour;
		});
		if (it == bodies.end())
			throw std::logic_error("Bedrock car has no matching body definition");
		const auto body = static_cast<std::size_t>(it - bodies.begin());
		const auto hundredths = [](double value) {
			return std::round(value * 100.0) / 100.0;
		};
		start.push_back({car.segment, car.target, hundredths(car.position[0]),
				hundredths(car.position[1]), hundredths(car.position[2]), body,
				car.pace});
	}

	nlohmann::json colours = nlohmann::json::object();
	for (const auto &[kind, _] : KINDS) {
		const auto values = respawn_colours(vehicle_colours(kind));
		colours[kind_name(kind)] = values;
	}
	nlohmann::json spot_grid = nlohmann::json::object();
	for (const auto &[cell, spots] : spots_) {
		std::vector<std::size_t> flat;
		for (const auto &[lane, point] : spots) {
			flat.push_back(lane);
			flat.push_back(point);
		}
		spot_grid[std::to_string(cell.first) + "_" + std::to_string(cell.second)] =
				comma_list(flat);
	}
	nlohmann::json long_kinds = nlohmann::json::array();
	for (const auto &[kind, weight] : KINDS) {
		(void)weight;
		if (is_long(kind))
			long_kinds.push_back(kind_name(kind));
	}
	nlohmann::json kind_rules = nlohmann::json::array();
	for (const auto &[kind, weight] : KINDS)
		kind_rules.push_back({kind_name(kind), weight});
	nlohmann::json look = nlohmann::json::array();
	for (const auto &[at, radius, close] : LOOK)
		look.push_back({at, radius, close});
	nlohmann::json parking = nlohmann::json::object();
	std::set<std::tuple<int, int, int>> parked_cells;
	const auto floor_cell = [](int value) {
		return value >= 0 ? value / 64 : (value - 63) / 64;
	};
	for (const auto &car : grid_cars_) {
		const int x = static_cast<int>(std::floor(car.x));
		const int z = static_cast<int>(std::floor(car.z));
		if (!parked_cells.emplace(x, z, car.y).second)
			continue;
		const std::string id = car.model + "_" + colour_name(car.colour);
		parking[std::to_string(floor_cell(x)) + "_" + std::to_string(floor_cell(z))]
				.push_back({std::round(car.x * 100.0) / 100.0, car.y,
						std::round(car.z * 100.0) / 100.0,
						std::round(car.yaw * 100.0) / 100.0, id});
	}
	std::vector<ParkedCar> parked_snapshot;
	{
		std::lock_guard lock(bedrock_parking_->mutex);
		parked_snapshot = bedrock_parking_->cars;
	}
	std::stable_sort(parked_snapshot.begin(), parked_snapshot.end(),
			[](const ParkedCar &a, const ParkedCar &b) {
				return std::tuple{static_cast<int>(std::floor(a.x)),
							   static_cast<int>(std::floor(a.z)), a.y, a.model, a.colour,
							   std::bit_cast<std::uint64_t>(a.yaw)} <
					   std::tuple{static_cast<int>(std::floor(b.x)),
							   static_cast<int>(std::floor(b.z)), b.y, b.model, b.colour,
							   std::bit_cast<std::uint64_t>(b.yaw)};
			});
	for (const auto &car : parked_snapshot) {
		const int x = static_cast<int>(std::floor(car.x));
		const int z = static_cast<int>(std::floor(car.z));
		if (!parked_cells.emplace(x, z, car.y).second)
			continue;
		std::string kind =
				car.model.starts_with("car_") ? car.model.substr(4) : car.model;
		if (size_ != 1.0)
			kind = "park_" + kind;
		const std::string id = "car_" + kind + "_" + colour_name(car.colour);
		parking[std::to_string(floor_cell(x)) + "_" + std::to_string(floor_cell(z))]
				.push_back({std::round(car.x * 100.0) / 100.0, car.y,
						std::round(car.z * 100.0) / 100.0,
						std::round(car.yaw * 100.0) / 100.0, id});
	}

	return {{"size", size_},
			{"accel", std::max(1, rust_numeric::round_i32(
										  ACCEL_MPS2 * 0.01 * scale_ * 1000.0))},
			{"lanes", std::move(lanes)}, {"start", std::move(start)},
			{"spots", std::move(spot_grid)}, {"bodies", std::move(body_names)},
			{"colours", std::move(colours)}, {"parking", std::move(parking)},
			{"rules",
					{{"look", std::move(look)}, {"same_way", SAME_WAY_DEG},
							{"long_extra", LONG_EXTRA}, {"stacked", STACKED},
							{"traffic_lengths",
									{driving_size(VehicleKind::Sedan).first,
											driving_size(VehicleKind::Bus).first}},
							{"close_ahead", {CLOSE_AHEAD, CLOSE_ROUND}},
							{"long_close_ahead", {LONG_CLOSE_AHEAD, LONG_CLOSE_ROUND}},
							{"long_kinds", std::move(long_kinds)},
							{"crossing", {CROSSING_AT.first, CROSSING_AT.second}},
							{"player", PLAYER_AT}, {"give_way", GIVE_WAY_STEPS},
							{"pace", PACE}, {"near", MAX_NEAR}, {"spot_cell", SPOT_CELL},
							{"kinds", std::move(kind_rules)}}}};
}

nlohmann::json CarNetwork::bedrock_drive(
		const std::optional<::arnis::element_processing::fm_police::Chase> &chase) const
{
	const double scale = std::clamp(scale_, 0.05, 3.0);
	const auto speed = [scale](double metres_per_second) {
		return metres_per_second * scale / 20.0;
	};
	const auto kind = [this](VehicleKind vehicle, double body_size) {
		const auto [length, width] = driving_size(vehicle);
		const double radius =
				is_long(vehicle) ? 1.2 * length : std::max(1.05 * length, 4.0);
		return nlohmann::json::array(
				{length * 0.5 * body_size * 0.9, width * 0.5 * body_size * 0.75,
						length * 0.3 * body_size, radius * body_size});
	};
	nlohmann::json kinds = nlohmann::json::object();
	for (const auto &[vehicle, weight] : KINDS) {
		(void)weight;
		kinds[kind_name(vehicle)] = kind(vehicle, size_);
	}
	if (size_ != 1.0) {
		for (const auto &park_kind : PARK_KINDS) {
			const auto vehicle = vehicle_kind_for_model(park_kind.model);
			if (vehicle)
				kinds["park_" + std::string(kind_name(*vehicle))] = kind(*vehicle, 1.0);
		}
	}
	if (!grid_cars_.empty()) {
		const auto racing_kind = [&](double length, double width) {
			const double radius = std::max(1.05 * length, 4.0);
			return nlohmann::json::array({length * 0.5 * size_ * 0.9,
					width * 0.5 * size_ * 0.75, length * 0.3 * size_, radius * size_});
		};
		// Bounds are from the model source in metres (16 model units per metre).
		kinds["formula"] = racing_kind(84.0 / 16.0, 32.0 / 16.0);
		kinds["gt"] = racing_kind(76.0 / 16.0, 35.0 / 16.0);
	}
	const auto accel = [scale](double metres_per_second_squared) {
		return metres_per_second_squared * scale / 400.0;
	};
	const auto size = std::max(scale, 0.4);
	nlohmann::json rules{{"top", speed(27.0)}, {"reverse", speed(6.0)},
			{"gas", accel(4.0)}, {"brake", accel(8.0)}, {"rgas", accel(2.5)},
			{"hand", accel(9.0)}, {"roll", accel(0.3)}, {"air", accel(0.7)},
			{"grip", accel(8.0)}, {"car_grip", accel(10.0)}, {"slide", speed(4.0)},
			{"knock", speed(2.0)}, {"sweep_from", 0.4}, {"sweep_step", 0.7},
			{"steer_rate", 0.16}, {"steer_back", 0.24}, {"climb", 0.25},
			{"gravity", 0.08}, {"hint", 5}, {"tow_after", 120}, {"tow_near", 32},
			{"kmh", 72.0 / scale},
			{"body", nlohmann::json::array(
							 {-1.8 * size, -0.9 * size, 0.0, 0.9 * size, 1.8 * size})},
			{"body_r", size},
			{"full_body", nlohmann::json::array({-1.8, -0.9, 0.0, 0.9, 1.8})},
			{"full_body_r", 1.0},
			{"long_body", nlohmann::json::array({-3.6 * size, -2.4 * size, -1.2 * size,
								  0.0, 1.2 * size, 2.4 * size, 3.6 * size})},
			{"long_body_r", 1.3 * size}, {"person", 0.8 * size},
			{"race", {{"top", speed(42.0)}, {"gas", accel(9.0)}, {"brake", accel(15.0)},
							 {"hand", accel(15.0)}, {"car_grip", accel(18.0)}}}};
	nlohmann::json police = nullptr;
	if (chase) {
		const auto setup = police_setup(*chase);
		const double length = ::arnis::element_processing::fm_police::PROBE_LENGTH;
		const double width = ::arnis::element_processing::fm_police::PROBE_WIDTH;
		const nlohmann::json police_kind = nlohmann::json::array(
				{length * 0.5 * size_ * 0.9, width * 0.5 * size_ * 0.75,
						length * 0.3 * size_, length * 1.2 * size_});
		police = ::arnis::element_processing::fm_police::bedrock_rules(
				scale_, police_kind, setup.refuges, setup.roads);
	}
	return {{"rules", std::move(rules)}, {"kinds", std::move(kinds)},
			{"police", std::move(police)}};
}

std::vector<bedrock_addon::Body> CarNetwork::bedrock_bodies(bool police) const
{
	std::vector<bedrock_addon::Body> out;
	const auto definitions = all_bodies();
	out.reserve(definitions.size() + (grid_cars_.empty() ? 0 : 6));
	for (const auto &[kind, colour] : definitions) {
		bedrock_addon::Body body;
		body.name = body_name(kind, colour);
		body.fleet = bedrock_addon::Fleet::Car;
		body.look = vehicle_models::Look::plain(std::string(vehicle_model_name(kind)),
				colour_name(colour), std::string(colour));
		body.size = size_;
		out.push_back(std::move(body));
	}
	if (size_ != 1.0) {
		for (const auto &kind : PARK_KINDS) {
			const std::string name = "park_" + std::string(kind.model.substr(4));
			for (const auto &[colour, weight] : park_colours(kind.model)) {
				(void)weight;
				bedrock_addon::Body body;
				body.name = "car_" + name + "_" + colour_name(colour);
				body.fleet = bedrock_addon::Fleet::Car;
				body.look = vehicle_models::Look::plain(std::string(kind.model),
						colour_name(colour), std::string(colour));
				body.size = 1.0;
				out.push_back(std::move(body));
			}
		}
	}
	if (!grid_cars_.empty()) {
		for (const auto &[model, colours] : {
					 std::pair{"car_formula",
							 std::array<std::string_view, 3>{
									 {"minecraft:red_concrete", "minecraft:cyan_concrete",
											 "minecraft:yellow_concrete"}}},
					 std::pair{"car_gt",
							 std::array<std::string_view, 3>{{"minecraft:blue_concrete",
									 "minecraft:orange_concrete",
									 "minecraft:green_concrete"}}}}) {
			for (const auto colour : colours) {
				bedrock_addon::Body body;
				body.name = std::string(model) + "_" + colour_name(std::string(colour));
				body.fleet = bedrock_addon::Fleet::Car;
				body.look = vehicle_models::Look::plain(std::string(model),
						colour_name(std::string(colour)), std::string(colour));
				body.size = size_;
				out.push_back(std::move(body));
			}
		}
	}
	if (police) {
		const auto looks = ::arnis::element_processing::fm_police::looks();
		bedrock_addon::Body body;
		body.name = "car_police";
		body.fleet = bedrock_addon::Fleet::Car;
		body.look = looks.front();
		body.size = size_;
		for (std::size_t i = 0; i < bedrock_addon::PART_KEYS.size(); ++i) {
			const std::string shown =
					i == 0 ? "!q.property('arnis:siren')"
					: i == 1
							? "q.property('arnis:siren') && math.mod(q.life_time, 0.6) < 0.3"
							: "q.property('arnis:siren') && math.mod(q.life_time, 0.6) >= 0.3";
			body.parts.push_back(
					{std::string(bedrock_addon::PART_KEYS[i]), looks[i + 1], shown});
		}
		out.push_back(std::move(body));
	}
	return out;
}

} // namespace arnis::highways::cars
