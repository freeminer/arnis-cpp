#pragma once

#include "../../../arnis_types.h"
#include "../vehicle_models.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace arnis::element_processing::fm_police
{

enum class Refuge
{
	Station,
	TownHall,
	Spawn,
};

using MapRefuge = std::tuple<double, double, Refuge>;
using RoadRefuge = std::pair<std::array<double, 3>, Refuge>;
using RoadProbe = std::function<std::optional<std::array<double, 3>>(double, double)>;

struct Chase
{
	std::vector<MapRefuge> on_map;
	std::optional<std::pair<double, double>> spawn;
};

struct Roads
{
	std::vector<std::int32_t> len;
	std::vector<std::vector<std::size_t>> pre;
	std::vector<std::optional<std::size_t>> rev;
};

struct JavaSetup
{
	double size{1.0};
	double scale{1.0};
	std::string geometry;
	std::vector<RoadRefuge> refuges;
	Roads roads;
};

inline constexpr double PROBE_LENGTH = 4.4;
inline constexpr double PROBE_WIDTH = 1.2;

std::vector<vehicle_models::Look> looks();
std::string java_geometry(double size);
std::string java_stars_json(
		std::size_t stars, std::optional<bool> driving, bool stop_warning);
std::string java_hud(std::optional<bool> driving);
std::string java_speedometer();
std::string java_body(double size);
std::vector<std::pair<std::string, std::string>> java_player_functions();
std::vector<std::pair<std::string, std::string>> java_capture_spawn_functions(
		const JavaSetup &setup);
std::vector<std::pair<std::string, std::string>> java_runtime_functions(
		const JavaSetup &setup);
std::vector<std::pair<std::string, std::vector<std::uint8_t>>> sound_files();
std::string roads_load(const Roads &roads);
std::string refuge_function(const std::vector<RoadRefuge> &refuges);
std::vector<MapRefuge> refuges_on_map(const std::vector<ProcessedElement> &elements);
std::vector<RoadRefuge> pick_refuges(const std::vector<MapRefuge> &on_map,
		std::optional<std::pair<double, double>> spawn, const RoadProbe &road);
nlohmann::json bedrock_rules(double scale, nlohmann::json kind,
		const std::vector<RoadRefuge> &refuges, const Roads &roads);

} // namespace arnis::element_processing::fm_police
