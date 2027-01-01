#include "fm_police.h"

#include "../assets_root.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string_view>
#include <utility>

namespace arnis::element_processing::fm_police
{
namespace
{
constexpr std::string_view CAR_MODEL = "car_police";
constexpr std::string_view BAR_MODELS[] = {
		"police_bar_off", "police_bar_a", "police_bar_b"};
constexpr std::string_view LIVERY = "std";
constexpr std::string_view SILVER = "minecraft:light_gray_concrete";
constexpr std::string_view BLUE = "minecraft:blue_concrete";
constexpr std::int32_t SIREN_RANGE = 96;
constexpr double PROBE_ALONG = 0.9;
constexpr double PROBE_ACROSS = 0.75;
constexpr double POLICE_RADIUS = 1.2 * PROBE_LENGTH;
constexpr double DEDUP_DISTANCE = 30.0;
constexpr std::size_t MAX_REFUGES = 64;
constexpr std::int32_t NO_WAY = 1'000'000;
constexpr std::int32_t HEAT_STEAL = 150;
constexpr std::int32_t HEAT_CRASH = 50;
constexpr std::int32_t HEAT_RAM_POLICE = 150;
constexpr std::int32_t HEAT_NEAR_MISS = 60;
constexpr std::int32_t HEAT_MAX = 2000;
constexpr std::int32_t STARS[]{100, 300, 600, 1000, 1500};
constexpr std::pair<std::int32_t, std::int32_t> SPEEDING_KMH[]{{65, 1}, {85, 2}};
constexpr std::int32_t LOST_AFTER = 10;
constexpr std::int32_t COOL_DOWN = 20;
constexpr std::int32_t GRACE = 20;
constexpr std::int32_t SEEN = 64;
constexpr std::int32_t UNITS = 5;
constexpr std::int32_t UNITS_ALL = 10;
constexpr std::int32_t SPAWN_NEAR = 32;
constexpr std::int32_t SPAWN_FAR = 96;
constexpr std::int32_t SPAWN_HIDDEN = 24;
constexpr std::int32_t SPAWN_ROAD = 160;
constexpr std::int32_t GIVE_UP = 220;
constexpr std::int32_t HUNT = 24;
constexpr double TOP_MPS = 31.0;
constexpr double BEND_MPS = 17.0;
constexpr double CORNER_MPS = 9.0;
constexpr double CLOSE_MPS = 12.0;
constexpr double NEAR_MPS = 7.0;
constexpr double CREEP_MPS = 3.5;
constexpr double PATROL_MPS = 12.0;
constexpr double NEW_UNIT_MPS = 10.0;
constexpr double SPEED_BAND_MPS = 0.5;
constexpr std::int32_t LOOK_BLOCKS = 6;
constexpr double LOOK_PER_MPS = 1.0;
constexpr std::int32_t WHEEL_RATE = 12;
constexpr std::int32_t BUST_CLOSE = 8;
constexpr std::int32_t BUST_FAR = 16;
constexpr std::int32_t BUST_POINTS = 6;
constexpr double BUST_MPS = 1.5;
constexpr double PULL_OVER = 3.0;
constexpr std::int32_t PULL_OVER_TICKS = 140;
constexpr double PULL_OVER_MPS = 2.5;
constexpr double PULL_OVER_BRAKE = 4.0;
constexpr double PULL_OVER_ANGLE = 25.0;
constexpr double PULL_OVER_RATE = 2.5;
constexpr std::int32_t HOLD_AFTER_STUCK = 4;
constexpr std::int32_t STUCK_TICKS = 12;
constexpr std::int32_t BLOCKED_TICKS = 40;
constexpr std::int32_t BACK_OUT_TICKS = 20;
constexpr std::int32_t GIVE_UP_STUCK = 2;
constexpr std::int32_t ARRIVED = 12;
constexpr std::int32_t WAY_REACH = 480;
constexpr std::int32_t WAY_STEP = 8;
constexpr std::int32_t WAY_LANES_PER_TICK = 40;
constexpr std::int32_t WAY_SECONDS = 2;
constexpr std::int32_t WAY_MOVED = 32;
constexpr std::int32_t TURN_ROUND = 24;
constexpr std::int32_t TURN_ROUND_SECONDS = 6;
constexpr std::int32_t ROADS_AFTER_STUCK = 100;
constexpr std::int32_t PATROL_SECONDS = 60;
constexpr std::int32_t NO_PROGRESS_SECONDS = 8;
constexpr std::int32_t NEAR_MISS_TICKS = 20;
constexpr std::int32_t SIREN_TICKS = 26;

std::string int_array(const std::vector<std::int64_t> &values)
{
	std::ostringstream out;
	out << "[I;";
	for (std::size_t i = 0; i < values.size(); ++i) {
		if (i != 0)
			out << ',';
		out << values[i];
	}
	out << ']';
	return out.str();
}

template <typename F>
void for_refuge_points(const ProcessedElement &element, F &&visit)
{
	if (element.is_node()) {
		const auto &node = element.as_node();
		visit(static_cast<double>(node.x), static_cast<double>(node.z));
	} else if (element.is_way()) {
		for (const auto &node : element.as_way().nodes)
			visit(static_cast<double>(node.x), static_cast<double>(node.z));
	} else if (element.is_relation()) {
		for (const auto &member : element.as_relation().members) {
			if (member.role == ProcessedMemberRole::Inner)
				continue;
			for (const auto &node : member.way->nodes)
				visit(static_cast<double>(node.x), static_cast<double>(node.z));
		}
	}
}
} // namespace

std::vector<vehicle_models::Look> looks()
{
	auto car = vehicle_models::Look::plain(
			std::string(CAR_MODEL), std::string(LIVERY), std::string(SILVER));
	car.colours[2] = std::string(BLUE);
	std::vector<vehicle_models::Look> out;
	out.reserve(1 + std::size(BAR_MODELS));
	out.push_back(std::move(car));
	for (const auto model : BAR_MODELS)
		out.push_back(vehicle_models::Look::plain(
				std::string(model), std::string(LIVERY), "minecraft:black_concrete"));
	return out;
}

std::string java_geometry(double size)
{
	const double axle = 0.3 * PROBE_LENGTH * size;
	const double radius = POLICE_RADIUS * size;
	std::ostringstream out;
	out << "{l:" << std::fixed << std::setprecision(3)
		<< PROBE_LENGTH / 2.0 * size * PROBE_ALONG
		<< "d,w:" << PROBE_WIDTH / 2.0 * size * PROBE_ACROSS << "d,a:" << axle
		<< "d,b:" << std::llround(2.0 * axle * 1000.0)
		<< ",t:" << std::llround((18000.0 / std::acos(-1.0)) / radius) << '}';
	return out.str();
}

std::vector<std::pair<std::string, std::vector<std::uint8_t>>> sound_files()
{
	const auto path = assets::path("minecraft/sounds/police_siren.ogg");
	std::ifstream input(path, std::ios::binary);
	std::vector<std::uint8_t> siren;
	if (input) {
		input.seekg(0, std::ios::end);
		const auto size = input.tellg();
		if (size > 0) {
			siren.resize(static_cast<std::size_t>(size));
			input.seekg(0, std::ios::beg);
			input.read(reinterpret_cast<char *>(siren.data()),
					static_cast<std::streamsize>(siren.size()));
			if (!input)
				siren.clear();
		}
	}
	const auto sounds =
			std::string(
					"{\"police.siren\":{\"sounds\":[{\"name\":\"arnis:police_siren\",\"attenuation_distance\":") +
			std::to_string(SIREN_RANGE) + "]}}}";
	return {{"assets/arnis/sounds.json",
					std::vector<std::uint8_t>(sounds.begin(), sounds.end())},
			{"assets/arnis/sounds/police_siren.ogg", std::move(siren)}};
}

std::string roads_load(const Roads &roads)
{
	std::vector<std::int64_t> lengths;
	std::vector<std::int64_t> reverse;
	std::vector<std::int64_t> none;
	lengths.reserve(roads.len.size());
	reverse.reserve(roads.rev.size());
	none.reserve(roads.len.size());
	for (const auto length : roads.len) {
		lengths.push_back(length);
		none.push_back(NO_WAY);
	}
	for (const auto lane : roads.rev)
		reverse.push_back(lane ? static_cast<std::int64_t>(*lane) : -1);

	std::ostringstream out;
	out << "data modify storage arnis:police g set value {len:" << int_array(lengths)
		<< ",rev:" << int_array(reverse) << ",none:" << int_array(none) << ",pre:[]}\n";
	for (std::size_t first = 0; first < roads.pre.size(); first += 256) {
		const auto last = std::min(first + 256, roads.pre.size());
		out << "data modify storage arnis:police gb set value [";
		for (std::size_t i = first; i < last; ++i) {
			if (i != first)
				out << ',';
			std::vector<std::int64_t> incoming;
			incoming.reserve(roads.pre[i].size());
			for (const auto lane : roads.pre[i])
				incoming.push_back(static_cast<std::int64_t>(lane));
			out << int_array(incoming);
		}
		out << "]\ndata modify storage arnis:police g.pre append from storage arnis:police gb[]\n";
	}
	out << "data remove storage arnis:police gb\n";
	return out.str();
}

std::string refuge_function(const std::vector<RoadRefuge> &refuges)
{
	if (refuges.empty())
		return "# Nowhere to bring the player: they are let go where they were caught.\n"
			   "title @s subtitle {\"text\":\"Pursuit ended\",\"color\":\"gray\"}\n";

	constexpr std::int32_t RINGS[]{64, 128, 256, 512, 1024, 2048, 4096, 30'000'000};
	const auto reason = [](Refuge refuge) -> const char * {
		switch (refuge) {
		case Refuge::Station:
			return "Brought to the police station";
		case Refuge::TownHall:
			return "Brought to the town hall";
		case Refuge::Spawn:
			return "Back at spawn";
		}
		return "The police took the car";
	};

	std::ostringstream out;
	for (const auto ring : RINGS) {
		for (const auto &[position, refuge] : refuges) {
			out << "execute positioned " << std::fixed << std::setprecision(2)
				<< position[0] << ' ' << position[1] << ' ' << position[2]
				<< " if entity @s[distance=.." << ring
				<< "] run return run function arnis:cars/police/brought {x:"
				<< position[0] << ",y:" << position[1] << ",z:" << position[2]
				<< ",said:\"" << reason(refuge) << "\"}\n";
		}
	}
	return out.str();
}

std::string java_stars_json(
		std::size_t stars, std::optional<bool> driving, bool stop_warning)
{
	std::string lit;
	std::string dark;
	for (std::size_t i = 0; i < stars; ++i)
		lit += "★";
	for (std::size_t i = stars; i < 5; ++i)
		dark += "★";

	std::ostringstream out;
	out << "[{\"text\":\"" << lit << "\",\"color\":\"gold\"}," << "{\"text\":\"" << dark
		<< "\",\"color\":\"dark_gray\"}";
	if (driving) {
		out << ",{\"text\":\"   \"}";
		if (*driving)
			out << ",{\"text\":\"R  \",\"color\":\"gold\"}";
		out << ",{\"score\":{\"name\":\"#kmh\",\"objective\":\"arnis.car\"},"
			<< "\"color\":\"white\"},{\"text\":\" km/h\",\"color\":\"gray\"}";
	}
	if (stop_warning)
		out << ",{\"text\":\"   Stop, police!\",\"color\":\"red\"}";
	out << ']';
	return out.str();
}

std::string java_hud(std::optional<bool> driving)
{
	std::ostringstream out;
	for (const bool stop_warning : {true, false}) {
		for (std::size_t stars = 1; stars <= std::size(STARS); ++stars) {
			out << "execute if score @s arnis.wanted matches " << stars;
			if (stop_warning)
				out << " if score @s arnis.bust matches 1..";
			out << " run return run title @s actionbar "
				<< java_stars_json(stars, driving, stop_warning) << '\n';
		}
	}
	return out.str();
}

std::string java_speedometer()
{
	std::ostringstream out;
	out << "execute if score @s arnis.pm matches 1.. run scoreboard players remove @s arnis.pm 4\n"
		<< "scoreboard players set #seen arnis.car 1\n"
		<< "execute if score @s arnis.lost matches " << LOST_AFTER
		<< ".. run scoreboard players set #seen arnis.car 0\n";
	for (const auto &[kmh, heat] : SPEEDING_KMH)
		out << "execute if score #seen arnis.car matches 1 if score #kmh arnis.car matches "
			<< kmh
			<< ".. unless score @s arnis.wcool matches 1.. run scoreboard players add @s arnis.heat "
			<< heat << '\n';
	out << "execute unless score @s arnis.wanted matches 1.. if score #v arnis.car matches 0.. run return run title @s actionbar [{\"score\":{\"name\":\"#kmh\",\"objective\":\"arnis.car\"},\"color\":\"white\"},{\"text\":\" km/h\",\"color\":\"gray\"}]\n"
		<< "execute unless score @s arnis.wanted matches 1.. run return run title @s actionbar [{\"text\":\"R  \",\"color\":\"gold\"},{\"score\":{\"name\":\"#kmh\",\"objective\":\"arnis.car\"},\"color\":\"white\"},{\"text\":\" km/h\",\"color\":\"gray\"}]\n"
		<< "execute if score #v arnis.car matches ..-1 run return run function arnis:cars/police/hud_reverse\n"
		<< java_hud(false);
	return out.str();
}

std::string java_body(double size)
{
	const auto police_looks = looks();
	std::ostringstream out;
	const auto part = [&](std::string_view tags, std::string_view model,
							  std::string_view item_model, bool up,
							  std::string_view extra) {
		out << "$summon item_display $(x) " << (up ? "$(y1)" : "$(y)")
			<< " $(z) {Tags:[\"arnis.car.part\"" << tags
			<< "],teleport_duration:1,view_range:3f,"
			<< vehicle_models::display_snbt(model, item_model, size, false,
					   up ? vehicle_models::LIFT : 0.0, extra)
			<< "}\n";
	};
	part(",\"arnis.car.lift\"", CAR_MODEL,
			vehicle_models::item_model(police_looks.front()), true, "");
	part(",\"arnis.car.lift\",\"arnis.police.bar\"", BAR_MODELS[0],
			vehicle_models::item_model(police_looks[1]), true, "");
	part(",\"arnis.car.tail\"", CAR_MODEL, vehicle_models::brake_item_model(CAR_MODEL),
			false, ",brightness:{sky:7,block:7}");
	return out.str();
}

std::vector<std::pair<std::string, std::string>> java_player_functions()
{
	std::vector<std::pair<std::string, std::string>> out;
	std::ostringstream stars;
	stars << "scoreboard players set @s arnis.wanted 0\n";
	for (std::size_t i = 0; i < std::size(STARS); ++i)
		stars << "execute if score @s arnis.heat matches " << STARS[i]
			  << ".. run scoreboard players set @s arnis.wanted " << i + 1 << '\n';
	out.emplace_back("stars", stars.str());
	out.emplace_back("calm",
			"scoreboard players set @s arnis.wanted 0\n"
			"scoreboard players set @s arnis.lost 0\n"
			"scoreboard players set @s arnis.bust 0\n"
			"execute if score @s arnis.pid matches 1.. run function arnis:cars/police/way_drop\n");
	out.emplace_back("clear", "scoreboard players set @s arnis.deaths 0\n"
							  "scoreboard players set @s arnis.heat 0\n"
							  "function arnis:cars/police/calm\n");
	out.emplace_back("more",
			"# Give time to respond once at chase start, not for each replacement unit.\n"
			"execute if score #was arnis.car matches 0 run scoreboard players set @s arnis.lost 0\n"
			"playsound minecraft:block.note_block.bell player @s ~ ~ ~ 0.7 0.71\n"
			"playsound minecraft:block.note_block.bell player @s ~ ~ ~ 0.7 0.53\n");
	out.emplace_back("away",
			"scoreboard players set @s arnis.lost 0\n"
			"scoreboard players set @s arnis.bust 0\n"
			"title @s actionbar {\"text\":\"You lost the police\",\"color\":\"green\"}\n"
			"playsound minecraft:block.note_block.chime player @s ~ ~ ~ 0.8 1.2\n");
	out.emplace_back("brought",
			"$tp @s $(x) $(y) $(z)\n"
			"$title @s subtitle {\"text\":\"$(said)\",\"color\":\"gray\"}\n");
	out.emplace_back("foot",
			R"(# How far the player went this second, squared, in tenths of a block: someone running
# away on foot is not standing still.
execute store result score #fx arnis.car run data get entity @s Pos[0] 10
execute store result score #fz arnis.car run data get entity @s Pos[2] 10
scoreboard players operation #dx arnis.car = #fx arnis.car
scoreboard players operation #dx arnis.car -= @s arnis.fx
scoreboard players operation #dz arnis.car = #fz arnis.car
scoreboard players operation #dz arnis.car -= @s arnis.fz
scoreboard players operation @s arnis.fx = #fx arnis.car
scoreboard players operation @s arnis.fz = #fz arnis.car
execute if score #dx arnis.car matches 3000.. run scoreboard players set #dx arnis.car 3000
execute if score #dx arnis.car matches ..-3000 run scoreboard players set #dx arnis.car -3000
execute if score #dz arnis.car matches 3000.. run scoreboard players set #dz arnis.car 3000
execute if score #dz arnis.car matches ..-3000 run scoreboard players set #dz arnis.car -3000
scoreboard players operation #dx arnis.car *= #dx arnis.car
scoreboard players operation #dz arnis.car *= #dz arnis.car
scoreboard players operation #dx arnis.car += #dz arnis.car
scoreboard players operation #foot arnis.car = #dx arnis.car
)");
	out.emplace_back(
			"my_speed", R"(scoreboard players operation #id arnis.car = @s arnis.car
execute as @e[type=marker,tag=arnis.car.driven,tag=!arnis.police,distance=..14] if score @s arnis.car = #id arnis.car run scoreboard players operation #ms arnis.car = @s arnis.wv
execute if score #ms arnis.car matches ..-1 run scoreboard players operation #ms arnis.car *= #neg1 arnis.car
)");
	out.emplace_back("brush",
			"# Run as a car that drove through someone walking: a near miss, at speed, once a while.\n"
			"execute if score #av arnis.car < #w_miss arnis.car run return 0\n"
			"execute as @a[tag=arnis.at_wheel] unless score @s arnis.pm matches 1.. unless score @s arnis.wcool matches 1.. run scoreboard players add @s arnis.heat " +
					std::to_string(HEAT_NEAR_MISS) +
					"\nscoreboard players set @a[tag=arnis.at_wheel] arnis.pm " +
					std::to_string(NEAR_MISS_TICKS) + "\n");
	out.emplace_back("stolen",
			"# Run as a player taking the wheel of a car from the traffic.\n"
			"execute unless score @s arnis.wcool matches 1.. run scoreboard players add @s arnis.heat " +
					std::to_string(HEAT_STEAL) + "\n");
	out.emplace_back("bump",
			"# Run as a car that ran into something. A police car ramming a driven car slows it down;\n"
			"# a driver hitting cars at speed, or stopping short of people, is reported.\n"
			"execute if entity @s[tag=arnis.police] if score #av arnis.car >= #w_knock arnis.car as @e[type=marker,tag=arnis.car.bumped,tag=arnis.car.driven,tag=!arnis.police] run function arnis:cars/police/rammed\n"
			"execute if entity @s[tag=arnis.police] run return 0\n"
			"scoreboard players set #heat arnis.car 0\n"
			"execute if score #hit arnis.car matches 2 if score #av arnis.car >= #w_miss arnis.car run scoreboard players set #heat arnis.car " +
					std::to_string(HEAT_NEAR_MISS) +
					"\nexecute if score #hit arnis.car matches 1 if score #av arnis.car >= #w_knock arnis.car if entity @e[tag=arnis.car.bumped] run scoreboard players set #heat arnis.car " +
					std::to_string(HEAT_CRASH) +
					"\nexecute if score #hit arnis.car matches 1 if score #av arnis.car >= #w_knock arnis.car if entity @e[tag=arnis.car.bumped,tag=arnis.police] run scoreboard players set #heat arnis.car " +
					std::to_string(HEAT_RAM_POLICE) +
					"\nexecute if score #heat arnis.car matches 1.. as @a[tag=arnis.at_wheel] unless score @s arnis.wcool matches 1.. run scoreboard players operation @s arnis.heat += #heat arnis.car\n");
	out.emplace_back("rammed",
			"scoreboard players operation @s arnis.wv *= #6 arnis.car\n"
			"scoreboard players operation @s arnis.wv /= #10 arnis.car\n");
	return out;
}

std::vector<std::pair<std::string, std::string>> java_capture_spawn_functions(
		const JavaSetup &setup)
{
	const auto runtime_scale = std::clamp(setup.scale, 0.05, 3.0);
	const auto scaled_speed = [&](double metres_per_second) {
		return static_cast<std::int32_t>(
				std::llround(metres_per_second * runtime_scale / 20.0 * 10'000.0));
	};
	std::vector<std::pair<std::string, std::string>> out;
	out.emplace_back("caught",
			"# Standing still by a police car, on foot or in a car: twice as quick close up.\n"
			"execute unless score #pview arnis.car matches 2.. run return run scoreboard players set @s arnis.bust 0\n"
			"scoreboard players set #ms arnis.car 0\n"
			"execute if entity @s[tag=arnis.driving] run function arnis:cars/police/my_speed\n"
			"execute if score #ms arnis.car > #w_bust arnis.car run return run scoreboard players set @s arnis.bust 0\n"
			"execute unless entity @s[tag=arnis.driving] if score #foot arnis.car > #w_bust_foot arnis.car run return run scoreboard players set @s arnis.bust 0\n"
			"scoreboard players add @s arnis.bust 1\n"
			"execute if score #pview arnis.car matches 3 run scoreboard players add @s arnis.bust 1\n"
			"execute if score @s arnis.bust matches " +
					std::to_string(BUST_POINTS) +
					".. run return run function arnis:cars/police/busted\n"
					"playsound minecraft:block.note_block.bass player @s ~ ~ ~ 0.9 0.6\n");
	out.emplace_back("busted",
			"# Caught: the car is taken, and the player is brought away.\n"
			"title @s actionbar \"\"\n"
			"title @s times 5 50 15\n"
			"title @s title {\"text\":\"BUSTED\",\"color\":\"red\",\"bold\":true}\n"
			"playsound minecraft:block.iron_door.close player @s ~ ~ ~ 1 0.8\n"
			"effect give @s minecraft:blindness 2 0 true\n"
			"scoreboard players operation #id arnis.car = @s arnis.car\n"
			"ride @s dismount\n"
			"execute if entity @s[tag=arnis.driving] as @e[type=marker,tag=arnis.car.driven,tag=!arnis.police,tag=!arnis.car.race,distance=..14] if score @s arnis.car = #id arnis.car at @s run function arnis:cars/despawn\n"
			"tag @s remove arnis.driving\n"
			"tag @s remove arnis.riding\n"
			"scoreboard players reset @s arnis.car\n"
			"function arnis:cars/police/clear\n"
			"scoreboard players set @s arnis.wcool " +
					std::to_string(GRACE) + "\nfunction arnis:cars/police/refuge\n");
	out.emplace_back("reinforce",
			"# One police car more than the stars, up to a few, from the roads around; one a second.\n"
			"execute store result score #pc arnis.car if entity @e[type=marker,tag=arnis.police,distance=.." +
					std::to_string(GIVE_UP) +
					"]\nscoreboard players operation #pw arnis.car = @s arnis.wanted\n"
					"scoreboard players add #pw arnis.car 1\n"
					"scoreboard players operation #pw arnis.car < #p_units arnis.car\n"
					"execute if score #pc arnis.car >= #pw arnis.car run return 0\n"
					"execute store result score #pa arnis.car if entity @e[type=marker,tag=arnis.police]\n"
					"execute if score #pa arnis.car matches " +
					std::to_string(UNITS_ALL) +
					".. run return 0\n"
					"execute unless score #segs arnis.car matches 1.. run return 0\n"
					"tag @s add arnis.pwant\n"
					"execute store result score #wx arnis.car run data get entity @s Pos[0]\n"
					"execute store result score #wz arnis.car run data get entity @s Pos[2]\n"
					"execute store result score #px arnis.car run data get entity @s Pos[0]\n"
					"execute store result score #pz arnis.car run data get entity @s Pos[2]\n"
					"scoreboard players operation #px arnis.car /= #spot_cell arnis.car\n"
					"scoreboard players operation #pz arnis.car /= #spot_cell arnis.car\n"
					"scoreboard players set #psp arnis.car 0\n"
					"scoreboard players set #tries arnis.car 32\n"
					"function arnis:cars/police/spawn_try\n"
					"tag @s remove arnis.pwant\n");
	out.emplace_back("spawn_try",
			R"(execute store result score #cx arnis.car run random value -1..1
execute store result score #cz arnis.car run random value -1..1
scoreboard players operation #cx arnis.car += #px arnis.car
scoreboard players operation #cz arnis.car += #pz arnis.car
execute store result storage arnis:police sp.cx int 1 run scoreboard players get #cx arnis.car
execute store result storage arnis:police sp.cz int 1 run scoreboard players get #cz arnis.car
function arnis:cars/police/spawn_cell with storage arnis:police sp
scoreboard players remove #tries arnis.car 1
execute if score #psp arnis.car matches 0 if score #tries arnis.car matches 1.. run function arnis:cars/police/spawn_try
)");
	out.emplace_back("spawn_cell",
			R"FUNC($execute store result score #n arnis.car run data get storage arnis:cars grid."$(cx)_$(cz)"
execute if score #n arnis.car matches ..0 run return 0
execute store result score #r arnis.car run random value 0..999999
scoreboard players operation #r arnis.car %= #n arnis.car
execute store result storage arnis:police sp.k int 1 run scoreboard players get #r arnis.car
function arnis:cars/police/spawn_spot with storage arnis:police sp
)FUNC");
	out.emplace_back("spawn_spot",
			R"FUNC($data modify storage arnis:police sp.s set from storage arnis:cars grid."$(cx)_$(cz)"[$(k)][0]
$data modify storage arnis:police sp.a set from storage arnis:cars grid."$(cx)_$(cz)"[$(k)][1]
execute store result score #i arnis.car run data get storage arnis:police sp.a
execute store result storage arnis:police sp.i int 1 run scoreboard players add #i arnis.car 1
function arnis:cars/police/spawn_lane with storage arnis:police sp
)FUNC");
	out.emplace_back("spawn_lane",
			R"(# Where on the lane, and which way it runs on from there.
data remove storage arnis:police on
$data modify storage arnis:police here set from storage arnis:cars seg[$(s)].p[$(a)]
$data modify storage arnis:police on set from storage arnis:cars seg[$(s)].p[$(i)]
execute unless data storage arnis:police on.x run return 0
# Where the way by road to the player is known, a lane that leads there soon will do;
# else only one that runs towards them, so the car comes their way.
scoreboard players set #sok arnis.car 0
execute store result storage arnis:police sw.pid int 1 run scoreboard players get @s arnis.pid
data modify storage arnis:police sw.s set from storage arnis:police sp.s
function arnis:cars/police/spawn_way with storage arnis:police sw
execute store result score #hx arnis.car run data get storage arnis:police here.x
execute store result score #hz arnis.car run data get storage arnis:police here.z
execute store result score #dx arnis.car run data get storage arnis:police on.x
execute store result score #dz arnis.car run data get storage arnis:police on.z
scoreboard players operation #dx arnis.car -= #hx arnis.car
scoreboard players operation #dz arnis.car -= #hz arnis.car
scoreboard players operation #hx arnis.car *= #neg1 arnis.car
scoreboard players operation #hz arnis.car *= #neg1 arnis.car
scoreboard players operation #hx arnis.car += #wx arnis.car
scoreboard players operation #hz arnis.car += #wz arnis.car
scoreboard players operation #dx arnis.car *= #hx arnis.car
scoreboard players operation #dz arnis.car *= #hz arnis.car
scoreboard players operation #dx arnis.car += #dz arnis.car
execute if score #sok arnis.car matches 0 if score #dx arnis.car matches ..0 run return 0
data modify storage arnis:police sp.x set from storage arnis:police here.x
data modify storage arnis:police sp.y set from storage arnis:police here.y
data modify storage arnis:police sp.z set from storage arnis:police here.z
execute store result score #y arnis.car run data get storage arnis:police here.y 1000
execute store result storage arnis:police sp.y1 double 0.001 run scoreboard players add #y arnis.car 1000
data modify storage arnis:police sp.nx set from storage arnis:police on.x
data modify storage arnis:police sp.nz set from storage arnis:police on.z
function arnis:cars/police/spawn_at with storage arnis:police sp
)");
	out.emplace_back("spawn_way",
			"$execute unless data storage arnis:police fd.\"$(pid)\" run return 0\n"
			"$execute store result score #rd arnis.car run data get storage arnis:police fd.\"$(pid)\"[$(s)]\n"
			"execute if score #rd arnis.car >= #f_inf arnis.car run return 0\n"
			"execute store result score #dx arnis.car run data get storage arnis:police here.x\n"
			"execute store result score #dz arnis.car run data get storage arnis:police here.z\n"
			"$execute store result score #jx arnis.car run data get storage arnis:cars seg[$(s)].p[0].x\n"
			"$execute store result score #jz arnis.car run data get storage arnis:cars seg[$(s)].p[0].z\n"
			"scoreboard players operation #dx arnis.car -= #jx arnis.car\n"
			"scoreboard players operation #dz arnis.car -= #jz arnis.car\n"
			"function arnis:cars/police/octo\n"
			"scoreboard players operation #rd arnis.car -= #d arnis.car\n"
			"execute if score #rd arnis.car matches .." +
					std::to_string(SPAWN_ROAD) +
					" run scoreboard players set #sok arnis.car 1\n");
	std::string spawn_at =
			R"SPAWN($execute positioned $(x) $(y) $(z) unless loaded ~ ~ ~ run return 0
$execute positioned $(x) $(y) $(z) if entity @a[distance=..{hidden}] run return 0
$execute positioned $(x) $(y) $(z) if entity @a[tag=arnis.pwant,distance=..{near}] run return 0
$execute positioned $(x) $(y) $(z) unless entity @a[tag=arnis.pwant,distance=..{far}] run return 0
$execute positioned $(x) $(y) $(z) if entity @e[type=marker,tag=arnis.car,distance=..12] run return 0
$summon marker $(x) $(y) $(z) {Tags:["arnis.car","arnis.car.driven","arnis.police","arnis.police.new"],data:{s:$(s),i:$(i),c:0,w:0,q:0,b:0b,u:0d,f:0d,wg:{geometry}}}
$execute as @e[type=marker,tag=arnis.police.new] at @s facing $(nx) ~ $(nz) run tp @s ~ ~ ~ ~ 0
function arnis:cars/police/body with storage arnis:police sp
execute as @e[type=marker,tag=arnis.police.new] at @s run function arnis:cars/police/fit
scoreboard players set #psp arnis.car 1
)SPAWN";
	const auto replace_placeholder = [&](std::string_view key, const std::string &value) {
		const auto pos = spawn_at.find(key);
		if (pos != std::string::npos)
			spawn_at.replace(pos, key.size(), value);
	};
	replace_placeholder("{hidden}", std::to_string(SPAWN_HIDDEN));
	replace_placeholder("{near}", std::to_string(SPAWN_NEAR));
	replace_placeholder("{far}", std::to_string(SPAWN_FAR));
	replace_placeholder("{geometry}", setup.geometry);
	out.emplace_back("spawn_at", std::move(spawn_at));
	out.emplace_back("body", java_body(setup.size));
	out.emplace_back("fit",
			"# Its parts take its number and its heading, and it sets off.\n"
			"tag @s remove arnis.police.new\n"
			"function arnis:cars/claim\n"
			"scoreboard players operation #id arnis.car = @s arnis.car\n"
			"execute as @e[type=!marker,tag=arnis.car.part,distance=..1.1] if score @s arnis.car = #id arnis.car run tag @s add arnis.car.go\n"
			"tp @e[tag=arnis.car.go,distance=..1.1] @s\n"
			"execute at @s run tp @e[tag=arnis.car.go,tag=arnis.car.lift,distance=..0.1] ~ ~1 ~\n"
			"execute at @s run tag @e[tag=arnis.car.go,distance=..1.1] remove arnis.car.go\n"
			"scoreboard players set @s arnis.wv " +
					std::to_string(scaled_speed(NEW_UNIT_MPS)) +
					"\nscoreboard players set @s arnis.ws 0\n"
					"scoreboard players set @s arnis.wy 0\n"
					"scoreboard players set @s arnis.wh 0\n"
					"scoreboard players set @s arnis.wt 0\n"
					"scoreboard players set @s arnis.ps 0\n"
					"scoreboard players set @s arnis.pr 0\n"
					"scoreboard players set @s arnis.pn 0\n"
					"scoreboard players set @s arnis.ph 0\n"
					"scoreboard players set @s arnis.pb 0\n"
					"scoreboard players set @s arnis.pq 0\n"
					"scoreboard players set @s arnis.pg 0\n"
					"scoreboard players set @s arnis.pi 0\n");
	out.emplace_back("unit",
			"# A police car leaves where nobody sees it go: when nobody wanted is near any more, after\n"
			"# patrolling a while, or when it keeps running into things or getting no nearer. Turning\n"
			"# round takes a while, which counts as neither.\n"
			"execute if score @s arnis.pt matches 1.. run scoreboard players remove @s arnis.pt 1\n"
			"execute unless entity @a[scores={arnis.wanted=1..},distance=.." +
					std::to_string(GIVE_UP) +
					"] run scoreboard players add @s arnis.pi 1\n"
					"execute if score @s arnis.pi matches " +
					std::to_string(PATROL_SECONDS) + ".. unless entity @a[distance=.." +
					std::to_string(SPAWN_HIDDEN) +
					"] run return run function arnis:cars/despawn\n"
					"execute if score @s arnis.pi matches 3.. unless entity @a[distance=.." +
					std::to_string(SPAWN_FAR) +
					"] run return run function arnis:cars/despawn\n"
					"execute if score @s arnis.pn matches " +
					std::to_string(GIVE_UP_STUCK) + ".. unless entity @a[distance=.." +
					std::to_string(SPAWN_HIDDEN) +
					"] run return run function arnis:cars/despawn\n"
					"execute if entity @a[scores={arnis.wanted=1..},distance=.." +
					std::to_string(GIVE_UP) +
					"] run function arnis:cars/police/progress\n"
					"execute if score @s arnis.pt matches 1.. run scoreboard players set @s arnis.pg 0\n"
					"execute if score @s arnis.pg matches " +
					std::to_string(NO_PROGRESS_SECONDS) +
					".. unless entity @a[distance=.." + std::to_string(SPAWN_HIDDEN) +
					"] run return run function arnis:cars/despawn\n"
					"execute if entity @s[tag=arnis.police.astray] run function arnis:cars/police/relane\n"
					"execute unless score @s arnis.pt matches 1.. if entity @a[scores={arnis.wanted=1..},distance=.." +
					std::to_string(GIVE_UP) +
					"] run function arnis:cars/police/turn_check\n");
	return out;
}

std::vector<std::pair<std::string, std::string>> java_runtime_functions(
		const JavaSetup &setup)
{
	const double scale = std::clamp(setup.scale, 0.05, 3.0);
	const auto speed = [scale](double mps) {
		return static_cast<std::int32_t>(std::llround(mps * scale / 20.0 * 10'000.0));
	};
	const auto accel = [scale](double mps2) {
		return std::max<std::int32_t>(1, static_cast<std::int32_t>(std::llround(
												 mps2 * scale / 400.0 * 1'000'000.0)));
	};
	std::ostringstream load;
	load << "# Police pursuit objectives and route-planning constants.\n";
	for (const auto objective : {"arnis.heat", "arnis.wanted", "arnis.lost", "arnis.bust",
				 "arnis.wcool", "arnis.ps", "arnis.pr", "arnis.pn", "arnis.ph",
				 "arnis.pb", "arnis.pi", "arnis.pq", "arnis.pg", "arnis.pm", "arnis.fx",
				 "arnis.fz", "arnis.yt", "arnis.yo", "arnis.ys", "arnis.yl", "arnis.pid",
				 "arnis.fage", "arnis.gx", "arnis.gz", "arnis.pu", "arnis.pw",
				 "arnis.pt"})
		load << "scoreboard objectives add " << objective << " dummy\n";
	load << "scoreboard objectives add arnis.deaths deathCount\n"
		 << "scoreboard players set #pf arnis 0\n"
		 << "scoreboard players set #psir arnis 0\n"
		 << "scoreboard players set #psec arnis 0\n"
		 << "scoreboard players set #20 arnis 20\n"
		 << "scoreboard players set #w_ptop arnis.car " << speed(TOP_MPS) << '\n'
		 << "scoreboard players set #w_pbend arnis.car " << speed(BEND_MPS) << '\n'
		 << "scoreboard players set #w_pturn arnis.car " << speed(CORNER_MPS) << '\n'
		 << "scoreboard players set #w_pclose arnis.car " << speed(CLOSE_MPS) << '\n'
		 << "scoreboard players set #w_pnear arnis.car " << speed(NEAR_MPS) << '\n'
		 << "scoreboard players set #w_pcreep arnis.car " << speed(CREEP_MPS) << '\n'
		 << "scoreboard players set #w_ppatrol arnis.car " << speed(PATROL_MPS) << '\n'
		 << "scoreboard players set #w_pband arnis.car "
		 << std::max(1, speed(SPEED_BAND_MPS)) << '\n'
		 << "scoreboard players set #w_plook arnis.car "
		 << std::max(1, speed(LOOK_PER_MPS)) << '\n'
		 << "scoreboard players set #w_miss arnis.car " << speed(4.0) << '\n'
		 << "scoreboard players set #w_bust arnis.car " << speed(BUST_MPS) << '\n'
		 << "scoreboard players set #w_bust_foot arnis.car "
		 << static_cast<int>(std::llround(std::pow(BUST_MPS * scale * 10.0, 2.0))) << '\n'
		 << "scoreboard players set #p_units arnis.car " << UNITS << '\n'
		 << "scoreboard players set #heat_max arnis.car " << HEAT_MAX << '\n'
		 << "scoreboard players set #6 arnis.car 6\n"
		 << "scoreboard players set #9 arnis.car 9\n"
		 << "scoreboard players set #41 arnis.car 41\n"
		 << "scoreboard players set #70 arnis.car 70\n"
		 << "scoreboard players set #94 arnis.car 94\n"
		 << "scoreboard players set #neg17 arnis.car -17\n"
		 << "scoreboard players set #w_pbrake arnis.car " << accel(12.0) << '\n'
		 << "scoreboard players set #w_yield_min arnis.car "
		 << static_cast<int>(std::llround(PULL_OVER_MPS * scale * 100.0)) << '\n'
		 << "scoreboard players set #w_yield_brake arnis.car "
		 << std::max(1, static_cast<int>(
								std::llround(PULL_OVER_BRAKE * scale * 100.0 / 20.0)))
		 << '\n'
		 << "scoreboard players set #w_yield_angle arnis.car "
		 << static_cast<int>(std::llround(PULL_OVER_ANGLE * 100.0)) << '\n'
		 << "scoreboard players set #w_yield_rate arnis.car "
		 << static_cast<int>(std::llround(PULL_OVER_RATE * 100.0)) << '\n'
		 << "scoreboard players set #w_yield_half arnis.car "
		 << static_cast<int>(std::llround(PULL_OVER * 500.0)) << '\n'
		 << "scoreboard players set #fj_on arnis.car 0\n"
		 << "scoreboard players set #f_inf arnis.car " << NO_WAY << '\n'
		 << "scoreboard players set #f_reach arnis.car " << WAY_REACH << '\n'
		 << "scoreboard players set #f_step arnis.car " << WAY_STEP << '\n'
		 << "data remove storage arnis:police fd\n"
		 << "data remove storage arnis:police fj\n"
		 << roads_load(setup.roads);
	std::vector<std::pair<std::string, std::string>> out;
	out.emplace_back("data/arnis/function/cars/police/load.mcfunction", load.str());
	out.emplace_back("data/arnis/function/cars/police/tick.mcfunction",
			"scoreboard players add #pf arnis 1\n"
			"execute if score #pf arnis matches 12.. run scoreboard players set #pf arnis 0\n"
			"execute if score #pf arnis matches 0 as @e[type=marker,tag=arnis.police.on] at @s run function arnis:cars/police/bar_a\n"
			"execute if score #pf arnis matches 6 as @e[type=marker,tag=arnis.police.on] at @s run function arnis:cars/police/bar_b\n"
			"execute if score #pf arnis matches 3 as @e[type=marker,tag=arnis.police.on] at @s run function arnis:cars/police/clear_way\n"
			"execute if score #pf arnis matches 9 as @e[type=marker,tag=arnis.police.on] at @s run function arnis:cars/police/clear_way\n"
			"execute as @e[type=marker,tag=arnis.car.yield] at @s run function arnis:cars/police/yielding\n"
			"scoreboard players add #psir arnis 1\n"
			"execute if score #psir arnis matches " +
					std::to_string(SIREN_TICKS) +
					".. run scoreboard players set #psir arnis 0\n"
					"execute if score #psir arnis matches 0 as @e[type=marker,tag=arnis.police.on] at @s run playsound arnis:police.siren neutral @a[distance=.." +
					std::to_string(SIREN_RANGE) +
					"] ~ ~1 ~ 1 1\n"
					"execute if score #fj_on arnis.car matches 1 run function arnis:cars/police/way_tick\n"
					"scoreboard players add #psec arnis 1\n"
					"execute if score #psec arnis matches 20.. run function arnis:cars/police/second\n");
	auto append = [&out](std::vector<std::pair<std::string, std::string>> files) {
		for (auto &[name, contents] : files)
			out.emplace_back("data/arnis/function/cars/police/" + name + ".mcfunction",
					std::move(contents));
	};
	auto add = [&out](std::string_view name, std::string contents) {
		out.emplace_back(
				"data/arnis/function/cars/police/" + std::string(name) + ".mcfunction",
				std::move(contents));
	};
	const double car_size = std::clamp(setup.size, 0.1, 8.0);
	append(java_player_functions());
	append(java_capture_spawn_functions(setup));
	const auto police_looks = looks();
	for (const auto &[name, look] :
			{std::pair{"bar_off", police_looks[1]}, std::pair{"bar_a", police_looks[2]},
					std::pair{"bar_b", police_looks[3]}}) {
		std::ostringstream bar;
		bar << "scoreboard players operation #id arnis.car = @s arnis.car\n"
			<< "execute positioned ~ ~1 ~ as @e[type=item_display,tag=arnis.police.bar,distance=..0.5] if score @s arnis.car = #id arnis.car run data modify entity @s item.components.\\\"minecraft:item_model\\\" set value \""
			<< vehicle_models::item_model(look) << "\"\n";
		add(name, bar.str());
	}
	add("clear_way",
			"execute rotated as @s rotated ~ 0 positioned ^ ^ ^10 as @e[type=marker,tag=arnis.car,tag=!arnis.car.driven,tag=!arnis.car.parked,tag=!arnis.car.yield,tag=!arnis.car.fallen,distance=..7] at @s run function arnis:cars/police/pull_over\n");
	add("second",
			"scoreboard players set #psec arnis 0\n"
			"execute as @a at @s run function arnis:cars/police/player\n"
			"execute as @e[type=marker,tag=arnis.police] at @s run function arnis:cars/police/unit\n");
	add("way",
			"execute unless score @s arnis.pid matches 1.. run function arnis:cars/police/way_number\n"
			"scoreboard players add @s arnis.fage 1\n"
			"execute if score #fj_on arnis.car matches 1 run return 0\n"
			"execute store result score #dx arnis.car run data get entity @s Pos[0]\n"
			"execute store result score #dz arnis.car run data get entity @s Pos[2]\n"
			"scoreboard players operation #dx arnis.car -= @s arnis.gx\n"
			"scoreboard players operation #dz arnis.car -= @s arnis.gz\n"
			"function arnis:cars/police/octo\n"
			"execute if score #d arnis.car matches " +
					std::to_string(WAY_MOVED) +
					".. run scoreboard players set @s arnis.fage " +
					std::to_string(WAY_SECONDS) +
					"\n"
					"execute if score @s arnis.fage matches " +
					std::to_string(WAY_SECONDS) +
					".. run function arnis:cars/police/way_start\n");
	add("way_number", "scoreboard players add #pid arnis.car 1\n"
					  "scoreboard players operation @s arnis.pid = #pid arnis.car\n"
					  "scoreboard players set @s arnis.fage " +
							  std::to_string(WAY_SECONDS) + "\n");
	add("way_drop",
			"execute store result storage arnis:police wd.pid int 1 run scoreboard players get @s arnis.pid\n"
			"function arnis:cars/police/way_forget with storage arnis:police wd\n"
			"scoreboard players reset @s arnis.pid\n");
	add("way_forget", "$data remove storage arnis:police fd.\"$(pid)\"\n");
	std::ostringstream way_start;
	way_start
			<< "scoreboard players set @s arnis.fage 0\n"
			<< "scoreboard players operation #fj_pid arnis.car = @s arnis.pid\n"
			<< "execute store result score #gx arnis.car run data get entity @s Pos[0]\n"
			<< "execute store result score #gz arnis.car run data get entity @s Pos[2]\n"
			<< "scoreboard players operation @s arnis.gx = #gx arnis.car\n"
			<< "scoreboard players operation @s arnis.gz = #gz arnis.car\n"
			<< "data modify storage arnis:police fj set value {b:[";
	for (int i = 0; i < WAY_REACH / WAY_STEP; ++i)
		way_start << (i ? ",[]" : "[]");
	way_start
			<< "]}\n"
			<< "data modify storage arnis:police fj.c set from storage arnis:police g.none\n"
			<< "scoreboard players set #fj_k arnis.car 0\n"
			<< "scoreboard players operation #gcx arnis.car = #gx arnis.car\n"
			<< "scoreboard players operation #gcx arnis.car /= #spot_cell arnis.car\n"
			<< "scoreboard players operation #gcz arnis.car = #gz arnis.car\n"
			<< "scoreboard players operation #gcz arnis.car /= #spot_cell arnis.car\n";
	const auto step_cell = [](std::string_view objective, int offset) {
		if (offset == 0)
			return std::string{};
		return std::string("scoreboard players ") + (offset > 0 ? "add " : "remove ") +
			   std::string(objective) + " arnis.car " + std::to_string(std::abs(offset)) +
			   "\n";
	};
	for (int dx = -1; dx <= 1; ++dx) {
		for (int dz = -1; dz <= 1; ++dz) {
			way_start
					<< "scoreboard players operation #wcx arnis.car = #gcx arnis.car\n"
					<< step_cell("#wcx", dx)
					<< "scoreboard players operation #wcz arnis.car = #gcz arnis.car\n"
					<< step_cell("#wcz", dz)
					<< "execute store result storage arnis:police fj.cell.cx int 1 run scoreboard players get #wcx arnis.car\n"
					<< "execute store result storage arnis:police fj.cell.cz int 1 run scoreboard players get #wcz arnis.car\n"
					<< "function arnis:cars/police/way_cell with storage arnis:police fj.cell\n";
		}
	}
	way_start << "scoreboard players set #fj_on arnis.car 1\n";
	add("way_start", way_start.str());
	add("way_cell",
			"data remove storage arnis:police fs\n"
			"$data modify storage arnis:police fs set from storage arnis:cars grid.\"$(cx)_$(cz)\"\n"
			"execute if data storage arnis:police fs[0] run function arnis:cars/police/way_spot\n");
	add("way_spot",
			"data modify storage arnis:police fq.s set from storage arnis:police fs[0][0]\n"
			"data modify storage arnis:police fq.i set from storage arnis:police fs[0][1]\n"
			"data remove storage arnis:police fs[0]\n"
			"function arnis:cars/police/way_seed with storage arnis:police fq\n"
			"execute if data storage arnis:police fs[0] run function arnis:cars/police/way_spot\n");
	add("way_seed",
			"$execute store result score #qx arnis.car run data get storage arnis:cars seg[$(s)].p[$(i)].x\n"
			"$execute store result score #qz arnis.car run data get storage arnis:cars seg[$(s)].p[$(i)].z\n"
			"scoreboard players operation #dx arnis.car = #qx arnis.car\n"
			"scoreboard players operation #dx arnis.car -= #gx arnis.car\n"
			"scoreboard players operation #dz arnis.car = #qz arnis.car\n"
			"scoreboard players operation #dz arnis.car -= #gz arnis.car\n"
			"function arnis:cars/police/octo\n"
			"scoreboard players operation #fl arnis.car = #d arnis.car\n"
			"scoreboard players operation #fl arnis.car += #d arnis.car\n"
			"$execute store result score #dx arnis.car run data get storage arnis:cars seg[$(s)].p[0].x\n"
			"$execute store result score #dz arnis.car run data get storage arnis:cars seg[$(s)].p[0].z\n"
			"scoreboard players operation #dx arnis.car -= #qx arnis.car\n"
			"scoreboard players operation #dz arnis.car -= #qz arnis.car\n"
			"function arnis:cars/police/octo\n"
			"scoreboard players operation #fl arnis.car += #d arnis.car\n"
			"execute if score #fl arnis.car >= #f_reach arnis.car run return 0\n"
			"$execute store result score #fo arnis.car run data get storage arnis:police fj.c[$(s)]\n"
			"execute if score #fl arnis.car >= #fo arnis.car run return 0\n"
			"$data modify storage arnis:police fj.e2 set value {s:$(s)}\n"
			"function arnis:cars/police/way_put\n");
	add("octo",
			"execute if score #dx arnis.car matches ..-1 run scoreboard players operation #dx arnis.car *= #neg1 arnis.car\n"
			"execute if score #dz arnis.car matches ..-1 run scoreboard players operation #dz arnis.car *= #neg1 arnis.car\n"
			"scoreboard players operation #d arnis.car = #dx arnis.car\n"
			"scoreboard players operation #d arnis.car > #dz arnis.car\n"
			"scoreboard players operation #dm arnis.car = #dx arnis.car\n"
			"scoreboard players operation #dm arnis.car < #dz arnis.car\n"
			"scoreboard players operation #dm arnis.car *= #41 arnis.car\n"
			"scoreboard players operation #dm arnis.car /= #100 arnis.car\n"
			"scoreboard players operation #d arnis.car += #dm arnis.car\n");
	add("way_put",
			"execute store result storage arnis:police fj.e2.c int 1 run scoreboard players get #fl arnis.car\n"
			"scoreboard players operation #fk arnis.car = #fl arnis.car\n"
			"scoreboard players operation #fk arnis.car /= #f_step arnis.car\n"
			"scoreboard players operation #fk arnis.car -= #fj_k arnis.car\n"
			"execute store result storage arnis:police fj.e2.k int 1 run scoreboard players get #fk arnis.car\n"
			"function arnis:cars/police/way_set with storage arnis:police fj.e2\n");
	add("way_set",
			"$data modify storage arnis:police fj.c[$(s)] set value $(c)\n"
			"$data modify storage arnis:police fj.b[$(k)] append value {s:$(s),c:$(c)}\n");
	add("way_tick", "scoreboard players set #fj_n arnis.car " +
							std::to_string(WAY_LANES_PER_TICK) +
							"\nfunction arnis:cars/police/way_pop\n");
	add("way_pop",
			"execute unless data storage arnis:police fj.b[0] run return run function arnis:cars/police/way_done\n"
			"execute unless data storage arnis:police fj.b[0][0] run return run function arnis:cars/police/way_round\n"
			"data modify storage arnis:police fj.e set from storage arnis:police fj.b[0][0]\n"
			"data remove storage arnis:police fj.b[0][0]\n"
			"function arnis:cars/police/way_lane with storage arnis:police fj.e\n"
			"scoreboard players remove #fj_n arnis.car 1\n"
			"execute if score #fj_n arnis.car matches 1.. run function arnis:cars/police/way_pop\n");
	add("way_round", "data remove storage arnis:police fj.b[0]\n"
					 "scoreboard players add #fj_k arnis.car 1\n"
					 "function arnis:cars/police/way_pop\n");
	add("way_lane",
			"$execute store result score #fo arnis.car run data get storage arnis:police fj.c[$(s)]\n"
			"$execute unless score #fo arnis.car matches $(c) run return 0\n"
			"$scoreboard players set #fc arnis.car $(c)\n"
			"data remove storage arnis:police fj.ps\n"
			"$data modify storage arnis:police fj.ps set from storage arnis:police g.pre[$(s)]\n"
			"execute if data storage arnis:police fj.ps[0] run function arnis:cars/police/way_into\n");
	add("way_into",
			"execute store result storage arnis:police fj.r.p int 1 run data get storage arnis:police fj.ps[0]\n"
			"data remove storage arnis:police fj.ps[0]\n"
			"function arnis:cars/police/way_from with storage arnis:police fj.r\n"
			"execute if data storage arnis:police fj.ps[0] run function arnis:cars/police/way_into\n");
	add("way_from",
			"$execute store result score #fl arnis.car run data get storage arnis:police g.len[$(p)]\n"
			"scoreboard players operation #fl arnis.car += #fc arnis.car\n"
			"execute if score #fl arnis.car >= #f_reach arnis.car run return 0\n"
			"$execute store result score #fo arnis.car run data get storage arnis:police fj.c[$(p)]\n"
			"execute if score #fl arnis.car >= #fo arnis.car run return 0\n"
			"$data modify storage arnis:police fj.e2 set value {s:$(p)}\n"
			"function arnis:cars/police/way_put\n");
	add("way_done",
			"scoreboard players set #fj_on arnis.car 0\nscoreboard players set #fj_keep arnis.car 0\n"
			"execute as @a[scores={arnis.wanted=1..}] if score @s arnis.pid = #fj_pid arnis.car run scoreboard players set #fj_keep arnis.car 1\n"
			"execute store result storage arnis:police fj.e.pid int 1 run scoreboard players get #fj_pid arnis.car\n"
			"execute if score #fj_keep arnis.car matches 1 run function arnis:cars/police/way_keep with storage arnis:police fj.e\n"
			"data remove storage arnis:police fj\n");
	add("way_keep",
			"$data modify storage arnis:police fd.\"$(pid)\" set from storage arnis:police fj.c\n");
	add("way_of",
			"execute store result storage arnis:police fk.pid int 1 run scoreboard players get @a[tag=arnis.ptarget,limit=1] arnis.pid\n"
			"function arnis:cars/police/way_known with storage arnis:police fk\n");
	add("way_known",
			"$execute if data storage arnis:police fd.\"$(pid)\" run scoreboard players set #fway arnis.car 1\n");
	add("way_cand",
			"data modify storage arnis:police fk.s set from storage arnis:police c.s\n"
			"function arnis:cars/police/way_value with storage arnis:police fk\n");
	add("way_value",
			"$execute store result score #fv arnis.car run data get storage arnis:police fd.\"$(pid)\"[$(s)]\n"
			"execute if score #fv arnis.car >= #f_inf arnis.car run return 0\n"
			"execute if score #fv arnis.car >= #bestf arnis.car run return 0\n"
			"scoreboard players operation #bestf arnis.car = #fv arnis.car\n"
			"data modify storage arnis:police bestf set from storage arnis:police c\n");
	add("route",
			"execute unless data entity @s data.s run return run function arnis:cars/police/off_road\n"
			"scoreboard players operation #la arnis.car = @s arnis.wv\n"
			"execute if score #la arnis.car matches ..-1 run scoreboard players set #la arnis.car 0\n"
			"scoreboard players operation #la arnis.car /= #w_plook arnis.car\n"
			"scoreboard players add #la arnis.car " +
					std::to_string(LOOK_BLOCKS) +
					"\n"
					"execute store result score #tx arnis.car run data get entity @a[tag=arnis.ptarget,limit=1] Pos[0]\n"
					"execute store result score #tz arnis.car run data get entity @a[tag=arnis.ptarget,limit=1] Pos[2]\n"
					"execute if data entity @s data.pj run function arnis:cars/police/junction\n"
					"execute unless data entity @s data.ns unless data entity @s data.pj run function arnis:cars/police/lane_end_near with entity @s data\n"
					"execute store result storage arnis:police l int 1 run scoreboard players get #la arnis.car\n"
					"scoreboard players set #hops arnis.car 4\nfunction arnis:cars/police/follow\n");
	add("follow",
			"data remove storage arnis:police wp\n"
			"function arnis:cars/police/point with entity @s data\n"
			"execute unless data storage arnis:police wp.x run return run function arnis:cars/police/next with entity @s data\n"
			"data modify storage arnis:police wp.l set from storage arnis:police l\n"
			"scoreboard players set #close arnis.car 0\n"
			"function arnis:cars/police/close with storage arnis:police wp\n"
			"scoreboard players remove #hops arnis.car 1\n"
			"execute if score #close arnis.car matches 1 if score #hops arnis.car matches 1.. run return run function arnis:cars/police/onward\n"
			"function arnis:cars/police/aim with storage arnis:police wp\n");
	add("point",
			"$data modify storage arnis:police wp set from storage arnis:cars seg[$(s)].p[$(i)]\n");
	add("close",
			"$execute if entity @s[x=$(x),y=$(y),z=$(z),distance=..$(l)] run scoreboard players set #close arnis.car 1\n");
	add("onward",
			"execute store result score #i arnis.car run data get entity @s data.i\n"
			"execute store result entity @s data.i int 1 run scoreboard players add #i arnis.car 1\n"
			"function arnis:cars/police/follow\n");
	add("next",
			"execute if data entity @s data.ns run return run function arnis:cars/police/switch\n"
			"function arnis:cars/police/choose with entity @s data\n"
			"execute unless data storage arnis:police best run return run function arnis:cars/police/lane_lost\n"
			"function arnis:cars/police/junction_set with entity @s data\n"
			"data modify entity @s data.s set from storage arnis:police best.s\n"
			"data modify entity @s data.i set from storage arnis:police best.i\n"
			"function arnis:cars/police/onward_lane\n");
	add("choose",
			"$data modify storage arnis:police cand set from storage arnis:cars seg[$(s)].n\n"
			"data remove storage arnis:police best\ndata remove storage arnis:police bestf\n"
			"scoreboard players set #best arnis.car 2147483647\n"
			"scoreboard players set #bestf arnis.car 2147483647\n"
			"scoreboard players set #fway arnis.car 0\n"
			"execute if entity @a[tag=arnis.ptarget] run function arnis:cars/police/way_of\n"
			"execute unless entity @a[tag=arnis.ptarget] run function arnis:cars/police/any\n"
			"execute if entity @a[tag=arnis.ptarget] if data storage arnis:police cand[0] run function arnis:cars/police/candidate\n"
			"execute if data storage arnis:police bestf run data modify storage arnis:police best set from storage arnis:police bestf\n");
	add("switch",
			"execute store result score #ns arnis.car run data get entity @s data.ns\n"
			"execute if score #ns arnis.car matches ..-1 run return run function arnis:cars/police/lane_lost\n"
			"data modify entity @s data.s set from entity @s data.ns\n"
			"data modify entity @s data.i set from entity @s data.ni\n"
			"data remove entity @s data.ns\ndata remove entity @s data.ni\n"
			"function arnis:cars/police/onward_lane\n");
	add("onward_lane",
			"scoreboard players remove #hops arnis.car 1\n"
			"execute if score #hops arnis.car matches 1.. run return run function arnis:cars/police/follow\n"
			"data remove storage arnis:police wp\n"
			"function arnis:cars/police/point with entity @s data\n"
			"execute unless data storage arnis:police wp.x run return run function arnis:cars/police/off_road\n"
			"function arnis:cars/police/aim with storage arnis:police wp\n");
	add("lane_end_near",
			"scoreboard players operation #vv arnis.car = @s arnis.wv\n"
			"scoreboard players operation #vv arnis.car /= #10 arnis.car\n"
			"scoreboard players operation #vv arnis.car *= #vv arnis.car\n"
			"scoreboard players operation #cc arnis.car = #w_pturn arnis.car\n"
			"scoreboard players operation #cc arnis.car /= #10 arnis.car\n"
			"scoreboard players operation #cc arnis.car *= #cc arnis.car\n"
			"scoreboard players operation #vv arnis.car -= #cc arnis.car\n"
			"scoreboard players operation #vv arnis.car > #zero arnis.car\n"
			"scoreboard players operation #vv arnis.car /= #w_pbrake arnis.car\n"
			"scoreboard players add #vv arnis.car " +
					std::to_string(LOOK_BLOCKS + 4) +
					"\n"
					"data remove storage arnis:police le\n"
					"$data modify storage arnis:police le set from storage arnis:cars seg[$(s)].p[-1]\n"
					"execute unless data storage arnis:police le.x run return 0\n"
					"execute store result score #dx arnis.car run data get storage arnis:police le.x\n"
					"execute store result score #dz arnis.car run data get storage arnis:police le.z\n"
					"execute store result score #jx arnis.car run data get entity @s Pos[0]\n"
					"execute store result score #jz arnis.car run data get entity @s Pos[2]\n"
					"scoreboard players operation #dx arnis.car -= #jx arnis.car\n"
					"scoreboard players operation #dz arnis.car -= #jz arnis.car\n"
					"function arnis:cars/police/octo\n"
					"execute if score #d arnis.car <= #vv arnis.car run function arnis:cars/police/commit with entity @s data\n");
	add("commit",
			"function arnis:cars/police/choose with entity @s data\n"
			"execute unless data storage arnis:police best run return run data modify entity @s data.ns set value -1\n"
			"data modify entity @s data.ns set from storage arnis:police best.s\n"
			"data modify entity @s data.ni set from storage arnis:police best.i\n"
			"function arnis:cars/police/junction_set with entity @s data\n");
	add("junction_lane",
			"$data modify storage arnis:police jc set from storage arnis:cars seg[$(s)].p[$(k)]\n"
			"execute store result score #jk arnis.car run data get storage arnis:police jn.k\n"
			"execute store result storage arnis:police jn.k int 1 run scoreboard players add #jk arnis.car 1\n"
			"function arnis:cars/police/junction_far with storage arnis:police jn\n");
	add("junction_short",
			"data modify storage arnis:police jd set from storage arnis:police jc\n"
			"data modify storage arnis:police jc set from entity @s data.pj\n");
	add("junction_far",
			"data remove storage arnis:police jd\n"
			"$data modify storage arnis:police jd set from storage arnis:cars seg[$(s)].p[$(k)]\n");
	add("junction_behind",
			"$execute positioned $(x) $(y) $(z) rotated as @s rotated ~ 0 positioned ^ ^ ^1000 if entity @s[distance=..1000] run scoreboard players set #jpass arnis.car 1\n");
	add("junction_passed",
			"data remove entity @s data.pj\ndata remove entity @s data.pa\n");
	add("junction_forget",
			"data remove entity @s data.ns\ndata remove entity @s data.ni\n"
			"function arnis:cars/police/junction_passed\n");
	add("junction_set",
			"$data modify entity @s data.pj set from storage arnis:cars seg[$(s)].p[-1]\n"
			"data modify entity @s data.pa set value 0\n"
			"data remove storage arnis:police ja\ndata remove storage arnis:police jc\n"
			"$data modify storage arnis:police ja set from storage arnis:cars seg[$(s)].p[-2]\n"
			"execute store result storage arnis:police jn.k int 1 run data get storage arnis:police best.i\n"
			"data modify storage arnis:police jn.s set from storage arnis:police best.s\n"
			"function arnis:cars/police/junction_lane with storage arnis:police jn\n"
			"execute unless data storage arnis:police jd.x if data storage arnis:police jc.x run function arnis:cars/police/junction_short\n"
			"execute unless data storage arnis:police ja.x run return 0\n"
			"execute unless data storage arnis:police jc.x run return 0\n"
			"execute unless data storage arnis:police jd.x run return 0\n"
			"execute store result score #ux arnis.car run data get entity @s data.pj.x 10\n"
			"execute store result score #uz arnis.car run data get entity @s data.pj.z 10\n"
			"execute store result score #dx arnis.car run data get storage arnis:police ja.x 10\n"
			"execute store result score #dz arnis.car run data get storage arnis:police ja.z 10\n"
			"scoreboard players operation #ux arnis.car -= #dx arnis.car\n"
			"scoreboard players operation #uz arnis.car -= #dz arnis.car\n"
			"execute store result score #vx arnis.car run data get storage arnis:police jd.x 10\n"
			"execute store result score #vz arnis.car run data get storage arnis:police jd.z 10\n"
			"execute store result score #dx arnis.car run data get storage arnis:police jc.x 10\n"
			"execute store result score #dz arnis.car run data get storage arnis:police jc.z 10\n"
			"scoreboard players operation #vx arnis.car -= #dx arnis.car\n"
			"scoreboard players operation #vz arnis.car -= #dz arnis.car\n"
			"scoreboard players operation #dot arnis.car = #ux arnis.car\n"
			"scoreboard players operation #dot arnis.car *= #vx arnis.car\n"
			"scoreboard players operation #dm arnis.car = #uz arnis.car\n"
			"scoreboard players operation #dm arnis.car *= #vz arnis.car\n"
			"scoreboard players operation #dot arnis.car += #dm arnis.car\n"
			"scoreboard players operation #dot arnis.car *= #100 arnis.car\n"
			"scoreboard players operation #dx arnis.car = #ux arnis.car\n"
			"scoreboard players operation #dz arnis.car = #uz arnis.car\n"
			"function arnis:cars/police/octo\n"
			"scoreboard players operation #nn arnis.car = #d arnis.car\n"
			"scoreboard players operation #dx arnis.car = #vx arnis.car\n"
			"scoreboard players operation #dz arnis.car = #vz arnis.car\n"
			"function arnis:cars/police/octo\n"
			"scoreboard players operation #nn arnis.car *= #d arnis.car\n"
			"scoreboard players set #pa arnis.car 3\n"
			"scoreboard players operation #lim arnis.car = #nn arnis.car\n"
			"scoreboard players operation #lim arnis.car *= #neg17 arnis.car\n"
			"execute if score #dot arnis.car > #lim arnis.car run scoreboard players set #pa arnis.car 2\n"
			"scoreboard players operation #lim arnis.car = #nn arnis.car\n"
			"scoreboard players operation #lim arnis.car *= #70 arnis.car\n"
			"execute if score #dot arnis.car > #lim arnis.car run scoreboard players set #pa arnis.car 1\n"
			"scoreboard players operation #lim arnis.car = #nn arnis.car\n"
			"scoreboard players operation #lim arnis.car *= #94 arnis.car\n"
			"execute if score #dot arnis.car > #lim arnis.car run scoreboard players set #pa arnis.car 0\n"
			"execute store result entity @s data.pa int 1 run scoreboard players get #pa arnis.car\n");
	add("junction",
			"execute store result score #jx arnis.car run data get entity @s data.pj.x\n"
			"execute store result score #jz arnis.car run data get entity @s data.pj.z\n"
			"execute store result score #dx arnis.car run data get entity @s Pos[0]\n"
			"execute store result score #dz arnis.car run data get entity @s Pos[2]\n"
			"scoreboard players operation #dx arnis.car -= #jx arnis.car\n"
			"scoreboard players operation #dz arnis.car -= #jz arnis.car\n"
			"function arnis:cars/police/octo\n"
			"scoreboard players operation #dpj arnis.car = #d arnis.car\n"
			"execute if score #dpj arnis.car matches ..3 run return run function arnis:cars/police/junction_passed\n"
			"scoreboard players set #jpass arnis.car 0\n"
			"function arnis:cars/police/junction_behind with entity @s data.pj\n"
			"execute if score #jpass arnis.car matches 1 run return run function arnis:cars/police/junction_passed\n"
			"scoreboard players operation #lj arnis.car = #dpj arnis.car\n"
			"scoreboard players add #lj arnis.car 4\n"
			"scoreboard players operation #la arnis.car < #lj arnis.car\n");
	add("corner",
			"execute store result score #pa arnis.car run data get entity @s data.pa\n"
			"execute if score #pa arnis.car matches ..0 run return 0\n"
			"execute if score #pa arnis.car matches 1 run scoreboard players operation #cap arnis.car = #w_pbend arnis.car\n"
			"execute if score #pa arnis.car matches 2 run scoreboard players operation #cap arnis.car = #w_pturn arnis.car\n"
			"execute if score #pa arnis.car matches 3.. run scoreboard players operation #cap arnis.car = #w_pcreep arnis.car\n"
			"execute store result score #jx arnis.car run data get entity @s data.pj.x\n"
			"execute store result score #jz arnis.car run data get entity @s data.pj.z\n"
			"execute store result score #dx arnis.car run data get entity @s Pos[0]\n"
			"execute store result score #dz arnis.car run data get entity @s Pos[2]\n"
			"scoreboard players operation #dx arnis.car -= #jx arnis.car\n"
			"scoreboard players operation #dz arnis.car -= #jz arnis.car\n"
			"function arnis:cars/police/octo\n"
			"scoreboard players operation #dpj arnis.car = #d arnis.car\n"
			"scoreboard players operation #vv arnis.car = @s arnis.wv\n"
			"scoreboard players operation #vv arnis.car /= #10 arnis.car\n"
			"scoreboard players operation #vv arnis.car *= #vv arnis.car\n"
			"scoreboard players operation #cc arnis.car = #cap arnis.car\n"
			"scoreboard players operation #cc arnis.car /= #10 arnis.car\n"
			"scoreboard players operation #cc arnis.car /= #10 arnis.car\n"
			"scoreboard players operation #cc arnis.car *= #cc arnis.car\n"
			"scoreboard players operation #vv arnis.car -= #cc arnis.car\n"
			"scoreboard players operation #dd arnis.car = #dpj arnis.car\n"
			"scoreboard players remove #dd arnis.car 2\n"
			"scoreboard players operation #dd arnis.car > #zero arnis.car\n"
			"scoreboard players operation #dd arnis.car *= #w_pbrake arnis.car\n"
			"execute if score #vv arnis.car > #dd arnis.car run scoreboard players operation #want arnis.car < #cap arnis.car\n");
	add("lane_lost",
			"data remove entity @s data.s\nfunction arnis:cars/police/junction_forget\n"
			"function arnis:cars/police/off_road\n");
	add("any",
			"execute store result score #n arnis.car run data get storage arnis:police cand\n"
			"execute if score #n arnis.car matches ..0 run return 0\n"
			"execute store result score #r arnis.car run random value 0..999\n"
			"scoreboard players operation #r arnis.car %= #n arnis.car\n"
			"execute store result storage arnis:police k int 1 run scoreboard players get #r arnis.car\n"
			"function arnis:cars/police/any_pick with storage arnis:police\n");
	add("any_pick",
			"$data modify storage arnis:police best set from storage arnis:police cand[$(k)]\n");
	add("candidate",
			"data modify storage arnis:police c set from storage arnis:police cand[0]\n"
			"data remove storage arnis:police cand[0]\ndata remove storage arnis:police ce\n"
			"function arnis:cars/police/lane_end with storage arnis:police c\n"
			"execute if data storage arnis:police ce.x run function arnis:cars/police/measure\n"
			"execute if score #fway arnis.car matches 1 run function arnis:cars/police/way_cand\n"
			"execute if data storage arnis:police cand[0] run function arnis:cars/police/candidate\n");
	add("lane_end",
			"$data modify storage arnis:police ce set from storage arnis:cars seg[$(s)].p[-1]\n");
	add("measure",
			"execute store result score #dx arnis.car run data get storage arnis:police ce.x\n"
			"execute store result score #dz arnis.car run data get storage arnis:police ce.z\n"
			"scoreboard players operation #dx arnis.car -= #tx arnis.car\n"
			"scoreboard players operation #dz arnis.car -= #tz arnis.car\n"
			"execute if score #dx arnis.car matches 30000.. run scoreboard players set #dx arnis.car 30000\n"
			"execute if score #dx arnis.car matches ..-30000 run scoreboard players set #dx arnis.car -30000\n"
			"execute if score #dz arnis.car matches 30000.. run scoreboard players set #dz arnis.car 30000\n"
			"execute if score #dz arnis.car matches ..-30000 run scoreboard players set #dz arnis.car -30000\n"
			"scoreboard players operation #dx arnis.car *= #dx arnis.car\n"
			"scoreboard players operation #dz arnis.car *= #dz arnis.car\n"
			"scoreboard players operation #dx arnis.car += #dz arnis.car\n"
			"execute if score #dx arnis.car < #best arnis.car run function arnis:cars/police/better\n");
	add("better",
			"scoreboard players operation #best arnis.car = #dx arnis.car\n"
			"data modify storage arnis:police best set from storage arnis:police c\n");
	add("aim",
			"tag @s remove arnis.police.astray\n"
			"$execute unless entity @s[x=$(x),y=$(y),z=$(z),distance=..48] run tag @s add arnis.police.astray\n"
			"execute if entity @s[tag=arnis.police.astray] if entity @a[tag=arnis.ptarget] run return run function arnis:cars/police/hunt\n"
			"$execute facing $(x) $(y) $(z) run function arnis:cars/police/face\n"
			"function arnis:cars/police/steer\n"
			"execute if data entity @s data.pj run function arnis:cars/police/corner\n"
			"function arnis:cars/police/drive\n");
	add("off_road",
			"tag @s add arnis.police.astray\n"
			"execute if entity @a[tag=arnis.ptarget] run return run function arnis:cars/police/hunt\n"
			"scoreboard players set #want arnis.car 0\nscoreboard players set #ady arnis.car 0\n"
			"scoreboard players set #ps arnis.car 0\nfunction arnis:cars/police/drive\n");
	add("relane",
			"execute store result score #cx arnis.car run data get entity @s Pos[0]\n"
			"execute store result score #cz arnis.car run data get entity @s Pos[2]\n"
			"scoreboard players operation #cx arnis.car /= #spot_cell arnis.car\n"
			"scoreboard players operation #cz arnis.car /= #spot_cell arnis.car\n"
			"execute store result storage arnis:police rl.cx int 1 run scoreboard players get #cx arnis.car\n"
			"execute store result storage arnis:police rl.cz int 1 run scoreboard players get #cz arnis.car\n"
			"function arnis:cars/police/relane_cell with storage arnis:police rl\n");
	add("relane_cell",
			"$execute store result score #n arnis.car run data get storage arnis:cars grid.\"$(cx)_$(cz)\"\n"
			"execute if score #n arnis.car matches ..0 run return 0\n"
			"execute store result score #r arnis.car run random value 0..999999\n"
			"scoreboard players operation #r arnis.car %= #n arnis.car\n"
			"execute store result storage arnis:police rl.k int 1 run scoreboard players get #r arnis.car\n"
			"function arnis:cars/police/relane_spot with storage arnis:police rl\n");
	add("relane_spot",
			"$data modify storage arnis:police rl.s set from storage arnis:cars grid.\"$(cx)_$(cz)\"[$(k)][0]\n"
			"$data modify storage arnis:police rl.i set from storage arnis:cars grid.\"$(cx)_$(cz)\"[$(k)][1]\n"
			"data remove storage arnis:police wp\n"
			"function arnis:cars/police/point with storage arnis:police rl\n"
			"execute unless data storage arnis:police wp.x run return 0\n"
			"data modify storage arnis:police wp.l set value 40\nscoreboard players set #close arnis.car 0\n"
			"function arnis:cars/police/close with storage arnis:police wp\n"
			"execute if score #close arnis.car matches 0 run return 0\n"
			"data modify entity @s data.s set from storage arnis:police rl.s\n"
			"data modify entity @s data.i set from storage arnis:police rl.i\n"
			"function arnis:cars/police/junction_forget\n"
			"tag @s remove arnis.police.astray\n");
	std::ostringstream progress;
	progress
			<< "execute store result score #ux arnis.car run data get entity @s Pos[0]\n"
			<< "execute store result score #uz arnis.car run data get entity @s Pos[2]\n"
			<< "scoreboard players operation #ux0 arnis.car = #ux arnis.car\n"
			<< "scoreboard players operation #uz0 arnis.car = #uz arnis.car\n"
			<< "execute as @a[scores={arnis.wanted=1..},distance=.." << GIVE_UP
			<< ",sort=nearest,limit=1] run function arnis:cars/police/where\n"
			<< "scoreboard players operation #ux arnis.car -= #tx arnis.car\n"
			<< "scoreboard players operation #uz arnis.car -= #tz arnis.car\n"
			<< "scoreboard players operation #ux arnis.car *= #ux arnis.car\n"
			<< "scoreboard players operation #uz arnis.car *= #uz arnis.car\n"
			<< "scoreboard players operation #ux arnis.car += #uz arnis.car\n"
			<< "scoreboard players operation #uz arnis.car = #ux arnis.car\n"
			<< "scoreboard players operation #uz arnis.car *= #10 arnis.car\n"
			<< "scoreboard players operation #best arnis.car = @s arnis.pq\n"
			<< "scoreboard players operation #best arnis.car *= #9 arnis.car\n"
			<< "scoreboard players add @s arnis.pg 1\n"
			<< "execute unless score @s arnis.pq matches 1.. run scoreboard players set @s arnis.pg 0\n"
			<< "execute unless score @s arnis.pq matches 1.. run return run scoreboard players operation @s arnis.pq = #ux arnis.car\n"
			<< "execute if score #uz arnis.car < #best arnis.car run scoreboard players set @s arnis.pg 0\n"
			<< "execute if score #uz arnis.car < #best arnis.car run scoreboard players operation @s arnis.pq = #ux arnis.car\n"
			<< "execute if score #ux arnis.car matches .." << HUNT * HUNT
			<< " run scoreboard players set @s arnis.pg 0\n"
			<< "execute if data entity @s data.s run function arnis:cars/police/progress_road\n";
	add("progress", progress.str());
	add("progress_road",
			"execute store result storage arnis:police pr.pid int 1 run scoreboard players get @a[scores={arnis.wanted=1..},distance=.." +
					std::to_string(GIVE_UP) +
					",sort=nearest,limit=1] arnis.pid\n"
					"data modify storage arnis:police pr.s set from entity @s data.s\n"
					"scoreboard players set #rd arnis.car " +
					std::to_string(NO_WAY) +
					"\n"
					"function arnis:cars/police/progress_way with storage arnis:police pr\n"
					"execute if score #rd arnis.car matches " +
					std::to_string(NO_WAY) +
					".. run return run scoreboard players reset @s arnis.pw\n"
					"execute unless score @s arnis.pw matches 1.. run return run scoreboard players operation @s arnis.pw = #rd arnis.car\n"
					"scoreboard players operation #rb arnis.car = @s arnis.pw\n"
					"scoreboard players remove #rb arnis.car " +
					std::to_string(WAY_STEP) +
					"\n"
					"execute if score #rd arnis.car < #rb arnis.car run scoreboard players set @s arnis.pg 0\n"
					"scoreboard players operation @s arnis.pw < #rd arnis.car\n");
	add("progress_way",
			"$execute unless data storage arnis:police fd.\"$(pid)\" run return 0\n"
			"$execute store result score #rd arnis.car run data get storage arnis:police fd.\"$(pid)\"[$(s)]\n"
			"execute if score #rd arnis.car >= #f_inf arnis.car run return 0\n"
			"$execute store result score #dx arnis.car run data get storage arnis:cars seg[$(s)].p[0].x\n"
			"$execute store result score #dz arnis.car run data get storage arnis:cars seg[$(s)].p[0].z\n"
			"scoreboard players operation #dx arnis.car -= #ux0 arnis.car\n"
			"scoreboard players operation #dz arnis.car -= #uz0 arnis.car\n"
			"function arnis:cars/police/octo\n"
			"scoreboard players operation #rd arnis.car -= #d arnis.car\n"
			"scoreboard players operation #rd arnis.car > #zero arnis.car\n"
			"scoreboard players add #rd arnis.car 1\n");
	add("where",
			"execute store result score #tx arnis.car run data get entity @s Pos[0]\n"
			"execute store result score #tz arnis.car run data get entity @s Pos[2]\n");
	add("turn_check",
			"execute unless data entity @s data.s run return 0\n"
			"execute if entity @s[tag=arnis.police.astray] run return 0\n"
			"tag @a[tag=arnis.pturn] remove arnis.pturn\n"
			"tag @a[scores={arnis.wanted=1..},gamemode=!spectator,distance=.." +
					std::to_string(GIVE_UP) +
					",sort=nearest,limit=1] add arnis.pturn\n"
					"scoreboard players set #tb arnis.car 0\n"
					"execute unless entity @a[tag=arnis.pturn,distance=.." +
					std::to_string(HUNT) +
					"] rotated as @s rotated ~ 0 positioned ^ ^ ^-1000 if entity @a[tag=arnis.pturn,distance=..1000] run scoreboard players set #tb arnis.car 1\n"
					"execute store result storage arnis:police tu.pid int 1 run scoreboard players get @a[tag=arnis.pturn,limit=1] arnis.pid\n"
					"tag @a[tag=arnis.pturn] remove arnis.pturn\n"
					"execute if score #tb arnis.car matches 0 run return 0\n"
					"data modify storage arnis:police tu.s set from entity @s data.s\n"
					"execute store result score #ux arnis.car run data get entity @s Pos[0]\n"
					"execute store result score #uz arnis.car run data get entity @s Pos[2]\n"
					"function arnis:cars/police/turn_weigh with storage arnis:police tu\n");
	add("turn_weigh",
			"$execute unless data storage arnis:police fd.\"$(pid)\" run return 0\n"
			"$execute store result score #rv arnis.car run data get storage arnis:police g.rev[$(s)]\n"
			"execute if score #rv arnis.car matches ..-1 run return 0\n"
			"execute store result storage arnis:police tu.r int 1 run scoreboard players get #rv arnis.car\n"
			"scoreboard players set #on arnis.car " +
					std::to_string(NO_WAY) +
					"\n"
					"data remove storage arnis:police tn\n"
					"$data modify storage arnis:police tn set from storage arnis:cars seg[$(s)].n\n"
					"data modify storage arnis:police tv.pid set from storage arnis:police tu.pid\n"
					"execute if data storage arnis:police tn[0] run function arnis:cars/police/turn_on\n"
					"$execute store result score #dx arnis.car run data get storage arnis:cars seg[$(s)].p[-1].x\n"
					"$execute store result score #dz arnis.car run data get storage arnis:cars seg[$(s)].p[-1].z\n"
					"scoreboard players operation #dx arnis.car -= #ux arnis.car\n"
					"scoreboard players operation #dz arnis.car -= #uz arnis.car\n"
					"function arnis:cars/police/octo\n"
					"scoreboard players operation #on arnis.car += #d arnis.car\n"
					"function arnis:cars/police/turn_back with storage arnis:police tu\n"
					"execute if score #bk arnis.car >= #on arnis.car run return 0\n"
					"function arnis:cars/police/turn_round with storage arnis:police tu\n");
	add("turn_on",
			"data modify storage arnis:police tv.s set from storage arnis:police tn[0].s\n"
			"data remove storage arnis:police tn[0]\n"
			"function arnis:cars/police/turn_next with storage arnis:police tv\n"
			"execute if data storage arnis:police tn[0] run function arnis:cars/police/turn_on\n");
	add("turn_next",
			"$execute store result score #fv arnis.car run data get storage arnis:police fd.\"$(pid)\"[$(s)]\n"
			"scoreboard players operation #on arnis.car < #fv arnis.car\n");
	add("turn_back",
			"$execute store result score #bk arnis.car run data get storage arnis:police fd.\"$(pid)\"[$(r)]\n"
			"execute if score #bk arnis.car >= #f_inf arnis.car run return run scoreboard players set #bk arnis.car 2147483647\n"
			"$execute store result score #dx arnis.car run data get storage arnis:cars seg[$(r)].p[0].x\n"
			"$execute store result score #dz arnis.car run data get storage arnis:cars seg[$(r)].p[0].z\n"
			"scoreboard players operation #dx arnis.car -= #ux arnis.car\n"
			"scoreboard players operation #dz arnis.car -= #uz arnis.car\n"
			"function arnis:cars/police/octo\n"
			"scoreboard players operation #bk arnis.car -= #d arnis.car\n"
			"scoreboard players add #bk arnis.car " +
					std::to_string(TURN_ROUND) + "\n");
	add("turn_round", "$data modify entity @s data.s set value $(r)\n"
					  "data modify entity @s data.i set value 0\n"
					  "function arnis:cars/police/junction_forget\n"
					  "scoreboard players set #tp_n arnis.car 64\n"
					  "function arnis:cars/police/turn_point\n"
					  "scoreboard players set @s arnis.pt " +
							  std::to_string(TURN_ROUND_SECONDS) + "\n");
	add("turn_point",
			"data remove storage arnis:police tw\n"
			"function arnis:cars/police/turn_fetch with entity @s data\n"
			"execute unless data storage arnis:police tw.x run return 0\n"
			"scoreboard players set #tah arnis.car 0\n"
			"function arnis:cars/police/turn_ahead with storage arnis:police tw\n"
			"execute if score #tah arnis.car matches 0 run return 0\n"
			"execute store result score #i arnis.car run data get entity @s data.i\n"
			"execute store result entity @s data.i int 1 run scoreboard players add #i arnis.car 1\n"
			"scoreboard players remove #tp_n arnis.car 1\n"
			"execute if score #tp_n arnis.car matches 1.. run function arnis:cars/police/turn_point\n");
	add("turn_fetch",
			"$data modify storage arnis:police tw set from storage arnis:cars seg[$(s)].p[$(i)]\n");
	add("turn_ahead",
			"$execute positioned $(x) $(y) $(z) if entity @s[distance=..4] run scoreboard players set #tah arnis.car 1\n"
			"$execute positioned $(x) $(y) $(z) rotated as @s rotated ~ 0 positioned ^ ^ ^-1000 if entity @s[distance=..1000] run scoreboard players set #tah arnis.car 1\n");
	add("hunt",
			"execute facing entity @a[tag=arnis.ptarget,limit=1] feet run function arnis:cars/police/face\n"
			"function arnis:cars/police/steer\n"
			"scoreboard players operation #want arnis.car = #w_ptop arnis.car\n"
			"execute if entity @a[tag=arnis.ptarget,distance=.." +
					std::to_string(HUNT) +
					"] run scoreboard players operation #want arnis.car = #w_pbend arnis.car\n"
					"execute if entity @a[tag=arnis.ptarget,distance=..14] run scoreboard players operation #want arnis.car = #w_pclose arnis.car\n"
					"execute if entity @a[tag=arnis.ptarget,distance=..9] run scoreboard players operation #want arnis.car = #w_pnear arnis.car\n"
					"execute if entity @a[tag=arnis.ptarget,distance=..6] run scoreboard players operation #want arnis.car = #w_pcreep arnis.car\n"
					"execute if entity @a[tag=arnis.ptarget,distance=..4.5] run scoreboard players set #want arnis.car 0\n"
					"execute if score @s arnis.ph matches 1.. if entity @a[tag=arnis.ptarget,distance=.." +
					std::to_string(ARRIVED) +
					"] run scoreboard players set #want arnis.car 0\n"
					"function arnis:cars/police/drive\n");
	add("sight",
			"scoreboard players set #clear arnis.car 1\nscoreboard players set #steps arnis.car 0\n"
			"function arnis:cars/police/sight_step\n");
	add("sight_step",
			"execute unless block ~ ~ ~ #arnis:car_pass run return run scoreboard players set #clear arnis.car 0\n"
			"execute if entity @a[tag=arnis.ptarget,distance=..2] run return 0\n"
			"scoreboard players add #steps arnis.car 1\n"
			"execute if score #steps arnis.car matches 20.. run return 0\n"
			"execute positioned ^ ^ ^1.5 run function arnis:cars/police/sight_step\n");
	add("face",
			"execute store result score #cy arnis.car run data get entity @s Rotation[0] 100\n"
			"execute store result score #cp arnis.car run data get entity @s Rotation[1] 100\n"
			"tp @s ~ ~ ~ ~ ~\n"
			"execute store result score #ty arnis.car run data get entity @s Rotation[0] 100\n"
			"execute store result entity @s Rotation[0] float 0.01 run scoreboard players get #cy arnis.car\n"
			"execute store result entity @s Rotation[1] float 0.01 run scoreboard players get #cp arnis.car\n");
	add("steer",
			"scoreboard players operation #dy arnis.car = #ty arnis.car\n"
			"scoreboard players operation #dy arnis.car -= #cy arnis.car\n"
			"execute if score #dy arnis.car matches 18001.. run scoreboard players remove #dy arnis.car 36000\n"
			"execute if score #dy arnis.car matches ..-18001 run scoreboard players add #dy arnis.car 36000\n"
			"scoreboard players operation #ady arnis.car = #dy arnis.car\n"
			"execute if score #ady arnis.car matches ..-1 run scoreboard players operation #ady arnis.car *= #neg1 arnis.car\n"
			"scoreboard players operation #ps arnis.car = #dy arnis.car\n"
			"scoreboard players operation #ps arnis.car /= #20 arnis\n"
			"execute if score #ps arnis.car matches 101.. run scoreboard players set #ps arnis.car 100\n"
			"execute if score #ps arnis.car matches ..-101 run scoreboard players set #ps arnis.car -100\n");
	add("wheel", "scoreboard players operation #pd arnis.car = #ps arnis.car\n"
				 "scoreboard players operation #pd arnis.car -= #s arnis.car\n"
				 "execute if score #pd arnis.car matches " +
						 std::to_string(WHEEL_RATE) +
						 ".. run scoreboard players set #pd arnis.car " +
						 std::to_string(WHEEL_RATE) +
						 "\n"
						 "execute if score #pd arnis.car matches ..-" +
						 std::to_string(WHEEL_RATE) +
						 " run scoreboard players set #pd arnis.car -" +
						 std::to_string(WHEEL_RATE) +
						 "\n"
						 "scoreboard players operation #s arnis.car += #pd arnis.car\n");
	add("drive",
			"execute if score #ady arnis.car matches 1500.. run scoreboard players operation #want arnis.car < #w_pbend arnis.car\n"
			"execute if score #ady arnis.car matches 3500.. run scoreboard players operation #want arnis.car < #w_pturn arnis.car\n"
			"execute if score #ady arnis.car matches 7000.. run scoreboard players operation #want arnis.car < #w_pcreep arnis.car\n"
			"execute rotated as @s rotated ~ 0 positioned ^ ^ ^9 if entity @e[type=marker,tag=arnis.car,tag=!arnis.car.me,tag=!arnis.car.yield,distance=..3.5] run scoreboard players operation #want arnis.car < #w_pclose arnis.car\n"
			"execute rotated as @s rotated ~ 0 positioned ^ ^ ^5 if entity @e[type=marker,tag=arnis.car,tag=!arnis.car.me,tag=!arnis.car.yield,distance=..2.6] unless entity @a[tag=arnis.ptarget,distance=..8] run function arnis:cars/police/around\n"
			"scoreboard players operation #pv arnis.car = @s arnis.wv\n"
			"scoreboard players operation #lo arnis.car = #want arnis.car\n"
			"scoreboard players operation #lo arnis.car -= #w_pband arnis.car\n"
			"scoreboard players operation #hi arnis.car = #want arnis.car\n"
			"scoreboard players operation #hi arnis.car += #w_pband arnis.car\n"
			"execute if score #pv arnis.car < #lo arnis.car run scoreboard players set #kf arnis.car 1\n"
			"execute if score #pv arnis.car > #hi arnis.car run scoreboard players set #kb arnis.car 1\n"
			"execute if score #want arnis.car matches 0 if score #pv arnis.car matches 1.. run scoreboard players set #kb arnis.car 1\n"
			"scoreboard players operation #hi arnis.car += #w_pbend arnis.car\n"
			"execute if score #ady arnis.car matches 4500.. if score #pv arnis.car > #hi arnis.car run scoreboard players set #kj arnis.car 1\n");
	add("around",
			"scoreboard players set #tlo arnis.car -1100\nscoreboard players set #thi arnis.car 1100\n"
			"execute store result score #y arnis.car run data get entity @s Pos[1] 1000\n"
			"scoreboard players operation #y0 arnis.car = #y arnis.car\n"
			"scoreboard players operation #y0 arnis.car /= #1000 arnis\n"
			"scoreboard players operation #y0 arnis.car *= #1000 arnis\n"
			"scoreboard players operation #want arnis.car < #w_pnear arnis.car\n"
			"execute rotated as @s rotated ~ 0 positioned ^2.8 ^ ^4 run function arnis:cars/police/room\n"
			"execute if score #room arnis.car matches 1 run return run scoreboard players set #ps arnis.car -70\n"
			"execute rotated as @s rotated ~ 0 positioned ^-2.8 ^ ^4 run function arnis:cars/police/room\n"
			"execute if score #room arnis.car matches 1 run return run scoreboard players set #ps arnis.car 70\n"
			"execute rotated as @s rotated ~ 0 positioned ^4 ^ ^3 run function arnis:cars/police/room\n"
			"execute if score #room arnis.car matches 1 run return run scoreboard players set #ps arnis.car -100\n"
			"execute rotated as @s rotated ~ 0 positioned ^-4 ^ ^3 run function arnis:cars/police/room\n"
			"execute if score #room arnis.car matches 1 run return run scoreboard players set #ps arnis.car 100\n"
			"scoreboard players operation #want arnis.car < #w_pcreep arnis.car\n"
			"tag @s add arnis.police.blocked\n"
			"execute rotated as @s rotated ~ 0 positioned ^ ^ ^4 if entity @e[type=marker,tag=arnis.car,tag=!arnis.car.me,distance=..2] run scoreboard players set #want arnis.car 0\n");
	add("stuck",
			"scoreboard players set #ps arnis.car 0\n"
			"execute if score #clear arnis.car matches 1 run scoreboard players set @s arnis.pu " +
					std::to_string(ROADS_AFTER_STUCK) +
					"\n"
					"scoreboard players set @s arnis.ps 0\nscoreboard players set @s arnis.pb 0\n"
					"scoreboard players set @s arnis.pr " +
					std::to_string(BACK_OUT_TICKS) +
					"\n"
					"execute unless score @s arnis.pt matches 1.. run scoreboard players add @s arnis.pn 1\n");
	add("back_out",
			"scoreboard players remove @s arnis.pr 1\n"
			"execute facing entity @a[tag=arnis.ptarget,limit=1] feet run function arnis:cars/police/face\n"
			"function arnis:cars/police/steer\n"
			"scoreboard players operation #ps arnis.car *= #neg1 arnis.car\n"
			"scoreboard players set #kb arnis.car 1\n");
	std::ostringstream brain;
	brain << "scoreboard players set #rider arnis.car 1\n"
		  << "tag @a[tag=arnis.ptarget] remove arnis.ptarget\n"
		  << "tag @a[scores={arnis.wanted=1..},gamemode=!spectator,distance=.." << GIVE_UP
		  << ",sort=nearest,limit=1] add arnis.ptarget\n"
		  << "execute unless entity @a[tag=arnis.ptarget] run return run function arnis:cars/police/idle\n"
		  << "execute unless entity @s[tag=arnis.police.on] run function arnis:cars/police/on\n"
		  << "scoreboard players set @s arnis.pi 0\n"
		  << "execute if score @s arnis.pr matches 1.. run return run function arnis:cars/police/back_out\n"
		  << "execute if score @s arnis.pn matches " << HOLD_AFTER_STUCK
		  << ".. if entity @a[tag=arnis.ptarget,distance=.." << SPAWN_HIDDEN
		  << "] run return run function arnis:cars/police/hold\n"
		  << "execute if score @s arnis.pu matches 1.. run scoreboard players remove @s arnis.pu 1\n"
		  << "execute if score @s arnis.ph matches 1.. if score @s arnis.wv matches -300..300 run scoreboard players add @s arnis.ps 1\n"
		  << "execute unless score @s arnis.ph matches 1.. run scoreboard players set @s arnis.ps 0\n"
		  << "execute if entity @s[tag=arnis.police.blocked] run scoreboard players add @s arnis.pb 1\n"
		  << "execute unless entity @s[tag=arnis.police.blocked] run scoreboard players set @s arnis.pb 0\n"
		  << "tag @s remove arnis.police.blocked\n"
		  << "scoreboard players set #clear arnis.car 0\n"
		  << "execute if entity @a[tag=arnis.ptarget,distance=.." << HUNT
		  << "] facing entity @a[tag=arnis.ptarget,limit=1] feet positioned ~ ~1 ~ run function arnis:cars/police/sight\n"
		  << "scoreboard players set #wait arnis.car 0\n"
		  << "execute if entity @a[tag=arnis.ptarget,distance=.." << ARRIVED
		  << "] run scoreboard players set #wait arnis.car 1\n"
		  << "execute rotated as @s rotated ~ 0 positioned ^ ^ ^" << 4.0 * car_size
		  << " if entity @e[type=marker,tag=arnis.police,distance=.." << 2.5 * car_size
		  << "] run scoreboard players set #wait arnis.car 1\n"
		  << "execute if score #clear arnis.car matches 1 rotated as @s rotated ~ 0 positioned ^ ^ ^"
		  << 4.0 * car_size << " if entity @e[type=marker,tag=arnis.car,distance=.."
		  << 2.5 * car_size << "] run scoreboard players set #wait arnis.car 1\n"
		  << "execute if score #clear arnis.car matches 1 rotated as @s rotated ~ 0 positioned ^ ^ ^"
		  << 4.0 * car_size
		  << " if entity @e[type=item_display,tag=arnis.parked,distance=.."
		  << 2.5 * car_size << "] run scoreboard players set #wait arnis.car 1\n"
		  << "execute if score #clear arnis.car matches 1 rotated as @s rotated ~ 0 positioned ^ ^ ^"
		  << 4.0 * car_size << " if entity @e[tag=arnis.walker,distance=.."
		  << 2.5 * car_size << "] run scoreboard players set #wait arnis.car 1\n"
		  << "execute if score #clear arnis.car matches 1 rotated as @s rotated ~ 0 positioned ^ ^ ^"
		  << 4.0 * car_size << " if entity @a[gamemode=!spectator,distance=.."
		  << 2.5 * car_size << "] run scoreboard players set #wait arnis.car 1\n"
		  << "execute if score #wait arnis.car matches 1 run scoreboard players set @s arnis.ps 0\n"
		  << "execute if score #wait arnis.car matches 1 run scoreboard players set @s arnis.pb 0\n"
		  << "execute if score @s arnis.ps matches " << STUCK_TICKS
		  << ".. run return run function arnis:cars/police/stuck\n"
		  << "execute if score @s arnis.pb matches " << BLOCKED_TICKS
		  << ".. run return run function arnis:cars/police/stuck\n"
		  << "execute if score #clear arnis.car matches 1 unless score @s arnis.pu matches 1.. run return run function arnis:cars/police/hunt\n"
		  << "scoreboard players operation #want arnis.car = #w_ptop arnis.car\n"
		  << "function arnis:cars/police/route\n";
	add("brain", brain.str());
	add("hold",
			"scoreboard players set #want arnis.car 0\n"
			"scoreboard players set #ps arnis.car 0\nscoreboard players set #ady arnis.car 0\n"
			"scoreboard players set #kj arnis.car 1\n");
	add("on", "tag @s add arnis.police.on\nfunction arnis:cars/police/bar_a\n");
	add("off", "tag @s remove arnis.police.on\nfunction arnis:cars/police/bar_off\n");
	add("idle",
			"execute if entity @s[tag=arnis.police.on] run function arnis:cars/police/off\n"
			"scoreboard players set @s arnis.pr 0\n"
			"scoreboard players operation #want arnis.car = #w_ppatrol arnis.car\n"
			"function arnis:cars/police/route\n");
	add("after",
			"scoreboard players set #rider arnis.car 1\n"
			"scoreboard players set @s arnis.ph 0\n"
			"execute if score #kf arnis.car matches 1 if score #hit arnis.car matches 1.. run scoreboard players set @s arnis.ph 1\n");
	std::ostringstream player;
	player << "execute if score @s arnis.wcool matches 1.. run scoreboard players remove @s arnis.wcool 1\n"
		   << "execute if score @s arnis.deaths matches 1.. run function arnis:cars/police/clear\n"
		   << "execute if entity @s[gamemode=spectator] if score @s arnis.heat matches 1.. run function arnis:cars/police/clear\n"
		   << "execute unless score @s arnis.heat matches 1.. run return run function arnis:cars/police/calm\n"
		   << "scoreboard players set #pview arnis.car 0\n"
		   << "execute at @e[type=marker,tag=arnis.police,distance=.." << SEEN
		   << ",sort=nearest,limit=" << UNITS_ALL
		   << "] run function arnis:cars/police/observe\n"
		   << "execute if score #pview arnis.car matches 1.. run scoreboard players set @s arnis.lost 0\n"
		   << "execute if score #pview arnis.car matches 0 run scoreboard players add @s arnis.lost 1\n"
		   << "execute if score @s arnis.lost matches " << LOST_AFTER
		   << ".. run scoreboard players remove @s arnis.heat " << COOL_DOWN << '\n'
		   << "scoreboard players operation @s arnis.heat > #zero arnis.car\n"
		   << "scoreboard players operation @s arnis.heat < #heat_max arnis.car\n"
		   << "scoreboard players set #was arnis.car 0\n"
		   << "scoreboard players operation #was arnis.car = @s arnis.wanted\n"
		   << "function arnis:cars/police/stars\n"
		   << "execute if score @s arnis.wanted > #was arnis.car run function arnis:cars/police/more\n"
		   << "execute if score @s arnis.wanted matches 0 if score #was arnis.car matches 1.. run function arnis:cars/police/away\n"
		   << "execute if score @s arnis.wanted matches 0 run return 0\n"
		   << "function arnis:cars/police/foot\n"
		   << "function arnis:cars/police/caught\n"
		   << "execute if score @s arnis.wanted matches 1.. if dimension minecraft:overworld run function arnis:cars/police/reinforce\n"
		   << "execute if score @s arnis.wanted matches 1.. if dimension minecraft:overworld run function arnis:cars/police/way\n"
		   << "execute if score @s arnis.wanted matches 1.. unless entity @s[tag=arnis.driving] unless entity @s[tag=arnis.riding] run function arnis:cars/police/hud\n";
	add("player", player.str());
	add("observe",
			"execute if score #pview arnis.car matches 1.. run return 0\n"
			"scoreboard players set #prange arnis.car 1\n"
			"execute if entity @s[distance=.." +
					std::to_string(BUST_FAR) +
					"] run scoreboard players set #prange arnis.car 2\n"
					"execute if entity @s[distance=.." +
					std::to_string(BUST_CLOSE) +
					"] run scoreboard players set #prange arnis.car 3\n"
					"scoreboard players set #psteps arnis.car " +
					std::to_string(SEEN) +
					"\nexecute facing entity @s feet positioned ~ ~1 ~ run function arnis:cars/police/observe_step\n");
	add("observe_step",
			"execute unless block ~ ~ ~ #arnis:car_pass run return 0\n"
			"execute positioned ~ ~-1 ~ if entity @s[distance=..1] run return run scoreboard players operation #pview arnis.car = #prange arnis.car\n"
			"scoreboard players remove #psteps arnis.car 1\n"
			"execute if score #psteps arnis.car matches 1.. positioned ^ ^ ^1 run function arnis:cars/police/observe_step\n");
	add("pull_over", "execute unless score @s arnis.car matches 1.. run return 0\n"
					 "tag @s add arnis.car.me\nfunction arnis:cars/police/pull_side\n"
					 "tag @s remove arnis.car.me\n");
	std::ostringstream pull_side;
	pull_side
			<< "scoreboard players set #tlo arnis.car -500\n"
			<< "scoreboard players set #thi arnis.car 500\n"
			<< "execute store result score #y arnis.car run data get entity @s Pos[1] 1000\n"
			<< "scoreboard players operation #y0 arnis.car = #y arnis.car\n"
			<< "scoreboard players operation #y0 arnis.car /= #1000 arnis\n"
			<< "scoreboard players operation #y0 arnis.car *= #1000 arnis\n"
			<< "execute rotated as @s rotated ~ 0 positioned ^-" << PULL_OVER / 2.0
			<< " ^ ^" << 3.0 * car_size << " run function arnis:cars/police/room\n"
			<< "execute if score #room arnis.car matches 1 rotated as @s rotated ~ 0 positioned ^-"
			<< PULL_OVER << " ^ ^" << 3.0 * car_size
			<< " run function arnis:cars/police/room\n"
			<< "execute if score #room arnis.car matches 1 run return run function arnis:cars/police/yield {side:-1}\n"
			<< "execute rotated as @s rotated ~ 0 positioned ^" << PULL_OVER / 2.0
			<< " ^ ^" << 3.0 * car_size << " run function arnis:cars/police/room\n"
			<< "execute if score #room arnis.car matches 1 rotated as @s rotated ~ 0 positioned ^"
			<< PULL_OVER << " ^ ^" << 3.0 * car_size
			<< " run function arnis:cars/police/room\n"
			<< "execute if score #room arnis.car matches 1 run function arnis:cars/police/yield {side:1}\n";
	add("pull_side", pull_side.str());
	add("room",
			"scoreboard players set #room arnis.car 0\n"
			"execute if entity @e[type=marker,tag=arnis.car,tag=!arnis.car.me,distance=..2.5] run return 0\n"
			"execute if entity @e[type=item_display,tag=arnis.parked,distance=..2.5] run return 0\n"
			"execute if entity @e[tag=arnis.walker,distance=..1.8] run return 0\n"
			"execute if entity @a[gamemode=!spectator,distance=..1.8] run return 0\n"
			"function arnis:cars/wheel/column\n"
			"execute if score #g arnis.car matches 2147483647 run return 0\n"
			"scoreboard players operation #g arnis.car -= #y0 arnis.car\n"
			"execute if score #g arnis.car >= #tlo arnis.car if score #g arnis.car <= #thi arnis.car run scoreboard players set #room arnis.car 1\n");
	add("yield",
			"tag @s add arnis.car.yield\n"
			"scoreboard players set @s arnis.yt " +
					std::to_string(PULL_OVER_TICKS) +
					"\n"
					"scoreboard players set @s arnis.yo 0\nscoreboard players set @s arnis.yl 0\n"
					"$scoreboard players set @s arnis.ys $(side)\n");
	std::ostringstream yielding;
	yielding
			<< "scoreboard players remove @s arnis.yt 1\n"
			<< "execute if score @s arnis.yt matches ..0 run return run function arnis:cars/police/rejoin\n"
			<< "execute if score @s arnis.yl matches -1 run return run tag @s add arnis.car.still\n"
			<< "execute store result score #c arnis.car run data get entity @s data.c\n"
			<< "scoreboard players operation #c arnis.car -= #w_yield_brake arnis.car\n"
			<< "scoreboard players set #keep arnis.car 1\n"
			<< "execute if score @s arnis.yl >= #w_yield_half arnis.car if score @s arnis.yo matches ..0 run scoreboard players set #keep arnis.car 0\n"
			<< "execute if score #keep arnis.car matches 1 run scoreboard players operation #c arnis.car > #w_yield_min arnis.car\n"
			<< "execute if score #c arnis.car matches ..0 run return run function arnis:cars/police/yield_stop\n"
			<< "execute store result entity @s data.c int 1 run scoreboard players get #c arnis.car\n"
			<< "scoreboard players operation #ta arnis.car = #w_yield_rate arnis.car\n"
			<< "execute if score @s arnis.yl >= #w_yield_half arnis.car run scoreboard players operation #ta arnis.car *= #neg1 arnis.car\n"
			<< "scoreboard players operation #na arnis.car = @s arnis.yo\n"
			<< "scoreboard players operation #na arnis.car += #ta arnis.car\n"
			<< "scoreboard players operation #na arnis.car < #w_yield_angle arnis.car\n"
			<< "scoreboard players operation #na arnis.car > #zero arnis.car\n"
			<< "scoreboard players operation #ta arnis.car = #na arnis.car\n"
			<< "scoreboard players operation #ta arnis.car -= @s arnis.yo\n"
			<< "scoreboard players operation @s arnis.yo = #na arnis.car\n"
			<< "scoreboard players operation #f arnis.car = #c arnis.car\n"
			<< "scoreboard players operation #f arnis.car /= #2 arnis\n"
			<< "scoreboard players operation #lat arnis.car = #f arnis.car\n"
			<< "scoreboard players operation #lat arnis.car *= @s arnis.yo\n"
			<< "scoreboard players operation #lat arnis.car /= #5730 arnis.car\n"
			<< "scoreboard players operation @s arnis.yl += #lat arnis.car\n"
			<< "scoreboard players set #tlo arnis.car -500\n"
			<< "scoreboard players set #thi arnis.car 500\n"
			<< "execute store result score #y arnis.car run data get entity @s Pos[1] 1000\n"
			<< "scoreboard players operation #y0 arnis.car = #y arnis.car\n"
			<< "scoreboard players operation #y0 arnis.car /= #1000 arnis\n"
			<< "scoreboard players operation #y0 arnis.car *= #1000 arnis\n"
			<< "tag @s add arnis.car.me\n"
			<< "execute if score @s arnis.ys matches 1 rotated as @s rotated ~ 0 positioned ^"
			<< 0.8 * car_size << " ^ ^" << 3.0 * car_size
			<< " run function arnis:cars/police/room\n"
			<< "execute if score @s arnis.ys matches -1 rotated as @s rotated ~ 0 positioned ^-"
			<< 0.8 * car_size << " ^ ^" << 3.0 * car_size
			<< " run function arnis:cars/police/room\n"
			<< "tag @s remove arnis.car.me\n"
			<< "execute if score #room arnis.car matches 0 run return run function arnis:cars/police/yield_stop\n"
			<< "execute store result storage arnis:police y.f double 0.001 run scoreboard players get #f arnis.car\n"
			<< "execute if score @s arnis.ys matches 1 store result storage arnis:police y.a float -0.01 run scoreboard players get #ta arnis.car\n"
			<< "execute if score @s arnis.ys matches -1 store result storage arnis:police y.a float 0.01 run scoreboard players get #ta arnis.car\n"
			<< "scoreboard players operation #id arnis.car = @s arnis.car\n"
			<< "function arnis:cars/police/shift with storage arnis:police y\n"
			<< "tag @s remove arnis.car.still\n";
	add("yielding", yielding.str());
	add("yield_stop",
			"scoreboard players set #c arnis.car 0\n"
			"execute store result entity @s data.c int 1 run scoreboard players get #c arnis.car\n"
			"scoreboard players set @s arnis.yl -1\ntag @s add arnis.car.still\n");
	add("shift",
			"execute as @e[type=!marker,tag=arnis.car.part,tag=!arnis.car.seat,distance=..1.1] if score @s arnis.car = #id arnis.car run tag @s add arnis.car.go\n"
			"$execute rotated as @s rotated ~ 0 run tp @s ^ ^ ^$(f) ~$(a) ~\n"
			"tp @e[tag=arnis.car.go,distance=..1.1] @s\n"
			"execute at @s run tp @e[tag=arnis.car.go,tag=arnis.car.lift,distance=..0.1] ~ ~1 ~\n"
			"execute at @s run tag @e[tag=arnis.car.go,distance=..1.1] remove arnis.car.go\n"
			"execute if entity @s[tag=arnis.car.ridden] at @s run function arnis:cars/seat_move with entity @s data\n");
	add("rejoin",
			"tag @s remove arnis.car.yield\n"
			"scoreboard players reset @s arnis.yt\nscoreboard players reset @s arnis.yo\n"
			"scoreboard players reset @s arnis.ys\nscoreboard players reset @s arnis.yl\n"
			"scoreboard players set #pass_n arnis.car 8\n"
			"execute if data entity @s data.x run function arnis:cars/police/passed with entity @s data\n");
	add("passed",
			"scoreboard players set #past arnis.car 0\n"
			"$execute if entity @s[x=$(x),y=$(y),z=$(z),distance=..6] run scoreboard players set #past arnis.car 1\n"
			"$execute positioned $(x) $(y) $(z) rotated as @s rotated ~ 0 positioned ^ ^ ^1000 if entity @s[distance=..1000] run scoreboard players set #past arnis.car 1\n"
			"execute if score #past arnis.car matches 0 run return 0\n"
			"function arnis:cars/police/onto with entity @s data\n"
			"scoreboard players remove #pass_n arnis.car 1\n"
			"execute if score #pass_n arnis.car matches 1.. if data entity @s data.x run function arnis:cars/police/passed with entity @s data\n");
	add("onto",
			"data remove entity @s data.j\ntag @s remove arnis.car.cross\n"
			"execute store result score #i arnis.car run data get entity @s data.i\n"
			"scoreboard players add #i arnis.car 1\n"
			"$execute store result score #n arnis.car run data get storage arnis:cars seg[$(s)].p\n"
			"execute if score #i arnis.car >= #n arnis.car run return run function arnis:cars/turn with entity @s data\n"
			"execute store result entity @s data.i int 1 run scoreboard players get #i arnis.car\n"
			"function arnis:cars/target with entity @s data\n");
	add("hud", java_hud(std::nullopt));
	add("hud_reverse", java_hud(true));
	add("speedo", java_speedometer());
	add("refuge", refuge_function(setup.refuges));
	return out;
}

std::vector<MapRefuge> refuges_on_map(const std::vector<ProcessedElement> &elements)
{
	std::vector<MapRefuge> out;
	for (const auto &element : elements) {
		const auto amenity = element.tags().get("amenity");
		std::optional<Refuge> refuge;
		if (amenity == "police")
			refuge = Refuge::Station;
		else if (amenity == "townhall")
			refuge = Refuge::TownHall;
		if (!refuge)
			continue;

		double x = 0.0;
		double z = 0.0;
		std::size_t count = 0;
		for_refuge_points(element, [&](double px, double pz) {
			x += px;
			z += pz;
			++count;
		});
		if (count == 0)
			continue;
		x /= static_cast<double>(count);
		z /= static_cast<double>(count);

		// A station mapped as both a building and an interior point is one refuge.
		const bool duplicate =
				std::any_of(out.begin(), out.end(), [&](const MapRefuge &old) {
					const auto [ox, oz, which] = old;
					return which == *refuge &&
						   std::hypot(ox - x, oz - z) < DEDUP_DISTANCE;
				});
		if (!duplicate)
			out.emplace_back(x, z, *refuge);
	}
	return out;
}

std::vector<RoadRefuge> pick_refuges(const std::vector<MapRefuge> &on_map,
		std::optional<std::pair<double, double>> spawn, const RoadProbe &road)
{
	for (const auto refuge : {Refuge::Station, Refuge::TownHall}) {
		std::vector<RoadRefuge> found;
		for (const auto &[x, z, kind] : on_map) {
			if (kind != refuge)
				continue;
			if (auto position = road(x, z))
				found.emplace_back(*position, kind);
			if (found.size() == MAX_REFUGES)
				break;
		}
		if (!found.empty())
			return found;
	}
	if (spawn)
		if (auto position = road(spawn->first, spawn->second))
			return {{*position, Refuge::Spawn}};
	return {};
}

nlohmann::json bedrock_rules(double scale, nlohmann::json kind,
		const std::vector<RoadRefuge> &refuges, const Roads &roads)
{
	const double s = std::clamp(scale, 0.05, 3.0);
	const auto speed = [s](double metres_per_second) {
		return metres_per_second * s / 20.0;
	};
	const auto said = [](Refuge refuge) -> const char * {
		switch (refuge) {
		case Refuge::Station:
			return "Brought to the police station";
		case Refuge::TownHall:
			return "Brought to the town hall";
		case Refuge::Spawn:
			return "Back at spawn";
		}
		return "The police took the car";
	};
	nlohmann::json lengths = nlohmann::json::array();
	for (const auto length : roads.len)
		lengths.push_back(length);
	nlohmann::json reverse = nlohmann::json::array();
	for (const auto lane : roads.rev)
		reverse.push_back(lane ? static_cast<std::int64_t>(*lane) : -1);
	nlohmann::json incoming = nlohmann::json::array();
	for (const auto &pre : roads.pre) {
		incoming.push_back(pre.size());
		for (const auto lane : pre)
			incoming.push_back(lane);
	}
	nlohmann::json refuge_json = nlohmann::json::array();
	for (const auto &[position, refuge] : refuges)
		refuge_json.push_back({position[0], position[1], position[2], said(refuge)});
	nlohmann::json stars = nlohmann::json::array();
	for (const auto star : STARS)
		stars.push_back(star);
	nlohmann::json speeding = nlohmann::json::array(
			{nlohmann::json::array({65, 1}), nlohmann::json::array({85, 2})});

	return {{"kind", std::move(kind)},
			{"heat",
					{{"steal", HEAT_STEAL}, {"crash", HEAT_CRASH},
							{"ram", HEAT_RAM_POLICE}, {"near_miss", HEAT_NEAR_MISS},
							{"max", HEAT_MAX}, {"stars", std::move(stars)},
							{"speeding", std::move(speeding)}, {"lost_after", LOST_AFTER},
							{"cool_down", COOL_DOWN}, {"grace", GRACE}}},
			{"near_miss", speed(4.0)}, {"seen", SEEN}, {"units", UNITS},
			{"units_all", UNITS_ALL}, {"spawn", {SPAWN_NEAR, SPAWN_FAR, SPAWN_HIDDEN}},
			{"give_up", GIVE_UP}, {"hunt", HUNT},
			{"speeds", {{"top", speed(TOP_MPS)}, {"bend", speed(BEND_MPS)},
							   {"corner", speed(CORNER_MPS)}, {"close", speed(CLOSE_MPS)},
							   {"near", speed(NEAR_MPS)}, {"creep", speed(CREEP_MPS)},
							   {"patrol", speed(PATROL_MPS)},
							   {"start", speed(NEW_UNIT_MPS)}}},
			{"look", {LOOK_BLOCKS, LOOK_PER_MPS * 20.0 / s}},
			{"wheel_rate", static_cast<double>(WHEEL_RATE) / 100.0},
			{"speed_band", speed(SPEED_BAND_MPS)},
			{"bust", {BUST_CLOSE, BUST_FAR, BUST_POINTS}},
			{"bust_speed", speed(BUST_MPS)},
			{"pull_over", {{"far", PULL_OVER}, {"ticks", PULL_OVER_TICKS},
								  {"min", speed(PULL_OVER_MPS)},
								  {"brake", speed(PULL_OVER_BRAKE) / 20.0},
								  {"angle", PULL_OVER_ANGLE}, {"rate", PULL_OVER_RATE},
								  {"ahead", 3.0}}},
			{"arrived", ARRIVED}, {"hold", HOLD_AFTER_STUCK},
			{"roads_after_stuck", ROADS_AFTER_STUCK}, {"brake", speed(6.0) / 20.0},
			{"way", {{"reach", WAY_REACH}, {"seconds", WAY_SECONDS}, {"moved", WAY_MOVED},
							{"spawn_road", 160}, {"turn", TURN_ROUND},
							{"turn_seconds", TURN_ROUND_SECONDS},
							{"len", std::move(lengths)}, {"rev", std::move(reverse)},
							{"pre", std::move(incoming)}}},
			{"stuck", {STUCK_TICKS, BACK_OUT_TICKS, GIVE_UP_STUCK, BLOCKED_TICKS}},
			{"patrol_seconds", PATROL_SECONDS}, {"no_progress", NO_PROGRESS_SECONDS},
			{"near_miss_ticks", NEAR_MISS_TICKS}, {"siren_ticks", SIREN_TICKS},
			{"refuges", std::move(refuge_json)}};
}

} // namespace arnis::element_processing::fm_police
