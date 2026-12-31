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
			   "title @s subtitle {\"text\":\"The police took the car\",\"color\":\"gray\"}\n";

	constexpr std::int32_t RINGS[]{64, 128, 256, 512, 1024, 2048, 4096, 30'000'000};
	const auto reason = [](Refuge refuge) -> const char * {
		switch (refuge) {
		case Refuge::Station:
			return "Brought to the police station";
		case Refuge::TownHall:
			return "Brought to the town hall";
		case Refuge::Spawn:
			return "Let go with a warning";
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
			"execute unless entity @e[type=marker,tag=arnis.police,distance=.." +
					std::to_string(BUST_FAR) +
					"] run return run scoreboard players set @s arnis.bust 0\n"
					"scoreboard players set #ms arnis.car 0\n"
					"execute if entity @s[tag=arnis.driving] run function arnis:cars/police/my_speed\n"
					"execute if score #ms arnis.car > #w_bust arnis.car run return run scoreboard players set @s arnis.bust 0\n"
					"execute unless entity @s[tag=arnis.driving] if score #foot arnis.car > #w_bust_foot arnis.car run return run scoreboard players set @s arnis.bust 0\n"
					"scoreboard players add @s arnis.bust 1\n"
					"execute if entity @e[type=marker,tag=arnis.police,distance=.." +
					std::to_string(BUST_CLOSE) +
					"] run scoreboard players add @s arnis.bust 1\n"
					"execute if score @s arnis.bust matches " +
					std::to_string(BUST_POINTS) +
					".. run return run function arnis:cars/police/busted\n"
					"playsound minecraft:block.note_block.bass player @s ~ ~ ~ 0.9 0.6\n");
	out.emplace_back("busted",
			"# Caught: the car is taken, and the player is brought away.\n"
			"title @s times 5 50 15\n"
			"title @s title {\"text\":\"BUSTED\",\"color\":\"red\",\"bold\":true}\n"
			"playsound minecraft:block.iron_door.close player @s ~ ~ ~ 1 0.8\n"
			"effect give @s minecraft:blindness 2 0 true\n"
			"scoreboard players operation #id arnis.car = @s arnis.car\n"
			"ride @s dismount\n"
			"execute if entity @s[tag=arnis.driving] as @e[type=marker,tag=arnis.car.driven,tag=!arnis.police,distance=..14] if score @s arnis.car = #id arnis.car at @s run function arnis:cars/despawn\n"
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
# It has a while to find the player before they count as out of sight.
scoreboard players set @a[tag=arnis.pwant] arnis.lost 0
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
			return "Let go with a warning";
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
