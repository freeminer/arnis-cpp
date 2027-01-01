#include "fm_driving.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <sstream>
#include <string_view>

namespace arnis::element_processing::fm_driving
{
namespace
{
constexpr double TOP_MPS = 27.0;
constexpr double REVERSE_MPS = 6.0;
constexpr double GAS = 4.0;
constexpr double BRAKE = 8.0;
constexpr double REVERSE_GAS = 2.5;
constexpr double HANDBRAKE = 9.0;
constexpr double ROLLING = 0.3;
constexpr double AIR_AT_TOP = 0.7;
constexpr double GRIP = 8.0;
constexpr double CAR_GRIP = 10.0;
constexpr double RACE_TOP_MPS = 42.0;
constexpr double RACE_GAS = 9.0;
constexpr double RACE_BRAKE = 15.0;
constexpr double RACE_GRIP = 18.0;
constexpr int STEER_RATE = 16;
constexpr int STEER_BACK = 24;
constexpr double SLIDE_MPS = 4.0;
constexpr double KNOCK_MPS = 2.0;
constexpr int SWEEP_FROM = 4000;
constexpr int SWEEP_STEP = 7000;
constexpr int CLIMB = 250;
constexpr int GRAVITY = 80;
constexpr int HINT_SECONDS = 5;
constexpr int TOW_AFTER = 120;
constexpr int TOW_NEAR = 32;
constexpr double SPEED_UNIT = 10'000.0;
constexpr double CDEG = 18'000.0 / std::numbers::pi;
constexpr double PROBE_ALONG = 0.9;
constexpr double PROBE_ACROSS = 0.75;

std::int64_t speed(double mps, double scale)
{
	return static_cast<std::int64_t>(std::llround(mps * scale / 20.0 * SPEED_UNIT));
}

std::int64_t accel(double mps2, double scale)
{
	return std::max<std::int64_t>(1,
			static_cast<std::int64_t>(std::llround(mps2 * scale / 400.0 * SPEED_UNIT)));
}

std::string decimal(double value, int precision = 2)
{
	std::ostringstream out;
	out.setf(std::ios::fixed);
	out.precision(precision);
	out << value;
	return out.str();
}

std::string geometry(const Body &body, double size)
{
	const double axle = 0.3 * body.length * size;
	return "{l:" + decimal(body.length * 0.5 * size * PROBE_ALONG, 3) +
		   "d,w:" + decimal(body.width * 0.5 * size * PROBE_ACROSS, 3) +
		   "d,a:" + decimal(axle, 3) +
		   "d,b:" + std::to_string(static_cast<int>(std::llround(2.0 * axle * 1000.0))) +
		   ",t:" +
		   std::to_string(static_cast<int>(std::llround(CDEG / body.radius / size))) +
		   "}";
}

void add(std::vector<std::pair<std::string, std::string>> &out, std::string_view name,
		std::string text)
{
	out.emplace_back(
			"data/arnis/function/cars/wheel/" + std::string(name) + ".mcfunction",
			std::move(text));
}

} // namespace

std::vector<std::pair<std::string, std::string>> pack_files(
		const std::vector<Body> &kinds, double size, double scale, bool police)
{
	std::vector<std::pair<std::string, std::string>> out;
	if (kinds.empty())
		return out;
	scale = std::clamp(scale, 0.05, 3.0);
	const auto top = speed(TOP_MPS, scale);
	const auto gas = accel(GAS, scale);
	std::ostringstream load;
	load << "# A driven car's speed, steering, fall, speedometer and hint timers.\n"
		 << "scoreboard objectives add arnis.wv dummy\n"
		 << "scoreboard objectives add arnis.ws dummy\n"
		 << "scoreboard objectives add arnis.wy dummy\n"
		 << "scoreboard objectives add arnis.wh dummy\n"
		 << "scoreboard objectives add arnis.wt dummy\n"
		 << "scoreboard players set #wheel_t arnis 0\n"
		 << "scoreboard players set #w_top arnis.car " << top << '\n'
		 << "scoreboard players set #w_rev arnis.car " << -speed(REVERSE_MPS, scale)
		 << '\n'
		 << "scoreboard players set #w_gas arnis.car " << gas << '\n'
		 << "scoreboard players set #w_gas_min arnis.car "
		 << std::max<std::int64_t>(1, gas / 10) << '\n'
		 << "scoreboard players set #w_brake arnis.car " << accel(BRAKE, scale) << '\n'
		 << "scoreboard players set #w_rgas arnis.car " << accel(REVERSE_GAS, scale)
		 << '\n'
		 << "scoreboard players set #w_hand arnis.car " << accel(HANDBRAKE, scale) << '\n'
		 << "scoreboard players set #w_roll arnis.car " << accel(ROLLING, scale) << '\n'
		 << "scoreboard players set #w_air arnis.car "
		 << std::max<std::int64_t>(1, top * top / accel(AIR_AT_TOP, scale)) << '\n'
		 << "scoreboard players set #w_grip arnis.car "
		 << static_cast<std::int64_t>(
					std::llround(GRIP * scale / 400.0 * SPEED_UNIT * CDEG))
		 << '\n'
		 << "scoreboard players set #w_car_grip arnis.car "
		 << static_cast<std::int64_t>(
					std::llround(CAR_GRIP * scale / 400.0 * SPEED_UNIT * CDEG))
		 << '\n'
		 << "scoreboard players set #w_race_top arnis.car " << speed(RACE_TOP_MPS, scale)
		 << '\n'
		 << "scoreboard players set #w_race_gas arnis.car " << accel(RACE_GAS, scale)
		 << '\n'
		 << "scoreboard players set #w_race_gas_min arnis.car "
		 << std::max<std::int64_t>(1, accel(RACE_GAS, scale) / 10) << '\n'
		 << "scoreboard players set #w_race_brake arnis.car " << accel(RACE_BRAKE, scale)
		 << '\n'
		 << "scoreboard players set #w_race_grip arnis.car "
		 << static_cast<std::int64_t>(
					std::llround(RACE_GRIP * scale / 400.0 * SPEED_UNIT * CDEG))
		 << '\n'
		 << "scoreboard players set #w_slide arnis.car " << speed(SLIDE_MPS, scale)
		 << '\n'
		 << "scoreboard players set #w_knock arnis.car " << speed(KNOCK_MPS, scale)
		 << '\n'
		 << "scoreboard players set #w_sweep arnis.car " << SWEEP_FROM << '\n'
		 << "scoreboard players set #w_climb arnis.car " << CLIMB << '\n'
		 << "scoreboard players set #w_g arnis.car " << GRAVITY << '\n'
		 << "scoreboard players set #w_kmh arnis.car "
		 << static_cast<std::int64_t>(std::llround(3.6 * 20.0 / scale * 1000.0)) << '\n'
		 << "scoreboard players set #zero arnis.car 0\n"
		 << "scoreboard players set #neg1 arnis.car -1\n"
		 << "scoreboard players set #3 arnis.car 3\n"
		 << "scoreboard players set #10 arnis.car 10\n"
		 << "scoreboard players set #17 arnis.car 17\n"
		 << "scoreboard players set #100 arnis.car 100\n"
		 << "scoreboard players set #5730 arnis.car 5730\n"
		 << "scoreboard players set #10000 arnis.car 10000\n"
		 << "scoreboard players set #1e7 arnis.car 10000000\n";
	if (police)
		load << "function arnis:cars/police/load\n";
	add(out, "load", load.str());

	std::string tick =
			"# Who sits in a car, which a driven car does not stop for, kept to the tick.\n"
			"execute as @a[tag=arnis.riding] run function arnis:cars/wheel/riding\n"
			"# A rider who presses W or S takes the wheel of the car they sit in.\n"
			"execute as @a[tag=arnis.riding,tag=!arnis.driving,predicate=arnis:wheel/forward] on vehicle if entity @s[type=block_display,tag=arnis.car.seat] run function arnis:cars/wheel/take\n"
			"execute as @a[tag=arnis.riding,tag=!arnis.driving,predicate=arnis:wheel/backward] on vehicle if entity @s[type=block_display,tag=arnis.car.seat] run function arnis:cars/wheel/take\n"
			"tag @a[tag=arnis.driving] remove arnis.driving\n"
			"execute as @e[type=marker,tag=arnis.car.driven] at @s run function arnis:cars/wheel/drive\n"
			"execute as @a[tag=arnis.riding,tag=!arnis.wheel_hint] run function arnis:cars/wheel/hint\n"
			"tag @a[tag=arnis.wheel_hint,tag=!arnis.riding] remove arnis.wheel_hint\n"
			"scoreboard players add #wheel_t arnis 1\n"
			"execute if score #wheel_t arnis matches 20.. run function arnis:cars/wheel/second\n";
	if (police)
		tick += "function arnis:cars/police/tick\n";
	add(out, "tick", std::move(tick));

	add(out, "riding",
			"tag @s remove arnis.riding\n"
			"execute on vehicle if entity @s[type=block_display,tag=arnis.car.seat] on passengers run tag @s add arnis.riding\n");
	add(out, "hint",
			"tag @s add arnis.wheel_hint\n"
			"execute on vehicle if entity @s[type=block_display,tag=arnis.car.seat] on passengers run title @s actionbar [{\"keybind\":\"key.forward\",\"color\":\"white\"},{\"text\":\" Drive   \",\"color\":\"gray\"},{\"keybind\":\"key.togglePerspective\",\"color\":\"white\"},{\"text\":\" View   \",\"color\":\"gray\"},{\"keybind\":\"key.sneak\",\"color\":\"white\"},{\"text\":\" Exit\",\"color\":\"gray\"}]\n");
	add(out, "take",
			"# Run as the seat: its car leaves the traffic, if nobody drives it yet.\n"
			"scoreboard players operation #id arnis.car = @s arnis.car\n"
			"execute at @s as @e[type=marker,tag=arnis.car,tag=!arnis.car.driven,distance=..14] if score @s arnis.car = #id arnis.car at @s run function arnis:cars/wheel/start\n");

	const auto default_geometry = geometry(kinds.front(), size);
	std::string start =
			"tag @s add arnis.car.driven\n"
			"tag @s remove arnis.car.parked\n"
			"tag @s remove arnis.car.home\n"
			"tag @s remove arnis.car.gate\n"
			"tag @s remove arnis.car.held\n"
			"tag @s remove arnis.car.cross\n"
			"tag @s remove arnis.car.still\n"
			"execute store result score @s arnis.wv run data get entity @s data.c 5\n"
			"execute unless entity @s[tag=arnis.car.race] run scoreboard players operation @s arnis.wv < #w_top arnis.car\n"
			"execute if entity @s[tag=arnis.car.race] run scoreboard players operation @s arnis.wv < #w_race_top arnis.car\n"
			"scoreboard players set @s arnis.ws 0\n"
			"scoreboard players set @s arnis.wy 0\n"
			"scoreboard players set @s arnis.wh 0\n"
			"scoreboard players set @s arnis.wt " +
			std::to_string(HINT_SECONDS * 20) +
			"\n"
			"data modify storage arnis:wheel g set value " +
			default_geometry +
			"\n"
			"execute as @e[type=interaction,tag=arnis.car.part,distance=..1.1] if score @s arnis.car = #id arnis.car run function arnis:cars/wheel/kind\n"
			"data modify entity @s data.wg set from storage arnis:wheel g\n"
			"execute as @e[type=!interaction,tag=arnis.car.part,distance=..14] if score @s arnis.car = #id arnis.car run data merge entity @s {teleport_duration:1}\n";
	add(out, "start", std::move(start));

	std::ostringstream kind;
	kind << "# Run as the car's box, which knows its kind.\n";
	for (const auto &body : kinds) {
		kind << "execute if entity @s[tag=arnis.k_" << body.name
			 << "] run data modify storage arnis:wheel g set value "
			 << geometry(body, size) << '\n';
		if (size != 1.0)
			kind << "execute if entity @s[tag=arnis.k_park_" << body.name
				 << "] run data modify storage arnis:wheel g set value "
				 << geometry(body, 1.0) << '\n';
	}
	add(out, "kind", kind.str());

	std::ostringstream keys;
	keys << "# Run as the driver: what they hold down this tick.\n"
		 << "scoreboard players set #rider arnis.car 1\n"
		 << "tag @s add arnis.at_wheel\n"
		 << "scoreboard players operation @s arnis.car = #id arnis.car\n";
	for (const auto &[input, score] :
			{std::pair{"forward", "kf"}, std::pair{"backward", "kb"},
					std::pair{"left", "kl"}, std::pair{"right", "kr"},
					std::pair{"jump", "kj"}, std::pair{"sprint", "kh"}})
		keys << "execute if predicate arnis:wheel/" << input
			 << " run scoreboard players set #" << score << " arnis.car 1\n";
	add(out, "keys", keys.str());
	add(out, "pedals",
			"scoreboard players operation #was arnis.car = #v arnis.car\n"
			"execute if score #kf arnis.car matches 1 if score #kb arnis.car matches 0 run function arnis:cars/wheel/gas\n"
			"execute if score #kb arnis.car matches 1 if score #kf arnis.car matches 0 run function arnis:cars/wheel/back\n"
			"execute if score #kf arnis.car = #kb arnis.car run function arnis:cars/wheel/coast\n"
			"execute if score #kj arnis.car matches 1 run function arnis:cars/wheel/handbrake\n");
	const auto gas_function = [](std::string_view prefix, std::string_view limit) {
		return std::string("# Rolling back, W brakes first.\n") +
			   "scoreboard players operation #d arnis.car = #" + std::string(prefix) +
			   "_brake arnis.car\n"
			   "execute if score #v arnis.car matches ..-1 run return run function arnis:cars/wheel/slow\n"
			   "scoreboard players operation #a arnis.car = #" +
			   std::string(limit) +
			   " arnis.car\n"
			   "scoreboard players operation #a arnis.car -= #v arnis.car\n"
			   "scoreboard players operation #a arnis.car *= #" +
			   std::string(prefix) +
			   "_gas arnis.car\n"
			   "scoreboard players operation #a arnis.car /= #" +
			   std::string(limit) +
			   " arnis.car\n"
			   "scoreboard players operation #a arnis.car > #" +
			   std::string(prefix) +
			   "_gas_min arnis.car\n"
			   "scoreboard players operation #v arnis.car += #a arnis.car\n"
			   "scoreboard players operation #v arnis.car < #" +
			   std::string(limit) + " arnis.car\n";
	};
	std::string gas_dispatch =
			"execute if entity @s[tag=arnis.car.race] run return run function arnis:cars/wheel/race_gas\n";
	if (police)
		gas_dispatch +=
				"execute if entity @s[tag=arnis.police] run return run function arnis:cars/wheel/police_gas\n";
	gas_dispatch += gas_function("w", "w_top");
	add(out, "gas", std::move(gas_dispatch));
	add(out, "race_gas", gas_function("w_race", "w_race_top"));
	if (police)
		add(out, "police_gas", gas_function("w", "w_ptop"));
	add(out, "back",
			"# Going forward, S brakes first. Standing, it reverses, slowly.\n"
			"scoreboard players operation #d arnis.car = #w_brake arnis.car\n"
			"execute if entity @s[tag=arnis.car.race] run scoreboard players operation #d arnis.car = #w_race_brake arnis.car\n"
			"execute if score #v arnis.car matches 1.. run return run function arnis:cars/wheel/slow\n"
			"scoreboard players operation #v arnis.car -= #w_rgas arnis.car\n"
			"scoreboard players operation #v arnis.car > #w_rev arnis.car\n");
	add(out, "coast",
			"# Tyres and air slow the car; air resistance rises with speed.\n"
			"scoreboard players operation #d arnis.car = #v arnis.car\n"
			"execute if score #v arnis.car matches 46341.. run scoreboard players operation #d arnis.car /= #2 arnis\n"
			"scoreboard players operation #d arnis.car *= #v arnis.car\n"
			"scoreboard players operation #d arnis.car /= #w_air arnis.car\n"
			"execute if score #v arnis.car matches 46341.. run scoreboard players operation #d arnis.car *= #2 arnis\n"
			"scoreboard players operation #d arnis.car += #w_roll arnis.car\n"
			"function arnis:cars/wheel/slow\n");
	add(out, "handbrake",
			"scoreboard players operation #d arnis.car = #w_hand arnis.car\n"
			"execute if entity @s[tag=arnis.car.race] run scoreboard players operation #d arnis.car = #w_race_brake arnis.car\n"
			"function arnis:cars/wheel/slow\n");
	add(out, "slow",
			"execute if score #v arnis.car matches 1.. run return run function arnis:cars/wheel/slow_ahead\n"
			"execute if score #v arnis.car matches ..-1 run function arnis:cars/wheel/slow_back\n");
	add(out, "slow_ahead",
			"scoreboard players operation #v arnis.car -= #d arnis.car\n"
			"scoreboard players operation #v arnis.car > #zero arnis.car\n");
	add(out, "slow_back",
			"scoreboard players operation #v arnis.car += #d arnis.car\n"
			"scoreboard players operation #v arnis.car < #zero arnis.car\n");
	std::ostringstream steer;
	steer << "# Unwind towards centre, then apply this tick's input.\n"
		  << "execute if score #kl arnis.car >= #kr arnis.car if score #s arnis.car matches 1.."
		  << STEER_BACK << " run scoreboard players set #s arnis.car 0\n"
		  << "execute if score #kl arnis.car >= #kr arnis.car if score #s arnis.car matches 1.. run scoreboard players remove #s arnis.car "
		  << STEER_BACK << '\n'
		  << "execute if score #kr arnis.car >= #kl arnis.car if score #s arnis.car matches -"
		  << STEER_BACK << "..-1 run scoreboard players set #s arnis.car 0\n"
		  << "execute if score #kr arnis.car >= #kl arnis.car if score #s arnis.car matches ..-1 run scoreboard players add #s arnis.car "
		  << STEER_BACK << '\n'
		  << "execute if score #kl arnis.car > #kr arnis.car run scoreboard players remove #s arnis.car "
		  << STEER_RATE << '\n'
		  << "execute if score #kr arnis.car > #kl arnis.car run scoreboard players add #s arnis.car "
		  << STEER_RATE << '\n'
		  << "execute if score #s arnis.car matches 101.. run scoreboard players set #s arnis.car 100\n"
		  << "execute if score #s arnis.car matches ..-101 run scoreboard players set #s arnis.car -100\n";
	add(out, "steer", steer.str());
	add(out, "turn",
			"# Turn at the lower of the steering circle and the tyre grip.\n"
			"execute store result score #yaw_was arnis.car run data get entity @s Rotation[0] 10000\n"
			"scoreboard players add #yaw_was arnis.car 50\n"
			"scoreboard players operation #yaw_was arnis.car /= #100 arnis.car\n"
			"scoreboard players operation #av arnis.car = #v arnis.car\n"
			"execute if score #av arnis.car matches ..-1 run scoreboard players operation #av arnis.car *= #neg1 arnis.car\n"
			"scoreboard players set #dyaw arnis.car 0\n"
			"execute if score #av arnis.car matches 0 run return 0\n"
			"execute if score #s arnis.car matches 0 run return 0\n"
			"execute store result score #t arnis.car run data get entity @s data.wg.t\n"
			"scoreboard players operation #t arnis.car *= #av arnis.car\n"
			"scoreboard players operation #t arnis.car /= #10000 arnis.car\n"
			"scoreboard players operation #g arnis.car = #w_grip arnis.car\n"
			"execute if entity @s[tag=!arnis.car.long,tag=!arnis.police] run scoreboard players operation #g arnis.car = #w_car_grip arnis.car\n"
			"execute if entity @s[tag=arnis.car.race] run scoreboard players operation #g arnis.car = #w_race_grip arnis.car\n"
			"scoreboard players operation #g arnis.car /= #av arnis.car\n"
			"scoreboard players operation #t arnis.car < #g arnis.car\n"
			"scoreboard players operation #t arnis.car *= #s arnis.car\n"
			"execute if score #s arnis.car matches ..-1 run scoreboard players operation #t arnis.car *= #neg1 arnis.car\n"
			"scoreboard players add #t arnis.car 50\n"
			"scoreboard players operation #t arnis.car /= #100 arnis.car\n"
			"execute if score #kj arnis.car matches 1 if score #av arnis.car >= #w_slide arnis.car run scoreboard players operation #t arnis.car *= #17 arnis.car\n"
			"execute if score #kj arnis.car matches 1 if score #av arnis.car >= #w_slide arnis.car run scoreboard players operation #t arnis.car /= #10 arnis.car\n"
			"execute if score #s arnis.car matches ..-1 run scoreboard players operation #t arnis.car *= #neg1 arnis.car\n"
			"execute if score #v arnis.car matches ..-1 run scoreboard players operation #t arnis.car *= #neg1 arnis.car\n"
			"scoreboard players operation #dyaw arnis.car = #t arnis.car\n"
			"scoreboard players operation #yaw arnis.car = #yaw_was arnis.car\n"
			"scoreboard players operation #yaw arnis.car += #dyaw arnis.car\n"
			"execute if score #yaw arnis.car matches 18000.. run scoreboard players remove #yaw arnis.car 36000\n"
			"execute if score #yaw arnis.car matches ..-18001 run scoreboard players add #yaw arnis.car 36000\n"
			"execute store result entity @s Rotation[0] float 0.01 run scoreboard players get #yaw arnis.car\n");
	add(out, "go",
			"scoreboard players set #hit arnis.car 0\n"
			"scoreboard players set #walk arnis.car 0\n"
			"execute store result storage arnis:wheel m.d double 0.0001 run scoreboard players get #v arnis.car\n"
			"execute store result storage arnis:wheel m.h double 0.00005 run scoreboard players get #v arnis.car\n"
			"data modify storage arnis:wheel m merge from entity @s data.wg\n"
			"execute store result score #half_width arnis.car run data get storage arnis:wheel m.w 10000\n"
			"execute store result score #y arnis.car run data get entity @s Pos[1] 1000\n"
			"scoreboard players operation #y0 arnis.car = #y arnis.car\n"
			"scoreboard players operation #y0 arnis.car /= #1000 arnis\n"
			"scoreboard players operation #y0 arnis.car *= #1000 arnis\n"
			"execute if block ~ ~0.5 ~ minecraft:water run scoreboard players operation #v arnis.car *= #8 arnis\n"
			"execute if block ~ ~0.5 ~ minecraft:water run scoreboard players operation #v arnis.car /= #10 arnis.car\n"
			"function arnis:cars/wheel/move with storage arnis:wheel m\n");
	add(out, "move",
			"$execute rotated as @s rotated ~ 0 positioned ^ ^ ^$(d) run function arnis:cars/wheel/probe with storage arnis:wheel m\n"
			"$execute if score #hit arnis.car matches 0 if score #av arnis.car >= #w_sweep arnis.car rotated as @s rotated ~ 0 positioned ^ ^ ^$(h) run function arnis:cars/wheel/sweep\n"
			"execute if score #hit arnis.car matches 1.. run function arnis:cars/wheel/crash\n"
			"execute as @e[type=!marker,tag=arnis.car.part,tag=!arnis.car.seat,distance=..1.1] if score @s arnis.car = #id arnis.car run tag @s add arnis.car.go\n"
			"$execute if score #hit arnis.car matches 0 rotated as @s rotated ~ 0 run tp @s ^ ^ ^$(d)\n"
			"function arnis:cars/wheel/height\n"
			"function arnis:cars/wheel/carry\n");
	std::string sweep = "function arnis:cars/wheel/ends with storage arnis:wheel m\n";
	for (int pair = 1; pair <= 4; ++pair) {
		const int offset = pair * SWEEP_STEP;
		sweep += "execute if score #av arnis.car matches .." +
				 std::to_string(2 * offset) + " run return 0\n";
		for (const int side : {-offset, offset})
			sweep += "execute if score #hit arnis.car matches 0 positioned ^ ^ ^" +
					 decimal(static_cast<double>(side) / SPEED_UNIT) +
					 " run function arnis:cars/wheel/ends with storage arnis:wheel m\n";
	}
	add(out, "sweep", std::move(sweep));
	add(out, "probe",
			"function arnis:cars/wheel/axles with storage arnis:wheel m\n"
			"execute if score #v arnis.car matches 0.. if score #sf arnis.car matches 2147483647 run scoreboard players set #hit arnis.car 1\n"
			"execute if score #v arnis.car matches ..-1 if score #sr arnis.car matches 2147483647 run scoreboard players set #hit arnis.car 1\n"
			"function arnis:cars/wheel/rest\n"
			"function arnis:cars/wheel/ends with storage arnis:wheel m\n");
	add(out, "axles",
			"$execute positioned ^ ^ ^$(a) run function arnis:cars/wheel/column\n"
			"scoreboard players operation #sf arnis.car = #g arnis.car\n"
			"$execute positioned ^ ^ ^-$(a) run function arnis:cars/wheel/column\n"
			"scoreboard players operation #sr arnis.car = #g arnis.car\n");
	add(out, "rest",
			"execute if score #sf arnis.car matches 2147483647 run scoreboard players operation #sf arnis.car = #sr arnis.car\n"
			"execute if score #sr arnis.car matches 2147483647 run scoreboard players operation #sr arnis.car = #sf arnis.car\n"
			"execute if score #sf arnis.car matches 2147483647 run scoreboard players operation #sf arnis.car = #y arnis.car\n"
			"execute if score #sr arnis.car matches 2147483647 run scoreboard players operation #sr arnis.car = #y arnis.car\n");
	add(out, "ends",
			"$execute if score #v arnis.car matches 1.. positioned ^ ^ ^$(l) run function arnis:cars/wheel/edge with storage arnis:wheel m\n"
			"$execute if score #v arnis.car matches ..-1 positioned ^ ^ ^-$(l) run function arnis:cars/wheel/edge with storage arnis:wheel m\n");
	std::string edge =
			"function arnis:cars/wheel/corner\n"
			"$execute positioned ^$(w) ^ ^ run function arnis:cars/wheel/corner\n"
			"$execute positioned ^-$(w) ^ ^ run function arnis:cars/wheel/corner\n";
	double widest = 0.0;
	for (const auto &body : kinds)
		widest = std::max(widest, body.width * 0.5 * std::max(size, 1.0) * PROBE_ACROSS);
	for (int offset = SWEEP_STEP; static_cast<double>(offset) < widest * SPEED_UNIT;
			offset += SWEEP_STEP) {
		edge += "execute if score #half_width arnis.car matches .." +
				std::to_string(offset) + " run return 0\n";
		const auto d = decimal(static_cast<double>(offset) / SPEED_UNIT);
		edge += "execute if score #hit arnis.car matches 0 positioned ^-" + d +
				" ^ ^ run function arnis:cars/wheel/obstacle\n";
		edge += "execute if score #hit arnis.car matches 0 positioned ^" + d +
				" ^ ^ run function arnis:cars/wheel/obstacle\n";
	}
	add(out, "edge", std::move(edge));
	const std::string obstacle =
			"function arnis:cars/wheel/column\n"
			"execute if score #g arnis.car matches 2147483647 run scoreboard players set #hit arnis.car 1\n";
	add(out, "obstacle", obstacle);
	add(out, "corner",
			obstacle +
					"execute if score #hit arnis.car matches 0 run function arnis:cars/wheel/ahead\n");
	auto body_reach = [](const std::vector<std::pair<double, double>> &circles) {
		double max = 0.0;
		for (const auto &[along, radius] : circles)
			max = std::max(max, std::abs(along));
		return max + circles.front().second + 0.1;
	};
	const std::vector<std::pair<double, double>> body_circles{
			{-1.8, 1.0}, {-0.9, 1.0}, {0.0, 1.0}, {0.9, 1.0}, {1.8, 1.0}};
	const std::vector<std::pair<double, double>> long_circles{{-3.6, 1.3}, {-2.4, 1.3},
			{-1.2, 1.3}, {0.0, 1.3}, {1.2, 1.3}, {2.4, 1.3}, {3.6, 1.3}};
	const double car_reach = body_reach(body_circles) * std::max(size, 1.0);
	const double any_reach = std::max(body_reach(long_circles) * size, car_reach);
	std::ostringstream ahead;
	ahead << "scoreboard players set #cn arnis.car 0\n"
		  << "execute if entity @e[type=marker,tag=arnis.car,tag=!arnis.car.me,distance=.."
		  << decimal(any_reach) << "] run scoreboard players set #cn arnis.car 1\n"
		  << "execute if entity @e[type=item_display,tag=arnis.parked,distance=.."
		  << decimal(car_reach) << "] run scoreboard players set #cn arnis.car 1\n"
		  << "execute if score #cn arnis.car matches 1 run function arnis:cars/wheel/cars\n"
		  << "execute if entity @e[type=interaction,tag=arnis.tp,distance=.."
		  << decimal(1.6 * size) << "] run scoreboard players set #hit arnis.car 1\n"
		  << "execute if score #hit arnis.car matches 0 if entity @s[tag=arnis.police] if entity @e[tag=arnis.walker,distance=.."
		  << decimal(0.8 * size) << "] run scoreboard players set #hit arnis.car 2\n"
		  << "execute unless entity @s[tag=arnis.police] if entity @e[tag=arnis.walker,distance=.."
		  << decimal(0.8 * size) << "] run scoreboard players set #walk arnis.car 1\n"
		  << "execute if score #hit arnis.car matches 0 if entity @a[gamemode=!spectator,tag=!arnis.riding,distance=.."
		  << decimal(0.8 * size) << "] run scoreboard players set #hit arnis.car 2\n";
	add(out, "ahead", ahead.str());
	std::ostringstream cars;
	cars << "tp @s ~ ~ ~\n"
		 << "execute as @e[type=marker,tag=arnis.car,tag=!arnis.car.long,tag=!arnis.car.me,distance=.."
		 << decimal(car_reach)
		 << "] at @s rotated as @s rotated ~ 0 run function arnis:cars/wheel/body\n"
		 << "execute as @e[type=marker,tag=arnis.car.long,tag=!arnis.car.me,distance=.."
		 << decimal(body_reach(long_circles))
		 << "] at @s rotated as @s rotated ~ 0 run function arnis:cars/wheel/body_long\n"
		 << "execute as @e[type=item_display,tag=arnis.parked,distance=.."
		 << decimal(car_reach)
		 << "] at @s rotated as @s rotated ~ 0 run function arnis:cars/wheel/body\n";
	add(out, "cars", cars.str());
	std::ostringstream body;
	if (size != 1.0) {
		body << "execute if entity @s[tag=arnis.car.full] run return run function arnis:cars/wheel/body_full\n";
		std::ostringstream full;
		for (const auto &[along, radius] : body_circles)
			full << "execute positioned ^ ^ ^" << decimal(along)
				 << " if entity @e[type=marker,tag=arnis.car.me,distance=.."
				 << decimal(radius) << "] run scoreboard players set #hit arnis.car 1\n";
		add(out, "body_full", full.str());
	}
	const auto emit_circles = [](const auto &circles, double model_size) {
		std::ostringstream text;
		for (const auto &[along, radius] : circles)
			text << "execute positioned ^ ^ ^" << decimal(along * model_size)
				 << " if entity @e[type=marker,tag=arnis.car.me,distance=.."
				 << decimal(radius * model_size)
				 << "] run scoreboard players set #hit arnis.car 1\n";
		return text.str();
	};
	body << emit_circles(body_circles, size);
	add(out, "body", body.str());
	add(out, "body_long", emit_circles(long_circles, size));
	add(out, "column",
			"scoreboard players set #g arnis.car 2147483647\n"
			"execute unless loaded ~ ~ ~ run return 0\n"
			"execute align y run function arnis:cars/wheel/layers\n");
	add(out, "layers",
			"execute if block ~ ~1 ~ #arnis:car_wall run return 0\n"
			"execute unless block ~ ~1 ~ #arnis:car_pass run return 0\n"
			"execute if block ~ ~ ~ #arnis:car_wall run return 0\n"
			"scoreboard players operation #g arnis.car = #y0 arnis.car\n"
			"execute if block ~ ~ ~ #minecraft:slabs[type=bottom] run return run scoreboard players add #g arnis.car 500\n"
			"execute unless block ~ ~ ~ #arnis:car_pass run return run scoreboard players add #g arnis.car 1000\n"
			"execute if block ~ ~-1 ~ #minecraft:slabs[type=bottom] run return run scoreboard players remove #g arnis.car 500\n"
			"execute unless block ~ ~-1 ~ #arnis:car_pass run return 0\n"
			"execute if block ~ ~-2 ~ #minecraft:slabs[type=bottom] run return run scoreboard players remove #g arnis.car 1500\n"
			"execute unless block ~ ~-2 ~ #arnis:car_pass run return run scoreboard players remove #g arnis.car 1000\n"
			"execute if block ~ ~-3 ~ #minecraft:slabs[type=bottom] run return run scoreboard players remove #g arnis.car 2500\n"
			"execute unless block ~ ~-3 ~ #arnis:car_pass run return run scoreboard players remove #g arnis.car 2000\n"
			"scoreboard players remove #g arnis.car 4000\n");
	add(out, "crash",
			std::string(
					"tp @s ~ ~ ~\n"
					"execute unless score #dyaw arnis.car matches 0 store result entity @s Rotation[0] float 0.01 run scoreboard players get #yaw_was arnis.car\n"
					"scoreboard players set #dyaw arnis.car 0\n"
					"execute if score #hit arnis.car matches 1 if score #av arnis.car >= #w_knock arnis.car run playsound minecraft:entity.zombie.attack_iron_door neutral @a ~ ~ ~ 0.8 0.8\n"
					"scoreboard players set #v arnis.car 0\n"
					"execute rotated as @s rotated ~ 0 run function arnis:cars/wheel/axles with storage arnis:wheel m\n"
					"function arnis:cars/wheel/rest\n") +
					(police ? "function arnis:cars/police/bump\ntag @e[tag=arnis.car.bumped] remove arnis.car.bumped\n"
							: ""));
	add(out, "height",
			"scoreboard players operation #dh arnis.car = #sf arnis.car\n"
			"scoreboard players operation #dh arnis.car -= #sr arnis.car\n"
			"scoreboard players operation #gt arnis.car = #sf arnis.car\n"
			"scoreboard players operation #gt arnis.car += #sr arnis.car\n"
			"scoreboard players operation #gt arnis.car /= #2 arnis\n"
			"execute if score #dh arnis.car matches 1201.. run scoreboard players operation #gt arnis.car = #sf arnis.car\n"
			"execute if score #dh arnis.car matches ..-1201 run scoreboard players operation #gt arnis.car = #sr arnis.car\n"
			"execute if score #dh arnis.car matches 1201.. run scoreboard players set #dh arnis.car 1200\n"
			"execute if score #dh arnis.car matches ..-1201 run scoreboard players set #dh arnis.car -1200\n"
			"scoreboard players operation #dy arnis.car = #gt arnis.car\n"
			"scoreboard players operation #dy arnis.car -= #y arnis.car\n"
			"execute if score #dy arnis.car matches 0.. run function arnis:cars/wheel/climb\n"
			"execute if score #dy arnis.car matches ..-1 run function arnis:cars/wheel/fall\n"
			"execute store result entity @s Pos[1] double 0.001 run scoreboard players get #y arnis.car\n"
			"execute store result score #wb arnis.car run data get entity @s data.wg.b\n"
			"scoreboard players operation #p arnis.car = #dh arnis.car\n"
			"scoreboard players operation #p arnis.car *= #5730 arnis.car\n"
			"scoreboard players operation #p arnis.car /= #wb arnis.car\n"
			"scoreboard players operation #p arnis.car *= #neg1 arnis.car\n"
			"execute store result score #was_p arnis.car run data get entity @s Rotation[1] 100\n"
			"scoreboard players operation #p arnis.car -= #was_p arnis.car\n"
			"scoreboard players operation #p arnis.car /= #3 arnis.car\n"
			"scoreboard players operation #p arnis.car += #was_p arnis.car\n"
			"execute store result entity @s Rotation[1] float 0.01 run scoreboard players get #p arnis.car\n");
	add(out, "climb",
			"scoreboard players operation #dy arnis.car < #w_climb arnis.car\n"
			"scoreboard players operation #y arnis.car += #dy arnis.car\n"
			"scoreboard players set @s arnis.wy 0\n");
	add(out, "fall",
			"scoreboard players operation @s arnis.wy -= #w_g arnis.car\n"
			"scoreboard players operation #y arnis.car += @s arnis.wy\n"
			"execute if score #y arnis.car <= #gt arnis.car run scoreboard players set @s arnis.wy 0\n"
			"scoreboard players operation #y arnis.car > #gt arnis.car\n");
	add(out, "carry",
			"tp @e[tag=arnis.car.go,distance=..1.1] @s\n"
			"execute at @s run tp @e[tag=arnis.car.go,tag=arnis.car.lift,distance=..0.1] ~ ~1 ~\n"
			"execute at @s run tag @e[tag=arnis.car.go,distance=..1.1] remove arnis.car.go\n"
			"execute at @s run function arnis:cars/seat_move with entity @s data\n");
	add(out, "lights",
			"scoreboard players set #b arnis.car 0\n"
			"execute if score #v arnis.car matches 0 run scoreboard players set #b arnis.car 1\n"
			"execute if score #kb arnis.car matches 1 if score #was arnis.car matches 1.. run scoreboard players set #b arnis.car 1\n"
			"execute if score #kf arnis.car matches 1 if score #was arnis.car matches ..-1 run scoreboard players set #b arnis.car 1\n"
			"execute if score #kj arnis.car matches 1 run scoreboard players set #b arnis.car 1\n"
			"execute store result score #bw arnis.car run data get entity @s data.b\n"
			"execute unless score #b arnis.car = #bw arnis.car run function arnis:cars/brake_switch\n"
			"execute if score #v arnis.car matches 0 run tag @s add arnis.car.still\n"
			"execute unless score #v arnis.car matches 0 run tag @s remove arnis.car.still\n");
	add(out, "horn",
			"playsound minecraft:block.note_block.bit neutral @a ~ ~1 ~ 1.5 0.71\n"
			"playsound minecraft:block.note_block.bit neutral @a ~ ~1 ~ 1.5 0.89\n");
	std::string speedo =
			"scoreboard players set @s arnis.wh 0\n"
			"scoreboard players operation #kmh arnis.car = #av arnis.car\n"
			"scoreboard players operation #kmh arnis.car *= #w_kmh arnis.car\n"
			"scoreboard players operation #kmh arnis.car /= #1e7 arnis.car\n"
			"execute if score @s arnis.wt matches 1.. run scoreboard players remove @s arnis.wt 4\n"
			"execute if score @s arnis.wt matches 50.. run return run title @a[tag=arnis.at_wheel] actionbar [{\"keybind\":\"key.forward\",\"color\":\"white\"},{\"text\":\" Gas   \",\"color\":\"gray\"},{\"keybind\":\"key.back\",\"color\":\"white\"},{\"text\":\" Brake / reverse   \",\"color\":\"gray\"},{\"keybind\":\"key.left\",\"color\":\"white\"},{\"keybind\":\"key.right\",\"color\":\"white\"},{\"text\":\" Steer\",\"color\":\"gray\"}]\n"
			"execute if score @s arnis.wt matches 1.. run return run title @a[tag=arnis.at_wheel] actionbar [{\"keybind\":\"key.jump\",\"color\":\"white\"},{\"text\":\" Handbrake   \",\"color\":\"gray\"},{\"keybind\":\"key.sprint\",\"color\":\"white\"},{\"text\":\" Horn   \",\"color\":\"gray\"},{\"keybind\":\"key.togglePerspective\",\"color\":\"white\"},{\"text\":\" View\",\"color\":\"gray\"}]\n";
	if (police)
		speedo +=
				"execute as @a[tag=arnis.at_wheel] run function arnis:cars/police/speedo\n";
	else
		speedo +=
				"execute if score #v arnis.car matches 0.. run title @a[tag=arnis.at_wheel] actionbar [{\"color\":\"white\",\"score\":{\"name\":\"#kmh\",\"objective\":\"arnis.car\"}},{\"color\":\"gray\",\"text\":\" km/h\"}]\n"
				"execute if score #v arnis.car matches ..-1 run title @a[tag=arnis.at_wheel] actionbar [{\"color\":\"gold\",\"text\":\"R  \"},{\"color\":\"white\",\"score\":{\"name\":\"#kmh\",\"objective\":\"arnis.car\"}},{\"color\":\"gray\",\"text\":\" km/h\"}]\n";
	add(out, "speedo", std::move(speedo));
	add(out, "leave",
			"tag @s remove arnis.car.driven\ntag @s remove arnis.car.me\ntag @s add arnis.car.parked\ntag @s add arnis.car.still\n"
			"data modify entity @s data.c set value 0\ndata modify entity @s data.q set value 0\ndata modify entity @s Rotation[1] set value 0.0f\n"
			"scoreboard players reset @s arnis.wv\nscoreboard players reset @s arnis.ws\nscoreboard players reset @s arnis.wy\nscoreboard players reset @s arnis.wh\nscoreboard players reset @s arnis.wt\n"
			"execute as @e[type=!interaction,tag=arnis.car.part,distance=..14] if score @s arnis.car = #id arnis.car run data merge entity @s {teleport_duration:2}\n"
			"execute as @e[type=!marker,tag=arnis.car.part,tag=!arnis.car.seat,distance=..1.1] if score @s arnis.car = #id arnis.car run tag @s add arnis.car.go\n"
			"function arnis:cars/wheel/carry\nscoreboard players set #b arnis.car 0\nfunction arnis:cars/brake_switch\n"
			"execute as @a[scores={arnis.car=1..}] if score @s arnis.car = #id arnis.car run function arnis:cars/wheel/out\n");
	add(out, "out", "scoreboard players reset @s arnis.car\ntitle @s actionbar \"\"\n");
	add(out, "second",
			"scoreboard players set #wheel_t arnis 0\n"
			"execute as @e[type=marker,tag=arnis.car.parked,tag=arnis.car.ridden] at @s run function arnis:cars/wheel/vacant\n"
			"execute as @e[type=marker,tag=arnis.car.parked,tag=!arnis.car.home,tag=!arnis.car.race] at @s run function arnis:cars/wheel/tow\n");
	add(out, "vacant",
			"scoreboard players operation #id arnis.car = @s arnis.car\nfunction arnis:cars/seat_check\n");
	add(out, "tow",
			"execute if entity @a[distance=..32] run return run data modify entity @s data.q set value 0\n"
			"execute store result score #q arnis.car run data get entity @s data.q\n"
			"scoreboard players add #q arnis.car 1\n"
			"execute store result entity @s data.q int 1 run scoreboard players get #q arnis.car\n"
			"execute if score #q arnis.car matches 120.. run function arnis:cars/despawn\n");
	auto predicates = [&out]() {
		constexpr std::array<std::string_view, 6> keys{
				"forward", "backward", "left", "right", "jump", "sprint"};
		for (const auto key : keys) {
			const std::string base =
					"data/arnis/predicate/wheel/" + std::string(key) + ".json";
			const std::string input(key);
			out.emplace_back(base,
					"{\"condition\":\"minecraft:entity_properties\",\"entity\":\"this\",\"predicate\":{\"type_specific\":{\"type\":\"minecraft:player\",\"input\":{\"" +
							input + "\":true}}}}\n");
			out.emplace_back("ov107/" + base,
					"{\"condition\":\"minecraft:entity_properties\",\"entity\":\"this\",\"predicate\":{\"minecraft:type_specific/player\":{\"input\":{\"" +
							input + "\":true}}}}\n");
			out.emplace_back("ov121/" + base,
					"{\"type\":\"minecraft:entity_properties\",\"entity\":\"this\",\"predicate\":{\"minecraft:type_specific/player\":{\"input\":{\"" +
							input + "\":true}}}}\n");
		}
	};
	predicates();
	return out;
}

std::vector<std::pair<std::string, std::string>> block_tags()
{
	const auto make_tag = [](const auto &values) {
		std::ostringstream out;
		out << "{\"values\":[";
		for (std::size_t i = 0; i < values.size(); ++i) {
			if (i)
				out << ',';
			out << "{\"id\":\"" << values[i] << "\",\"required\":false}";
		}
		out << "]}\n";
		return out.str();
	};
	static constexpr std::array<std::string_view, 37> pass{"#minecraft:replaceable",
			"#minecraft:small_flowers", "#minecraft:saplings", "#minecraft:rails",
			"#minecraft:wool_carpets", "#minecraft:all_signs", "#minecraft:banners",
			"#minecraft:buttons", "#minecraft:pressure_plates", "#minecraft:crops",
			"minecraft:sunflower", "minecraft:lilac", "minecraft:peony",
			"minecraft:rose_bush", "minecraft:pitcher_plant", "minecraft:moss_carpet",
			"minecraft:pale_moss_carpet", "minecraft:pink_petals",
			"minecraft:wildflowers", "minecraft:leaf_litter", "minecraft:bush",
			"minecraft:firefly_bush", "minecraft:cactus_flower", "minecraft:torch",
			"minecraft:wall_torch", "minecraft:soul_torch", "minecraft:soul_wall_torch",
			"minecraft:redstone_torch", "minecraft:redstone_wall_torch",
			"minecraft:redstone_wire", "minecraft:lever", "minecraft:tripwire",
			"minecraft:tripwire_hook", "minecraft:sugar_cane",
			"minecraft:sweet_berry_bush", "minecraft:ladder", "minecraft:lily_pad"};
	static constexpr std::array<std::string_view, 31> wall{"#minecraft:fences",
			"#minecraft:walls", "#minecraft:fence_gates", "#minecraft:leaves",
			"#minecraft:bars", "#minecraft:chains", "minecraft:iron_bars",
			"minecraft:chain", "minecraft:glass_pane",
			"minecraft:white_stained_glass_pane", "minecraft:orange_stained_glass_pane",
			"minecraft:magenta_stained_glass_pane",
			"minecraft:light_blue_stained_glass_pane",
			"minecraft:yellow_stained_glass_pane", "minecraft:lime_stained_glass_pane",
			"minecraft:pink_stained_glass_pane", "minecraft:gray_stained_glass_pane",
			"minecraft:light_gray_stained_glass_pane",
			"minecraft:cyan_stained_glass_pane", "minecraft:purple_stained_glass_pane",
			"minecraft:blue_stained_glass_pane", "minecraft:brown_stained_glass_pane",
			"minecraft:green_stained_glass_pane", "minecraft:red_stained_glass_pane",
			"minecraft:black_stained_glass_pane", "minecraft:cactus", "minecraft:bamboo",
			"minecraft:barrier", "minecraft:bell", "minecraft:end_rod",
			"minecraft:lightning_rod"};
	return {{"data/arnis/tags/block/car_pass.json", make_tag(pass)},
			{"data/arnis/tags/block/car_wall.json", make_tag(wall)}};
}

} // namespace arnis::element_processing::fm_driving
