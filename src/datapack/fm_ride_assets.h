#pragma once

#include <array>
#include <string_view>
#include <utility>

namespace arnis::datapack::fm_ride_assets
{
inline constexpr std::array<std::pair<std::string_view, std::string_view>, 13> FUNCTIONS{{
		{"board", R"ARNIS(advancement revoke @s only arnis:rides/board
execute at @s as @e[type=interaction,tag=arnis.ride,distance=..16] if data entity @s interaction run function arnis:rides/click
)ARNIS"},
		{"box", R"ARNIS($scoreboard players set @s arnis.ride $(id)
function arnis:rides/move
)ARNIS"},
		{"click",
				R"ARNIS(# An interaction's target is the player who right-clicked this box. The player
# nearest the box need not be that player, especially in a crowded station.
execute store result storage arnis:ride click.id int 1 run scoreboard players get @s arnis.ride
execute at @s on target if entity @s[type=player,gamemode=!spectator,distance=..16] run function arnis:rides/mount with storage arnis:ride click
data remove entity @s interaction
)ARNIS"},
		{"fall",
				R"ARNIS(# A dismount high over a valley can take much longer than a wheel's. Renew
# the short effect only while airborne, without clearing any other effects.
execute unless block ~ ~-0.7 ~ #minecraft:replaceable run return run tag @s remove arnis.ride_fall
execute if score @s arnis.rh matches 1.. run return run scoreboard players remove @s arnis.rh 1
effect give @s minecraft:slow_falling 2 0 true
scoreboard players set @s arnis.rh 19
)ARNIS"},
		{"hint", R"ARNIS(execute on vehicle run return 0
title @s actionbar [{"keybind":"key.use","color":"white"},{"text":"  ·  ","color":"dark_gray"},{"translate":"arnis.ride.board","fallback":"Board","color":"gray"}]
tag @s add arnis.ride_hint
)ARNIS"},
		{"load", R"ARNIS(scoreboard objectives add arnis.ride dummy
scoreboard objectives add arnis.rh dummy
# Keep the time and the currently occupied seats across /reload.
scoreboard players add #now arnis.ride 0
scoreboard players add #sweep arnis.ride 0
)ARNIS"},
		{"mount",
				R"ARNIS(# The box and invisible seat have exactly the same origin. Never grab a
# neighbouring chair if this one is occupied or not present.
$execute as @e[type=block_display,tag=arnis.ri$(id),distance=..0.1,limit=1] on passengers run return 0
$execute store success score #mounted arnis.ride run ride @s mount @e[type=block_display,tag=arnis.ri$(id),distance=..0.1,limit=1]
execute unless score #mounted arnis.ride matches 1 run return 0
tag @s add arnis.ride_passenger
tag @s add arnis.ride_hint
tag @s remove arnis.ride_fall
title @s actionbar {"translate":"mount.onboard","with":[{"keybind":"key.sneak"}],"color":"gray"}
)ARNIS"},
		{"move", R"ARNIS(scoreboard players operation @s arnis.rh = #now arnis.ride
tp @s ~ ~ ~
)ARNIS"},
		{"rider",
				R"ARNIS(execute on vehicle if entity @s[type=block_display,tag=arnis.ride] run return 0
tag @s remove arnis.ride_passenger
title @s actionbar ""
execute on vehicle run return 0
execute if entity @s[gamemode=!creative,gamemode=!spectator] if block ~ ~-1 ~ #minecraft:replaceable if block ~ ~-2 ~ #minecraft:replaceable if block ~ ~-3 ~ #minecraft:replaceable run tag @s add arnis.ride_fall
scoreboard players reset @s arnis.rh
)ARNIS"},
		{"rotate",
				R"ARNIS(# Both rotation and position interpolate over the same number of ticks.
$data merge entity @s {transformation:{left_rotation:$(q)},start_interpolation:0}
function arnis:rides/move
)ARNIS"},
		{"sample",
				R"ARNIS($data modify storage arnis:ride part merge from storage arnis:rides p$(path)[$(i)]
function arnis:rides/place with storage arnis:ride part
)ARNIS"},
		{"sweep",
				R"ARNIS(# A returned chunk may contain an old copy, or only part of a moving assembly.
# Give each entity a full interval to be reclaimed by its path before retiring it.
scoreboard players set #sweep arnis.ride 0
scoreboard players operation #fresh arnis.ride = #now arnis.ride
scoreboard players remove #fresh arnis.ride 21
execute as @e[tag=arnis.ride] unless score @s arnis.rh >= #fresh arnis.ride run kill @s
# Show the control once, when a seat first comes within reach.
execute as @a[tag=!arnis.ride_hint,tag=!arnis.ride_passenger,gamemode=!spectator] at @s if entity @e[type=interaction,tag=arnis.ride,distance=..3.5,limit=1] run function arnis:rides/hint
)ARNIS"},
		{"tick", R"ARNIS(scoreboard players add #now arnis.ride 1
scoreboard players add #sweep arnis.ride 1
execute if score #sweep arnis.ride matches 20.. run function arnis:rides/sweep
execute as @a[tag=arnis.ride_passenger] at @s run function arnis:rides/rider
execute as @a[tag=arnis.ride_fall] at @s run function arnis:rides/fall
)ARNIS"},
}};

inline constexpr std::string_view BOARD_ADVANCEMENT = R"ARNIS({
  "criteria": {
    "clicked": {
      "trigger": "minecraft:player_interacted_with_entity"
    }
  },
  "rewards": {"function": "arnis:rides/board"}
}
)ARNIS";
} // namespace arnis::datapack::fm_ride_assets
