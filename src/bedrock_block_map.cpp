#include "bedrock_block_map.h"
#include "../../arnis_block.h"
#include <algorithm>
#include <array>
#include <charconv>
#include <initializer_list>
#include <optional>
#include <string_view>
#include <tuple>
namespace arnis
{
static BedrockBlock simple(const std::string &n)
{
	return {"minecraft:" + n, {}};
}
static BedrockBlock state(
		const std::string &n, std::map<std::string, BedrockStateValue> s)
{
	return {"minecraft:" + n, std::move(s)};
}

static std::string_view renamed(std::string_view name)
{
	if (const auto separator = name.rfind(':'); separator != std::string_view::npos)
		name.remove_prefix(separator + 1);
	if (name == "bricks")
		return "brick_block";
	if (name == "beetroots")
		return "beetroot";
	if (name == "cobweb")
		return "web";
	if (name == "dead_bush")
		return "deadbush";
	if (name == "dirt_path")
		return "grass_path";
	if (name == "end_stone_bricks")
		return "end_bricks";
	if (name == "flowering_azalea_leaves")
		return "azalea_leaves_flowered";
	if (name == "lily_pad")
		return "waterlily";
	if (name == "magma_block")
		return "magma";
	if (name == "melon")
		return "melon_block";
	if (name == "nether_bricks")
		return "nether_brick";
	if (name == "note_block")
		return "noteblock";
	if (name == "red_nether_bricks")
		return "red_nether_brick";
	if (name == "snow_block")
		return "snow";
	if (name == "sugar_cane")
		return "reeds";
	if (name == "terracotta")
		return "hardened_clay";
	if (name == "waxed_copper_block")
		return "waxed_copper";
	if (name == "chain")
		return "iron_chain";
	if (name == "oak_button")
		return "wooden_button";
	if (name == "oak_door")
		return "wooden_door";
	if (name == "oak_fence_gate")
		return "fence_gate";
	if (name == "oak_pressure_plate")
		return "wooden_pressure_plate";
	if (name == "oak_trapdoor")
		return "trapdoor";
	if (name == "oak_sign")
		return "standing_sign";
	if (name == "cobblestone_stairs")
		return "stone_stairs";
	if (name == "stone_stairs")
		return "normal_stone_stairs";
	if (name == "end_stone_brick_stairs")
		return "end_brick_stairs";
	if (name == "stone_slab")
		return "normal_stone_slab";
	if (name == "light_gray_glazed_terracotta")
		return "silver_glazed_terracotta";
	if (name == "prismarine_brick_stairs")
		return "prismarine_bricks_stairs";
	if (name == "rooted_dirt")
		return "dirt_with_roots";
	if (name == "azalea_bush")
		return "azalea";
	if (name == "tripwire")
		return "trip_wire";
	return name;
}

BedrockBlock to_bedrock_block(const Block &block)
{
	using namespace block_definitions;
	if (block == AIR)
		return simple("air");
	if (block == WAXED_COPPER_BLOCK)
		return simple("waxed_copper");
	if (block == WAXED_EXPOSED_COPPER)
		return simple("waxed_exposed_copper");
	if (block == WAXED_EXPOSED_CHISELED_COPPER)
		return simple("waxed_exposed_chiseled_copper");
	if (block == WAXED_EXPOSED_CUT_COPPER)
		return simple("waxed_exposed_cut_copper");
	if (block == WAXED_OXIDIZED_COPPER)
		return simple("waxed_oxidized_copper");
	if (block == GRASS_BLOCK)
		return simple("grass_block");
	if (block == GRASS)
		return state("tallgrass", {{"tall_grass_type", std::string("tall")}});
	if (block == TALL_GRASS_BOTTOM)
		return state("double_plant", {{"double_plant_type", std::string("grass")},
											 {"upper_block_bit", false}});
	if (block == TALL_GRASS_TOP)
		return state("double_plant",
				{{"double_plant_type", std::string("grass")}, {"upper_block_bit", true}});
	if (block == STONE)
		return simple("stone");
	if (block == DIRT)
		return simple("dirt");
	if (block == WATER)
		return state("water", {{"liquid_depth", 0}});
	if (FIRE.id() != AIR.id() && block == FIRE)
		return state("fire", {{"age", 0}});
	if (VINE.id() != AIR.id() && block == VINE)
		// The C++ shared VINE block represents Rust's first directional vine
		// variant, whose default face is north (Bedrock bit 4).
		return state("vine", {{"vine_direction_bits", 4}});
	if (block == SUGAR_CANE)
		return state("reeds", {{"age", 0}});
	if (block == DEAD_BUSH)
		return simple("deadbush");
	if (block == KELP || block == KELP_PLANT)
		return state("kelp", {{"kelp_age", 25}});
	if (block == SEAGRASS)
		return state("seagrass", {{"sea_grass_type", std::string("default")}});
	if (block == TALL_SEAGRASS_BOTTOM)
		return state("seagrass", {{"sea_grass_type", std::string("double_bot")}});
	if (block == TALL_SEAGRASS_TOP)
		return state("seagrass", {{"sea_grass_type", std::string("double_top")}});
	if (block == OAK_LOG)
		return state("oak_log", {{"pillar_axis", std::string("y")}});
	if (block == BIRCH_LOG)
		return state("birch_log", {{"pillar_axis", std::string("y")}});
	if (block == SPRUCE_LOG)
		return state("spruce_log", {{"pillar_axis", std::string("y")}});
	if (block == JUNGLE_LOG)
		return state("jungle_log", {{"pillar_axis", std::string("y")}});
	if (block == ACACIA_LOG)
		return state("acacia_log", {{"pillar_axis", std::string("y")}});
	if (block == DARK_OAK_LOG)
		return state("dark_oak_log", {{"pillar_axis", std::string("y")}});
	if (block == OAK_LEAVES)
		return state("leaves", {{"old_leaf_type", std::string("oak")},
									   {"persistent_bit", true}, {"update_bit", false}});
	if (block == BIRCH_LEAVES)
		return state("leaves", {{"old_leaf_type", std::string("birch")},
									   {"persistent_bit", true}, {"update_bit", false}});
	if (block == JUNGLE_LEAVES)
		return state("leaves", {{"old_leaf_type", std::string("jungle")},
									   {"persistent_bit", true}, {"update_bit", false}});
	if (block == SPRUCE_LEAVES)
		return state("leaves", {{"old_leaf_type", std::string("spruce")},
									   {"persistent_bit", true}, {"update_bit", false}});
	if (block == ACACIA_LEAVES)
		return state("leaves2", {{"new_leaf_type", std::string("acacia")},
										{"persistent_bit", true}, {"update_bit", false}});
	if (block == DARK_OAK_LEAVES)
		return state("leaves2", {{"new_leaf_type", std::string("dark_oak")},
										{"persistent_bit", true}, {"update_bit", false}});
	if (block == RAIL || block == RAIL_NORTH_SOUTH)
		return state("rail", {{"rail_direction", 0}});
	if (block == RAIL_EAST_WEST)
		return state("rail", {{"rail_direction", 1}});
	if (block == RAIL_ASCENDING_EAST || block == RAIL_ASCENDING_WEST ||
			block == RAIL_ASCENDING_NORTH || block == RAIL_ASCENDING_SOUTH ||
			block == RAIL_SOUTH_EAST || block == RAIL_SOUTH_WEST ||
			block == RAIL_NORTH_WEST || block == RAIL_NORTH_EAST) {
		int direction = block == RAIL_ASCENDING_EAST	? 2
						: block == RAIL_ASCENDING_WEST	? 3
						: block == RAIL_ASCENDING_NORTH ? 4
						: block == RAIL_ASCENDING_SOUTH ? 5
						: block == RAIL_SOUTH_EAST		? 6
						: block == RAIL_SOUTH_WEST		? 7
						: block == RAIL_NORTH_WEST		? 8
														: 9;
		return state("rail", {{"rail_direction", direction}});
	}
	if (block == FARMLAND)
		return state("farmland", {{"moisturized_amount", 7}});
	if (block == OAK_DOOR)
		return state(
				"wooden_door", {{"door_hinge_bit", false}, {"direction", 0},
									   {"open_bit", false}, {"upper_block_bit", false}});
	if (block == OAK_DOOR_UPPER)
		return state(
				"wooden_door", {{"door_hinge_bit", false}, {"direction", 0},
									   {"open_bit", false}, {"upper_block_bit", true}});
	if (block == DARK_OAK_DOOR_LOWER || block == DARK_OAK_DOOR_UPPER ||
			block == SPRUCE_DOOR_LOWER || block == SPRUCE_DOOR_UPPER) {
		const bool upper = block == DARK_OAK_DOOR_UPPER || block == SPRUCE_DOOR_UPPER;
		const char *name = block == DARK_OAK_DOOR_LOWER || block == DARK_OAK_DOOR_UPPER
								   ? "dark_oak_door"
								   : "spruce_door";
		return state(name, {{"door_hinge_bit", false}, {"direction", 0},
								   {"open_bit", false}, {"upper_block_bit", upper}});
	}
	if (block == FURNACE)
		return state("furnace", {{"facing_direction", 2}, {"burning", false}});
	if (block == CHEST)
		return state("chest", {{"facing_direction", 2}});
	if (block == BREWING_STAND)
		return simple("brewing_stand");
	if (block == BOOKSHELF)
		return simple("bookshelf");
	if (block == COBWEB)
		return simple("web");
	if (block == FLOWER_POT)
		return state("flower_pot", {{"update_bit", false}});
	if (block == POTTED_RED_TULIP || block == POTTED_DANDELION ||
			block == POTTED_BLUE_ORCHID)
		return state("flower_pot", {{"update_bit", false}});
	if (block == END_ROD)
		return state("end_rod", {{"facing_direction", 1}});
	if (block == LIGHTNING_ROD)
		return state("lightning_rod", {{"facing_direction", 1}, {"powered_bit", false}});
	if (block == SEA_LANTERN)
		return simple("sea_lantern");
	if (block == DAYLIGHT_DETECTOR)
		return state("daylight_detector", {{"inverted_bit", false}});
	if (block == CHAIN || block == CHAIN_X || block == CHAIN_Z)
		return state("chain", {{"pillar_axis", std::string("y")}});
	if (block == WHITE_CARPET)
		return state("carpet", {{"color", std::string("white")}});
	if (block == RED_CARPET)
		return state("carpet", {{"color", std::string("red")}});
	if (block == GLASS_PANE)
		return simple("glass_pane");
	if (block == GRAY_STAINED_GLASS)
		return state("stained_glass_pane", {{"color", std::string("gray")}});
	if (block == LIGHT_GRAY_STAINED_GLASS)
		return state("stained_glass_pane", {{"color", std::string("silver")}});
	if (block == BROWN_STAINED_GLASS)
		return state("stained_glass_pane", {{"color", std::string("brown")}});
	if (block == CYAN_STAINED_GLASS)
		return state("stained_glass_pane", {{"color", std::string("cyan")}});
	if (block == BLUE_STAINED_GLASS)
		return state("stained_glass_pane", {{"color", std::string("blue")}});
	if (block == LIGHT_BLUE_STAINED_GLASS)
		return state("stained_glass_pane", {{"color", std::string("light_blue")}});
	if (block == WHITE_STAINED_GLASS)
		return state("stained_glass_pane", {{"color", std::string("white")}});
	if (block == RED_STAINED_GLASS)
		return state("stained_glass_pane", {{"color", std::string("red")}});
	if (block == YELLOW_STAINED_GLASS)
		return state("stained_glass_pane", {{"color", std::string("yellow")}});
	if (block == PURPLE_STAINED_GLASS)
		return state("stained_glass_pane", {{"color", std::string("purple")}});
	if (block == ORANGE_STAINED_GLASS)
		return state("stained_glass_pane", {{"color", std::string("orange")}});
	if (block == MAGENTA_STAINED_GLASS)
		return state("stained_glass_pane", {{"color", std::string("magenta")}});
	if (block == BEETROOTS && BEETROOTS != WHEAT)
		return state("beetroot", {{"growth", 7}});
	if (block == BEETROOTS_YOUNG && BEETROOTS_YOUNG != BEETROOTS)
		return state("beetroot", {{"growth", 2}});
	if (block == WHEAT_YOUNG && WHEAT_YOUNG != WHEAT)
		return state("wheat", {{"growth", 3}});
	if (block == CARROTS_YOUNG && CARROTS_YOUNG != CARROTS)
		return state("carrots", {{"growth", 2}});
	if (block == POTATOES_YOUNG && POTATOES_YOUNG != POTATOES)
		return state("potatoes", {{"growth", 2}});
	if (block == CARROTS)
		return state("carrots", {{"growth", 7}});
	if (block == POTATOES)
		return state("potatoes", {{"growth", 7}});
	if (block == WHEAT)
		return state("wheat", {{"growth", 7}});
	const auto concrete = [&](Block value,
								  const char *color) -> std::optional<BedrockBlock> {
		return block == value ? std::optional<BedrockBlock>(state(
										"concrete", {{"color", std::string(color)}}))
							  : std::nullopt;
	};
	for (const auto &[value,
				 color] : std::initializer_list<std::pair<Block, const char *>>{
				 {WHITE_CONCRETE, "white"}, {BLACK_CONCRETE, "black"},
				 {GRAY_CONCRETE, "gray"}, {LIGHT_GRAY_CONCRETE, "silver"},
				 {LIGHT_BLUE_CONCRETE, "light_blue"}, {CYAN_CONCRETE, "cyan"},
				 {BLUE_CONCRETE, "blue"}, {RED_CONCRETE, "red"}, {LIME_CONCRETE, "lime"},
				 {YELLOW_CONCRETE, "yellow"}, {ORANGE_CONCRETE, "orange"},
				 {GREEN_CONCRETE, "green"}, {BROWN_CONCRETE, "brown"},
				 {PURPLE_CONCRETE, "purple"}, {MAGENTA_CONCRETE, "magenta"}})
		if (auto mapped = concrete(value, color))
			return *mapped;
	if (block == GRAY_CONCRETE_POWDER)
		return state("concretePowder", {{"color", std::string("gray")}});
	if (block == LIGHT_GRAY_CONCRETE_POWDER)
		return state("concretePowder", {{"color", std::string("silver")}});
	if (block == BROWN_CONCRETE_POWDER)
		return state("concretePowder", {{"color", std::string("brown")}});
	const auto wool = [&](Block value, const char *color) -> std::optional<BedrockBlock> {
		return block == value ? std::optional<BedrockBlock>(
										state("wool", {{"color", std::string(color)}}))
							  : std::nullopt;
	};
	for (const auto &[value, color] :
			std::initializer_list<std::pair<Block, const char *>>{{WHITE_WOOL, "white"},
					{BLACK_WOOL, "black"}, {GREEN_WOOL, "green"}, {BROWN_WOOL, "brown"},
					{LIGHT_GRAY_WOOL, "silver"}, {CYAN_WOOL, "cyan"}, {BLUE_WOOL, "blue"},
					{RED_WOOL, "red"}, {YELLOW_WOOL, "yellow"}, {ORANGE_WOOL, "orange"}})
		if (auto mapped = wool(value, color))
			return *mapped;
	const auto terracotta = [&](Block value,
									const char *color) -> std::optional<BedrockBlock> {
		return block == value ? std::optional<BedrockBlock>(state("stained_hardened_clay",
										{{"color", std::string(color)}}))
							  : std::nullopt;
	};
	for (const auto &[value, color] :
			std::initializer_list<std::pair<Block, const char *>>{
					{WHITE_TERRACOTTA, "white"}, {ORANGE_TERRACOTTA, "orange"},
					{YELLOW_TERRACOTTA, "yellow"}, {PINK_TERRACOTTA, "pink"},
					{LIME_TERRACOTTA, "lime"}, {LIGHT_BLUE_TERRACOTTA, "light_blue"},
					{BLUE_TERRACOTTA, "blue"}, {CYAN_TERRACOTTA, "cyan"},
					{GRAY_TERRACOTTA, "gray"}, {RED_TERRACOTTA, "red"},
					{BLACK_TERRACOTTA, "black"}, {BROWN_TERRACOTTA, "brown"},
					{LIGHT_GRAY_TERRACOTTA, "silver"}})
		if (auto mapped = terracotta(value, color))
			return *mapped;
	const auto stained_glass = [&](Block value,
									   const char *color) -> std::optional<BedrockBlock> {
		return block == value ? std::optional<BedrockBlock>(state(
										"stained_glass", {{"color", std::string(color)}}))
							  : std::nullopt;
	};
	for (const auto &[value, color] :
			std::initializer_list<std::pair<Block, const char *>>{
					{WHITE_STAINED_GLASS, "white"}, {GRAY_STAINED_GLASS, "gray"},
					{LIGHT_GRAY_STAINED_GLASS, "silver"}, {BROWN_STAINED_GLASS, "brown"},
					{CYAN_STAINED_GLASS, "cyan"}, {BLUE_STAINED_GLASS, "blue"},
					{LIGHT_BLUE_STAINED_GLASS, "light_blue"}, {RED_STAINED_GLASS, "red"},
					{YELLOW_STAINED_GLASS, "yellow"}, {PURPLE_STAINED_GLASS, "purple"},
					{ORANGE_STAINED_GLASS, "orange"}, {MAGENTA_STAINED_GLASS, "magenta"}})
		if (auto mapped = stained_glass(value, color))
			return *mapped;
	if (block == RED_FLOWER)
		return state("red_flower", {{"flower_type", std::string("poppy")}});
	if (block == BLUE_FLOWER)
		return state("red_flower", {{"flower_type", std::string("orchid")}});
	if (block == YELLOW_FLOWER)
		return simple("yellow_flower");
	if (block == WHITE_FLOWER)
		return state("red_flower", {{"flower_type", std::string("oxeye")}});
	if (block == CORNFLOWER)
		return state("red_flower", {{"flower_type", std::string("cornflower")}});
	if (block == OXEYE_DAISY)
		return state("red_flower", {{"flower_type", std::string("oxeye")}});
	if (block == ALLIUM)
		return state("red_flower", {{"flower_type", std::string("allium")}});
	if (block == LILY_OF_THE_VALLEY)
		return state("red_flower", {{"flower_type", std::string("lily_of_the_valley")}});
	if (block == RED_TULIP)
		return state("red_flower", {{"flower_type", std::string("tulip_red")}});
	if (block == ORANGE_TULIP)
		return state("red_flower", {{"flower_type", std::string("tulip_orange")}});
	if (block == WHITE_TULIP)
		return state("red_flower", {{"flower_type", std::string("tulip_white")}});
	if (block == PINK_TULIP)
		return state("red_flower", {{"flower_type", std::string("tulip_pink")}});
	for (const auto &[lower, upper, plant] :
			std::initializer_list<std::tuple<Block, Block, const char *>>{
					{SUNFLOWER_LOWER, SUNFLOWER_UPPER, "sunflower"},
					{LILAC_LOWER, LILAC_UPPER, "syringa"},
					{ROSE_BUSH_LOWER, ROSE_BUSH_UPPER, "rose"},
					{PEONY_LOWER, PEONY_UPPER, "paeonia"}}) {
		if (block == lower || block == upper)
			return state("double_plant", {{"double_plant_type", std::string(plant)},
												 {"upper_block_bit", block == upper}});
	}
	if (block == SEA_PICKLE)
		return state("sea_pickle", {{"cluster_count", 1}, {"dead_bit", false}});
	if (block == TALL_GRASS_BOTTOM || block == TALL_GRASS_TOP)
		return state(
				"double_plant", {{"double_plant_type", std::string("grass")},
										{"upper_block_bit", block == TALL_GRASS_TOP}});
	if (block == MOSS_BLOCK)
		return simple("moss_block");
	if (block == HAY_BALE)
		return state("hay_block", {{"pillar_axis", std::string("y")}});
	if (block == MUD_BRICKS)
		return simple("mud_bricks");
	if (block == SAND)
		return state("sand", {{"sand_type", std::string("normal")}});
	if (block == RED_SAND)
		return state("sand", {{"sand_type", std::string("red")}});
	if (block == GRAVEL)
		return simple("gravel");
	if (block == DEAD_BUSH)
		return simple("deadbush");
	if (block == CLAY)
		return simple("clay");
	if (block == IRON_ORE)
		return simple("iron_ore");
	if (block == COAL_ORE)
		return simple("coal_ore");
	if (block == GOLD_ORE)
		return simple("gold_ore");
	if (block == COPPER_ORE)
		return simple("copper_ore");
	if (block == LAPIS_ORE)
		return simple("lapis_ore");
	if (block == REDSTONE_ORE)
		return simple("redstone_ore");
	if (block == DIAMOND_ORE)
		return simple("diamond_ore");
	if (block == DIRT_PATH)
		return simple("grass_path");
	if (block == MUD)
		return simple("mud");
	if (block == GOLD_BLOCK)
		return simple("gold_block");
	if (block == RAW_GOLD_BLOCK)
		return simple("raw_gold_block");
	if (block == LAPIS_BLOCK)
		return simple("lapis_block");
	if (block == REDSTONE_BLOCK)
		return simple("redstone_block");
	if (block == NETHERITE_BLOCK)
		return simple("netherite_block");
	if (block == CHISELLED_BOOKSHELF_NORTH || block == CHISELLED_BOOKSHELF_EAST ||
			block == CHISELLED_BOOKSHELF_SOUTH || block == CHISELLED_BOOKSHELF_WEST) {
		// The plain-block path has no per-placement properties, so use Rust's
		// default north-facing state. Explicit facings are handled below by the
		// property-aware converter.
		return state("chiseled_bookshelf", {{"direction", 2}, {"books_stored", 0}});
	}
	if (block == COARSE_DIRT)
		return state("dirt", {{"dirt_type", std::string("coarse")}});
	if (block == PODZOL)
		return state("dirt", {{"dirt_type", std::string("podzol")}});
	// Blocks whose Bedrock identifier is unchanged. Keep this table explicit so
	// Freeminer-only ids never turn into accidental vanilla names.
	for (const auto &[value,
				 name] : std::initializer_list<std::pair<Block, const char *>>{
				 /* stone variants are emitted with their stone_type state below */
				 {COBBLESTONE, "cobblestone"}, {STONE_BRICKS, "stonebrick"},
				 {BRICK, "brick_block"}, {SANDSTONE, "sandstone"},
				 {SMOOTH_SANDSTONE, "sandstone"}, {GLASS, "glass"},
				 {GLOWSTONE, "glowstone"}, {IRON_BLOCK, "iron_block"},
				 {MOSSY_COBBLESTONE, "mossy_cobblestone"},
				 {CHISELED_STONE_BRICKS, "stonebrick"},
				 {CRACKED_STONE_BRICKS, "stonebrick"}, {MOSSY_STONE_BRICKS, "stonebrick"},
				 {END_STONE_BRICKS, "end_bricks"}, {DEEPSLATE_BRICKS, "deepslate_bricks"},
				 {POLISHED_BLACKSTONE, "blackstone"},
				 {POLISHED_BLACKSTONE_BRICKS, "blackstone"},
				 {POLISHED_DEEPSLATE, "deepslate"}, {NETHERITE_BLOCK, "netherite_block"}})
		if (block == value)
			return simple(name);
	if (block == GRANITE)
		return state("stone", {{"stone_type", std::string("granite")}});
	if (block == POLISHED_GRANITE)
		return state("stone", {{"stone_type", std::string("granite_smooth")}});
	if (block == DIORITE)
		return state("stone", {{"stone_type", std::string("diorite")}});
	if (block == POLISHED_DIORITE)
		return state("stone", {{"stone_type", std::string("diorite_smooth")}});
	if (block == ANDESITE)
		return state("stone", {{"stone_type", std::string("andesite")}});
	if (block == POLISHED_ANDESITE)
		return state("stone", {{"stone_type", std::string("andesite_smooth")}});
	for (const auto &[value, wood] :
			std::initializer_list<std::pair<Block, const char *>>{{OAK_PLANKS, "oak"},
					{SPRUCE_PLANKS, "spruce"}, {JUNGLE_PLANKS, "jungle"},
					{ACACIA_PLANKS, "acacia"}, {DARK_OAK_PLANKS, "dark_oak"}})
		if (block == value)
			return state("planks", {{"wood_type", std::string(wood)}});
	if (block == ICE)
		return simple("ice");
	if (block == PACKED_ICE)
		return simple("packed_ice");
	if (block == BLUE_ICE)
		return simple("blue_ice");
	if (block == LAVA)
		return state("lava", {{"liquid_depth", 0}});
	if (block == POWDER_SNOW)
		return simple("powder_snow");
	if (block == AMETHYST_BLOCK)
		return simple("amethyst_block");
	if (block == BUDDING_AMETHYST)
		return simple("budding_amethyst");
	if (block == AMETHYST_CLUSTER)
		return simple("amethyst_cluster");
	if (block == SMALL_AMETHYST_BUD)
		return simple("small_amethyst_bud");
	if (block == MEDIUM_AMETHYST_BUD)
		return simple("medium_amethyst_bud");
	if (block == LARGE_AMETHYST_BUD)
		return simple("large_amethyst_bud");
	if (block == DRIPSTONE_BLOCK)
		return simple("dripstone_block");
	if (block == POINTED_DRIPSTONE)
		return simple("pointed_dripstone");
	if (block == GLOW_LICHEN)
		return simple("glow_lichen");
	if (block == SCULK_VEIN)
		return simple("sculk_vein");
	if (block == CAVE_VINES || block == CAVE_VINES_UNLIT || block == CAVE_VINES_PLANT ||
			block == CAVE_VINES_PLANT_LIT)
		return state("cave_vines", {{"growing_plant_age", 25}});
	if (block == RED_MUSHROOM_BLOCK || block == BROWN_MUSHROOM_BLOCK)
		return state(block == RED_MUSHROOM_BLOCK ? "red_mushroom_block"
												 : "brown_mushroom_block",
				{{"huge_mushroom_bits", 14}});
	if (block == RED_MUSHROOM)
		return simple("red_mushroom");
	if (block == BROWN_MUSHROOM)
		return simple("brown_mushroom");
	if (block == MUSHROOM_STEM)
		return state("mushroom_stem", {{"huge_mushroom_bits", 15}});
	const auto coral_color = [](const char *species) -> const char * {
		return std::string_view(species) == "tube"	   ? "blue"
			   : std::string_view(species) == "brain"  ? "pink"
			   : std::string_view(species) == "bubble" ? "purple"
			   : std::string_view(species) == "fire"   ? "red"
													   : "yellow";
	};
	for (const auto &[value, species,
				 dead] : std::initializer_list<std::tuple<Block, const char *, bool>>{
				 {TUBE_CORAL_BLOCK, "tube", false}, {BRAIN_CORAL_BLOCK, "brain", false},
				 {BUBBLE_CORAL_BLOCK, "bubble", false}, {FIRE_CORAL_BLOCK, "fire", false},
				 {HORN_CORAL_BLOCK, "horn", false}, {DEAD_TUBE_CORAL_BLOCK, "tube", true},
				 {DEAD_BRAIN_CORAL_BLOCK, "brain", true},
				 {DEAD_BUBBLE_CORAL_BLOCK, "bubble", true},
				 {DEAD_FIRE_CORAL_BLOCK, "fire", true},
				 {DEAD_HORN_CORAL_BLOCK, "horn", true}})
		if (block == value)
			return state(
					"coral_block", {{"coral_color", std::string(coral_color(species))},
										   {"dead_bit", dead}});
	for (const auto &[value, species] :
			std::initializer_list<std::pair<Block, const char *>>{{TUBE_CORAL, "tube"},
					{BRAIN_CORAL, "brain"}, {BUBBLE_CORAL, "bubble"},
					{FIRE_CORAL, "fire"}, {HORN_CORAL, "horn"}})
		if (block == value)
			return state("coral", {{"coral_color", std::string(coral_color(species))},
										  {"dead_bit", false}});
	for (const auto &[value, species] :
			std::initializer_list<std::pair<Block, const char *>>{
					{TUBE_CORAL_FAN, "tube"}, {BRAIN_CORAL_FAN, "brain"},
					{BUBBLE_CORAL_FAN, "bubble"}, {FIRE_CORAL_FAN, "fire"},
					{HORN_CORAL_FAN, "horn"}})
		if (block == value)
			return state("coral_fan", {{"coral_color", std::string(coral_color(species))},
											  {"coral_fan_direction", 0}});
	if (block == BIG_DRIPLEAF)
		return simple("big_dripleaf");
	if (block == BIG_DRIPLEAF_STEM)
		return simple("big_dripleaf_stem");
	if (block == SMALL_DRIPLEAF_LOWER || block == SMALL_DRIPLEAF_UPPER)
		return simple("small_dripleaf");
	if (block == MYCELIUM)
		return simple("mycelium");
	if (block == MOSS_CARPET)
		return simple("moss_carpet");
	if (block == SWEET_BERRY_BUSH)
		return state("sweet_berry_bush", {{"growth", 3}});
	if (block == PUMPKIN)
		return state("pumpkin", {{"direction", 0}});
	if (block == LILY_PAD)
		return simple("waterlily");
	if (block == CACTUS)
		return state("cactus", {{"age", 0}});
	if (block == SNOW_BLOCK)
		return simple("snow");
	if (block == SPONGE)
		return state("sponge", {{"sponge_type", std::string("dry")}});
	if (block == IRON_BARS)
		return simple("iron_bars");
	if (block == LADDER)
		return state("ladder", {{"facing_direction", 2}});
	if (block == SCAFFOLDING)
		return state("scaffolding", {{"structure_void", false}, {"stability", 0},
											{"stability_check", false}, {"tip", false}});
	if (block == CRAFTING_TABLE)
		return simple("crafting_table");
	if (block == NOTE_BLOCK)
		return simple("noteblock");
	if (block == BARREL)
		return state("barrel", {{"facing_direction", 2}, {"open_bit", false}});
	if (block == ANVIL || block == CHIPPED_ANVIL || block == DAMAGED_ANVIL)
		return state("anvil", {{"damage", block == ANVIL		   ? 0
										  : block == CHIPPED_ANVIL ? 1
																   : 2},
									  {"facing_direction", 2}});
	if (block == FERN)
		return state("double_plant",
				{{"double_plant_type", std::string("fern")}, {"upper_block_bit", false}});
	if (block == LARGE_FERN_LOWER || block == LARGE_FERN_UPPER)
		return state(
				"double_plant", {{"double_plant_type", std::string("fern")},
										{"upper_block_bit", block == LARGE_FERN_UPPER}});
	if (block == TINTED_GLASS)
		return simple("glass");
	if (block == LEVER)
		return state("lever", {{"facing_direction", 2}, {"open_bit", false}});
	if (block == CAULDRON)
		return state("cauldron",
				{{"cauldron_liquid", std::string("water")}, {"fill_level", 0}});
	if (block == BEDROCK)
		return simple("bedrock");
	if (block == BLACKSTONE)
		return simple("blackstone");
	if (block == END_STONE)
		return simple("end_stone");
	if (block == PRISMARINE)
		return state("prismarine", {{"prismarine_block_type", std::string("default")}});
	if (block == QUARTZ_BLOCK)
		return state("quartz_block", {{"chisel_type", std::string("default")}});
	if (block == NETHER_BRICK)
		return simple("nether_brick");
	if (block == RED_NETHER_BRICK || block == RED_NETHER_BRICKS)
		return simple("red_nether_brick");
	if (block == CRIMSON_PLANKS)
		return simple("crimson_planks");
	if (block == WARPED_PLANKS)
		return simple("warped_planks");
	if (block == CUT_SANDSTONE)
		return simple("cut_sandstone");
	if (block == SMOOTH_RED_SANDSTONE)
		return simple("smooth_red_sandstone");
	if (block == SMOOTH_SANDSTONE)
		return simple("smooth_sandstone");
	if (block == SMOOTH_STONE)
		return simple("smooth_stone");
	if (block == POLISHED_BASALT)
		return state("basalt", {{"pillar_axis", std::string("y")}});
	if (block == PURPUR_BLOCK)
		return state("purpur_block", {{"chisel_type", std::string("default")},
											 {"pillar_axis", std::string("y")}});
	if (block == PURPUR_PILLAR)
		return state("purpur_block", {{"chisel_type", std::string("lines")},
											 {"pillar_axis", std::string("y")}});
	if (block == QUARTZ_BRICKS)
		return simple("quartz_bricks");
	if (block == SMOOTH_QUARTZ)
		return simple("quartz_block");
	if (block == OAK_FENCE)
		return state("fence", {{"wood_type", std::string("oak")}});
	if (block == SPRUCE_FENCE || block == DARK_OAK_FENCE)
		return state("fence",
				{{"wood_type",
						std::string(block == SPRUCE_FENCE ? "spruce" : "dark_oak")}});
	if (block == OAK_PRESSURE_PLATE)
		return state("wooden_pressure_plate", {{"redstone_signal", 0}});
	if (block == RED_BED_NORTH_HEAD || block == RED_BED_NORTH_FOOT ||
			block == RED_BED_EAST_HEAD || block == RED_BED_EAST_FOOT ||
			block == RED_BED_SOUTH_HEAD || block == RED_BED_SOUTH_FOOT ||
			block == RED_BED_WEST_HEAD || block == RED_BED_WEST_FOOT) {
		const int direction =
				block == RED_BED_SOUTH_HEAD || block == RED_BED_SOUTH_FOOT	 ? 0
				: block == RED_BED_WEST_HEAD || block == RED_BED_WEST_FOOT	 ? 1
				: block == RED_BED_NORTH_HEAD || block == RED_BED_NORTH_FOOT ? 2
																			 : 3;
		const bool head = block == RED_BED_NORTH_HEAD || block == RED_BED_EAST_HEAD ||
						  block == RED_BED_SOUTH_HEAD || block == RED_BED_WEST_HEAD;
		return state("bed", {{"direction", direction}, {"head_piece_bit", head},
									{"occupied_bit", false}});
	}
	if (block == GREEN_STAINED_HARDENED_CLAY)
		return state("stained_hardened_clay", {{"color", std::string("green")}});
	if (block == OXIDIZED_COPPER)
		return simple("oxidized_copper");
	if (block == TUFF)
		return simple("tuff");
	if (block == COBBLED_DEEPSLATE)
		return simple("cobbled_deepslate");
	if (block == CHERRY_LOG)
		return state("cherry_log", {{"pillar_axis", std::string("y")}});
	if (block == CHERRY_LEAVES)
		return state("cherry_leaves", {{"persistent_bit", true}, {"update_bit", false}});
	if (block == FLOWERING_AZALEA_LEAVES)
		return state("azalea_leaves_flowered",
				{{"persistent_bit", true}, {"update_bit", false}});
	// Legacy Java light uses a maximum-level Bedrock light block, matching Rust.
	if (block == LIGHT)
		return state("light_block", {{"block_light_level", 15}});
	if (block == MELON)
		return simple("melon_block");
	if (block == WHITE_BED)
		return state("bed",
				{{"direction", 2}, {"head_piece_bit", false}, {"occupied_bit", false}});
	if (block == REDSTONE_LAMP)
		return simple("redstone_lamp");
	if (block == REDSTONE_WALL_TORCH)
		return simple("redstone_torch");
	if (block == EMPTY_FLOWER_POT)
		return state("flower_pot", {{"update_bit", false}});
	if (block == TERRACOTTA)
		return simple("hardened_clay");
	if (block == MANGROVE_LOG)
		return state("mangrove_log", {{"pillar_axis", std::string("y")}});
	if (block == MANGROVE_LEAVES)
		return state(
				"mangrove_leaves", {{"persistent_bit", true}, {"update_bit", false}});
	if (block == AZALEA_LEAVES)
		return state("azalea_leaves", {{"persistent_bit", true}, {"update_bit", false}});
	for (const auto &[value,
				 name] : std::initializer_list<std::pair<Block, const char *>>{
				 {LANTERN, "lantern"}, {SOUL_LANTERN, "soul_lantern"}, {SMOKER, "smoker"},
				 {COMPOSTER, "composter"}, {HOPPER, "hopper"},
				 {BLAST_FURNACE, "blast_furnace"}, {DISPENSER, "dispenser"},
				 {GRINDSTONE, "grindstone"},
				 {POLISHED_BLACKSTONE_SLAB, "polished_blackstone_slab"},
				 {CHISELED_QUARTZ_BLOCK, "chiseled_quartz_block"},
				 {SNOWY_GRASS_BLOCK, "snowy_grass_block"}, {SNOWY_PODZOL, "snowy_podzol"},
				 {WARPED_STAIRS, "warped_stairs"}, {WARPED_TRAPDOOR, "warped_trapdoor"},
				 {WARPED_SLAB, "warped_slab"},
				 {STRIPPED_WARPED_STEM, "stripped_warped_stem"},
				 {STRIPPED_WARPED_HYPHAE, "stripped_warped_hyphae"},
				 {OBSIDIAN, "obsidian"}, {DEEPSLATE_COAL_ORE, "deepslate_coal_ore"},
				 {DEEPSLATE_IRON_ORE, "deepslate_iron_ore"},
				 {DEEPSLATE_COPPER_ORE, "deepslate_copper_ore"},
				 {DEEPSLATE_GOLD_ORE, "deepslate_gold_ore"},
				 {DEEPSLATE_REDSTONE_ORE, "deepslate_redstone_ore"},
				 {DEEPSLATE_LAPIS_ORE, "deepslate_lapis_ore"},
				 {DEEPSLATE_DIAMOND_ORE, "deepslate_diamond_ore"}, {CALCITE, "calcite"},
				 {BASALT, "basalt"}, {SMOOTH_BASALT, "smooth_basalt"},
				 {SPORE_BLOSSOM, "spore_blossom"}, {AZALEA, "azalea"},
				 {FLOWERING_AZALEA, "flowering_azalea"}, {SHROOMLIGHT, "shroomlight"},
				 {SCULK, "sculk"}, {SCULK_CATALYST, "sculk_catalyst"},
				 {SCULK_SENSOR, "sculk_sensor"}, {SCULK_SHRIEKER, "sculk_shrieker"},
				 {GREEN_CARPET, "green_carpet"}, {LIGHT_BLUE_CARPET, "light_blue_carpet"},
				 {LIGHT_GRAY_CARPET, "light_gray_carpet"}})
		if (block == value)
			return simple(name);
	if (block == LECTERN)
		return state("lectern",
				{{"direction", 2}, {"minecraft:cardinal_direction", std::string("north")},
						{"occupied", false}, {"powered_bit", false}});
	if (block == CAKE)
		return state("cake", {{"bite_counter", 0}});
	if (block == LOOM)
		return state("loom", {{"direction", 2}});
	if (block == SMITHING_TABLE)
		return simple("smithing_table");
	if (block == SOUL_SAND)
		return simple("soul_sand");
	if (block == SNOW_LAYER)
		return state("snow_layer", {{"height", 0}, {"covered_bit", false}});
	if (block == OAK_TRAPDOOR || block == DARK_OAK_TRAPDOOR || block == SPRUCE_TRAPDOOR ||
			block == BIRCH_TRAPDOOR)
		return simple(block == OAK_TRAPDOOR		   ? "trapdoor"
					  : block == DARK_OAK_TRAPDOOR ? "dark_oak_trapdoor"
					  : block == SPRUCE_TRAPDOOR   ? "spruce_trapdoor"
												   : "birch_trapdoor");
	if (block == OAK_TRAPDOOR_OPEN_NORTH || block == OAK_TRAPDOOR_OPEN_SOUTH ||
			block == OAK_TRAPDOOR_OPEN_EAST || block == OAK_TRAPDOOR_OPEN_WEST)
		return state("trapdoor", {{"direction", block == OAK_TRAPDOOR_OPEN_EAST	   ? 0
												: block == OAK_TRAPDOOR_OPEN_WEST  ? 1
												: block == OAK_TRAPDOOR_OPEN_SOUTH ? 2
																				   : 3},
										 {"open_bit", true}, {"upside_down_bit", false}});
	if (block == OAK_SLAB || block == OAK_SLAB_TOP)
		return state("wooden_slab", {{"wood_type", std::string("oak")},
											{"top_slot_bit", block == OAK_SLAB_TOP}});
	if (block == SPRUCE_SLAB || block == DARK_OAK_SLAB)
		return state("wooden_slab",
				{{"wood_type", std::string(block == SPRUCE_SLAB ? "spruce" : "dark_oak")},
						{"top_slot_bit", false}});
	if (block == SMOOTH_STONE_SLAB)
		return state(
				"stone_block_slab", {{"stone_slab_type", std::string("smooth_stone")},
											{"top_slot_bit", false}});
	if (block == STONE_BLOCK_SLAB)
		return state("stone_block_slab4",
				{{"stone_slab_type_4", std::string("stone")}, {"top_slot_bit", false}});
	if (block == STONE_BRICK_SLAB)
		return state("stone_block_slab", {{"stone_slab_type", std::string("stone_brick")},
												 {"top_slot_bit", false}});
	if (block == BRICK_SLAB)
		return state("stone_block_slab",
				{{"stone_slab_type", std::string("brick")}, {"top_slot_bit", false}});
	if (block == QUARTZ_SLAB_TOP)
		return state("stone_block_slab",
				{{"stone_slab_type", std::string("quartz")}, {"top_slot_bit", true}});
	if (block == MUD_BRICK_SLAB)
		return simple("mud_brick_slab");
	if (block == OAK_STAIRS)
		return simple("oak_stairs");
	if (block == SPRUCE_STAIRS)
		return simple("spruce_stairs");
	if (block == DARK_OAK_STAIRS)
		return simple("dark_oak_stairs");
	if (block == COBBLESTONE_STAIRS)
		return simple("cobblestone_stairs");
	if (block == BRICK_STAIRS)
		return simple("brick_stairs");
	if (block == STONE_BRICK_STAIRS)
		return simple("stone_brick_stairs");
	if (block == NETHER_BRICK_STAIRS)
		return simple("nether_brick_stairs");
	if (block == QUARTZ_STAIRS)
		return simple("quartz_stairs");
	if (block == ANDESITE_STAIRS)
		return simple("andesite_stairs");
	if (block == RED_NETHER_BRICK_STAIRS)
		return simple("red_nether_brick_stairs");
	if (block == MOSSY_COBBLESTONE_STAIRS)
		return simple("mossy_cobblestone_stairs");
	if (block == MOSSY_STONE_BRICK_STAIRS)
		return simple("mossy_stone_brick_stairs");
	if (block == DEEPSLATE_BRICK_STAIRS)
		return simple("deepslate_brick_stairs");
	if (block == POLISHED_DEEPSLATE_STAIRS)
		return simple("polished_deepslate_stairs");
	if (block == MUD_BRICK_STAIRS)
		return simple("mud_brick_stairs");
	if (block == POLISHED_BLACKSTONE_BRICK_STAIRS)
		return simple("polished_blackstone_brick_stairs");
	if (block == POLISHED_GRANITE_STAIRS)
		return simple("polished_granite_stairs");
	if (block == END_STONE_BRICK_STAIRS)
		return simple("end_brick_stairs");
	if (block == POLISHED_DIORITE_STAIRS)
		return simple("polished_diorite_stairs");
	if (block == SMOOTH_SANDSTONE_STAIRS)
		return simple("smooth_sandstone_stairs");
	if (block == POLISHED_ANDESITE_STAIRS)
		return simple("polished_andesite_stairs");
	if (block == WAXED_CUT_COPPER_STAIRS)
		return simple("waxed_cut_copper_stairs");
	if (block == WAXED_EXPOSED_CUT_COPPER_STAIRS)
		return simple("waxed_exposed_cut_copper_stairs");
	if (block == WAXED_OXIDIZED_CUT_COPPER_STAIRS)
		return simple("waxed_oxidized_cut_copper_stairs");
	if (block == COBBLESTONE_WALL)
		return state(
				"cobblestone_wall", {{"wall_block_type", std::string("cobblestone")}});
	if (block == ANDESITE_WALL)
		return state("cobblestone_wall", {{"wall_block_type", std::string("andesite")}});
	if (block == STONE_BRICK_WALL)
		return state(
				"cobblestone_wall", {{"wall_block_type", std::string("stone_brick")}});
	if (block == BRICK_WALL)
		return state("cobblestone_wall", {{"wall_block_type", std::string("brick")}});
	if (block == MAGMA_BLOCK)
		return simple("magma");
	if (block == WATER_CAULDRON)
		return state("cauldron",
				{{"cauldron_liquid", std::string("water")}, {"fill_level", 6}});
	if (block == SIGN)
		return state("standing_sign", {{"ground_sign_direction", 0}});
	if (block == STEEL_SIGN || block == TEXT_SIGN_SMALL || block == TEXT_SIGN_MEDIUM ||
			block == TEXT_SIGN_LARGE)
		return state("standing_sign", {{"ground_sign_direction", 0}});
	if (block == WHITE_WALL_BANNER)
		return state("wall_banner", {{"facing_direction", 2}});
	if (block == BLUE_WALL_BANNER)
		return state("wall_banner", {{"facing_direction", 2}});
	if (block == BLACK_WALL_BANNER)
		return state("wall_banner", {{"facing_direction", 2}});
	if (block == RED_WALL_BANNER)
		return state("wall_banner", {{"facing_direction", 2}});
	if (block == GREEN_WALL_BANNER)
		return state("wall_banner", {{"facing_direction", 2}});
	if (block == LIGHT_GRAY_WALL_BANNER)
		return state("wall_banner", {{"facing_direction", 2}});
	return simple("unknown");
}

BedrockBlock to_bedrock_block(const Block &block, std::string_view canonical_name)
{
	auto mapped = to_bedrock_block(block);
	if (mapped.name != "minecraft:unknown" || canonical_name.empty())
		return mapped;
	return simple(std::string(renamed(canonical_name)));
}

static BedrockBlock convert_block_with_properties(
		const BlockWithProperties &value, std::optional<std::string_view> canonical_name)
{
	auto out = canonical_name ? to_bedrock_block(value.block, *canonical_name)
							  : to_bedrock_block(value.block);
	const auto defaults = value.block.properties();
	const BlockProperties empty_properties;
	const auto &properties = value.properties ? value.property_values()
							 : defaults		  ? *defaults
											  : empty_properties;
	const auto prop = [&](const char *key) -> const std::string * {
		const auto it = properties.find(key);
		return it == properties.end() ? nullptr : &it->second;
	};
	const auto string_prop = [&](const char *key, const char *fallback) {
		const auto *v = prop(key);
		return v ? std::string_view(*v) : std::string_view(fallback);
	};
	const auto is_true = [&](const char *key) {
		return string_prop(key, "false") == "true";
	};
	const auto int_prop = [&](const char *key, int fallback) {
		const auto *v = prop(key);
		if (!v)
			return fallback;
		int parsed = 0;
		const auto [end, error] =
				std::from_chars(v->data(), v->data() + v->size(), parsed);
		return error == std::errc{} && end == v->data() + v->size() ? parsed : fallback;
	};
	const auto set = [&](const char *key, BedrockStateValue state_value) {
		out.states.insert_or_assign(key, std::move(state_value));
	};
	const auto has_suffix = [](std::string_view s, std::string_view suffix) {
		return s.size() >= suffix.size() && s.substr(s.size() - suffix.size()) == suffix;
	};
	const auto bedrock_name = [&]() -> std::string_view {
		constexpr std::string_view prefix = "minecraft:";
		return out.name.compare(0, prefix.size(), prefix) == 0
					   ? std::string_view(out.name).substr(prefix.size())
					   : std::string_view(out.name);
	};
	const auto facing_weirdo = [&]() {
		const auto facing = string_prop("facing", "north");
		return facing == "east" ? 0 : facing == "west" ? 1 : facing == "south" ? 2 : 3;
	};
	const auto facing_cardinal = [&]() {
		const auto facing =
				string_prop("facing", "south"); // Bedrock: south, west, north, east.
		return facing == "south" ? 0 : facing == "west" ? 1 : facing == "north" ? 2 : 3;
	};
	const auto facing_direction = [&](const char *fallback = "up") {
		const auto facing = string_prop(
				"facing", fallback); // Bedrock: down, up, north, south, west, east.
		return facing == "down"	   ? 0
			   : facing == "north" ? 2
			   : facing == "south" ? 3
			   : facing == "west"  ? 4
			   : facing == "east"  ? 5
								   : 1;
	};
	const auto name = bedrock_name();
	// State-bearing blocks whose Bedrock identifiers or state schemas differ
	// from the basic one-to-one block mapping. Keep this name based so custom
	// block registries receive the same conversion as the built-in palette.
	if (name == "anvil" || name == "chipped_anvil" || name == "damaged_anvil" ||
			name == "chest" || name == "trapped_chest" || name == "ender_chest") {
		set("minecraft:cardinal_direction", std::string(string_prop("facing", "north")));
		return out;
	}
	if (name == "furnace" || name == "blast_furnace" || name == "smoker") {
		if (is_true("lit"))
			out.name = "minecraft:lit_" + std::string(name);
		set("minecraft:cardinal_direction", std::string(string_prop("facing", "north")));
		return out;
	}
	if (name == "lectern") {
		set("minecraft:cardinal_direction", std::string(string_prop("facing", "north")));
		set("powered_bit", is_true("powered"));
		return out;
	}
	if (name == "pumpkin") {
		set("minecraft:cardinal_direction", std::string("north"));
		return out;
	}
	if (name.ends_with("_glazed_terracotta")) {
		set("facing_direction", facing_direction("north"));
		return out;
	}
	if (has_suffix(name, "_wall_banner") || has_suffix(name, "_wall_sign") ||
			name == "ladder") {
		if (has_suffix(name, "_wall_banner"))
			out.name = "minecraft:wall_banner";
		set("facing_direction", facing_direction("north"));
		return out;
	}
	if (has_suffix(name, "_coral_wall_fan")) {
		const auto facing = string_prop("facing", "south");
		const int direction = facing == "west"	  ? 0
							  : facing == "east"  ? 1
							  : facing == "north" ? 2
												  : 3;
		set("coral_direction", direction);
		return out;
	}
	if (has_suffix(name, "_coral_fan")) {
		set("coral_fan_direction", 0);
		return out;
	}
	if (has_suffix(name, "_leaves")) {
		set("persistent_bit", true);
		set("update_bit", false);
		return out;
	}
	if (has_suffix(name, "_hyphae") || name == "crimson_stem" || name == "warped_stem" ||
			name == "polished_basalt" || name == "deepslate" || name == "quartz_pillar" ||
			name == "purpur_pillar" || name == "hay_block" || name == "bone_block" ||
			name == "bamboo_block" || name == "stripped_bamboo_block" ||
			name == "ochre_froglight" || name == "pearlescent_froglight" ||
			name == "verdant_froglight") {
		const auto axis = string_prop("axis", "y");
		set("pillar_axis", std::string(axis == "x" || axis == "z" ? axis : "y"));
		if (name == "hay_block" || name == "bone_block")
			set("deprecated", 0);
		return out;
	}
	if (name == "bubble_column") {
		set("drag_down", is_true("drag"));
		return out;
	}
	if (name == "chiseled_quartz_block" || name == "purpur_block" ||
			name == "quartz_block" || name == "smooth_quartz") {
		set("pillar_axis", std::string("y"));
		return out;
	}
	if (name == "lantern" || name == "soul_lantern") {
		set("hanging", is_true("hanging"));
		return out;
	}
	if (name == "water" || name == "lava") {
		const int level = std::clamp(int_prop("level", 0), 0, 15);
		if (level != 0)
			out.name = "minecraft:flowing_" + std::string(name);
		set("liquid_depth", level);
		return out;
	}
	if (name == "dispenser" || name == "dropper") {
		set("facing_direction", facing_direction("north"));
		set("triggered_bit", is_true("triggered"));
		return out;
	}
	if (name == "hopper") {
		set("facing_direction", facing_direction("down"));
		// Bedrock's toggle_bit means locked/powered; Java's enabled flag is the inverse.
		set("toggle_bit", string_prop("enabled", "true") != "true");
		return out;
	}
	if (name == "lightning_rod") {
		set("facing_direction", facing_direction());
		set("powered_bit", is_true("powered"));
		return out;
	}
	if (name == "end_rod") {
		const auto facing = string_prop("facing", "up");
		const int direction = facing == "down"	  ? 0
							  : facing == "north" ? 3
							  : facing == "south" ? 2
							  : facing == "west"  ? 5
							  : facing == "east"  ? 4
												  : 1;
		set("facing_direction", direction);
		return out;
	}
	if (name == "bedrock") {
		set("infiniburn_bit", false);
		return out;
	}
	if (name == "brewing_stand") {
		set("brewing_stand_slot_a_bit", is_true("has_bottle_0"));
		set("brewing_stand_slot_b_bit", is_true("has_bottle_1"));
		set("brewing_stand_slot_c_bit", is_true("has_bottle_2"));
		return out;
	}
	if (name == "cake") {
		set("bite_counter", std::clamp(int_prop("bites", 0), 0, 6));
		return out;
	}
	if (name == "cauldron" || name == "water_cauldron" ||
			value.block == block_definitions::WATER_CAULDRON) {
		const bool water_cauldron =
				name == "water_cauldron" ||
				value.block == block_definitions::WATER_CAULDRON ||
				(canonical_name &&
						canonical_name->substr(
								canonical_name->rfind(':') == std::string_view::npos
										? 0
										: canonical_name->rfind(':') + 1) ==
								"water_cauldron");
		set("cauldron_liquid", std::string("water"));
		const int level = int_prop("level", water_cauldron ? 3 : 0);
		set("fill_level", water_cauldron ? (level == 2 ? 4 : level == 3 ? 6 : 3) : 0);
		return out;
	}
	if (name == "cactus" || name == "fire" || name == "sugar_cane" || name == "reeds") {
		set("age", std::clamp(int_prop("age", 0), 0, 15));
		return out;
	}
	if (name == "tall_grass" || name == "large_fern" || name == "sunflower" ||
			name == "lilac" || name == "rose_bush" || name == "peony") {
		set("upper_block_bit", string_prop("half", "lower") == "upper");
		return out;
	}
	if (name == "seagrass") {
		const auto half = prop("half");
		const auto type =
				value.block == block_definitions::TALL_SEAGRASS_TOP		 ? "double_top"
				: value.block == block_definitions::TALL_SEAGRASS_BOTTOM ? "double_bot"
				: !half													 ? "default"
				: string_prop("half", "lower") == "upper"				 ? "double_top"
																		 : "double_bot";
		set("sea_grass_type", std::string(type));
		return out;
	}
	if (name == "tall_seagrass") {
		out.name = "minecraft:seagrass";
		set("sea_grass_type",
				std::string(string_prop("half", "lower") == "upper" ? "double_top"
																	: "double_bot"));
		return out;
	}
	if (name == "sea_pickle") {
		set("cluster_count", std::clamp(int_prop("pickles", 1) - 1, 0, 3));
		set("dead_bit", string_prop("waterlogged", "true") != "true");
		return out;
	}
	if (name == "beetroot") {
		constexpr std::array<int, 4> growth{0, 2, 4, 7};
		const int age = std::clamp(int_prop("age", 3), 0, 3);
		set("growth", growth[static_cast<std::size_t>(age)]);
		return out;
	}
	if (name == "sweet_berry_bush") {
		set("growth", std::max(0, int_prop("age", 0)));
		return out;
	}
	if (name == "red_mushroom_block" || name == "brown_mushroom_block" ||
			name == "mushroom_stem") {
		constexpr std::array<int, 64> cap_bits{
				{0, 14, 6, 6, 2, 2, 3, 3, 8, 8, 9, 9, 2, 2, 3, 3, 5, 5, 6, 6, 2, 2, 3, 3,
						8, 8, 9, 9, 2, 2, 3, 3, 4, 4, 4, 4, 1, 1, 1, 1, 7, 7, 7, 7, 1, 1,
						1, 1, 4, 4, 4, 4, 1, 1, 1, 1, 7, 7, 7, 7, 1, 1, 14, 14}};
		constexpr std::array<int, 64> stem_bits{{0, 15, 10, 15, 10, 15, 10, 15, 10, 15,
				10, 15, 10, 15, 10, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15,
				15, 15, 15, 15, 10, 15, 10, 15, 10, 15, 10, 15, 10, 15, 10, 15, 10, 15,
				10, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15}};
		constexpr const char *faces[] = {"down", "east", "north", "south", "up", "west"};
		int face_mask = 0;
		for (int i = 0; i < 6; ++i)
			if (string_prop(faces[i], "true") != "false")
				face_mask |= 1 << i;
		const auto &table = name == "mushroom_stem" ? stem_bits : cap_bits;
		set("huge_mushroom_bits", table[face_mask]);
		return out;
	}
	if (name == "composter") {
		set("composter_fill_level", std::clamp(int_prop("level", 0), 0, 8));
		return out;
	}
	if (name == "farmland") {
		set("moisturized_amount", std::clamp(int_prop("moisture", 7), 0, 7));
		return out;
	}
	if (name == "grindstone") {
		const auto face = string_prop("face", "wall");
		set("attachment", std::string(face == "floor"	  ? "standing"
									  : face == "ceiling" ? "hanging"
														  : "side"));
		set("direction", facing_cardinal());
		return out;
	}
	if (name == "loom") {
		set("direction", facing_cardinal());
		return out;
	}
	if (name == "tripwire_hook") {
		set("attached_bit", is_true("attached"));
		set("direction", facing_cardinal());
		set("powered_bit", is_true("powered"));
		return out;
	}
	if (name == "tripwire") {
		set("attached_bit", false);
		set("disarmed_bit", false);
		set("powered_bit", false);
		set("suspended_bit", false);
		return out;
	}
	if (name == "kelp" || name == "kelp_plant") {
		if (name == "kelp_plant")
			out.name = "minecraft:kelp";
		set("kelp_age", int_prop("age", name == "kelp_plant" ? 0 : 25));
		return out;
	}
	if (name == "lever") {
		const auto face = string_prop("face", "wall");
		const auto facing = string_prop("facing", "north");
		const bool ns = facing == "north" || facing == "south";
		const auto direction = face == "floor" ? (ns ? "up_north_south" : "up_east_west")
							   : face == "ceiling"
									   ? (ns ? "down_north_south" : "down_east_west")
									   : facing.data();
		const bool flipped = face != "wall" && (facing == "south" || facing == "east");
		set("lever_direction", std::string(direction));
		set("open_bit", is_true("powered") != flipped);
		return out;
	}
	if (name == "powered_rail") {
		const auto shape = string_prop("shape", "north_south");
		const int direction = shape == "east_west"		   ? 1
							  : shape == "ascending_east"  ? 2
							  : shape == "ascending_west"  ? 3
							  : shape == "ascending_north" ? 4
							  : shape == "ascending_south" ? 5
														   : 0;
		out.name = "minecraft:golden_rail";
		set("rail_data_bit", is_true("powered"));
		set("rail_direction", direction);
		return out;
	}
	if (name == "redstone_torch" || name == "redstone_wall_torch" || name == "torch" ||
			name == "wall_torch") {
		const bool redstone = name.rfind("redstone", 0) == 0;
		const bool wall = has_suffix(name, "wall_torch") ||
						  value.block == block_definitions::REDSTONE_WALL_TORCH;
		if (redstone && string_prop("lit", "true") != "true")
			out.name = "minecraft:unlit_redstone_torch";
		const auto facing = string_prop("facing", "north");
		const auto direction = wall ? (facing == "south"		 ? "north"
											  : facing == "east" ? "west"
											  : facing == "west" ? "east"
																 : "south")
									: "top";
		set("torch_facing_direction", std::string(direction));
		return out;
	}
	if ((name == "redstone_lamp" || name == "redstone_ore" ||
				name == "deepslate_redstone_ore") &&
			is_true("lit")) {
		out.name = "minecraft:lit_" + std::string(name);
		out.states.clear();
		return out;
	}
	if (name == "light") {
		out.name = "minecraft:light_block_" +
				   std::to_string(std::clamp(int_prop("level", 15), 0, 15));
		out.states.clear();
		return out;
	}
	if (name == "scaffolding") {
		set("stability", std::clamp(int_prop("distance", 7), 0, 7));
		set("stability_check", true);
		return out;
	}
	if (name == "sculk_catalyst") {
		set("bloom", is_true("bloom"));
		return out;
	}
	if (name == "sculk_sensor") {
		const auto phase = string_prop("sculk_sensor_phase", "inactive");
		set("sculk_sensor_phase", phase == "active" ? 1 : phase == "cooldown" ? 2 : 0);
		return out;
	}
	if (name == "sculk_shrieker") {
		set("active", is_true("shrieking"));
		set("can_summon", is_true("can_summon"));
		return out;
	}
	if ((VINE.id() != AIR.id() && value.block == VINE) || name == "vine") {
		int bits = 0;
		constexpr std::array<std::pair<const char *, int>, 4> faces{
				{{"south", 1}, {"west", 2}, {"north", 4}, {"east", 8}}};
		for (const auto &[face, bit] : faces)
			if (is_true(face))
				bits |= bit;
		return state("vine", {{"vine_direction_bits", bits}});
	}
	if (name == "fence_gate" || has_suffix(name, "_fence_gate")) {
		set("minecraft:cardinal_direction", std::string(string_prop("facing", "north")));
		set("open_bit", is_true("open"));
		set("in_wall_bit", is_true("in_wall"));
		return out;
	}
	if (has_suffix(name, "_button")) {
		const auto face = string_prop("face", "wall");
		const int direction = face == "floor"	  ? 1
							  : face == "ceiling" ? 0
												  : facing_direction("north");
		set("button_pressed_bit", is_true("powered"));
		set("facing_direction", direction);
		return out;
	}
	if (has_suffix(name, "_pressure_plate")) {
		set("redstone_signal", is_true("powered") ? 15 : 0);
		return out;
	}

	if (value.block == block_definitions::CAVE_VINES ||
			value.block == block_definitions::CAVE_VINES_UNLIT ||
			value.block == block_definitions::CAVE_VINES_PLANT ||
			value.block == block_definitions::CAVE_VINES_PLANT_LIT) {
		const bool head = value.block == block_definitions::CAVE_VINES ||
						  value.block == block_definitions::CAVE_VINES_UNLIT;
		const auto vine_name = is_true("berries")
									   ? (head ? "cave_vines_head_with_berries"
											   : "cave_vines_body_with_berries")
									   : "cave_vines";
		return state(vine_name, {{"growing_plant_age", head ? int_prop("age", 0) : 0}});
	}
	// `snow_block` is renamed to Bedrock's full snow block id `snow`; only
	// Java's `snow` (the thin snow layer) should become `snow_layer`.
	const bool java_snow_layer = [&]() {
		if (!canonical_name)
			return name == "snow" && value.block != block_definitions::SNOW_BLOCK;
		auto java_name = *canonical_name;
		if (const auto separator = java_name.rfind(':');
				separator != std::string_view::npos)
			java_name.remove_prefix(separator + 1);
		return java_name == "snow";
	}();
	if (value.block == block_definitions::SNOW_LAYER || name == "snow_layer" ||
			java_snow_layer) {
		const auto layers = std::clamp(int_prop("layers", 1), 1, 8);
		return state("snow_layer", {{"height", layers - 1}, {"covered_bit", false}});
	}
	if (has_suffix(name, "_stairs")) {
		std::string_view java_name = name;
		if (canonical_name) {
			java_name = *canonical_name;
			if (const auto separator = java_name.rfind(':');
					separator != std::string_view::npos)
				java_name.remove_prefix(separator + 1);
		}
		if (java_name == "stone_stairs")
			out.name = "minecraft:normal_stone_stairs";
		else if (java_name == "cobblestone_stairs")
			out.name = "minecraft:stone_stairs";
		set("weirdo_direction", facing_weirdo());
		set("upside_down_bit", string_prop("half", "bottom") == "top");
		return out;
	}
	if (name == "barrel") {
		set("facing_direction", facing_direction("north"));
		set("open_bit", is_true("open"));
		return out;
	}
	if (name == "amethyst_cluster" || name == "small_amethyst_bud" ||
			name == "medium_amethyst_bud" || name == "large_amethyst_bud") {
		set("minecraft:block_face", std::string(string_prop("facing", "up")));
		return out;
	}
	if (name == "daylight_detector") {
		if (is_true("inverted")) {
			out.name = "minecraft:daylight_detector_inverted";
			out.states.clear();
		}
		set("redstone_signal", int_prop("power", 0));
		return out;
	}
	if (name == "redstone_lamp" && is_true("lit"))
		return simple("lit_redstone_lamp");
	if (value.block == block_definitions::REDSTONE_WALL_TORCH) {
		const auto facing = string_prop("facing", "north");
		const auto mounted = facing == "north"	 ? "south"
							 : facing == "south" ? "north"
							 : facing == "east"	 ? "west"
							 : facing == "west"	 ? "east"
												 : "south";
		return state(
				"redstone_torch", {{"torch_facing_direction", std::string(mounted)}});
	}
	if (has_suffix(name, "_slab") || name == "wooden_slab") {
		const auto type = string_prop("type", "bottom");
		std::string_view slab_name = name;
		if (canonical_name) {
			slab_name = *canonical_name;
			if (const auto separator = slab_name.rfind(':');
					separator != std::string_view::npos)
				slab_name.remove_prefix(separator + 1);
		}
		out.states.clear();
		if (type == "double") {
			const auto renamed_name = renamed(slab_name);
			if (has_suffix(renamed_name, "cut_copper_slab")) {
				const auto prefix = renamed_name.substr(
						renamed_name.size() - std::string_view("cut_copper_slab").size());
				out.name = "minecraft:" + std::string(prefix) + "double_cut_copper_slab";
			} else {
				const auto base = renamed_name.substr(0, renamed_name.size() - 5);
				out.name = "minecraft:" + std::string(base) + "_double_slab";
			}
		} else {
			out.name = "minecraft:" + std::string(renamed(slab_name));
		}
		set("minecraft:vertical_half", std::string(type == "top" ? "top" : "bottom"));
		return out;
	}
	if (name == "chain" || name == "iron_chain" || has_suffix(name, "_log") ||
			has_suffix(name, "_wood") || name == "basalt") {
		const auto axis = string_prop("axis", "y");
		set("pillar_axis", std::string(axis));
		return out;
	}
	if (name == "wooden_door" || has_suffix(name, "_door")) {
		const auto facing = string_prop("facing", "north");
		const int direction = facing == "east"	  ? 0
							  : facing == "south" ? 1
							  : facing == "west"  ? 2
												  : 3;
		set("upper_block_bit", string_prop("half", "lower") == "upper");
		set("minecraft:cardinal_direction", std::string(direction == 0	 ? "south"
														: direction == 1 ? "west"
														: direction == 2 ? "north"
																		 : "east"));
		set("door_hinge_bit", string_prop("hinge", "left") == "right");
		set("open_bit", is_true("open"));
		return out;
	}
	if (name == "trapdoor" || has_suffix(name, "_trapdoor")) {
		set("direction", facing_weirdo());
		set("open_bit", is_true("open"));
		set("upside_down_bit", string_prop("half", "bottom") == "top");
		return out;
	}
	if (name == "bed") {
		set("direction", facing_cardinal());
		set("head_piece_bit", string_prop("part", "foot") == "head");
		set("occupied_bit", is_true("occupied"));
		return out;
	}
	if (name == "rail") {
		const auto shape = string_prop("shape", "north_south");
		const int direction = shape == "east_west"		   ? 1
							  : shape == "ascending_east"  ? 2
							  : shape == "ascending_west"  ? 3
							  : shape == "ascending_north" ? 4
							  : shape == "ascending_south" ? 5
							  : shape == "south_east"	   ? 6
							  : shape == "south_west"	   ? 7
							  : shape == "north_west"	   ? 8
							  : shape == "north_east"	   ? 9
														   : 0;
		set("rail_direction", direction);
		return out;
	}
	if (name == "wall_banner") {
		const auto facing = string_prop("facing", "north");
		set("facing_direction", facing == "south"  ? 3
								: facing == "west" ? 4
								: facing == "east" ? 5
												   : 2);
		return out;
	}
	if (name == "redstone_torch" && prop("facing")) {
		const auto facing = string_prop("facing", "north");
		const auto mounted = facing == "north"	 ? "south"
							 : facing == "south" ? "north"
							 : facing == "east"	 ? "west"
												 : "east";
		set("torch_facing_direction", std::string(mounted));
		return out;
	}
	if (name == "wheat" || name == "carrots" || name == "potatoes") {
		set("growth", std::clamp(int_prop("age", 0), 0, 7));
		return out;
	}
	if (name == "double_plant") {
		set("upper_block_bit", string_prop("half", "lower") == "upper");
		return out;
	}
	if (name == "standing_sign" || name == "sign") {
		// The built-in sign block already arrives with this Bedrock identifier.
		out.name = "minecraft:standing_sign";
		set("ground_sign_direction", ((int_prop("rotation", 0) % 16) + 16) % 16);
		return out;
	}
	if (name == "chiseled_bookshelf") {
		int occupied_slots = 0;
		for (int i = 0; i < 6; ++i) {
			const auto key = "slot_" + std::to_string(i) + "_occupied";
			const auto it = properties.find(key);
			if (it != properties.end() && it->second == "true")
				occupied_slots |= 1 << i;
		}
		set("direction", facing_cardinal());
		set("books_stored", occupied_slots);
		return out;
	}
	if (has_suffix(name, "_wall")) {
		out.states.clear();
		for (const auto *side : {"east", "north", "south", "west"}) {
			const auto connection = string_prop(side, "none");
			set((std::string("wall_connection_type_") + side).c_str(),
					std::string(connection == "low"	   ? "short"
								: connection == "tall" ? "tall"
													   : "none"));
		}
		set("wall_post_bit", string_prop("up", "true") != "false");
		return out;
	}
	if (name == "pointed_dripstone") {
		const auto thickness = string_prop("thickness", "tip");
		set("dripstone_thickness",
				std::string(thickness == "tip_merge" ? "merge" : thickness));
		set("hanging", string_prop("vertical_direction", "up") == "down");
		return out;
	}
	if (name == "glow_lichen" || name == "sculk_vein") {
		int bits = 0;
		constexpr const char *faces[] = {"down", "up", "south", "west", "north", "east"};
		for (int i = 0; i < 6; ++i)
			if (is_true(faces[i]))
				bits |= 1 << i;
		set("multi_face_direction_bits", bits ? bits : 1);
		return out;
	}
	if (name == "big_dripleaf" || name == "big_dripleaf_stem") {
		const bool is_head = name == "big_dripleaf";
		const auto tilt = string_prop("tilt", "none");
		out.name = "minecraft:big_dripleaf";
		set("big_dripleaf_head", is_head);
		set("big_dripleaf_tilt",
				std::string(tilt == "full" && is_head		? "full_tilt"
							: tilt == "partial" && is_head	? "partial_tilt"
							: tilt == "unstable" && is_head ? "unstable"
															: "none"));
		set("minecraft:cardinal_direction", std::string(string_prop("facing", "north")));
		return out;
	}
	if (name == "small_dripleaf") {
		out.name = "minecraft:small_dripleaf_block";
		const auto facing = string_prop("facing", "north");
		const auto turned = facing == "east"	? "north"
							: facing == "south" ? "east"
							: facing == "west"	? "south"
												: "west";
		set("minecraft:cardinal_direction", std::string(turned));
		set("upper_block_bit", value.block == block_definitions::SMALL_DRIPLEAF_UPPER ||
									   string_prop("half", "lower") == "upper");
		return out;
	}
	return out;
}

BedrockBlock to_bedrock_block_with_properties(const BlockWithProperties &value)
{
	return convert_block_with_properties(value, std::nullopt);
}

BedrockBlock to_bedrock_block_with_properties(
		const BlockWithProperties &value, std::string_view canonical_name)
{
	return convert_block_with_properties(value, canonical_name);
}

std::optional<BedrockBlock> potted_plant(const Block &block)
{
	using namespace block_definitions;
	if (block == POTTED_RED_TULIP)
		return simple("red_tulip");
	if (block == POTTED_DANDELION)
		return simple("dandelion");
	if (block == POTTED_BLUE_ORCHID)
		return simple("blue_orchid");
	return std::nullopt;
}

std::optional<BedrockBlock> potted_plant(
		const Block &block, std::string_view canonical_name)
{
	if (const auto mapped = potted_plant(block))
		return mapped;
	if (const auto separator = canonical_name.rfind(':');
			separator != std::string_view::npos)
		canonical_name.remove_prefix(separator + 1);
	constexpr std::string_view prefix = "potted_";
	if (canonical_name.substr(0, prefix.size()) != prefix)
		return std::nullopt;
	return simple(std::string(renamed(canonical_name.substr(prefix.size()))));
}

bool is_waterlogged(const BlockWithProperties &value)
{
	const auto defaults = value.block.properties();
	const BlockProperties empty;
	const auto &properties = value.properties ? value.property_values()
							 : defaults		  ? *defaults
											  : empty;
	if (const auto it = properties.find("waterlogged"); it != properties.end())
		return it->second == "true";

	using namespace block_definitions;
	const auto &block = value.block;
	return block == KELP || block == KELP_PLANT || block == SEAGRASS ||
		   block == TALL_SEAGRASS_BOTTOM || block == TALL_SEAGRASS_TOP ||
		   block == SEA_PICKLE || block == TUBE_CORAL || block == BRAIN_CORAL ||
		   block == BUBBLE_CORAL || block == FIRE_CORAL || block == HORN_CORAL ||
		   block == TUBE_CORAL_FAN || block == BRAIN_CORAL_FAN ||
		   block == BUBBLE_CORAL_FAN || block == FIRE_CORAL_FAN ||
		   block == HORN_CORAL_FAN;
}

bool is_waterlogged(const BlockWithProperties &value, std::string_view canonical_name)
{
	const auto defaults = value.block.properties();
	const BlockProperties empty;
	const auto &properties = value.properties ? value.property_values()
							 : defaults		  ? *defaults
											  : empty;
	if (const auto it = properties.find("waterlogged"); it != properties.end())
		return it->second == "true";
	if (is_waterlogged(value))
		return true;
	if (const auto separator = canonical_name.rfind(':');
			separator != std::string_view::npos)
		canonical_name.remove_prefix(separator + 1);
	for (const auto name : {"kelp", "kelp_plant", "seagrass", "tall_seagrass",
				 "bubble_column", "sea_pickle", "conduit"}) {
		if (canonical_name == name)
			return true;
	}
	const auto ends_with = [&](std::string_view suffix) {
		return canonical_name.size() >= suffix.size() &&
			   canonical_name.substr(canonical_name.size() - suffix.size()) == suffix;
	};
	return ends_with("_coral") || ends_with("_coral_fan") || ends_with("_coral_wall_fan");
}
}
