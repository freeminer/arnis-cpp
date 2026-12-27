#include "ground_decoration.h"
#include "element_processing/bush.h"

#include "args.h"
#include "block_definitions.h"
#include "celestial.h"
#include "deterministic_rng.h"
#include "land_cover/land_cover.h"
#include "ecoregion.h"
#include "floodfill_cache.h"
#include "ground_generation.h"
#include "rust_numeric.h"
#include "../../arnis_adapter.h"

#include <algorithm>
#include <iterator>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace arnis::ground_decoration
{
namespace
{
using FlowerPalette = std::vector<std::pair<Block, std::uint32_t>>;
using TallFlowerPalette = std::vector<std::pair<std::pair<Block, Block>, std::uint32_t>>;

constexpr std::uint32_t SALT_SCATTER = 0x5CA77E11u;
constexpr std::uint32_t SALT_BED = 0x0BEDF10Eu;

const std::vector<Block> &loose_plants()
{
	static const std::vector<Block> blocks{GRASS, TALL_GRASS_BOTTOM, TALL_GRASS_TOP, FERN,
			LARGE_FERN_LOWER, LARGE_FERN_UPPER, DEAD_BUSH, RED_FLOWER, YELLOW_FLOWER,
			BLUE_FLOWER, WHITE_FLOWER, CORNFLOWER, OXEYE_DAISY, ALLIUM,
			LILY_OF_THE_VALLEY, RED_TULIP, ORANGE_TULIP, WHITE_TULIP, PINK_TULIP,
			SUNFLOWER_LOWER, SUNFLOWER_UPPER, LILAC_LOWER, LILAC_UPPER, ROSE_BUSH_LOWER,
			ROSE_BUSH_UPPER, PEONY_LOWER, PEONY_UPPER, SWEET_BERRY_BUSH, BROWN_MUSHROOM,
			RED_MUSHROOM, MOSS_CARPET, SUGAR_CANE, PUMPKIN, CACTUS, OAK_LEAVES,
			BIRCH_LEAVES, SPRUCE_LEAVES, DARK_OAK_LEAVES, JUNGLE_LEAVES, ACACIA_LEAVES,
			AZALEA_LEAVES, FLOWERING_AZALEA_LEAVES};
	return blocks;
}

const std::vector<Block> &plant_lower_halves()
{
	static const std::vector<Block> blocks{TALL_GRASS_BOTTOM, LARGE_FERN_LOWER,
			SUNFLOWER_LOWER, LILAC_LOWER, ROSE_BUSH_LOWER, PEONY_LOWER};
	return blocks;
}

const std::vector<Block> &wood()
{
	static const std::vector<Block> blocks{OAK_LOG, SPRUCE_LOG, BIRCH_LOG, DARK_OAK_LOG,
			JUNGLE_LOG, ACACIA_LOG, CHERRY_LOG, MANGROVE_LOG};
	return blocks;
}

bool open_above(WorldEditor &e, int x, int y, int z)
{
	const bool first_open = !e.block_exists_absolute(x, y + 1, z) ||
							e.check_for_block_absolute(x, y + 1, z,
									std::optional<std::vector<Block>>{{GRASS}});
	return first_open && !e.check_for_block_absolute(x, y + 2, z, wood());
}

bool is_undergrowth_impl(const Block &block)
{
	const auto &bush_leaves = bush::leaf_blocks();
	return std::find(bush_leaves.begin(), bush_leaves.end(), block) ==
				   bush_leaves.end() &&
		   std::find(loose_plants().begin(), loose_plants().end(), block) !=
				   loose_plants().end();
}

void clear_undergrowth_under_trunk_impl(WorldEditor &editor, int x, int y, int z)
{
	const auto below = editor.get_block_absolute(x, y - 1, z);
	if (!below || !is_undergrowth_impl(*below))
		return;
	const auto &loose = loose_plants();
	const auto &lower = plant_lower_half_blocks();
	editor.set_block_absolute(AIR, x, y - 1, z, &loose, nullptr);
	editor.set_block_absolute(AIR, x, y - 2, z, &lower, nullptr);
}

void plant(WorldEditor &e, int x, int y, int z, const Block &soil, const Block &block)
{
	if (!e.check_for_block_absolute(
				x, y, z, std::optional<std::vector<Block>>(std::vector<Block>{soil})) ||
			!open_above(e, x, y, z))
		return;
	e.set_block_absolute(block, x, y + 1, z,
			std::optional<std::vector<Block>>(std::vector<Block>{GRASS}), std::nullopt);
}

void tall_plant(
		WorldEditor &e, int x, int y, int z, const Block &lower, const Block &upper)
{
	if (!e.check_for_block_absolute(x, y, z,
				std::optional<std::vector<Block>>(
						std::vector<Block>{GRASS_BLOCK, DIRT})) ||
			!open_above(e, x, y, z) || e.block_exists_absolute(x, y + 2, z))
		return;
	e.set_block_absolute(lower, x, y + 1, z,
			std::optional<std::vector<Block>>(std::vector<Block>{GRASS}), std::nullopt);
	e.set_block_absolute(upper, x, y + 2, z, std::nullopt, std::nullopt);
}

void stack(WorldEditor &e, int x, int y, int z, const Block &soil,
		const Block &plant_block, int height, bool clear_sides = false)
{
	if (!e.check_for_block_absolute(
				x, y, z, std::optional<std::vector<Block>>(std::vector<Block>{soil})) ||
			!open_above(e, x, y, z))
		return;
	for (int dy = 1; dy <= height; ++dy) {
		if (dy > 1 && e.block_exists_absolute(x, y + dy, z))
			break;
		if (clear_sides && (e.block_exists_absolute(x + 1, y + dy, z) ||
								   e.block_exists_absolute(x - 1, y + dy, z) ||
								   e.block_exists_absolute(x, y + dy, z + 1) ||
								   e.block_exists_absolute(x, y + dy, z - 1)))
			break;
		e.set_block_absolute(plant_block, x, y + dy, z,
				std::optional<std::vector<Block>>{{GRASS}}, std::nullopt);
	}
}

bool beside_water(WorldEditor &e, int x, int y, int z)
{
	const std::vector<Block> water{WATER};
	return e.check_for_block_absolute(x + 1, y, z, water) ||
		   e.check_for_block_absolute(x - 1, y, z, water) ||
		   e.check_for_block_absolute(x, y, z + 1, water) ||
		   e.check_for_block_absolute(x, y, z - 1, water);
}

template <typename T>
T pick_weighted(const std::vector<std::pair<T, std::uint32_t>> &palette,
		std::uint32_t roll_permille);

Block flower_for(int x, int z, FlowerSetting setting, bool bed = false)
{
	static const FlowerPalette meadow{{YELLOW_FLOWER, 30}, {RED_FLOWER, 25},
			{OXEYE_DAISY, 20}, {CORNFLOWER, 12}, {WHITE_FLOWER, 12}, {ALLIUM, 4},
			{RED_TULIP, 3}, {ORANGE_TULIP, 2}, {WHITE_TULIP, 2}, {PINK_TULIP, 2}};
	static const FlowerPalette forest{{RED_FLOWER, 30}, {YELLOW_FLOWER, 25},
			{LILY_OF_THE_VALLEY, 25}, {ALLIUM, 5}, {OXEYE_DAISY, 5}};
	static const FlowerPalette garden{{RED_TULIP, 18}, {PINK_TULIP, 14},
			{WHITE_TULIP, 12}, {ORANGE_TULIP, 12}, {ALLIUM, 12}, {CORNFLOWER, 10},
			{OXEYE_DAISY, 12}, {RED_FLOWER, 10}};
	const FlowerPalette &palette = setting == FlowerSetting::Forest	  ? forest
								   : setting == FlowerSetting::Garden ? garden
																	  : meadow;
	const int scale = bed ? 4 : 24;
	const std::uint32_t salt = bed ? SALT_BED : SALT_SCATTER;
	const auto zone = ground_generation::patch_noise(x, z, scale, salt);
	const auto variation = land_cover::coord_hash(x ^ 0x5ca7, z ^ 0x7e11);
	const auto roll = bed || variation % 100 < 85
							  ? static_cast<std::uint32_t>(zone * 999.0)
							  : static_cast<std::uint32_t>((variation >> 8) % 1000);
	return pick_weighted(palette, roll);
}
}

bool is_undergrowth(const Block &block)
{
	return is_undergrowth_impl(block);
}

const std::vector<Block> &loose_plant_blocks()
{
	return loose_plants();
}

const std::vector<Block> &wood_blocks()
{
	return wood();
}

const std::vector<Block> &plant_lower_half_blocks()
{
	return plant_lower_halves();
}

const std::vector<Block> &stacked_plant_parts()
{
	static const std::vector<Block> blocks{TALL_GRASS_TOP, LARGE_FERN_UPPER,
			SUNFLOWER_UPPER, LILAC_UPPER, ROSE_BUSH_UPPER, PEONY_UPPER, SUGAR_CANE,
			CACTUS};
	return blocks;
}

void clear_undergrowth_under_trunk(WorldEditor &editor, int x, int y, int z)
{
	clear_undergrowth_under_trunk_impl(editor, x, y, z);
}

std::optional<Habitat> habitat(std::uint8_t cover, biome::Climate climate,
		double absolute_latitude, bool alpine, std::optional<ecoregion::Ecoregion> eco)
{
	climate = arnis::climate::for_plants(climate, eco);
	using biome::Climate;
	using ecoregion::EcoBiome;
	using land_cover::LC_BARE;
	using land_cover::LC_GRASSLAND;
	using land_cover::LC_MANGROVES;
	using land_cover::LC_MOSS;
	using land_cover::LC_SHRUBLAND;
	using land_cover::LC_TREE_COVER;
	using land_cover::LC_WETLAND;

	if (eco && !alpine && climate != Climate::HotDesert &&
			climate != Climate::ColdDesert && climate != Climate::Boreal &&
			climate != Climate::Tundra && climate != Climate::IceCap) {
		const bool steppe_climate =
				climate == Climate::HotSteppe || climate == Climate::ColdSteppe;
		switch (cover) {
		case LC_TREE_COVER:
			switch (eco->biome) {
			case EcoBiome::MoistTropical:
				return Habitat::Jungle;
			case EcoBiome::DryTropical:
			case EcoBiome::TropicalGrassland:
			case EcoBiome::Mediterranean:
			case EcoBiome::Desert:
				return Habitat::Shrub;
			case EcoBiome::TemperateConifer:
			case EcoBiome::Boreal:
			case EcoBiome::Tundra:
				return Habitat::Taiga;
			case EcoBiome::TemperateBroadleaf:
			case EcoBiome::TropicalConifer:
			case EcoBiome::TemperateGrassland:
			case EcoBiome::MontaneGrassland:
				return Habitat::Forest;
			case EcoBiome::Flooded:
			case EcoBiome::Mangroves:
				break;
			}
			break;
		case LC_GRASSLAND:
		case LC_SHRUBLAND:
			switch (eco->biome) {
			case EcoBiome::TemperateGrassland:
				if (!steppe_climate)
					return Habitat::Prairie;
				break;
			case EcoBiome::Mediterranean:
				return Habitat::Maquis;
			case EcoBiome::TropicalGrassland:
				return Habitat::Savanna;
			case EcoBiome::MontaneGrassland:
				return Habitat::Alpine;
			case EcoBiome::Desert:
				return Habitat::Steppe;
			default:
				break;
			}
			break;
		default:
			break;
		}
	}

	const bool arid = climate == Climate::HotDesert || climate == Climate::ColdDesert;
	const bool dry = climate == Climate::HotSteppe || climate == Climate::ColdSteppe ||
					 climate == Climate::TropicalSavanna ||
					 climate == Climate::DryContinental;
	const bool polar = climate == Climate::Tundra || climate == Climate::IceCap;
	switch (cover) {
	case LC_TREE_COVER:
		if (climate == Climate::Boreal || polar || absolute_latitude > 55.0)
			return Habitat::Taiga;
		if (arid || dry)
			return Habitat::Shrub;
		if (absolute_latitude < 23.5)
			return Habitat::Jungle;
		return Habitat::Forest;
	case LC_SHRUBLAND:
	case LC_GRASSLAND:
		if (alpine && !arid)
			return Habitat::Alpine;
		if (cover == LC_SHRUBLAND && (arid || dry))
			return Habitat::Steppe;
		if (cover == LC_SHRUBLAND && polar)
			return Habitat::Tundra;
		if (cover == LC_SHRUBLAND)
			return Habitat::Shrub;
		if (arid)
			return Habitat::Desert;
		if (dry)
			return Habitat::Steppe;
		if (polar)
			return Habitat::Tundra;
		return Habitat::Meadow;
	case LC_MOSS:
		return Habitat::Tundra;
	case LC_WETLAND:
	case LC_MANGROVES:
		return Habitat::Wetland;
	case LC_BARE:
		if (arid || dry)
			return Habitat::Desert;
		return std::nullopt;
	default:
		return std::nullopt;
	}
}

namespace
{
enum class PatchFeature
{
	Flowers,
	TallFlowers,
	TallGrass,
	Ferns,
	Mushrooms,
	SugarCane,
	Pumpkins,
	SweetBerries,
	DeadBushes,
	Cactus,
	LilyPads,
	Moss
};

struct WeightedFeature
{
	PatchFeature feature;
	std::uint32_t weight;
};

const std::vector<WeightedFeature> &features(Habitat h)
{
	using F = PatchFeature;
	using H = Habitat;
	// Match Rust's static feature slices: origins in the same habitat reuse a
	// process-lifetime table instead of allocating a vector for every origin.
	static const std::vector<WeightedFeature> meadow{{F::Flowers, 90},
			{F::TallGrass, 100}, {F::TallFlowers, 6}, {F::Pumpkins, 1},
			{F::SugarCane, 70}};
	static const std::vector<WeightedFeature> alpine{
			{F::Flowers, 160}, {F::TallGrass, 50}};
	static const std::vector<WeightedFeature> forest{{F::Flowers, 50},
			{F::TallFlowers, 35}, {F::Ferns, 80}, {F::Mushrooms, 60}, {F::SugarCane, 50},
			{F::Pumpkins, 1}};
	static const std::vector<WeightedFeature> taiga{{F::Ferns, 200},
			{F::SweetBerries, 60}, {F::Mushrooms, 80}, {F::Flowers, 20}, {F::Moss, 40}};
	static const std::vector<WeightedFeature> jungle{
			{F::Ferns, 180}, {F::Flowers, 30}, {F::SugarCane, 100}, {F::TallGrass, 60}};
	static const std::vector<WeightedFeature> shrub{{F::Flowers, 50}, {F::TallGrass, 70}};
	static const std::vector<WeightedFeature> steppe{{F::TallGrass, 140},
			{F::DeadBushes, 80}, {F::Flowers, 20}, {F::SugarCane, 60}, {F::Cactus, 30}};
	static const std::vector<WeightedFeature> desert{
			{F::DeadBushes, 160}, {F::Cactus, 80}, {F::SugarCane, 100}};
	static const std::vector<WeightedFeature> tundra{
			{F::Flowers, 30}, {F::Moss, 60}, {F::SweetBerries, 20}};
	static const std::vector<WeightedFeature> wetland{{F::LilyPads, 180},
			{F::Flowers, 60}, {F::SugarCane, 100}, {F::TallGrass, 60},
			{F::Mushrooms, 20}};
	static const std::vector<WeightedFeature> prairie{{F::TallGrass, 180},
			{F::Flowers, 70}, {F::TallFlowers, 25}, {F::SugarCane, 40}};
	static const std::vector<WeightedFeature> maquis{{F::Flowers, 60}, {F::TallGrass, 60},
			{F::DeadBushes, 40}, {F::SweetBerries, 30}, {F::SugarCane, 30}};
	static const std::vector<WeightedFeature> savanna{{F::TallGrass, 220},
			{F::DeadBushes, 30}, {F::Flowers, 20}, {F::SugarCane, 40}};
	switch (h) {
	case H::Meadow:
		return meadow;
	case H::Alpine:
		return alpine;
	case H::Forest:
		return forest;
	case H::Taiga:
		return taiga;
	case H::Jungle:
		return jungle;
	case H::Shrub:
		return shrub;
	case H::Steppe:
		return steppe;
	case H::Desert:
		return desert;
	case H::Tundra:
		return tundra;
	case H::Wetland:
		return wetland;
	case H::Prairie:
		return prairie;
	case H::Maquis:
		return maquis;
	case H::Savanna:
		return savanna;
	}
	return meadow;
}

const FlowerPalette &flower_palette(Habitat h)
{
	using H = Habitat;
	static const FlowerPalette meadow{{YELLOW_FLOWER, 30}, {RED_FLOWER, 25},
			{OXEYE_DAISY, 20}, {CORNFLOWER, 12}, {WHITE_FLOWER, 12}, {ALLIUM, 4},
			{RED_TULIP, 3}, {ORANGE_TULIP, 2}, {WHITE_TULIP, 2}, {PINK_TULIP, 2}};
	static const FlowerPalette forest{{RED_FLOWER, 30}, {YELLOW_FLOWER, 25},
			{LILY_OF_THE_VALLEY, 25}, {ALLIUM, 5}, {OXEYE_DAISY, 5}};
	static const FlowerPalette taiga{{YELLOW_FLOWER, 40}, {LILY_OF_THE_VALLEY, 25},
			{RED_FLOWER, 20}, {WHITE_FLOWER, 15}};
	static const FlowerPalette jungle{
			{RED_FLOWER, 45}, {BLUE_FLOWER, 30}, {YELLOW_FLOWER, 25}};
	static const FlowerPalette shrub{
			{YELLOW_FLOWER, 30}, {RED_FLOWER, 30}, {ALLIUM, 20}, {WHITE_FLOWER, 20}};
	static const FlowerPalette maquis{
			{RED_FLOWER, 35}, {YELLOW_FLOWER, 25}, {ALLIUM, 20}, {WHITE_FLOWER, 20}};
	static const FlowerPalette steppe{
			{YELLOW_FLOWER, 40}, {ALLIUM, 30}, {RED_FLOWER, 30}};
	static const FlowerPalette tundra{
			{WHITE_FLOWER, 40}, {YELLOW_FLOWER, 30}, {OXEYE_DAISY, 30}};
	static const FlowerPalette wetland{
			{BLUE_FLOWER, 70}, {OXEYE_DAISY, 15}, {YELLOW_FLOWER, 15}};
	static const FlowerPalette prairie{{YELLOW_FLOWER, 35}, {OXEYE_DAISY, 20},
			{ALLIUM, 15}, {CORNFLOWER, 15}, {RED_FLOWER, 10}, {ORANGE_TULIP, 5}};
	static const FlowerPalette alpine{{WHITE_FLOWER, 30}, {CORNFLOWER, 20}, {ALLIUM, 20},
			{OXEYE_DAISY, 15}, {YELLOW_FLOWER, 15}};
	static const FlowerPalette savanna{
			{YELLOW_FLOWER, 30}, {RED_FLOWER, 30}, {ALLIUM, 20}, {WHITE_FLOWER, 20}};
	static const FlowerPalette desert{
			{YELLOW_FLOWER, 40}, {ALLIUM, 30}, {RED_FLOWER, 30}};
	switch (h) {
	case H::Meadow:
		return meadow;
	case H::Forest:
		return forest;
	case H::Taiga:
		return taiga;
	case H::Jungle:
		return jungle;
	case H::Shrub:
		return shrub;
	case H::Maquis:
		return maquis;
	case H::Steppe:
		return steppe;
	case H::Tundra:
		return tundra;
	case H::Wetland:
		return wetland;
	case H::Prairie:
		return prairie;
	case H::Alpine:
		return alpine;
	case H::Savanna:
		return savanna;
	case H::Desert:
		return desert;
	}
	return meadow;
}

const TallFlowerPalette &tall_flower_palette(Habitat h)
{
	static const TallFlowerPalette forest{{{LILAC_LOWER, LILAC_UPPER}, 35},
			{{ROSE_BUSH_LOWER, ROSE_BUSH_UPPER}, 35}, {{PEONY_LOWER, PEONY_UPPER}, 30}};
	static const TallFlowerPalette other{{{SUNFLOWER_LOWER, SUNFLOWER_UPPER}, 1}};
	if (h == Habitat::Forest)
		return forest;
	return other;
}

template <typename T>
T pick_weighted(const std::vector<std::pair<T, std::uint32_t>> &palette,
		std::uint32_t roll_permille)
{
	std::uint32_t total = 0;
	for (const auto &[_, weight] : palette)
		total += weight;
	std::uint32_t roll = roll_permille * total / 1000;
	for (const auto &[value, weight] : palette) {
		if (roll < weight)
			return value;
		roll -= weight;
	}
	return palette.back().first;
}

int div_euclid(int value, int divisor)
{
	const int quotient = value / divisor;
	return value % divisor < 0 ? quotient - 1 : quotient;
}

bool same_ground(Habitat a, Habitat b)
{
	return a == b || (a == Habitat::Meadow && b == Habitat::Alpine) ||
		   (a == Habitat::Alpine && b == Habitat::Meadow);
}

std::optional<WeightedFeature> choose_feature(
		const std::vector<WeightedFeature> &table, std::uint32_t roll)
{
	for (const auto &entry : table) {
		if (roll < entry.weight)
			return entry;
		roll -= entry.weight;
	}
	return std::nullopt;
}

std::pair<int, int> patch_shape(PatchFeature feature)
{
	switch (feature) {
	case PatchFeature::Flowers:
		return {48, 6};
	case PatchFeature::TallFlowers:
		return {24, 5};
	case PatchFeature::TallGrass:
		return {32, 5};
	case PatchFeature::Ferns:
		return {40, 6};
	case PatchFeature::Mushrooms:
		return {12, 3};
	case PatchFeature::SugarCane:
		return {20, 4};
	case PatchFeature::Pumpkins:
		return {8, 3};
	case PatchFeature::SweetBerries:
		return {16, 4};
	case PatchFeature::DeadBushes:
		return {6, 4};
	case PatchFeature::Cactus:
		return {6, 5};
	case PatchFeature::LilyPads:
		return {28, 6};
	case PatchFeature::Moss:
		return {32, 4};
	}
	return {0, 0};
}

void grow_patch(WorldEditor &editor, const Ground &ground, const ::XZBBox &bbox,
		const Args &args, int min_x, int max_x, int min_z, int max_z,
		double absolute_latitude, int alpine_from_y, ChaCha8Rng &rng,
		WeightedFeature selected, Habitat origin_habitat, int origin_x, int origin_z)
{
	auto [tries, spread] = patch_shape(selected.feature);
	if ((selected.feature == PatchFeature::Flowers ||
				selected.feature == PatchFeature::TallFlowers) &&
			rng.uniform(100) >= 12)
		tries = tries * 2 / 5;
	const auto &flowers = flower_palette(origin_habitat);
	const auto &tall_flowers = tall_flower_palette(origin_habitat);
	Block main_flower = GRASS;
	Block other_flower = GRASS;
	if (selected.feature == PatchFeature::Flowers) {
		auto drift = coord_rng(div_euclid(origin_x, 40), div_euclid(origin_z, 40),
				0x9A7C4E11D00D0002ULL);
		main_flower = pick_weighted(flowers, drift.uniform(1000));
		other_flower = pick_weighted(flowers, rng.uniform(1000));
	}

	const auto point_cover = [&](int x, int z) {
		return ground.cover_class({x - bbox.min_x(), z - bbox.min_z()});
	};
	const auto point_eco = [&](int x, int z) {
		return ground.ecoregion_at({x - bbox.min_x(), z - bbox.min_z()});
	};
	const auto point_habitat = [&](int x, int z) {
		const XZPoint point{x - bbox.min_x(), z - bbox.min_z()};
		const int terrain_y =
				ground.elevation_enabled ? ground.level(point) : args.ground_level;
		return habitat(point_cover(x, z), ground.climate_at(point),
				std::abs(ground.latitude_at(point, absolute_latitude)),
				terrain_y >= alpine_from_y, point_eco(x, z));
	};
	// Rust keeps these as static slices.  Keep the equivalent C++ palettes
	// process-lifetime as well: grow_patch runs once per patch origin, so local
	// vectors here multiplied allocator churn across large generated regions.
	static const std::vector<Block> soil{
			GRASS_BLOCK, PODZOL, DIRT, COARSE_DIRT, MOSS_BLOCK};
	static const std::vector<Block> shade_soil{
			GRASS_BLOCK, PODZOL, DIRT, COARSE_DIRT, MOSS_BLOCK, MYCELIUM};
	static const std::vector<Block> cane_soil{
			GRASS_BLOCK, DIRT, COARSE_DIRT, PODZOL, SAND, RED_SAND, MUD};
	static const std::vector<Block> dry_soil{SAND, RED_SAND, COARSE_DIRT, DIRT,
			TERRACOTTA, RED_TERRACOTTA, ORANGE_TERRACOTTA, YELLOW_TERRACOTTA};
	static const std::vector<Block> grass_block{GRASS_BLOCK};
	static const std::vector<Block> grass{GRASS};
	static const std::optional<std::vector<Block>> replace_grass{grass};
	static const std::vector<Block> sand{SAND, RED_SAND};
	const auto open = [&](int x, int y, int z) {
		return (!editor.block_exists_absolute(x, y + 1, z) ||
					   editor.check_for_block_absolute(x, y + 1, z, grass)) &&
			   !editor.check_for_block_absolute(x, y + 2, z, wood());
	};
	const auto plant_on = [&](int x, int y, int z, const std::vector<Block> &blocks,
								  const Block &plant) {
		if (editor.check_for_block_absolute(x, y, z, blocks) && open(x, y, z))
			editor.set_block_absolute(plant, x, y + 1, z, replace_grass, std::nullopt);
	};
	const auto tall_on = [&](int x, int y, int z, Block lower, Block upper) {
		if (editor.check_for_block_absolute(x, y, z, soil) && open(x, y, z) &&
				!editor.block_exists_absolute(x, y + 2, z)) {
			editor.set_block_absolute(lower, x, y + 1, z, replace_grass, std::nullopt);
			editor.set_block_absolute(upper, x, y + 2, z, std::nullopt, std::nullopt);
		}
	};
	const auto beside_water = [&](int x, int y, int z) {
		return editor.check_for_block_type_absolute(x + 1, y, z, WATER) ||
			   editor.check_for_block_type_absolute(x - 1, y, z, WATER) ||
			   editor.check_for_block_type_absolute(x, y, z + 1, WATER) ||
			   editor.check_for_block_type_absolute(x, y, z - 1, WATER);
	};

	for (int i = 0; i < tries; ++i) {
		const int x =
				origin_x + int(rng.uniform(spread + 1)) - int(rng.uniform(spread + 1));
		const int z =
				origin_z + int(rng.uniform(spread + 1)) - int(rng.uniform(spread + 1));
		const auto pick = rng.uniform(100);
		const auto variant = rng.uniform(1000);
		if (x < min_x || x > max_x || z < min_z || z > max_z ||
				!ground.inside_rotation_mask(x, z) || editor.surface_is_sealed(x, z))
			continue;
		if (editor.is_lawn(x, z) && selected.feature != PatchFeature::LilyPads &&
				selected.feature != PatchFeature::SugarCane &&
				selected.feature != PatchFeature::Mushrooms)
			continue;
		const auto current_habitat = point_habitat(x, z);
		const auto cover = point_cover(x, z);
		const bool in_feature_habitat =
				selected.feature == PatchFeature::LilyPads
						? cover == land_cover::LC_WETLAND ||
								  cover == land_cover::LC_MANGROVES ||
								  cover == land_cover::LC_WATER
				: selected.feature == PatchFeature::SugarCane
						? current_habitat.has_value() || cover == land_cover::LC_BARE
						: current_habitat &&
								  same_ground(*current_habitat, origin_habitat);
		if (!in_feature_habitat)
			continue;
		const int y = ground.elevation_enabled ? editor.get_ground_level(x, z)
											   : args.ground_level;
		switch (selected.feature) {
		case PatchFeature::Flowers:
			plant_on(x, y, z, soil, pick < 85 ? main_flower : other_flower);
			break;
		case PatchFeature::TallFlowers: {
			const auto [lower, upper] = pick_weighted(tall_flowers, variant);
			tall_on(x, y, z, lower, upper);
			break;
		}
		case PatchFeature::TallGrass:
			tall_on(x, y, z, TALL_GRASS_BOTTOM, TALL_GRASS_TOP);
			break;
		case PatchFeature::Ferns:
			if (pick < 30)
				tall_on(x, y, z, LARGE_FERN_LOWER, LARGE_FERN_UPPER);
			else {
				plant_on(x, y, z, soil, FERN);
			}
			break;
		case PatchFeature::Mushrooms:
			if (editor.highest_block_between(x, z, y + 3, y + 24))
				plant_on(x, y, z, shade_soil, pick < 70 ? BROWN_MUSHROOM : RED_MUSHROOM);
			break;
		case PatchFeature::SugarCane:
			if (beside_water(x, y, z) &&
					editor.check_for_block_absolute(x, y, z, cane_soil) &&
					open(x, y, z)) {
				const int height = 1 + int(pick % 3);
				for (int dy = 1; dy <= height; ++dy) {
					if (dy > 1 && editor.block_exists_absolute(x, y + dy, z))
						break;
					editor.set_block_absolute(
							SUGAR_CANE, x, y + dy, z, replace_grass, std::nullopt);
				}
			}
			break;
		case PatchFeature::Pumpkins:
			plant_on(x, y, z, grass_block, PUMPKIN);
			break;
		case PatchFeature::SweetBerries:
			plant_on(x, y, z, soil, SWEET_BERRY_BUSH);
			break;
		case PatchFeature::DeadBushes:
			plant_on(x, y, z, dry_soil, DEAD_BUSH);
			break;
		case PatchFeature::Cactus: {
			if (editor.check_for_block_absolute(x, y, z, sand) && open(x, y, z)) {
				const int height = pick % 4 == 0 ? 1 : pick % 4 == 3 ? 3 : 2;
				for (int dy = 1; dy <= height; ++dy) {
					if ((dy > 1 && editor.block_exists_absolute(x, y + dy, z)) ||
							editor.block_exists_absolute(x + 1, y + dy, z) ||
							editor.block_exists_absolute(x - 1, y + dy, z) ||
							editor.block_exists_absolute(x, y + dy, z + 1) ||
							editor.block_exists_absolute(x, y + dy, z - 1))
						break;
					editor.set_block_absolute(
							CACTUS, x, y + dy, z, replace_grass, std::nullopt);
				}
			}
		} break;
		case PatchFeature::LilyPads:
			if ((point_cover(x, z) == land_cover::LC_WETLAND ||
						point_cover(x, z) == land_cover::LC_MANGROVES ||
						point_cover(x, z) == land_cover::LC_WATER) &&
					editor.check_for_block_type_absolute(x, y, z, WATER) &&
					!editor.block_exists_absolute(x, y + 1, z))
				editor.set_block_absolute(
						LILY_PAD, x, y + 1, z, std::nullopt, std::nullopt);
			break;
		case PatchFeature::Moss:
			plant_on(x, y, z, soil, MOSS_CARPET);
			break;
		}
	}
}
}

void place_scattered_flower(WorldEditor &editor, int x, int z, FlowerSetting setting)
{
	if (!editor.pos_ok(x, z) ||
			ground_generation::patch_noise(x, z, 11, 0x00C10A9Fu) < .6)
		return;
	editor.set_block(flower_for(x, z, setting), x, 1, z, std::nullopt, std::nullopt);
}

void place_bed_flower(WorldEditor &editor, int x, int z)
{
	const auto h = land_cover::coord_hash(x ^ 0x0bed, z ^ 0x5eed);
	if (!editor.pos_ok(x, z) || h % 100 < 12)
		return;
	editor.set_block(flower_for(x, z, FlowerSetting::Garden, true), x, 1, z, std::nullopt,
			std::nullopt);
}

void decorate_region(WorldEditor &editor, const Args &args, const ::XZBBox &bbox,
		int min_x, int max_x, int min_z, int max_z)
{
	if (!editor.ground || !editor.ground->has_land_cover() ||
			!editor.ground->is_earth() || min_x > max_x || min_z > max_z)
		return;
	constexpr int max_spread = 7;
	const int chunk_min_x = div_euclid(min_x - max_spread, 16);
	const int chunk_max_x = div_euclid(max_x + max_spread, 16);
	const int chunk_min_z = div_euclid(min_z - max_spread, 16);
	const int chunk_max_z = div_euclid(max_z + max_spread, 16);
	// Rust uses Ground::anchor(), then the explicitly requested geographic bbox,
	// and only falls back to its reference centre when neither is available.
	// Per-chunk geographic_bounds are for provider/projection work and must not
	// make neighbouring tiles pick different plant habitats or cactus regions.
	double anchor_latitude = 45.0;
	double center_longitude = 0.0;
	if (editor.geographic_anchor_override) {
		anchor_latitude = editor.geographic_anchor_override->first;
		center_longitude = editor.geographic_anchor_override->second;
	} else if (args.bbox) {
		anchor_latitude = (args.bbox->min().lat() + args.bbox->max().lat()) * .5;
		center_longitude = (args.bbox->min().lng() + args.bbox->max().lng()) * .5;
	}
	const double absolute_latitude = std::abs(anchor_latitude);
	const int snow_y = editor.ground->snow_threshold_y();
	const int alpine_from_y =
			snow_y == std::numeric_limits<int>::max() ||
							snow_y == std::numeric_limits<int>::min()
					? snow_y
					: snow_y - rust_numeric::round_i32(
									   editor.ground->alpine_band_meters() *
									   editor.ground->blocks_per_meter());
	for (int chunk_x = chunk_min_x; chunk_x <= chunk_max_x; ++chunk_x) {
		for (int chunk_z = chunk_min_z; chunk_z <= chunk_max_z; ++chunk_z) {
			for (std::uint64_t origin = 0; origin < 4; ++origin) {
				ChaCha8Rng rng = coord_rng(
						chunk_x, chunk_z, 0x9A7C4E11D00D0001ULL ^ (origin << 48));
				// Rust's signed shift keeps the two's-complement chunk coordinate;
				// left-shifting a negative signed integer is undefined in C++.
				const int origin_x = chunk_x * 16 + int(rng.uniform(16));
				const int origin_z = chunk_z * 16 + int(rng.uniform(16));
				const auto origin_coord =
						XZPoint{origin_x - bbox.min_x(), origin_z - bbox.min_z()};
				const auto origin_eco = editor.ground->ecoregion_at(origin_coord);
				const int origin_y = editor.ground->elevation_enabled
											 ? editor.ground->level(origin_coord)
											 : args.ground_level;
				const auto habitat_origin =
						habitat(editor.ground->cover_class(origin_coord),
								editor.ground->climate_at(origin_coord),
								std::abs(editor.ground->latitude_at(
										origin_coord, absolute_latitude)),
								origin_y >= alpine_from_y, origin_eco);
				if (!habitat_origin)
					continue;
				const auto selected = choose_feature(features(*habitat_origin),
						static_cast<std::uint32_t>(rng.uniform(1000)));
				if (!selected)
					continue;
				// Match Rust's site.cactus_country: a resolved ecoregion realm takes
				// precedence; longitude is only the fallback when no realm is known.
				const bool cactus_country =
						origin_eco
								? ecoregion::realm_is_americas(origin_eco->realm)
								: center_longitude >= -170.0 && center_longitude <= -30.0;
				if (selected->feature == PatchFeature::Cactus && !cactus_country)
					continue;
				grow_patch(editor, *editor.ground, bbox, args, min_x, max_x, min_z, max_z,
						absolute_latitude, alpine_from_y, rng, *selected, *habitat_origin,
						origin_x, origin_z);
			}
		}
	}
}
} // namespace arnis::ground_decoration
