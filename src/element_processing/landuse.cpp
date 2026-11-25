#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>
#include <optional>

#include "../args.h"
#include "../floodfill_cache.h"
#include "block_definitions.h"
#include "tree.h"
#include "bush.h"
#include "construction_site.h"
#include "../osm_parser.h"
#include "world_editor.h"
#include "../deterministic_rng.h"
#include "../bresenham.h"
#include "../structures/structures.h"
#include "bridges.h"
#include "../ground_decoration.h"
#include "../ground_generation.h"
#include "../terrain_surface.h"
#include "../climate.h"
#include "../land_cover/land_cover.h"
#include "relation_area.h"
#include "field_texture.h"
#include "greenhouses.h"
#include "plantations.h"
#include "allotments.h"
#include "natural.h"

#include "../../../arnis_adapter.h"
#include "../../../arnis_ground.h"
namespace arnis
{

namespace landuse
{
namespace
{
std::optional<Block> military_ground(
		const WorldEditor &editor, biome::Climate climate_value, int x, int z, bool rough)
{
	const auto *ground = editor.get_ground();
	const std::uint8_t cover =
			ground ? ground->cover_class(editor.ground_point(x, z)) : std::uint8_t{0};
	const auto hash = land_cover::coord_hash(x, z);
	if (cover == land_cover::LC_WATER || cover == land_cover::LC_WETLAND ||
			cover == land_cover::LC_MANGROVES || cover == land_cover::LC_SNOW_ICE ||
			cover == land_cover::LC_BEACH)
		return std::nullopt;
	if (cover == land_cover::LC_BUILT_UP) {
		const double noise = ground_generation::value_noise_01(x + 211, z + 17, 7);
		if (noise < .25)
			return GRASS_BLOCK;
		if (noise > .8)
			return GRAVEL;
		if (hash % 10 <= 6)
			return POLISHED_ANDESITE;
		if (hash % 10 <= 8)
			return ANDESITE;
		return STONE;
	}
	const auto rock =
			ground ? terrain_surface::rock_at(climate_value, x, z,
							 [&](int sx, int sz) {
								 return ground->ecoregion_at(editor.ground_point(sx, sz));
							 })
				   : terrain_surface::Rock::Grey;
	if (const auto palette = climate::surface_palette(
				climate_value, cover, x, z, rock == terrain_surface::Rock::Red))
		return palette->first;
	const double worn_share = cover == land_cover::LC_BARE ? .7 : rough ? .4 : .25;
	if (ground_generation::value_noise_01(x + 97, z + 31, 9) >= worn_share)
		return GRASS_BLOCK;
	if (hash % 10 <= 5)
		return COARSE_DIRT;
	if (hash % 10 <= 7)
		return DIRT;
	return GRAVEL;
}

void plant_field_plot(
		WorldEditor &editor, const field_texture::Plot &plot, Block surface, int x, int z)
{
	if (!editor.check_for_block(
				x, 0, z, std::optional<std::vector<Block>>{std::vector<Block>{surface}}))
		return;
	if (const auto cover = plot.cover(surface, x, z)) {
		const int ground_y = editor.get_absolute_y(x, 0, z);
		field_texture::place_cover(editor, *cover, x, ground_y, z);
	}
}
} // namespace

static void generate_landuse_area(WorldEditor &editor, ProcessedWay const &element,
		Args const &args, FloodFillCache const &flood_fill_cache,
		BuildingFootprintBitmap const &building_footprints,
		const RoadMaskBitmap &road_mask, const bridges::BridgeSurfaceMap &bridge_surface,
		const Holes *holes)
{
	if (!element_processing::landuse_paints_ground(element.tags))
		return;
	const std::string binding = std::string();
	const std::string landuse_tag = [&]() -> std::string {
		auto it = element.tags.find(std::string("landuse"));
		return (it != element.tags.end()) ? it->second : binding;
	}();
	if (landuse_tag == "greenhouse_horticulture") {
		const auto fill = flood_fill_cache.get_or_compute(element, args.timeout_ref());
		greenhouses::horticulture_area(
				editor, element, *fill, road_mask, building_footprints, holes);
		return;
	}
	if (landuse_tag == "vineyard" || landuse_tag == "orchard") {
		const auto fill = flood_fill_cache.get_or_compute(element, args.timeout_ref());
		if (landuse_tag == "vineyard")
			plantations::vineyard_area(
					editor, element, *fill, road_mask, building_footprints, holes);
		else
			plantations::orchard_area(
					editor, element, *fill, road_mask, building_footprints, holes);
		return;
	}
	if (landuse_tag == "allotments") {
		const auto fill = flood_fill_cache.get_or_compute(element, args.timeout_ref());
		allotments::generate_area(
				editor, element, *fill, road_mask, building_footprints, holes);
		return;
	}

	Block block_type = GRASS_BLOCK;
	if (landuse_tag == "greenfield" || landuse_tag == "meadow" ||
			landuse_tag == "grass" || landuse_tag == "orchard" ||
			landuse_tag == "forest") {
		block_type = GRASS_BLOCK;
	} else if (landuse_tag == "flowerbed") {
		block_type = DIRT;
	} else if (landuse_tag == "farmland") {
		block_type = FARMLAND;
	} else if (landuse_tag == "cemetery") {
		block_type = PODZOL;
	} else if (landuse_tag == "construction") {
		block_type = COARSE_DIRT;
	} else if (landuse_tag == "traffic_island") {
		block_type = STONE_BLOCK_SLAB;
	} else if (landuse_tag == "residential" || landuse_tag == "commercial") {
		return;
	} else if (landuse_tag == "education" || landuse_tag == "religious") {
		block_type = POLISHED_ANDESITE;
	} else if (landuse_tag == "industrial") {
		block_type = STONE;
	} else if (landuse_tag == "military") {
		// The per-cell palette below selects the actual military surface. Keep
		// this default consistent with Rust's landuse match arm as well.
		block_type = GRASS_BLOCK;
	} else if (landuse_tag == "railway") {
		block_type = GRAVEL;
	} else if (landuse_tag == "vineyard" || landuse_tag == "brownfield" ||
			   landuse_tag == "farmyard") {
		block_type = COARSE_DIRT;
	} else if (landuse_tag == "landfill") {
		auto it = element.tags.find(std::string("man_made"));
		std::string manmade_tag = (it != element.tags.end()) ? it->second : binding;
		if (manmade_tag == "spoil_heap" || manmade_tag == "heap") {
			block_type = GRAVEL;
		} else {
			block_type = COARSE_DIRT;
		}
	} else if (landuse_tag == "quarry") {
		block_type = STONE;
	} else {
		block_type = GRASS_BLOCK;
	}
	const bool is_military = landuse_tag == "military";
	const auto military_tag = element.tags.find("military");
	const bool military_rough =
			is_military && military_tag != element.tags.end() &&
			(military_tag->second == "training_area" || military_tag->second == "range" ||
					military_tag->second == "danger_area" ||
					military_tag->second == "trench");
	const auto area_climate = editor.climate();

	// Use deterministic RNG seeded by element ID for consistent results across region boundaries
	auto rng = element_rng(element.id);

	// Get the area of the landuse element using cache
	const auto fill = flood_fill_cache.get_or_compute(element, args.timeout_ref());
	const auto &floor_area = *fill;
	const auto field_layout = landuse_tag == "farmland"
									  ? field_texture::FieldLayout::make_for_way(
												args.fields, args.scale, element)
									  : std::nullopt;

	// Trees ok to generate based on leaf_type
	std::vector<TreeType> trees_ok_to_generate;
	bool leaf_type_tagged = false;
	auto it_leaf_type = element.tags.find("leaf_type");
	if (it_leaf_type != element.tags.end()) {
		const std::string &leaf_type = it_leaf_type->second;
		leaf_type_tagged = leaf_type == "broadleaved" || leaf_type == "needleleaved";
		if (leaf_type == "broadleaved") {
			trees_ok_to_generate.push_back(TreeType::Oak);
			trees_ok_to_generate.push_back(TreeType::Birch);
			trees_ok_to_generate.push_back(TreeType::TallOak);
			trees_ok_to_generate.push_back(TreeType::Bush);
			trees_ok_to_generate.push_back(TreeType::AzaleaBush);
		} else if (leaf_type == "needleleaved") {
			trees_ok_to_generate.push_back(TreeType::Spruce);
			trees_ok_to_generate.push_back(TreeType::Pine);
		} else {
			trees_ok_to_generate.push_back(TreeType::Oak);
			trees_ok_to_generate.push_back(TreeType::Spruce);
			trees_ok_to_generate.push_back(TreeType::Birch);
			trees_ok_to_generate.push_back(TreeType::TallOak);
			trees_ok_to_generate.push_back(TreeType::Pine);
			trees_ok_to_generate.push_back(TreeType::Bush);
			trees_ok_to_generate.push_back(TreeType::AzaleaBush);
			trees_ok_to_generate.push_back(TreeType::Willow);
		}
	} else {
		trees_ok_to_generate.push_back(TreeType::Oak);
		trees_ok_to_generate.push_back(TreeType::Spruce);
		trees_ok_to_generate.push_back(TreeType::Birch);
		trees_ok_to_generate.push_back(TreeType::TallOak);
		trees_ok_to_generate.push_back(TreeType::Pine);
		trees_ok_to_generate.push_back(TreeType::Bush);
		trees_ok_to_generate.push_back(TreeType::AzaleaBush);
	}
	// Rust uses a shared slice for this palette. Keep the equivalent C++ list
	// outside the cell loop; constructing a vector for every landuse cell caused
	// needless allocation churn on large forests and fields.
	const std::optional<std::vector<Block>> protected_blocks(std::vector<Block>{
			BLACK_CONCRETE,
			GRAY_CONCRETE_POWDER,
			CYAN_TERRACOTTA,
			GRAY_CONCRETE,
			LIGHT_GRAY_CONCRETE,
			WHITE_CONCRETE,
			DIRT_PATH,
			SMOOTH_STONE,
			WATER,
	});
	const bool per_cell_woods = natural::woods_by_cell(args);
	const bool wild_land = landuse_tag == "forest" || landuse_tag == "meadow";
	const bool mown_land =
			landuse_tag == "village_green" ||
			(landuse_tag == "recreation_ground" &&
					floor_area.size() <=
							static_cast<std::size_t>(50000.0 * args.scale * args.scale));

	for (auto const &coord : floor_area) {
		int x = coord.first;
		int z = coord.second;
		if (in_hole(holes, x, z))
			continue;
		// Flood-fill results cover the source area. Skip cells only when they are
		// outside both this editor's write bounds and its ownership rectangle;
		// owned clip-margin cells still advance the deterministic material stream.
		if (!editor.in_bounds(x, z) && !editor.owns(x, z)) {
			if (landuse_tag == "industrial" || landuse_tag == "quarry")
				(void)rng.uniform(100);
			continue;
		}
		if (wild_land)
			editor.mark_ground(GroundMark::Wild, x, z);
		const auto plot =
				field_layout
						? std::optional<field_texture::Plot>{field_layout->plot_at(x, z)}
						: std::nullopt;
		const auto climate = editor.local_climate(x, z).value_or(area_climate);
		const auto forest_floor =
				landuse_tag == "forest" ? editor.forest_floor_at(x, z) : std::nullopt;

		// Apply per-block randomness for certain landuse types
		Block actual_block = block_type;
		if (plot) {
			actual_block = plot->surface(x, z);
		} else if (landuse_tag == "construction") {
			actual_block = construction_site::ground_block(
					x, z, construction_site::is_arid(climate));
		} else if (landuse_tag == "industrial") {
			// Industrial: primarily stone, with some stone bricks and smooth stone
			int random_value = static_cast<int>(rng.uniform(100));
			if (random_value < 70) {
				actual_block = STONE;
			} else if (random_value < 90) {
				actual_block = STONE_BRICKS;
			} else {
				actual_block = SMOOTH_STONE;
			}
		} else if (is_military) {
			const auto surface = military_ground(editor, climate, x, z, military_rough);
			if (!surface)
				continue;
			actual_block = *surface;
		} else if (forest_floor) {
			actual_block = *forest_floor;
		} else if (landuse_tag == "quarry") {
			int random_value = static_cast<int>(rng.uniform(100));
			if (random_value < 40) {
				actual_block = STONE;
			} else if (random_value < 60) {
				actual_block = GRAVEL;
			} else if (random_value < 80) {
				actual_block = COBBLESTONE;
			} else {
				actual_block = ANDESITE;
			}
		}

		// The persistent surface mask covers tracks and paved areas whose material
		// is not distinguishable through the legacy block palette alone.
		const bool is_protected = editor.surface_is_sealed(x, z) ||
								  editor.check_for_block(x, 0, z, protected_blocks);

		if (landuse_tag == "traffic_island") {
			editor.set_block(actual_block, x, 1, z, std::optional<std::vector<Block>>(),
					std::optional<std::vector<Block>>());
		} else if (landuse_tag == "construction") {
			if (!is_protected)
				editor.set_block(actual_block, x, 0, z,
						std::optional<std::vector<Block>>(),
						std::optional<std::vector<Block>>{std::vector<Block>{SPONGE}});
		} else if (landuse_tag == "railway") {
			// Ballast sits on the existing ground but must not overwrite roads or water.
			if (!is_protected)
				editor.set_block(actual_block, x, 0, z,
						std::optional<std::vector<Block>>(),
						std::optional<std::vector<Block>>{std::vector<Block>{SPONGE}});
		} else if (!is_protected) {
			editor.set_block(actual_block, x, 0, z, std::optional<std::vector<Block>>(),
					std::optional<std::vector<Block>>());
		}
		const bool has_land_cover = editor.ground && editor.ground->has_land_cover();
		const auto cover = has_land_cover ? editor.cover_class(x, z) : 0;
		if (mown_land && !editor.surface_is_sealed(x, z) &&
				editor.check_for_block(x, 0, z,
						std::optional<std::vector<Block>>{
								std::vector<Block>{GRASS_BLOCK}}) &&
				(!has_land_cover || cover == land_cover::LC_GRASSLAND ||
						cover == land_cover::LC_BUILT_UP ||
						cover == land_cover::LC_CROPLAND))
			editor.mark_ground(GroundMark::Lawn, x, z);

		// Scatter only on the owning tile and never on land-cover water. The
		// ground pass may include its halo, but plants there belong to that tile.
		if (editor.is_lc_water(x, z) || !editor.owns(x, z))
			continue;
		const bool roots = natural::piece_plants_at(args, x, z);

		if (landuse_tag == "cemetery") {
			if ((x % 3 == 0) && (z % 3 == 0)) {
				int random_choice = static_cast<int>(rng.uniform(100));
				// The first 15 values are intentionally empty; tombstones are
				// placed by the separate tombstone pass below, not by this flora roll.
				if (random_choice >= 15 && random_choice < 30) {
					if (editor.check_for_block(x, 0, z,
								std::optional<std::vector<Block>>{
										std::vector<Block>{PODZOL}})) {
						editor.set_block(RED_FLOWER, x, 1, z,
								std::optional<std::vector<Block>>(),
								std::optional<std::vector<Block>>());
					}
				} else if (roots && random_choice >= 30 && random_choice < 33 &&
						   editor.land_cover_backs_trees(x, z)) {
					Tree::create(editor, Coord{x, 1, z}, &building_footprints,
							&bridge_surface);
				} else if (!is_protected && random_choice >= 33 && random_choice < 35) {
					bush::place(editor, x, z, bush::Kind::Garden);
				} else if (!is_protected && random_choice >= 35 && random_choice < 37) {
					editor.set_block(FERN, x, 1, z, std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
				} else if (!is_protected && random_choice >= 37 && random_choice < 41) {
					editor.set_block(LARGE_FERN_LOWER, x, 1, z,
							std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
					editor.set_block(LARGE_FERN_UPPER, x, 2, z,
							std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
				}
			}
		} else if (landuse_tag == "forest") {
			const bool litter = editor.check_for_block(
					x, 0, z, ground_generation::forest_litter_blocks());
			if (editor.check_for_block(x, 0, z,
						std::optional<std::vector<Block>>{
								std::vector<Block>{GRASS_BLOCK}}) ||
					litter) {
				const bool floor = forest_floor.has_value();
				const double density = ground_generation::value_noise_01(x, z, 32);
				const int tree_threshold =
						std::max(5, static_cast<int>(60.0 - density * 45.0));
				std::optional<ChaCha8Rng> cell_rng;
				if (per_cell_woods)
					cell_rng.emplace(
							coord_rng(x, z, static_cast<std::uint64_t>(element.id)));
				auto &tree_rng = cell_rng ? *cell_rng : rng;
				const bool spawn_tree =
						tree_rng.uniform(static_cast<std::uint32_t>(tree_threshold)) == 0;
				if (spawn_tree) {
					const TreeType tree_type =
							trees_ok_to_generate.empty()
									? TreeType::Oak
									: trees_ok_to_generate[tree_rng.uniform(
											  static_cast<std::uint32_t>(
													  trees_ok_to_generate.size()))];
					if (roots || per_cell_woods)
						Tree::create_of_type(editor, Coord{x, 1, z}, tree_type,
								&building_footprints, &bridge_surface, false,
								std::nullopt, leaf_type_tagged);
				} else {
					// Rust only advances the area RNG for undergrowth when this cell
					// did not spawn a tree. Keep per-cell woods draws isolated above.
					const int random_choice = static_cast<int>(rng.uniform(30));
					if (random_choice == 2) {
						const int feature = 1 + static_cast<int>(rng.uniform(6));
						if (feature == 1) {
							if (roots)
								bush::place(editor, x, z, bush::Kind::Wild);
						} else if (feature == 5)
							editor.set_block(FERN, x, 1, z, std::nullopt, std::nullopt);
						else
							ground_decoration::place_scattered_flower(editor, x, z,
									ground_decoration::FlowerSetting::Forest);
					} else if (random_choice <= 12) {
						// Consume this draw for litter cells too, matching Rust's per-cell
						// RNG stream for every later forest decoration choice.
						const bool fern = rng.uniform(100) < 12;
						if (litter) {
							if (random_choice <= 3)
								editor.set_block(
										FERN, x, 1, z, std::nullopt, std::nullopt);
						} else if (fern)
							editor.set_block(FERN, x, 1, z, std::nullopt, std::nullopt);
						else if (!floor || random_choice <= 5)
							editor.set_block(GRASS, x, 1, z, std::nullopt, std::nullopt);
					}
				}
			}
		} else if (landuse_tag == "grass") {
			if (editor.check_for_block(x, 0, z,
						std::optional<std::vector<Block>>{
								std::vector<Block>{GRASS_BLOCK}})) {
				int r = static_cast<int>(rng.uniform(200));
				if (r == 0) {
					if (roots)
						bush::place(editor, x, z, bush::Kind::Garden);
				} else if (r <= 8) {
					editor.set_block(FERN, x, 1, z, std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
				} else if (r <= 170) {
					editor.set_block(GRASS, x, 1, z, std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
				}
			}
		} else if (landuse_tag == "flowerbed") {
			if (editor.check_for_block(x, 0, z,
						std::optional<std::vector<Block>>{std::vector<Block>{DIRT}}))
				ground_decoration::place_bed_flower(editor, x, z);
		} else if (landuse_tag == "greenfield") {
			if (editor.check_for_block(x, 0, z,
						std::optional<std::vector<Block>>{
								std::vector<Block>{GRASS_BLOCK}})) {
				int r = static_cast<int>(rng.uniform(200));
				if (r == 0) {
					if (roots)
						bush::place(editor, x, z, bush::Kind::Wild);
				} else if (r <= 2) {
					editor.set_block(FERN, x, 1, z, std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
				} else if (r < 17) {
					editor.set_block(GRASS, x, 1, z, std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
				}
			}
		} else if (landuse_tag == "meadow") {
			if (editor.check_for_block(x, 0, z,
						std::optional<std::vector<Block>>{
								std::vector<Block>{GRASS_BLOCK}})) {
				int random_choice = static_cast<int>(rng.uniform(1001));
				if (random_choice < 5 && editor.land_cover_backs_trees(x, z)) {
					if (roots)
						Tree::create(editor, Coord{x, 1, z}, &building_footprints,
								&bridge_surface);
				} else if (random_choice < 6) {
					ground_decoration::place_scattered_flower(
							editor, x, z, ground_decoration::FlowerSetting::Meadow);
				} else if (random_choice < 9) {
					if (roots)
						bush::place(editor, x, z, bush::Kind::Wild);
				} else if (random_choice < 40) {
					editor.set_block(FERN, x, 1, z, std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
				} else if (random_choice < 65) {
					editor.set_block(LARGE_FERN_LOWER, x, 1, z,
							std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
					editor.set_block(LARGE_FERN_UPPER, x, 2, z,
							std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
				} else if (random_choice < 825) {
					editor.set_block(GRASS, x, 1, z, std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
				}
			}
		} else if (landuse_tag == "orchard") {
			if (x % 18 == 0 && z % 10 == 0) {
				Tree::create(
						editor, Coord{x, 1, z}, &building_footprints, &bridge_surface);
			} else if (editor.check_for_block(x, 0, z,
							   std::optional<std::vector<Block>>{
									   std::vector<Block>{GRASS_BLOCK}})) {
				int r = static_cast<int>(rng.uniform(100));
				if (r == 0) {
					bush::place(editor, x, z, bush::Kind::Wild);
				} else if (r <= 2) {
					editor.set_block(FERN, x, 1, z, std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
				} else if (r <= 20) {
					editor.set_block(GRASS, x, 1, z, std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
				}
			}
		} else if ((landuse_tag == "vineyard" || landuse_tag == "brownfield" ||
						   landuse_tag == "landfill") &&
				   editor.check_for_block(x, 0, z,
						   std::optional<std::vector<Block>>{
								   std::vector<Block>{COARSE_DIRT}})) {
			int r = static_cast<int>(rng.uniform(150));
			if (r <= 3) {
				if (roots)
					bush::place(editor, x, z, bush::Kind::Low);
			} else if (r == 4) {
				editor.set_block(DEAD_BUSH, x, 1, z, std::nullopt, std::nullopt);
			} else if (r <= 15) {
				editor.set_block(GRASS, x, 1, z, std::nullopt, std::nullopt);
			}
		} else if (landuse_tag == "farmland") {
			if (field_layout) {
				if (plot && !is_protected)
					plant_field_plot(editor, *plot, actual_block, x, z);
			} else if (!editor.check_for_block(x, 0, z,
							   std::optional<std::vector<Block>>{
									   std::vector<Block>{WATER}})) {
				int r = static_cast<int>(rng.uniform(76));
				if (r == 0) {
					int special_choice = 1 + static_cast<int>(rng.uniform(10));
					if (special_choice <= 4) {
						editor.set_block(HAY_BALE, x, 1, z,
								std::optional<std::vector<Block>>(),
								std::optional<std::vector<Block>>{
										std::vector<Block>{SPONGE}});
					} else {
						bush::place(editor, x, z, bush::Kind::Low);
					}
				} else if (editor.check_for_block(x, 0, z,
								   std::optional<std::vector<Block>>{
										   std::vector<Block>{FARMLAND}})) {
					int crop_choice = static_cast<int>(rng.uniform(3));
					Block crop = WHEAT;
					if (crop_choice == 1)
						crop = CARROTS;
					else if (crop_choice == 2)
						crop = POTATOES;
					editor.set_block(crop, x, 1, z, std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
				}
			}
		} else if (landuse_tag == "quarry") {
			editor.set_block(STONE, x, -1, z,
					std::optional<std::vector<Block>>{std::vector<Block>{STONE}},
					std::optional<std::vector<Block>>());
			editor.set_block(STONE, x, -2, z,
					std::optional<std::vector<Block>>{std::vector<Block>{STONE}},
					std::optional<std::vector<Block>>());
			auto it = element.tags.find(std::string("resource"));
			if (it != element.tags.end()) {
				Block ore_block = STONE;
				std::string const &resource = it->second;
				if (resource == "iron_ore")
					ore_block = IRON_ORE;
				else if (resource == "coal")
					ore_block = COAL_ORE;
				else if (resource == "copper")
					ore_block = COPPER_ORE;
				else if (resource == "gold")
					ore_block = GOLD_ORE;
				else if (resource == "clay" || resource == "kaolinite")
					ore_block = CLAY;
				int abs_y = editor.get_absolute_y(x, 0, z);
				const auto resource_range = static_cast<int>(
						std::clamp<std::int64_t>(static_cast<std::int64_t>(abs_y) + 100,
								1, std::numeric_limits<int>::max()));
				int random_choice = static_cast<int>(rng.uniform(resource_range));
				if (random_choice < 5) {
					editor.set_block(ore_block, x, 0, z,
							std::optional<std::vector<Block>>{std::vector<Block>{STONE}},
							std::optional<std::vector<Block>>());
				}
			}
		}
		if (landuse_tag == "cemetery")
			structures::tombstone::maybe_place(editor, x, z, road_mask);
	}

	// Generate a stone brick wall fence around cemeteries
	if (landuse_tag == "cemetery") {
		// Generate cemetery fence
		for (std::size_t i = 1; i < element.nodes.size(); ++i) {
			const auto &prev = element.nodes[i - 1];
			const auto &cur = element.nodes[i];

			std::vector<std::tuple<int, int, int>> points =
					bresenham_line(prev.x, 0, prev.z, cur.x, 0, cur.z);
			for (const auto &[bx, _, bz] : points) {
				editor.set_block(STONE_BRICK_WALL, bx, 1, bz,
						std::optional<std::vector<Block>>(),
						std::optional<std::vector<Block>>());
				editor.set_block(STONE_BRICK_SLAB, bx, 2, bz,
						std::optional<std::vector<Block>>(),
						std::optional<std::vector<Block>>());
			}
		}
	}

	if (landuse_tag == "construction") {
		// Preserve the cache's shared fill when there are no holes, as Rust's
		// Arc-based without_holes does; copy only for the filtered case.
		const auto area_without_holes = without_holes(fill, holes);
		structures::crane::maybe_place_crane(
				editor, *area_without_holes, building_footprints);
		structures::excavator::scatter_excavators(editor, *area_without_holes);
		construction_site::furnish(
				editor, element, *area_without_holes, building_footprints);
	}

	if (landuse_tag == "farmland") {
		const auto area_without_holes = without_holes(fill, holes);
		structures::tractor::maybe_place_tractor(editor, *area_without_holes);
	}
}

void generate_landuse(WorldEditor &editor, ProcessedWay const &element, Args const &args,
		FloodFillCache const &flood_fill_cache,
		BuildingFootprintBitmap const &building_footprints,
		const RoadMaskBitmap &road_mask, const bridges::BridgeSurfaceMap &bridge_surface)
{
	generate_landuse_area(editor, element, args, flood_fill_cache, building_footprints,
			road_mask, bridge_surface, nullptr);
}

void generate_landuse_from_relation(WorldEditor &editor, ProcessedRelation const &rel,
		Args const &args, FloodFillCache const &flood_fill_cache,
		BuildingFootprintBitmap const &building_footprints,
		const RoadMaskBitmap &road_mask, const bridges::BridgeSurfaceMap &bridge_surface)
{
	if (rel.tags.contains("landuse") &&
			element_processing::landuse_paints_ground(rel.tags)) {
		// Process each outer member way individually using cached flood fill.
		// We intentionally do not combine all outer nodes into one mega-way,
		// because that creates a nonsensical polygon spanning the whole relation
		// extent, misses the flood fill cache, and can cause multi-GB allocations.
		InnerRings inners(rel);
		for (const auto &member : rel.members) {
			if (member.role != ProcessedMemberRole::Outer || !member.way)
				continue;
			const auto holes =
					flood_fill_cache.holes_in(*member.way, inners, args.timeout_ref());
			// Use relation tags so the member inherits the relation's landuse=* type.
			ProcessedWay way_with_rel_tags{member.way->id, member.way->nodes, rel.tags};
			if (const auto frame = member.way->tags.find(field_texture::FRAME_TAG);
					frame != member.way->tags.end())
				way_with_rel_tags.tags.insert_or_assign(frame->first, frame->second);
			generate_landuse_area(editor, way_with_rel_tags, args, flood_fill_cache,
					building_footprints, road_mask, bridge_surface,
					holes ? &*holes : nullptr);
		}
	}
}

/// Generates ground blocks for place=* areas (squares, neighbourhoods, etc.)
void generate_place(WorldEditor &editor, ProcessedWay const &element, Args const &args,
		FloodFillCache const &flood_fill_cache)
{
	auto it_place = element.tags.find("place");
	if (it_place == element.tags.end()) {
		return;
	}

	const std::string &place_tag = it_place->second;

	// Determine block type based on place tag
	Block block_type;
	if (place_tag == "square") {
		block_type = STONE_BRICKS;
	} else if (place_tag == "neighbourhood" || place_tag == "city_block" ||
			   place_tag == "quarter" || place_tag == "suburb") {
		return;
	} else {
		return;
	}

	// Get the area using flood fill cache
	const auto floor_area = flood_fill_cache.get_or_compute(element, args.timeout_ref());

	// Place ground blocks
	for (auto const &coord : *floor_area) {
		int x = coord.first;
		int z = coord.second;
		editor.set_block(block_type, x, 0, z, std::optional<std::vector<Block>>(),
				std::optional<std::vector<Block>>());
	}
}

}
}
