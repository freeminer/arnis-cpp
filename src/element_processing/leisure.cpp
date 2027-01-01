#include <string>
#include <tuple>
#include <utility>
#include <optional>
#include <algorithm>

// Project headers
#include "../args.h"
#include "../biome.h"
#include "../floodfill_cache.h"
#include "block_definitions.h"
#include "bresenham.h"
#include "tree.h"
#include "floodfill.h"
#include "../osm_parser.h"
#include "world_editor.h"
#include "surfaces.h"
#include "sport_pitches.h"
#include "ice_rinks.h"
#include "raceways.h"
#include "bridges.h"
#include "../ground_decoration.h"
#include "bush.h"
#include "../structures/structures.h"
#include "../deterministic_rng.h"
#include "../../../arnis_adapter.h"
namespace arnis
{

namespace leisure
{
static bool ground_playground(const tags_t &tags)
{
	const auto location = tags.get("location");
	const auto bridge = tags.get("bridge");
	const auto level = tags.get("level");
	const auto layer = tags.get("layer");
	return tags.get("indoor") != "yes" && location != "underground" &&
		   location != "roof" && location != "rooftop" &&
		   (bridge.empty() || bridge == "no") && (level.empty() || level == "0") &&
		   (layer.empty() || layer.front() != '-');
}

static void generate_leisure_area(WorldEditor &editor, const ProcessedWay &element,
		const Args &args, FloodFillCache const &flood_fill_cache,
		BuildingFootprintBitmap const &building_footprints,
		const bridges::BridgeSurfaceMap &bridge_surface, const RoadMaskBitmap &road_mask,
		const Holes *holes)
{
	auto leisure_it = element.tags.find(std::string("leisure"));
	if (leisure_it != element.tags.end()) {
		const std::string &leisure_type = leisure_it->second;
		// A nature_reserve is a boundary around whatever grows there. Land-cover
		// generation owns its vegetation; treating the whole polygon as lawn erases it.
		if (leisure_type == "nature_reserve" ||
				(leisure_type == "playground" && !ground_playground(element.tags)))
			return;
		std::optional<std::pair<int, int>> previous_node = std::nullopt;
		std::tuple<int, int, int> corner_addup = std::make_tuple(0, 0, 0);
		std::vector<std::pair<int, int>> current_leisure;

		Block block_type = GRASS_BLOCK;
		if (leisure_type == "park" || leisure_type == "garden" ||
				leisure_type == "disc_golf_course" || leisure_type == "golf_course") {
			block_type = GRASS_BLOCK;
		} else if (leisure_type == "schoolyard") {
			block_type = BLACK_CONCRETE;
		} else if (leisure_type == "playground" || leisure_type == "dog_park") {
			const bool dry =
					!element.nodes.empty() &&
					biome::climate_is_dry(editor.local_climate(element.nodes.front().x,
														element.nodes.front().z)
												  .value_or(editor.climate()));
			block_type = dry ? SAND : GRASS_BLOCK;
		} else if (leisure_type == "recreation_ground") {
			block_type = GRASS_BLOCK;
		} else if (leisure_type == "beach_resort") {
			block_type = SAND;
		} else if (leisure_type == "pitch") {
			block_type = GREEN_STAINED_HARDENED_CLAY;
		} else if (leisure_type == "swimming_area" || leisure_type == "marina") {
			block_type = WATER;
		} else if (leisure_type == "bathing_place") {
			block_type = SMOOTH_SANDSTONE;
		} else if (leisure_type == "outdoor_seating") {
			block_type = SMOOTH_STONE;
		} else if (leisure_type == "water_park" || leisure_type == "slipway") {
			block_type = LIGHT_GRAY_CONCRETE;
		} else if (leisure_type == "ice_rink") {
			block_type = PACKED_ICE;
		} else if (leisure_type == "track") {
			block_type = raceways::track_area_block(element.tags).value_or(GRASS_BLOCK);
		} else {
			block_type = GRASS_BLOCK;
		}
		if (leisure_type == "pitch" || leisure_type == "track")
			if (const auto sport_surface = sport_pitches::default_surface(element.tags))
				block_type = *sport_surface;

		std::optional<Block> mapped_surface;
		if (auto surf_it = element.tags.find(std::string("surface"));
				surf_it != element.tags.end()) {
			if (leisure_type == "playground" && surf_it->second == "rubber") {
				mapped_surface = RED_TERRACOTTA;
			} else if (const auto surface_blocks =
							   surfaces::get_blocks_for_surface(surf_it->second);
					   !surface_blocks.empty()) {
				mapped_surface = surface_blocks.front();
			}
		}
		if (mapped_surface)
			block_type = *mapped_surface;
		const bool spares_nested_turf =
				block_type != GRASS_BLOCK && !is_sealed_leisure_surface(leisure_type);

		// Rust parity: decide whether the capped fill is usable before drawing
		// the perimeter, otherwise a refused huge ring leaves an orphan border.
		const auto fill_result = flood_fill_cache.get_or_compute(element, args.timeout);
		const auto &filled_area = *fill_result;
		if (filled_area.empty() && is_oversized_ring(element))
			return;
		if (leisure_type == "ice_rink") {
			ice_rinks::generate_ice_rink(editor, element, filled_area, holes);
			return;
		}
		const bool turf = leisure_type == "pitch" && block_type == GRASS_BLOCK;
		const bool repaves = block_type != GRASS_BLOCK;
		const bool spare_apron = leisure_type == "sports_centre" &&
								 !element.tags.contains("surface") &&
								 editor.has_pit_apron();
		const bool splash_pad = element.tags.get("playground") == "splash_pad";
		const bool beds =
				(leisure_type == "schoolyard" || leisure_type == "playground") &&
				(block_type == GRAY_CONCRETE_POWDER || block_type == BLACK_CONCRETE) &&
				!splash_pad;
		const auto paving = [&](int x, int z) {
			if (beds && !road_mask.contains(x, z))
				if (const auto bed = editor.mapped_tree_bed(x, z))
					return *bed;
			return block_type;
		};

		for (const ProcessedNode &node : element.nodes) {
			if (previous_node.has_value()) {
				std::pair<int, int> prev = previous_node.value();
				std::vector<std::tuple<int, int, int>> bresenham_points =
						bresenham_line(prev.first, 0, prev.second, node.x, 0, node.z);
				for (const std::tuple<int, int, int> &t : bresenham_points) {
					int bx = std::get<0>(t);
					int bz = std::get<2>(t);
					// On a mapped road or path only grass is replaceable; other edges
					// can use the normal paved-surface whitelist.
					if (edge_in_hole(holes, bx, bz) ||
							(repaves && editor.is_turf(bx, bz)) ||
							(spare_apron && editor.in_pit_apron(bx, bz)))
						continue;
					static const std::vector<Block> road_edge_over{GRASS_BLOCK};
					static const std::vector<Block> normal_edge_over{GRASS_BLOCK,
							STONE_BRICKS, SMOOTH_STONE, LIGHT_GRAY_CONCRETE, COBBLESTONE,
							COBBLED_DEEPSLATE, GRAY_CONCRETE};
					const auto &edge_over = road_mask.contains(bx, bz) ? road_edge_over
																	   : normal_edge_over;
					editor.set_block(paving(bx, bz), bx, 0, bz,
							std::optional<std::vector<Block>>(edge_over), std::nullopt);
				}

				current_leisure.push_back(std::make_pair(node.x, node.z));
				std::get<0>(corner_addup) += node.x;
				std::get<1>(corner_addup) += node.z;
				std::get<2>(corner_addup) += 1;
			}
			previous_node = std::make_pair(node.x, node.z);
		}

		if (corner_addup != std::make_tuple(0, 0, 0)) {
			// Match Rust: a single deterministic stream is consumed only when the
			// closed area is actually processed.
			auto rng = element_rng(static_cast<std::uint64_t>(element.id));
			std::vector<std::pair<int, int>> polygon_coords;
			polygon_coords.reserve(element.nodes.size());
			for (const ProcessedNode &n : element.nodes) {
				polygon_coords.push_back(std::make_pair(n.x, n.z));
			}

			for (const std::pair<int, int> &p : filled_area) {
				int x = p.first;
				int z = p.second;
				if (in_hole(holes, x, z) || (spare_apron && editor.in_pit_apron(x, z)))
					continue;
				// Cached polygons cover the entire source tile, not just this chunk.
				// Let the editor reject out-of-bounds writes, but avoid terrain reads
				// for cells this editor cannot own.
				if (!editor.pos_ok(x, z))
					continue;
				if (leisure_type == "schoolyard" && editor.nested_area_owns(x, z))
					continue;
				if (spares_nested_turf && editor.surface_is_sealed(x, z))
					continue;
				if (repaves && editor.is_turf(x, z))
					continue;
				if (turf)
					editor.register_turf(x, z);
				editor.set_block(paving(x, z), x, 0, z,
						std::optional<std::vector<Block>>({GRASS_BLOCK}), std::nullopt);

				// Add decorative elements for parks and gardens
				if ((leisure_type == "park" || leisure_type == "garden") &&
						editor.owns(x, z) &&
						editor.check_for_block(x, 0, z,
								std::optional<std::vector<Block>>({GRASS_BLOCK})) &&
						!editor.surface_is_sealed(x, z) && !editor.is_lc_water(x, z)) {
					const bool has_cover =
							editor.ground && editor.ground->has_land_cover();
					const auto cover = has_cover ? editor.cover_class(x, z) : 0;
					const bool lawn =
							editor.in_bounds(x, z) &&
							land_cover::mown_cover(
									has_cover ? std::optional<std::uint8_t>(cover)
											  : std::nullopt);
					if (lawn)
						editor.mark_ground(GroundMark::Lawn, x, z);

					int random_choice = static_cast<int>(rng.uniform(1000));

					if (random_choice < 30 && !lawn) {
						if (random_choice < 22) {
							ground_decoration::place_scattered_flower(editor, x, z,
									ground_decoration::FlowerSetting::Garden);
						} else {
							editor.set_block(FERN, x, 1, z, std::nullopt, std::nullopt);
						}
					} else if (random_choice < 15) {
						ground_decoration::place_scattered_flower(
								editor, x, z, ground_decoration::FlowerSetting::Garden);
					} else if (random_choice < 90 && !lawn) {
						// Grass
						editor.set_block(GRASS, x, 1, z, std::nullopt, std::nullopt);
					} else if (random_choice >= 30 && random_choice < 45) {
						editor.set_block(GRASS, x, 1, z, std::nullopt, std::nullopt);
					} else if (random_choice >= 90 && random_choice < 105) {
						bush::place(editor, x, z, bush::Kind::Garden);
					} else if (random_choice >= 105 && random_choice < 120) {
						if (editor.land_cover_backs_trees(x, z))
							Tree::create(editor, {x, 1, z}, &building_footprints,
									&bridge_surface);
						else
							editor.set_block(GRASS, x, 1, z, std::nullopt, std::nullopt);
					}
				}
			}

			if (leisure_type == "playground" || leisure_type == "recreation_ground" ||
					leisure_type == "pitch" || leisure_type == "track") {
				// Match Rust's Arc-backed fill: keep the cached allocation when there
				// are no holes, and only materialize a filtered list when needed.
				const auto area_without_holes = without_holes(fill_result, holes);
				if (leisure_type == "playground" &&
						!generation_mode_natural_land_cover(args.mode) && !splash_pad)
					structures::playground::scatter_playgrounds(editor,
							*area_without_holes, &road_mask, &building_footprints,
							&bridge_surface, element.id, mapped_surface.value_or(SAND));
				if (leisure_type == "pitch" || leisure_type == "track") {
					const auto &vegetation = ground_decoration::loose_plant_blocks();
					for (const auto &[x, z] : *area_without_holes) {
						if (editor.is_hedge(x, z))
							continue;
						editor.set_block(AIR, x, 1, z, vegetation, std::nullopt);
					}
					sport_pitches::draw_pitch_markings(
							editor, element, *area_without_holes, block_type);
				}
			}
		}
	}
}

void generate_leisure(WorldEditor &editor, const ProcessedWay &element, const Args &args,
		FloodFillCache const &flood_fill_cache,
		BuildingFootprintBitmap const &building_footprints,
		const bridges::BridgeSurfaceMap &bridge_surface, const RoadMaskBitmap &road_mask)
{
	generate_leisure_area(editor, element, args, flood_fill_cache, building_footprints,
			bridge_surface, road_mask, nullptr);
}

void generate_leisure_from_relation(WorldEditor &editor, const ProcessedRelation &rel,
		const Args &args, FloodFillCache const &flood_fill_cache,
		BuildingFootprintBitmap const &building_footprints,
		const bridges::BridgeSurfaceMap &bridge_surface, const RoadMaskBitmap &road_mask)
{
	auto leisure_it = rel.tags.find(std::string("leisure"));
	if (leisure_it != rel.tags.end() &&
			(leisure_it->second == "park" ||
					(leisure_it->second == "track" &&
							raceways::track_area_block(rel.tags).has_value()))) {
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
			// Inherit the relation's leisure type for each independently cached ring.
			ProcessedWay way_with_rel_tags;
			way_with_rel_tags.id = member.way->id;
			way_with_rel_tags.nodes = member.way->nodes;
			way_with_rel_tags.tags = rel.tags;
			generate_leisure_area(editor, way_with_rel_tags, args, flood_fill_cache,
					building_footprints, bridge_surface, road_mask,
					holes ? &*holes : nullptr);
		}
	}
}
}

}
