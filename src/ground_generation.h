#pragma once

//#include "../../../arnis_adapter.h"
#include "args.h"
#include "floodfill_cache.h"
#include "element_processing/bridges.h"

#include <utility>

namespace arnis::ground_generation
{

// Stable value noise shared by terrain-adjacent feature generators.  This is
// intentionally public: Rust's natural and land-use passes use the same field
// to make borders deterministic across independently generated tiles.
double value_noise_01(int x, int z, int scale);
double value_noise_salted(int x, int z, int scale, std::uint32_t salt);
double geo_noise_salted(int x, int z, int scale, std::uint32_t salt);
double patch_noise(int x, int z, int scale, std::uint32_t salt);
double ground_noise(int x, int z, int scale, std::uint32_t salt);
std::pair<Block, Block> built_up_patch(int x, int z);
std::optional<Block> mapped_forest_floor(const WorldEditor &editor, int x, int z);
std::pair<bool, bool> canopy_verdict(const WorldEditor &editor, int x, int z,
		int origin_x, int origin_z, int spacing, bool schematic_trees, double scale);
const std::vector<Block> &forest_litter_blocks();

void generate_ground_layer(WorldEditor &editor, const Args &args, const XZBBox &xzbbox,
		const BuildingFootprintBitmap &building_footprints,
		const CoordinateBitmap *tunnel_footprint = nullptr,
		const bridges::BridgeSurfaceMap *bridge_surface = nullptr,
		bool show_progress = false);
// Tile/streaming entry point.  The shared land-cover grid remains referenced
// to xzbbox while only the inclusive iteration bounds are generated.
void generate_ground_region(WorldEditor &editor, const Args &args, const XZBBox &xzbbox,
		const BuildingFootprintBitmap &building_footprints, int iter_min_x,
		int iter_max_x, int iter_min_z, int iter_max_z,
		const CoordinateBitmap *tunnel_footprint = nullptr,
		const bridges::BridgeSurfaceMap *bridge_surface = nullptr,
		bool show_progress = false);

}
