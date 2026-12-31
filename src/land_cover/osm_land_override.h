#pragma once

#include "../../../arnis_adapter.h"
#include "land_cover.h"

#include <optional>
#include <functional>
#include <string>

namespace arnis
{
class CoordinateBitmap;
}

namespace arnis::land_cover
{
inline constexpr double SHORE_BAND_M = 15.0;

// Shared OSM deck classification used when deciding whether an extracted
// building footprint over ESA water is actually supported by a mapped pier.
bool is_over_water_structure(const tags_t &tags);
std::optional<int> over_water_half_width(const ProcessedWay &way, double scale);

void apply_osm_land_override(LandCoverData &land_cover, std::size_t world_width,
		std::size_t world_height, const std::vector<ProcessedElement> &elements,
		const XZBBox &bbox, double scale,
		std::optional<int> channel_width_cap = std::nullopt,
		const CoordinateBitmap *roads_at_grade = nullptr,
		std::vector<std::vector<float>> *terrain = nullptr,
		double blocks_per_meter = 0.0);
// Reclassify enclosed ESA-water patches that overlap mapped OSM land and restore
// terrain heights flattened by coastal-water leveling. Returns changed cells.
std::size_t drop_unmapped_water(LandCoverData &land_cover,
		std::vector<std::vector<float>> *terrain, std::size_t world_width,
		std::size_t world_height, const std::vector<ProcessedElement> &elements,
		const XZBBox &bbox, double scale, double blocks_per_meter,
		std::optional<int> channel_width_cap = std::nullopt,
		const CoordinateBitmap *roads_at_grade = nullptr);
std::size_t level_walled_basins(LandCoverData &land_cover,
		std::vector<std::vector<float>> &terrain, std::size_t terrain_width,
		std::size_t terrain_height, std::size_t world_width, std::size_t world_height,
		double blocks_per_meter, const std::vector<ProcessedElement> &elements,
		const XZBBox &bbox,
		const std::function<bool(const std::string &, std::uint64_t)> &built);
}
