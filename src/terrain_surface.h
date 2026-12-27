#pragma once

#include "block_definitions.h"
#include "land_cover/land_cover.h"
#include "biome.h"
#include "../../arnis_world_editor.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

namespace arnis::terrain_surface
{

enum class Rock : std::uint8_t
{
	Grey,
	Red
};

std::pair<int, int> fray_red_earth(int x, int z);

template <typename EcoregionAt>
Rock rock_at(biome::Climate climate, int x, int z, EcoregionAt &&ecoregion_at)
{
	if (!biome::climate_is_dry(climate))
		return Rock::Grey;
	const auto [sample_x, sample_z] = fray_red_earth(x, z);
	return biome::red_earth(climate, ecoregion_at(sample_x, sample_z)) ? Rock::Red
																	   : Rock::Grey;
}

struct Strata
{
	int x{0};
	int z{0};
	double warp{0};
	static Strata at(int x, int z);
	Block block(int y) const;
};

void fill_strata(::arnis::WorldEditor &editor, int x, int z, int y_min, int y_max,
		bool streaks = false, Rock rock = Rock::Grey);

struct TalusField
{
	static constexpr int STEP = 4;
	static constexpr std::size_t SIDE = 15;
	int x0{0}, z0{0};
	std::array<double, SIDE * SIDE> heights{};
	double highest{0}, correction{1};
	static std::optional<TalusField> build(const ::arnis::Ground &, int chunk_x,
			int chunk_z, int origin_x, int origin_z);
	double near_(int x, int z, double here) const;
};

const std::vector<Block> &talus_buries();
bool takes_talus(std::uint8_t cover);
std::optional<std::pair<Block, Block>> talus_palette(
		int x, int z, double nearr, std::uint8_t cover, Rock rock = Rock::Grey);
std::pair<Block, Block> steep_palette(int x, int z, int ground_y, int slope,
		uint8_t cover, Rock rock, const std::function<double()> &convexity);
double hollow_shape(double convexity);
bool is_peat_climate(biome::Climate climate, double abs_latitude);
std::pair<Block, Block> peat_bog(int x, int z);
std::pair<Block, Block> glacier_ice(
		int x, int z, int slope, const std::function<double()> &convexity);
std::pair<Block, Block> bare_rock_palette(int x, int z, Rock rock = Rock::Grey);

struct Snow
{
	enum class Kind
	{
		None,
		Layer,
		Block
	};

	Kind kind = Kind::None;
	std::uint8_t max_layers = 0;

	static constexpr Snow none() { return {}; }
	static constexpr Snow layer(std::uint8_t max_layers)
	{
		return {Kind::Layer, max_layers};
	}
	static constexpr Snow block() { return {Kind::Block, 0}; }
	constexpr bool is_none() const { return kind == Kind::None; }
	constexpr bool is_block() const { return kind == Kind::Block; }
};
// Convert partial snow cover to its Java snow-layer depth (one through seven
// eighths), following the terrain's unrounded height within the top block.
inline std::uint8_t snow_eighths(
		Snow snow, const std::optional<double> &terrain_rise = std::nullopt)
{
	if (snow.kind == Snow::Kind::None)
		return 0;
	const auto smooth = static_cast<std::uint8_t>(
			terrain_rise && *terrain_rise >= 0.0 && *terrain_rise < 1.0
					? std::min(std::round(*terrain_rise * 8.0), 7.0)
					: 0.0);
	if (snow.kind == Snow::Kind::Block)
		return smooth;
	return std::clamp<std::uint8_t>(
			smooth, 1, std::max<std::uint8_t>(snow.max_layers, 1));
}
struct SnowLine
{
	int threshold_y{std::numeric_limits<int>::max()};
	double band_blocks{4};
	double pole_x{0}, pole_z{0};
	SnowLine() = default;
	SnowLine(int threshold, double blocks_per_meter, double latitude = 0,
			double rotation = 0);
	double depth(int x, int z, int y) const;
	double shade(double gradient_x, double gradient_z, double slope) const;
};
bool is_plausible_ice(double depth, biome::Climate climate);
inline constexpr double SNOW_MIN_DEPTH = -1.5;
Snow snow_cover(double depth, double slope, const std::function<double()> &convexity,
		double shade, int x, int z);
double glacier_depth(double depth);
inline const std::pair<Block, Block> GLACIER_ICE{PACKED_ICE, PACKED_ICE};
void place_snow_layer(::arnis::WorldEditor &editor, int x, int ground_y, int z,
		std::optional<Block> top, std::uint8_t eighths = 1);
inline bool is_glacier_cover(uint8_t cover)
{
	return cover == land_cover::LC_SNOW_ICE;
}
inline bool is_ice(const Block &block)
{
	return block == ICE || block == PACKED_ICE || block == BLUE_ICE;
}

}
