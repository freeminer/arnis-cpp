#pragma once

#include <cstdint>
#include <vector>
#include <string>
#include <tuple>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <limits>
namespace arnis
{
class ProcessedElement;
class CoordinateBitmap;
}
struct XZBBox;

namespace arnis::land_cover
{
enum class Source
{
	OSMOverride,
	ESAWorldCover
};
std::string esa_tile_url(int tile_lat, int tile_lng);
std::vector<std::tuple<int, int, std::string>> esa_tiles_for_bbox(
		double min_lat, double min_lng, double max_lat, double max_lng);
bool fetch_esa_tile(const std::string &url, const std::filesystem::path &cache_file);
// Removes cached ESA tiles and returns the number of files removed.
std::size_t clear_land_cover_cache(const std::filesystem::path &cache_dir);

inline constexpr uint8_t LC_TREE_COVER = 10;
inline constexpr uint8_t LC_SHRUBLAND = 20;
inline constexpr uint8_t LC_GRASSLAND = 30;
inline constexpr uint8_t LC_CROPLAND = 40;
inline constexpr uint8_t LC_BUILT_UP = 50;
inline constexpr uint8_t LC_BARE = 60;
inline constexpr uint8_t LC_BEACH = 61;
inline constexpr uint8_t LC_SNOW_ICE = 70;
inline constexpr uint8_t LC_WATER = 80;
inline constexpr uint8_t LC_WETLAND = 90;
inline constexpr uint8_t LC_MANGROVES = 95;

// Open grass, built ground and cropland can be kept as a mown lawn. Forest and
// scrub in a park retain their wild undergrowth; without land cover, use the
// mapped leisure area as a lawn, matching Rust's mown_cover(None).
inline bool mown_cover(std::optional<uint8_t> cover)
{
	return !cover || *cover == LC_GRASSLAND || *cover == LC_BUILT_UP ||
		   *cover == LC_CROPLAND;
}
inline constexpr uint8_t LC_MOSS = 100;

// A decoded ESA WorldCover tile.  Pixels are row-major, with (0, 0) at the
// north-west corner, exactly as in the COG.  Keeping decoding separate from
// assembly lets embedders use their own HTTP/cache/TIFF implementation.
struct EsaRasterTile
{
	int south_lat{0};
	int west_lng{0};
	// Optional exact extent for a cropped COG window.  When unset, the
	// canonical 3x3-degree ESA tile extent is used.
	double min_lat{0.0};
	double max_lat{0.0};
	double min_lng{0.0};
	double max_lng{0.0};
	std::size_t width{0};
	std::size_t height{0};
	std::vector<uint8_t> pixels;
	// Exact COG resolution; avoids recovering it from rounded crop extents.
	double pixels_per_degree{0.0};

	bool valid() const
	{
		return width != 0 && height != 0 && pixels.size() >= width * height;
	}
	bool contains(double lat, double lng) const
	{
		const double south = min_lat != max_lat ? min_lat : south_lat;
		const double north = min_lat != max_lat ? max_lat : south_lat + 3.0;
		const double west = min_lng != max_lng ? min_lng : west_lng;
		const double east = min_lng != max_lng ? max_lng : west_lng + 3.0;
		return lat >= south && lat <= north && lng >= west && lng <= east;
	}
	uint8_t sample(double lat, double lng) const;
};

// Geographic extent used by the library-facing ESA assembler.  Coordinates
// are WGS84 degrees and must be ordered south/west to north/east.
struct GeographicBounds
{
	double min_lat{0.0};
	double min_lng{0.0};
	double max_lat{0.0};
	double max_lng{0.0};
	bool valid() const { return min_lat <= max_lat && min_lng <= max_lng; }
};

struct WaterBlendMask
{
	std::size_t width = 0, height = 0, words_per_row = 0;
	std::vector<std::uint64_t> bits;
	bool contains(int x, int z) const;
};

struct LandCoverData
{
	std::vector<std::vector<uint8_t>> grid;
	std::vector<std::vector<uint8_t>> water_distance;
	// OSM-mapped lakes, rivers and canals, packed one bit per land-cover cell.
	std::vector<std::uint64_t> inland_water_bits;
	struct BeachTileIndex
	{
		std::vector<std::uint64_t> bits;
		std::size_t width = 0;
		bool any = false;
	};
	struct BeachTileCache
	{
		std::mutex mutex;
		std::shared_ptr<const BeachTileIndex> index;
	};
	mutable std::shared_ptr<BeachTileCache> beach_tile_cache =
			std::make_shared<BeachTileCache>();
	struct WaterBlendCache
	{
		std::mutex mutex;
		std::optional<WaterBlendMask> mask;
		std::size_t mask_width = 0, mask_height = 0;
	};
	mutable std::shared_ptr<WaterBlendCache> water_blend_cache =
			std::make_shared<WaterBlendCache>();
	std::size_t width{0};
	std::size_t height{0};
	double cells_per_meter{1.0};
	// Retain source data for shoreline/vector operations, matching Rust's
	// geographic mapping through shoreline reconstruction.
	GeographicBounds source_bounds{};

	bool inland_water_at(std::size_t x, std::size_t z) const
	{
		if (x >= width || z >= height ||
				z > (std::numeric_limits<std::size_t>::max() - x) / width)
			return false;
		const auto i = z * width + x;
		return i / 64 < inland_water_bits.size() &&
			   ((inland_water_bits[i / 64] >> (i % 64)) & 1U) != 0;
	}
	void set_inland_water(std::size_t x, std::size_t z)
	{
		if (x >= width || z >= height || width == 0 ||
				z > (std::numeric_limits<std::size_t>::max() - x) / width)
			return;
		const auto i = z * width + x;
		if (inland_water_bits.size() <= i / 64)
			inland_water_bits.resize(i / 64 + 1);
		inland_water_bits[i / 64] |= std::uint64_t{1} << (i % 64);
	}
	void clear_inland_water()
	{
		if (height != 0 && width > std::numeric_limits<std::size_t>::max() / height) {
			inland_water_bits.clear();
			return;
		}
		inland_water_bits.assign(width * height / 64 + (width * height % 64 != 0), 0);
	}
	void clear_inland_water(std::size_t x, std::size_t z)
	{
		if (x >= width || z >= height || width == 0)
			return;
		const auto i = z * width + x;
		if (i / 64 < inland_water_bits.size())
			inland_water_bits[i / 64] &= ~(std::uint64_t{1} << (i % 64));
	}

	const WaterBlendMask &water_blend_mask(
			std::size_t world_width, std::size_t world_height) const;
	bool beach_within(std::size_t x, std::size_t z, std::size_t reach) const;
	void invalidate_water_blend_grid();
	void remap_rows_to_mercator(double lat_top, double lat_bottom);
	void crop(std::size_t x0, std::size_t z0, std::size_t width, std::size_t height);
};

// Reclassify bare cells connected to water within the Rust beach reach.
void mark_beaches(LandCoverData &data);

// Assemble an elevation-aligned classification grid from decoded ESA rasters.
// Missing/no-data pixels remain zero until `fill_land_cover_gaps`; an empty
// `LandCoverData` is returned when no valid ESA class covered the extent.
LandCoverData assemble_land_cover_data(const GeographicBounds &bbox,
		std::size_t grid_width, std::size_t grid_height,
		const std::vector<EsaRasterTile> &tiles, bool smooth_boundaries = true,
		std::optional<double> frame_meters_per_cell = std::nullopt);

// Rust-equivalent remote ESA provider. It uses HTTP ranges and therefore never
// downloads an entire WorldCover COG; failures of individual tiles are
// tolerated and yield an empty result only when no tile contributes a class.
LandCoverData fetch_land_cover_data(const GeographicBounds &bbox, std::size_t grid_width,
		std::size_t grid_height, bool smooth_boundaries = true,
		std::optional<double> frame_meters_per_cell = std::nullopt);

// Public equivalents of the Rust post-read cleanup stages.  They are useful
// when a provider streams or incrementally updates a classification grid.
void fill_land_cover_gaps(
		std::vector<std::vector<uint8_t>> &grid, std::size_t width, std::size_t height);
void smooth_land_cover_boundaries(std::vector<std::vector<uint8_t>> &grid,
		std::size_t width, std::size_t height, double cells_per_meter = 1.0);
bool reconstruct_water_shoreline(
		LandCoverData &data, const std::vector<EsaRasterTile> &source_tiles);

uint64_t coord_hash(int32_t x, int32_t z);
// Seed-independent coordinate hash for geographic masks and noise fields.
uint64_t geo_coord_hash(int32_t x, int32_t z);

// First non-water, non-nodata class found on successive Chebyshev rings,
// matching Rust's nearest_land_class helper.
std::optional<uint8_t> nearest_land_class(const std::vector<std::vector<uint8_t>> &grid,
		std::size_t width, std::size_t height, std::size_t x, std::size_t z, int radius);

std::vector<std::vector<uint8_t>> compute_water_distance(
		const std::vector<std::vector<uint8_t>> &grid, std::size_t width,
		std::size_t height);
void water_distance_after_drop(const std::vector<std::vector<uint8_t>> &grid,
		std::vector<std::vector<uint8_t>> &distance, std::size_t width,
		const std::vector<std::size_t> &dropped);

std::vector<std::vector<float>> compute_water_blend_smooth(
		const std::vector<std::vector<uint8_t>> &grid, std::size_t width,
		std::size_t height, double cells_per_meter = 1.0);

void apply_bridge_land_cover_repair(LandCoverData &data,
		std::vector<std::vector<float>> &heights, std::size_t world_width,
		std::size_t world_height, const std::vector<ProcessedElement> &elements,
		const XZBBox &bbox, double scale);
void apply_osm_land_override(LandCoverData &land_cover, std::size_t world_width,
		std::size_t world_height, const std::vector<ProcessedElement> &elements,
		const XZBBox &bbox, double scale, std::optional<int> channel_width_cap,
		const CoordinateBitmap *roads_at_grade, std::vector<std::vector<float>> *terrain,
		double blocks_per_meter);
}
