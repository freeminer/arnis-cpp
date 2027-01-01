#include "ground_generation.h"

#include "block_definitions.h"
#include "element_processing/tree.h"
#include "survey/place.h"
#include "element_processing/bush.h"
#include "element_processing/swimming_pools.h"
#include "element_processing/fm_pistes.h"
#include "element_processing/field_texture.h"
#include "element_processing/surfaces.h"
#include "land_cover/land_cover.h"
#include "trees/schematic.h"
#include "climate.h"
#include "celestial.h"
#include "canopy/canopy.h"
#include "deterministic_rng.h"
#include "world_editor/floor_state.h"
#include "terrain_surface.h"
#include "ecoregion.h"
#include "trees/mapped.h"
#include "biome.h"
#include "ground_decoration.h"
#include "ground_scatter.h"
#include "surface.h"
#include "progress.h"
#include "water_depth.h"
#include "rust_numeric.h"
#include "fm_garden_land.h"
#include "one_world.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <optional>
#include <limits>
#include <string_view>
#include <utility>
#include <vector>
#include <iostream>

namespace arnis::ground_generation
{

namespace
{

constexpr int CHUNK_SIZE = 16;
constexpr std::uint32_t SALT_FOREST_LITTER = 0xF0E57117u;
constexpr std::uint32_t SALT_SHRUB_DIRT = 0x5B7BD127u;
constexpr std::uint32_t SALT_BARE_EARTH = 0xBA4EEA27u;
constexpr std::uint32_t SALT_PAVING_WEAR = 0xBA7E3EA1u;
constexpr std::uint32_t SALT_PAVING_KIND = 0xBA7E3EA2u;
constexpr std::uint32_t SALT_GARDEN = 0x6A2DE001u;
constexpr std::uint32_t SALT_GARDEN_SWARD = 0x6A2DE002u;
constexpr std::uint32_t SALT_PATIO = 0x6A2DE003u;

int chunk_index(int coordinate)
{
	const int quotient = coordinate / CHUNK_SIZE;
	return coordinate % CHUNK_SIZE < 0 ? quotient - 1 : quotient;
}

int chunk_origin(int chunk)
{
	return chunk * CHUNK_SIZE;
}

std::pair<int, int> garden_seam_window(int cell, int reach)
{
	constexpr int region = 512 / CoarseMask::CELL;
	constexpr int halo = one_world::PIECE_HALO_BLOCKS / CoarseMask::CELL;
	const int into = ((cell % region) + region) % region;
	const int before_next = region - 1 - into;
	int low = cell - reach;
	int high = cell + reach;
	if (into < halo)
		high = std::min(high, cell + halo - 1 - into);
	if (before_next < halo)
		low = std::max(low, cell - (halo - 1 - before_next));
	return {low, high};
}

class LocalGridSums
{
public:
	LocalGridSums(int side, int x0, int z0, const CoordinateBitmap *mask) :
			side_(side), sums_(static_cast<std::size_t>(side + 1) * (side + 1))
	{
		const int width = side_ + 1;
		for (int z = 0; z < side_; ++z)
			for (int x = 0; x < side_; ++x) {
				const auto i = static_cast<std::size_t>(z + 1) * width + x + 1;
				const std::uint32_t set = mask && mask->contains(x0 + x, z0 + z);
				sums_[i] = set + sums_[i - width] + sums_[i - 1] - sums_[i - width - 1];
			}
	}

	bool any_around(int x, int z, int radius) const
	{
		const int x0 = x - radius, z0 = z - radius;
		const int x1 = x + radius + 1, z1 = z + radius + 1;
		const int width = side_ + 1;
		const auto at = [&](int px, int pz) {
			return sums_[static_cast<std::size_t>(pz) * width + px];
		};
		return at(x1, z1) + at(x0, z0) > at(x1, z0) + at(x0, z1);
	}

private:
	int side_;
	std::vector<std::uint32_t> sums_;
};

std::array<bool, 256> garden_columns(const WorldEditor &editor,
		const BuildingFootprintBitmap &footprints, int chunk_x, int chunk_z, double scale)
{
	std::array<bool, 256> result{};
	if (!editor.ground_marks)
		return result;
	const int cells = std::clamp(
			static_cast<int>(std::ceil(12.0 * scale / CoarseMask::CELL)), 1, 7);
	const int street = std::max(1, static_cast<int>(std::lround(3.0 * scale)));
	const int path = std::max(0, static_cast<int>(std::lround(scale)));
	const int wall = std::max(1, static_cast<int>(std::lround(scale)));
	const int margin = std::max({street, path, wall});
	const int side = CHUNK_SIZE + 2 * margin;
	const int x0 = chunk_origin(chunk_x) - margin;
	const int z0 = chunk_origin(chunk_z) - margin;
	const auto &marks = *editor.ground_marks;
	std::vector<std::pair<int, int>> open;
	for (int cz = 0; cz < CHUNK_SIZE; cz += CoarseMask::CELL)
		for (int cx = 0; cx < CHUNK_SIZE; cx += CoarseMask::CELL) {
			const int world_x = chunk_origin(chunk_x) + cx;
			const int world_z = chunk_origin(chunk_z) + cz;
			const auto [cell_x0, cell_x1] =
					garden_seam_window(CoarseMask::cell_index(world_x), cells);
			const auto [cell_z0, cell_z1] =
					garden_seam_window(CoarseMask::cell_index(world_z), cells);
			if (!marks.any_in(GroundMark::Dwelling, cell_x0, cell_x1, cell_z0, cell_z1) ||
					marks.any_in(GroundMark::Tall, cell_x0, cell_x1, cell_z0, cell_z1) ||
					(editor.garden_land &&
							editor.garden_land->grounds.contains(world_x, world_z) &&
							!marks.any_in(GroundMark::House, cell_x0, cell_x1, cell_z0,
									cell_z1)))
				continue;
			open.emplace_back(cx, cz);
		}
	if (open.empty())
		return result;
	const auto *street_mask = editor.garden_land ? editor.garden_land->streets.get()
												 : editor.sealed_surface.get();
	const LocalGridSums streets(side, x0, z0, street_mask);
	const LocalGridSums sealed(side, x0, z0, editor.sealed_surface.get());
	const LocalGridSums built(side, x0, z0, &footprints);
	for (const auto &[cx, cz] : open)
		for (int dz = cz; dz < cz + CoarseMask::CELL; ++dz)
			for (int dx = cx; dx < cx + CoarseMask::CELL; ++dx) {
				const int gx = dx + margin, gz = dz + margin;
				if (built.any_around(gx, gz, 0))
					continue;
				const bool paved_near = streets.any_around(gx, gz, street) ||
										sealed.any_around(gx, gz, path);
				const int x = chunk_origin(chunk_x) + dx;
				const int z = chunk_origin(chunk_z) + dz;
				const bool patio = built.any_around(gx, gz, wall) &&
								   ground_noise(x, z, 9, SALT_PATIO) < .5;
				if (!paved_near && !patio)
					result[dz * CHUNK_SIZE + dx] = true;
			}
	return result;
}

enum class ForestFloor
{
	Conifer,
	Broadleaf,
	Dry
};

template <typename LatitudeFallback>
std::optional<ForestFloor> forest_floor_kind(const Ground &ground, const XZPoint &point,
		biome::Climate climate, LatitudeFallback &&fallback_latitude)
{
	if (climate != biome::Climate::Temperate && climate != biome::Climate::DryContinental)
		return std::nullopt;
	if (const auto eco = ground.ecoregion_at(point)) {
		using biome_type = ecoregion::EcoBiome;
		switch (eco->biome) {
		case biome_type::TemperateConifer:
		case biome_type::Boreal:
			return ForestFloor::Conifer;
		case biome_type::TemperateBroadleaf:
		case biome_type::TemperateGrassland:
		case biome_type::MontaneGrassland:
			return ForestFloor::Broadleaf;
		case biome_type::Mediterranean:
			return ForestFloor::Dry;
		default:
			return std::nullopt;
		}
	}
	const double latitude = std::abs(fallback_latitude());
	if (latitude < 23.5)
		return std::nullopt;
	return latitude > 55.0 ? ForestFloor::Conifer : ForestFloor::Broadleaf;
}

std::pair<Block, Block> forest_floor_surface(int x, int z, ForestFloor kind)
{
	const double noise = ground_noise(x, z, 7, SALT_FOREST_LITTER);
	Block top = GRASS_BLOCK;
	switch (kind) {
	case ForestFloor::Conifer:
		if (noise < .30)
			top = PODZOL;
		else if (noise < .42)
			top = COARSE_DIRT;
		break;
	case ForestFloor::Broadleaf:
		if (noise < .12)
			top = PODZOL;
		else if (noise < .20)
			top = COARSE_DIRT;
		else if (noise < .25)
			top = MOSS_BLOCK;
		break;
	case ForestFloor::Dry:
		if (noise < .22)
			top = COARSE_DIRT;
		else if (noise < .28)
			top = PODZOL;
		break;
	}
	return {top, DIRT};
}

bool in_closed_stand(const Ground &ground, const XZPoint &point)
{
	const auto crown = [&](int dx, int dz) {
		const auto height = ground.canopy_height_m(XZPoint{point.x + dx, point.z + dz});
		return height && *height >= canopy::CANOPY_MIN_M;
	};
	if (!crown(0, 0))
		return false;
	int nearby = 0;
	for (const auto &[dx, dz] :
			std::array<std::pair<int, int>, 4>{{{6, 0}, {-6, 0}, {0, 6}, {0, -6}}})
		nearby += crown(dx, dz);
	return nearby >= 3;
}

// Rust passes these palettes as static slices. Keep the C++ equivalents shared
// too: this pass visits every cell, so rebuilding vectors per column needlessly
// allocates millions of times on large regions.
const std::optional<std::vector<Block>> &protected_surfaces()
{
	static const std::optional<std::vector<Block>> blocks{
			std::vector<Block>{BLACK_CONCRETE, GRAY_CONCRETE_POWDER, CYAN_TERRACOTTA,
					GRAY_CONCRETE, LIGHT_GRAY_CONCRETE, WHITE_CONCRETE, YELLOW_CONCRETE,
					DIRT_PATH, POLISHED_ANDESITE, SMOOTH_STONE, WATER}};
	return blocks;
}

const std::optional<std::vector<Block>> &farmland_ground()
{
	static const std::optional<std::vector<Block>> blocks{std::vector<Block>{FARMLAND}};
	return blocks;
}

const std::optional<std::vector<Block>> &mapped_sands()
{
	static const std::optional<std::vector<Block>> blocks{
			std::vector<Block>{SAND, RED_SAND}};
	return blocks;
}

const std::optional<std::vector<Block>> &mapped_scree_blocks()
{
	static const std::optional<std::vector<Block>> blocks{
			std::vector<Block>{GRAVEL, TUFF, RED_SAND, RED_SANDSTONE}};
	return blocks;
}

const std::optional<std::vector<Block>> &stone_surface()
{
	static const std::optional<std::vector<Block>> blocks{std::vector<Block>{STONE}};
	return blocks;
}

const std::optional<std::vector<Block>> &wetland_ground()
{
	static const std::optional<std::vector<Block>> blocks{
			std::vector<Block>{MUD, GRASS_BLOCK}};
	return blocks;
}

const std::optional<std::vector<Block>> &bedrock_only()
{
	static const std::optional<std::vector<Block>> blocks{std::vector<Block>{BEDROCK}};
	return blocks;
}

const std::optional<std::vector<Block>> &steep_replacements()
{
	static const std::optional<std::vector<Block>> blocks{std::vector<Block>{WATER,
			BEDROCK, GRAY_CONCRETE_POWDER, CYAN_TERRACOTTA, GRAY_CONCRETE,
			LIGHT_GRAY_CONCRETE, WHITE_CONCRETE, YELLOW_CONCRETE, DIRT_PATH,
			POLISHED_ANDESITE, SMOOTH_STONE, STONE_BRICKS, BRICK, OAK_PLANKS,
			BLACK_CONCRETE, swimming_pools::COPING, swimming_pools::LINING}};
	return blocks;
}

const std::optional<std::vector<Block>> &rocky_paving_replacements()
{
	static const std::optional<std::vector<Block>> blocks{std::vector<Block>{COBBLESTONE,
			COBBLED_DEEPSLATE, STONE_BRICKS, ANDESITE, LIGHT_GRAY_CONCRETE_POWDER}};
	return blocks;
}

const std::optional<std::vector<Block>> &talus_bury_replacements()
{
	static const std::optional<std::vector<Block>> blocks{
			terrain_surface::talus_buries()};
	return blocks;
}

class WaterColumnMemo
{
	int base_x_{};
	int base_z_{};
	std::array<std::uint8_t, 18 * 18> state_{};
	std::optional<std::size_t> slot(int x, int z) const
	{
		const int dx = x - base_x_;
		const int dz = z - base_z_;
		if (dx < 0 || dx >= 18 || dz < 0 || dz >= 18)
			return std::nullopt;
		return static_cast<std::size_t>(dz * 18 + dx);
	}

public:
	WaterColumnMemo(int chunk_x, int chunk_z) :
			base_x_(chunk_origin(chunk_x) - 1), base_z_(chunk_origin(chunk_z) - 1)
	{
	}

	template <typename Probe>
	bool get(int x, int z, Probe &&probe)
	{
		const auto i = slot(x, z);
		if (!i)
			return std::forward<Probe>(probe)();
		if (state_[*i] != 0)
			return state_[*i] == 2;
		const bool has_water = std::forward<Probe>(probe)();
		state_[*i] = has_water ? 2 : 1;
		return has_water;
	}

	void forget(int x, int z)
	{
		if (const auto i = slot(x, z))
			state_[*i] = 0;
	}
};

struct ChunkGroundCache
{
	std::array<int, 256> grid{};
	int base_x{}, base_z{}, min_x{}, max_x{}, min_z{}, max_z{};

	static ChunkGroundCache populate(WorldEditor &editor, int chunk_x, int chunk_z,
			int min_x, int max_x, int min_z, int max_z)
	{
		ChunkGroundCache cache;
		cache.base_x = chunk_origin(chunk_x);
		cache.base_z = chunk_origin(chunk_z);
		cache.min_x = min_x;
		cache.max_x = max_x;
		cache.min_z = min_z;
		cache.max_z = max_z;
		for (int x = min_x; x <= max_x; ++x)
			for (int z = min_z; z <= max_z; ++z) {
				const auto lx = static_cast<std::size_t>(x - cache.base_x);
				const auto lz = static_cast<std::size_t>(z - cache.base_z);
				cache.grid[lz * 16 + lx] = editor.get_ground_level(x, z);
			}
		return cache;
	}

	int get(WorldEditor &editor, int x, int z) const
	{
		if (x >= min_x && x <= max_x && z >= min_z && z <= max_z) {
			const auto lx = static_cast<std::size_t>(x - base_x);
			const auto lz = static_cast<std::size_t>(z - base_z);
			return grid[lz * 16 + lx];
		}
		return editor.get_ground_level(x, z);
	}
};

int ground_level_at(WorldEditor &editor, const ChunkGroundCache *cache,
		bool terrain_enabled, int fallback_y, int x, int z)
{
	if (cache)
		return cache->get(editor, x, z);
	return terrain_enabled ? editor.get_ground_level(x, z)
						   : fallback_y - static_cast<int>(editor.on_sunk_street(x, z));
}

constexpr std::uint32_t SALT_FOREST_FLOOR = 0xF0E57F10u;
constexpr std::uint32_t SALT_SHRUB_FLOOR = 0x5B7BF10Au;
constexpr std::uint32_t SALT_SWARD = 0x5A7D0001u;
constexpr std::uint32_t SALT_TALL_SWARD = 0x5A7D0002u;
constexpr std::uint32_t SALT_WETLAND_POOLS = 0x90015E75u;

double climate_sward(const biome::Climate climate)
{
	switch (climate) {
	case biome::Climate::HotDesert:
		return .25;
	case biome::Climate::ColdDesert:
	case biome::Climate::IceCap:
		return .3;
	case biome::Climate::HotSteppe:
		return .55;
	case biome::Climate::ColdSteppe:
	case biome::Climate::Tundra:
		return .7;
	case biome::Climate::DryContinental:
		return .85;
	case biome::Climate::Boreal:
		return .9;
	case biome::Climate::Temperate:
	case biome::Climate::TropicalSavanna:
		return 1.0;
	}
	return 1.0;
}

bool undergrowth_roll(int x, int z, double mean, std::uint32_t salt)
{
	const double density = std::min(.95, mean * (.3 + 1.4 * patch_noise(x, z, 11, salt)));
	const auto salt_x = std::bit_cast<std::int32_t>(salt);
	const auto salt_z = std::bit_cast<std::int32_t>(std::rotl(salt, 9));
	const auto roll = land_cover::coord_hash(x ^ salt_x, z ^ salt_z) % 1000;
	return static_cast<double>(roll) < density * 1000.0;
}

double value_noise_01_impl(int x, int z, int scale)
{
	const int s = std::max(1, scale);
	const auto floor_to = [s](int v) {
		int quotient = v / s;
		if (v % s < 0)
			--quotient;
		return quotient * s;
	};
	const int x0 = floor_to(x), z0 = floor_to(z), x1 = x0 + s, z1 = z0 + s;
	const double tx = double(x - x0) / s, tz = double(z - z0) / s;
	const auto smooth = [](double t) { return t * t * (3.0 - 2.0 * t); };
	const double fx = smooth(tx), fz = smooth(tz);
	const auto sample = [](int sx, int sz) {
		return double(land_cover::coord_hash(sx, sz) % 1000) / 1000.0;
	};
	const double a = sample(x0, z0) * (1 - fx) + sample(x1, z0) * fx;
	const double b = sample(x0, z1) * (1 - fx) + sample(x1, z1) * fx;
	return a * (1 - fz) + b * fz;
}

std::pair<double, std::pair<double, double>> local_slope(WorldEditor &editor, int x,
		int z, const ChunkGroundCache *ground_cache, int fallback_y)
{
	// Rust thresholds the rounded, unrounded-height slope metric. Use the
	// editor's ground origin: passing world coordinates directly clamps DEM
	// sampling to its edge for non-zero-origin maps.
	if (editor.ground)
		return editor.ground->slope_and_gradient(editor.ground_point(x, z));
	const auto level_at = [&](int sx, int sz) {
		return ground_level_at(editor, ground_cache, true, fallback_y, sx, sz);
	};
	// Match Ground::slope's cardinal four-block stencil even when the host
	// editor has no Arnis Ground object. The previous eight-neighbour,
	// one-block estimate classified a visibly different set of columns as
	// steep, changing the terrain palette in this fallback path.
	constexpr int step = 4;
	const std::array<int, 4> samples{{level_at(x + step, z), level_at(x - step, z),
			level_at(x, z - step), level_at(x, z + step)}};
	const auto [min_it, max_it] = std::minmax_element(samples.begin(), samples.end());
	const auto rise = static_cast<std::int64_t>(*max_it) - *min_it;
	const double slope = rise >= std::numeric_limits<int>::max()
								 ? std::numeric_limits<int>::max()
								 : static_cast<int>(rise);
	return {slope, {static_cast<double>(samples[0] - samples[1]),
						   static_cast<double>(samples[3] - samples[2])}};
}

bool is_protected_surface(WorldEditor &editor, int x, int y, int z)
{
	return editor.check_for_block_absolute(x, y, z, protected_surfaces());
}

bool street_side(const WorldEditor &editor, int x, int z)
{
	static constexpr std::array<int, 4> lane_reach{{1, 3, 5, 6}};
	static constexpr std::array<int, 9> wall_reach{{1, 2, 4, 6, 8, 10, 12, 14, 16}};
	const auto near_ = [&](const auto &hit, const auto &reach) {
		for (const int distance : reach)
			if (hit(x + distance, z) || hit(x - distance, z) || hit(x, z + distance) ||
					hit(x, z - distance))
				return true;
		return false;
	};
	return near_([&](int a, int b) { return editor.on_carriageway(a, b); }, lane_reach) &&
		   near_([&](int a, int b) { return editor.on_wall_footprint(a, b); },
				   wall_reach);
}

bool is_road_top(const WorldEditor &editor, int x, int z, Block block)
{
	return block == GRAY_CONCRETE_POWDER || block == CYAN_TERRACOTTA ||
		   block == WHITE_CONCRETE || block == YELLOW_CONCRETE ||
		   ((block == COBBLED_DEEPSLATE || block == STONE_BRICKS ||
					block == COBBLESTONE) &&
				   editor.on_sett_street(x, z));
}

std::optional<int> road_face_level(
		const WorldEditor &editor, int x, int y, int z, Block top)
{
	static constexpr std::array<std::pair<int, int>, 4> sides{
			{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};
	const auto is_road_surface = [](Block block) {
		return block.id() == GRAY_CONCRETE_POWDER.id() ||
			   block.id() == CYAN_TERRACOTTA.id() || block.id() == WHITE_CONCRETE.id() ||
			   block.id() == YELLOW_CONCRETE.id();
	};
	// This predicate intentionally excludes sunk-street masks and sett paving:
	// Rust's retaining-face pass classifies only the actual road-top palette.
	const bool road = is_road_surface(top);
	if (!road && top != GRASS_BLOCK && top != PODZOL && top != COARSE_DIRT &&
			top != DIRT && top != MOSS_BLOCK)
		return std::nullopt;
	if (editor.on_carriageway(x, z) != road)
		return std::nullopt;
	std::optional<int> result;
	for (const auto &[dx, dz] : sides) {
		const int bx = x + dx, bz = z + dz;
		if (!editor.in_bounds(bx, bz) || editor.on_carriageway(bx, bz) == road)
			continue;
		const int low = editor.get_ground_level(bx, bz);
		if (y - low < 2 || y - low > 6)
			continue;
		if (road) {
			if (editor.is_mapped_water(bx, bz) ||
					editor.check_for_block_type_absolute(bx, low, bz, WATER))
				continue;
		} else if (!editor.was_road_top(bx, low, bz) && !([&] {
					   const auto block = editor.get_block_absolute(bx, low, bz);
					   return block && is_road_surface(*block);
				   })()) {
			continue;
		}
		const bool continues =
				std::any_of(sides.begin(), sides.end(), [&](const auto &side) {
					for (int along = -1; along <= 1; ++along) {
						const int ax = x + side.first * dz + along * dx;
						const int az = z + side.second * dx + along * dz;
						const int cx = ax + dx, cz = az + dz;
						if (!editor.in_bounds(ax, az) || !editor.in_bounds(cx, cz) ||
								editor.on_carriageway(ax, az) != road ||
								editor.on_carriageway(cx, cz) == road)
							continue;
						const int high = editor.get_ground_level(ax, az);
						const int lower = editor.get_ground_level(cx, cz);
						if (std::abs(high - y) <= 1 && std::abs(lower - low) <= 1 &&
								(high - lower >= 2 && high - lower <= 6))
							return true;
					}
					return false;
				});
		if (continues && (!result || low < *result))
			result = low;
	}
	return result;
}

bool is_street_surface(WorldEditor &editor, int x, int y, int z)
{
	if (editor.on_sunk_street(x, z) || editor.was_road_top(x, y, z))
		return true;
	if (const auto block = editor.get_block_absolute(x, y, z))
		return is_road_top(editor, x, z, *block);
	return false;
}

bool straight_kerb(WorldEditor &editor, int x, int y, int z)
{
	const auto asphalt = [&](int px, int pz) {
		return is_street_surface(editor, px, y, pz);
	};
	const auto kerb = [&](int px, int pz, int dx, int dz) {
		return !asphalt(px, pz) && asphalt(px + dx, pz + dz);
	};
	const auto run = [&](int px, int pz, int dx, int dz, int ax, int az) {
		int count = 0;
		for (int step = 1; step <= 4 && kerb(px + step * ax, pz + step * az, dx, dz);
				++step)
			++count;
		return count;
	};
	static constexpr std::array<std::pair<int, int>, 4> directions{
			{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};
	for (const auto &[dx, dz] : directions) {
		if (!asphalt(x + dx, z + dz))
			continue;
		const int ax = std::abs(dz), az = std::abs(dx);
		const int forward = run(x, z, dx, dz, ax, az);
		const int backward = run(x, z, dx, dz, -ax, -az);
		if (forward + backward + 1 >= 5)
			return true;
		if (forward + backward + 1 < 3)
			continue;
		for (const auto &[sign, length] :
				std::array<std::pair<int, int>, 2>{{{1, forward}, {-1, backward}}}) {
			const int ex = x + sign * length * ax;
			const int ez = z + sign * length * az;
			if (asphalt(ex + sign * ax, ez + sign * az) &&
					run(ex, ez, sign * ax, sign * az, -dx, -dz) >= 2)
				return true;
		}
	}
	return false;
}

bool kerb_slab(WorldEditor &editor, int x, int y, int z)
{
	const auto asphalt = [&](int px, int pz) {
		return is_street_surface(editor, px, y, pz);
	};
	const auto kerb = [&](int px, int pz) {
		if (asphalt(px, pz))
			return false;
		return asphalt(px + 1, pz) || asphalt(px - 1, pz) || asphalt(px, pz + 1) ||
			   asphalt(px, pz - 1);
	};
	if (!kerb(x, z))
		return false;
	if (straight_kerb(editor, x, y, z))
		return true;
	std::vector<std::pair<int, int>> seen{{x, z}}, ring{{x, z}};
	for (int depth = 0; depth < 3; ++depth) {
		std::vector<std::pair<int, int>> next;
		for (const auto &[px, pz] : ring) {
			for (int dx = -1; dx <= 1; ++dx)
				for (int dz = -1; dz <= 1; ++dz) {
					const std::pair<int, int> cell{px + dx, pz + dz};
					if (std::find(seen.begin(), seen.end(), cell) != seen.end() ||
							!kerb(cell.first, cell.second))
						continue;
					if (straight_kerb(editor, cell.first, y, cell.second))
						return true;
					seen.push_back(cell);
					next.push_back(cell);
				}
		}
		ring = std::move(next);
	}
	return false;
}

bool near_sunk_street(const WorldEditor &editor, int x, int z)
{
	for (int dx = -2; dx <= 2; ++dx)
		for (int dz = -2; dz <= 2; ++dz)
			if (std::abs(dx) + std::abs(dz) <= 2 && editor.on_sunk_street(x + dx, z + dz))
				return true;
	return false;
}

std::optional<Block> curb_ramp(Block surface)
{
	if (surface == GRAY_CONCRETE_POWDER || surface == CYAN_TERRACOTTA ||
			surface == WHITE_CONCRETE || surface == YELLOW_CONCRETE)
		return POLISHED_DEEPSLATE_SLAB;
	if (surface == GRAY_CONCRETE || surface == BLACK_CONCRETE)
		return STONE_BLOCK_SLAB;
	return std::nullopt;
}

bool block_name_contains(WorldEditor &editor, Block block, std::string_view needle)
{
	const auto name = editor.block_name(block);
	return name && name->find(needle) != std::string::npos;
}

bool is_ground_cover(WorldEditor &editor, Block block)
{
	const auto name = editor.block_name(block);
	if (!name)
		return false;
	static constexpr std::array<std::string_view, 11> names{{"short_grass", "tall_grass",
			"fern", "large_fern", "dandelion", "poppy", "allium", "cornflower",
			"oxeye_daisy", "azure_bluet", "lily_of_the_valley"}};
	const auto separator = name->find(':');
	const std::string_view local_name =
			separator == std::string::npos
					? std::string_view(*name)
					: std::string_view(*name).substr(separator + 1);
	return std::find(names.begin(), names.end(), local_name) != names.end() ||
		   local_name.ends_with("_tulip");
}

bool is_column_post(WorldEditor &editor, Block block)
{
	if (block == IRON_BARS)
		return true;
	const auto name = editor.block_name(block);
	if (!name)
		return false;
	static constexpr std::array<std::string_view, 5> endings{
			{"_wall", "_fence", "_log", "_wood", "_stem"}};
	return std::any_of(endings.begin(), endings.end(),
			[&](std::string_view ending) { return name->ends_with(ending); });
}

bool block_holds_data(WorldEditor &editor, Block block)
{
	const auto name = editor.block_name(block);
	if (!name)
		return false;
	static constexpr std::array<std::string_view, 26> names{
			{"sign", "banner", "chest", "barrel", "lectern", "bell", "skull", "head",
					"shulker", "furnace", "smoker", "hopper", "dropper", "dispenser",
					"spawner", "beehive", "bee_nest", "campfire", "pot", "jukebox", "bed",
					"brewing", "frame", "shelf", "vault", "crafter"}};
	return std::any_of(names.begin(), names.end(),
			[&](std::string_view part) { return name->find(part) != std::string::npos; });
}

bool shift_ground_column(WorldEditor &editor, int x, int y, int z, int delta)
{
	if (delta == 0)
		return true;
	int top = y;
	while (top < y + 8 && editor.check_for_block_absolute(x, top + 1, z))
		++top;
	std::vector<Block> stack;
	for (int yy = y + 1; yy <= top; ++yy) {
		const auto block = editor.get_block_absolute(x, yy, z);
		if (!block || *block == AIR)
			continue;
		const auto name = editor.block_name(*block);
		if (block_holds_data(editor, *block) || (name && name->ends_with("rail")))
			return false;
		stack.push_back(*block);
	}
	const bool post = !stack.empty() && is_column_post(editor, stack.front()) &&
					  (delta < 0 || static_cast<int>(stack.size()) >= 2 + delta);
	if (!post && stack.size() > 5)
		return false;
	const auto copy = [&](int from, int to) {
		const auto block = editor.get_block_with_properties_absolute(x, from, z);
		if (block && block->block != AIR)
			editor.set_block_with_properties_absolute(
					*block, x, to, z, std::nullopt, std::vector<Block>{});
		else
			editor.clear_block_absolute(x, to, z);
	};
	if (delta < 0 && post) {
		copy(y, y + delta);
		for (int yy = y + delta + 1; yy <= y; ++yy)
			copy(y + 1, yy);
	} else if (delta < 0) {
		for (int yy = y; yy <= top; ++yy)
			copy(yy, yy + delta);
		for (int yy = top + delta + 1; yy <= top; ++yy)
			editor.clear_block_absolute(x, yy, z);
	} else if (post) {
		for (int yy = y + 1; yy <= y + delta; ++yy)
			copy(y, yy);
	} else {
		for (int yy = top; yy >= y; --yy)
			copy(yy, yy + delta);
		for (int yy = y + 1; yy < y + delta; ++yy)
			copy(y, yy);
	}
	return true;
}

int street_step(
		WorldEditor &editor, int x, int y, int z, bool street_here, const Args &args)
{
	if (!args.lowered_streets || args.one_world_enabled() || args.hytale ||
			editor.on_sunk_street(x, z) || editor.fixed_step(x, z))
		return 0;
	const auto walked = [&](int px, int pz) {
		return (editor.walks_by_sunk_at(px, pz) && !editor.on_carriageway(px, pz)) ||
			   editor.drives_by_sunk_at(px, pz);
	};
	const auto road_at = [&](int px, int pz) -> std::optional<int> {
		if (!editor.surface_is_sealed(px, pz) || walked(px, pz))
			return std::nullopt;
		const auto road_y = editor.surface_override(px, pz);
		if (!road_y)
			return std::nullopt;
		const auto surface = editor.get_block_absolute(px, *road_y, pz);
		return surface && (is_road_top(editor, px, pz, *surface) ||
								  editor.was_road_top(px, *road_y, pz))
					   ? road_y
					   : std::nullopt;
	};
	const bool on_road = road_at(x, z).has_value();
	const bool walked_here = walked(x, z);
	const bool by_level_roads = street_here && !on_road;
	static constexpr std::array<std::pair<int, int>, 4> offsets{
			{{0, -1}, {0, 1}, {1, 0}, {-1, 0}}};
	static constexpr std::array<StairFacing, 4> away{{StairFacing::South,
			StairFacing::North, StairFacing::West, StairFacing::East}};
	const auto street_at = [&](int dx, int dz) -> std::optional<std::pair<int, bool>> {
		const int sx = x + dx, sz = z + dz;
		if (editor.on_sunk_street(sx, sz))
			return std::pair{editor.get_ground_level(sx, sz) + 1, true};
		if (!by_level_roads)
			return std::nullopt;
		if (const auto road_y = road_at(sx, sz))
			return std::pair{*road_y + 1, false};
		return std::nullopt;
	};
	struct StreetSide
	{
		int index;
		int level;
		bool sunk;
	};
	std::vector<StreetSide> sides;
	for (int i = 0; i < 4; ++i) {
		const auto [dx, dz] = offsets[i];
		if (const auto street = street_at(dx, dz))
			sides.push_back({i, street->first, street->second});
	}
	const bool any_sunk = std::any_of(
			sides.begin(), sides.end(), [](const StreetSide &side) { return side.sunk; });
	if (any_sunk)
		sides.erase(std::remove_if(sides.begin(), sides.end(),
							[](const StreetSide &side) { return !side.sunk; }),
				sides.end());
	const auto above = editor.get_block_absolute(x, y + 1, z);
	// Match Rust's junction reconciliation exactly: an explicitly stored AIR
	// cell is not the same as an unwritten/empty position for merge ordering.
	const bool bare = !above || *above == SNOW_LAYER;
	if (any_sunk && sides.size() >= 3 && bare && !on_road) {
		const auto side = *std::min_element(
				sides.begin(), sides.end(), [](const StreetSide &a, const StreetSide &b) {
					return a.level < b.level;
				});
		const int road_y = side.level - 1;
		const int delta = road_y - y;
		if (std::abs(delta) > 2 || !shift_ground_column(editor, x, y, z, delta))
			return 0;
		const auto [dx, dz] = offsets[side.index];
		if (const auto road = editor.get_block_absolute(x + dx, road_y, z + dz);
				road && !editor.get_block_absolute(x, road_y + 1, z))
			editor.set_block_absolute(
					*road, x, road_y, z, std::nullopt, std::vector<Block>{});
		return delta;
	}
	const int reach = street_here ? 2 : 1;
	if (sides.empty()) {
		static constexpr std::array<std::pair<int, int>, 4> corners{
				{{1, 1}, {1, -1}, {-1, 1}, {-1, -1}}};
		std::vector<std::tuple<int, int, int, bool>> diagonal_streets;
		for (const auto &[dx, dz] : corners) {
			if (const auto street = street_at(dx, dz))
				diagonal_streets.emplace_back(dx, dz, street->first, street->second);
		}
		if (diagonal_streets.size() == 1) {
			const auto [dx, dz, level, sunk] = diagonal_streets.front();
			const int delta = level - y;
			if ((!sunk && delta >= 0) || std::abs(delta) > reach ||
					(on_road && delta != 0) ||
					!shift_ground_column(editor, x, y, z, delta))
				return 0;
			const StairFacing facing = dz < 0 ? StairFacing::South : StairFacing::North;
			const StairFacing front = dx > 0 ? StairFacing::West : StairFacing::East;
			const auto ccw = [](StairFacing f) {
				switch (f) {
				case StairFacing::North:
					return StairFacing::West;
				case StairFacing::West:
					return StairFacing::South;
				case StairFacing::South:
					return StairFacing::East;
				case StairFacing::East:
					return StairFacing::North;
				}
				return StairFacing::North;
			};
			const auto shape =
					front == ccw(facing) ? StairShape::InnerLeft : StairShape::InnerRight;
			const int top = level;
			const auto above = editor.get_block_absolute(x, top + 1, z);
			if (!above || *above == SNOW_LAYER || is_ground_cover(editor, *above)) {
				if (above && is_ground_cover(editor, *above))
					editor.set_block_absolute(
							AIR, x, top + 1, z, std::nullopt, std::vector<Block>{});
				if (editor.check_for_block_absolute(x, top, z))
					editor.set_block_with_properties_absolute(
							create_stair_with_properties(STONE_STAIRS, facing, shape), x,
							top, z, std::nullopt, std::vector<Block>{});
			}
			return delta;
		}
		if (!street_here || on_road || editor.on_carriageway(x, z) ||
				editor.in_square(x, z))
			return 0;
		const auto surface = editor.get_block_absolute(x, y, z);
		const bool lot = !walked_here && !editor.on_mapped_path(x, z) &&
						 !editor.surface_override(x, z) && surface && curb_ramp(*surface);
		const auto lot_on = [&](int dx, int dz, int distance) {
			for (int step = 1; step < distance; ++step) {
				const int px = x + step * dx, pz = z + step * dz;
				if (!editor.surface_is_sealed(px, pz) || editor.on_mapped_path(px, pz))
					return false;
			}
			return true;
		};
		const auto sidewalk = [&](int px, int pz) {
			return editor.on_mapped_path(px, pz) ||
				   (editor.cover_class(px, pz) == land_cover::LC_BUILT_UP &&
						   street_side(editor, px, pz));
		};
		const auto sidewalk_on = [&](int dx, int dz, int distance, int level) {
			if (lot && !lot_on(dx, dz, distance))
				return false;
			for (int step = 1; step < distance - 1; ++step) {
				const int px = x + step * dx, pz = z + step * dz;
				if (!sidewalk(px, pz) ||
						std::abs(level - editor.get_ground_level(px, pz)) > reach)
					return false;
			}
			return true;
		};
		const auto look = [&](bool want_sunk) -> std::optional<std::pair<int, bool>> {
			std::optional<std::pair<int, bool>> nearest;
			int nearest_distance = std::numeric_limits<int>::max();
			for (const auto &[dx, dz] : offsets) {
				for (int distance = 2; distance <= 8; ++distance) {
					if (editor.on_wall_footprint(x + distance * dx, z + distance * dz))
						break;
					const auto street = street_at(distance * dx, distance * dz);
					if (!street)
						continue;
					// Rust finds the nearest street first, then tests whether it belongs
					// to this sidewalk. Do not skip a nearer level road to bind this
					// sidewalk to a farther sunk street (or vice versa).
					if (street->second == want_sunk &&
							sidewalk_on(dx, dz, distance, street->first) &&
							distance < nearest_distance) {
						nearest_distance = distance;
						nearest = street;
					}
					break;
				}
			}
			return nearest;
		};
		auto behind = look(true);
		if (!behind)
			behind = look(false);
		if (!behind)
			return 0;
		const int delta = behind->first - y;
		if (std::abs(delta) < 1 || std::abs(delta) > reach ||
				(!behind->second && delta >= 0) ||
				!shift_ground_column(editor, x, y, z, delta))
			return 0;
		return delta;
	}
	const int high = std::max_element(
			sides.begin(), sides.end(), [](const StreetSide &a, const StreetSide &b) {
				return a.level < b.level;
			})->level;
	const int low = std::min_element(
			sides.begin(), sides.end(), [](const StreetSide &a, const StreetSide &b) {
				return a.level < b.level;
			})->level;
	const int level = any_sunk && high - low == 1 && !on_road ? low : high;
	std::vector<int> curb_sides;
	for (const auto &side : sides)
		if (level == high || side.level == level)
			curb_sides.push_back(side.index);
	std::optional<BlockWithProperties> stair;
	if (curb_sides.size() == 1) {
		stair = create_stair_with_properties(
				STONE_STAIRS, away[curb_sides.front()], StairShape::Straight);
	} else if (curb_sides.size() == 2) {
		const auto a = curb_sides[0], b = curb_sides[1];
		const auto [ax, az] = offsets[a];
		const auto [bx, bz] = offsets[b];
		if ((ax == 0 && bz == 0) || (bx == 0 && az == 0)) {
			const auto facing = away[a];
			const auto next = away[b];
			const auto ccw = [](StairFacing f) {
				switch (f) {
				case StairFacing::North:
					return StairFacing::West;
				case StairFacing::West:
					return StairFacing::South;
				case StairFacing::South:
					return StairFacing::East;
				case StairFacing::East:
					return StairFacing::North;
				}
				return StairFacing::North;
			};
			stair = create_stair_with_properties(STONE_STAIRS, facing,
					next == ccw(facing) ? StairShape::OuterLeft : StairShape::OuterRight);
		}
	}
	const int delta = level - y;
	if ((!any_sunk && delta >= 0) || std::abs(delta) > reach || (on_road && delta != 0) ||
			!shift_ground_column(editor, x, y, z, delta))
		return 0;
	const int top = level;
	const auto cover_block = editor.get_block_absolute(x, top + 1, z);
	const bool cover = cover_block && is_ground_cover(editor, *cover_block);
	const bool open = cover || !cover_block || *cover_block == SNOW_LAYER;
	const auto surface = editor.get_block_absolute(x, top, z);
	if (surface && open) {
		if (cover) {
			editor.set_block_absolute(
					AIR, x, top + 1, z, std::nullopt, std::vector<Block>{});
			const auto second = editor.get_block_absolute(x, top + 2, z);
			if (second && cover_block &&
					editor.block_name(*second) == editor.block_name(*cover_block))
				editor.set_block_absolute(
						AIR, x, top + 2, z, std::nullopt, std::vector<Block>{});
		}
		const bool lanes = editor.on_carriageway(x, z);
		const auto ramp = curb_ramp(*surface);
		const bool road_top = is_road_top(editor, x, z, *surface);
		const auto driven =
				lanes || road_top
						? std::optional<Block>(
								  *surface == COBBLED_DEEPSLATE ? COBBLED_DEEPSLATE_SLAB
								  : *surface == COBBLESTONE		? COBBLESTONE_SLAB
																: STONE_BLOCK_SLAB)
						: std::nullopt;
		if (ramp || driven) {
			const Block placed = (ramp && (walked_here || !lanes)) ? STONE_BLOCK_SLAB
								 : ramp							   ? *ramp
																   : *driven;
			if (road_top)
				editor.mark_slabbed_road_top(x, y, z);
			editor.set_block_absolute(
					placed, x, top, z, std::nullopt, std::vector<Block>{});
		} else if (stair) {
			editor.set_block_with_properties_absolute(
					*stair, x, top, z, std::nullopt, std::vector<Block>{});
		}
	}
	return delta;
}

std::pair<Block, Block> natural_surface_palette(WorldEditor &editor, int x, int z,
		int ground_y, int slope, int slope_t27, std::uint8_t cover, bool has_cover,
		terrain_surface::Rock rock, bool surface_patches, double center_latitude)
{
	if (slope > slope_t27)
		return terrain_surface::steep_palette(x, z, ground_y, slope, cover, rock, [&] {
			return editor.ground ? editor.ground->convexity(editor.ground_point(x, z))
								 : 0.0;
		});
	if (has_cover && editor.ground) {
		const auto point = editor.ground_point(x, z);
		const auto climate = editor.ground->climate_at(point);
		auto climate_palette = climate::surface_palette(
				climate, cover, x, z, rock == terrain_surface::Rock::Red);
		if (climate_palette)
			return *climate_palette;
		const auto sea_max_y = editor.ground->sea_surface_max_y();
		if (cover == land_cover::LC_WETLAND &&
				terrain_surface::is_peat_climate(climate,
						std::abs(editor.ground->latitude_at(point, center_latitude))) &&
				(!sea_max_y || ground_y > *sea_max_y))
			return terrain_surface::peat_bog(x, z);
	}
	if (cover == land_cover::LC_BEACH) {
		const auto climate =
				editor.ground ? editor.ground->climate_at(editor.ground_point(x, z))
							  : biome::Climate::Temperate;
		if ((climate == biome::Climate::Tundra || climate == biome::Climate::IceCap) &&
				value_noise_01(x + 41, z + 5, 6) < .7)
			return {GRAVEL, STONE};
		return {SAND, SANDSTONE};
	}
	if (cover == land_cover::LC_TREE_COVER || cover == land_cover::LC_GRASSLAND)
		return {GRASS_BLOCK, DIRT};
	if (cover == land_cover::LC_CROPLAND)
		return {FARMLAND, DIRT};
	if (cover == land_cover::LC_BUILT_UP) {
		if (street_side(editor, x, z)) {
			static constexpr std::array<std::pair<int, int>, 4> offsets{
					{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};
			const bool beside_street =
					std::any_of(offsets.begin(), offsets.end(), [&](const auto &offset) {
						return is_street_surface(
								editor, x + offset.first, ground_y, z + offset.second);
					});
			if (beside_street)
				return {SMOOTH_STONE, STONE};
			return {surfaces::pavement_block(x, z), STONE};
		}
		if (surface_patches)
			return built_up_patch(x, z);
		const auto h = land_cover::coord_hash(x, z) % 100;
		return {h < 72	 ? STONE_BRICKS
				: h < 87 ? CRACKED_STONE_BRICKS
				: h < 92 ? STONE
						 : COBBLESTONE,
				STONE};
	}
	if (cover == land_cover::LC_BARE || cover == land_cover::LC_SNOW_ICE) {
		int neighboring_bare = 0;
		if (has_cover && editor.ground)
			for (const auto &[dx, dz] : std::array<std::pair<int, int>, 4>{
						 {{-1, 0}, {1, 0}, {0, -1}, {0, 1}}}) {
				const auto neighbor =
						editor.ground->cover_class(editor.ground_point(x + dx, z + dz));
				neighboring_bare += neighbor == land_cover::LC_BARE ||
									neighbor == land_cover::LC_SNOW_ICE ||
									neighbor == land_cover::LC_BEACH;
			}
		if (neighboring_bare == 0)
			return {GRASS_BLOCK, DIRT};
		if (ground_noise(x, z, 6, SALT_BARE_EARTH) < .45) {
			const double shape = terrain_surface::hollow_shape(
					editor.ground ? editor.ground->convexity(editor.ground_point(x, z))
								  : 0.0);
			if (shape < -.5)
				return terrain_surface::bare_rock_palette(x, z);
			if (shape > .35)
				return {climate::speckle(GRAVEL, x, z), STONE};
			return {COARSE_DIRT, DIRT};
		}
		return terrain_surface::bare_rock_palette(x, z);
	}
	if (cover == land_cover::LC_WETLAND || cover == land_cover::LC_MANGROVES)
		return {MUD, DIRT};
	if (cover == land_cover::LC_SHRUBLAND) {
		const auto h = land_cover::coord_hash(x, z);
		return ground_noise(x, z, 5, SALT_SHRUB_DIRT) < .2 && h % 5 != 0
					   ? std::pair{COARSE_DIRT, DIRT}
					   : std::pair{GRASS_BLOCK, DIRT};
	}
	return {GRASS_BLOCK, DIRT};
}

std::pair<Block, Block> garden_surface(
		int x, int z, biome::Climate climate_type, terrain_surface::Rock rock)
{
	if (const auto palette = climate::surface_palette(climate_type,
				land_cover::LC_GRASSLAND, x, z, rock == terrain_surface::Rock::Red))
		return *palette;
	return ground_noise(x, z, 6, SALT_GARDEN) < .07 ? std::pair{COARSE_DIRT, DIRT}
													: std::pair{GRASS_BLOCK, DIRT};
}

std::pair<bool, bool> canopy_verdict_impl(const WorldEditor &editor, int x, int z,
		int origin_x, int origin_z, int spacing, bool schematic_trees, double scale)
{
	const auto [cell_x, cell_z] = trees::slot_cell(x, z, spacing);
	if (!editor.ground)
		return {false, false};
	const XZPoint canopy_origin{cell_x - origin_x, cell_z - origin_z};
	const auto [slot_x, slot_z] = trees::trunk_slot_s(x, z, spacing);
	if (x != slot_x || z != slot_z)
		return {editor.ground->canopy_measured(canopy_origin, spacing), false};
	const auto cell = editor.ground->canopy_cell(canopy_origin, spacing);
	if (!cell)
		return {false, false};
	const auto &[fraction, top] = *cell;
	const double p = !schematic_trees ? canopy::flat_slot_probability(fraction, spacing,
												canopy::COLUMNS_PER_TREE_LEGACY)
					 : scale < MICRO_TREE_MAX_SCALE
							 ? canopy::flat_slot_probability(
									   fraction, spacing, canopy::COLUMNS_PER_TREE_MICRO)
					 : editor.tree_crown_columns
							 ? canopy::slot_probability(fraction, spacing,
									   editor.tree_crown_columns(std::max(
											   1, rust_numeric::round_i32(top * scale))))
							 : canopy::flat_slot_probability(fraction, spacing,
									   canopy::COLUMNS_PER_TREE_LEGACY);
	const double roll =
			double(land_cover::coord_hash(x ^ 0x434d, z ^ 0x484d) % 10000) / 10000.0;
	return {true, roll < p};
}

void maybe_place_vegetation(WorldEditor &editor, int x, int ground_y, int z,
		const BuildingFootprintBitmap &building_footprints, int origin_x, int origin_z,
		const CoordinateBitmap *tunnel_footprint,
		const bridges::BridgeSurfaceMap *bridge_surface, int street_shift, double scale,
		int slope, double forest_fern_share, bool floored, int tree_spacing,
		bool schematic_trees, bool cropland_enabled,
		const field_texture::Plot *cropland_plot, bool garden_laid,
		const survey::Cell *survey_owned)
{
	const bool sealed = editor.surface_is_sealed(x, z);
	if (editor.check_for_block_absolute(x, ground_y + 1, z))
		return;
	const auto ground_block = editor.get_block_absolute(x, ground_y, z);
	const bool ground_is_natural =
			!sealed && ground_block &&
			(*ground_block == GRASS_BLOCK || *ground_block == COARSE_DIRT ||
					*ground_block == DIRT || *ground_block == MUD ||
					*ground_block == FARMLAND || *ground_block == PODZOL ||
					*ground_block == MOSS_BLOCK);
	const bool garden_tree_surface =
			ground_block &&
			(*ground_block == SMOOTH_STONE || *ground_block == STONE_BRICKS ||
					*ground_block == CRACKED_STONE_BRICKS || *ground_block == ANDESITE ||
					*ground_block == LIGHT_GRAY_CONCRETE_POWDER);
	const bool ground_allows_trees = ground_is_natural || (garden_laid && !sealed) ||
									 (!sealed && garden_tree_surface);

	const auto cover =
			editor.ground ? editor.ground->cover_class(editor.ground_point(x, z)) : 0;
	auto rng = coord_rng(x, z, 0);
	const auto climate = editor.ground
								 ? editor.ground->climate_at(editor.ground_point(x, z))
								 : biome::Climate::Temperate;
	// Rust only lets the canopy raster make tree decisions when land cover is
	// present too; without it, vegetation falls back entirely to the procedural
	// biome/terrain path.
	const bool canopy_available = editor.ground && editor.ground->has_canopy() &&
								  editor.ground->has_land_cover();
	const auto [canopy_covered, canopy_tree] =
			canopy_available ? canopy_verdict(editor, x, z, origin_x, origin_z,
									   tree_spacing, schematic_trees, scale)
							 : std::pair{false, false};
	// Rust's canopy verdict is always gated at slope <= 4 and requires the
	// same tree-supporting surface as land-cover trees; dryland cliff rules do
	// not widen this independent canopy pass.
	bool survey_allows_tree = survey_owned == nullptr;
	if (survey_owned) {
		survey_allows_tree = survey_owned->kind == survey::Kind::Tree;
		for (int dx = -1; dx <= 1 && !survey_allows_tree; ++dx)
			for (int dz = -1; dz <= 1 && !survey_allows_tree; ++dz) {
				const auto neighbor =
						editor.ground->survey_cell(editor.ground_point(x + dx, z + dz));
				survey_allows_tree = neighbor && neighbor->kind == survey::Kind::Tree;
			}
	}
	if (canopy_tree && survey_allows_tree && slope <= 4 && ground_allows_trees &&
			!(tunnel_footprint && tunnel_footprint->contains(x, z)) &&
			!editor.check_for_block_absolute(x, ground_y + 1, z) &&
			!editor.under_mapped_crown(x, z)) {
		static const std::vector<Block> sidewalk_paving{
				LIGHT_GRAY_CONCRETE_POWDER, ANDESITE, SMOOTH_STONE};
		const auto paved =
				ground_block && std::find(sidewalk_paving.begin(), sidewalk_paving.end(),
										*ground_block) != sidewalk_paving.end()
						? ground_block
						: std::optional<Block>{};
		if (paved)
			editor.set_block_absolute(
					COARSE_DIRT, x, ground_y, z, std::nullopt, sidewalk_paving);
		Tree::create_from_canopy(editor, Coord{x, 1 + street_shift, z},
				&building_footprints, bridge_surface);
		if (paved && !editor.block_exists_absolute(x, ground_y + 1, z))
			editor.set_block_absolute(*paved, x, ground_y, z, std::nullopt,
					std::vector<Block>{COARSE_DIRT});
	}
	// Surveyed cells own their surface decoration. A measured tree may receive
	// the independently sampled canopy tree above, but must not also receive a
	// procedural land-cover tree, crop, grass tuft, or bush.
	if (survey_owned)
		return;
	// Rust runs its land-cover decoration after canopy trees. A placed canopy
	// trunk now occupies this column; otherwise the same open-column gate applies.
	if (sealed || editor.check_for_block_absolute(x, ground_y + 1, z))
		return;
	const double sward =
			climate_sward(climate) *
			(editor.check_for_block_type_absolute(x, ground_y, z, COARSE_DIRT) ? .5
																			   : 1.0) *
			(editor.is_lawn(x, z) ? .25 : 1.0);
	const bool litter = floored && editor.check_for_block_absolute(x, ground_y, z,
										   ground_generation::forest_litter_blocks());
	const double floor_mean = litter ? .08 : floored ? .15 : .4;
	const auto forest_fern = [&](int fx, int fz) {
		return litter ||
			   (double(land_cover::coord_hash(fx ^ 0xfe, fz ^ 0x4e) % 100) / 100.0 <
					   forest_fern_share);
	};
	// Rust's decoration pass only installs a plant when the space above the
	// finished surface is still open.  Keep this invariant for all lightweight
	// vegetation choices below; structures and schematics remain authoritative.
	const auto place_decoration = [&](const Block &block, int y) {
		if (!editor.block_exists_absolute(x, y, z))
			editor.set_block_if_absent_absolute(block, x, y, z);
	};
	if (cover == land_cover::LC_TREE_COVER && slope <= 4 && ground_allows_trees &&
			!(tunnel_footprint && tunnel_footprint->contains(x, z))) {
		// The canopy map adds a separately selected tree; it suppresses only the
		// land-cover tree roll in measured cells, never the forest-floor plants.
		const auto tree_rate = scale < MICRO_TREE_MAX_SCALE ? 4u : 30u;
		const auto choice = rng.uniform(tree_rate);
		if (choice == 0 && !canopy_covered && !editor.under_mapped_crown(x, z)) {
			Tree::create(editor, Coord{x, 1 + street_shift, z}, &building_footprints,
					bridge_surface);
		} else if (ground_is_natural &&
				   undergrowth_roll(x, z, floor_mean * sward, SALT_FOREST_FLOOR)) {
			place_decoration(forest_fern(x, z) ? FERN : GRASS, ground_y + 1);
		}
	} else if (cover == land_cover::LC_CROPLAND && cropland_enabled) {
		if (cropland_plot) {
			if (ground_block) {
				if (const auto cover = cropland_plot->cover(*ground_block, x, z))
					field_texture::place_cover(editor, *cover, x, ground_y, z);
			}
			return;
		}
	} else if (cover == land_cover::LC_CROPLAND &&
			   editor.check_for_block_type_absolute(x, ground_y, z, FARMLAND)) {
		if (rng.uniform(76) == 0) {
			if (rng.uniform(10) < 4)
				place_decoration(HAY_BALE, ground_y + 1);
		} else {
			const auto crop_choice = rng.uniform(3);
			const Block crop = crop_choice == 0	  ? WHEAT
							   : crop_choice == 1 ? CARROTS
												  : POTATOES;
			place_decoration(crop, ground_y + 1);
		}
	} else if ((cover == land_cover::LC_WETLAND || cover == land_cover::LC_MANGROVES) &&
			   ground_is_natural) {
		const auto choice = rng.uniform(100);
		if (patch_noise(x, z, 5, SALT_WETLAND_POOLS) < .28 &&
				editor.water_source_is_enclosed(x, z))
			editor.set_block_absolute(
					WATER, x, ground_y, z, wetland_ground(), std::nullopt);
		else if (choice < 50)
			place_decoration(GRASS, ground_y + 1);
		else if (choice < 64) {
			place_decoration(TALL_GRASS_BOTTOM, ground_y + 1);
			// Rust writes the upper half unconditionally after the open-ground
			// check at ground_y + 1; preserve that behavior if an overhang is here.
			editor.set_block_absolute(TALL_GRASS_TOP, x, ground_y + 2, z);
		}
	} else if (cover == land_cover::LC_BARE && ground_is_natural) {
		const bool coarse =
				editor.check_for_block_type_absolute(x, ground_y, z, COARSE_DIRT);
		if (coarse) {
			const auto choice = rng.uniform(100);
			if (choice < 6)
				place_decoration(GRASS, ground_y + 1);
			else if (choice < 9)
				bush::place(editor, x, z, bush::Kind::Low);
			else if (choice == 9)
				place_decoration(DEAD_BUSH, ground_y + 1);
		} else if (rng.uniform(100) == 0)
			place_decoration(DEAD_BUSH, ground_y + 1);
	} else if ((cover == land_cover::LC_GRASSLAND || cover == land_cover::LC_SHRUBLAND) &&
			   floored && ground_is_natural) {
		if (cover == land_cover::LC_SHRUBLAND && rng.uniform(100) < 2)
			bush::place(editor, x, z, bush::Kind::Wild);
		else if (undergrowth_roll(x, z, floor_mean * sward, SALT_FOREST_FLOOR))
			place_decoration(forest_fern(x, z) ? FERN : GRASS, ground_y + 1);
	} else if (cover == land_cover::LC_SHRUBLAND && ground_is_natural) {
		if (rng.uniform(100) < 2 && !editor.is_lawn(x, z)) {
			bush::place(editor, x, z, bush::Kind::Wild);
		} else if (undergrowth_roll(x, z, .28 * sward, SALT_SHRUB_FLOOR)) {
			place_decoration(GRASS, ground_y + 1);
		}
	} else if (cover == land_cover::LC_GRASSLAND && ground_is_natural) {
		if (undergrowth_roll(x, z, .55 * sward, SALT_SWARD)) {
			const bool stand = patch_noise(x, z, 9, SALT_TALL_SWARD) > .8;
			const auto tall_share = editor.is_lawn(x, z) ? 0u : stand ? 35u : 4u;
			if (rng.uniform(100) < tall_share) {
				place_decoration(TALL_GRASS_BOTTOM, ground_y + 1);
				editor.set_block_absolute(TALL_GRASS_TOP, x, ground_y + 2, z);
			} else {
				place_decoration(GRASS, ground_y + 1);
			}
		}
	} else if (cover == land_cover::LC_BUILT_UP && garden_laid && ground_is_natural &&
			   !editor.is_lawn(x, z)) {
		const auto roll = rng.uniform(1000);
		if (roll < 8)
			ground_decoration::place_scattered_flower(
					editor, x, z, ground_decoration::FlowerSetting::Garden);
		else if (roll < 12)
			bush::place(editor, x, z, bush::Kind::Garden);
		else if (undergrowth_roll(x, z, .06 * sward, SALT_GARDEN_SWARD))
			place_decoration(GRASS, ground_y + 1);
	}
}

void clear_road_vegetation(WorldEditor &editor, int x, int y, int z)
{
	static const std::vector<Block> stray_surface{BLACK_CONCRETE, GRAY_CONCRETE_POWDER,
			CYAN_TERRACOTTA, GRAY_CONCRETE, LIGHT_GRAY_CONCRETE, WHITE_CONCRETE,
			YELLOW_CONCRETE, DIRT_PATH, POLISHED_ANDESITE, SMOOTH_STONE, WATER};
	const auto &loose_plants = ground_decoration::loose_plant_blocks();
	const auto &wood = ground_decoration::wood_blocks();
	const auto &stacked = ground_decoration::stacked_plant_parts();
	static const std::vector<Block> raceway_grass{
			GRASS, TALL_GRASS_BOTTOM, FERN, LARGE_FERN_LOWER};
	const bool surface = editor.check_for_block_absolute(x, y, z, stray_surface);
	const bool under_wood = editor.check_for_block_absolute(x, y + 2, z, wood);
	const bool mown_raceway = editor.in_raceway_runoff(x, z) &&
							  editor.check_for_block_absolute(x, y + 1, z, raceway_grass);
	// A mapped hedge on paving is a barrier, not stray vegetation. The Rust
	// post-pass keeps these columns intact after the barrier processor registers them.
	if (editor.is_hedge(x, z) ||
			!editor.check_for_block_absolute(x, y + 1, z, loose_plants) ||
			(!mown_raceway && !surface && !under_wood))
		return;
	editor.clear_block_absolute(x, y + 1, z);
	for (int yy = y + 2; yy <= y + 3; ++yy) {
		if (!editor.check_for_block_absolute(x, yy, z, stacked))
			break;
		editor.clear_block_absolute(x, yy, z);
	}
}

}

double value_noise_01(int x, int z, int scale)
{
	return value_noise_01_impl(x, z, scale);
}

std::pair<bool, bool> canopy_verdict(const WorldEditor &editor, int x, int z,
		int origin_x, int origin_z, int spacing, bool schematic_trees, double scale)
{
	return canopy_verdict_impl(
			editor, x, z, origin_x, origin_z, spacing, schematic_trees, scale);
}

namespace
{
template <typename Hash>
double salted_noise_with(int x, int z, int scale, std::uint32_t salt, Hash hash)
{
	constexpr double c = 0.891006524188368, s = 0.453990499739547;
	const double u = (x * c - z * s) / std::max(1, scale);
	const double v = (x * s + z * c) / std::max(1, scale);
	const int u0 = static_cast<int>(std::floor(u)), v0 = static_cast<int>(std::floor(v));
	const double tu = u - u0, tv = v - v0;
	const double su = tu * tu * (3.0 - 2.0 * tu), sv = tv * tv * (3.0 - 2.0 * tv);
	const int sx = static_cast<int>(salt),
			  sz = static_cast<int>((salt << 16) | (salt >> 16));
	const auto sample = [&](int a, int b) {
		return double(hash(a ^ sx, b ^ sz) % 1000) / 1000.0;
	};
	const double a = sample(u0, v0) * (1.0 - su) + sample(u0 + 1, v0) * su;
	const double b = sample(u0, v0 + 1) * (1.0 - su) + sample(u0 + 1, v0 + 1) * su;
	return a * (1.0 - sv) + b * sv;
}
} // namespace

double value_noise_salted(int x, int z, int scale, std::uint32_t salt)
{
	return salted_noise_with(x, z, scale, salt, land_cover::coord_hash);
}

double geo_noise_salted(int x, int z, int scale, std::uint32_t salt)
{
	return salted_noise_with(x, z, scale, salt, land_cover::geo_coord_hash);
}

double patch_noise(int x, int z, int scale, std::uint32_t salt)
{
	const double value = value_noise_salted(x, z, scale, salt);
	constexpr std::array<std::pair<double, double>, 13> quantiles{
			{{0.0, 0.0}, {0.15, 0.05}, {0.21, 0.1}, {0.30, 0.2}, {0.37, 0.3},
					{0.435, 0.4}, {0.496, 0.5}, {0.558, 0.6}, {0.625, 0.7}, {0.702, 0.8},
					{0.796, 0.9}, {0.858, 0.95}, {1.0, 1.0}}};
	for (std::size_t i = 1; i < quantiles.size(); ++i)
		if (value <= quantiles[i].first) {
			const auto [x0, y0] = quantiles[i - 1];
			const auto [x1, y1] = quantiles[i];
			return y0 + (value - x0) * (y1 - y0) / std::max(1e-12, x1 - x0);
		}
	return 1.0;
}

double ground_noise(int x, int z, int scale, std::uint32_t salt)
{
	const double bend = value_noise_salted(x, z, scale * 3, salt ^ 0x5A5A0F0Fu) - .5;
	const int shift = static_cast<int>(bend * scale * 2.5);
	const double coarse = patch_noise(x + shift, z - shift, scale * 2, salt);
	const double fine = patch_noise(
			x - shift, z + shift, std::max(scale / 2, 2), salt << 7 | salt >> 25);
	constexpr double a = .7, b = 1.0 - a;
	const double s = a * coarse + b * fine;
	constexpr double k = .5 / (a * b);
	if (s <= b)
		return s * s * k;
	if (s <= a)
		return (s - b * .5) / a;
	return 1.0 - (1.0 - s) * (1.0 - s) * k;
}

std::pair<Block, Block> built_up_patch(int x, int z)
{
	if (ground_noise(x, z, 5, SALT_PAVING_WEAR) >= .28)
		return {STONE_BRICKS, STONE};
	const double kind = ground_noise(x, z, 12, SALT_PAVING_KIND);
	const Block top = kind < .54   ? CRACKED_STONE_BRICKS
					  : kind < .71 ? STONE
								   : COBBLESTONE;
	return {top, STONE};
}

const std::vector<Block> &forest_litter_blocks()
{
	static const std::vector<Block> blocks{PODZOL, COARSE_DIRT, MOSS_BLOCK};
	return blocks;
}

std::optional<Block> mapped_forest_floor(const WorldEditor &editor, int x, int z)
{
	if (!editor.ground)
		return std::nullopt;
	const auto point = editor.ground_point(x, z);
	const auto climate = editor.ground->climate_at(point);
	const auto kind =
			climate == biome::Climate::Boreal
					? std::optional<ForestFloor>(ForestFloor::Conifer)
					: forest_floor_kind(*editor.ground, point, climate, [&] {
						  const double world_latitude = editor.geo_anchor().first;
						  return editor.ground->latitude_at(point, world_latitude);
					  });
	if (!kind)
		return std::nullopt;
	if (const auto canopy_height = editor.ground->canopy_height_m(point);
			canopy_height && *canopy_height < canopy::CANOPY_MIN_M)
		return std::nullopt;
	return forest_floor_surface(x, z, *kind).first;
}

void generate_ground_region(WorldEditor &editor, const Args &args, const XZBBox &xzbbox,
		const BuildingFootprintBitmap &building_footprints, int iter_min_x,
		int iter_max_x, int iter_min_z, int iter_max_z,
		const CoordinateBitmap *tunnel_footprint,
		const bridges::BridgeSurfaceMap *bridge_surface, bool show_progress)
{
	// Rust parity: src/ground_generation.rs::generate_ground_layer ordering.
	// xzbbox remains the shared-grid origin; callers may supply strict tile
	// bounds so streamed passes sample the same land-cover/canopy cells.
	const int min_x = std::max(iter_min_x, xzbbox.min_x());
	const int max_x = std::min(iter_max_x, xzbbox.max_x());
	const int min_z = std::max(iter_min_z, xzbbox.min_z());
	const int max_z = std::min(iter_max_z, xzbbox.max_z());
	if (min_x > max_x || min_z > max_z)
		return;
	const bool shaped = static_cast<bool>(xzbbox.outline());
	const bool filler_outside = shaped && args.world_type == WorldType::Flat &&
								editor.get_generation_format() == 0;
	// Rust binds every tile editor's land-cover frame to the shared world bbox.
	// Keep this entry point self-contained as it is also called directly by
	// library users and must not inherit a stale host editor origin.
	editor.set_ground_origin(xzbbox.min_x(), xzbbox.min_z());
	// Rust's water_blend accessor materializes its cached shoreline field on
	// demand. C++ normally warms it during data_processing, but this generator
	// is also a public standalone entry point, so ensure direct callers see the
	// same smoothed ESA/OSM water classification.
	if (editor.ground)
		editor.ground->warm_water_blend();
	const std::uint64_t total_blocks = static_cast<std::uint64_t>(max_x - min_x + 1) *
									   static_cast<std::uint64_t>(max_z - min_z + 1);
	std::uint64_t block_counter = 0;
	double gui_progress = 70.0;
	double last_emitted_progress = gui_progress;
	const double progress_increment = 20.0 / static_cast<double>(total_blocks);
	if (show_progress) {
		std::cout << "[6/7] Generating ground...\n";
		progress::emit_gui_progress_update(70.0, "Generating ground...");
	}
	const auto advance_progress = [&] {
		++block_counter;
		if (!show_progress)
			return;
		gui_progress += progress_increment;
		if (std::abs(gui_progress - last_emitted_progress) > 0.25) {
			progress::emit_gui_progress_update(gui_progress, "");
			last_emitted_progress = gui_progress;
		}
	};
	// Keep the three material tiers in sync with terrain_surface.rs: slopes are
	// measured in eighths, with the rock tiers above 4, 6, and 8 respectively.
	constexpr int slope_t27 = 4;
	constexpr int slope_t37 = 6;
	constexpr int slope_t45 = 8;
	const bool terrain_enabled = editor.ground ? editor.ground->elevation_enabled
											   : generation_mode_terrain(args.mode);
	// Keep the terrain palette decision on the same source as Rust's
	// generate_ground_region: the configured generation body.
	const auto body = args.body;
	const int tree_spacing = std::max(1, editor.get_tree_slot_spacing());
	const bool schematic_trees = editor.has_schematic_tree_pack();
	const auto geographic_bounds = editor.geographic_bounds();
	const double center_latitude = editor.geo_anchor().first;
	const bool geographic_bounds_valid =
			std::isfinite(geographic_bounds[0]) && std::isfinite(geographic_bounds[1]) &&
			std::isfinite(geographic_bounds[2]) && std::isfinite(geographic_bounds[3]) &&
			geographic_bounds[1] > geographic_bounds[0] &&
			geographic_bounds[3] > geographic_bounds[2];
	// Rust uses the requested bbox midpoint for the celestial palette. Keep the
	// explicit latitude only for embedding callers that do not retain a bbox.
	const double celestial_center_latitude =
			geographic_bounds_valid ? center_latitude : args.celestial_latitude_degrees;
	const terrain_surface::SnowLine snow_line(editor.ground
													  ? editor.ground->snow_threshold_y()
													  : std::numeric_limits<int>::max(),
			editor.ground ? editor.ground->blocks_per_meter() : 0.0,
			celestial_center_latitude, args.rotation);
	auto cropland = field_texture::CroplandGrid::make(args.fields, args.scale);
	for (int chunk_x = chunk_index(min_x); chunk_x <= chunk_index(max_x); ++chunk_x) {
		const int chunk_min_x = std::max(min_x, chunk_x * 16);
		const int chunk_max_x = std::min(max_x, chunk_x * 16 + 15);
		for (int chunk_z = chunk_index(min_z); chunk_z <= chunk_index(max_z); ++chunk_z) {
			const int chunk_min_z = std::max(min_z, chunk_z * 16);
			const int chunk_max_z = std::min(max_z, chunk_z * 16 + 15);
			std::optional<std::array<bool, 256>> gardens;
			if (shaped &&
					!xzbbox.touches(chunk_min_x, chunk_min_z, chunk_max_x, chunk_max_z)) {
				for (int x = chunk_min_x; x <= chunk_max_x; ++x)
					for (int z = chunk_min_z; z <= chunk_max_z; ++z) {
						if (filler_outside)
							editor.set_filler_outside_outline(x, z);
						advance_progress();
					}
				continue;
			}
			double forest_fern_share = .12;
			if (editor.ground) {
				const int sample_x = chunk_origin(chunk_x) + 8;
				const int sample_z = chunk_origin(chunk_z) + 8;
				const auto eco = editor.ground->ecoregion_at(
						editor.ground_point(sample_x, sample_z));
				const auto habitat = ground_decoration::habitat(land_cover::LC_TREE_COVER,
						editor.ground->climate_at(
								editor.ground_point(sample_x, sample_z)),
						std::abs(editor.ground->latitude_at(
								editor.ground_point(sample_x, sample_z),
								center_latitude)),
						false, eco);
				if (habitat == ground_decoration::Habitat::Taiga)
					forest_fern_share = .45;
				else if (habitat == ground_decoration::Habitat::Jungle)
					forest_fern_share = .3;
			}
			const auto chunk_floor = [&]() -> std::optional<ForestFloor> {
				if (!editor.ground)
					return std::nullopt;
				const auto sample = editor.ground_point(
						chunk_origin(chunk_x) + 8, chunk_origin(chunk_z) + 8);
				return forest_floor_kind(
						*editor.ground, sample, editor.ground->climate_at(sample), [&] {
							return editor.ground->latitude_at(sample, center_latitude);
						});
			}();
			std::optional<ChunkGroundCache> ground_cache;
			if (terrain_enabled)
				ground_cache = ChunkGroundCache::populate(editor, chunk_x, chunk_z,
						chunk_min_x, chunk_max_x, chunk_min_z, chunk_max_z);
			WaterColumnMemo water_columns(chunk_x, chunk_z);
			std::optional<terrain_surface::TalusField> talus_field;
			bool talus_checked = false;
			const auto ground_at = [&](int gx, int gz) {
				return ground_level_at(editor, ground_cache ? &*ground_cache : nullptr,
						terrain_enabled, args.ground_level, gx, gz);
			};
			int column_fill_y_min = world_editor::terrain_floor_y() + 1;
			if (args.fillground) {
				const bool chunk_fully_in_bbox =
						chunk_min_x == chunk_origin(chunk_x) &&
						chunk_max_x == chunk_origin(chunk_x) + 15 &&
						chunk_min_z == chunk_origin(chunk_z) &&
						chunk_max_z == chunk_origin(chunk_z) + 15;
				const bool rotated_in =
						chunk_fully_in_bbox &&
						(!shaped || xzbbox.covers(chunk_min_x, chunk_min_z, chunk_max_x,
											chunk_max_z)) &&
						(!editor.ground || (editor.ground->is_in_rotated_bounds(
													chunk_min_x, chunk_min_z) &&
												   editor.ground->is_in_rotated_bounds(
														   chunk_max_x, chunk_min_z) &&
												   editor.ground->is_in_rotated_bounds(
														   chunk_min_x, chunk_max_z) &&
												   editor.ground->is_in_rotated_bounds(
														   chunk_max_x, chunk_max_z)));
				if (rotated_in) {
					int min_ground_y = args.ground_level;
					if (ground_cache)
						min_ground_y = *std::min_element(
								ground_cache->grid.begin(), ground_cache->grid.end());
					const int bottom_section =
							chunk_index(world_editor::terrain_floor_y());
					// section_top = section_y*16 + 15 <= min_ground_y - 3.
					const int top_section = chunk_index(min_ground_y - 18);
					const int section_min = std::numeric_limits<std::int8_t>::min();
					const int section_max = std::numeric_limits<std::int8_t>::max();
					if (bottom_section >= section_min && bottom_section <= section_max &&
							top_section >= section_min && top_section <= section_max &&
							top_section >= bottom_section) {
						const bool all_clean = editor.bulk_fill_chunk_sections_below(
								chunk_x, chunk_z, bottom_section, top_section, STONE);
						if (all_clean)
							column_fill_y_min = (top_section + 1) * 16;
					}
				}
			}
			for (int x = chunk_min_x; x <= chunk_max_x; ++x) {
				for (int z = chunk_min_z; z <= chunk_max_z; ++z) {
					const bool outside_outline = shaped && !xzbbox.contains(x, z);
					// Rotation expands the output AABB. Rust masks columns whose inverse
					// rotated coordinate lies outside the original source bbox; otherwise
					// the expanded corners receive fabricated terrain and vegetation.
					if ((editor.ground && !editor.ground->inside_rotation_mask(x, z)) ||
							outside_outline) {
						if (outside_outline && filler_outside)
							editor.set_filler_outside_outline(x, z);
						water_columns.forget(x, z);
						advance_progress();
						continue;
					}
					// Rust's geo-only mode deliberately bypasses elevation and uses the
					// configured flat level.  Keep all downstream surface/water decisions
					// on that same height rather than merely disabling the provider fetch.
					int ground_y = ground_at(x, z);
					const auto [slope_f, gradient] =
							terrain_enabled
									? local_slope(editor, x, z,
											  ground_cache ? &*ground_cache : nullptr,
											  args.ground_level)
									: std::pair{0.0, std::pair{0.0, 0.0}};
					const int slope = rust_numeric::round_i32(slope_f);
					// Match ground_generation.rs: preserve sand through its angle of
					// repose, but replace mapped surfaces on steeper faces.
					const bool mapped_sand = editor.check_for_block_absolute(
							x, ground_y, z, mapped_sands());
					const bool mapped_scree =
							editor.ground_mark(GroundMark::Scree, x, z) &&
							editor.check_for_block_absolute(
									x, ground_y, z, mapped_scree_blocks());
					const bool steep_override =
							terrain_enabled && slope > 4 &&
							(slope > 6 || (!mapped_sand && !mapped_scree));
					const auto relative = editor.ground_point(x, z);
					const bool planetary = !is_earth(body);
					const bool has_cover =
							editor.ground && editor.ground->has_land_cover();
					const std::uint8_t cover_here =
							has_cover ? editor.ground->cover_class(relative) : 0;
					const auto piste = editor.piste_ground(x, z);
					const bool street_here = has_cover &&
											 cover_here == land_cover::LC_BUILT_UP &&
											 street_side(editor, x, z);
					std::optional<ForestFloor> floor_here;
					if (chunk_floor && has_cover) {
						if (cover_here == land_cover::LC_TREE_COVER) {
							const auto canopy_height =
									editor.ground->canopy_height_m(relative);
							if (!canopy_height || *canopy_height >= canopy::CANOPY_MIN_M)
								floor_here = chunk_floor;
						} else if ((cover_here == land_cover::LC_GRASSLAND ||
										   cover_here == land_cover::LC_SHRUBLAND) &&
								   in_closed_stand(*editor.ground, relative)) {
							floor_here = chunk_floor;
						}
					}
					bool did_underfill = false;
					// Authored stone is already a terrain surface except where snow or
					// exposed bare ground needs the generated palette to replace it.
					const bool has_existing_stone =
							editor.check_for_block_absolute(
									x, ground_y, z, stone_surface()) &&
							snow_line.depth(x, z, ground_y) <
									terrain_surface::SNOW_MIN_DEPTH &&
							!(has_cover &&
									(cover_here == land_cover::LC_BARE ||
											cover_here == land_cover::LC_SNOW_ICE));
					if (steep_override || piste || !has_existing_stone) {
						const bool blend_is_water =
								has_cover &&
								editor.ground->water_blend_is_water(relative);
						const bool grid_water =
								has_cover && editor.ground->water_distance(relative) > 0;
						// Probe each column at its own terrain level. Using the outer
						// ground_y for neighbours misses OSM water on sloped terrain.
						auto has_water_in_column = [&](int wx, int wz) {
							return water_columns.get(wx, wz, [&] {
								const int neighbour_ground = ground_at(wx, wz);
								for (int dy = 0; dy <= 2; ++dy)
									if (editor.check_for_block_type_absolute(
												wx, neighbour_ground + dy, wz, WATER))
										return true;
								return false;
							});
						};
						const bool existing_water = has_water_in_column(x, z);
						const bool osm_gap =
								!existing_water &&
								((has_water_in_column(x, z - 1) &&
										 has_water_in_column(x, z + 1)) ||
										(has_water_in_column(x - 1, z) &&
												has_water_in_column(x + 1, z)) ||
										(has_water_in_column(x + 1, z - 1) &&
												has_water_in_column(x - 1, z + 1)) ||
										(has_water_in_column(x - 1, z - 1) &&
												has_water_in_column(x + 1, z + 1)));
						// Follow Rust's smoothed ESA water mask while preserving every hard
						// water cell. Interior water remains at terrain height when snapping
						// its surface down to the local water level would leave it submerged.
						const bool esa_water =
								grid_water || existing_water || osm_gap || blend_is_water;
						bool place_esa_water = false;
						int water_y = 0;
						// Match Rust: body-specific terrain palettes do not suppress
						// mapped/neighbor water reconstruction on Moon or Mars.
						if (esa_water && !steep_override && !editor.in_fountain(x, z)) {
							water_y = editor.get_water_level(x, z);
							if (ground_y <= water_y) {
								place_esa_water = true;
							} else if (grid_water && editor.ground &&
									   editor.ground->is_interior_water(relative)) {
								water_y = ground_y;
								place_esa_water = true;
							}
						}
						if (place_esa_water) {
							editor.set_block_if_absent_absolute(WATER, x, water_y, z);
							const auto [bed, under] =
									water_depth::shallow_bed(editor, x, z);
							if (water_y - 1 > world_editor::min_y())
								editor.set_block_if_absent_absolute(
										bed, x, water_y - 1, z);
							if (water_y - 2 > world_editor::min_y())
								editor.set_block_if_absent_absolute(
										under, x, water_y - 2, z);
							water_columns.forget(x, z);
						} else {
							// Rust resolves snow and ecoregion terrain only after the ESA/OSM
							// water decision, so water columns skip these surface calculations.
							double snow_depth = snow_line.depth(x, z, ground_y);
							const bool glacier =
									!planetary &&
									terrain_surface::is_glacier_cover(cover_here) &&
									editor.ground &&
									terrain_surface::is_plausible_ice(snow_depth,
											editor.ground->climate_at(relative));
							if (glacier)
								snow_depth = terrain_surface::glacier_depth(snow_depth);
							auto snow = terrain_surface::Snow::none();
							if (!planetary && editor.ground &&
									snow_depth >= terrain_surface::SNOW_MIN_DEPTH) {
								snow = terrain_surface::snow_cover(
										snow_depth, slope_f,
										[&] {
											return editor.ground->convexity(relative);
										},
										snow_line.shade(
												gradient.first, gradient.second, slope_f),
										x, z);
							}
							std::optional<Block> natural_snow_surface;
							// Rust only resolves the ecoregion palette for non-water columns.
							const auto rock =
									editor.ground
											? terrain_surface::rock_at(
													  editor.ground->climate_at(relative),
													  x, z,
													  [&](int sx, int sz) {
														  return editor.ground->ecoregion_at(
																  editor.ground_point(
																		  sx, sz));
													  })
											: terrain_surface::Rock::Grey;
							std::optional<std::pair<Block, Block>> talus_block;
							if (terrain_enabled && !planetary && editor.ground &&
									slope <= 6 &&
									terrain_surface::takes_talus(cover_here)) {
								if (!talus_checked) {
									talus_field = terrain_surface::TalusField::build(
											*editor.ground, chunk_x, chunk_z,
											xzbbox.min_x(), xzbbox.min_z());
									talus_checked = true;
								}
								if (talus_field)
									talus_block = terrain_surface::talus_palette(x, z,
											talus_field->near_(x, z,
													editor.ground->level_exact(relative)),
											cover_here, rock);
							}
							// Rust computes the natural under-material even when an authored
							// surface already occupies the cell; its absent-only setter protects
							// that surface while the selected under-block still closes the terrain.
							const auto planetary_palette =
									planetary ? celestial_surface_palette(body, slope,
														celestial_center_latitude,
														ground_y, x, z)
											  : std::pair<Block, Block>{};
							std::optional<std::pair<field_texture::Plot, Block>>
									cropland_plot;
							const auto climate_palette =
									has_cover
											? climate::surface_palette(
													  editor.ground->climate_at(relative),
													  cover_here, x, z,
													  rock == terrain_surface::Rock::Red)
											: std::nullopt;
							bool floored = false;
							bool gardened = false;
							auto palette =
									planetary	  ? planetary_palette
									: talus_block ? *talus_block
									: slope > slope_t27
											? terrain_surface::steep_palette(x, z,
													  ground_y, slope, cover_here, rock,
													  [&] {
														  return editor.ground
																		 ? editor.ground->convexity(
																				   relative)
																		 : 0.0;
													  })
									: glacier
											? terrain_surface::glacier_ice(x, z, slope,
													  [&] {
														  return editor.ground
																		 ? editor.ground->convexity(
																				   relative)
																		 : 0.0;
													  })
											: natural_surface_palette(editor, x, z,
													  ground_y, slope, slope_t27,
													  cover_here, has_cover, rock,
													  args.surface_patches,
													  center_latitude);
							if (floor_here && !planetary && !talus_block &&
									slope <= slope_t27 && !glacier && !climate_palette) {
								palette = forest_floor_surface(x, z, *floor_here);
								floored = true;
							}
							// Rust's field preset overrides the generic cropland palette only when
							// no mapped element owns the column and no higher-priority climate,
							// slope, talus, or glacier palette selected its surface.
							if (has_cover && cover_here == land_cover::LC_CROPLAND &&
									cropland && !planetary && !talus_block &&
									slope <= slope_t27 && !glacier &&
									!(editor.ground &&
											climate::surface_palette(
													editor.ground->climate_at(relative),
													cover_here, x, z,
													rock == terrain_surface::Rock::
																	Red)) &&
									!editor.block_exists_absolute(x, ground_y, z)) {
								auto plot = cropland->plot_at(x, z);
								const auto top = plot.surface(x, z);
								cropland_plot = std::pair{std::move(plot), top};
								palette = {top, DIRT};
							}
							// Rust gardens only replace ordinary built-up ground: surveyed,
							// steep, icy and climate-authored palettes keep their precedence.
							const bool garden_here =
									has_cover && cover_here == land_cover::LC_BUILT_UP &&
									[&] {
										if (!gardens)
											gardens = garden_columns(editor,
													building_footprints, chunk_x, chunk_z,
													args.scale);
										return (*gardens)[(z - chunk_origin(chunk_z)) *
																  CHUNK_SIZE +
														  (x - chunk_origin(chunk_x))];
									}();
							if (has_cover && cover_here == land_cover::LC_BUILT_UP &&
									!planetary && !talus_block && slope <= slope_t27 &&
									!glacier && !climate_palette && garden_here) {
								palette = garden_surface(
										x, z, editor.ground->climate_at(relative), rock);
								gardened = true;
							}
							Block surface = palette.first;
							std::optional<Block> climate_under = palette.second;
							if (surface == SAND && !climate_under)
								climate_under = SANDSTONE;
							else if (!climate_under &&
									 (surface == STONE || surface == ANDESITE ||
											 surface == COBBLESTONE || surface == TUFF))
								climate_under = STONE;
							else if (!climate_under)
								climate_under = DIRT;
							std::optional<survey::Cell> survey_owned;
							if (editor.ground && editor.ground->has_survey()) {
								survey_owned = editor.ground->survey_cell(relative);
								if (survey_owned &&
										((has_cover &&
												 !survey::claims_cover(cover_here)) ||
												steep_override || talus_block ||
												blend_is_water ||
												building_footprints.contains(x, z) ||
												editor.surface_is_sealed(x, z) ||
												editor.block_exists_absolute(
														x, ground_y, z)))
									survey_owned.reset();
							}
							if (survey_owned) {
								std::optional<std::pair<Block, Block>> measured;
								if ((survey_owned->kind == survey::Kind::Paved ||
											survey_owned->kind == survey::Kind::Bare) &&
										editor.on_rail_bed(x, z))
									measured = std::pair{GRAVEL, STONE};
								else
									measured = survey::ground_blocks(
											*survey_owned, x, z, cover_here);
								if (measured) {
									surface = measured->first;
									climate_under = measured->second;
									cropland_plot.reset();
									gardened = false;
								}
							}
							if (piste) {
								surface = SNOW_BLOCK;
								climate_under = SNOW_BLOCK;
								cropland_plot.reset();
								gardened = false;
							}
							// Select snow before the protected/absent-only surface write, so
							// mapped roads and structures are not overwritten by a later cap.
							if ((snow.is_block() ||
										(!snow.is_none() &&
												terrain_surface::is_ice(surface))) &&
									!blend_is_water && surface != WATER)
								surface = SNOW_BLOCK;
							if (piste)
								surface = SNOW_BLOCK;
							if (surface == GRASS_BLOCK && editor.in_pit_apron(x, z) &&
									!survey_owned && !editor.is_barrier(x, z) &&
									!editor.on_mapped_path(x, z) &&
									!editor.surface_is_sealed(x, z) &&
									!building_footprints.contains(x, z))
								surface = SMOOTH_STONE;
							const bool garden_laid =
									gardened && surface != SNOW_BLOCK &&
									(steep_override || !editor.block_exists_absolute(
															   x, ground_y, z));
							if (cropland_plot && cropland_plot->second != surface)
								cropland_plot.reset();
							natural_snow_surface = surface;
							if (steep_override) {
								// Match Rust's steep-face blacklist: roads, structures, bedrock,
								// and water remain authored even when terrain rock is forced.
								const bool preserve_rocky_paving =
										(editor.surface_is_sealed(x, z) ||
												editor.on_pedestrian_street(x, z)) &&
										editor.check_for_block_absolute(x, ground_y, z,
												rocky_paving_replacements());
								editor.set_block_absolute(surface, x, ground_y, z,
										std::nullopt,
										preserve_rocky_paving
												? rocky_paving_replacements()
												: steep_replacements());
							} else if (talus_block && surface == talus_block->first) {
								editor.set_block_absolute(surface, x, ground_y, z,
										talus_bury_replacements(), std::nullopt);
							} else {
								editor.set_block_if_absent_absolute(
										surface, x, ground_y, z);
							}
							if (piste) {
								std::optional<double> rise;
								if (terrain_enabled && editor.ground)
									rise = editor.ground->level_exact(relative) -
										   ground_y + .5;
								element_processing::pistes::lay_snow(
										editor, x, ground_y, z, rise, *piste);
							}
							bool surface_is_water = editor.check_for_block_type_absolute(
									x, ground_y, z, WATER);
							int street_shift = 0;
							if (!surface_is_water && !piste &&
									!building_footprints.contains(x, z)) {
								static constexpr std::array<std::pair<int, int>, 4>
										side_offsets{{{0, -1}, {0, 1}, {1, 0}, {-1, 0}}};
								const bool mapped_sidewalk =
										editor.on_mapped_path(x, z) &&
										std::any_of(side_offsets.begin(),
												side_offsets.end(),
												[&](const auto &offset) {
													for (int distance = 1; distance <= 8;
															++distance)
														if (editor.on_sunk_street(
																	x + distance * offset.first,
																	z + distance * offset.second))
															return true;
													return false;
												});
								const bool street_surface =
										street_here || mapped_sidewalk;
								street_shift = street_step(
										editor, x, ground_y, z, street_surface, args);
								ground_y += street_shift;
								surface_is_water = editor.check_for_block_type_absolute(
										x, ground_y, z, WATER);
							}
							const auto shifted_top =
									editor.get_block_absolute(x, ground_y, z);
							const bool sidewalk_paving =
									shifted_top &&
									(*shifted_top == LIGHT_GRAY_CONCRETE_POWDER ||
											*shifted_top == ANDESITE ||
											*shifted_top == SMOOTH_STONE);
							if (street_here && !near_sunk_street(editor, x, z) &&
									!survey_owned && snow.is_none() &&
									!editor.near_crossing(x, z) && sidewalk_paving &&
									kerb_slab(editor, x, ground_y, z) &&
									!editor.block_exists_absolute(x, ground_y + 1, z))
								editor.set_block_absolute(ANDESITE_SLAB, x, ground_y + 1,
										z, std::nullopt, std::nullopt);
							auto set_under_if_absent = [&](Block block) {
								if (!editor.check_for_block_absolute(x, ground_y - 1, z))
									editor.set_block_absolute(block, x, ground_y - 1, z,
											std::nullopt, std::nullopt);
							};

							// Rust leaves authored/placed water untouched: under-materials must
							// not be written below a water surface and expose through shallow
							// rivers or lakes.
							if (!surface_is_water && climate_under) {
								set_under_if_absent(*climate_under);
							} else if (surface_is_water) {
								// Match Rust's OSM-water seabed: stop at the bottom of the
								// contiguous water column, then cap it with a stable sand /
								// gravel / clay choice and sandstone underneath. ESA water has
								// its own depth-aware bed in water_depth::carve_lc_water_pass.
								int water_bottom = ground_y;
								while (water_bottom - 1 > world_editor::min_y() &&
										editor.check_for_block_type_absolute(
												x, water_bottom - 1, z, WATER))
									--water_bottom;
								const int floor_y = water_bottom - 1;
								if (floor_y > world_editor::min_y() &&
										!editor.block_exists_absolute(x, floor_y, z)) {
									const auto [floor, under] =
											water_depth::shallow_bed(editor, x, z);
									editor.set_block_absolute(floor, x, floor_y, z);
									if (floor_y - 1 > world_editor::min_y())
										editor.set_block_if_absent_absolute(
												under, x, floor_y - 1, z);
								}
							}
							if (!surface_is_water) {
								// Match Rust's selected-material underfill. Even without elevation
								// data, the surface gets two supporting blocks; with terrain data,
								// extend it down to the lowest of the eight neighboring columns.
								int depth = 2;
								if (ground_cache) {
									int min_neighbor_y = ground_y;
									for (const auto &[dx, dz] :
											std::array<std::pair<int, int>, 8>{{{-1, 0},
													{1, 0}, {0, -1}, {0, 1}, {-1, -1},
													{-1, 1}, {1, -1}, {1, 1}}})
										min_neighbor_y = std::min(
												min_neighbor_y, ground_cache->get(editor,
																		x + dx, z + dz));
									depth = std::clamp(
											ground_y - min_neighbor_y + 1, 2, 64);
								}
								const int y_max = ground_y - 1;
								if (y_max > world_editor::min_y()) {
									const int y_min = std::max(
											ground_y - depth, world_editor::min_y() + 1);
									if (depth >= 3 && climate_under == DIRT &&
											!planetary &&
											!building_footprints.contains(x, z) &&
											!(bridge_surface &&
													bridge_surface->contains(x, z)) &&
											!(tunnel_footprint &&
													tunnel_footprint->contains(x, z)) &&
											street_shift == 0) {
										if (const auto low = road_face_level(
													editor, x, ground_y, z, surface)) {
											const Block masonry =
													rock == terrain_surface::Rock::Red
															? RED_SANDSTONE
															: STONE_BRICKS;
											editor.fill_column_absolute(masonry, x, z,
													std::max(*low + 1, y_min), y_max,
													true);
										}
									}
									if (terrain_enabled && !planetary &&
											slope > slope_t27 &&
											climate_under ==
													(rock == terrain_surface::Rock::Red
																	? RED_SANDSTONE
																	: STONE))
										terrain_surface::fill_strata(editor, x, z, y_min,
												y_max, slope > slope_t37, rock);
									else
										editor.fill_column_absolute(
												*climate_under, x, z, y_min, y_max, true);
								}
								did_underfill = true;
							}

							// Rust places snow before vegetation; the layer occupies the open
							// space above ground and therefore suppresses plants on that column.
							if (!place_esa_water && !planetary && !piste &&
									editor.ground && !blend_is_water &&
									!editor.check_for_block_type_absolute(
											x, ground_y, z, WATER)) {
								const auto surface_block =
										editor.get_block_absolute(x, ground_y, z);
								if (!snow.is_none() &&
										(!surface_block ||
												(*surface_block != STONE_STAIRS &&
														*surface_block !=
																POLISHED_DEEPSLATE_SLAB &&
														*surface_block !=
																STONE_BLOCK_SLAB))) {
									const bool natural_top =
											natural_snow_surface == surface_block ||
											(surface_block &&
													*surface_block == PACKED_ICE);
									const auto eighths =
											natural_top
													? terrain_surface::snow_eighths(snow,
															  terrain_enabled
																	  ? std::optional<
																				double>(
																				editor.ground
																						->level_exact(
																								relative) -
																				ground_y +
																				.5)
																	  : std::nullopt)
													: 1;
									terrain_surface::place_snow_layer(editor, x, ground_y,
											z, surface_block, eighths);
								}
							}

							if (survey_owned) {
								bool mapped_beside = false;
								if (survey_owned->kind == survey::Kind::Hedge ||
										survey_owned->kind == survey::Kind::Fence) {
									for (int dx = -1; dx <= 1 && !mapped_beside; ++dx)
										for (int dz = -1; dz <= 1; ++dz)
											if (editor.is_barrier(x + dx, z + dz)) {
												mapped_beside = true;
												break;
											}
								}
								if (!mapped_beside)
									survey::place_objects(
											editor, *survey_owned, x, ground_y, z);
							}
							if (!place_esa_water && has_cover &&
									!editor.check_for_block_type_absolute(
											x, ground_y, z, WATER))
								maybe_place_vegetation(editor, x, ground_y, z,
										building_footprints, xzbbox.min_x(),
										xzbbox.min_z(), tunnel_footprint, bridge_surface,
										street_shift, args.scale, slope,
										forest_fern_share, floored, tree_spacing,
										schematic_trees, cropland.has_value(),
										cropland_plot ? &cropland_plot->first : nullptr,
										garden_laid,
										survey_owned ? &*survey_owned : nullptr);
							if (survey_owned &&
									survey_owned->kind == survey::Kind::Lawn &&
									!editor.surface_is_sealed(x, z) &&
									!editor.block_exists_absolute(x, ground_y + 1, z) &&
									survey::lawn_tuft(x, z)) {
								const auto placed_ground =
										editor.get_block_absolute(x, ground_y, z);
								if (placed_ground &&
										(*placed_ground == GRASS_BLOCK ||
												*placed_ground == COARSE_DIRT ||
												*placed_ground == DIRT ||
												*placed_ground == MUD ||
												*placed_ground == FARMLAND ||
												*placed_ground == PODZOL ||
												*placed_ground == MOSS_BLOCK))
									editor.set_block_absolute(GRASS, x, ground_y + 1, z,
											std::nullopt, std::nullopt);
							}
						}
					}

					// Rust's fallback depth pass closes gaps beneath authored surfaces
					// that skipped material selection. Natural surfaces were already
					// filled above; this fallback needs elevation data and uses stone.
					if (ground_cache && !did_underfill &&
							!editor.check_for_block_type_absolute(
									x, ground_y, z, WATER)) {
						int min_neighbor_y = ground_y;
						for (const auto &[dx, dz] : std::array<std::pair<int, int>, 8>{
									 {{-1, 0}, {1, 0}, {0, -1}, {0, 1}, {-1, -1}, {-1, 1},
											 {1, -1}, {1, 1}}})
							min_neighbor_y = std::min(min_neighbor_y,
									ground_cache->get(editor, x + dx, z + dz));
						const int depth =
								std::clamp(ground_y - min_neighbor_y + 1, 2, 64);
						const int y_max = ground_y - 1;
						const int y_min =
								std::max(ground_y - depth, world_editor::min_y() + 1);
						if (y_min <= y_max)
							editor.fill_column_absolute(STONE, x, z, y_min, y_max, true);
					}
					// Rust performs this post-pass for every body and column: an
					// authored road or water surface can receive vegetation from an
					// overlapping element regardless of the active terrain provider.
					clear_road_vegetation(editor, x, ground_y, z);

					// Opt-in water beds can fall below the adjacent terrain crust.
					// Back the bank to the lowest neighbouring carve instead of
					// leaving a floating overhang.
					if (!args.fillground) {
						if (const auto lowest = editor.lowest_water_beside(x, z))
							editor.fill_column_absolute(
									STONE, x, z, *lowest, ground_y - 1, true);
					}

					if (args.fillground)
						editor.fill_column_absolute(
								STONE, x, z, column_fill_y_min, ground_y - 3, true);
					// Rust keeps bedrock as a flat floor independently of fillground,
					// replacing any generated block there except existing bedrock.
					editor.set_block_absolute(BEDROCK, x, world_editor::terrain_floor_y(),
							z, std::nullopt, bedrock_only());
					// This column may now contain water placed by the ground pass; do not
					// let a neighbour reuse the pre-write answer.
					water_columns.forget(x, z);
					advance_progress();
				}
			}
		}
	}

	// Rust places deterministic, chunk-origin plant patches only after every
	// ground column in this region has its final surface. Keep the caller's
	// region bounds here so streamed tile generation uses the same patch origins
	// while clipping writes to the tile currently being generated.
	ground_scatter::scatter_region(
			editor, args, xzbbox, iter_min_x, iter_max_x, iter_min_z, iter_max_z);
	ground_decoration::decorate_region(
			editor, args, xzbbox, iter_min_x, iter_max_x, iter_min_z, iter_max_z);
}

void generate_ground_layer(WorldEditor &editor, const Args &args, const XZBBox &xzbbox,
		const BuildingFootprintBitmap &building_footprints,
		const CoordinateBitmap *tunnel_footprint,
		const bridges::BridgeSurfaceMap *bridge_surface, bool show_progress)
{
	generate_ground_region(editor, args, xzbbox, building_footprints, xzbbox.min_x(),
			xzbbox.max_x(), xzbbox.min_z(), xzbbox.max_z(), tunnel_footprint,
			bridge_surface, show_progress);
}

}
