#include "water_depth.h"
#include "water_detail.h"
#include "../../voxelibre_placement.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <mutex>
#include <shared_mutex>
#include <tuple>
#include <unordered_map>
#include <vector>

#include "land_cover/land_cover.h"
#include "block_definitions.h"
#include "element_processing/bridges.h"
#include "ground_generation.h"
#include "ground_decoration.h"
#include "world_editor/floor_state.h"

namespace arnis::water_depth
{
namespace
{
constexpr int PIERCE_REACH = 20;
constexpr int MAPPED_DEPTH = 2;
constexpr int MAPPED_SHELF = 2;
std::shared_mutex crossing_carve_mutex;
water_detail::CarveDepth crossing_carve;

int mapped_depth(const WorldEditor &editor, int x, int z)
{
	const bool interior = editor.is_mapped_water(x + MAPPED_SHELF, z) &&
						  editor.is_mapped_water(x - MAPPED_SHELF, z) &&
						  editor.is_mapped_water(x, z + MAPPED_SHELF) &&
						  editor.is_mapped_water(x, z - MAPPED_SHELF);
	return interior ? MAPPED_DEPTH : 1;
}
}

void set_crossing_carve(water_detail::CarveDepth carve)
{
	std::unique_lock lock(crossing_carve_mutex);
	crossing_carve = carve;
}

const std::array<Block, 4> &bore_shell()
{
	// Resolve registered node IDs on first use, after the block catalogue has
	// initialized; avoid copying them into a header-level static at load time.
	static const std::array<Block, 4> blocks{
			STONE_BRICKS, CRACKED_STONE_BRICKS, MOSSY_STONE_BRICKS, POLISHED_DEEPSLATE};
	return blocks;
}

void chamfer_3_4_dt(std::vector<std::uint8_t> &d, std::size_t w, std::size_t h)
{
	if (w == 0 || h == 0 || w > std::numeric_limits<std::size_t>::max() / h ||
			d.size() != w * h)
		return;
	const auto step = [](std::uint8_t value, unsigned increment) {
		return static_cast<std::uint8_t>(
				std::min<unsigned>(std::numeric_limits<std::uint8_t>::max(),
						static_cast<unsigned>(value) + increment));
	};
	for (std::size_t y = 0; y < h; ++y) {
		for (std::size_t x = 0; x < w; ++x) {
			const auto i = y * w + x;
			if (d[i] == 0)
				continue;
			auto best = d[i];
			if (x > 0)
				best = std::min(best, step(d[i - 1], 3));
			if (y > 0) {
				best = std::min(best, step(d[i - w], 3));
				if (x > 0)
					best = std::min(best, step(d[i - w - 1], 4));
				if (x + 1 < w)
					best = std::min(best, step(d[i - w + 1], 4));
			}
			d[i] = best;
		}
	}
	for (std::size_t y = h; y-- > 0;)
		for (std::size_t x = w; x-- > 0;) {
			const auto i = y * w + x;
			if (d[i] == 0)
				continue;
			auto best = d[i];
			if (x + 1 < w)
				best = std::min(best, step(d[i + 1], 3));
			if (y + 1 < h) {
				best = std::min(best, step(d[i + w], 3));
				if (x > 0)
					best = std::min(best, step(d[i + w - 1], 4));
				if (x + 1 < w)
					best = std::min(best, step(d[i + w + 1], 4));
			}
			d[i] = best;
		}
}

std::shared_ptr<const WaterRim> WaterRim::from_padded(
		const std::vector<std::vector<std::uint8_t>> &grid, std::size_t pad,
		std::size_t width, std::size_t height)
{
	const std::size_t padded_height = grid.size();
	const std::size_t padded_width = padded_height ? grid.front().size() : 0;
	if (pad == 0 || width < 2 || height < 2 ||
			pad > (std::numeric_limits<std::size_t>::max() - width) / 2 ||
			pad > (std::numeric_limits<std::size_t>::max() - height) / 2 ||
			padded_width < width + 2 * pad || padded_height < height + 2 * pad ||
			padded_width > std::numeric_limits<std::size_t>::max() / padded_height)
		return {};
	for (const auto &row : grid)
		if (row.size() != padded_width)
			return {};
	const std::size_t total = padded_width * padded_height;
	const std::size_t ring_size = 2 * width + 2 * (height - 2);
	std::vector<std::size_t> ring;
	ring.reserve(ring_size);
	for (std::size_t x = 0; x < width; ++x)
		ring.push_back((pad * padded_width) + pad + x);
	for (std::size_t x = 0; x < width; ++x)
		ring.push_back(((pad + height - 1) * padded_width) + pad + x);
	for (std::size_t z = 1; z + 1 < height; ++z)
		ring.push_back((pad + z) * padded_width + pad);
	for (std::size_t z = 1; z + 1 < height; ++z)
		ring.push_back((pad + z) * padded_width + pad + width - 1);
	const auto is_water = [&](std::size_t i) {
		return grid[i / padded_width][i % padded_width] == land_cover::LC_WATER;
	};
	if (std::none_of(ring.begin(), ring.end(), is_water))
		return {};

	std::vector<std::uint8_t> dt(total, 0);
	for (std::size_t z = 0; z < padded_height; ++z)
		for (std::size_t x = 0; x < padded_width; ++x)
			if (grid[z][x] == land_cover::LC_WATER)
				dt[z * padded_width + x] = std::numeric_limits<std::uint8_t>::max();
	chamfer_3_4_dt(dt, padded_width, padded_height);

	std::unordered_map<std::size_t, std::size_t> ring_slot;
	ring_slot.reserve(ring.size());
	for (std::size_t slot = 0; slot < ring.size(); ++slot)
		ring_slot.emplace(ring[slot], slot);
	auto result = std::make_shared<WaterRim>();
	result->width_ = width;
	result->height_ = height;
	result->dist_.resize(ring.size());
	result->body_.assign(ring.size(), 0);
	for (std::size_t slot = 0; slot < ring.size(); ++slot)
		result->dist_[slot] = dt[ring[slot]];

	std::vector<std::uint64_t> seen((total + 63) / 64, 0);
	const auto was_seen = [&](std::size_t i) {
		return ((seen[i >> 6] >> (i & 63U)) & 1ULL) != 0;
	};
	const auto mark_seen = [&](std::size_t i) { seen[i >> 6] |= 1ULL << (i & 63U); };
	for (const auto start : ring) {
		if (dt[start] == 0 || was_seen(start))
			continue;
		std::uint8_t reach = 0;
		std::vector<std::size_t> members;
		std::vector<std::size_t> frontier{start};
		mark_seen(start);
		while (!frontier.empty()) {
			const auto i = frontier.back();
			frontier.pop_back();
			reach = std::max(reach, dt[i]);
			if (const auto slot = ring_slot.find(i); slot != ring_slot.end())
				members.push_back(slot->second);
			const std::size_t x = i % padded_width;
			const std::size_t z = i / padded_width;
			const auto visit = [&](std::size_t n) {
				if (dt[n] != 0 && !was_seen(n)) {
					mark_seen(n);
					frontier.push_back(n);
				}
			};
			if (x > 0)
				visit(i - 1);
			if (x + 1 < padded_width)
				visit(i + 1);
			if (z > 0)
				visit(i - padded_width);
			if (z + 1 < padded_height)
				visit(i + padded_width);
		}
		for (const auto slot : members)
			result->body_[slot] = reach;
	}
	return result;
}

std::optional<std::pair<std::uint8_t, std::uint8_t>> WaterRim::at(int x, int z) const
{
	if (x < 0 || z < 0 || static_cast<std::size_t>(x) >= width_ ||
			static_cast<std::size_t>(z) >= height_)
		return std::nullopt;
	const std::size_t ux = static_cast<std::size_t>(x);
	const std::size_t uz = static_cast<std::size_t>(z);
	std::size_t slot = 0;
	if (uz == 0)
		slot = ux;
	else if (uz == height_ - 1)
		slot = width_ + ux;
	else if (ux == 0)
		slot = 2 * width_ + uz - 1;
	else if (ux == width_ - 1)
		slot = 2 * width_ + (height_ - 2) + uz - 1;
	else
		return std::nullopt;
	if (dist_[slot] == 0)
		return std::nullopt;
	return std::pair{dist_[slot], body_[slot]};
}

std::pair<int, int> grid_span_to_block_span(std::size_t grid_lo, std::size_t grid_hi,
		std::size_t world_dim, std::size_t grid_dim)
{
	if (grid_dim <= 1 || world_dim <= 1)
		return {0, static_cast<int>(world_dim ? world_dim - 1 : 0)};
	grid_lo = std::min(grid_lo, grid_dim - 1);
	grid_hi = std::min(grid_hi, grid_dim - 1);
	if (grid_lo > grid_hi)
		std::swap(grid_lo, grid_hi);
	const double f = double(world_dim - 1) / double(grid_dim - 1);
	const auto lo = static_cast<int>(std::floor((double(grid_lo) - .5) * f)) - 1;
	const auto hi = static_cast<int>(std::ceil((double(grid_hi) + .5) * f)) + 1;
	return {std::max(0, lo), std::min(static_cast<int>(world_dim - 1), hi)};
}

namespace
{

constexpr std::uint16_t SHOAL_DT_UNITS = 9;
constexpr std::uint8_t DT_MAX = std::numeric_limits<std::uint8_t>::max();
constexpr std::size_t MAX_WATER_FIELD_CELLS = 1'000'000'000ULL;
constexpr std::size_t FRONTIER_KEEP = 1U << 16;

std::uint8_t nibble_get(const std::vector<std::uint8_t> &buf, std::size_t i)
{
	const auto byte = buf[i >> 1];
	return (i & 1U) == 0 ? (byte & 0x0F) : (byte >> 4);
}

void nibble_set(std::vector<std::uint8_t> &buf, std::size_t i, std::uint8_t v)
{
	auto &byte = buf[i >> 1];
	if ((i & 1U) == 0) {
		byte = static_cast<std::uint8_t>((byte & 0xF0) | (v & 0x0F));
	} else {
		byte = static_cast<std::uint8_t>((byte & 0x0F) | ((v & 0x0F) << 4));
	}
}

bool bit_get(const std::vector<std::uint64_t> &bits, std::size_t i)
{
	return ((bits[i >> 6] >> (i & 63U)) & 1ULL) != 0;
}

void bit_set(std::vector<std::uint64_t> &bits, std::size_t i)
{
	bits[i >> 6] |= 1ULL << (i & 63U);
}

double value_noise_01(int x, int z, int scale)
{
	return ground_generation::value_noise_01(x, z, scale);
}

int polygon_local_max(std::uint16_t component_max_units)
{
	if (component_max_units < 21)
		return 2;
	if (component_max_units < 45)
		return 3;
	if (component_max_units < 75)
		return 4;
	if (component_max_units < OPEN_WATER_UNITS)
		return RIVER_MAX_DEPTH;
	return MAX_WATER_DEPTH;
}

int depth_from_dt(
		double dt_eff, std::uint16_t component_max_units, bool round_depth = false)
{
	if (dt_eff < static_cast<double>(SHOAL_DT_UNITS))
		return 0;
	const int local_max = polygon_local_max(component_max_units);
	const double dist_blocks = (dt_eff - static_cast<double>(SHOAL_DT_UNITS)) / 3.0;
	const double span = component_max_units < 21				 ? 6.
						: component_max_units < 45				 ? 12.
						: component_max_units < 75				 ? 20.
						: component_max_units < OPEN_WATER_UNITS ? 35.
																 : 75.;
	const double depth = local_max * std::sqrt(std::clamp(dist_blocks / span, 0., 1.));
	return std::clamp(
			static_cast<int>(round_depth ? std::round(depth) : std::floor(depth)), 0,
			local_max);
}

int ocean_depth_for_cell(int x, int z, std::uint16_t dt_units,
		std::uint16_t component_max_units, WaterDetail detail = WaterDetail::Default,
		double scale = 1.0)
{
	if (dt_units == 0)
		return 0;
	if (water_detail::uses_bowl(detail, scale))
		return water_detail::bowl_depth(x, z, dt_units, component_max_units, scale);
	const double wobble = (value_noise_01(x, z, 12) - 0.5) * 4.0;
	return depth_from_dt(static_cast<double>(dt_units) + wobble, component_max_units,
			water_detail::rounds_depth(detail));
}

bool bridge_adjacent(const RoadMaskBitmap &road_mask, int x, int z)
{
	if (road_mask.is_empty())
		return false;
	for (int dz = -2; dz <= 2; ++dz) {
		for (int dx = -2; dx <= 2; ++dx) {
			if ((dx != 0 || dz != 0) && road_mask.contains(x + dx, z + dz))
				return true;
		}
	}
	return false;
}

bool at_bore_impl(
		const BigWaterField &field, const RoadMaskBitmap &footprint, int x, int z)
{
	if (footprint.contains(x, z))
		return true;
	if (!field.deeper_than_crust() || footprint.is_empty())
		return false;
	for (int dz = -1; dz <= 1; ++dz)
		for (int dx = -1; dx <= 1; ++dx)
			if (footprint.contains(x + dx, z + dz))
				return true;
	return false;
}

int dune_amp(int body_max, int depth)
{
	const int target = body_max <= 3 ? 2 : body_max <= 5 ? 3 : 4;
	return std::min(target, std::max(depth - 1, 0));
}

int carve_depth(int depth, int water_y)
{
	return std::min(std::clamp(depth, 0, MAX_WATER_DEPTH),
			std::max(0, water_y - world_editor::min_y() - 2));
}

std::optional<int> depth_over_bore(
		WorldEditor &editor, int x, int z, int water_y, int depth)
{
	static const auto &blocks = bore_shell();
	static const std::optional<std::vector<Block>> shell =
			std::vector<Block>(blocks.begin(), blocks.end());
	const int bottom = water_y - depth - 2;
	for (int y = water_y; y >= bottom; --y) {
		if (!editor.check_for_block_absolute(x, y, z, shell))
			continue;
		const int fits = water_y - y - 3;
		return fits >= 0 ? std::optional<int>(fits) : std::nullopt;
	}
	return depth;
}

int place_underwater_dunes(WorldEditor &editor, int x, int z, int water_y, int bed_y,
		int amp, Block bed_block)
{
	if (amp <= 0)
		return 0;
	const double warp_x = value_noise_01(x + 901, z + 33, 50);
	const double warp_z = value_noise_01(x + 17, z + 811, 50);
	const int wx = x + static_cast<int>((warp_x - 0.5) * 30.0);
	const int wz = z + static_cast<int>((warp_z - 0.5) * 30.0);
	const float n_large = static_cast<float>(value_noise_01(wx + 113, wz + 257, 44));
	const float n_med = static_cast<float>(value_noise_01(wx + 31, wz + 71, 18));
	const float n_sharp = static_cast<float>(value_noise_01(wx + 7, wz + 11, 10));
	const float h_f = 0.40f * n_large + 0.30f * n_med + 0.30f * n_sharp;
	if (h_f < 0.28f)
		return 0;
	const float t = (h_f - 0.28f) / 0.72f;
	const int bump = std::clamp(
			static_cast<int>(std::floor(std::pow(t, 0.45f) * (amp + 0.99f))), 1, amp);
	for (int dy = 1; dy <= bump; ++dy) {
		const int y = bed_y + dy;
		if (y >= water_y)
			return dy - 1;
		editor.set_block_absolute(bed_block, x, y, z, std::nullopt,
				std::optional<std::vector<Block>>(std::vector<Block>{}));
	}
	return bump;
}

const std::vector<Block> &surface_vegetation()
{
	return ground_decoration::loose_plant_blocks();
}

bool has_suffix(const std::optional<std::string> &name, const char *suffix)
{
	return name && name->size() >= std::char_traits<char>::length(suffix) &&
		   name->compare(name->size() - std::char_traits<char>::length(suffix),
				   std::char_traits<char>::length(suffix), suffix) == 0;
}

bool is_trunk(const std::optional<std::string> &name)
{
	// Rust classifies these by canonical block IDs (oak_log, mangrove_stem,
	// etc.). Freeminer may resolve those IDs to Luanti Game's differently
	// named tree nodes, so include the host names used as fallbacks in
	// mapgen/earth/blocks.cpp as well.
	return has_suffix(name, "_log") || has_suffix(name, "_stem") ||
		   has_suffix(name, "_tree") || has_suffix(name, ":tree") ||
		   has_suffix(name, "jungletree");
}

bool matches_tree_palette(
		const WorldEditor &editor, int x, int y, int z, const auto &palette)
{
	const auto block = editor.get_block_absolute(x, y, z);
	if (!block || block->id() == AIR.id() || block->id() == CONTENT_IGNORE)
		return false;
	return std::any_of(palette.begin(), palette.end(), [&](const Block &candidate) {
		return candidate.id() != AIR.id() && candidate.id() != CONTENT_IGNORE &&
			   candidate.id() == block->id();
	});
}

bool is_trunk(const WorldEditor &editor, int x, int y, int z)
{
	if (is_trunk(editor.block_name_absolute(x, y, z)))
		return true;
	static const std::array<Block, 8> trunks{block_definitions::OAK_LOG,
			block_definitions::BIRCH_LOG, block_definitions::SPRUCE_LOG,
			block_definitions::DARK_OAK_LOG, block_definitions::JUNGLE_LOG,
			block_definitions::ACACIA_LOG, block_definitions::MANGROVE_LOG,
			block_definitions::CHERRY_LOG};
	return matches_tree_palette(editor, x, y, z, trunks);
}

bool is_leaves(const WorldEditor &editor, int x, int y, int z)
{
	const auto name = editor.block_name_absolute(x, y, z);
	if (has_suffix(name, "_leaves") || has_suffix(name, "jungleleaves"))
		return true;
	static const std::array<Block, 10> leaves{block_definitions::OAK_LEAVES,
			block_definitions::BIRCH_LEAVES, block_definitions::SPRUCE_LEAVES,
			block_definitions::DARK_OAK_LEAVES, block_definitions::JUNGLE_LEAVES,
			block_definitions::ACACIA_LEAVES, block_definitions::MANGROVE_LEAVES,
			block_definitions::CHERRY_LEAVES, block_definitions::AZALEA_LEAVES,
			block_definitions::FLOWERING_AZALEA_LEAVES};
	return matches_tree_palette(editor, x, y, z, leaves);
}

bool is_tree_part(const std::optional<std::string> &name)
{
	return is_trunk(name) || has_suffix(name, "_leaves") ||
		   has_suffix(name, "jungleleaves") || has_suffix(name, "_needles");
}

bool is_tree_part(const WorldEditor &editor, int x, int y, int z)
{
	if (is_trunk(editor, x, y, z) || is_leaves(editor, x, y, z) ||
			has_suffix(editor.block_name_absolute(x, y, z), "_needles"))
		return true;
	return false;
}

void clear_stranded_vegetation(WorldEditor &editor, int x, int z, int water_y)
{
	for (int y = water_y + 1; y <= water_y + 3; ++y) {
		if (!editor.get_block_absolute(x, y, z))
			continue;
		const auto &plants = y <= water_y + 2 ? surface_vegetation()
											  : ground_decoration::stacked_plant_parts();
		editor.set_block_absolute(AIR, x, y, z, &plants, nullptr);
	}
	if (is_trunk(editor, x, water_y + 1, z))
		clear_tree_from(editor, x, water_y + 1, z);
	else if (is_leaves(editor, x, water_y + 1, z))
		editor.set_block_absolute(AIR, x, water_y + 1, z, std::nullopt,
				std::optional<std::vector<Block>>(std::vector<Block>{}));
}

void place_underwater_vegetation(
		WorldEditor &editor, int x, int z, int water_y, int bed_top, int depth)
{
	// Rust parity: src/water_depth.rs::place_underwater_vegetation.
	// Block substitutions come from src/mapgen/earth/blocks.cpp Earth-game mappings.
	const double field_noise = value_noise_01(x + 53, z + 89, 30);
	const double cluster_noise = value_noise_01(x + 401, z + 17, 10);
	const double combined = field_noise * cluster_noise;

	const int kelp_pick = static_cast<int>(land_cover::coord_hash(x + 91, z + 41) % 100);
	if (depth >= 4 && field_noise > 0.78 && cluster_noise > 0.80 && kelp_pick < 25) {
		const int plant_top_full = water_y - 1;
		const int plant_bottom = bed_top + 1;
		const int avail = plant_top_full - plant_bottom;
		if (avail >= 3) {
			const int hgt_pick =
					static_cast<int>(land_cover::coord_hash(x + 211, z + 503) % 100);
			const int share = 30 + hgt_pick * 70 / 100;
			const int used = std::clamp(
					static_cast<int>(static_cast<long long>(avail) * share / 100), 3,
					avail);
			const int plant_top = plant_bottom + used;
			if (voxelibre::ocean.kelp_enabled) {
				if (voxelibre::place_kelp(editor, voxelibre::ocean, x, bed_top, z, used))
					return;
			}
			for (int y = plant_bottom; y < plant_top; ++y)
				editor.set_block_absolute(KELP_PLANT, x, y, z, std::nullopt,
						std::optional<std::vector<Block>>({AIR}));
			editor.set_block_absolute(KELP, x, plant_top, z, std::nullopt,
					std::optional<std::vector<Block>>({AIR}));
		}
		return;
	}

	if (combined <= 0.42)
		return;
	const auto dropout = land_cover::coord_hash(x + 17, z + 31) % 10;
	if (dropout >= 4)
		return;
	const int plant_y = bed_top + 1;
	if (plant_y >= water_y)
		return;

	const int pick = static_cast<int>(land_cover::coord_hash(x + 211, z + 73) % 100);
	if (pick < 50 && voxelibre::seagrass.enabled) {
		if (voxelibre::place_seagrass(editor, voxelibre::seagrass, x, bed_top, z))
			return;
	}
	if (pick < 50) {
		editor.set_block_absolute(SEAGRASS, x, plant_y, z, std::nullopt,
				std::optional<std::vector<Block>>({AIR}));
	} else if (pick < 85 && plant_y + 1 < water_y) {
		editor.set_block_absolute(TALL_SEAGRASS_BOTTOM, x, plant_y, z, std::nullopt,
				std::optional<std::vector<Block>>({AIR}));
		editor.set_block_absolute(TALL_SEAGRASS_TOP, x, plant_y + 1, z, std::nullopt,
				std::optional<std::vector<Block>>({AIR}));
	} else {
		if (voxelibre::ocean.pickle_enabled) {
			voxelibre::place_rooted(editor, voxelibre::ocean.pickle, 0,
					voxelibre::ocean.water, x, bed_top, z);
			return;
		}
		editor.set_block_absolute(SEA_PICKLE, x, plant_y, z, std::nullopt,
				std::optional<std::vector<Block>>({AIR}));
	}
}

void place_river_grass(WorldEditor &editor, int x, int z, int water_y, int bed_y)
{
	const double meadow = ground_generation::ground_noise(x, z, 12, 0x5256'0010);
	if (meadow < .72 || land_cover::coord_hash(x + 17, z + 31) % 10 >= 5)
		return;
	const int y = bed_y + 1;
	if (y + 1 < water_y && land_cover::coord_hash(x + 211, z + 73) % 100 < 35) {
		editor.set_block_absolute(TALL_SEAGRASS_BOTTOM, x, y, z, std::nullopt,
				std::optional<std::vector<Block>>({AIR}));
		editor.set_block_absolute(TALL_SEAGRASS_TOP, x, y + 1, z, std::nullopt,
				std::optional<std::vector<Block>>({AIR}));
	} else if (y < water_y) {
		if (!voxelibre::seagrass.enabled ||
				!voxelibre::place_seagrass(editor, voxelibre::seagrass, x, bed_y, z))
			editor.set_block_absolute(SEAGRASS, x, y, z, std::nullopt,
					std::optional<std::vector<Block>>({AIR}));
	}
}

}

bool at_bore(const BigWaterField &field, const RoadMaskBitmap &footprint, int x, int z)
{
	return at_bore_impl(field, footprint, x, z);
}

void clear_tree_within(WorldEditor &editor, int x, int y, int z,
		const std::function<bool(int, int)> &keep_column)
{
	constexpr std::size_t max_tree_blocks = 4096;
	std::vector<std::tuple<int, int, int>> stack{{x, y, z}};
	std::size_t cleared = 0;
	while (!stack.empty() && cleared < max_tree_blocks) {
		auto [cx, cy, cz] = stack.back();
		stack.pop_back();
		if (!keep_column(cx, cz))
			continue;
		if (!is_tree_part(editor, cx, cy, cz))
			continue;
		// Rust passes Some(&[]): an explicit empty replacement set clears
		// generated tree blocks regardless of the first-write guard.
		editor.set_block_absolute(AIR, cx, cy, cz, std::nullopt,
				std::optional<std::vector<Block>>(std::vector<Block>{}));
		++cleared;
		for (const auto &[dx, dy, dz] :
				std::array<std::tuple<int, int, int>, 6>{{{1, 0, 0}, {-1, 0, 0},
						{0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}}})
			stack.emplace_back(cx + dx, cy + dy, cz + dz);
	}
}

void clear_tree_from(WorldEditor &editor, int x, int y, int z)
{
	clear_tree_within(editor, x, y, z, [](int, int) { return true; });
}

bool is_tree_block(const std::optional<std::string> &name)
{
	return is_tree_part(name);
}

void clear_tree(WorldEditor &editor, int x, int y, int z)
{
	clear_tree_within(editor, x, y, z, [](int, int) { return true; });
}

int BigWaterField::depth_at(int x, int z) const
{
	if (const auto river = river_.depth_override(x, z))
		return *river;
	return legacy_depth_at(x, z);
}

bool BigWaterField::has_depth_at(int x, int z) const
{
	const auto lx = static_cast<long long>(x) - static_cast<long long>(min_x_);
	const auto lz = static_cast<long long>(z) - static_cast<long long>(min_z_);
	return !depth_.empty() && lx >= 0 && lz >= 0 &&
		   static_cast<std::size_t>(lx) < width_ &&
		   static_cast<std::size_t>(lz) < height_;
}

int BigWaterField::legacy_depth_at(int x, int z) const
{
	const auto lx = static_cast<long long>(x) - static_cast<long long>(min_x_);
	const auto lz = static_cast<long long>(z) - static_cast<long long>(min_z_);
	if (lx < 0 || lz < 0 || static_cast<std::size_t>(lx) >= width_ ||
			static_cast<std::size_t>(lz) >= height_)
		return 0;
	const auto idx = static_cast<std::size_t>(lz) * width_ + static_cast<std::size_t>(lx);
	return static_cast<int>(nibble_get(depth_, idx));
}

bool BigWaterField::reaches(int x, int z, int radius) const
{
	if (radius < 0)
		return false;
	if (river_.has_bounds() && x + radius >= river_.min_x() &&
			x - radius <= river_.max_x() && z + radius >= river_.min_z() &&
			z - radius <= river_.max_z())
		return true;
	if (depth_.empty() || width_ == 0 || height_ == 0)
		return false;
	const auto px = static_cast<std::int64_t>(x);
	const auto pz = static_cast<std::int64_t>(z);
	const auto r = static_cast<std::int64_t>(radius);
	const auto x0 = static_cast<std::int64_t>(min_x_);
	const auto z0 = static_cast<std::int64_t>(min_z_);
	return px + r >= x0 && pz + r >= z0 &&
		   px - r < x0 + static_cast<std::int64_t>(width_) &&
		   pz - r < z0 + static_cast<std::int64_t>(height_);
}

std::optional<int> lc_carved_bed(
		const WorldEditor &editor, const BigWaterField &field, int x, int z)
{
	if (!editor.get_ground())
		return std::nullopt;
	const int ground_y = editor.get_ground_level(x, z);
	if (!editor.is_lc_water(x, z)) {
		if (!field.is_river(x, z))
			return std::nullopt;
		const int water_y = std::min(editor.get_water_level(x, z), ground_y);
		return water_y - carve_depth(field.depth_at(x, z), water_y) - 1;
	}
	if (!field.has_depth_at(x, z))
		return std::nullopt;
	int water_y = editor.get_water_level(x, z);
	if (ground_y > water_y) {
		if (!editor.get_ground()->is_interior_water(editor.ground_point(x, z)))
			return std::nullopt;
		water_y = ground_y;
	}
	return water_y - carve_depth(field.depth_at(x, z), water_y) - 1;
}

int BigWaterField::body_max_7x7(int x, int z) const
{
	int maximum = 0;
	for (int dz = -3; dz <= 3; ++dz)
		for (int dx = -3; dx <= 3; ++dx) {
			maximum = std::max(maximum, legacy_depth_at(x + dx, z + dz));
			if (maximum >= MAX_WATER_DEPTH)
				return maximum;
		}
	return maximum;
}

int estimate_max_carve_depth(const std::vector<std::vector<std::uint8_t>> &grid,
		std::size_t world_width, std::size_t world_height)
{
	const auto height = grid.size();
	const auto width = height ? grid.front().size() : 0;
	if (!width || !height)
		return 0;
	std::vector<std::uint8_t> dt(width * height);
	bool water = false;
	for (std::size_t z = 0; z < height; ++z) {
		if (grid[z].size() != width)
			return 0;
		for (std::size_t x = 0; x < width; ++x)
			if (grid[z][x] == land_cover::LC_WATER) {
				dt[z * width + x] = DT_MAX;
				water = true;
			}
	}
	if (!water)
		return 0;
	chamfer_3_4_dt(dt, width, height);
	const auto grid_max = *std::max_element(dt.begin(), dt.end());
	const double x_ratio = double(world_width > 1 ? world_width - 1 : 1) /
						   double(std::max<std::size_t>(1, width - 1));
	const double z_ratio = double(world_height > 1 ? world_height - 1 : 1) /
						   double(std::max<std::size_t>(1, height - 1));
	const double scaled = double(grid_max) * std::max({1., x_ratio, z_ratio});
	return depth_from_dt(scaled + 2.,
			static_cast<std::uint16_t>(
					std::min(scaled, double(std::numeric_limits<std::uint16_t>::max()))));
}

std::vector<BoreCrossing> bore_crossings(
		const std::vector<std::vector<std::uint8_t>> &grid, std::size_t world_width,
		std::size_t world_height,
		const std::vector<std::pair<std::size_t, std::size_t>> &input_cells,
		const std::function<double(std::size_t, std::size_t)> &height_m)
{
	const std::size_t gh = grid.size();
	const std::size_t gw = gh ? grid.front().size() : 0;
	if (gw == 0 || gh == 0 || gw > std::numeric_limits<std::size_t>::max() / gh)
		return {};
	for (const auto &row : grid)
		if (row.size() != gw)
			return {};
	std::vector<std::pair<std::size_t, std::size_t>> cells;
	for (const auto &[x, z] : input_cells)
		if (x < gw && z < gh && grid[z][x] == land_cover::LC_WATER)
			cells.emplace_back(x, z);
	if (cells.empty())
		return {};
	const std::size_t total = gw * gh;
	std::vector<std::uint8_t> dt(total, 0);
	for (std::size_t z = 0; z < gh; ++z)
		for (std::size_t x = 0; x < gw; ++x)
			if (grid[z][x] == land_cover::LC_WATER)
				dt[z * gw + x] = DT_MAX;
	chamfer_3_4_dt(dt, gw, gh);
	const double wr = static_cast<double>(std::max<std::size_t>(
							  1, world_width > 1 ? world_width - 1 : 1)) /
					  static_cast<double>(std::max<std::size_t>(1, gw > 1 ? gw - 1 : 1));
	const double hr = static_cast<double>(std::max<std::size_t>(
							  1, world_height > 1 ? world_height - 1 : 1)) /
					  static_cast<double>(std::max<std::size_t>(1, gh > 1 ? gh - 1 : 1));
	const double ratio = std::max({wr, hr, 1.0});
	std::unordered_map<std::size_t, std::size_t> crossing_at;
	for (std::size_t k = 0; k < cells.size(); ++k)
		crossing_at[cells[k].second * gw + cells[k].first] = k;
	std::vector<double> lowest(cells.size(), std::numeric_limits<double>::infinity());
	std::vector<std::uint64_t> seen((total + 63) / 64, 0);
	for (const auto &[x, z] : cells) {
		const std::size_t start = z * gw + x;
		if (bit_get(seen, start))
			continue;
		bit_set(seen, start);
		std::vector<std::size_t> members;
		std::vector<std::size_t> frontier{start};
		double low = std::numeric_limits<double>::infinity();
		while (!frontier.empty()) {
			const auto i = frontier.back();
			frontier.pop_back();
			if (const auto found = crossing_at.find(i); found != crossing_at.end())
				members.push_back(found->second);
			const double h = height_m ? height_m(i % gw, i / gw)
									  : std::numeric_limits<double>::quiet_NaN();
			if (std::isfinite(h))
				low = std::min(low, h);
			const std::size_t px = i % gw, pz = i / gw;
			const auto visit = [&](std::size_t n) {
				if (dt[n] != 0 && !bit_get(seen, n)) {
					bit_set(seen, n);
					frontier.push_back(n);
				}
			};
			if (px > 0)
				visit(i - 1);
			if (px + 1 < gw)
				visit(i + 1);
			if (pz > 0)
				visit(i - gw);
			if (pz + 1 < gh)
				visit(i + gw);
		}
		for (const auto k : members)
			lowest[k] = low;
	}
	water_detail::CarveDepth carve;
	{
		std::shared_lock lock(crossing_carve_mutex);
		carve = crossing_carve;
	}
	std::vector<BoreCrossing> result;
	result.reserve(cells.size());
	for (std::size_t k = 0; k < cells.size(); ++k) {
		const auto [x, z] = cells[k];
		std::uint8_t near_ = 0;
		for (std::size_t j = z > 0 ? z - 1 : 0; j <= std::min(z + 1, gh - 1); ++j)
			for (std::size_t i = x > 0 ? x - 1 : 0; i <= std::min(x + 1, gw - 1); ++i)
				near_ = std::max(near_, dt[j * gw + i]);
		const double dt_eff = static_cast<double>(near_) * ratio + 2.0;
		int depth = 0;
		for (const std::uint16_t tier : {std::uint16_t{0}, std::uint16_t{21},
					 std::uint16_t{45}, std::uint16_t{75}, OPEN_WATER_UNITS})
			depth = std::max(depth, depth_from_dt(dt_eff, tier));
		depth = carve.crossing(depth);
		result.push_back({depth, lowest[k]});
	}
	return result;
}

BigWaterField compute_big_water_field(WorldEditor &editor, const XZBBox &xzbbox)
{
	return compute_big_water_field(editor, xzbbox, WaterDetail::Default, 1.0);
}

BigWaterField compute_big_water_field(
		WorldEditor &editor, const XZBBox &xzbbox, WaterDetail detail, double scale)
{
	// Rust parity: src/water_depth.rs::compute_big_water_field.
	// Uses Ground::lc_water_block_bounds when the C++ adapter has a land-cover grid.
	const int min_x = xzbbox.min_x();
	const int max_x = xzbbox.max_x();
	const int min_z = xzbbox.min_z();
	const int max_z = xzbbox.max_z();

	bool any_water = false;
	int wmin_x = max_x;
	int wmax_x = min_x;
	int wmin_z = max_z;
	int wmax_z = min_z;
	if (editor.get_ground() && editor.get_ground()->has_land_cover()) {
		if (const auto bounds = editor.get_ground()->lc_water_block_bounds()) {
			const auto [lx, lz, hx, hz] = *bounds;
			wmin_x = std::clamp(min_x + lx, min_x, max_x);
			wmin_z = std::clamp(min_z + lz, min_z, max_z);
			wmax_x = std::clamp(min_x + hx, min_x, max_x);
			wmax_z = std::clamp(min_z + hz, min_z, max_z);
			any_water = wmin_x <= wmax_x && wmin_z <= wmax_z;
		}
	} else {
		// Rust requires both land-cover and elevation-backed Ground data for
		// the bounded depth field; without it the caller falls back to flat
		// water rather than scanning the entire world.
		return {};
	}
	if (!any_water)
		return {};

	const int smin_x = std::max(wmin_x - 1, min_x);
	const int smax_x = std::min(wmax_x + 1, max_x);
	const int smin_z = std::max(wmin_z - 1, min_z);
	const int smax_z = std::min(wmax_z + 1, max_z);
	const auto sw = static_cast<std::size_t>(smax_x - smin_x + 1);
	const auto sh = static_cast<std::size_t>(smax_z - smin_z + 1);
	if (sw == 0 || sh == 0 || sw > std::numeric_limits<std::size_t>::max() / sh) {
		std::cerr
				<< "Warning: water area too large for depth carving; rendering flat water\n";
		return {};
	}
	const auto total = sw * sh;
	if (total > MAX_WATER_FIELD_CELLS) {
		std::cerr
				<< "Warning: water area too large for depth carving; rendering flat water\n";
		return {};
	}
	const auto rim = editor.get_ground() ? editor.get_ground()->water_rim : nullptr;
	const bool rim_fits = rim && rim->fits(static_cast<std::size_t>(max_x - min_x + 1),
										 static_cast<std::size_t>(max_z - min_z + 1));

	std::vector<std::uint8_t> dt(total, 0);
	for (int z = smin_z; z <= smax_z; ++z) {
		const auto row = static_cast<std::size_t>(z - smin_z) * sw;
		for (int x = smin_x; x <= smax_x; ++x) {
			if (editor.is_lc_water(x, z)) {
				const auto rim_cell =
						rim_fits ? rim->at(x - min_x, z - min_z) : std::nullopt;
				dt[row + static_cast<std::size_t>(x - smin_x)] =
						rim_cell ? rim_cell->first : DT_MAX;
			}
		}
	}
	chamfer_3_4_dt(dt, sw, sh);

	BigWaterField out;
	out.deeper_than_crust_ = detail != WaterDetail::Default;
	out.depth_.assign((total + 1) / 2, 0);
	out.width_ = sw;
	out.height_ = sh;
	out.min_x_ = smin_x;
	out.min_z_ = smin_z;

	std::vector<std::uint64_t> visited((total + 63) / 64, 0);
	std::vector<std::uint64_t> baked((total + 63) / 64, 0);
	std::vector<std::uint32_t> cur, next;
	const auto neighbors = [&](std::size_t idx, const auto &visit) {
		const auto i = idx % sw, j = idx / sw;
		if (i > 0)
			visit(idx - 1);
		if (i + 1 < sw)
			visit(idx + 1);
		if (j > 0)
			visit(idx - sw);
		if (j + 1 < sh)
			visit(idx + sw);
	};
	for (std::size_t start = 0; start < total; ++start) {
		if (dt[start] == 0 || bit_get(visited, start))
			continue;
		cur.clear();
		cur.push_back(static_cast<std::uint32_t>(start));
		bit_set(visited, start);
		std::uint8_t comp_max = 0;
		while (!cur.empty()) {
			next.clear();
			for (auto c : cur) {
				const auto idx = static_cast<std::size_t>(c);
				comp_max = std::max(comp_max, dt[idx]);
				if (rim_fits) {
					const int x = smin_x + static_cast<int>(idx % sw);
					const int z = smin_z + static_cast<int>(idx / sw);
					if (const auto rim_cell = rim->at(x - min_x, z - min_z))
						comp_max = std::max(comp_max, rim_cell->second);
				}
				neighbors(idx, [&](std::size_t n) {
					if (dt[n] != 0 && !bit_get(visited, n)) {
						bit_set(visited, n);
						next.push_back(static_cast<std::uint32_t>(n));
					}
				});
			}
			cur.swap(next);
		}
		const auto cm = static_cast<std::uint16_t>(comp_max);
		bit_set(baked, start);
		cur.push_back(static_cast<std::uint32_t>(start));
		while (!cur.empty()) {
			next.clear();
			for (auto c : cur) {
				const auto idx = static_cast<std::size_t>(c);
				const int x = smin_x + static_cast<int>(idx % sw);
				const int z = smin_z + static_cast<int>(idx / sw);
				const int depth = ocean_depth_for_cell(
						x, z, static_cast<std::uint16_t>(dt[idx]), cm, detail, scale);
				nibble_set(out.depth_, idx, static_cast<std::uint8_t>(depth));
				neighbors(idx, [&](std::size_t n) {
					if (dt[n] != 0 && !bit_get(baked, n)) {
						bit_set(baked, n);
						next.push_back(static_cast<std::uint32_t>(n));
					}
				});
			}
			cur.swap(next);
		}
		for (auto *frontier : {&cur, &next}) {
			if (frontier->capacity() > FRONTIER_KEEP) {
				std::vector<std::uint32_t> compact;
				compact.reserve(FRONTIER_KEEP);
				frontier->swap(compact);
			}
		}
	}

	return out;
}

std::pair<Block, Block> shallow_bed(const WorldEditor &editor, int x, int z)
{
	// Match Rust's block-space reach, including its scale conversion for
	// non-unit worlds. A fixed sampling lattice changes the beach band width.
	if (editor.near_beach(x, z, std::max(4.0 * editor.scale(), 1.0)))
		return {SAND, SANDSTONE};
	const double n = ground_generation::value_noise_01(x + 211, z + 37, 6);
	if (n < 0.35)
		return {GRAVEL, DIRT};
	if (n < 0.6)
		return land_cover::coord_hash(x, z) % 3 == 0 ? std::pair{COARSE_DIRT, DIRT}
													 : std::pair{DIRT, DIRT};
	if (n < 0.82)
		return {CLAY, DIRT};
	return {SAND, DIRT};
}

void carve_water_column(WorldEditor &editor, int x, int z, int water_y, int depth,
		const RoadMaskBitmap &road_mask, const BigWaterField &bwf)
{
	assert(depth <= MAX_WATER_DEPTH && "water carve depth exceeds the max tier");
	depth = std::clamp(depth, 0, MAX_WATER_DEPTH);
	depth = std::min(depth, std::max(0, water_y - world_editor::min_y() - 2));
	// OSM waterways can be absent from ESA land cover. Give those mapped cells a
	// shallow bed, with a deeper center when the mapped water extends past a shelf.
	const bool missed =
			depth == 0 && !editor.is_lc_water(x, z) && editor.is_mapped_water(x, z);
	if (missed)
		depth = std::min(mapped_depth(editor, x, z),
				std::max(0, water_y - world_editor::min_y() - 2));
	if (depth > 0 && bwf.deeper_than_crust() &&
			editor.water_stands_over_neighbour(x, z, water_y))
		depth = 0;
	// Bridge piers are registered by the bridge pass before water carving.  Rust
	// keeps the pier material all the way to the bed instead of replacing it
	// with a water column.
	if (const auto pier = editor.support_column(x, z)) {
		for (int dy = 0; dy <= depth; ++dy)
			editor.set_block_absolute(*pier, x, water_y - dy, z, std::nullopt,
					std::optional<std::vector<Block>>(std::vector<Block>{}));
		const int bed_y = water_y - depth - 1;
		const int fill_from = std::max(bed_y - 12, world_editor::min_y() + 1);
		if (fill_from <= bed_y)
			editor.fill_column_absolute(STONE, x, z, fill_from, bed_y, true);
		return;
	}

	for (int dy = 0; dy <= depth; ++dy)
		editor.set_block_absolute(WATER, x, water_y - dy, z, std::nullopt,
				std::optional<std::vector<Block>>(std::vector<Block>{}));
	clear_stranded_vegetation(editor, x, z, water_y);

	const int bed_y = water_y - depth - 1;
	const bool is_river = bwf.is_river(x, z);
	const bool near_bridge = depth >= 2 && (missed || bridge_adjacent(road_mask, x, z));

	Block top_block = SAND;
	Block under_block = SANDSTONE;
	if (is_river) {
		const bool sandy = depth <= 1 &&
						   editor.near_beach(x, z, std::max(4.0 * editor.scale(), 1.0));
		std::tie(top_block, under_block) = river_bed::bed_blocks(x, z, depth, sandy);
	} else if (depth <= 1) {
		std::tie(top_block, under_block) = shallow_bed(editor, x, z);
	} else if (depth >= 2 && near_bridge) {
		top_block = (value_noise_01(x, z, 6) < 0.4 && depth <= 3) ? SAND : GRAVEL;
		under_block = STONE;
	} else if (depth >= 2) {
		// Rust limits the noise-patched bed palette to depths 2..=6; deeper
		// columns use a stable gravel cap instead of repeating shoreline tiers.
		if (depth > 6) {
			top_block = GRAVEL;
			under_block = STONE;
		} else {
			const double jn = value_noise_01(x + 7, z + 13, 22);
			const int jitter = jn < .34 ? -1 : jn > .66 ? 1 : 0;
			const int d = std::max(1, depth + jitter);
			const double warp_x = value_noise_01(x + 901, z + 33, 52);
			const double warp_z = value_noise_01(x + 17, z + 811, 52);
			const int wx = x + static_cast<int>((warp_x - 0.5) * 28.0);
			const int wz = z + static_cast<int>((warp_z - 0.5) * 28.0);
			auto vn = [&](int dx, int dz, int scale) {
				return value_noise_01(wx + dx, wz + dz, scale);
			};
			if (d <= 1)
				top_block = shallow_bed(editor, x, z).first;
			else if (d == 2)
				top_block = vn(53, 97, 56) > 0.50 ? SAND : GRAVEL;
			else if (d >= 5 && vn(727, 911, 8) > 0.96)
				top_block = SOUL_SAND;
			else if (vn(73, 109, 64) > 0.74)
				top_block = CLAY;
			else if (vn(53, 97, 56) > 0.81)
				top_block = SAND;
			else if (vn(211, 41, 44) > 0.88)
				top_block = DIRT;
			else if (vn(311, 17, 50) > 0.90)
				top_block = COARSE_DIRT;
			else
				top_block = GRAVEL;
			under_block = STONE;
		}
	}

	if (bed_y > world_editor::min_y())
		editor.set_block_absolute(top_block, x, bed_y, z, std::nullopt,
				std::optional<std::vector<Block>>(std::vector<Block>{}));
	if (bed_y - 1 > world_editor::min_y())
		editor.set_block_absolute(under_block, x, bed_y - 1, z, std::nullopt,
				std::optional<std::vector<Block>>(std::vector<Block>{}));

	const int fill_to = std::max(bed_y - 2, world_editor::min_y() + 1);
	const int fill_from = std::max(bed_y - 12, world_editor::min_y() + 1);
	if (fill_from <= fill_to)
		editor.fill_column_absolute(STONE, x, z, fill_from, fill_to, true);

	const int bump = depth >= 2 && !near_bridge && !is_river
							 ? place_underwater_dunes(editor, x, z, water_y, bed_y,
									   dune_amp(bwf.body_max_7x7(x, z), depth), top_block)
							 : 0;
	if (is_river && depth >= 2 && !near_bridge)
		place_river_grass(editor, x, z, water_y, bed_y);
	else if (depth >= 3 && !near_bridge)
		place_underwater_vegetation(editor, x, z, water_y, bed_y + bump, depth);
}

void pierce_support_columns(WorldEditor &editor)
{
	const std::vector<Block> water{WATER};
	for (const auto &[x, z, material] : editor.support_column_entries()) {
		const int ground = editor.get_ground_level(x, z);
		const int low = std::max(world_editor::min_y(), ground - MAX_WATER_DEPTH - 1);
		const int high = ground + PIERCE_REACH;
		std::optional<int> foot;
		for (int y = high; y >= low; --y) {
			const auto above = editor.get_block_absolute(x, y + 1, z);
			if (editor.check_for_block_absolute(x, y, z, water, std::nullopt) && above &&
					*above != AIR && *above != WATER) {
				foot = y;
				break;
			}
		}
		if (!foot)
			continue;
		for (int y = *foot; y > world_editor::min_y(); --y) {
			if (!editor.check_for_block_absolute(x, y, z, water, std::nullopt))
				break;
			editor.set_block_absolute(material, x, y, z, std::nullopt,
					std::optional<std::vector<Block>>(water));
		}
	}
}

void carve_lc_water_pass(
		WorldEditor &editor, const BigWaterField &bwf, const RoadMaskBitmap &road_mask)
{
	const RoadMaskBitmap empty;
	carve_lc_water_pass(editor, bwf, road_mask, empty);
}

void carve_lc_water_pass(WorldEditor &editor, const BigWaterField &bwf,
		const RoadMaskBitmap &road_mask, const RoadMaskBitmap &tunnel_footprint)
{
	carve_lc_water_pass(editor, bwf, road_mask, tunnel_footprint, nullptr);
}

void carve_lc_water_pass(WorldEditor &editor, const BigWaterField &bwf,
		const RoadMaskBitmap &road_mask, const RoadMaskBitmap &tunnel_footprint,
		const bridges::BridgeSurfaceMap *bridge_surface)
{
	carve_lc_water_region(editor, bwf, road_mask, tunnel_footprint, bwf.min_x(),
			bwf.max_x(), bwf.min_z(), bwf.max_z(), bridge_surface);
}

void carve_lc_water_region(WorldEditor &editor, const BigWaterField &bwf,
		const RoadMaskBitmap &road_mask, const RoadMaskBitmap &tunnel_footprint,
		int min_x, int max_x, int min_z, int max_z)

{
	carve_lc_water_region(editor, bwf, road_mask, tunnel_footprint, min_x, max_x, min_z,
			max_z, nullptr);
}

void carve_lc_water_region(WorldEditor &editor, const BigWaterField &bwf,
		const RoadMaskBitmap &road_mask, const RoadMaskBitmap &tunnel_footprint,
		int min_x, int max_x, int min_z, int max_z,
		const bridges::BridgeSurfaceMap *bridge_surface)
{
	if (bwf.empty())
		return;
	const int x0 = std::max(min_x, bwf.min_x()), x1 = std::min(max_x, bwf.max_x());
	const int z0 = std::max(min_z, bwf.min_z()), z1 = std::min(max_z, bwf.max_z());
	if (x0 > x1 || z0 > z1)
		return;
	for (int z = z0; z <= z1; ++z)
		for (int x = x0; x <= x1; ++x) {
			if (editor.in_fountain(x, z))
				continue;
			const bool lc_water = editor.is_lc_water(x, z);
			const bool river = bwf.is_river(x, z);
			if (!lc_water && !river)
				continue;
			int water_y = editor.get_water_level(x, z);
			if (river && !lc_water && editor.get_ground()) {
				const int ground_y = editor.get_ground_level(x, z);
				const int floor = std::min(
						editor.get_ground()->water_level(editor.ground_point(x, z)),
						ground_y);
				bool found = false;
				for (int y = ground_y + 20; y >= floor; --y) {
					if (editor.get_block_absolute(x, y, z) == WATER) {
						water_y = y;
						found = true;
						break;
					}
				}
				if (!found)
					continue;
			}
			if (editor.get_ground_level(x, z) > water_y) {
				if (!editor.get_ground() || !editor.get_ground()->is_interior_water(
													editor.ground_point(x, z)))
					continue;
				water_y = editor.get_ground_level(x, z);
			}
			if (road_mask.contains(x, z) &&
					(!bridge_surface || !bridge_surface->deck_clears(x, z, water_y) ||
							bridge_surface->over_grade_way(x, z)))
				continue;
			int depth = carve_depth(bwf.depth_at(x, z), water_y);
			if (at_bore(bwf, tunnel_footprint, x, z)) {
				const auto fits = depth_over_bore(editor, x, z, water_y, depth);
				if (!fits)
					continue;
				depth = *fits;
			}
			carve_water_column(editor, x, z, water_y, depth, road_mask, bwf);
		}

	// Match Rust's `deepen_shallow_rivers`: closed river ways can be rasterized
	// as a one-block sheet over otherwise dry land, so they are not visited by
	// the land-cover-water loop above. Once the regular carve has completed,
	// find those existing water columns and deepen them to the river field.
	// This also handles columns over completed bores, while retaining the bore
	// shell and any raised bridge deck.
	if (!editor.get_ground() || !bwf.has_river())
		return;
	constexpr int SURFACE_REACH = 20;
	const std::vector<Block> water{WATER};
	for (int z = min_z; z <= max_z; ++z) {
		for (int x = min_x; x <= max_x; ++x) {
			if (editor.in_fountain(x, z) || !bwf.is_river(x, z) ||
					editor.is_lc_water(x, z))
				continue;
			const auto point = editor.ground_point(x, z);
			const int ground_y = editor.get_ground_level(x, z);
			const int lowest =
					std::min(editor.get_ground()->water_level(point), ground_y);
			int water_y = ground_y + SURFACE_REACH;
			for (; water_y >= lowest; --water_y) {
				if (editor.check_for_block_absolute(x, water_y, z, water, std::nullopt))
					break;
			}
			if (water_y < lowest)
				continue;
			if (road_mask.contains(x, z) &&
					(!bridge_surface || !bridge_surface->deck_clears(x, z, water_y) ||
							bridge_surface->over_grade_way(x, z)))
				continue;

			const int depth = carve_depth(bwf.depth_at(x, z), water_y);
			if (at_bore(bwf, tunnel_footprint, x, z)) {
				const auto fits = depth_over_bore(editor, x, z, water_y, depth);
				if (fits)
					carve_water_column(editor, x, z, water_y, *fits, road_mask, bwf);
				continue;
			}
			// If an earlier pass already dug the bed, keep its subsequent fill;
			// only untouched one-block sheets need this post-pass.
			if (!editor.check_for_block_absolute(x, water_y - 1, z, water, std::nullopt))
				carve_water_column(editor, x, z, water_y, depth, road_mask, bwf);
		}
	}
}

}
