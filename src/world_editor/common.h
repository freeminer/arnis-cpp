#pragma once
#include "../block_definitions.h"
#include "../../../arnis_block.h"
#include "floor_state.h"
#include <nlohmann/json.hpp>
#include <array>
#include <atomic>
#include <cstdint>
#include <exception>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>
#include <unordered_map>
#include <optional>
#include <functional>
#include <iterator>
#include <limits>
#include <tuple>
#include <thread>
#include <type_traits>
#include <unordered_set>
#include <utility>
namespace arnis::world_editor
{
// Forward declarations
// fm: This header is also included directly by storage unit tests.
struct GenerationBounds;
class BlockStorage;
inline std::size_t non_air_count(const BlockStorage &storage);
// ===
GenerationBounds clipped_tile_bounds(
		const GenerationBounds &b, int tile_x, int tile_z, int tile_size);
GenerationBounds halo_tile_bounds(
		const GenerationBounds &b, int tile_x, int tile_z, int tile_size, int halo);
inline constexpr int MAX_BLOCK_ID = 512, SECTION_VOLUME = 4096;
struct WorldMetadata
{
	int min_mc_x = 0, max_mc_x = 0, min_mc_z = 0, max_mc_z = 0;
	double min_geo_lat = 0, max_geo_lat = 0, min_geo_lon = 0, max_geo_lon = 0;
	std::string projection = "local";
	double scale = 1.0;
};
struct GenerationBounds
{
	int min_x = 0, min_y = world_editor::min_y(), min_z = 0, max_x = 0,
		max_y = world_editor::world_max_y(), max_z = 0;
	bool contains(int x, int y, int z) const
	{
		return x >= min_x && x <= max_x && y >= min_y && y <= max_y && z >= min_z &&
			   z <= max_z;
	}
};
inline bool valid_metadata(const WorldMetadata &m)
{
	return m.min_mc_x <= m.max_mc_x && m.min_mc_z <= m.max_mc_z &&
		   m.min_geo_lat <= m.max_geo_lat && m.min_geo_lon <= m.max_geo_lon &&
		   m.scale > 0.0;
}
inline bool intersects(const GenerationBounds &a, const GenerationBounds &b)
{
	return a.max_x >= b.min_x && a.min_x <= b.max_x && a.max_y >= b.min_y &&
		   a.min_y <= b.max_y && a.max_z >= b.min_z && a.min_z <= b.max_z;
}
inline GenerationBounds clamp_bounds(GenerationBounds b)
{
	b.min_y = std::clamp(b.min_y, min_y(), world_max_y());
	b.max_y = std::clamp(b.max_y, min_y(), world_max_y());
	return b;
}
inline WorldMetadata merge_metadata(const WorldMetadata &a, const WorldMetadata &b)
{
	WorldMetadata m = a;
	m.min_mc_x = std::min(a.min_mc_x, b.min_mc_x);
	m.max_mc_x = std::max(a.max_mc_x, b.max_mc_x);
	m.min_mc_z = std::min(a.min_mc_z, b.min_mc_z);
	m.max_mc_z = std::max(a.max_mc_z, b.max_mc_z);
	m.min_geo_lat = std::min(a.min_geo_lat, b.min_geo_lat);
	m.max_geo_lat = std::max(a.max_geo_lat, b.max_geo_lat);
	m.min_geo_lon = std::min(a.min_geo_lon, b.min_geo_lon);
	m.max_geo_lon = std::max(a.max_geo_lon, b.max_geo_lon);
	return m;
}
inline GenerationBounds tile_bounds(int tile_x, int tile_z, int tile_size,
		int min_y_value = world_editor::min_y(), int max_y = world_editor::world_max_y())
{
	return clamp_bounds({tile_x * tile_size, min_y_value, tile_z * tile_size,
			(tile_x + 1) * tile_size - 1, max_y, (tile_z + 1) * tile_size - 1});
}
inline GenerationBounds expand_bounds(GenerationBounds b, int halo)
{
	b.min_x -= halo;
	b.min_z -= halo;
	b.max_x += halo;
	b.max_z += halo;
	return b;
}
inline bool compatible_metadata(const WorldMetadata &a, const WorldMetadata &b)
{
	return a.projection == b.projection && std::abs(a.scale - b.scale) <= 1e-12;
}
inline WorldMetadata normalize_metadata(WorldMetadata m)
{
	if (m.projection.empty())
		m.projection = "local";
	if (m.scale <= 0.0)
		m.scale = 1.0;
	if (m.min_mc_x > m.max_mc_x)
		std::swap(m.min_mc_x, m.max_mc_x);
	if (m.min_mc_z > m.max_mc_z)
		std::swap(m.min_mc_z, m.max_mc_z);
	if (m.min_geo_lat > m.max_geo_lat)
		std::swap(m.min_geo_lat, m.max_geo_lat);
	if (m.min_geo_lon > m.max_geo_lon)
		std::swap(m.min_geo_lon, m.max_geo_lon);
	return m;
}
inline std::uint64_t bounds_volume(const GenerationBounds &b)
{
	if (!b.contains(b.min_x, b.min_y, b.min_z))
		return 0;
	return std::uint64_t(b.max_x - b.min_x + 1) * std::uint64_t(b.max_y - b.min_y + 1) *
		   std::uint64_t(b.max_z - b.min_z + 1);
}
inline std::pair<int, int> tile_grid_size(const GenerationBounds &b, int tile_size)
{
	if (tile_size <= 0)
		return {0, 0};
	return {(b.max_x - b.min_x + tile_size) / tile_size,
			(b.max_z - b.min_z + tile_size) / tile_size};
}
inline int floor_div(int value, int divisor)
{
	if (divisor <= 0)
		return 0;
	int q = value / divisor, r = value % divisor;
	return r < 0 ? q - 1 : q;
}
inline std::pair<int, int> tile_index_for(
		int x, int z, int origin_x, int origin_z, int tile_size)
{
	if (tile_size <= 0)
		return {0, 0};
	return {floor_div(x - origin_x, tile_size), floor_div(z - origin_z, tile_size)};
}
inline std::pair<int, int> tile_origin(
		int tile_x, int tile_z, int origin_x, int origin_z, int tile_size)
{
	return {origin_x + tile_x * tile_size, origin_z + tile_z * tile_size};
}
inline std::vector<std::pair<int, int>> enumerate_tiles(
		const GenerationBounds &b, int tile_size)
{
	std::vector<std::pair<int, int>> out;
	auto [nx, nz] = tile_grid_size(b, tile_size);
	for (int z = 0; z < nz; ++z)
		for (int x = 0; x < nx; ++x)
			out.emplace_back(x, z);
	return out;
}
inline std::vector<std::pair<int, int>> enumerate_tiles_world(
		const GenerationBounds &b, int tile_size)
{
	std::vector<std::pair<int, int>> out;
	if (tile_size <= 0)
		return out;
	int x0 = floor_div(b.min_x, tile_size), x1 = floor_div(b.max_x, tile_size),
		z0 = floor_div(b.min_z, tile_size), z1 = floor_div(b.max_z, tile_size);
	for (int z = z0; z <= z1; ++z)
		for (int x = x0; x <= x1; ++x)
			out.emplace_back(x, z);
	return out;
}
inline std::pair<int, int> tile_region(int tile_x, int tile_z, int tile_size)
{
	if (tile_size <= 0)
		return {0, 0};
	return {floor_div(tile_x * tile_size, 512), floor_div(tile_z * tile_size, 512)};
}
inline bool tile_authoritative(int x, int z, const GenerationBounds &b, int tile_size)
{
	return x >= b.min_x && x <= b.max_x && z >= b.min_z && z <= b.max_z;
}
inline std::vector<std::pair<int, int>> tiles_in_region(
		int rx, int rz, const GenerationBounds &b, int tile_size)
{
	std::vector<std::pair<int, int>> out;
	if (tile_size <= 0)
		return out;
	for (auto t : enumerate_tiles_world(b, tile_size))
		if (tile_region(t.first, t.second, tile_size) == std::pair<int, int>{rx, rz})
			out.push_back(t);
	return out;
}
inline bool tile_fully_authoritative(
		int tx, int tz, const GenerationBounds &b, int tile_size)
{
	auto t = clipped_tile_bounds(b, tx, tz, tile_size);
	return t.min_x == tx * tile_size && t.max_x == (tx + 1) * tile_size - 1 &&
		   t.min_z == tz * tile_size && t.max_z == (tz + 1) * tile_size - 1;
}
enum class TileOwnership
{
	Outside,
	Partial,
	Full
};
struct TilePlan
{
	int x = 0, z = 0;
	GenerationBounds bounds{};
	TileOwnership ownership = TileOwnership::Outside;
};
struct TileCompletion
{
	int x = 0, z = 0;
	bool complete = false;
	std::size_t blocks = 0;
};
inline TileOwnership classify_tile(
		int tx, int tz, const GenerationBounds &b, int tile_size)
{
	auto raw = tile_bounds(tx, tz, tile_size, b.min_y, b.max_y);
	if (!intersects(raw, b))
		return TileOwnership::Outside;
	return tile_fully_authoritative(tx, tz, b, tile_size) ? TileOwnership::Full
														  : TileOwnership::Partial;
}
inline std::vector<std::pair<int, int>> tiles_for_merge(
		const GenerationBounds &b, int tile_size, bool include_partial = true)
{
	std::vector<std::pair<int, int>> out;
	for (auto t : enumerate_tiles_world(b, tile_size)) {
		auto k = classify_tile(t.first, t.second, b, tile_size);
		if (k == TileOwnership::Full || (include_partial && k == TileOwnership::Partial))
			out.push_back(t);
	}
	return out;
}
inline std::vector<TilePlan> build_tile_plan(
		const GenerationBounds &b, int tile_size, int halo = 0)
{
	std::vector<TilePlan> out;
	for (auto [x, z] : enumerate_tiles_world(b, tile_size)) {
		auto own = classify_tile(x, z, b, tile_size);
		if (own == TileOwnership::Outside)
			continue;
		out.push_back({x, z, halo_tile_bounds(b, x, z, tile_size, halo), own});
	}
	return out;
}
inline std::vector<TilePlan> filter_tile_plan(
		const std::vector<TilePlan> &plan, TileOwnership ownership)
{
	std::vector<TilePlan> out;
	for (const auto &t : plan)
		if (t.ownership == ownership)
			out.push_back(t);
	return out;
}
inline std::uint64_t tile_plan_volume(const std::vector<TilePlan> &plan)
{
	std::uint64_t n = 0;
	for (const auto &t : plan)
		n += bounds_volume(t.bounds);
	return n;
}
inline void sort_tile_plan(std::vector<TilePlan> &plan)
{
	std::sort(plan.begin(), plan.end(), [](const TilePlan &a, const TilePlan &b) {
		return a.z == b.z ? a.x < b.x : a.z < b.z;
	});
}
inline std::vector<TilePlan> tiles_plan_for_region(
		const std::vector<TilePlan> &plan, int rx, int rz, int tile_size)
{
	std::vector<TilePlan> out;
	for (const auto &t : plan)
		if (tile_region(t.x, t.z, tile_size) == std::pair<int, int>{rx, rz})
			out.push_back(t);
	return out;
}
inline void deduplicate_tile_plan(std::vector<TilePlan> &plan)
{
	std::sort(plan.begin(), plan.end(), [](const TilePlan &a, const TilePlan &b) {
		return a.z == b.z ? a.x < b.x : a.z < b.z;
	});
	plan.erase(std::unique(plan.begin(), plan.end(),
					   [](const TilePlan &a, const TilePlan &b) {
						   return a.x == b.x && a.z == b.z;
					   }),
			plan.end());
}
inline bool validate_tile_plan(
		const std::vector<TilePlan> &plan, const GenerationBounds &b, int tile_size)
{
	for (const auto &t : plan) {
		if (t.ownership == TileOwnership::Outside)
			return false;
		if (classify_tile(t.x, t.z, b, tile_size) != t.ownership)
			return false;
	}
	return true;
}
inline std::uint64_t tile_plan_hash(const std::vector<TilePlan> &plan)
{
	std::uint64_t h = 1469598103934665603ULL;
	for (const auto &t : plan) {
		h ^= static_cast<std::uint32_t>(t.x);
		h *= 1099511628211ULL;
		h ^= static_cast<std::uint32_t>(t.z);
		h *= 1099511628211ULL;
		h ^= static_cast<std::uint8_t>(t.ownership);
		h *= 1099511628211ULL;
		h ^= bounds_volume(t.bounds);
		h *= 1099511628211ULL;
	}
	return h;
}
inline std::vector<TilePlan> changed_tile_plan(
		const std::vector<TilePlan> &old_plan, const std::vector<TilePlan> &new_plan)
{
	std::vector<TilePlan> out;
	for (const auto &n : new_plan) {
		auto it = std::find_if(old_plan.begin(), old_plan.end(),
				[&](const TilePlan &o) { return o.x == n.x && o.z == n.z; });
		if (it == old_plan.end() || it->ownership != n.ownership ||
				it->bounds.min_x != n.bounds.min_x ||
				it->bounds.max_x != n.bounds.max_x ||
				it->bounds.min_z != n.bounds.min_z || it->bounds.max_z != n.bounds.max_z)
			out.push_back(n);
	}
	return out;
}
inline std::vector<std::pair<int, int>> removed_tiles(
		const std::vector<TilePlan> &old_plan, const std::vector<TilePlan> &new_plan)
{
	std::vector<std::pair<int, int>> out;
	for (const auto &o : old_plan)
		if (std::none_of(new_plan.begin(), new_plan.end(),
					[&](const TilePlan &n) { return n.x == o.x && n.z == o.z; }))
			out.emplace_back(o.x, o.z);
	return out;
}
inline void reconcile_tile_plan(
		std::vector<TilePlan> &current, const std::vector<TilePlan> &next)
{
	current = next;
	deduplicate_tile_plan(current);
	sort_tile_plan(current);
}
inline GenerationBounds clipped_tile_bounds(
		const GenerationBounds &b, int tile_x, int tile_z, int tile_size)
{
	GenerationBounds t = tile_bounds(tile_x, tile_z, tile_size, b.min_y, b.max_y);
	t.min_x = std::max(t.min_x, b.min_x);
	t.max_x = std::min(t.max_x, b.max_x);
	t.min_z = std::max(t.min_z, b.min_z);
	t.max_z = std::min(t.max_z, b.max_z);
	return t;
}
inline GenerationBounds halo_tile_bounds(
		const GenerationBounds &b, int tile_x, int tile_z, int tile_size, int halo)
{
	return expand_bounds(clipped_tile_bounds(b, tile_x, tile_z, tile_size), halo);
}
inline bool tile_owns(
		int x, int z, const GenerationBounds &b, int tile_x, int tile_z, int tile_size)
{
	return clipped_tile_bounds(b, tile_x, tile_z, tile_size).contains(x, b.min_y, z);
}
class BlockStorage
{
	enum class Mode
	{
		Uniform,
		Dense,
		Paletted,
		Direct
	};
	static constexpr std::size_t MAX_PALETTE_SIZE = 256;
	Mode mode_ = Mode::Uniform;
	Block uniform_block_{};
	std::vector<std::uint8_t> dense_;
	std::vector<std::uint8_t> indices_;
	std::vector<std::uint16_t> palette_;
	std::vector<std::uint16_t> direct_;
	std::unordered_map<std::uint16_t, std::uint8_t> reverse_;
	struct RecentSlot
	{
		std::uint16_t id = 0;
		std::uint8_t slot = 0;
	};
	static constexpr std::size_t RECENT_LOOKUPS = 4;
	std::array<RecentSlot, RECENT_LOOKUPS> recent_{};
	std::size_t recent_len_ = 0;
	static constexpr std::size_t REVERSE_LOOKUP_THRESHOLD = 32;

	static bool fits_dense(Block b) { return b.id() <= UINT8_MAX; }
	void clear_recent() { recent_len_ = 0; }
	void touch_recent(std::uint16_t id, std::uint8_t slot)
	{
		const auto len = recent_len_;
		for (std::size_t i = 0; i < len; ++i)
			if (recent_[i].id == id && recent_[i].slot == slot) {
				for (std::size_t j = i; j > 0; --j)
					recent_[j] = recent_[j - 1];
				recent_[0] = {id, slot};
				return;
			}
		const auto capped = std::min(len, RECENT_LOOKUPS - 1);
		for (std::size_t i = capped; i > 0; --i)
			recent_[i] = recent_[i - 1];
		recent_[0] = {id, slot};
		if (len < RECENT_LOOKUPS)
			++recent_len_;
	}
	void seed_recent()
	{
		clear_recent();
		if (!palette_.empty())
			touch_recent(palette_.front(), 0);
	}
	std::optional<std::uint8_t> find_slot(std::uint16_t id)
	{
		for (std::size_t i = 0; i < recent_len_; ++i) {
			const auto &entry = recent_[i];
			if (entry.id == id && entry.slot < palette_.size() &&
					palette_[entry.slot] == id) {
				const auto slot = entry.slot;
				touch_recent(id, slot);
				return slot;
			}
		}
		std::optional<std::uint8_t> slot;
		if (!reverse_.empty()) {
			const auto it = reverse_.find(id);
			if (it != reverse_.end())
				slot = it->second;
		} else {
			const auto it = std::find(palette_.begin(), palette_.end(), id);
			if (it != palette_.end())
				slot = static_cast<std::uint8_t>(it - palette_.begin());
		}
		if (slot)
			touch_recent(id, *slot);
		return slot;
	}
	void make_dense(const std::vector<Block> &values)
	{
		dense_.resize(SECTION_VOLUME);
		for (std::size_t i = 0; i < SECTION_VOLUME; ++i)
			dense_[i] = static_cast<std::uint8_t>(values[i].id());
		std::vector<std::uint8_t>().swap(indices_);
		std::vector<std::uint16_t>().swap(palette_);
		std::vector<std::uint16_t>().swap(direct_);
		reverse_.clear();
		reverse_.rehash(0);
		clear_recent();
		mode_ = Mode::Dense;
	}
	bool make_paletted(const std::vector<Block> &values)
	{
		std::unordered_map<std::uint16_t, std::uint8_t> slots;
		std::vector<std::uint16_t> palette;
		std::vector<std::uint8_t> indices(SECTION_VOLUME);
		for (std::size_t i = 0; i < SECTION_VOLUME; ++i) {
			const auto id = static_cast<std::uint16_t>(values[i].id());
			auto it = slots.find(id);
			if (it == slots.end()) {
				if (palette.size() == MAX_PALETTE_SIZE)
					return false;
				const auto slot = static_cast<std::uint8_t>(palette.size());
				palette.push_back(id);
				it = slots.emplace(id, slot).first;
			}
			indices[i] = it->second;
		}
		indices_ = std::move(indices);
		palette_ = std::move(palette);
		if (palette_.size() >= REVERSE_LOOKUP_THRESHOLD)
			reverse_ = std::move(slots);
		else {
			reverse_.clear();
			reverse_.rehash(0);
		}
		seed_recent();
		std::vector<std::uint8_t>().swap(dense_);
		std::vector<std::uint16_t>().swap(direct_);
		mode_ = Mode::Paletted;
		return true;
	}
	void set_paletted(std::size_t index, Block b)
	{
		const auto id = static_cast<std::uint16_t>(b.id());
		if (const auto slot = find_slot(id)) {
			indices_[index] = *slot;
			return;
		}
		if (palette_.size() == MAX_PALETTE_SIZE) {
			std::array<bool, MAX_PALETTE_SIZE> used{};
			for (std::size_t i = 0; i < SECTION_VOLUME; ++i) {
				if (i != index)
					used[indices_[i]] = true;
				else
					indices_[i] = 0;
			}
			std::array<std::uint8_t, MAX_PALETTE_SIZE> remap{};
			std::vector<std::uint16_t> live_palette;
			live_palette.reserve(MAX_PALETTE_SIZE);
			for (std::size_t slot = 0; slot < palette_.size(); ++slot)
				if (used[slot]) {
					remap[slot] = static_cast<std::uint8_t>(live_palette.size());
					live_palette.push_back(palette_[slot]);
				}
			for (std::size_t i = 0; i < SECTION_VOLUME; ++i)
				if (i != index)
					indices_[i] = remap[indices_[i]];
			palette_ = std::move(live_palette);
			reverse_.clear();
			if (palette_.size() >= REVERSE_LOOKUP_THRESHOLD) {
				reverse_.reserve(palette_.size());
				for (std::size_t slot = 0; slot < palette_.size(); ++slot)
					reverse_.emplace(palette_[slot], static_cast<std::uint8_t>(slot));
			} else {
				reverse_.rehash(0);
			}
			seed_recent();
			if (const auto slot = find_slot(id)) {
				indices_[index] = *slot;
				return;
			}
			if (palette_.size() == MAX_PALETTE_SIZE) {
				direct_.resize(SECTION_VOLUME);
				for (std::size_t i = 0; i < SECTION_VOLUME; ++i)
					direct_[i] = palette_[indices_[i]];
				direct_[index] = id;
				std::vector<std::uint8_t>().swap(indices_);
				std::vector<std::uint16_t>().swap(palette_);
				reverse_.clear();
				reverse_.rehash(0);
				clear_recent();
				mode_ = Mode::Direct;
				return;
			}
		}
		indices_[index] = static_cast<std::uint8_t>(palette_.size());
		palette_.push_back(id);
		touch_recent(id, indices_[index]);
		if (!reverse_.empty())
			reverse_.emplace(id, indices_[index]);
		else if (palette_.size() >= REVERSE_LOOKUP_THRESHOLD) {
			reverse_.reserve(palette_.size());
			for (std::size_t slot = 0; slot < palette_.size(); ++slot)
				reverse_.emplace(palette_[slot], static_cast<std::uint8_t>(slot));
		}
	}

public:
	BlockStorage() = default;
	explicit BlockStorage(Block b) : uniform_block_(b) {}
	Block get(std::size_t i) const
	{
		switch (mode_) {
		case Mode::Uniform:
			return uniform_block_;
		case Mode::Dense:
			return Block(static_cast<content_t>(dense_[i]));
		case Mode::Paletted:
			return Block(static_cast<content_t>(palette_[indices_[i]]));
		case Mode::Direct:
			return Block(static_cast<content_t>(direct_[i]));
		}
		return Block{};
	}
	bool paletted() const { return mode_ == Mode::Paletted; }
	std::uint8_t palette_slot(std::size_t i) const { return indices_[i]; }
	Block palette_block(std::size_t slot) const
	{
		return Block(static_cast<content_t>(palette_[slot]));
	}
	// A section palette may retain a block after its final cell was changed.
	// This deliberately answers whether the block could occur, not whether it
	// currently occurs in a cell; callers can use it to skip expensive scans.
	bool may_contain(Block block) const
	{
		const auto id = block.id();
		switch (mode_) {
		case Mode::Uniform:
			return uniform_block_.id() == id;
		case Mode::Dense:
			return id <= UINT8_MAX &&
				   std::find(dense_.begin(), dense_.end(),
						   static_cast<std::uint8_t>(id)) != dense_.end();
		case Mode::Paletted:
			return std::find(palette_.begin(), palette_.end(), id) != palette_.end();
		case Mode::Direct:
			return std::find(direct_.begin(), direct_.end(), id) != direct_.end();
		}
		return false;
	}
	void set(std::size_t i, Block b)
	{
		if (i >= SECTION_VOLUME)
			return;
		switch (mode_) {
		case Mode::Uniform:
			if (uniform_block_.id() == b.id())
				return;
			if (fits_dense(uniform_block_) && fits_dense(b)) {
				dense_.assign(
						SECTION_VOLUME, static_cast<std::uint8_t>(uniform_block_.id()));
				dense_[i] = static_cast<std::uint8_t>(b.id());
				mode_ = Mode::Dense;
			} else {
				indices_.assign(SECTION_VOLUME, 0);
				palette_ = {static_cast<std::uint16_t>(uniform_block_.id())};
				mode_ = Mode::Paletted;
				seed_recent();
				set_paletted(i, b);
			}
			return;
		case Mode::Dense:
			if (fits_dense(b)) {
				dense_[i] = static_cast<std::uint8_t>(b.id());
				return;
			}
			{
				std::vector<Block> values;
				values.reserve(SECTION_VOLUME);
				for (const auto id : dense_)
					values.emplace_back(static_cast<content_t>(id));
				make_paletted(values);
				set_paletted(i, b);
			}
			return;
		case Mode::Paletted:
			set_paletted(i, b);
			return;
		case Mode::Direct:
			direct_[i] = static_cast<std::uint16_t>(b.id());
			return;
		}
	}
	bool uniform() const { return mode_ == Mode::Uniform; }
	std::size_t size() const { return SECTION_VOLUME; }
	void merge_non_air(const BlockStorage &source, bool overwrite)
	{
		const auto air_id = block_definitions::AIR.id();
		if (mode_ == Mode::Dense) {
			if (source.mode_ == Mode::Dense) {
				for (std::size_t i = 0; i < SECTION_VOLUME; ++i) {
					const auto source_id = source.dense_[i];
					if (source_id != air_id && (overwrite || dense_[i] == air_id))
						dense_[i] = source_id;
				}
				return;
			}
			if (source.mode_ == Mode::Uniform &&
					source.uniform_block_.id() <= UINT8_MAX) {
				const auto source_id =
						static_cast<std::uint8_t>(source.uniform_block_.id());
				if (source_id == air_id)
					return;
				for (auto &destination_id : dense_)
					if (overwrite || destination_id == air_id)
						destination_id = source_id;
				return;
			}
		}

		for (std::size_t i = 0; i < SECTION_VOLUME; ++i) {
			const auto source_block = source.get(i);
			if (source_block.id() != air_id && (overwrite || get(i).id() == air_id))
				set(i, source_block);
		}
	}
	void fill(Block b)
	{
		mode_ = Mode::Uniform;
		uniform_block_ = b;
		std::vector<std::uint8_t>().swap(dense_);
		std::vector<std::uint8_t>().swap(indices_);
		std::vector<std::uint16_t>().swap(palette_);
		std::vector<std::uint16_t>().swap(direct_);
		reverse_.clear();
		reverse_.rehash(0);
		clear_recent();
	}
	std::vector<Block> materialize() const
	{
		std::vector<Block> out;
		out.reserve(SECTION_VOLUME);
		for (std::size_t i = 0; i < SECTION_VOLUME; ++i)
			out.push_back(get(i));
		return out;
	}
	void compact()
	{
		if (mode_ == Mode::Uniform)
			return;
		auto values = materialize();
		const auto first = values.front();
		if (std::all_of(values.begin(), values.end(),
					[&](Block b) { return b.id() == first.id(); })) {
			fill(first);
			return;
		}
		if (mode_ == Mode::Paletted) {
			if (make_paletted(values)) {
				if (palette_.size() == 1) {
					fill(Block(static_cast<content_t>(palette_.front())));
					return;
				}
				if (std::all_of(palette_.begin(), palette_.end(),
							[](std::uint16_t id) { return id <= UINT8_MAX; })) {
					make_dense(values);
				}
			}
		} else if (mode_ == Mode::Direct) {
			if (std::all_of(values.begin(), values.end(), fits_dense)) {
				make_dense(values);
			} else {
				make_paletted(values);
			}
		}
	}
	std::size_t resident_bytes() const
	{
		switch (mode_) {
		case Mode::Uniform:
			return 0;
		case Mode::Dense:
			return dense_.capacity() * sizeof(std::uint8_t);
		case Mode::Paletted:
			return indices_.capacity() * sizeof(std::uint8_t) +
				   palette_.capacity() * sizeof(std::uint16_t) +
				   reverse_.bucket_count() * sizeof(void *) +
				   reverse_.size() *
						   (sizeof(std::pair<const std::uint16_t, std::uint8_t>) +
								   2 * sizeof(void *));
		case Mode::Direct:
			return direct_.capacity() * sizeof(std::uint16_t);
		}
		return 0;
	}
};
struct PaletteItem
{
	std::string name;
	BlockWithProperties::Properties properties;
	// Typed fastnbt-compatible value; `properties` remains the convenient string
	// state view used by block generators and format adapters.
	BlockWithProperties::PropertyValue property_value;
};
struct PackedPalette
{
	std::vector<PaletteItem> palette;
	std::vector<std::uint64_t> data;
	std::size_t bits_per_block = 4;
};
inline BlockWithProperties::PropertyValue property_value_json(
		const BlockWithProperties::Properties &properties)
{
	std::map<std::string, NbtValue> entries;
	for (const auto &[key, item] : properties)
		entries.emplace(key, NbtValue::string(item));
	return NbtValue::compound_value(std::move(entries));
}
inline std::size_t section_index(int x, int y, int z)
{
	return (static_cast<std::size_t>(y & 15) << 8) |
		   (static_cast<std::size_t>(z & 15) << 4) | static_cast<std::size_t>(x & 15);
}
inline std::array<int, 3> index_coords(std::size_t i)
{
	return {static_cast<int>(i & 15), static_cast<int>((i >> 8) & 15),
			static_cast<int>((i >> 4) & 15)};
}
inline int section_world_y(int sy, int local_y)
{
	return sy * 16 + (local_y & 15);
}

struct Section
{
	std::int8_t y = 0;
	BlockStorage storage;
};
struct SectionToModify
{
	BlockStorage storage;
	// Per-cell Java/Sponge block-state properties. Shared immutable maps mirror
	// Rust's Arc-backed section properties while keeping common property sets
	// cheap across large schematics and repeated structure palettes.
	std::unordered_map<std::size_t,
			std::shared_ptr<const BlockWithProperties::Properties>>
			properties;
	std::unordered_map<std::size_t,
			std::shared_ptr<const BlockWithProperties::PropertyValue>>
			nbt_properties;
	BlockWithProperties get_block_with_properties(int x, int y, int z) const
	{
		const auto index = section_index(x, y, z);
		const auto state = properties.find(index);
		const auto raw = nbt_properties.find(index);
		return {storage.get(index), state == properties.end() ? nullptr : state->second,
				raw == nbt_properties.end() ? nullptr : raw->second};
	}
	std::optional<Block> get_block(int x, int y, int z) const
	{
		auto block = storage.get(section_index(x, y, z));
		if (block.id() == block_definitions::AIR.id())
			return std::nullopt;
		return block;
	}
	void clear_properties_at(std::size_t index)
	{
		// Empty maps are common for terrain sections; avoid hashing on every write.
		if (!properties.empty())
			properties.erase(index);
		if (!nbt_properties.empty())
			nbt_properties.erase(index);
	}
	void set_block(int x, int y, int z, Block b)
	{
		const auto index = section_index(x, y, z);
		storage.set(index, b);
		clear_properties_at(index);
	}
	void set_block_with_properties(int x, int y, int z, const BlockWithProperties &bwp)
	{
		const auto index = section_index(x, y, z);
		storage.set(index, bwp.block);
		if (bwp.properties && !bwp.properties->empty())
			properties[index] = bwp.properties;
		else if (!properties.empty())
			properties.erase(index);
		if (bwp.nbt_properties)
			nbt_properties[index] = bwp.nbt_properties;
		else if (!nbt_properties.empty())
			nbt_properties.erase(index);
	}
	Block get_block_at_index(std::size_t i) const { return storage.get(i); }
	void set_block_with_properties_at_index(std::size_t i, Block b,
			std::shared_ptr<const BlockWithProperties::Properties> state,
			std::shared_ptr<const BlockWithProperties::PropertyValue> raw = nullptr)
	{
		if (i >= SECTION_VOLUME)
			return;
		storage.set(i, b);
		if (state && !state->empty())
			properties[i] = std::move(state);
		else if (!properties.empty())
			properties.erase(i);
		if (raw)
			nbt_properties[i] = std::move(raw);
		else if (!nbt_properties.empty())
			nbt_properties.erase(i);
	}
	template <typename Written>
	void reconcile_properties(const SectionToModify &source, Written &&written)
	{
		if (!properties.empty())
			for (auto it = properties.begin(); it != properties.end();)
				if (written(it->first))
					it = properties.erase(it);
				else
					++it;
		for (const auto &[index, state] : source.properties)
			if (written(index))
				properties[index] = state;
		if (!nbt_properties.empty())
			for (auto it = nbt_properties.begin(); it != nbt_properties.end();)
				if (written(it->first))
					it = nbt_properties.erase(it);
				else
					++it;
		for (const auto &[index, state] : source.nbt_properties)
			if (written(index))
				nbt_properties[index] = state;
	}
	void retain_properties_on_blocks()
	{
		if (!properties.empty())
			for (auto it = properties.begin(); it != properties.end();)
				if (it->first >= SECTION_VOLUME ||
						storage.get(it->first).id() == block_definitions::AIR.id())
					it = properties.erase(it);
				else
					++it;
		if (!nbt_properties.empty())
			for (auto it = nbt_properties.begin(); it != nbt_properties.end();)
				if (it->first >= SECTION_VOLUME ||
						storage.get(it->first).id() == block_definitions::AIR.id())
					it = nbt_properties.erase(it);
				else
					++it;
	}
	void compact()
	{
		if (properties.empty() && nbt_properties.empty())
			storage.compact();
	}
	void merge_non_air(const SectionToModify &other, bool overwrite)
	{
		const auto air_id = block_definitions::AIR.id();
		const bool destination_all_air =
				storage.uniform() && storage.get(0).id() == air_id;
		const bool source_uniform = other.storage.uniform();
		if (source_uniform) {
			const auto source = other.storage.get(0);
			if (source.id() == air_id)
				return;
			if (overwrite) {
				storage.fill(source);
				properties = other.properties;
				nbt_properties = other.nbt_properties;
				retain_properties_on_blocks();
				return;
			}
			if (storage.uniform() && !destination_all_air)
				return;
		}
		if (destination_all_air && properties.empty() && other.properties.empty() &&
				nbt_properties.empty() && other.nbt_properties.empty()) {
			storage = other.storage;
			return;
		}

		const auto written = [&](std::size_t index) {
			if (index >= SECTION_VOLUME || other.storage.get(index).id() == air_id)
				return false;
			return overwrite || storage.get(index).id() == air_id;
		};
		reconcile_properties(other, written);
		storage.merge_non_air(other.storage, overwrite);
	}
	void merge_air_only(const SectionToModify &other) { merge_non_air(other, false); }
	void fill(Block b)
	{
		storage.fill(b);
		properties.clear();
		nbt_properties.clear();
	}
	Block get_index(std::size_t i) const { return storage.get(i); }
	void set_index(std::size_t i, Block b)
	{
		if (i < SECTION_VOLUME) {
			storage.set(i, b);
			clear_properties_at(i);
		}
	}
	std::size_t replace(Block from, Block to)
	{
		std::size_t n = 0;
		for (std::size_t i = 0; i < SECTION_VOLUME; ++i)
			if (storage.get(i).id() == from.id()) {
				storage.set(i, to);
				clear_properties_at(i);
				++n;
			}
		return n;
	}
	std::size_t replace_if(const std::function<bool(Block)> &predicate, Block to)
	{
		std::size_t n = 0;
		for (std::size_t i = 0; i < SECTION_VOLUME; ++i) {
			auto b = storage.get(i);
			if (predicate(b)) {
				storage.set(i, to);
				clear_properties_at(i);
				++n;
			}
		}
		return n;
	}
	std::size_t fill_air(Block b)
	{
		return replace_if(
				[](Block x) { return x.id() == block_definitions::AIR.id(); }, b);
	}
	bool occupied() const
	{
		for (const auto &b : storage.materialize())
			if (b.id() != block_definitions::AIR.id())
				return true;
		return false;
	}
};

class SectionMap
{
public:
	template <bool IsConst>
	class Iterator
	{
		using Map = std::conditional_t<IsConst, const SectionMap, SectionMap>;
		using Section =
				std::conditional_t<IsConst, const SectionToModify, SectionToModify>;

	public:
		struct Entry
		{
			int first;
			Section &second;
		};

		Entry &operator*() const
		{
			entry_.emplace(map_->base_ + static_cast<int>(index_), *map_->slots_[index_]);
			return *entry_;
		}
		Entry *operator->() const { return &**this; }
		Iterator &operator++()
		{
			entry_.reset();
			++index_;
			skip_empty();
			return *this;
		}
		bool operator==(const Iterator &other) const
		{
			return map_ == other.map_ && index_ == other.index_;
		}
		bool operator!=(const Iterator &other) const { return !(*this == other); }
		Iterator &operator=(const Iterator &other)
		{
			if (this != &other) {
				entry_.reset();
				map_ = other.map_;
				index_ = other.index_;
			}
			return *this;
		}
		Iterator(const Iterator &) = default;

	private:
		friend class SectionMap;
		Iterator(Map *map, std::size_t index) : map_(map), index_(index) { skip_empty(); }
		void skip_empty()
		{
			while (index_ < map_->slots_.size() && !map_->slots_[index_])
				++index_;
		}
		Map *map_;
		std::size_t index_;
		mutable std::optional<Entry> entry_;
	};

	using iterator = Iterator<false>;
	using const_iterator = Iterator<true>;

	iterator begin() { return iterator(this, 0); }
	iterator end() { return iterator(this, slots_.size()); }
	const_iterator begin() const { return const_iterator(this, 0); }
	const_iterator end() const { return const_iterator(this, slots_.size()); }
	const_iterator cbegin() const { return begin(); }
	const_iterator cend() const { return end(); }
	std::size_t size() const { return size_; }
	bool empty() const { return size_ == 0; }
	void clear()
	{
		slots_.clear();
		base_ = 0;
		size_ = 0;
	}
	SectionToModify &operator[](int key) { return get_or_default(key); }
	iterator find(int key)
	{
		const auto index = offset(key);
		return index < slots_.size() && slots_[index] ? iterator(this, index) : end();
	}
	const_iterator find(int key) const
	{
		const auto index = offset(key);
		return index < slots_.size() && slots_[index] ? const_iterator(this, index)
													  : end();
	}
	iterator erase(iterator it)
	{
		if (it.map_ != this || it.index_ >= slots_.size() || !slots_[it.index_])
			return end();
		slots_[it.index_].reset();
		--size_;
		return iterator(this, it.index_ + 1);
	}

private:
	std::size_t offset(int key) const { return static_cast<std::size_t>(key - base_); }
	std::size_t ensure(int key)
	{
		if (slots_.empty()) {
			base_ = key;
			slots_.resize(1);
			return 0;
		}
		if (key < base_) {
			const auto prepend = static_cast<std::size_t>(base_ - key);
			slots_.insert(slots_.begin(), prepend, std::nullopt);
			base_ = key;
			return 0;
		}
		const auto index = offset(key);
		if (index >= slots_.size())
			slots_.resize(index + 1);
		return index;
	}
	SectionToModify &get_or_default(int key)
	{
		auto &slot = slots_[ensure(key)];
		if (!slot) {
			slot.emplace();
			++size_;
		}
		return *slot;
	}

	int base_ = 0;
	std::vector<std::optional<SectionToModify>> slots_;
	std::size_t size_ = 0;
};

struct ChunkToModify
{
	SectionMap sections;
	std::unordered_map<std::string, nlohmann::json> other;
	SectionToModify &section(int y) { return sections[static_cast<int>(y >> 4)]; }
	const SectionToModify *find_section(int y) const
	{
		auto it = sections.find(static_cast<int>(y >> 4));
		return it == sections.end() ? nullptr : &it->second;
	}
	std::optional<Block> get_block(int x, int y, int z) const
	{
		if (y > world_editor::world_max_y())
			return std::nullopt;
		y = std::max(y, world_editor::min_y());
		auto *s = find_section(y);
		return s ? s->get_block(x & 15, y & 15, z & 15) : std::nullopt;
	}
	BlockWithProperties get_block_with_properties(int x, int y, int z) const
	{
		if (y > world_editor::world_max_y())
			return {};
		y = std::max(y, world_editor::min_y());
		auto *s = find_section(y);
		return s ? s->get_block_with_properties(x & 15, y & 15, z & 15)
				 : BlockWithProperties{};
	}
	void set_block(int x, int y, int z, Block b)
	{
		if (y > world_editor::world_max_y())
			return;
		y = std::max(y, world_editor::min_y());
		section(y).set_block(x & 15, y & 15, z & 15, b);
	}
	void set_block_with_properties(int x, int y, int z, const BlockWithProperties &bwp)
	{
		if (y > world_editor::world_max_y())
			return;
		y = std::max(y, world_editor::min_y());
		section(y).set_block_with_properties(x & 15, y & 15, z & 15, bwp);
	}
	void prune_empty_sections()
	{
		for (auto it = sections.begin(); it != sections.end();) {
			auto &s = it->second;
			s.compact();
			if (s.storage.uniform() &&
					s.storage.get(0).id() == block_definitions::AIR.id())
				it = sections.erase(it);
			else
				++it;
		}
	}
	bool empty() const { return sections.empty() && other.empty(); }
};

class ChunkGrid
{
public:
	static constexpr std::size_t SLOT_COUNT = 32 * 32;

	template <bool IsConst>
	class Iterator
	{
		using Grid = std::conditional_t<IsConst, const ChunkGrid, ChunkGrid>;
		using Chunk = std::conditional_t<IsConst, const ChunkToModify, ChunkToModify>;

	public:
		struct Entry
		{
			std::uint64_t first;
			Chunk &second;
		};

		Entry &operator*() const
		{
			const auto [x, z] = ChunkGrid::coordinates(index_);
			entry_.emplace(ChunkGrid::key(x, z), *grid_->slots_[index_]);
			return *entry_;
		}
		Entry *operator->() const { return &**this; }
		Iterator &operator++()
		{
			entry_.reset();
			++index_;
			skip_empty();
			return *this;
		}
		bool operator==(const Iterator &other) const
		{
			return grid_ == other.grid_ && index_ == other.index_;
		}
		bool operator!=(const Iterator &other) const { return !(*this == other); }
		Iterator &operator=(const Iterator &other)
		{
			if (this != &other) {
				entry_.reset();
				grid_ = other.grid_;
				index_ = other.index_;
			}
			return *this;
		}
		Iterator(const Iterator &) = default;

	private:
		friend class ChunkGrid;
		Iterator(Grid *grid, std::size_t index) : grid_(grid), index_(index)
		{
			skip_empty();
		}
		void skip_empty()
		{
			while (index_ < SLOT_COUNT && !grid_->slots_[index_])
				++index_;
		}
		Grid *grid_;
		std::size_t index_;
		mutable std::optional<Entry> entry_;
	};

	using iterator = Iterator<false>;
	using const_iterator = Iterator<true>;

	iterator begin() { return iterator(this, 0); }
	iterator end() { return iterator(this, SLOT_COUNT); }
	const_iterator begin() const { return const_iterator(this, 0); }
	const_iterator end() const { return const_iterator(this, SLOT_COUNT); }
	const_iterator cbegin() const { return begin(); }
	const_iterator cend() const { return end(); }
	std::size_t size() const { return size_; }
	bool empty() const { return size_ == 0; }
	void clear()
	{
		for (auto &slot : slots_)
			slot.reset();
		size_ = 0;
	}

	ChunkToModify &operator[](std::uint64_t packed_key)
	{
		return get_or_default(unpack_x(packed_key), unpack_z(packed_key));
	}
	std::pair<iterator, bool> emplace(std::uint64_t packed_key, ChunkToModify &&chunk)
	{
		const auto index = slot_index(unpack_x(packed_key), unpack_z(packed_key));
		if (slots_[index])
			return {iterator(this, index), false};
		slots_[index].emplace(std::move(chunk));
		++size_;
		return {iterator(this, index), true};
	}
	iterator find(std::uint64_t packed_key)
	{
		const auto index = slot_index(unpack_x(packed_key), unpack_z(packed_key));
		return iterator(this, slots_[index] ? index : SLOT_COUNT);
	}
	const_iterator find(std::uint64_t packed_key) const
	{
		const auto index = slot_index(unpack_x(packed_key), unpack_z(packed_key));
		return const_iterator(this, slots_[index] ? index : SLOT_COUNT);
	}
	iterator erase(iterator it)
	{
		if (it.grid_ != this || it.index_ >= SLOT_COUNT || !slots_[it.index_])
			return end();
		slots_[it.index_].reset();
		--size_;
		return iterator(this, it.index_ + 1);
	}
	ChunkToModify &get_or_default(int x, int z)
	{
		const auto index = slot_index(x, z);
		if (!slots_[index]) {
			slots_[index].emplace();
			++size_;
		}
		return *slots_[index];
	}
	ChunkToModify *get(int x, int z)
	{
		auto &slot = slots_[slot_index(x, z)];
		return slot ? &*slot : nullptr;
	}
	const ChunkToModify *get(int x, int z) const
	{
		const auto &slot = slots_[slot_index(x, z)];
		return slot ? &*slot : nullptr;
	}

private:
	static std::size_t slot_index(int x, int z)
	{
		return (static_cast<std::size_t>(x & 31) << 5) | static_cast<std::size_t>(z & 31);
	}
	static std::pair<int, int> coordinates(std::size_t index)
	{
		return {static_cast<int>(index >> 5), static_cast<int>(index & 31)};
	}
	static std::uint64_t key(int x, int z)
	{
		return (std::uint64_t(static_cast<std::uint32_t>(x)) << 32) | std::uint32_t(z);
	}
	static int unpack_x(std::uint64_t key) { return static_cast<int>(key >> 32); }
	static int unpack_z(std::uint64_t key) { return static_cast<int>(key); }

	std::array<std::optional<ChunkToModify>, SLOT_COUNT> slots_{};
	std::size_t size_ = 0;
};

struct RegionToModify
{
	ChunkGrid chunks;
	static std::uint64_t key(int x, int z)
	{
		return (std::uint64_t(static_cast<std::uint32_t>(x)) << 32) | std::uint32_t(z);
	}
	ChunkToModify &get_or_create_chunk(int x, int z)
	{
		return chunks.get_or_default(x, z);
	}
	const ChunkToModify *get_chunk(int x, int z) const { return chunks.get(x, z); }
	void clear() { chunks.clear(); }
	std::size_t chunk_count() const { return chunks.size(); }
	void compact_sections()
	{
		for (auto &chunk : chunks)
			for (auto &section : chunk.second.sections)
				section.second.compact();
	}
	void prune_empty_chunks()
	{
		for (auto it = chunks.begin(); it != chunks.end();) {
			it->second.prune_empty_sections();
			if (it->second.empty())
				it = chunks.erase(it);
			else
				++it;
		}
	}
	bool empty() const { return chunks.empty(); }
};
struct WorldToModify
{
	using EntityMergeKey = std::tuple<int, int, int, int, int, int, int, int>;
	struct EntityMergeKeyHash
	{
		std::size_t operator()(const EntityMergeKey &key) const noexcept
		{
			std::size_t seed = 0;
			for (int value : {std::get<0>(key), std::get<1>(key), std::get<2>(key),
						 std::get<3>(key), std::get<4>(key), std::get<5>(key),
						 std::get<6>(key), std::get<7>(key)})
				seed ^= std::hash<int>{}(value) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
			return seed;
		}
	};
	static std::optional<int> entity_int(const nlohmann::json &value)
	{
		if (value.is_number_float()) {
			const double number = value.get<double>();
			if (std::isnan(number))
				return 0;
			if (number <= std::numeric_limits<int>::min())
				return std::numeric_limits<int>::min();
			if (number >= std::numeric_limits<int>::max())
				return std::numeric_limits<int>::max();
			return static_cast<int>(number);
		}
		if (!value.is_number_integer())
			return std::nullopt;
		if (value.is_number_unsigned()) {
			const auto number = value.get<std::uint64_t>();
			if (number > static_cast<std::uint64_t>(std::numeric_limits<int>::max()))
				return std::nullopt;
			return static_cast<int>(number);
		}
		const auto number = value.get<std::int64_t>();
		if (number < std::numeric_limits<int>::min() ||
				number > std::numeric_limits<int>::max())
			return std::nullopt;
		return static_cast<int>(number);
	}
	static std::optional<EntityMergeKey> entity_merge_key(const nlohmann::json &value)
	{
		if (!value.is_object())
			return std::nullopt;
		std::array<int, 3> position{};
		bool has_position = false;
		const auto pos = value.find("Pos");
		if (pos != value.end() && pos->is_array() && pos->size() == 3) {
			has_position = true;
			for (std::size_t i = 0; i < position.size(); ++i) {
				auto component = entity_int((*pos)[i]);
				if (!component) {
					has_position = false;
					break;
				}
				position[i] = *component;
			}
		}
		if (!has_position) {
			const auto x = value.find("x"), y = value.find("y"), z = value.find("z");
			if (x == value.end() || y == value.end() || z == value.end())
				return std::nullopt;
			auto px = entity_int(*x), py = entity_int(*y), pz = entity_int(*z);
			if (!px || !py || !pz)
				return std::nullopt;
			position = {*px, *py, *pz};
		}

		int identity_kind = 0;
		std::array<int, 4> identity{-1, 0, 0, 0};
		const auto uuid = value.find("UUID");
		if (uuid != value.end() && uuid->is_array() && uuid->size() == identity.size()) {
			bool valid_uuid = true;
			for (std::size_t i = 0; i < identity.size(); ++i) {
				auto component = entity_int((*uuid)[i]);
				if (!component) {
					valid_uuid = false;
					break;
				}
				identity[i] = *component;
			}
			if (valid_uuid)
				identity_kind = 1;
		}
		if (identity_kind == 0) {
			const auto facing = value.find("Facing");
			identity[0] = facing == value.end() ? -1 : entity_int(*facing).value_or(-1);
		}
		return EntityMergeKey{position[0], position[1], position[2], identity_kind,
				identity[0], identity[1], identity[2], identity[3]};
	}
	static bool merges_as_list(const std::string &key)
	{
		return key == "block_entities" || key == "entities" || key == "fluid_ticks";
	}
	static void dedup_extend(nlohmann::json &destination, const nlohmann::json &source)
	{
		if (!destination.is_array() || !source.is_array())
			return;
		std::unordered_set<EntityMergeKey, EntityMergeKeyHash> seen;
		for (const auto &entry : destination)
			if (auto key = entity_merge_key(entry))
				seen.insert(*key);
		for (const auto &entry : source) {
			auto key = entity_merge_key(entry);
			if (!key || seen.insert(*key).second)
				destination.push_back(entry);
		}
	}
	static void merge_chunk_data(ChunkToModify &destination, const ChunkToModify &source,
			bool copy_all = false)
	{
		if (copy_all) {
			destination.other = source.other;
			return;
		}
		for (const auto &[key, value] : source.other) {
			if (!merges_as_list(key))
				continue;
			auto [it, inserted] = destination.other.try_emplace(key, value);
			if (!inserted)
				dedup_extend(it->second, value);
		}
	}
	enum class PlacementMode
	{
		Overwrite,
		OnlyAir,
		OnlyNonAir
	};
	struct Stats
	{
		std::size_t regions = 0, chunks = 0, sections = 0, non_air = 0;
	};
	std::unordered_map<std::uint64_t, RegionToModify> regions;
	// Explicitly cleared cells must survive halo merges: an adjacent tile may
	// otherwise fill the same cell after its owning tile moved or removed it.
	std::unordered_map<std::uint64_t, std::vector<std::array<int, 3>>> cleared;
	void mark_cleared(int x, int y, int z)
	{
		cleared[RegionToModify::key(x >> 9, z >> 9)].push_back({x, y, z});
	}
	RegionToModify &get_or_create_region(int x, int z)
	{
		return regions[RegionToModify::key(x, z)];
	}
	const RegionToModify *get_region(int x, int z) const
	{
		auto it = regions.find(RegionToModify::key(x, z));
		return it == regions.end() ? nullptr : &it->second;
	}
	std::optional<Block> get_block(int x, int y, int z) const
	{
		int cx = x >> 4, cz = z >> 4;
		auto *r = get_region(cx >> 5, cz >> 5);
		if (!r)
			return std::nullopt;
		auto *c = r->get_chunk(cx & 31, cz & 31);
		if (!c)
			return std::nullopt;
		return c->get_block(x & 15, y, z & 15);
	}
	void set_chunk_data(int chunk_x, int chunk_z, std::string key, nlohmann::json value)
	{
		get_or_create_region(chunk_x >> 5, chunk_z >> 5)
				.get_or_create_chunk(chunk_x & 31, chunk_z & 31)
				.other[std::move(key)] = std::move(value);
	}
	const nlohmann::json *get_chunk_data(
			int chunk_x, int chunk_z, const std::string &key) const
	{
		const auto *region = get_region(chunk_x >> 5, chunk_z >> 5);
		const auto *chunk =
				region ? region->get_chunk(chunk_x & 31, chunk_z & 31) : nullptr;
		if (!chunk)
			return nullptr;
		const auto it = chunk->other.find(key);
		return it == chunk->other.end() ? nullptr : &it->second;
	}
	std::optional<BlockWithProperties> get_block_with_properties(
			int x, int y, int z) const
	{
		int cx = x >> 4, cz = z >> 4;
		auto *r = get_region(cx >> 5, cz >> 5);
		if (!r)
			return std::nullopt;
		auto *c = r->get_chunk(cx & 31, cz & 31);
		if (!c || y > world_editor::world_max_y())
			return std::nullopt;
		y = std::max(y, world_editor::min_y());
		auto *s = c->find_section(y);
		if (!s)
			return std::nullopt;
		auto bwp = s->get_block_with_properties(x & 15, y & 15, z & 15);
		if (bwp.block.id() == block_definitions::AIR.id())
			return std::nullopt;
		return bwp;
	}
	void set_block(int x, int y, int z, Block b)
	{
		int cx = x >> 4, cz = z >> 4;
		get_or_create_region(cx >> 5, cz >> 5)
				.get_or_create_chunk(cx & 31, cz & 31)
				.set_block(x & 15, y, z & 15, b);
	}
	void set_block_with_properties(int x, int y, int z, const BlockWithProperties &bwp)
	{
		int cx = x >> 4, cz = z >> 4;
		get_or_create_region(cx >> 5, cz >> 5)
				.get_or_create_chunk(cx & 31, cz & 31)
				.set_block_with_properties(x & 15, y, z & 15, bwp);
	}
	template <typename Replace>
	void set_block_with_properties_if(
			int x, int y, int z, const BlockWithProperties &bwp, Replace &&replace)
	{
		if (y <= world_editor::world_max_y()) {
			y = std::max(y, world_editor::min_y());
			const int chunk_x = x >> 4, chunk_z = z >> 4;
			const auto region_it =
					regions.find(RegionToModify::key(chunk_x >> 5, chunk_z >> 5));
			if (region_it != regions.end()) {
				const auto chunk_it = region_it->second.chunks.find(
						RegionToModify::key(chunk_x & 31, chunk_z & 31));
				if (chunk_it != region_it->second.chunks.end()) {
					auto section_it = chunk_it->second.sections.find(y >> 4);
					if (section_it != chunk_it->second.sections.end()) {
						const auto index = section_index(x & 15, y & 15, z & 15);
						const Block existing = section_it->second.storage.get(index);
						if (existing.id() == block_definitions::AIR.id() ||
								std::invoke(std::forward<Replace>(replace), existing))
							section_it->second.set_block_with_properties(
									x & 15, y & 15, z & 15, bwp);
						return;
					}
				}
			}
		}
		// Missing sections read as air, which always accepts the write. This also
		// preserves the storage API's behavior for positions above the ceiling.
		set_block_with_properties(x, y, z, bwp);
	}
	bool set_with_props_if_absent(int x, int y, int z, const BlockWithProperties &bwp)
	{
		if (y > world_editor::world_max_y())
			return false;
		y = std::max(y, world_editor::min_y());
		const int chunk_x = x >> 4, chunk_z = z >> 4;
		auto &chunk = get_or_create_region(chunk_x >> 5, chunk_z >> 5)
							  .get_or_create_chunk(chunk_x & 31, chunk_z & 31);
		auto &section = chunk.section(y);
		const auto index = section_index(x & 15, y & 15, z & 15);
		if (section.storage.get(index).id() != block_definitions::AIR.id())
			return false;
		section.set_block_with_properties_at_index(
				index, bwp.block, bwp.properties, bwp.nbt_properties);
		return true;
	}
	bool set_block_if_absent(int x, int y, int z, Block b)
	{
		return set_with_props_if_absent(x, y, z, BlockWithProperties{b});
	}
	template <typename BlockAt>
	void fill_column_with(int x, int z, int y_min, int y_max, BlockAt &&block_at)
	{
		if (y_min > world_editor::world_max_y())
			return;
		const int chunk_x = x >> 4, chunk_z = z >> 4;
		auto &chunk = get_or_create_region(chunk_x >> 5, chunk_z >> 5)
							  .get_or_create_chunk(chunk_x & 31, chunk_z & 31);
		const int local_x = x & 15, local_z = z & 15;
		const int last_y =
				std::clamp(y_max, world_editor::min_y(), world_editor::world_max_y());
		int y = std::clamp(y_min, world_editor::min_y(), world_editor::world_max_y());
		while (y <= last_y) {
			auto &section = chunk.sections[y >> 4];
			const int section_top = std::min(last_y, y | 15);
			for (; y <= section_top; ++y) {
				const auto index = section_index(local_x, y & 15, local_z);
				const Block block = block_at(y);
				if (section.storage.get(index).id() == block_definitions::AIR.id())
					section.set_index(index, block);
			}
		}
	}
	void fill_column(
			int x, int z, int y_min, int y_max, Block b, bool skip_existing = false)
	{
		if (y_min > world_editor::world_max_y())
			return;
		const int first_y =
				std::clamp(y_min, world_editor::min_y(), world_editor::world_max_y());
		const int last_y =
				std::clamp(y_max, world_editor::min_y(), world_editor::world_max_y());
		if (first_y > last_y)
			return;
		const int chunk_x = x >> 4, chunk_z = z >> 4;
		auto &chunk = get_or_create_region(chunk_x >> 5, chunk_z >> 5)
							  .get_or_create_chunk(chunk_x & 31, chunk_z & 31);
		const int local_x = x & 15, local_z = z & 15;
		for (int y = first_y; y <= last_y;) {
			auto &section = chunk.sections[y >> 4];
			const int section_top = std::min(last_y, y | 15);
			for (; y <= section_top; ++y) {
				const auto index = section_index(local_x, y & 15, local_z);
				if (!skip_existing ||
						section.storage.get(index).id() == block_definitions::AIR.id())
					section.set_index(index, b);
			}
		}
	}
	bool bulk_fill_chunk_sections_below(
			int chunk_x, int chunk_z, int section_y_min, int section_y_max, Block b)
	{
		if (section_y_max < section_y_min)
			return true;
		auto &c = get_or_create_region(chunk_x >> 5, chunk_z >> 5)
						  .get_or_create_chunk(chunk_x & 31, chunk_z & 31);
		bool clean = true;
		for (int sy = section_y_min; sy <= section_y_max; ++sy) {
			auto &s = c.sections[sy];
			bool empty = s.properties.empty() && s.nbt_properties.empty() &&
						 s.storage.uniform() &&
						 s.storage.get(0).id() == block_definitions::AIR.id();
			if (empty)
				s.storage.fill(b);
			else
				clean = false;
		}
		return clean;
	}
	std::uint64_t content_hash() const
	{
		std::uint64_t h = 1469598103934665603ULL;
		for (const auto &rk : regions) {
			h ^= rk.first;
			h *= 1099511628211ULL;
			for (const auto &ck : rk.second.chunks) {
				h ^= ck.first;
				h *= 1099511628211ULL;
				for (const auto &sk : ck.second.sections) {
					h ^= sk.first;
					h *= 1099511628211ULL;
					for (const auto &b : sk.second.storage.materialize()) {
						h ^= b.id();
						h *= 1099511628211ULL;
					}
				}
			}
		}
		return h;
	}
	std::uint64_t region_content_hash(int rx, int rz) const
	{
		auto *r = get_region(rx, rz);
		if (!r)
			return 0;
		std::uint64_t h = 1469598103934665603ULL;
		h ^= static_cast<std::uint32_t>(rx);
		h *= 1099511628211ULL;
		h ^= static_cast<std::uint32_t>(rz);
		h *= 1099511628211ULL;
		for (const auto &ck : r->chunks) {
			h ^= ck.first;
			h *= 1099511628211ULL;
			for (const auto &sk : ck.second.sections) {
				h ^= sk.first;
				h *= 1099511628211ULL;
				for (const auto &b : sk.second.storage.materialize()) {
					h ^= b.id();
					h *= 1099511628211ULL;
				}
			}
		}
		return h;
	}
	void compact()
	{
		std::vector<RegionToModify *> pending;
		pending.reserve(regions.size());
		for (auto &region : regions)
			pending.push_back(&region.second);
		if (pending.size() < 2) {
			for (auto *region : pending)
				region->compact_sections();
			return;
		}
		const auto available = std::max(1u, std::thread::hardware_concurrency());
		const auto workers = std::min<std::size_t>({pending.size(), available, 16});
		std::atomic<std::size_t> next{0};
		std::vector<std::exception_ptr> failures(workers);
		std::vector<std::thread> threads;
		threads.reserve(workers - 1);
		auto compact_regions = [&](std::size_t worker) {
			try {
				for (auto index = next.fetch_add(1, std::memory_order_relaxed);
						index < pending.size();
						index = next.fetch_add(1, std::memory_order_relaxed))
					pending[index]->compact_sections();
			} catch (...) {
				failures[worker] = std::current_exception();
			}
		};
		try {
			for (std::size_t worker = 1; worker < workers; ++worker)
				threads.emplace_back(compact_regions, worker);
		} catch (...) {
			const auto launch_failure = std::current_exception();
			compact_regions(0);
			for (auto &thread : threads)
				thread.join();
			std::rethrow_exception(launch_failure);
		}
		compact_regions(0);
		for (auto &thread : threads)
			thread.join();
		for (const auto &failure : failures)
			if (failure)
				std::rethrow_exception(failure);
	}
	void prune_empty()
	{
		for (auto it = regions.begin(); it != regions.end();) {
			it->second.prune_empty_chunks();
			if (it->second.empty())
				it = regions.erase(it);
			else
				++it;
		}
	}
	std::array<int, 6> occupied_bounds() const
	{
		std::array<int, 6> b{0, 0, 0, 0, 0, 0};
		bool found = false;
		for_each_non_air([&](int x, int y, int z, Block) {
			if (!found) {
				b = {x, y, z, x, y, z};
				found = true;
			} else {
				b[0] = std::min(b[0], x);
				b[1] = std::min(b[1], y);
				b[2] = std::min(b[2], z);
				b[3] = std::max(b[3], x);
				b[4] = std::max(b[4], y);
				b[5] = std::max(b[5], z);
			}
		});
		return b;
	}
	void fill_chunk(int chunk_x, int chunk_z, int min_y, int max_y, Block b)
	{
		if (min_y > world_editor::world_max_y())
			return;
		min_y = std::clamp(min_y, world_editor::min_y(), world_editor::world_max_y());
		max_y = std::clamp(max_y, world_editor::min_y(), world_editor::world_max_y());
		if (min_y > max_y)
			return;
		for (int z = 0; z < 16; ++z)
			for (int x = 0; x < 16; ++x)
				fill_column(chunk_x * 16 + x, chunk_z * 16 + z, min_y, max_y, b, false);
	}
	void fill_box(int min_x, int min_y, int min_z, int max_x, int max_y, int max_z,
			Block b, bool skip_existing = false)
	{
		if (min_y > world_editor::world_max_y())
			return;
		min_y = std::clamp(min_y, world_editor::min_y(), world_editor::world_max_y());
		max_y = std::clamp(max_y, world_editor::min_y(), world_editor::world_max_y());
		if (min_x > max_x || min_y > max_y || min_z > max_z)
			return;
		for (int z = min_z; z <= max_z; ++z)
			for (int x = min_x; x <= max_x; ++x)
				fill_column(x, z, min_y, max_y, b, skip_existing);
	}
	void set_box_if_empty(
			int min_x, int min_y, int min_z, int max_x, int max_y, int max_z, Block b)
	{
		fill_box(min_x, min_y, min_z, max_x, max_y, max_z, b, true);
	}
	std::size_t replace_block(Block from, Block to)
	{
		std::size_t n = 0;
		for (auto &rk : regions)
			for (auto &ck : rk.second.chunks)
				for (auto &sk : ck.second.sections) {
					auto vals = sk.second.storage.materialize();
					for (std::size_t i = 0; i < vals.size(); ++i)
						if (vals[i].id() == from.id()) {
							sk.second.set_index(i, to);
							++n;
						}
				}
		return n;
	}
	std::size_t count_non_air_box(
			int min_x, int min_y, int min_z, int max_x, int max_y, int max_z) const
	{
		std::size_t n = 0;
		min_y = std::clamp(min_y, world_editor::min_y(), world_editor::world_max_y());
		max_y = std::clamp(max_y, world_editor::min_y(), world_editor::world_max_y());
		for (int z = min_z; z <= max_z; ++z)
			for (int x = min_x; x <= max_x; ++x)
				for (int y = min_y; y <= max_y; ++y) {
					auto b = get_block(x, y, z);
					if (b && b->id() != block_definitions::AIR.id())
						++n;
				}
		return n;
	}
	void clear_box(int min_x, int min_y, int min_z, int max_x, int max_y, int max_z)
	{
		fill_box(min_x, min_y, min_z, max_x, max_y, max_z, block_definitions::AIR, false);
		prune_empty();
	}
	std::vector<int> column_heights(
			int min_x, int min_z, int max_x, int max_z, int min_y, int max_y) const
	{
		std::vector<int> out;
		min_y = std::clamp(min_y, world_editor::min_y(), world_editor::world_max_y());
		max_y = std::clamp(max_y, world_editor::min_y(), world_editor::world_max_y());
		for (int z = min_z; z <= max_z; ++z)
			for (int x = min_x; x <= max_x; ++x) {
				int h = min_y - 1;
				for (int y = max_y; y >= min_y; --y) {
					auto b = get_block(x, y, z);
					if (b && b->id() != block_definitions::AIR.id()) {
						h = y;
						break;
					}
				}
				out.push_back(h);
			}
		return out;
	}
	WorldToModify extract_region(int rx, int rz) const
	{
		WorldToModify out;
		auto *r = get_region(rx, rz);
		if (!r)
			return out;
		out.regions.emplace(RegionToModify::key(rx, rz), *r);
		return out;
	}
	void insert_region(
			int rx, int rz, const RegionToModify &region, bool overwrite = true)
	{
		auto &dst = get_or_create_region(rx, rz);
		for (const auto &ck : region.chunks) {
			auto &dc = dst.chunks[ck.first];
			for (const auto &sk : ck.second.sections) {
				auto &ds = dc.sections[sk.first];
				if (overwrite)
					ds = sk.second;
				else
					ds.merge_air_only(sk.second);
			}
			merge_chunk_data(dc, ck.second, overwrite);
		}
	}
	bool transfer_region_to(WorldToModify &dst, int rx, int rz, bool erase_after = true)
	{
		auto it = regions.find(RegionToModify::key(rx, rz));
		if (it == regions.end())
			return false;
		dst.insert_region(rx, rz, it->second, true);
		if (erase_after)
			regions.erase(it);
		return true;
	}
	std::vector<std::pair<int, int>> occupied_regions(
			int min_x, int min_z, int max_x, int max_z) const
	{
		auto all = region_keys();
		std::vector<std::pair<int, int>> out;
		for (auto [rx, rz] : all) {
			int x0 = rx * 512, z0 = rz * 512;
			if (x0 + 511 >= min_x && x0 <= max_x && z0 + 511 >= min_z && z0 <= max_z)
				out.emplace_back(rx, rz);
		}
		return out;
	}
	bool intersects_region(
			int rx, int rz, int min_x, int min_z, int max_x, int max_z) const
	{
		int x0 = rx * 512, z0 = rz * 512;
		return x0 + 511 >= min_x && x0 <= max_x && z0 + 511 >= min_z && z0 <= max_z;
	}
	bool occupied_at(int x, int y, int z) const
	{
		auto b = get_block(x, y, z);
		return b && b->id() != block_definitions::AIR.id();
	}
	std::vector<std::tuple<int, int, int>> chunk_keys() const
	{
		std::vector<std::tuple<int, int, int>> out;
		for (const auto &rk : regions) {
			int rx = key_x(rk.first), rz = key_z(rk.first);
			for (const auto &ck : rk.second.chunks) {
				int kx = key_x(ck.first), kz = key_z(ck.first);
				out.emplace_back(rx * 32 + kx, rz * 32 + kz,
						static_cast<int>(ck.second.sections.size()));
			}
		}
		std::sort(out.begin(), out.end());
		return out;
	}
	void merge_intersecting(WorldToModify &&other, int min_x, int min_z, int max_x,
			int max_z, bool erase_outside = false)
	{
		for (auto it = other.regions.begin(); it != other.regions.end();) {
			int rx = key_x(it->first), rz = key_z(it->first);
			int x0 = rx * 512, z0 = rz * 512;
			bool hit =
					x0 + 511 >= min_x && x0 <= max_x && z0 + 511 >= min_z && z0 <= max_z;
			if (hit) {
				insert_region(rx, rz, it->second, true);
				it = other.regions.erase(it);
			} else if (erase_outside)
				it = other.regions.erase(it);
			else
				++it;
		}
	}
	std::size_t block_count() const
	{
		std::size_t n = 0;
		for (const auto &rk : regions)
			for (const auto &ck : rk.second.chunks)
				for (const auto &sk : ck.second.sections)
					n += sk.second.storage.size();
		return n;
	}
	std::size_t estimated_bytes() const
	{
		std::size_t n = 0;
		for (const auto &rk : regions)
			for (const auto &ck : rk.second.chunks)
				for (const auto &sk : ck.second.sections)
					n += sizeof(SectionToModify) + sk.second.storage.resident_bytes();
		return n;
	}
	std::optional<std::pair<int, int>> smallest_region() const
	{
		if (regions.empty())
			return std::nullopt;
		auto it = regions.begin();
		std::size_t best = SIZE_MAX;
		std::pair<int, int> key{key_x(it->first), key_z(it->first)};
		for (const auto &r : regions) {
			std::size_t n = 0;
			for (const auto &c : r.second.chunks)
				for (const auto &s : c.second.sections)
					n += s.second.storage.resident_bytes();
			if (n < best) {
				best = n;
				key = {key_x(r.first), key_z(r.first)};
			}
		}
		return key;
	}
	std::size_t evict_until(std::size_t target_bytes,
			const std::function<void(int, int, const RegionToModify &)> &flush)
	{
		std::size_t removed = 0;
		while (estimated_bytes() > target_bytes && !regions.empty()) {
			auto key = smallest_region();
			if (!key)
				break;
			auto it = regions.find(RegionToModify::key(key->first, key->second));
			if (it == regions.end())
				break;
			flush(key->first, key->second, it->second);
			removed += it->second.chunk_count();
			regions.erase(it);
		}
		return removed;
	}
	std::size_t evict_farthest(std::size_t target_bytes, int center_rx, int center_rz,
			const std::function<void(int, int, const RegionToModify &)> &flush)
	{
		std::size_t removed = 0;
		while (estimated_bytes() > target_bytes && !regions.empty()) {
			auto it = regions.begin();
			long long best = -1;
			for (auto jt = regions.begin(); jt != regions.end(); ++jt) {
				long long dx = key_x(jt->first) - center_rx,
						  dz = key_z(jt->first) - center_rz, d = dx * dx + dz * dz;
				if (d > best) {
					best = d;
					it = jt;
				}
			}
			int rx = key_x(it->first), rz = key_z(it->first);
			flush(rx, rz, it->second);
			removed += it->second.chunk_count();
			regions.erase(it);
		}
		return removed;
	}
	WorldToModify snapshot() const { return *this; }
	void restore(WorldToModify snapshot_state) { regions.swap(snapshot_state.regions); }
	void swap_state(WorldToModify &other) noexcept { regions.swap(other.regions); }
	std::uint64_t section_hash(const SectionToModify &s) const
	{
		std::uint64_t h = 1469598103934665603ULL;
		for (const auto &b : s.storage.materialize()) {
			h ^= b.id();
			h *= 1099511628211ULL;
		}
		return h;
	}
	std::uint64_t chunk_hash(const ChunkToModify &c) const
	{
		std::uint64_t h = 1469598103934665603ULL;
		for (const auto &s : c.sections) {
			h ^= static_cast<std::uint8_t>(s.first);
			h *= 1099511628211ULL;
			h ^= section_hash(s.second);
			h *= 1099511628211ULL;
		}
		return h;
	}
	std::vector<std::pair<int, int>> changed_regions(const WorldToModify &other) const
	{
		std::vector<std::pair<int, int>> out;
		auto keys = region_keys();
		auto ok = other.region_keys();
		keys.insert(keys.end(), ok.begin(), ok.end());
		std::sort(keys.begin(), keys.end());
		keys.erase(std::unique(keys.begin(), keys.end()), keys.end());
		for (auto [rx, rz] : keys)
			if (region_content_hash(rx, rz) != other.region_content_hash(rx, rz))
				out.emplace_back(rx, rz);
		return out;
	}
	void apply_region_snapshot(const WorldToModify &snapshot_state,
			const std::vector<std::pair<int, int>> &keys)
	{
		for (auto [rx, rz] : keys) {
			erase_region(rx, rz);
			if (auto *r = snapshot_state.get_region(rx, rz))
				insert_region(rx, rz, *r, true);
		}
	}
	void clear_regions(const std::vector<std::pair<int, int>> &keys)
	{
		for (auto [rx, rz] : keys)
			erase_region(rx, rz);
	}
	void merge_changed(const WorldToModify &other)
	{
		for (auto [rx, rz] : changed_regions(other)) {
			if (auto *r = other.get_region(rx, rz))
				insert_region(rx, rz, *r, true);
			else
				erase_region(rx, rz);
		}
	}
	std::vector<std::tuple<int, int, std::size_t>> region_sizes() const
	{
		std::vector<std::tuple<int, int, std::size_t>> out;
		for (const auto &r : regions) {
			std::size_t n = 0;
			for (const auto &c : r.second.chunks)
				for (const auto &s : c.second.sections)
					n += s.second.storage.resident_bytes();
			out.emplace_back(key_x(r.first), key_z(r.first), n);
		}
		std::sort(out.begin(), out.end(), [](const auto &a, const auto &b) {
			return std::get<2>(a) > std::get<2>(b);
		});
		return out;
	}
	std::vector<std::pair<int, int>> select_regions(std::size_t max_count) const
	{
		auto sizes = region_sizes();
		if (sizes.size() > max_count)
			sizes.resize(max_count);
		std::vector<std::pair<int, int>> out;
		for (auto &e : sizes)
			out.emplace_back(std::get<0>(e), std::get<1>(e));
		return out;
	}
	void for_each_region_mut(const std::function<void(int, int, RegionToModify &)> &fn)
	{
		for (auto &r : regions)
			fn(key_x(r.first), key_z(r.first), r.second);
	}
	void for_each_section_mut(
			const std::function<void(int, int, int, SectionToModify &)> &fn)
	{
		for (auto &r : regions) {
			int rx = key_x(r.first), rz = key_z(r.first);
			for (auto &c : r.second.chunks) {
				int cx = rx * 32 + key_x(c.first), cz = rz * 32 + key_z(c.first);
				for (auto &s : c.second.sections)
					fn(cx, cz, s.first, s.second);
			}
		}
	}
	void for_each_section_range_mut(int min_x, int min_z, int max_x, int max_z,
			const std::function<void(int, int, int, SectionToModify &)> &fn)
	{
		for (auto &r : regions) {
			int rx = key_x(r.first), rz = key_z(r.first);
			if (!intersects_region(rx, rz, min_x, min_z, max_x, max_z))
				continue;
			for (auto &c : r.second.chunks) {
				int cx = rx * 32 + key_x(c.first), cz = rz * 32 + key_z(c.first);
				if (cx * 16 + 15 < min_x || cx * 16 > max_x || cz * 16 + 15 < min_z ||
						cz * 16 > max_z)
					continue;
				for (auto &s : c.second.sections)
					fn(cx, cz, s.first, s.second);
			}
		}
	}
	void clear_sections_below(int section_y_max)
	{
		for (auto &r : regions)
			for (auto &c : r.second.chunks)
				for (auto it = c.second.sections.begin(); it != c.second.sections.end();)
					if (it->first <= section_y_max)
						it = c.second.sections.erase(it);
					else
						++it;
		prune_empty();
	}
	void clear_sections_above(int section_y_min)
	{
		for (auto &r : regions)
			for (auto &c : r.second.chunks)
				for (auto it = c.second.sections.begin(); it != c.second.sections.end();)
					if (it->first >= section_y_min)
						it = c.second.sections.erase(it);
					else
						++it;
		prune_empty();
	}
	void normalize_range(int min_x, int min_z, int max_x, int max_z)
	{
		for_each_section_range_mut(min_x, min_z, max_x, max_z,
				[](int, int, int, SectionToModify &s) { s.compact(); });
		prune_empty();
	}
	std::size_t replace_box(int min_x, int min_y, int min_z, int max_x, int max_y,
			int max_z, Block from, Block to)
	{
		std::size_t n = 0;
		for (int z = min_z; z <= max_z; ++z)
			for (int x = min_x; x <= max_x; ++x)
				for (int y = std::max(min_y, world_editor::min_y());
						y <= std::min(max_y, world_editor::world_max_y()); ++y) {
					auto b = get_block(x, y, z);
					if (b && b->id() == from.id()) {
						set_block(x, y, z, to);
						++n;
					}
				}
		return n;
	}
	void transform_box(int min_x, int min_y, int min_z, int max_x, int max_y, int max_z,
			const std::function<Block(Block)> &fn)
	{
		for (int z = min_z; z <= max_z; ++z)
			for (int x = min_x; x <= max_x; ++x)
				for (int y = std::max(min_y, world_editor::min_y());
						y <= std::min(max_y, world_editor::world_max_y()); ++y) {
					auto b = get_block(x, y, z);
					if (b)
						set_block(x, y, z, fn(*b));
				}
		prune_empty();
	}
	void copy_box(const WorldToModify &src, int min_x, int min_y, int min_z, int max_x,
			int max_y, int max_z, int dx, int dy, int dz, bool skip_air = true)
	{
		for (int z = min_z; z <= max_z; ++z)
			for (int x = min_x; x <= max_x; ++x)
				for (int y = std::max(min_y, world_editor::min_y());
						y <= std::min(max_y, world_editor::world_max_y()); ++y) {
					auto b = src.get_block_with_properties(x, y, z);
					if (!b || (skip_air && b->block.id() == block_definitions::AIR.id()))
						continue;
					set_block_with_properties(x + dx, y + dy, z + dz, *b);
				}
	}
	void copy_box_mirror_x(const WorldToModify &src, int min_x, int min_y, int min_z,
			int max_x, int max_y, int max_z, int dst_x, int dst_y, int dst_z,
			bool skip_air = true)
	{
		for (int z = min_z; z <= max_z; ++z)
			for (int x = min_x; x <= max_x; ++x)
				for (int y = std::max(min_y, world_editor::min_y());
						y <= std::min(max_y, world_editor::world_max_y()); ++y) {
					auto b = src.get_block_with_properties(x, y, z);
					if (!b || (skip_air && b->block.id() == block_definitions::AIR.id()))
						continue;
					set_block_with_properties(dst_x + (max_x - x), dst_y + (y - min_y),
							dst_z + (z - min_z), *b);
				}
	}
	void copy_box_rotate_y(const WorldToModify &src, int min_x, int min_y, int min_z,
			int max_x, int max_y, int max_z, int dst_x, int dst_y, int dst_z,
			bool skip_air = true)
	{
		for (int z = min_z; z <= max_z; ++z)
			for (int x = min_x; x <= max_x; ++x)
				for (int y = std::max(min_y, world_editor::min_y());
						y <= std::min(max_y, world_editor::world_max_y()); ++y) {
					auto b = src.get_block_with_properties(x, y, z);
					if (!b || (skip_air && b->block.id() == block_definitions::AIR.id()))
						continue;
					set_block_with_properties(dst_x + (z - min_z), dst_y + (y - min_y),
							dst_z + (max_x - x), *b);
				}
	}
	void copy_box_mirror_z(const WorldToModify &src, int min_x, int min_y, int min_z,
			int max_x, int max_y, int max_z, int dst_x, int dst_y, int dst_z,
			bool skip_air = true)
	{
		for (int z = min_z; z <= max_z; ++z)
			for (int x = min_x; x <= max_x; ++x)
				for (int y = std::max(min_y, world_editor::min_y());
						y <= std::min(max_y, world_editor::world_max_y()); ++y) {
					auto b = src.get_block_with_properties(x, y, z);
					if (!b || (skip_air && b->block.id() == block_definitions::AIR.id()))
						continue;
					set_block_with_properties(dst_x + (x - min_x), dst_y + (y - min_y),
							dst_z + (max_z - z), *b);
				}
	}
	void copy_box_rotate_180(const WorldToModify &src, int min_x, int min_y, int min_z,
			int max_x, int max_y, int max_z, int dst_x, int dst_y, int dst_z,
			bool skip_air = true)
	{
		for (int z = min_z; z <= max_z; ++z)
			for (int x = min_x; x <= max_x; ++x)
				for (int y = std::max(min_y, world_editor::min_y());
						y <= std::min(max_y, world_editor::world_max_y()); ++y) {
					auto b = src.get_block_with_properties(x, y, z);
					if (!b || (skip_air && b->block.id() == block_definitions::AIR.id()))
						continue;
					set_block_with_properties(dst_x + (max_x - x), dst_y + (y - min_y),
							dst_z + (max_z - z), *b);
				}
	}
	void copy_box_transform(const WorldToModify &src, int min_x, int min_y, int min_z,
			int max_x, int max_y, int max_z, int dst_x, int dst_y, int dst_z,
			int quarter_turns, bool mirror_x = false, bool mirror_z = false,
			bool skip_air = true)
	{
		quarter_turns = ((quarter_turns % 4) + 4) % 4;
		for (int z = min_z; z <= max_z; ++z)
			for (int x = min_x; x <= max_x; ++x)
				for (int y = std::max(min_y, world_editor::min_y());
						y <= std::min(max_y, world_editor::world_max_y()); ++y) {
					auto b = src.get_block_with_properties(x, y, z);
					if (!b || (skip_air && b->block.id() == block_definitions::AIR.id()))
						continue;
					int a = x - min_x, c = z - min_z;
					if (mirror_x)
						a = max_x - min_x - a;
					if (mirror_z)
						c = max_z - min_z - c;
					int ox = 0, oz = 0;
					switch (quarter_turns) {
					case 1:
						ox = c;
						oz = max_x - min_x - a;
						break;
					case 2:
						ox = max_x - min_x - a;
						oz = max_z - min_z - c;
						break;
					case 3:
						ox = max_z - min_z - c;
						oz = a;
						break;
					default:
						ox = a;
						oz = c;
					}
					set_block_with_properties(
							dst_x + ox, dst_y + (y - min_y), dst_z + oz, *b);
				}
	}
	std::array<int, 6> transformed_bounds(int width, int height, int depth, int dst_x,
			int dst_y, int dst_z, int quarter_turns) const
	{
		quarter_turns = ((quarter_turns % 4) + 4) % 4;
		int w = (quarter_turns % 2) ? depth : width,
			d = (quarter_turns % 2) ? width : depth;
		return {dst_x, dst_y, dst_z, dst_x + w - 1, dst_y + height - 1, dst_z + d - 1};
	}
	bool box_in_world(
			int min_x, int min_y, int min_z, int max_x, int max_y, int max_z) const
	{
		return min_x <= max_x && min_z <= max_z && min_y <= max_y &&
			   max_y >= world_editor::min_y() && min_y <= world_editor::world_max_y();
	}
	void copy_box_transform_clipped(const WorldToModify &src, int min_x, int min_y,
			int min_z, int max_x, int max_y, int max_z, int dst_x, int dst_y, int dst_z,
			int quarter_turns, bool mirror_x = false, bool mirror_z = false,
			bool skip_air = true)
	{
		quarter_turns = ((quarter_turns % 4) + 4) % 4;
		for (int z = min_z; z <= max_z; ++z)
			for (int x = min_x; x <= max_x; ++x)
				for (int y = min_y; y <= max_y; ++y) {
					int a = x - min_x, c = z - min_z;
					if (mirror_x)
						a = max_x - min_x - a;
					if (mirror_z)
						c = max_z - min_z - c;
					int ox = 0, oz = 0;
					switch (quarter_turns) {
					case 1:
						ox = c;
						oz = max_x - min_x - a;
						break;
					case 2:
						ox = max_x - min_x - a;
						oz = max_z - min_z - c;
						break;
					case 3:
						ox = max_z - min_z - c;
						oz = a;
						break;
					default:
						ox = a;
						oz = c;
					}
					int wy = dst_y + (y - min_y);
					if (wy < world_editor::min_y() || wy > world_editor::world_max_y())
						continue;
					auto b = src.get_block_with_properties(x, y, z);
					if (!b || (skip_air && b->block.id() == block_definitions::AIR.id()))
						continue;
					set_block_with_properties(dst_x + ox, wy, dst_z + oz, *b);
				}
	}
	std::size_t copy_box_transform_count(const WorldToModify &src, int min_x, int min_y,
			int min_z, int max_x, int max_y, int max_z, int dst_x, int dst_y, int dst_z,
			int quarter_turns, bool mirror_x = false, bool mirror_z = false,
			bool skip_air = true)
	{
		std::size_t before = stats().non_air;
		copy_box_transform_clipped(src, min_x, min_y, min_z, max_x, max_y, max_z, dst_x,
				dst_y, dst_z, quarter_turns, mirror_x, mirror_z, skip_air);
		return stats().non_air >= before ? stats().non_air - before : 0;
	}
	std::pair<std::size_t, std::size_t> copy_box_transform_if_empty(
			const WorldToModify &src, int min_x, int min_y, int min_z, int max_x,
			int max_y, int max_z, int dst_x, int dst_y, int dst_z, int quarter_turns,
			bool mirror_x = false, bool mirror_z = false)
	{
		quarter_turns = ((quarter_turns % 4) + 4) % 4;
		std::size_t placed = 0, skipped = 0;
		for (int z = min_z; z <= max_z; ++z)
			for (int x = min_x; x <= max_x; ++x)
				for (int y = min_y; y <= max_y; ++y) {
					int a = x - min_x, c = z - min_z;
					if (mirror_x)
						a = max_x - min_x - a;
					if (mirror_z)
						c = max_z - min_z - c;
					int ox = 0, oz = 0;
					switch (quarter_turns) {
					case 1:
						ox = c;
						oz = max_x - min_x - a;
						break;
					case 2:
						ox = max_x - min_x - a;
						oz = max_z - min_z - c;
						break;
					case 3:
						ox = max_z - min_z - c;
						oz = a;
						break;
					default:
						ox = a;
						oz = c;
					}
					int wy = dst_y + y - min_y;
					auto b = src.get_block_with_properties(x, y, z);
					if (!b || b->block.id() == block_definitions::AIR.id() ||
							wy < world_editor::min_y() ||
							wy > world_editor::world_max_y())
						continue;
					if (occupied_at(dst_x + ox, wy, dst_z + oz)) {
						++skipped;
						continue;
					}
					set_block_with_properties(dst_x + ox, wy, dst_z + oz, *b);
					++placed;
				}
		return {placed, skipped};
	}
	std::pair<std::size_t, std::size_t> copy_box_mode(const WorldToModify &src, int min_x,
			int min_y, int min_z, int max_x, int max_y, int max_z, int dst_x, int dst_y,
			int dst_z, int quarter_turns, PlacementMode mode)
	{
		quarter_turns = ((quarter_turns % 4) + 4) % 4;
		std::size_t placed = 0, skipped = 0;
		for (int z = min_z; z <= max_z; ++z)
			for (int x = min_x; x <= max_x; ++x)
				for (int y = min_y; y <= max_y; ++y) {
					auto b = src.get_block_with_properties(x, y, z);
					if (!b || b->block.id() == block_definitions::AIR.id())
						continue;
					int a = x - min_x, c = z - min_z, ox = 0, oz = 0;
					switch (quarter_turns) {
					case 1:
						ox = c;
						oz = max_x - min_x - a;
						break;
					case 2:
						ox = max_x - min_x - a;
						oz = max_z - min_z - c;
						break;
					case 3:
						ox = max_z - min_z - c;
						oz = a;
						break;
					default:
						ox = a;
						oz = c;
					}
					int wy = dst_y + y - min_y;
					if (wy < world_editor::min_y() || wy > world_editor::world_max_y()) {
						++skipped;
						continue;
					}
					auto old = get_block(dst_x + ox, wy, dst_z + oz);
					bool occupied = old && old->id() != block_definitions::AIR.id();
					if ((mode == PlacementMode::OnlyAir && occupied) ||
							(mode == PlacementMode::OnlyNonAir && !occupied)) {
						++skipped;
						continue;
					}
					set_block_with_properties(dst_x + ox, wy, dst_z + oz, *b);
					++placed;
				}
		return {placed, skipped};
	}
	bool validate() const
	{
		for (const auto &r : regions)
			for (const auto &c : r.second.chunks)
				for (const auto &s : c.second.sections) {
					if (s.second.storage.size() != SECTION_VOLUME)
						return false;
					for (const auto &block : s.second.storage.materialize())
						if (block.id() > MAX_BLOCK_ID)
							return false;
				}
		return true;
	}
	void normalize()
	{
		for_each_section_mut([](int, int, int, SectionToModify &s) { s.compact(); });
		prune_empty();
	}
	SectionToModify *section_at(int x, int y, int z)
	{
		int cx = x >> 4, cz = z >> 4;
		auto &r = get_or_create_region(cx >> 5, cz >> 5);
		return &r.get_or_create_chunk(cx & 31, cz & 31).section(y);
	}
	const SectionToModify *section_at(int x, int y, int z) const
	{
		int cx = x >> 4, cz = z >> 4;
		auto *r = get_region(cx >> 5, cz >> 5);
		if (!r)
			return nullptr;
		auto *c = r->get_chunk(cx & 31, cz & 31);
		return c ? c->find_section(y) : nullptr;
	}
	std::array<int, 6> chunk_bounds(int cx, int cz,
			int min_y_value = world_editor::min_y(),
			int max_y = world_editor::world_max_y()) const
	{
		return {cx * 16, min_y_value, cz * 16, cx * 16 + 15,
				std::clamp(max_y, world_editor::min_y(), world_editor::world_max_y()),
				cz * 16 + 15};
	}
	void transform_blocks(const std::function<Block(Block)> &fn)
	{
		for (auto &rk : regions)
			for (auto &ck : rk.second.chunks)
				for (auto &sk : ck.second.sections) {
					auto vals = sk.second.storage.materialize();
					for (std::size_t i = 0; i < vals.size(); ++i)
						sk.second.set_index(i, fn(vals[i]));
				}
		prune_empty();
	}
	std::vector<std::pair<int, int>> region_keys() const
	{
		std::vector<std::pair<int, int>> out;
		out.reserve(regions.size());
		for (const auto &r : regions)
			out.emplace_back(key_x(r.first), key_z(r.first));
		std::sort(out.begin(), out.end());
		return out;
	}
	bool erase_region(int rx, int rz)
	{
		return regions.erase(RegionToModify::key(rx, rz)) != 0;
	}
	std::size_t region_count() const { return regions.size(); }
	Stats stats() const
	{
		Stats s;
		s.regions = regions.size();
		for (const auto &rk : regions) {
			s.chunks += rk.second.chunks.size();
			for (const auto &ck : rk.second.chunks) {
				s.sections += ck.second.sections.size();
				for (const auto &sk : ck.second.sections)
					for (const auto &b : sk.second.storage.materialize())
						if (b.id() != block_definitions::AIR.id())
							++s.non_air;
			}
		}
		return s;
	}
	std::size_t count_block(Block needle) const
	{
		std::size_t n = 0;
		for (const auto &rk : regions)
			for (const auto &ck : rk.second.chunks)
				for (const auto &sk : ck.second.sections)
					for (const auto &b : sk.second.storage.materialize())
						if (b.id() == needle.id())
							++n;
		return n;
	}
	void clear() { regions.clear(); }
	// fm: Rust's div_euclid(512) semantics are required for negative world coordinates.
	static int world_to_region_axis(int value)
	{
		const long long wide = value;
		return static_cast<int>(wide >= 0 ? wide / 512 : -((-wide + 511) / 512));
	}
	static std::pair<int, int> world_to_region(int x, int z)
	{
		return {world_to_region_axis(x), world_to_region_axis(z)};
	}
	static int world_to_chunk_axis(int value)
	{
		const long long wide = value;
		return static_cast<int>(wide >= 0 ? wide / 16 : -((-wide + 15) / 16));
	}
	static int local_block_axis(int value)
	{
		const int remainder = value % 16;
		return remainder < 0 ? remainder + 16 : remainder;
	}
	static std::pair<int, int> world_to_chunk(int x, int z)
	{
		return {world_to_chunk_axis(x), world_to_chunk_axis(z)};
	}
	static std::pair<int, int> local_block(int x, int z)
	{
		return {local_block_axis(x), local_block_axis(z)};
	}
	void for_each_non_air(const std::function<void(int, int, int, Block)> &fn) const
	{
		for (const auto &rk : regions) {
			int rx = key_x(rk.first), rz = key_z(rk.first);
			for (const auto &ck : rk.second.chunks) {
				int lx = key_x(ck.first), lz = key_z(ck.first);
				int bx = rx * 512 + lx * 16, bz = rz * 512 + lz * 16;
				for (const auto &sk : ck.second.sections) {
					auto vals = sk.second.storage.materialize();
					for (int y = 0; y < 16; ++y)
						for (int z = 0; z < 16; ++z)
							for (int x = 0; x < 16; ++x) {
								Block b = vals[(y << 8) | (z << 4) | x];
								if (b.id() != block_definitions::AIR.id())
									fn(bx + x, sk.first * 16 + y, bz + z, b);
							}
				}
			}
		}
	}
	void for_each_region(
			int rx, int rz, const std::function<void(const RegionToModify &)> &fn) const
	{
		if (auto *r = get_region(rx, rz))
			fn(*r);
	}
	static int key_x(std::uint64_t k)
	{
		return static_cast<int>(static_cast<std::uint32_t>(k >> 32));
	}
	static int key_z(std::uint64_t k)
	{
		return static_cast<int>(static_cast<std::uint32_t>(k));
	}
	void merge(WorldToModify &&other, int min_x, int min_z, int max_x, int max_z)
	{
		std::vector<std::uint64_t> touched;
		touched.reserve(other.regions.size() + other.cleared.size());
		for (const auto &region : other.regions)
			touched.push_back(region.first);
		for (auto &[region, cells] : other.cleared) {
			std::vector<std::array<int, 3>> owned;
			owned.reserve(cells.size());
			for (const auto &cell : cells) {
				const auto [x, y, z] = cell;
				if (x < min_x || x > max_x || z < min_z || z > max_z)
					continue;
				const auto current = other.get_block(x, y, z);
				if (!current || current->id() == block_definitions::AIR.id())
					owned.push_back(cell);
			}
			if (!owned.empty()) {
				auto &destination = cleared[region];
				destination.insert(destination.end(), owned.begin(), owned.end());
				touched.push_back(region);
			}
		}
		for (auto &rk : other.regions) {
			int rx = key_x(rk.first), rz = key_z(rk.first);
			// Do not left-shift signed negative coordinates: unlike Rust's integer
			// shifts, that is undefined in C++ and breaks tiles west/north of zero.
			const int region_min_x = rx * 512, region_min_z = rz * 512;
			const int region_max_x = region_min_x + 511;
			const int region_max_z = region_min_z + 511;
			const bool region_authoritative =
					region_min_x >= min_x && region_max_x <= max_x &&
					region_min_z >= min_z && region_max_z <= max_z;
			const bool region_outside = region_max_x < min_x || region_min_x > max_x ||
										region_max_z < min_z || region_min_z > max_z;
			for (auto &ck : rk.second.chunks) {
				int lx = key_x(ck.first), lz = key_z(ck.first);
				int base_x = region_min_x + lx * 16;
				int base_z = region_min_z + lz * 16;
				auto &destination_region = get_or_create_region(rx, rz);
				const bool chunk_authoritative =
						region_authoritative ||
						(base_x >= min_x && base_x + 15 <= max_x && base_z >= min_z &&
								base_z + 15 <= max_z);
				const bool chunk_outside = region_outside || base_x + 15 < min_x ||
										   base_x > max_x || base_z + 15 < min_z ||
										   base_z > max_z;

				// The common tile-aligned cases can merge section storage directly,
				// avoiding per-voxel world-coordinate checks. Keep the same precedence
				// as Rust: authored non-air replaces prior halo data; halo data only
				// fills air. A previously absent authored chunk can be moved wholesale.
				if (chunk_authoritative || chunk_outside) {
					auto existing = destination_region.chunks.find(ck.first);
					if (chunk_authoritative &&
							existing == destination_region.chunks.end()) {
						destination_region.chunks.emplace(ck.first, std::move(ck.second));
						continue;
					}
					auto &destination_chunk =
							existing == destination_region.chunks.end()
									? destination_region.chunks[ck.first]
									: existing->second;
					for (const auto &section : ck.second.sections) {
						auto &destination_section =
								destination_chunk.sections[section.first];
						destination_section.merge_non_air(
								section.second, chunk_authoritative);
					}
					merge_chunk_data(destination_chunk, ck.second, false);
					continue;
				}

				// Rare partial-chunk intersection: retain exact per-block clipping.
				for (auto &sk : ck.second.sections) {
					int sy = sk.first;
					auto vals = sk.second.storage.materialize();
					for (int ly = 0; ly < 16; ++ly)
						for (int lz2 = 0; lz2 < 16; ++lz2)
							for (int lx2 = 0; lx2 < 16; ++lx2) {
								auto b = vals[(ly << 8) | (lz2 << 4) | lx2];
								if (b.id() == block_definitions::AIR.id())
									continue;
								int wx = base_x + lx2, wz = base_z + lz2,
									wy = sy * 16 + ly;
								bool auth = wx >= min_x && wx <= max_x && wz >= min_z &&
											wz <= max_z;
								const auto bwp =
										sk.second.get_block_with_properties(lx2, ly, lz2);
								if (auth)
									set_block_with_properties(wx, wy, wz, bwp);
								else
									set_with_props_if_absent(wx, wy, wz, bwp);
							}
				}
				auto &destination_chunk = destination_region.get_or_create_chunk(lx, lz);
				merge_chunk_data(destination_chunk, ck.second, false);
			}
		}
		std::sort(touched.begin(), touched.end());
		touched.erase(std::unique(touched.begin(), touched.end()), touched.end());
		for (const auto region : touched) {
			const auto it = cleared.find(region);
			if (it == cleared.end())
				continue;
			for (const auto &[x, y, z] : it->second) {
				const auto current = get_block(x, y, z);
				if (current && current->id() != block_definitions::AIR.id())
					set_block(x, y, z, block_definitions::AIR);
			}
		}
	}
	std::optional<int> highest_block_between(int x, int z, int min_y, int max_y) const
	{
		min_y = std::max(min_y, world_editor::min_y());
		max_y = std::min(max_y, world_editor::world_max_y());
		if (min_y > max_y)
			return std::nullopt;
		int cx = x >> 4, cz = z >> 4;
		auto *r = get_region(cx >> 5, cz >> 5);
		if (!r)
			return std::nullopt;
		auto *c = r->get_chunk(cx & 31, cz & 31);
		if (!c)
			return std::nullopt;
		const int min_section = min_y >> 4;
		const int max_section = max_y >> 4;
		const int local_x = x & 15, local_z = z & 15;
		// Walk from the requested upper section down, matching Rust and avoiding
		// scanning every resident section in the chunk for each canopy probe.
		for (int section_y = max_section; section_y >= min_section; --section_y) {
			const auto section_it = c->sections.find(section_y);
			if (section_it == c->sections.end())
				continue;
			const auto &section = section_it->second;
			const int section_base_y = section_y * 16;
			const int from_y = std::max(min_y, section_base_y);
			const int to_y = std::min(max_y, section_base_y + 15);
			for (int y = to_y; y >= from_y; --y) {
				const auto index = section_index(local_x, y - section_base_y, local_z);
				if (section.storage.get(index).id() != block_definitions::AIR.id())
					return y;
			}
		}
		return std::nullopt;
	}
};
inline void invalidate_tiles(WorldToModify &world,
		const std::vector<std::pair<int, int>> &tiles, int tile_size)
{
	for (auto [tx, tz] : tiles) {
		auto [ox, oz] = tile_origin(tx, tz, 0, 0, tile_size);
		auto [rx0, rz0] = WorldToModify::world_to_region(ox, oz);
		auto [rx1, rz1] =
				WorldToModify::world_to_region(ox + tile_size - 1, oz + tile_size - 1);
		for (int rz = rz0; rz <= rz1; ++rz)
			for (int rx = rx0; rx <= rx1; ++rx)
				world.erase_region(rx, rz);
	}
}
inline std::vector<std::pair<int, int>> reconcile_world_plan(WorldToModify &world,
		const std::vector<TilePlan> &old_plan, const std::vector<TilePlan> &new_plan,
		int tile_size)
{
	auto removed = removed_tiles(old_plan, new_plan);
	invalidate_tiles(world, removed, tile_size);
	return removed;
}
inline std::vector<std::pair<int, int>> invalidate_changed_tiles(WorldToModify &world,
		const std::vector<TilePlan> &old_plan, const std::vector<TilePlan> &new_plan,
		int tile_size)
{
	auto changed = changed_tile_plan(old_plan, new_plan);
	std::vector<std::pair<int, int>> keys;
	for (const auto &t : changed)
		keys.emplace_back(t.x, t.z);
	invalidate_tiles(world, keys, tile_size);
	return keys;
}
inline std::vector<std::pair<int, int>> apply_tile_plan_update(WorldToModify &world,
		std::vector<TilePlan> &current, const std::vector<TilePlan> &next, int tile_size)
{
	auto removed = removed_tiles(current, next);
	auto changed = invalidate_changed_tiles(world, current, next, tile_size);
	for (auto t : removed)
		if (std::find(changed.begin(), changed.end(), t) == changed.end())
			changed.push_back(t);
	reconcile_tile_plan(current, next);
	return changed;
}
inline std::vector<std::pair<int, int>> affected_regions_for_tiles(
		const std::vector<std::pair<int, int>> &tiles, int tile_size)
{
	std::vector<std::pair<int, int>> out;
	for (auto [tx, tz] : tiles) {
		auto [ox, oz] = tile_origin(tx, tz, 0, 0, tile_size);
		auto [rx0, rz0] = WorldToModify::world_to_region(ox, oz);
		auto [rx1, rz1] =
				WorldToModify::world_to_region(ox + tile_size - 1, oz + tile_size - 1);
		for (int rz = rz0; rz <= rz1; ++rz)
			for (int rx = rx0; rx <= rx1; ++rx)
				out.emplace_back(rx, rz);
	}
	std::sort(out.begin(), out.end());
	out.erase(std::unique(out.begin(), out.end()), out.end());
	return out;
}
struct RegionUpdatePlan
{
	std::vector<std::pair<int, int>> tiles;
	std::vector<std::pair<int, int>> regions;
};
inline RegionUpdatePlan build_region_update_plan(const std::vector<TilePlan> &old_plan,
		const std::vector<TilePlan> &new_plan, int tile_size)
{
	RegionUpdatePlan p;
	// fm: The changed plan contains TilePlan records; updates keep coordinate keys.
	for (const auto &tile : changed_tile_plan(old_plan, new_plan))
		p.tiles.emplace_back(tile.x, tile.z);
	// ===
	for (auto t : removed_tiles(old_plan, new_plan))
		if (std::find_if(p.tiles.begin(), p.tiles.end(),
					[&](auto x) { return x == t; }) == p.tiles.end())
			p.tiles.push_back(t);
	p.regions = affected_regions_for_tiles(p.tiles, tile_size);
	return p;
}
inline RegionUpdatePlan apply_region_update_plan(WorldToModify &world,
		std::vector<TilePlan> &current, const std::vector<TilePlan> &next, int tile_size)
{
	auto p = build_region_update_plan(current, next, tile_size);
	for (auto [rx, rz] : p.regions)
		world.erase_region(rx, rz);
	reconcile_tile_plan(current, next);
	return p;
}
inline void merge_region_update(WorldToModify &world, const WorldToModify &generated,
		const RegionUpdatePlan &plan)
{
	for (auto [rx, rz] : plan.regions)
		if (auto *r = generated.get_region(rx, rz))
			world.insert_region(rx, rz, *r, true);
}
inline bool update_plan_covers(
		const RegionUpdatePlan &plan, const WorldToModify &generated)
{
	for (auto [rx, rz] : plan.regions)
		if (!generated.get_region(rx, rz))
			return false;
	return true;
}
struct RegionUpdateCheckpoint
{
	WorldToModify before;
	RegionUpdatePlan plan;
};
inline RegionUpdateCheckpoint begin_region_update(
		const WorldToModify &world, const RegionUpdatePlan &plan)
{
	return {world, plan};
}
inline bool commit_region_update(WorldToModify &world, const WorldToModify &generated,
		const RegionUpdateCheckpoint &checkpoint)
{
	if (!update_plan_covers(checkpoint.plan, generated))
		return false;
	merge_region_update(world, generated, checkpoint.plan);
	return true;
}
inline void rollback_region_update(
		WorldToModify &world, RegionUpdateCheckpoint &&checkpoint)
{
	world.restore(std::move(checkpoint.before));
}
inline bool commit_region_update_staged(WorldToModify &world,
		const WorldToModify &generated, const RegionUpdateCheckpoint &checkpoint)
{
	if (!update_plan_covers(checkpoint.plan, generated))
		return false;
	WorldToModify staged = checkpoint.before;
	merge_region_update(staged, generated, checkpoint.plan);
	world.swap_state(staged);
	return true;
}
inline std::vector<std::pair<int, int>> checkpoint_changed_regions(
		const RegionUpdateCheckpoint &checkpoint, const WorldToModify &candidate)
{
	std::vector<std::pair<int, int>> out;
	for (auto [rx, rz] : checkpoint.plan.regions)
		if (checkpoint.before.region_content_hash(rx, rz) !=
				candidate.region_content_hash(rx, rz))
			out.emplace_back(rx, rz);
	return out;
}
struct RegionCommitStats
{
	std::size_t regions = 0, blocks = 0;
};
inline RegionCommitStats region_commit_stats(
		const WorldToModify &world, const std::vector<std::pair<int, int>> &regions)
{
	RegionCommitStats s;
	for (auto [rx, rz] : regions)
		if (auto *r = world.get_region(rx, rz)) {
			++s.regions;
			for (const auto &c : r->chunks)
				for (const auto &sec : c.second.sections)
					s.blocks += non_air_count(sec.second.storage);
		}
	return s;
}
inline std::uint64_t update_plan_volume(
		const RegionUpdatePlan &plan, const GenerationBounds &bounds, int tile_size)
{
	std::uint64_t n = 0;
	for (auto [tx, tz] : plan.tiles)
		n += bounds_volume(clipped_tile_bounds(bounds, tx, tz, tile_size));
	return n;
}
inline std::size_t update_plan_block_count(
		const WorldToModify &world, const RegionUpdatePlan &plan)
{
	std::size_t n = 0;
	for (auto [rx, rz] : plan.regions)
		if (auto *r = world.get_region(rx, rz))
			for (const auto &c : r->chunks)
				for (const auto &s : c.second.sections)
					n += non_air_count(s.second.storage);
	return n;
}
inline double update_progress(std::size_t completed, std::size_t total)
{
	return total ? std::clamp(static_cast<double>(completed) / static_cast<double>(total),
						   0.0, 1.0)
				 : 1.0;
}
inline double update_region_progress(
		const WorldToModify &world, const RegionUpdatePlan &plan)
{
	std::size_t done = 0;
	for (auto [rx, rz] : plan.regions)
		if (world.get_region(rx, rz))
			++done;
	return update_progress(done, plan.regions.size());
}
inline double tile_plan_progress(
		const WorldToModify &world, const std::vector<TilePlan> &plan, int tile_size)
{
	if (plan.empty())
		return 1.0;
	std::size_t done = 0;
	for (const auto &t : plan) {
		auto [rx, rz] = tile_region(t.x, t.z, tile_size);
		if (world.get_region(rx, rz))
			++done;
	}
	return update_progress(done, plan.size());
}
inline bool tile_has_content(const WorldToModify &world, const TilePlan &t, int tile_size)
{
	auto b = clipped_tile_bounds(
			GenerationBounds{t.bounds.min_x, t.bounds.min_y, t.bounds.min_z,
					t.bounds.max_x, t.bounds.max_y, t.bounds.max_z},
			t.x, t.z, tile_size);
	for (auto [rx, rz] : world.occupied_regions(b.min_x, b.min_z, b.max_x, b.max_z))
		if (world.get_region(rx, rz))
			return true;
	return false;
}
inline double tile_content_progress(
		const WorldToModify &world, const std::vector<TilePlan> &plan, int tile_size)
{
	if (plan.empty())
		return 1.0;
	std::size_t done = 0;
	for (const auto &t : plan)
		if (tile_has_content(world, t, tile_size) ||
				t.ownership == TileOwnership::Partial)
			++done;
	return update_progress(done, plan.size());
}
inline double completion_progress(const std::vector<TileCompletion> &c)
{
	std::size_t done = 0;
	for (const auto &e : c)
		if (e.complete)
			++done;
	return update_progress(done, c.size());
}
inline std::vector<TileCompletion> build_completion_plan(
		const std::vector<TilePlan> &plan, const std::vector<TileCompletion> &previous)
{
	std::vector<TileCompletion> out;
	for (const auto &t : plan) {
		auto it = std::find_if(previous.begin(), previous.end(),
				[&](const TileCompletion &e) { return e.x == t.x && e.z == t.z; });
		out.push_back(it == previous.end() ? TileCompletion{t.x, t.z, false, 0} : *it);
	}
	return out;
}
inline void mark_tile_complete(
		std::vector<TileCompletion> &c, int x, int z, std::size_t blocks)
{
	for (auto &e : c)
		if (e.x == x && e.z == z) {
			e.complete = true;
			e.blocks = blocks;
			return;
		}
	c.push_back({x, z, true, blocks});
}
inline void invalidate_completion(
		std::vector<TileCompletion> &c, const std::vector<std::pair<int, int>> &tiles)
{
	for (auto &e : c)
		if (std::find(tiles.begin(), tiles.end(), std::pair<int, int>{e.x, e.z}) !=
				tiles.end()) {
			e.complete = false;
			e.blocks = 0;
		}
}
inline std::vector<TileCompletion> completion_delta(
		const std::vector<TileCompletion> &before,
		const std::vector<TileCompletion> &after)
{
	std::vector<TileCompletion> out;
	for (const auto &e : after) {
		auto it = std::find_if(before.begin(), before.end(),
				[&](const auto &b) { return b.x == e.x && b.z == e.z; });
		if (it == before.end() || it->complete != e.complete || it->blocks != e.blocks)
			out.push_back(e);
	}
	return out;
}
inline std::vector<TileCompletion> apply_completion_plan_update(
		std::vector<TileCompletion> &current, const std::vector<TilePlan> &old_plan,
		const std::vector<TilePlan> &new_plan)
{
	auto next = build_completion_plan(new_plan, current);
	auto affected = changed_tile_plan(old_plan, new_plan);
	std::vector<std::pair<int, int>> keys;
	for (const auto &t : affected)
		keys.emplace_back(t.x, t.z);
	invalidate_completion(next, keys);
	current.swap(next);
	return current;
}
inline std::size_t completed_blocks(const std::vector<TileCompletion> &c)
{
	std::size_t n = 0;
	for (const auto &e : c)
		if (e.complete)
			n += e.blocks;
	return n;
}
inline std::vector<std::pair<int, int>> completed_regions(
		const std::vector<TileCompletion> &c, int tile_size)
{
	std::vector<std::pair<int, int>> out;
	for (const auto &e : c)
		if (e.complete)
			out.push_back(tile_region(e.x, e.z, tile_size));
	std::sort(out.begin(), out.end());
	out.erase(std::unique(out.begin(), out.end()), out.end());
	return out;
}
inline double region_completion_progress(const std::vector<TileCompletion> &c, int)
{
	return completion_progress(c);
}
inline bool completion_matches_plan(
		const std::vector<TileCompletion> &c, const std::vector<TilePlan> &p)
{
	for (const auto &e : c)
		if (std::none_of(p.begin(), p.end(),
					[&](const auto &t) { return t.x == e.x && t.z == e.z; }))
			return false;
	return true;
}
inline void normalize_completion(
		std::vector<TileCompletion> &c, const std::vector<TilePlan> &p)
{
	c.erase(std::remove_if(c.begin(), c.end(),
					[&](const auto &e) {
						return std::none_of(p.begin(), p.end(),
								[&](const auto &t) { return t.x == e.x && t.z == e.z; });
					}),
			c.end());
	std::sort(c.begin(), c.end(), [](const auto &a, const auto &b) {
		return a.z == b.z ? a.x < b.x : a.z < b.z;
	});
	c.erase(std::unique(c.begin(), c.end(),
					[](const auto &a, const auto &b) {
						return a.x == b.x && a.z == b.z;
					}),
			c.end());
}
inline std::uint64_t completion_hash(const std::vector<TileCompletion> &c)
{
	std::uint64_t h = 1469598103934665603ULL;
	for (const auto &e : c) {
		h ^= static_cast<std::uint32_t>(e.x);
		h *= 1099511628211ULL;
		h ^= static_cast<std::uint32_t>(e.z);
		h *= 1099511628211ULL;
		h ^= e.complete;
		h *= 1099511628211ULL;
		h ^= e.blocks;
		h *= 1099511628211ULL;
	}
	return h;
}
inline std::vector<TileCompletion> changed_completions(
		const std::vector<TileCompletion> &a, const std::vector<TileCompletion> &b)
{
	std::vector<TileCompletion> out;
	for (const auto &e : b) {
		auto it = std::find_if(a.begin(), a.end(),
				[&](const auto &o) { return o.x == e.x && o.z == e.z; });
		if (it == a.end() || it->complete != e.complete || it->blocks != e.blocks)
			out.push_back(e);
	}
	return out;
}
struct CompletionCheckpoint
{
	std::vector<TileCompletion> state;
	std::uint64_t hash = 0;
};
inline CompletionCheckpoint checkpoint_completion(const std::vector<TileCompletion> &c)
{
	return {c, completion_hash(c)};
}
inline bool restore_completion(
		std::vector<TileCompletion> &c, const CompletionCheckpoint &cp)
{
	if (completion_hash(cp.state) != cp.hash)
		return false;
	c = cp.state;
	return true;
}
struct GenerationCheckpoint
{
	WorldToModify world;
	CompletionCheckpoint completion;
};
inline GenerationCheckpoint checkpoint_generation(
		const WorldToModify &world, const std::vector<TileCompletion> &completion)
{
	return {world, checkpoint_completion(completion)};
}
inline bool restore_generation(WorldToModify &world,
		std::vector<TileCompletion> &completion, const GenerationCheckpoint &cp)
{
	if (!restore_completion(completion, cp.completion))
		return false;
	world.restore(cp.world);
	return true;
}
struct GenerationCommitReport
{
	std::vector<std::pair<int, int>> changed_regions;
	std::vector<TileCompletion> changed_tiles;
};
inline GenerationCommitReport generation_diff(const GenerationCheckpoint &cp,
		const WorldToModify &world, const std::vector<TileCompletion> &completion)
{
	return {cp.world.changed_regions(world),
			changed_completions(cp.completion.state, completion)};
}
inline bool commit_generation(WorldToModify &world,
		std::vector<TileCompletion> &completion, const WorldToModify &candidate,
		const std::vector<TileCompletion> &candidate_completion,
		const GenerationCheckpoint &cp)
{
	(void)cp;
	if (!candidate.validate())
		return false;
	world = candidate;
	completion = candidate_completion;
	return true;
}
inline RegionCommitStats commit_generation_with_stats(WorldToModify &world,
		std::vector<TileCompletion> &completion, const WorldToModify &candidate,
		const std::vector<TileCompletion> &candidate_completion,
		const GenerationCheckpoint &cp)
{
	if (!commit_generation(world, completion, candidate, candidate_completion, cp))
		return {};
	world.normalize();
	return {world.region_count(), world.stats().non_air};
}
inline bool within_memory_budget(const WorldToModify &world, std::size_t budget_bytes)
{
	return world.estimated_bytes() <= budget_bytes;
}
inline bool commit_generation_bounded(WorldToModify &world,
		std::vector<TileCompletion> &completion, const WorldToModify &candidate,
		const std::vector<TileCompletion> &candidate_completion,
		const GenerationCheckpoint &cp, std::size_t budget_bytes)
{
	if (!within_memory_budget(candidate, budget_bytes))
		return false;
	return commit_generation(world, completion, candidate, candidate_completion, cp);
}
inline RegionCommitStats commit_generation_evicted(WorldToModify &world,
		std::vector<TileCompletion> &completion, const WorldToModify &candidate,
		const std::vector<TileCompletion> &candidate_completion,
		const GenerationCheckpoint &cp, std::size_t budget_bytes,
		const std::function<void(int, int, const RegionToModify &)> &flush)
{
	if (!commit_generation(world, completion, candidate, candidate_completion, cp))
		return {};
	world.evict_until(budget_bytes, flush);
	return {world.region_count(), world.stats().non_air};
}
inline RegionCommitStats commit_generation_centered(WorldToModify &world,
		std::vector<TileCompletion> &completion, const WorldToModify &candidate,
		const std::vector<TileCompletion> &candidate_completion,
		const GenerationCheckpoint &cp, std::size_t budget_bytes, int center_rx,
		int center_rz, const std::function<void(int, int, const RegionToModify &)> &flush)
{
	if (!commit_generation(world, completion, candidate, candidate_completion, cp))
		return {};
	world.evict_farthest(budget_bytes, center_rx, center_rz, flush);
	return {world.region_count(), world.stats().non_air};
}
inline RegionCommitStats commit_generation_protected(WorldToModify &world,
		std::vector<TileCompletion> &completion, const WorldToModify &candidate,
		const std::vector<TileCompletion> &candidate_completion,
		const GenerationCheckpoint &cp, std::size_t budget_bytes,
		const std::vector<std::pair<int, int>> &protected_regions,
		const std::function<void(int, int, const RegionToModify &)> &flush)
{
	if (!commit_generation(world, completion, candidate, candidate_completion, cp))
		return {};
	while (world.estimated_bytes() > budget_bytes && !world.regions.empty()) {
		std::optional<std::pair<int, int>> victim;
		std::size_t best = SIZE_MAX;
		for (const auto &r : world.regions) {
			auto key = std::make_pair(
					WorldToModify::key_x(r.first), WorldToModify::key_z(r.first));
			if (std::find(protected_regions.begin(), protected_regions.end(), key) !=
					protected_regions.end())
				continue;
			std::size_t n = 0;
			for (const auto &c : r.second.chunks)
				for (const auto &s : c.second.sections)
					n += s.second.storage.size();
			if (n < best) {
				best = n;
				victim = key;
			}
		}
		if (!victim)
			break;
		// fm: Region keys use the same encoder as WorldToModify::get_or_create_region.
		auto it = world.regions.find(RegionToModify::key(victim->first, victim->second));
		// ===
		if (it == world.regions.end())
			break;
		flush(victim->first, victim->second, it->second);
		world.regions.erase(it);
	}
	return {world.region_count(), world.stats().non_air};
}
inline RegionCommitStats commit_generation_centered_protected(WorldToModify &world,
		std::vector<TileCompletion> &completion, const WorldToModify &candidate,
		const std::vector<TileCompletion> &candidate_completion,
		const GenerationCheckpoint &cp, std::size_t budget_bytes, int center_rx,
		int center_rz, const std::vector<std::pair<int, int>> &protected_regions,
		const std::function<void(int, int, const RegionToModify &)> &flush)
{
	if (!commit_generation(world, completion, candidate, candidate_completion, cp))
		return {};
	while (world.estimated_bytes() > budget_bytes && !world.regions.empty()) {
		std::optional<std::pair<int, int>> victim;
		long long farthest = -1;
		for (const auto &r : world.regions) {
			auto key = std::make_pair(
					WorldToModify::key_x(r.first), WorldToModify::key_z(r.first));
			if (std::find(protected_regions.begin(), protected_regions.end(), key) !=
					protected_regions.end())
				continue;
			long long dx = key.first - center_rx, dz = key.second - center_rz,
					  d = dx * dx + dz * dz;
			if (d > farthest) {
				farthest = d;
				victim = key;
			}
		}
		if (!victim)
			break;
		// fm: Region keys use the same encoder as WorldToModify::get_or_create_region.
		auto it = world.regions.find(RegionToModify::key(victim->first, victim->second));
		// ===
		if (it == world.regions.end())
			break;
		flush(victim->first, victim->second, it->second);
		world.regions.erase(it);
	}
	return {world.region_count(), world.stats().non_air};
}
struct CommitPolicy
{
	std::size_t budget_bytes = 0;
	bool centered = false;
	int center_rx = 0, center_rz = 0;
	std::vector<std::pair<int, int>> protected_regions;
};
inline RegionCommitStats commit_with_policy(WorldToModify &world,
		std::vector<TileCompletion> &completion, const WorldToModify &candidate,
		const std::vector<TileCompletion> &candidate_completion,
		const GenerationCheckpoint &cp, const CommitPolicy &p,
		const std::function<void(int, int, const RegionToModify &)> &flush)
{
	if (!p.budget_bytes)
		return commit_generation_with_stats(
				world, completion, candidate, candidate_completion, cp);
	if (!p.protected_regions.empty())
		return p.centered ? commit_generation_centered_protected(world, completion,
									candidate, candidate_completion, cp, p.budget_bytes,
									p.center_rx, p.center_rz, p.protected_regions, flush)
						  : commit_generation_protected(world, completion, candidate,
									candidate_completion, cp, p.budget_bytes,
									p.protected_regions, flush);
	return p.centered ? commit_generation_centered(world, completion, candidate,
								candidate_completion, cp, p.budget_bytes, p.center_rx,
								p.center_rz, flush)
					  : commit_generation_evicted(world, completion, candidate,
								candidate_completion, cp, p.budget_bytes, flush);
}
inline bool valid_commit_policy(const CommitPolicy &p)
{
	return p.budget_bytes == 0 || p.budget_bytes >= sizeof(WorldToModify);
}
inline RegionCommitStats commit_with_policy_checked(WorldToModify &world,
		std::vector<TileCompletion> &completion, const WorldToModify &candidate,
		const std::vector<TileCompletion> &candidate_completion,
		const GenerationCheckpoint &cp, const CommitPolicy &p,
		const std::function<void(int, int, const RegionToModify &)> &flush)
{
	if (!valid_commit_policy(p) || !candidate.validate())
		return {};
	return commit_with_policy(
			world, completion, candidate, candidate_completion, cp, p, flush);
}
enum class CommitStatus
{
	Committed,
	InvalidPolicy,
	InvalidCandidate
};
struct CommitResult
{
	CommitStatus status = CommitStatus::InvalidCandidate;
	RegionCommitStats stats{};
};
inline CommitResult commit_with_result(WorldToModify &world,
		std::vector<TileCompletion> &completion, const WorldToModify &candidate,
		const std::vector<TileCompletion> &candidate_completion,
		const GenerationCheckpoint &cp, const CommitPolicy &p,
		const std::function<void(int, int, const RegionToModify &)> &flush)
{
	if (!valid_commit_policy(p))
		return {CommitStatus::InvalidPolicy, {}};
	if (!candidate.validate())
		return {CommitStatus::InvalidCandidate, {}};
	return {CommitStatus::Committed, commit_with_policy(world, completion, candidate,
											 candidate_completion, cp, p, flush)};
}
inline bool commit_succeeded(const CommitResult &r)
{
	return r.status == CommitStatus::Committed;
}
inline CommitResult retry_commit_with_budget(WorldToModify &world,
		std::vector<TileCompletion> &completion, const WorldToModify &candidate,
		const std::vector<TileCompletion> &candidate_completion,
		const GenerationCheckpoint &cp, CommitPolicy p, std::size_t fallback_budget,
		const std::function<void(int, int, const RegionToModify &)> &flush)
{
	auto r = commit_with_result(
			world, completion, candidate, candidate_completion, cp, p, flush);
	if (!commit_succeeded(r) && fallback_budget) {
		p.budget_bytes = fallback_budget;
		r = commit_with_result(
				world, completion, candidate, candidate_completion, cp, p, flush);
	}
	return r;
}
struct StateFingerprint
{
	std::uint64_t world = 0, completion = 0;
};
inline StateFingerprint fingerprint_state(
		const WorldToModify &world, const std::vector<TileCompletion> &completion)
{
	return {world.content_hash(), completion_hash(completion)};
}
inline bool verify_fingerprint(const WorldToModify &world,
		const std::vector<TileCompletion> &completion, const StateFingerprint &fp)
{
	auto now = fingerprint_state(world, completion);
	return now.world == fp.world && now.completion == fp.completion;
}
struct VerifiedCommitResult
{
	CommitResult result{};
	StateFingerprint fingerprint{};
};
inline VerifiedCommitResult commit_with_fingerprint(WorldToModify &world,
		std::vector<TileCompletion> &completion, const WorldToModify &candidate,
		const std::vector<TileCompletion> &candidate_completion,
		const GenerationCheckpoint &cp, const CommitPolicy &p,
		const std::function<void(int, int, const RegionToModify &)> &flush)
{
	auto r = commit_with_result(
			world, completion, candidate, candidate_completion, cp, p, flush);
	return {r, fingerprint_state(world, completion)};
}
inline bool verify_commit_result(const VerifiedCommitResult &r,
		const WorldToModify &world, const std::vector<TileCompletion> &completion)
{
	return commit_succeeded(r.result) &&
		   verify_fingerprint(world, completion, r.fingerprint);
}
inline bool checkpoint_matches(const GenerationCheckpoint &cp, const WorldToModify &world,
		const std::vector<TileCompletion> &completion)
{
	return cp.world.content_hash() == world.content_hash() &&
		   cp.completion.hash == completion_hash(completion);
}
inline bool rollback_verified(WorldToModify &world,
		std::vector<TileCompletion> &completion, const GenerationCheckpoint &cp)
{
	world.restore(cp.world);
	completion = cp.completion.state;
	return checkpoint_matches(cp, world, completion);
}
enum class TransactionState
{
	Pending,
	Committed,
	RolledBack
};
struct GenerationTransaction
{
	GenerationCheckpoint checkpoint;
	TransactionState state = TransactionState::Pending;
	std::uint64_t sequence = 0;
};
inline GenerationTransaction begin_transaction(
		const WorldToModify &world, const std::vector<TileCompletion> &completion)
{
	static std::uint64_t next = 1;
	return {checkpoint_generation(world, completion), TransactionState::Pending, next++};
}
inline bool finish_transaction(GenerationTransaction &tx, bool committed)
{
	if (tx.state != TransactionState::Pending)
		return false;
	tx.state = committed ? TransactionState::Committed : TransactionState::RolledBack;
	return true;
}
inline bool commit_transaction(GenerationTransaction &tx, WorldToModify &world,
		std::vector<TileCompletion> &completion)
{
	(void)world;
	(void)completion;
	if (tx.state != TransactionState::Pending)
		return false;
	tx.state = TransactionState::Committed;
	return true;
}
inline bool rollback_transaction(GenerationTransaction &tx, WorldToModify &world,
		std::vector<TileCompletion> &completion)
{
	if (tx.state != TransactionState::Pending)
		return false;
	world.restore(tx.checkpoint.world);
	completion = tx.checkpoint.completion.state;
	tx.state = TransactionState::RolledBack;
	return true;
}
struct TransactionReport
{
	TransactionState state = TransactionState::Pending;
	StateFingerprint before{};
	StateFingerprint after{};
};
inline TransactionReport transaction_report(const GenerationTransaction &tx,
		const WorldToModify &world, const std::vector<TileCompletion> &completion)
{
	return {tx.state, {tx.checkpoint.world.content_hash(), tx.checkpoint.completion.hash},
			fingerprint_state(world, completion)};
}
inline bool transaction_valid(const GenerationTransaction &tx, const WorldToModify &world,
		const std::vector<TileCompletion> &completion)
{
	if (tx.state == TransactionState::Pending)
		return true;
	auto r = transaction_report(tx, world, completion);
	return r.before.world != 0 || r.before.completion != 0 ||
		   r.after.world == r.before.world && r.after.completion == r.before.completion;
}
inline bool commit_transaction_checked(GenerationTransaction &tx, WorldToModify &world,
		std::vector<TileCompletion> &completion)
{
	if (!transaction_valid(tx, world, completion))
		return false;
	return commit_transaction(tx, world, completion);
}
inline bool transaction_stale(
		const GenerationTransaction &tx, std::uint64_t current_sequence)
{
	return tx.state == TransactionState::Pending && tx.sequence < current_sequence;
}
inline bool validate_generation_candidate(const WorldToModify &candidate,
		const std::vector<TileCompletion> &completion, const std::vector<TilePlan> &plan)
{
	return candidate.validate() && completion_matches_plan(completion, plan);
}
struct Chunk
{
	std::int32_t x_pos = 0, z_pos = 0;
	std::vector<Section> sections;
	bool is_light_on = false;
};
inline std::int8_t section_y(int y)
{
	return static_cast<std::int8_t>(y >> 4);
}
inline Section &ensure_section(Chunk &chunk, int y)
{
	auto sy = section_y(y);
	for (auto &s : chunk.sections)
		if (s.y == sy)
			return s;
	chunk.sections.push_back({sy, BlockStorage{}});
	return chunk.sections.back();
}
inline Block get_block(const Chunk &chunk, int x, int y, int z)
{
	auto sy = section_y(y);
	for (const auto &s : chunk.sections)
		if (s.y == sy)
			return s.storage.get(section_index(x, y, z));
	return Block{};
}
inline void set_block(Chunk &chunk, int x, int y, int z, Block b)
{
	auto &s = ensure_section(chunk, y);
	s.storage.set(section_index(x, y, z), b);
}
inline void compact_chunk(Chunk &chunk)
{
	for (auto &s : chunk.sections)
		s.storage.compact();
}
inline std::vector<Block> chunk_blocks(const Chunk &chunk, int section_y_value)
{
	for (const auto &s : chunk.sections)
		if (s.y == section_y_value)
			return s.storage.materialize();
	return std::vector<Block>(SECTION_VOLUME, Block{});
}

// Exporter-neutral equivalent of Rust Blockstates::to_section.  The palette is
// keyed by raw block id, while the eventual backend decides how ids become
// names/properties.  Values are packed in the same little-endian 64-bit
// sequence used by Java's block-state arrays (minimum four bits per entry).
inline PackedPalette pack_palette(const BlockStorage &storage)
{
	PackedPalette out;
	std::array<std::uint16_t, MAX_BLOCK_ID> lookup{};
	lookup.fill(UINT16_MAX);
	for (std::size_t i = 0; i < SECTION_VOLUME; ++i) {
		const auto block = storage.get(i);
		auto id = static_cast<std::size_t>(block.id());
		if (id >= MAX_BLOCK_ID)
			continue;
		if (lookup[id] == UINT16_MAX) {
			lookup[id] = static_cast<std::uint16_t>(out.palette.size());
			const auto defaults = block.properties();
			const auto properties =
					defaults ? *defaults : BlockWithProperties::Properties{};
			out.palette.push_back(
					{std::to_string(id), properties, property_value_json(properties)});
		}
	}
	const std::size_t bits = std::max<std::size_t>(4,
			out.palette.size() <= 1 ? 4
									: static_cast<std::size_t>(std::ceil(std::log2(
											  static_cast<double>(out.palette.size())))));
	out.bits_per_block = bits;
	if (bits == 4) {
		out.data.reserve(SECTION_VOLUME / 16);
		for (std::size_t base = 0; base < SECTION_VOLUME; base += 16) {
			std::uint64_t word = 0;
			for (std::size_t col = 0; col < 16; ++col) {
				const auto id = static_cast<std::size_t>(storage.get(base + col).id());
				const std::uint64_t index =
						(id < MAX_BLOCK_ID && lookup[id] != UINT16_MAX) ? lookup[id] : 0;
				word |= index << (col * 4);
			}
			out.data.push_back(word);
		}
		return out;
	}
	std::uint64_t word = 0;
	std::size_t used = 0;
	for (std::size_t i = 0; i < SECTION_VOLUME; ++i) {
		auto id = static_cast<std::size_t>(storage.get(i).id());
		std::uint64_t p =
				(id < MAX_BLOCK_ID && lookup[id] != UINT16_MAX) ? lookup[id] : 0;
		if (used + bits > 64) {
			out.data.push_back(word);
			word = 0;
			used = 0;
		}
		word |= p << used;
		used += bits;
	}
	if (used)
		out.data.push_back(word);
	return out;
}
inline PackedPalette pack_palette(const SectionToModify &section)
{
	PackedPalette out;
	if (section.properties.empty() && section.nbt_properties.empty() &&
			section.storage.paletted()) {
		const auto &storage = section.storage;
		std::array<std::uint16_t, 256> slot_to_palette{};
		slot_to_palette.fill(UINT16_MAX);
		for (std::size_t i = 0; i < SECTION_VOLUME; ++i) {
			const auto slot = storage.palette_slot(i);
			if (slot_to_palette[slot] != UINT16_MAX)
				continue;
			const auto block = storage.palette_block(slot);
			const auto defaults = block.properties();
			const auto properties =
					defaults ? *defaults : BlockWithProperties::Properties{};
			slot_to_palette[slot] = static_cast<std::uint16_t>(out.palette.size());
			out.palette.push_back({std::to_string(block.id()), properties,
					property_value_json(properties)});
		}
		const std::size_t bits = std::max<std::size_t>(4,
				out.palette.size() <= 1
						? 4
						: static_cast<std::size_t>(std::ceil(
								  std::log2(static_cast<double>(out.palette.size())))));
		out.bits_per_block = bits;
		if (bits == 4) {
			out.data.reserve(SECTION_VOLUME / 16);
			std::array<std::uint8_t, 16> previous_row{};
			bool have_previous = false;
			std::uint64_t previous_packed = 0;
			for (std::size_t base = 0; base < SECTION_VOLUME; base += 16) {
				std::array<std::uint8_t, 16> row{};
				for (std::size_t col = 0; col < row.size(); ++col)
					row[col] = storage.palette_slot(base + col);
				if (!have_previous || row != previous_row) {
					previous_row = row;
					previous_packed = 0;
					for (std::size_t col = 0; col < row.size(); ++col)
						previous_packed |=
								static_cast<std::uint64_t>(slot_to_palette[row[col]])
								<< (col * 4);
					have_previous = true;
				}
				out.data.push_back(previous_packed);
			}
			return out;
		}
		std::uint64_t word = 0;
		std::size_t used = 0;
		for (std::size_t i = 0; i < SECTION_VOLUME; ++i) {
			const auto index = slot_to_palette[storage.palette_slot(i)];
			if (used + bits > 64) {
				out.data.push_back(word);
				word = 0;
				used = 0;
			}
			word |= static_cast<std::uint64_t>(index) << used;
			used += bits;
		}
		if (used)
			out.data.push_back(word);
		return out;
	}
	std::vector<std::uint16_t> indices(SECTION_VOLUME, 0);
	std::unordered_map<std::string, std::uint16_t> palette_lookup;
	for (std::size_t i = 0; i < SECTION_VOLUME; ++i) {
		const auto block = section.storage.get(i);
		const auto id = static_cast<std::size_t>(block.id());
		if (id >= MAX_BLOCK_ID)
			continue;
		BlockWithProperties::Properties state;
		if (const auto it = section.properties.find(i);
				it != section.properties.end() && it->second)
			state = *it->second;
		else if (const auto defaults = block.properties())
			state = *defaults;
		auto value = property_value_json(state);
		if (const auto it = section.nbt_properties.find(i);
				it != section.nbt_properties.end() && it->second)
			value = *it->second;
		// Match Rust's recursive, type-sensitive Value canonicalization.
		std::string key = std::to_string(id) + ':' + canonical_property_value(value);
		auto [it, inserted] = palette_lookup.emplace(
				std::move(key), static_cast<std::uint16_t>(out.palette.size()));
		if (inserted)
			out.palette.push_back(
					{std::to_string(id), std::move(state), std::move(value)});
		indices[i] = it->second;
	}
	const std::size_t bits = std::max<std::size_t>(4,
			out.palette.size() <= 1 ? 4
									: static_cast<std::size_t>(std::ceil(std::log2(
											  static_cast<double>(out.palette.size())))));
	out.bits_per_block = bits;
	if (bits == 4) {
		out.data.reserve(SECTION_VOLUME / 16);
		for (std::size_t base = 0; base < SECTION_VOLUME; base += 16) {
			std::uint64_t word = 0;
			for (std::size_t col = 0; col < 16; ++col)
				word |= static_cast<std::uint64_t>(indices[base + col]) << (col * 4);
			out.data.push_back(word);
		}
		return out;
	}
	std::uint64_t word = 0;
	std::size_t used = 0;
	for (const auto index : indices) {
		if (used + bits > 64) {
			out.data.push_back(word);
			word = 0;
			used = 0;
		}
		word |= static_cast<std::uint64_t>(index) << used;
		used += bits;
	}
	if (used)
		out.data.push_back(word);
	return out;
}
inline std::size_t non_air_count(const BlockStorage &storage)
{
	std::size_t n = 0;
	for (const auto &b : storage.materialize())
		if (b.id() != block_definitions::AIR.id())
			++n;
	return n;
}
inline std::vector<std::uint16_t> palette_ids(const BlockStorage &storage)
{
	std::vector<std::uint16_t> ids;
	std::array<bool, MAX_BLOCK_ID> seen{};
	for (const auto &b : storage.materialize()) {
		auto id = static_cast<std::size_t>(b.id());
		if (id < MAX_BLOCK_ID && !seen[id]) {
			seen[id] = true;
			ids.push_back(static_cast<std::uint16_t>(id));
		}
	}
	return ids;
}
}
