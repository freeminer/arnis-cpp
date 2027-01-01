#include "structures.h"
#include "../assets_root.h"
#include "../block_definitions.h"
#include "../bresenham.h"
#include "../element_processing/road_width.h"
#include "../land_cover/land_cover.h"
#include "schem_decoder.h"
#include "../tile.h"
#include "../data_processing.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace arnis::structures::fountain
{
namespace
{
using Cell = std::pair<int, int>;
constexpr int NUDGE = 2;
constexpr int MAX_CUT = 3;
constexpr std::size_t LARGE_FOUNTAIN_CELLS = 300;

enum class Kind : std::uint8_t
{
	Drinking,
	Basin
};

struct Trim
{
	Block rim, coping, floor;
};

const Trim BRICK_TRIM{block_definitions::STONE_BRICKS,
		block_definitions::STONE_BRICK_SLAB, block_definitions::SMOOTH_STONE};
const Trim SANDSTONE_TRIM{block_definitions::SMOOTH_SANDSTONE,
		block_definitions::CUT_SANDSTONE_SLAB, block_definitions::SMOOTH_STONE};
const Trim ANDESITE_TRIM{block_definitions::POLISHED_ANDESITE,
		block_definitions::POLISHED_ANDESITE_SLAB, block_definitions::POLISHED_DEEPSLATE};
const Trim PLAIN_TRIM{block_definitions::STONE, block_definitions::STONE_BLOCK_SLAB,
		block_definitions::SMOOTH_STONE};
const Trim QUARTZ_TRIM{block_definitions::SMOOTH_QUARTZ,
		block_definitions::SMOOTH_QUARTZ_SLAB, block_definitions::SMOOTH_STONE};
const Trim DIORITE_TRIM{block_definitions::POLISHED_DIORITE,
		block_definitions::POLISHED_DIORITE_SLAB, block_definitions::SMOOTH_STONE};

struct Spec
{
	const char *file;
	int sink;
	Kind kind;
	bool trough;
	Trim trim;
};

const std::array<Spec, 18> SPECS{{
		{"fountain1", 0, Kind::Basin, false, BRICK_TRIM},
		{"fountain2", 0, Kind::Basin, false, BRICK_TRIM},
		{"fountain3", 0, Kind::Basin, false, ANDESITE_TRIM},
		{"fountain4", 0, Kind::Basin, false, ANDESITE_TRIM},
		{"fountain_drinking_post", 0, Kind::Drinking, false, BRICK_TRIM},
		{"fountain_drinking_stone", 0, Kind::Drinking, false, BRICK_TRIM},
		{"fountain_bowl3", 1, Kind::Basin, false, BRICK_TRIM},
		{"fountain_pedestal3", 1, Kind::Basin, false, BRICK_TRIM},
		{"fountain_trough5x3", 1, Kind::Basin, true, ANDESITE_TRIM},
		{"fountain_octagon5", 2, Kind::Basin, false, SANDSTONE_TRIM},
		{"fountain_tiered7", 2, Kind::Basin, false, BRICK_TRIM},
		{"fountain_column7", 2, Kind::Basin, true, PLAIN_TRIM},
		{"fountain_square9", 2, Kind::Basin, false, DIORITE_TRIM},
		{"fountain_round9", 2, Kind::Basin, false, QUARTZ_TRIM},
		{"fountain_obelisk11", 2, Kind::Basin, false, SANDSTONE_TRIM},
		{"fountain_jets13", 2, Kind::Basin, false, ANDESITE_TRIM},
		{"fountain_tiered13", 2, Kind::Basin, false, PLAIN_TRIM},
		{"fountain_grand17", 2, Kind::Basin, false, BRICK_TRIM},
}};

struct Model
{
	std::shared_ptr<const StructureSchematic> schem;
	int sink = 0;
	Kind kind = Kind::Basin;
	bool trough = false;
	Trim trim{};
	int side = 0;
	std::array<std::vector<Cell>, 4> footprint;
	std::array<std::vector<Cell>, 4> core;
};

struct Pick
{
	std::size_t model = 0;
	int x = 0, z = 0;
	unsigned rotation = 0;
};

enum class Room : std::uint8_t
{
	Open,
	Path,
	Taken,
	Water
};
enum class Walls : std::uint8_t
{
	Clear,
	One,
	Any
};

const std::array<Cell, 4> SIDES{{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};

std::filesystem::path model_root(const WorldEditor &editor)
{
	return editor.get_schematic_asset_root().empty() ? assets::path("structures")
													 : editor.get_schematic_asset_root();
}

const std::vector<Model> &models(const WorldEditor &editor)
{
	static std::mutex mutex;
	static std::unordered_map<std::string, std::shared_ptr<const std::vector<Model>>>
			cache;
	const auto root = model_root(editor).lexically_normal();
	const auto key = root.string();
	{
		std::lock_guard lock(mutex);
		if (const auto it = cache.find(key); it != cache.end())
			return *it->second;
	}
	std::vector<Model> loaded;
	loaded.reserve(SPECS.size());
	for (const auto &spec : SPECS) {
		const auto file = root / (std::string(spec.file) + ".schem");
		auto schem = spec.kind == Kind::Basin ? load_centered_structure_cached(file)
											  : load_structure_cached(file);
		if (!schem)
			continue;
		Model model;
		model.schem = std::move(schem);
		model.sink = spec.sink;
		model.kind = spec.kind;
		model.trough = spec.trough;
		model.trim = spec.trim;
		model.side = std::max(model.schem->width, model.schem->length);
		for (unsigned rotation = 0; rotation < 4; ++rotation) {
			model.footprint[rotation] = structure_base(
					*model.schem, 0, 0, rotation, std::numeric_limits<int>::max());
			model.core[rotation] = model.footprint[rotation];
			if (model.sink >= 2) {
				auto &core = model.core[rotation];
				std::erase_if(core, [&](const Cell &p) {
					return std::any_of(SIDES.begin(), SIDES.end(), [&](const Cell &d) {
						return !std::binary_search(model.footprint[rotation].begin(),
								model.footprint[rotation].end(),
								Cell{p.first + d.first, p.second + d.second});
					});
				});
			}
		}
		loaded.push_back(std::move(model));
	}
	auto value = std::make_shared<const std::vector<Model>>(std::move(loaded));
	std::lock_guard lock(mutex);
	return *cache.emplace(key, std::move(value)).first->second;
}

std::vector<std::string_view> fountain_values(const tags_t &tags)
{
	std::vector<std::string_view> values;
	const auto it = tags.find("fountain");
	if (it == tags.end())
		return values;
	std::string_view raw = it->second;
	while (true) {
		const auto separator = raw.find(';');
		auto value = raw.substr(0, separator);
		const auto first = value.find_first_not_of(" \t\n\r");
		if (first != std::string_view::npos) {
			const auto last = value.find_last_not_of(" \t\n\r");
			values.push_back(value.substr(first, last - first + 1));
		}
		if (separator == std::string_view::npos)
			break;
		raw.remove_prefix(separator + 1);
	}
	return values;
}

bool has_value(const tags_t &tags, std::string_view value)
{
	const auto values = fountain_values(tags);
	return std::find(values.begin(), values.end(), value) != values.end();
}

bool is_splash_pad(const tags_t &tags)
{
	return has_value(tags, "splash_pad");
}

bool is_drinking(const tags_t &tags)
{
	static constexpr std::array<std::string_view, 14> VALUES{{"bubbler", "bottle_refill",
			"drinking_fountain", "water_tap", "tap", "water_dispenser", "nasone", "toret",
			"roman_wolf", "viktorija_zdenac", "wallace", "basilisk",
			"borne-fontaine_genevoise", "Muhr-Brunnen"}};
	const auto values = fountain_values(tags);
	return std::any_of(values.begin(), values.end(), [&](auto value) {
		return std::find(VALUES.begin(), VALUES.end(), value) != VALUES.end();
	});
}

bool is_street_trough(const tags_t &tags)
{
	static constexpr std::array<std::string_view, 5> VALUES{
			{"drinking", "drinking_water", "trough", "stone_block", "spout"}};
	const auto values = fountain_values(tags);
	return std::any_of(values.begin(), values.end(), [&](auto value) {
		return std::find(VALUES.begin(), VALUES.end(), value) != VALUES.end();
	});
}

bool prefers_trough(const tags_t &tags)
{
	return is_street_trough(tags) || tags.get("drinking_water") == "yes";
}

int node_cap(const tags_t &tags, double scale, std::uint64_t hash)
{
	std::optional<double> tagged;
	for (const char *key : {"diameter", "width"}) {
		if (const auto it = tags.find(key); it != tags.end()) {
			const auto parsed = road_width::metres(it->second);
			if (!parsed)
				continue;
			if (*parsed < 200.0)
				tagged = *parsed;
			// Rust picks the first parseable tag, then rejects it if it is over
			// the limit; it does not fall through to the other tag.
			break;
		}
	}
	const double metres =
			tagged.value_or((hash % 2 == 0 || is_street_trough(tags)) ? 5.0 : 7.0);
	return std::max(1, static_cast<int>(std::lround(metres * scale)));
}

std::vector<std::size_t> candidates(const std::vector<Model> &all, Kind kind, int cap,
		std::uint64_t hash, bool trough_first)
{
	std::vector<std::size_t> out;
	for (int side = std::min(cap, 64); side >= 1; --side) {
		std::vector<std::size_t> same;
		for (std::size_t i = 0; i < all.size(); ++i)
			if (all[i].kind == kind && all[i].side == side)
				same.push_back(i);
		if (same.empty())
			continue;
		std::rotate(same.begin(), same.begin() + (hash % same.size()), same.end());
		if (trough_first)
			std::stable_sort(same.begin(), same.end(),
					[&](auto a, auto b) { return all[a].trough && !all[b].trough; });
		out.insert(out.end(), same.begin(), same.end());
	}
	return out;
}

Room room_at(const WorldEditor &editor, const CoordinateBitmap &roads,
		const CoordinateBitmap &wall_footprints, int x, int z)
{
	if (wall_footprints.contains(x, z) || editor.on_carriageway(x, z))
		return Room::Taken;
	if (editor.is_mapped_water(x, z))
		return Room::Water;
	return roads.contains(x, z) ? Room::Path : Room::Open;
}

std::optional<Cell> beside_wall(int x, int z, const auto &room)
{
	std::vector<Cell> near_;
	for (int dz = -NUDGE; dz <= NUDGE; ++dz)
		for (int dx = -NUDGE; dx <= NUDGE; ++dx) {
			const auto state = room(x + dx, z + dz);
			if (state == Room::Open || state == Room::Path)
				near_.emplace_back(x + dx, z + dz);
		}
	std::sort(near_.begin(), near_.end(), [=](const Cell &a, const Cell &b) {
		const auto da = std::tuple{
				(a.first - x) * (a.first - x) + (a.second - z) * (a.second - z), a.second,
				a.first};
		const auto db = std::tuple{
				(b.first - x) * (b.first - x) + (b.second - z) * (b.second - z), b.second,
				b.first};
		return da < db;
	});
	auto roomy = [&](const Cell &p) {
		for (int dx = -1; dx <= 1; ++dx)
			for (int dz = -1; dz <= 1; ++dz)
				if (room(p.first + dx, p.second + dz) == Room::Taken)
					return false;
		return true;
	};
	const auto found = std::find_if(near_.begin(), near_.end(), roomy);
	if (found != near_.end())
		return *found;
	return near_.empty() ? std::nullopt : std::optional<Cell>(near_.front());
}

std::optional<Pick> pick_node(const std::vector<Model> &all, const tags_t &tags, int x,
		int z, double scale, const auto &room)
{
	if (is_splash_pad(tags))
		return std::nullopt;
	if (room(x, z) == Room::Water)
		return std::nullopt;
	if (room(x, z) == Room::Taken) {
		const auto moved = beside_wall(x, z, room);
		if (!moved)
			return std::nullopt;
		std::tie(x, z) = *moved;
	}
	const auto hash = land_cover::coord_hash(x, z);
	const unsigned first_rotation = static_cast<unsigned>((hash >> 8) & 3);
	const bool drinking = is_drinking(tags);
	const Kind kind = drinking ? Kind::Drinking : Kind::Basin;
	const int cap =
			drinking ? std::numeric_limits<int>::max() : node_cap(tags, scale, hash);
	auto fits = [&](const Pick &pick, bool on_paths, Walls walls) {
		const auto &columns = all[pick.model].footprint[pick.rotation];
		if (!std::all_of(columns.begin(), columns.end(), [&](const Cell &p) {
				const auto state = room(pick.x + p.first, pick.z + p.second);
				return state == Room::Open || (on_paths && state == Room::Path);
			}))
			return false;
		if (walls == Walls::Any)
			return true;
		int x0 = std::numeric_limits<int>::max(), x1 = std::numeric_limits<int>::min();
		int z0 = std::numeric_limits<int>::max(), z1 = std::numeric_limits<int>::min();
		for (const auto &[dx, dz] : columns) {
			x0 = std::min(x0, pick.x + dx);
			x1 = std::max(x1, pick.x + dx);
			z0 = std::min(z0, pick.z + dz);
			z1 = std::max(z1, pick.z + dz);
		}
		bool left = false, right = false, north = false, south = false;
		for (const auto &[dx, dz] : columns)
			for (int nx = -1; nx <= 1; ++nx)
				for (int nz = -1; nz <= 1; ++nz)
					if (room(pick.x + dx + nx, pick.z + dz + nz) == Room::Taken) {
						const int tx = pick.x + dx + nx, tz = pick.z + dz + nz;
						left |= tx < x0;
						right |= tx > x1;
						north |= tz < z0;
						south |= tz > z1;
					}
		if (walls == Walls::Clear)
			return !(left || right || north || south);
		return left != right && !north && !south || north != south && !left && !right;
	};
	auto order = candidates(all, kind, cap, hash >> 4, prefers_trough(tags));
	auto first_fit = [&](const std::vector<std::size_t> &models_to_try, bool on_paths,
							 Walls walls) -> std::optional<Pick> {
		for (const auto model : models_to_try)
			for (unsigned turn = 0; turn < 4; ++turn) {
				Pick p{model, x, z, (first_rotation + turn) & 3};
				if (fits(p, on_paths, walls))
					return p;
			}
		return std::nullopt;
	};
	if (drinking)
		return first_fit(order, true, Walls::Any);
	if (order.empty())
		return std::nullopt;
	// Candidate order is largest-first; retain all variants of its smallest size for fallback.
	int min_side = std::numeric_limits<int>::max();
	for (const auto model : order)
		min_side = std::min(min_side, all[model].side);
	std::vector<std::size_t> smallest;
	for (const auto model : order)
		if (all[model].side == min_side)
			smallest.push_back(model);
	auto spouts = candidates(
			all, Kind::Drinking, std::numeric_limits<int>::max(), hash >> 4, false);
	const int tries = room(x, z) == Room::Path ? 4 : 2;
	const std::array<std::pair<bool, Walls>, 4> attempts{{{false, Walls::Clear},
			{false, Walls::One}, {true, Walls::Clear}, {true, Walls::One}}};
	for (int i = 0; i < tries; ++i)
		if (auto fit = first_fit(order, attempts[i].first, attempts[i].second))
			return fit;
	if (auto fit = first_fit(smallest, true, Walls::One))
		return fit;
	return first_fit(spouts, true, Walls::Any);
}

Cell turned(const StructureSchematic &schem, int vx, int vz, unsigned rotation)
{
	const int w = schem.width, l = schem.length;
	const auto rotate = [=](int x, int z) -> Cell {
		switch (rotation & 3u) {
		case 1:
			return {l - 1 - z, x};
		case 2:
			return {w - 1 - x, l - 1 - z};
		case 3:
			return {z, w - 1 - x};
		default:
			return {x, z};
		}
	};
	const auto [rx, rz] = rotate(vx, vz);
	const auto [ax, az] = rotate(schem.anchor_x, schem.anchor_z);
	return {rx - ax, rz - az};
}

std::vector<Cell> splash_jets(int x, int z, const auto &room)
{
	if (room(x, z) == Room::Taken || room(x, z) == Room::Water)
		return {};
	std::vector<Cell> out;
	for (const auto &[dx, dz] :
			{Cell{0, 0}, Cell{2, 0}, Cell{-2, 0}, Cell{0, 2}, Cell{0, -2}}) {
		const auto state = room(x + dx, z + dz);
		if (state == Room::Open || state == Room::Path)
			out.emplace_back(x + dx, z + dz);
	}
	return out;
}

std::optional<int> level(WorldEditor &editor, const std::vector<Cell> &columns)
{
	if (columns.empty())
		return std::nullopt;
	int low = std::numeric_limits<int>::max();
	int high = std::numeric_limits<int>::min();
	for (const auto &[x, z] : columns) {
		const int y = editor.get_ground_level(x, z);
		low = std::min(low, y);
		high = std::max(high, y);
	}
	const int base = std::max(low, high - MAX_CUT);
	const std::vector<Block> replace_none;
	for (const auto &[x, z] : columns) {
		if (editor.surface_override(x, z))
			continue;
		const int ground = editor.get_ground_level(x, z);
		for (int y = base + 1; y <= ground; ++y)
			editor.set_block_absolute(
					block_definitions::AIR, x, y, z, nullptr, &replace_none);
		for (int y = ground + 1; y <= base; ++y)
			editor.set_block_absolute(
					block_definitions::STONE_BRICKS, x, y, z, nullptr, &replace_none);
		editor.register_road_surface_y(x, z, base);
	}
	return base;
}

void jets_in_paving(WorldEditor &editor, const std::vector<Cell> &jets)
{
	if (editor.format() == static_cast<int>(WorldFormat::LuantiWorld) ||
			editor.format() == static_cast<int>(WorldFormat::HytaleWorld))
		return;
	const BlockWithProperties jet{block_definitions::WATER, {{"level", "8"}}};
	for (const auto &[x, z] : jets) {
		const int ground = editor.get_absolute_y(x, 0, z);
		const int height = 1 + static_cast<int>((land_cover::coord_hash(x, z) >> 3) & 1);
		for (int y = ground + 1; y <= ground + height; ++y)
			editor.set_block_with_properties_absolute(
					jet, x, y, z, std::nullopt, std::nullopt);
	}
}

void stamp(WorldEditor &editor, const std::vector<Model> &all, const Pick &pick, int base,
		bool centrepiece)
{
	const auto &model = all[pick.model];
	if (!model.schem || model.schem->max_extent > TILE_EDITOR_HALO)
		return;
	const int y = base + 1 - model.sink;
	if (!centrepiece || model.sink < 2) {
		place_structure(editor, *model.schem, pick.x, y, pick.z, pick.rotation);
		return;
	}
	const auto &core = model.core[pick.rotation];
	StructureSchematic inner = *model.schem;
	std::erase_if(inner.voxels, [&](const SchemVoxel &voxel) {
		if (voxel.y <= 0)
			return true;
		return !std::binary_search(core.begin(), core.end(),
				turned(*model.schem, voxel.x, voxel.z, pick.rotation));
	});
	place_structure(editor, inner, pick.x, y, pick.z, pick.rotation);
}

struct Outline
{
	int x0 = 0, z0 = 0, width = 0, length = 0;
	std::vector<std::uint8_t> inside;

	static std::optional<Outline> make(const std::vector<Cell> &cells)
	{
		if (cells.empty())
			return std::nullopt;
		Outline out;
		out.x0 = out.z0 = std::numeric_limits<int>::max();
		int x1 = std::numeric_limits<int>::min(), z1 = std::numeric_limits<int>::min();
		for (const auto &[x, z] : cells) {
			out.x0 = std::min(out.x0, x);
			out.z0 = std::min(out.z0, z);
			x1 = std::max(x1, x);
			z1 = std::max(z1, z);
		}
		out.width = x1 - out.x0 + 1;
		out.length = z1 - out.z0 + 1;
		if (static_cast<std::uint64_t>(out.width) * out.length > 4'000'000)
			return std::nullopt;
		out.inside.assign(static_cast<std::size_t>(out.width) * out.length, 0);
		for (const auto &[x, z] : cells)
			out.inside[static_cast<std::size_t>(z - out.z0) * out.width + x - out.x0] = 1;
		return out;
	}

	bool has(int x, int z) const
	{
		const int gx = x - x0, gz = z - z0;
		return gx >= 0 && gz >= 0 && gx < width && gz < length &&
			   inside[static_cast<std::size_t>(gz) * width + gx];
	}
	bool rim(int x, int z) const
	{
		return std::any_of(SIDES.begin(), SIDES.end(),
				[&](const Cell &d) { return !has(x + d.first, z + d.second); });
	}
	std::vector<Cell> cells() const
	{
		std::vector<Cell> out;
		for (int z = 0; z < length; ++z)
			for (int x = 0; x < width; ++x)
				if (inside[static_cast<std::size_t>(z) * width + x])
					out.emplace_back(x0 + x, z0 + z);
		return out;
	}
	Cell deepest() const
	{
		const auto cells_inside = cells();
		std::vector<int> depth(inside.begin(), inside.end());
		auto at = [&](int x, int z) {
			return x < 0 || z < 0 || x >= width || z >= length
						   ? 0
						   : depth[static_cast<std::size_t>(z) * width + x];
		};
		for (int z = 0; z < length; ++z)
			for (int x = 0; x < width; ++x) {
				const auto i = static_cast<std::size_t>(z) * width + x;
				if (depth[i])
					depth[i] = std::min({at(x - 1, z - 1), at(x, z - 1), at(x + 1, z - 1),
									   at(x - 1, z)}) +
							   1;
			}
		for (int z = length - 1; z >= 0; --z)
			for (int x = width - 1; x >= 0; --x) {
				const auto i = static_cast<std::size_t>(z) * width + x;
				if (depth[i])
					depth[i] =
							std::min(depth[i], std::min({at(x + 1, z + 1), at(x, z + 1),
													   at(x - 1, z + 1), at(x + 1, z)}) +
													   1);
			}
		long long sx = 0, sz = 0;
		for (const auto &[x, z] : cells_inside) {
			sx += x;
			sz += z;
		}
		const auto n = std::max<std::size_t>(1, cells_inside.size());
		const long long cx = sx / static_cast<long long>(n),
						cz = sz / static_cast<long long>(n);
		return *std::max_element(cells_inside.begin(), cells_inside.end(),
				[&](const Cell &a, const Cell &b) {
					const int da = depth[static_cast<std::size_t>(a.second - z0) * width +
										 a.first - x0];
					const int db = depth[static_cast<std::size_t>(b.second - z0) * width +
										 b.first - x0];
					const long long ax = a.first - cx, az = a.second - cz;
					const long long bx = b.first - cx, bz = b.second - cz;
					return std::tuple{da, -(ax * ax + az * az), -a.first, -a.second} <
						   std::tuple{db, -(bx * bx + bz * bz), -b.first, -b.second};
				});
	}
	std::vector<Pick> fits(
			const std::vector<Model> &all, bool core, int min_sink, int max_sink) const
	{
		const auto [x, z] = deepest();
		const auto hash = land_cover::coord_hash(x, z);
		const unsigned first_rotation = static_cast<unsigned>((hash >> 8) & 3);
		std::vector<Pick> out;
		for (const auto model :
				candidates(all, Kind::Basin, std::max(width, length), hash >> 4, false)) {
			if (all[model].sink < min_sink || all[model].sink > max_sink)
				continue;
			for (unsigned turn = 0; turn < 4; ++turn) {
				Pick pick{model, x, z, (first_rotation + turn) & 3};
				const auto &columns = core ? all[model].core[pick.rotation]
										   : all[model].footprint[pick.rotation];
				if (std::all_of(columns.begin(), columns.end(), [&](const Cell &p) {
						return has(x + p.first, z + p.second);
					})) {
					out.push_back(pick);
					break;
				}
			}
		}
		return out;
	}
};
} // namespace

std::optional<int> node_spread(const tags_t &tags, double scale)
{
	const auto amenity = tags.find("amenity");
	if (amenity == tags.end() || amenity->second != "fountain")
		return std::nullopt;
	return node_reach_bound(tags, scale) + 1;
}

int node_reach_bound(const tags_t &tags, double scale)
{
	if (is_splash_pad(tags))
		return 2;
	const bool drinking = is_drinking(tags);
	const int cap =
			drinking ? std::numeric_limits<int>::max()
					 : std::max(node_cap(tags, scale, 0), node_cap(tags, scale, 1));
	static const auto reaches = [] {
		std::vector<std::pair<Kind, int>> loaded;
		loaded.reserve(SPECS.size());
		const auto root = assets::path("structures");
		for (const auto &spec : SPECS) {
			const auto file = root / (std::string(spec.file) + ".schem");
			auto schem = spec.kind == Kind::Basin ? load_centered_structure_cached(file)
												  : load_structure_cached(file);
			if (schem)
				loaded.emplace_back(spec.kind, schem->max_extent);
		}
		return loaded;
	}();
	int reach = 0;
	for (const auto &[kind, side] : reaches)
		if ((drinking && kind == Kind::Drinking) ||
				(!drinking && kind == Kind::Basin && side <= cap))
			reach = std::max(reach, side);
	return reach + NUDGE;
}

std::vector<std::pair<int, int>> with_ring(const std::vector<std::pair<int, int>> &fill,
		const std::vector<std::pair<int, int>> &ring)
{
	std::vector<Cell> result = fill;
	if (ring.size() >= 4 && ring.front() == ring.back())
		for (std::size_t i = 1; i < ring.size(); ++i)
			for (const auto &[x, y, z] : bresenham::bresenham_line(ring[i - 1].first, 0,
						 ring[i - 1].second, ring[i].first, 0, ring[i].second)) {
				(void)y;
				result.emplace_back(x, z);
			}
	std::sort(result.begin(), result.end());
	result.erase(std::unique(result.begin(), result.end()), result.end());
	return result;
}

void place_area(WorldEditor &editor, const tags_t &tags, const std::vector<Cell> &cells)
{
	if (!editor.place_prop(Prop::Fountain))
		return;
	const auto outline = Outline::make(cells);
	if (!outline)
		return;
	const auto inside_cells = outline->cells();
	if (is_splash_pad(tags)) {
		std::vector<Cell> jets;
		for (const auto &[x, z] : inside_cells)
			if (x % 3 == 0 && z % 3 == 0 && !outline->rim(x, z))
				jets.emplace_back(x, z);
		jets_in_paving(editor, jets);
		return;
	}
	const auto &all = models(editor);
	const auto whole = outline->fits(all, false, 0, 2);
	constexpr double MODEL_FILLS = 0.7;
	const auto filling = std::find_if(whole.begin(), whole.end(), [&](const Pick &pick) {
		return all[pick.model].footprint[pick.rotation].size() >=
			   cells.size() * MODEL_FILLS;
	});
	std::vector<Cell> interior;
	for (const auto &[x, z] : inside_cells)
		if (!outline->rim(x, z))
			interior.emplace_back(x, z);
	if (filling != whole.end()) {
		std::vector<Cell> columns;
		for (const auto &[dx, dz] : all[filling->model].footprint[filling->rotation])
			columns.emplace_back(filling->x + dx, filling->z + dz);
		if (const auto base = level(editor, columns))
			stamp(editor, all, *filling, *base, false);
		return;
	}
	if (!interior.empty()) {
		const auto inner_outline = Outline::make(interior);
		std::optional<Pick> centre;
		if (inner_outline) {
			const auto fitted = inner_outline->fits(all, true, 1, 2);
			if (!fitted.empty())
				centre = fitted.front();
		}
		const auto base = level(editor, cells);
		if (!base)
			return;
		const Trim trim = centre ? all[centre->model].trim : BRICK_TRIM;
		const std::vector<Block> replace_none;
		for (const auto &[x, z] : cells) {
			if (outline->rim(x, z)) {
				editor.set_block_absolute(trim.rim, x, *base, z, nullptr, &replace_none);
				editor.set_block_absolute(
						trim.coping, x, *base + 1, z, nullptr, &replace_none);
			} else {
				editor.set_block_absolute(
						trim.floor, x, *base - 1, z, nullptr, &replace_none);
				editor.set_block_absolute(
						block_definitions::WATER, x, *base, z, nullptr, &replace_none);
			}
		}
		if (centre)
			stamp(editor, all, *centre, *base, true);
		return;
	}
	if (!whole.empty()) {
		const auto &pick = whole.front();
		std::vector<Cell> columns;
		for (const auto &[dx, dz] : all[pick.model].footprint[pick.rotation])
			columns.emplace_back(pick.x + dx, pick.z + dz);
		if (const auto base = level(editor, columns))
			stamp(editor, all, pick, *base, false);
		return;
	}
	if (cells.size() <= 9)
		for (const auto &[x, z] : cells)
			editor.set_block_absolute(block_definitions::WATER_CAULDRON, x,
					editor.get_absolute_y(x, 1, z), z, nullptr, nullptr);
}

std::vector<std::pair<int, int>> node_columns(const WorldEditor &editor,
		const tags_t &tags, int x, int z, double scale, const CoordinateBitmap &roads,
		const CoordinateBitmap &wall_footprints)
{
	const auto &all = models(editor);
	auto room = [&](int cx, int cz) {
		return room_at(editor, roads, wall_footprints, cx, cz);
	};
	if (is_splash_pad(tags))
		return splash_jets(x, z, room);
	const auto pick = pick_node(all, tags, x, z, scale, room);
	if (!pick)
		return {};
	std::vector<Cell> result;
	for (const auto &[dx, dz] : all[pick->model].footprint[pick->rotation])
		result.emplace_back(pick->x + dx, pick->z + dz);
	return result;
}

void place_node(WorldEditor &editor, const tags_t &tags, int x, int z, double scale,
		const CoordinateBitmap &roads, const CoordinateBitmap &wall_footprints)
{
	if (!editor.place_prop(Prop::Fountain))
		return;
	const auto &all = models(editor);
	auto room = [&](int cx, int cz) {
		return room_at(editor, roads, wall_footprints, cx, cz);
	};
	if (is_splash_pad(tags)) {
		jets_in_paving(editor, splash_jets(x, z, room));
		return;
	}
	const auto pick = pick_node(all, tags, x, z, scale, room);
	if (!pick)
		return;
	const auto &columns = all[pick->model].footprint[pick->rotation];
	if (const auto base = level(editor, [&] {
			std::vector<Cell> placed;
			placed.reserve(columns.size());
			for (const auto &[dx, dz] : columns)
				placed.emplace_back(pick->x + dx, pick->z + dz);
			return placed;
		}())) {
		stamp(editor, all, *pick, *base, false);
		for (const auto &[dx, dz] : columns)
			editor.mark_fountain(pick->x + dx, pick->z + dz);
	}
}

std::vector<std::pair<int, int>> point_columns(const WorldEditor &editor, int x, int z)
{
	if (!editor.place_prop(Prop::Fountain))
		return {};
	unsigned rotation = 0;
	const auto schematic =
			load_centered_structure_cached(model_root(editor) / "fountain1.schem");
	return schematic ? structure_base(*schematic, x, z, rotation,
							   std::numeric_limits<int>::max())
					 : std::vector<std::pair<int, int>>{};
}

void place(WorldEditor &editor, int x, int z, std::size_t area_cells)
{
	if (!editor.place_prop(Prop::Fountain))
		return;
	unsigned rotation = 0;
	const auto root = model_root(editor);
	const auto variant = area_cells >= LARGE_FOUNTAIN_CELLS
								 ? 4
								 : int((land_cover::coord_hash(x, z) >> 4) % 3) + 1;
	const auto schematic = load_centered_structure_cached(
			root / ("fountain" + std::to_string(variant) + ".schem"));
	if (!schematic)
		return;
	const auto columns =
			structure_base(*schematic, x, z, rotation, std::numeric_limits<int>::max());
	if (const auto base = level(editor, columns)) {
		place_structure(editor, *schematic, x, *base + 1, z, rotation);
		for (const auto &[cx, cz] : columns)
			editor.mark_fountain(cx, cz);
	}
}
} // namespace arnis::structures::fountain
