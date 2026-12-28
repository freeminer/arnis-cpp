#include "schematic.h"
#include "../../../arnis_adapter.h"
#include "../ground_decoration.h"
#include "../element_processing/tree.h"
#include "../land_cover/land_cover.h"
#include "../block_definitions.h"
#include <array>
#include <fstream>
#include <algorithm>
#include <cstdint>
#include <functional>
#include <limits>
#include <bit>
#include <mutex>
#include <optional>
#include <map>
#include <set>
#include <unordered_map>
#include <deque>
#include <exception>
namespace arnis::trees
{
namespace
{
// Keep these placement limits aligned with schematic.rs. The first determines
// which low log columns are treated as grounded trunks; the second bounds root
// extension at tile seams.
constexpr int ROOT_BASE_VY = 2;
constexpr int ROOT_MAX = 64;

struct TreeCellHash
{
	std::size_t operator()(const std::pair<int, int> &cell) const noexcept
	{
		const auto packed =
				(std::uint64_t(static_cast<std::uint32_t>(cell.first)) << 32) |
				static_cast<std::uint32_t>(cell.second);
		return std::hash<std::uint64_t>{}(packed);
	}
};

bool is_log_block(Block block)
{
	using namespace block_definitions;
	// Do not cache this list: host block handles can be rebound during backend
	// setup, and tests/library clients may supply them after first use.
	return block == OAK_LOG || block == SPRUCE_LOG || block == BIRCH_LOG ||
		   block == DARK_OAK_LOG || block == JUNGLE_LOG || block == ACACIA_LOG ||
		   block == CHERRY_LOG || block == MANGROVE_LOG;
}

bool is_leaf_block(Block block)
{
	using namespace block_definitions;
	const std::array<Block, 9> leaves = {OAK_LEAVES, BIRCH_LEAVES, SPRUCE_LEAVES,
			DARK_OAK_LEAVES, JUNGLE_LEAVES, ACACIA_LEAVES, CHERRY_LEAVES, MANGROVE_LEAVES,
			AZALEA_LEAVES};
	return std::find(leaves.begin(), leaves.end(), block) != leaves.end();
}

void cap_bare_logs(Schematic &schematic)
{
	std::vector<int> leaf_rows;
	std::map<content_t, std::pair<std::size_t, Block>> counts;
	std::set<std::tuple<int, int, int>> filled;
	for (const auto &voxel : schematic.voxels) {
		filled.emplace(voxel.x, voxel.y, voxel.z);
		if (is_leaf_block(voxel.block)) {
			leaf_rows.push_back(voxel.y);
			auto &entry = counts[voxel.block.id()];
			++entry.first;
			entry.second = voxel.block;
		}
	}
	if (leaf_rows.empty())
		return;
	const auto leaf = std::max_element(
			counts.begin(), counts.end(), [](const auto &a, const auto &b) {
				return std::pair{a.second.first, a.first} <
					   std::pair{b.second.first, b.first};
			})->second.second;
	std::sort(leaf_rows.begin(), leaf_rows.end());
	const int crown = leaf_rows[leaf_rows.size() / 10];
	std::vector<Schematic::Voxel> caps;
	for (const auto &voxel : schematic.voxels) {
		const int above = int(voxel.y) + 1;
		if (is_log_block(voxel.block) && voxel.y >= crown &&
				above <= std::numeric_limits<std::int16_t>::max() &&
				!filled.contains({voxel.x, above, voxel.z}))
			caps.push_back({voxel.x, static_cast<std::int16_t>(above), voxel.z, leaf});
	}
	schematic.voxels.insert(schematic.voxels.end(), caps.begin(), caps.end());
}

void drop_stray_leaves(Schematic &schematic)
{
	if (schematic.voxels.empty())
		return;
	const auto key = [](int x, int y, int z) {
		return (std::uint64_t(static_cast<std::uint32_t>(y)) << 32) |
			   (std::uint64_t(static_cast<std::uint16_t>(z)) << 16) |
			   static_cast<std::uint16_t>(x);
	};
	// Most tree schematics are compact. A bounded dense index avoids a hash
	// lookup for each of the 125 neighboring cells; sparse or malformed shapes
	// retain the original hash-map behavior.
	constexpr std::size_t max_dense_cells = 1024 * 1024;
	const auto volume =
			schematic.width > 0 && schematic.height > 0 && schematic.length > 0 &&
							std::size_t(schematic.width) <= max_dense_cells &&
							std::size_t(schematic.height) <= max_dense_cells &&
							std::size_t(schematic.length) <= max_dense_cells
					? std::uint64_t(schematic.width) * std::uint64_t(schematic.height) *
							  std::uint64_t(schematic.length)
					: 0;
	const bool dense = volume > 0 && volume <= max_dense_cells &&
					   std::all_of(schematic.voxels.begin(), schematic.voxels.end(),
							   [&](const auto &v) {
								   return v.x >= 0 && v.x < schematic.width && v.y >= 0 &&
										  v.y < schematic.height && v.z >= 0 &&
										  v.z < schematic.length;
							   });
	const auto dense_key = [&](int x, int y, int z) {
		return (std::size_t(y) * schematic.length + z) * schematic.width + x;
	};
	const auto missing = std::numeric_limits<std::size_t>::max();
	std::vector<std::size_t> dense_grid(dense ? volume : 0, missing);
	std::unordered_map<std::uint64_t, std::size_t> grid;
	if (!dense)
		grid.reserve(schematic.voxels.size());
	std::vector<bool> linked(schematic.voxels.size(), false);
	std::deque<std::size_t> todo;
	for (std::size_t i = 0; i < schematic.voxels.size(); ++i) {
		const auto &v = schematic.voxels[i];
		if (dense) {
			auto &entry = dense_grid[dense_key(v.x, v.y, v.z)];
			if (entry == missing)
				entry = i;
		} else {
			grid.emplace(key(v.x, v.y, v.z), i);
		}
		if (is_log_block(v.block)) {
			linked[i] = true;
			todo.push_back(i);
		}
	}
	if (todo.empty())
		return;
	while (!todo.empty()) {
		const auto &v = schematic.voxels[todo.front()];
		const int x = v.x, y = v.y, z = v.z;
		todo.pop_front();
		for (int ny = std::max(0, y - 2); ny <= std::min(schematic.height - 1, y + 2);
				++ny)
			for (int nz = std::max(0, z - 2); nz <= std::min(schematic.length - 1, z + 2);
					++nz)
				for (int nx = std::max(0, x - 2);
						nx <= std::min(schematic.width - 1, x + 2); ++nx) {
					std::size_t neighbor = missing;
					if (dense) {
						neighbor = dense_grid[dense_key(nx, ny, nz)];
					} else if (const auto found = grid.find(key(nx, ny, nz));
							   found != grid.end()) {
						neighbor = found->second;
					}
					if (neighbor == missing || linked[neighbor])
						continue;
					linked[neighbor] = true;
					todo.push_back(neighbor);
				}
	}
	std::size_t i = 0;
	schematic.voxels.erase(
			std::remove_if(schematic.voxels.begin(), schematic.voxels.end(),
					[&](const auto &) { return !linked[i++]; }),
			schematic.voxels.end());
}

void finalize_tree_schematic(Schematic &schematic)
{
	if (!schematic.voxels.empty()) {
		int min_y = schematic.voxels.front().y;
		for (const auto &voxel : schematic.voxels)
			min_y = std::min(min_y, static_cast<int>(voxel.y));
		if (min_y != 0)
			for (auto &voxel : schematic.voxels)
				voxel.y -= min_y;
		cap_bare_logs(schematic);
		schematic.height = 0;
		std::set<std::pair<int, int>> leaf_columns;
		for (const auto &voxel : schematic.voxels) {
			schematic.height = std::max(schematic.height, voxel.y + 1);
			if (is_leaf_block(voxel.block))
				leaf_columns.emplace(voxel.x, voxel.z);
		}
		schematic.leaf_columns = static_cast<std::uint32_t>(leaf_columns.size());
	}
	schematic.voxels.shrink_to_fit();
	schematic.min_log_vy = schematic.height;
	std::map<std::pair<std::int16_t, std::int16_t>, std::int16_t> lowest_wood;
	for (const auto &voxel : schematic.voxels)
		if (is_log_block(voxel.block)) {
			schematic.min_log_vy =
					std::min(schematic.min_log_vy, static_cast<int>(voxel.y));
			auto [it, inserted] = lowest_wood.try_emplace({voxel.x, voxel.z}, voxel.y);
			if (!inserted)
				it->second = std::min(it->second, voxel.y);
		}
	if (schematic.min_log_vy == schematic.height)
		schematic.min_log_vy = 0;
	schematic.wood_columns.clear();
	schematic.wood_columns.reserve(lowest_wood.size());
	for (const auto &[column, y] : lowest_wood)
		schematic.wood_columns.emplace_back(column.first, column.second, y);
}

// Tree assets deliberately collapse decorative states to the Rust tree palette.
std::optional<std::string> tree_block_name(std::string name)
{
	name = name.substr(0, name.find('['));
	while (name.starts_with("minecraft:"))
		name.erase(0, 10);
	// Keep this allowlist in lockstep with Rust's map_block(). In particular,
	// stripped states are supported only for known log/wood blocks; stripping
	// the prefix generically would accidentally admit blocks such as
	// stripped_cherry_leaves or stripped_mangrove_roots.
	if (name.starts_with("stripped_")) {
		const auto base = name.substr(9);
		if (base == "pale_oak_log" || base == "pale_oak_wood")
			return "minecraft:birch_log";
		for (const auto *species : {"oak", "birch", "spruce", "dark_oak", "jungle",
					 "acacia", "cherry", "mangrove"}) {
			const std::string prefix(species);
			if (base == prefix + "_log" || base == prefix + "_wood")
				return "minecraft:" + prefix + "_log";
		}
		if (base == "bamboo_block")
			return "minecraft:jungle_log";
		if (base == "warped_stem" || base == "warped_hyphae")
			return "minecraft:spruce_log";
		return std::nullopt;
	}
	if (name == "vine" || name == "moss_block" || name == "moss_carpet")
		return "minecraft:oak_leaves";
	if (name == "flowering_azalea_leaves" || name == "azalea_leaves")
		return "minecraft:azalea_leaves";
	if (name == "mangrove_roots" || name == "muddy_mangrove_roots")
		return "minecraft:mangrove_log";
	if (name == "mangrove_propagule")
		return "minecraft:mangrove_leaves";
	if (name == "bamboo_block")
		return "minecraft:jungle_log";
	if (name == "warped_stem" || name == "warped_hyphae")
		return "minecraft:spruce_log";
	if (name == "pale_oak_leaves")
		return "minecraft:birch_leaves";
	if (name == "pale_oak_log" || name == "pale_oak_wood")
		return "minecraft:birch_log";
	for (const auto *species : {"oak", "birch", "spruce", "dark_oak", "jungle", "acacia",
				 "cherry", "mangrove"}) {
		const std::string prefix(species);
		if (name == prefix + "_log" || name == prefix + "_wood")
			return "minecraft:" + prefix + "_log";
		if (name == prefix + "_leaves")
			return "minecraft:" + name;
	}
	return std::nullopt;
}
}

std::optional<Block> map_block(const std::string &name)
{
	const auto canonical = tree_block_name(name);
	if (!canonical)
		return std::nullopt;
	// Tree packs use a deliberately separate palette from general structures.
	// The general schematic resolver drops several species aliases before its
	// broader structure mapping, while Rust's tree mapper resolves these names
	// directly to the corresponding tree block.
	using namespace block_definitions;
	static const std::unordered_map<std::string, const Block *> tree_palette{
			{"minecraft:oak_log", &OAK_LOG}, {"minecraft:birch_log", &BIRCH_LOG},
			{"minecraft:spruce_log", &SPRUCE_LOG},
			{"minecraft:dark_oak_log", &DARK_OAK_LOG},
			{"minecraft:jungle_log", &JUNGLE_LOG}, {"minecraft:acacia_log", &ACACIA_LOG},
			{"minecraft:cherry_log", &CHERRY_LOG},
			{"minecraft:mangrove_log", &MANGROVE_LOG},
			{"minecraft:oak_leaves", &OAK_LEAVES},
			{"minecraft:birch_leaves", &BIRCH_LEAVES},
			{"minecraft:spruce_leaves", &SPRUCE_LEAVES},
			{"minecraft:dark_oak_leaves", &DARK_OAK_LEAVES},
			{"minecraft:jungle_leaves", &JUNGLE_LEAVES},
			{"minecraft:acacia_leaves", &ACACIA_LEAVES},
			{"minecraft:cherry_leaves", &CHERRY_LEAVES},
			{"minecraft:mangrove_leaves", &MANGROVE_LEAVES},
			{"minecraft:azalea_leaves", &AZALEA_LEAVES}};
	const auto it = tree_palette.find(*canonical);
	return it == tree_palette.end() ? std::nullopt : std::optional<Block>(*it->second);
}
Schematic load_schem(const std::filesystem::path &file)
{
	std::ifstream in(file, std::ios::binary);
	if (!in)
		return {};
	std::vector<std::uint8_t> data((std::istreambuf_iterator<char>(in)), {});
	return load_schem(data);
}
Schematic load_schem(const std::vector<std::uint8_t> &gzip_bytes)
{
	const int max_dimension = std::numeric_limits<std::int16_t>::max();
	return load_schem_within(gzip_bytes, max_dimension, max_dimension);
}

Schematic load_schem_within(
		const std::vector<std::uint8_t> &gzip_bytes, int max_side, int max_height)
{
	Schematic schematic;
	bool unsupported_coordinate = false;
	structures::SchemDecodeOptions options;
	options.include_entities = false;
	options.block_mapper = map_block;
	options.max_dimension = std::numeric_limits<std::int16_t>::max();
	options.max_side = max_side;
	options.max_height = max_height;
	options.max_uncompressed_bytes = 32u << 20;
	options.voxel_sink = [&schematic, &unsupported_coordinate](
								 int x, int y, int z, Block block) {
		constexpr int coordinate_max = std::numeric_limits<std::int16_t>::max();
		if (x < 0 || y < 0 || z < 0 || x > coordinate_max || y > coordinate_max ||
				z > coordinate_max) {
			unsupported_coordinate = true;
			return;
		}
		schematic.voxels.push_back({static_cast<std::int16_t>(x),
				static_cast<std::int16_t>(y), static_cast<std::int16_t>(z), block});
	};
	structures::SchemDocument document;
	try {
		document = structures::decode_sponge_schem(gzip_bytes, options);
	} catch (const std::exception &) {
		// Rust returns Err and pack discovery drops an invalid model with .ok().
		return {};
	}
	constexpr int dimension_max = std::numeric_limits<std::int16_t>::max();
	if (unsupported_coordinate || document.width <= 0 || document.height <= 0 ||
			document.length <= 0 || document.width > dimension_max ||
			document.height > dimension_max || document.length > dimension_max)
		return {};
	schematic.width = document.width;
	schematic.height = document.height;
	schematic.length = document.length;
	drop_stray_leaves(schematic);
	finalize_tree_schematic(schematic);
	return schematic;
}
std::shared_ptr<const Schematic> load_schem_shared(const std::filesystem::path &file)
{
	struct Assets
	{
		std::mutex mutex;
		std::unordered_map<std::string, std::weak_ptr<const Schematic>> entries;
	};
	// Detached selector loaders can outlive shutdown of other static objects.
	static auto *assets = new Assets;
	const auto key = std::filesystem::absolute(file).lexically_normal().string();
	{
		std::lock_guard lock(assets->mutex);
		if (const auto it = assets->entries.find(key); it != assets->entries.end())
			if (auto shared = it->second.lock())
				return shared;
	}
	auto shared = std::make_shared<const Schematic>(load_schem(file));
	if (!shared->voxels.empty()) {
		std::lock_guard lock(assets->mutex);
		if (const auto it = assets->entries.find(key); it != assets->entries.end())
			if (auto existing = it->second.lock())
				return existing;
		if (assets->entries.size() >= 1024)
			std::erase_if(assets->entries,
					[](const auto &entry) { return entry.second.expired(); });
		assets->entries.insert_or_assign(key, shared);
	}
	return shared;
}
int min_log_y(const Schematic &s)
{
	return s.min_log_vy;
}
Schematic tree_only(const structures::SchemDocument &in)
{
	// Retain only the data Rust's tree schematic needs; general schematic
	// offsets and block entities are irrelevant after tree decoding.
	Schematic out;
	constexpr int dimension_max = std::numeric_limits<std::int16_t>::max();
	if (in.width <= 0 || in.height <= 0 || in.length <= 0 || in.width > dimension_max ||
			in.height > dimension_max || in.length > dimension_max)
		return out;
	out.width = in.width;
	out.height = in.height;
	out.length = in.length;
	bool unsupported_coordinate = false;
	const auto append = [&](int x, int y, int z, Block block) {
		constexpr int coordinate_max = std::numeric_limits<std::int16_t>::max();
		if (x < 0 || y < 0 || z < 0 || x > coordinate_max || y > coordinate_max ||
				z > coordinate_max) {
			unsupported_coordinate = true;
			return;
		}
		out.voxels.push_back({static_cast<std::int16_t>(x), static_cast<std::int16_t>(y),
				static_cast<std::int16_t>(z), block});
	};
	for (const auto &v : in.voxels) {
		if (v.block.empty()) {
			if (v.resolved_block != Block{})
				append(v.x, v.y, v.z, v.resolved_block);
		} else if (const auto block = map_block(v.block))
			append(v.x, v.y, v.z, *block);
	}
	if (unsupported_coordinate)
		return {};
	drop_stray_leaves(out);
	// Sponge schematics frequently carry an air pad below the root. Rust removes
	// it at load time so every tree has a stable y=0 floor independent of the
	// editor/exporter that produced the asset.
	finalize_tree_schematic(out);
	return out;
}
bool has_leaves(const Schematic &s)
{
	return std::any_of(s.voxels.begin(), s.voxels.end(),
			[&](const auto &v) { return is_leaf_block(v.block); });
}
TreeSize schematic_size(const Schematic &s)
{
	return size_for_height(s.height);
}

bool low_wood_clear(const world_editor::WorldEditor &editor, const Schematic &schem,
		unsigned rotation, int anchor_x, int anchor_z,
		const std::function<bool(int, int)> &keep_off, const std::function<int()> &base_y)
{
	const bool quarter = (rotation & 1u) != 0;
	const int fw = quarter ? schem.length : schem.width;
	const int fl = quarter ? schem.width : schem.length;
	const int cx = (fw - 1) / 2;
	const int cz = (fl - 1) / 2;
	std::optional<int> resolved_base;
	for (const auto &[vx, vz, vy16] : schem.wood_columns) {
		const auto [rx, rz] = rotate_xz(vx, vz, schem.width, schem.length, rotation);
		const int wx = anchor_x + rx - cx;
		const int wz = anchor_z + rz - cz;
		if (!keep_off(wx, wz))
			continue;
		const int vy = vy16;
		const int bottom =
				vy <= schem.min_log_vy + 2
						? std::numeric_limits<int>::min()
						: (resolved_base ? *resolved_base : *(resolved_base = base_y())) +
								  vy;
		if (in_headroom(editor, wx, bottom, wz))
			return false;
	}
	return true;
}

bool wood_in(const Schematic &schem, unsigned rotation, int anchor_x, int anchor_z,
		const std::function<bool(int, int)> &held)
{
	const bool quarter = (rotation & 1u) != 0;
	const int fw = quarter ? schem.length : schem.width;
	const int fl = quarter ? schem.width : schem.length;
	const int cx = (fw - 1) / 2, cz = (fl - 1) / 2;
	return std::any_of(schem.wood_columns.begin(), schem.wood_columns.end(),
			[&](const auto &column) {
				const auto [vx, vz, vy] = column;
				(void)vy;
				const auto [rx, rz] =
						rotate_xz(vx, vz, schem.width, schem.length, rotation);
				return held(anchor_x + rx - cx, anchor_z + rz - cz);
			});
}

bool covers_any(const Schematic &schem, unsigned rotation, int anchor_x, int anchor_z,
		const CoordinateBitmap &kept)
{
	const bool quarter = (rotation & 1u) != 0;
	const int fw = quarter ? schem.length : schem.width;
	const int fl = quarter ? schem.width : schem.length;
	const int x0 = anchor_x - (fw - 1) / 2;
	const int z0 = anchor_z - (fl - 1) / 2;
	if (!kept.any_in(x0, z0, x0 + fw - 1, z0 + fl - 1))
		return false;
	return std::any_of(schem.voxels.begin(), schem.voxels.end(), [&](const auto &voxel) {
		const auto [rx, rz] =
				rotate_xz(voxel.x, voxel.z, schem.width, schem.length, rotation);
		return kept.contains(x0 + rx, z0 + rz);
	});
}

std::pair<int, int> slot_cell(int x, int z, int spacing)
{
	const int s = std::max(1, spacing);
	const auto wrap_i32 = [](std::uint32_t value) {
		return std::bit_cast<std::int32_t>(value);
	};
	const auto add = [&](int a, int b) {
		return wrap_i32(std::uint32_t(a) + std::uint32_t(b));
	};
	const auto mul = [&](int a, std::uint32_t b) {
		return wrap_i32(std::uint32_t(a) * b);
	};
	const auto euclid_div = [s](int v) -> std::int32_t {
		const auto wide = static_cast<std::int64_t>(v);
		return static_cast<std::int32_t>(wide >= 0 ? wide / s : -((-wide + s - 1) / s));
	};
	const auto cz = euclid_div(z);
	const auto shift_hash = land_cover::coord_hash(add(mul(cz, 0x3d3du), 5), 0x5107);
	const int shift = static_cast<int>(shift_hash % static_cast<std::uint32_t>(s));
	const auto cx = euclid_div(add(x, -shift));
	const int x0 = add(mul(cx, static_cast<std::uint32_t>(s)), shift);
	const int z0 = mul(cz, static_cast<std::uint32_t>(s));
	return {x0, z0};
}

std::pair<int, int> trunk_slot_s(int x, int z, int spacing)
{
	const int s = std::max(1, spacing);
	const auto [x0, z0] = slot_cell(x, z, s);
	const auto wrap_i32 = [](std::uint32_t value) {
		return std::bit_cast<std::int32_t>(value);
	};
	const auto add = [&](int a, int b) {
		return wrap_i32(std::uint32_t(a) + std::uint32_t(b));
	};
	const auto mul = [&](int a, std::uint32_t b) {
		return wrap_i32(std::uint32_t(a) * b);
	};
	const auto hx = add(mul(x0, 0x1f1fu), 17);
	const auto hz = add(mul(z0, 0x2b2bu), 91);
	const auto h = land_cover::coord_hash(hx, hz);
	const std::uint32_t reach = static_cast<std::uint32_t>(std::max(s - 1, 1));
	return {add(x0, static_cast<int>(h % reach)),
			add(z0, static_cast<int>((h / reach) % reach))};
}

std::pair<int, int> rotate_xz(int x, int z, int width, int length, unsigned rotation)
{
	switch (rotation & 3u) {
	case 1:
		return {length - 1 - z, x};
	case 2:
		return {width - 1 - x, length - 1 - z};
	case 3:
		return {z, width - 1 - x};
	default:
		return {x, z};
	}
}

bool place_schematic(world_editor::WorldEditor &editor, const Schematic &s, int x, int y,
		int z, unsigned rot)
{
	bool placed = false;
	const bool quarter = (rot & 1u) != 0;
	const int final_w = quarter ? s.length : s.width;
	const int final_l = quarter ? s.width : s.length;
	const int center_x = (final_w - 1) / 2;
	const int center_z = (final_l - 1) / 2;
	for (const auto &v : s.voxels) {
		const auto [px, pz] = rotate_xz(v.x, v.z, s.width, s.length, rot);
		const Block b = v.block;
		if (b != Block{}) {
			editor.set_block_absolute(b, x + px - center_x, y + v.y, z + pz - center_z);
			placed = true;
		}
	}
	return placed;
}

namespace
{
using TreeVoxel = std::tuple<int, int, int>;
using ReplacedTreeVoxel = std::pair<TreeVoxel, std::optional<BlockWithProperties>>;

std::set<TreeVoxel> tree_reach(
		const std::set<TreeVoxel> &over, const std::set<TreeVoxel> &seeds)
{
	auto seen = seeds;
	std::deque<TreeVoxel> todo(seeds.begin(), seeds.end());
	while (!todo.empty()) {
		const auto [x, y, z] = todo.front();
		todo.pop_front();
		for (int dx = -1; dx <= 1; ++dx)
			for (int dy = -1; dy <= 1; ++dy)
				for (int dz = -1; dz <= 1; ++dz) {
					const TreeVoxel next{x + dx, y + dy, z + dz};
					if (over.contains(next) && seen.insert(next).second)
						todo.push_back(next);
				}
	}
	return seen;
}

bool is_named_leaf(const world_editor::WorldEditor &editor, const Block &block)
{
	const auto name = editor.block_name(block);
	return is_leaf_block(block) || (name && name->ends_with("_leaves"));
}

void prune_cut_wood(world_editor::WorldEditor &editor, const std::set<TreeVoxel> &model,
		const std::vector<ReplacedTreeVoxel> &wrote, int root_top)
{
	std::set<TreeVoxel> standing;
	for (const auto &[x, y, z] : model)
		if (const auto block = editor.get_block_absolute(x, y, z);
				block && is_log_block(*block))
			standing.emplace(x, y, z);
	if (std::none_of(standing.begin(), standing.end(),
				[&](const auto &p) { return std::get<1>(p) <= root_top; }))
		return;

	const auto &loose = ground_decoration::loose_plant_blocks();
	auto rests = [&](const TreeVoxel &p) {
		const auto [x, y, z] = p;
		if (const auto below = editor.get_block_absolute(x, y - 1, z))
			if (!is_log_block(*below) && !is_named_leaf(editor, *below) &&
					std::find(loose.begin(), loose.end(), *below) == loose.end() &&
					*below != block_definitions::WATER)
				return true;
		for (int dx = -1; dx <= 1; ++dx)
			for (int dy = -1; dy <= 1; ++dy)
				for (int dz = -1; dz <= 1; ++dz) {
					const TreeVoxel neighbour{x + dx, y + dy, z + dz};
					if (model.contains(neighbour))
						continue;
					if (const auto block =
									editor.get_block_absolute(x + dx, y + dy, z + dz);
							block && is_log_block(*block))
						return true;
				}
		return false;
	};
	std::set<TreeVoxel> held_seeds;
	for (const auto &p : standing)
		if (std::get<1>(p) <= root_top || rests(p))
			held_seeds.insert(p);
	const auto held = tree_reach(standing, held_seeds);
	std::set<TreeVoxel> foot;
	for (const auto &p : model)
		if (std::get<1>(p) <= root_top)
			foot.insert(p);
	const auto drawn = tree_reach(model, foot);
	const std::vector<Block> no_blacklist;
	for (const auto &[p, before] : wrote) {
		if (!drawn.contains(p) || held.contains(p) || !standing.contains(p))
			continue;
		const auto [x, y, z] = p;
		if (before && (is_named_leaf(editor, before->block) ||
							  std::find(loose.begin(), loose.end(), before->block) ==
									  loose.end()))
			editor.set_block_with_properties_absolute(
					*before, x, y, z, nullptr, &no_blacklist);
		else
			editor.clear_block_absolute(x, y, z);
	}
}
} // namespace

bool place_schematic_tree(world_editor::WorldEditor &editor, const Schematic &s,
		int anchor_x, int anchor_z, int base_y, unsigned rot,
		const std::vector<Block> &blacklist, const BuildingFootprintBitmap *footprints,
		int y_offset)
{
	using namespace block_definitions;
	const int fw = (rot & 1) ? s.length : s.width;
	const int fl = (rot & 1) ? s.width : s.length;
	if (fw <= 0 || fl <= 0)
		return false;
	const int cx = (fw - 1) / 2, cz = (fl - 1) / 2;
	const auto is_log = is_log_block;
	// Snapshot before stamping: tree voxels must never count as their own roof.
	// Match Rust's compact per-column array and skip the whole probe when the
	// footprint does not intersect this crown. Most trees are outside buildings,
	// so avoiding a map allocation and height scan there is significant.
	using RoofTop = std::pair<int, bool>;
	std::optional<std::vector<RoofTop>> roof_tops;
	if (footprints) {
		bool overlaps = false;
		constexpr int reach = Tree::EAVE_REACH;
		for (int rx = -reach; rx < fw + reach && !overlaps; ++rx)
			for (int rz = -reach; rz < fl + reach; ++rz)
				if (footprints->contains(anchor_x + rx - cx, anchor_z + rz - cz)) {
					overlaps = true;
					break;
				}
		if (overlaps) {
			roof_tops.emplace(static_cast<std::size_t>(fw) * fl,
					RoofTop{std::numeric_limits<int>::min(), false});
			for (int rx = 0; rx < fw; ++rx)
				for (int rz = 0; rz < fl; ++rz) {
					const int wx = anchor_x + rx - cx, wz = anchor_z + rz - cz;
					auto &top = (*roof_tops)[static_cast<std::size_t>(rx) * fl + rz];
					if (footprints->contains(wx, wz)) {
						top.first = editor.highest_block_between(
												  wx, wz, base_y, base_y + s.height)
											.value_or(base_y + s.height);
					} else if (const auto y = Tree::eave_top(editor, *footprints, wx, wz,
									   base_y, base_y + s.height)) {
						top = {*y, true};
					}
				}
		}
	}
	struct Root
	{
		int top;
		Block block;
	};
	std::unordered_map<std::pair<int, int>, Root, TreeCellHash> trunk_bottom;
	trunk_bottom.reserve(static_cast<std::size_t>(s.width) * s.length);
	std::unordered_map<std::pair<int, int>, Root, TreeCellHash> base_logs;
	std::vector<ReplacedTreeVoxel> wrote_wood;
	bool cut = false;
	const auto &loose = ground_decoration::loose_plant_blocks();
	const auto &lower_halves = ground_decoration::plant_lower_half_blocks();
	const auto &stacked_parts = ground_decoration::stacked_plant_parts();
	bool placed = false;
	for (const auto &v : s.voxels) {
		const auto [rx, rz] = rotate_xz(v.x, v.z, s.width, s.length, rot);
		const int wx = anchor_x + rx - cx, wz = anchor_z + rz - cz;
		const int wy = base_y + v.y;
		const bool log = is_log(v.block);
		if (editor.in_drawn(wx, wz)) {
			cut |= log;
			continue;
		}
		const RoofTop roof =
				roof_tops ? (*roof_tops)[static_cast<std::size_t>(rx) * fl + rz]
						  : RoofTop{std::numeric_limits<int>::min(), false};
		if (roof.first != std::numeric_limits<int>::min() && wy <= roof.first &&
				!(roof.second && log)) {
			cut |= log;
			continue;
		}
		if (!log && (editor.check_for_block_absolute(wx, wy - 1, wz,
							 std::optional<std::vector<Block>>({WATER})) ||
							in_headroom(editor, wx, wy, wz)))
			continue;
		if (log && (editor.check_for_block(
							wx, 0, wz, std::optional<std::vector<Block>>({WATER})) ||
						   (v.y <= s.min_log_vy + ROOT_BASE_VY &&
								   editor.is_lc_water(wx, wz)))) {
			cut = true;
			continue;
		}
		const Block block = v.block;
		bool wrote = false;
		if (log) {
			const auto before = editor.get_block_with_properties_absolute(wx, wy, wz);
			BlockWithProperties replacement{block};
			if (before) {
				// Keep the immutable Java-state and raw NBT payload together. Rebuilding
				// from property_values() loses payloads that have no string properties.
				replacement.properties = before->properties;
				replacement.nbt_properties = before->nbt_properties;
			}
			wrote = editor.try_set_block_with_properties_absolute(
					replacement, wx, wy, wz, std::nullopt, blacklist);
			if (wrote && (!before || !is_log_block(before->block)))
				wrote_wood.emplace_back(TreeVoxel{wx, wy, wz}, before);
			cut |= !wrote;
		} else {
			const auto existing = editor.get_block_absolute(wx, wy, wz);
			const bool blocked = existing && std::find(blacklist.begin(), blacklist.end(),
													 *existing) != blacklist.end();
			if (!blocked && (!existing || !Tree::is_trim(editor, *existing)))
				wrote = editor.try_set_block_absolute(
						block, wx, wy, wz, std::nullopt, blacklist);
		}
		placed |= wrote;
		if (wrote) {
			const auto above = editor.get_block_absolute(wx, wy + 1, wz);
			if (above && ground_decoration::is_undergrowth(*above)) {
				editor.set_block_absolute(AIR, wx, wy + 1, wz, &loose, nullptr);
				if (std::find(lower_halves.begin(), lower_halves.end(), *above) !=
						lower_halves.end())
					editor.set_block_absolute(
							AIR, wx, wy + 2, wz, &stacked_parts, nullptr);
			}
		}
		if (log) {
			ground_decoration::clear_undergrowth_under_trunk(editor, wx, wy, wz);
			const auto cell = std::pair{wx, wz};
			const auto it = trunk_bottom.find(cell);
			if (it == trunk_bottom.end() || wy < it->second.top)
				trunk_bottom[cell] = {wy, block};
			if (v.y >= 0) {
				const auto base_it = base_logs.find(cell);
				if (base_it == base_logs.end() || wy < base_it->second.top)
					base_logs[cell] = {wy, block};
			}
		}
	}
	int lowest = std::numeric_limits<int>::max();
	for (const auto &[cell, root] : trunk_bottom)
		lowest = std::min(lowest, root.top);
	auto root_blacklist = blacklist;
	root_blacklist.insert(root_blacklist.end(),
			{BLACK_CONCRETE, GRAY_CONCRETE_POWDER, CYAN_TERRACOTTA, GRAY_CONCRETE,
					LIGHT_GRAY_CONCRETE, DIRT_PATH, COBBLED_DEEPSLATE});
	for (const auto &[cell, root] : trunk_bottom) {
		const auto [wx, wz] = cell;
		if (root.top > lowest + ROOT_BASE_VY || editor.is_lc_water(wx, wz))
			continue;
		const int from = std::max(
				root.top - 1 - ROOT_MAX, editor.get_absolute_y(wx, y_offset, wz));
		for (int wy = from; wy < root.top; ++wy)
			placed |= editor.try_set_block_absolute(
					root.block, wx, wy, wz, std::nullopt, root_blacklist);
	}
	// Rooted base columns that still start one to three blocks above local ground
	// must bridge the gap; branches and raised root columns stay untouched.
	int lowest_base_y = std::numeric_limits<int>::max();
	for (const auto &[cell, root] : base_logs)
		lowest_base_y = std::min(lowest_base_y, root.top);
	for (const auto &[cell, root] : base_logs) {
		const auto [wx, wz] = cell;
		if (root.top != lowest_base_y || editor.is_lc_water(wx, wz))
			continue;
		const int ground_y = editor.get_absolute_y(wx, y_offset, wz);
		const int gap = root.top - ground_y;
		if (gap < 1 || gap > 3)
			continue;
		for (int wy = ground_y; wy < root.top; ++wy)
			placed |= editor.try_set_block_absolute(
					root.block, wx, wy, wz, std::nullopt, root_blacklist);
	}
	if (cut) {
		std::set<TreeVoxel> model;
		for (const auto &voxel : s.voxels) {
			if (!is_log(voxel.block))
				continue;
			const auto [rx, rz] = rotate_xz(voxel.x, voxel.z, s.width, s.length, rot);
			model.emplace(anchor_x + rx - cx, base_y + voxel.y, anchor_z + rz - cz);
		}
		prune_cut_wood(editor, model, wrote_wood, base_y + s.min_log_vy + ROOT_BASE_VY);
	}
	return placed;
}

bool place_schematic_rooted(world_editor::WorldEditor &editor, const Schematic &s, int x,
		int ground_y, int z, unsigned rotation)
{
	// Keep this compatibility entry point on the same water, footprint, and
	// root rules as the active tree pipeline.
	return place_schematic_tree(editor, s, x, z, ground_y, rotation, {}, nullptr, 0);
}
}
