#pragma once
#include <cstdint>
#include <filesystem>
#include <vector>
#include <memory>
#include <functional>
#include <tuple>
#include "../structures/schem_decoder.h"
#include "tree_library.h"
#include "../floodfill_cache.h"
namespace arnis::trees
{
// Rust trees::Schematic counterpart. Keep only data used by tree selection and
// stamping; the general Sponge document's entities and placement offset are
// intentionally discarded after decoding.
struct Schematic
{
	struct Voxel
	{
		// Keep the resident tree-pack palette compact; Sponge dimensions are
		// validated against this range before coordinates enter the cache.
		std::int16_t x = 0, y = 0, z = 0;
		Block block;
	};

	int width = 0, height = 0, length = 0;
	std::vector<Voxel> voxels;
	// Lowest log voxel in each column, used to keep trunks and low branches out
	// of road/pedestrian headroom without scanning the full schematic per pick.
	std::vector<std::tuple<std::int16_t, std::int16_t, std::int16_t>> wood_columns;
	int min_log_vy = 0;
	std::uint32_t leaf_columns = 0;
};

std::optional<Block> map_block(const std::string &name);
int min_log_y(const Schematic &schem);
bool place_schematic_tree(world_editor::WorldEditor &editor, const Schematic &schem,
		int anchor_x, int anchor_z, int base_y, unsigned rot,
		const std::vector<Block> &blacklist, const BuildingFootprintBitmap *footprints,
		int y_offset);
Schematic tree_only(const structures::SchemDocument &schem);
// Rust's schematic contract rejects log-only assets (snags/cacti) from the
// regional tree selector; keep this predicate available to pack loaders.
bool has_leaves(const Schematic &schem);
// Rust load_schem counterpart for callers that already hold compressed
// Sponge schematic bytes (for example, asset providers that do not expose
// filesystem paths).
Schematic load_schem(const std::vector<std::uint8_t> &gzip_bytes);
Schematic load_schem_within(
		const std::vector<std::uint8_t> &gzip_bytes, int max_side, int max_height);
Schematic load_schem(const std::filesystem::path &file);
// Weak asset cache: selectors share immutable voxels; no cache owns them forever.
std::shared_ptr<const Schematic> load_schem_shared(const std::filesystem::path &file);
TreeSize schematic_size(const Schematic &schem);
bool low_wood_clear(const world_editor::WorldEditor &, const Schematic &,
		unsigned rotation, int anchor_x, int anchor_z,
		const std::function<bool(int, int)> &keep_off,
		const std::function<int()> &base_y);
bool wood_in(const Schematic &, unsigned rotation, int anchor_x, int anchor_z,
		const std::function<bool(int, int)> &held);
// True when any non-air voxel in the rotated tree occupies a kept-clear column.
bool covers_any(const Schematic &, unsigned rotation, int anchor_x, int anchor_z,
		const CoordinateBitmap &kept);
// One deterministic trunk position per lattice cell; shared by regional and
// canopy-driven placement so streamed tiles cannot disagree at their seam.
std::pair<int, int> slot_cell(int x, int z, int spacing);
std::pair<int, int> trunk_slot_s(int x, int z, int spacing);
// Rotate a schematic-local X/Z coordinate clockwise, preserving the Rust
// convention that dimensions refer to the unrotated asset.
std::pair<int, int> rotate_xz(int x, int z, int width, int length, unsigned rotation);
bool place_schematic(world_editor::WorldEditor &editor, const Schematic &schem, int x,
		int y, int z, unsigned rotation = 0);
bool place_schematic_rooted(world_editor::WorldEditor &editor, const Schematic &schem,
		int x, int ground_y, int z, unsigned rotation = 0);
}
