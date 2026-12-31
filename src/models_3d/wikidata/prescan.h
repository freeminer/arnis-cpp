#pragma once
#include "wikidata_index.h"
#include "../../../../arnis_block.h"
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>
#include <functional>
namespace arnis
{
class ProcessedElement;
}
namespace arnis::models_3d
{
struct Voxel;
}
namespace arnis::models_3d::wikidata
{
inline constexpr float MAX_XZ_EXTENT_M = 225.0f;
struct Bounds
{
	int min_x = 0, min_z = 0, max_x = 0, max_z = 0;
	bool contains(int x, int z) const
	{
		return x >= min_x && x <= max_x && z >= min_z && z <= max_z;
	}
};
struct ResolvedPaletteLayers
{
	std::vector<float> y_max_frac;
	std::vector<std::vector<Block>> blocks;
	bool empty() const { return blocks.empty(); }
};
std::optional<ResolvedPaletteLayers> resolve_palette_layers(
		const std::optional<std::vector<WikidataEntry::PaletteLayer>> &source);
struct Placement
{
	std::uint64_t osm_id = 0;
	// Kept with the placement so fetch filtering can rebuild exactly the claims
	// this model owns (Rust only claims OSM geometry after its download works).
	std::string osm_kind;
	bool has_raw_footprint = false;
	std::string qid;
	int anchor_x = 0, anchor_z = 0;
	Bounds footprint{};
	double yaw_degrees = 0;
	std::optional<double> height_m, xz_extent_m;
	// Rust's contextual fallback palette. Used only by untextured/STL voxels.
	std::vector<Block> palette;
	// Rust resolves the source index's optional palette layers during prescan.
	std::optional<ResolvedPaletteLayers> palette_layers;
	// Rust converts and retains the mesh during prescan, so only a usable model
	// can suppress its OSM building. Sharing the vector avoids voxelizing the
	// same remote asset a second time during placement.
	std::shared_ptr<const std::vector<Voxel>> voxels;
	bool uses_context_palette = false;
};
struct SuppressionClaim
{
	std::pair<std::string, std::uint64_t> key;
	// Identity of the successful model placement that owns this claim. The
	// claimed key may be another building in its footprint; include kind because
	// OSM node, way, and relation ID spaces can overlap.
	std::pair<std::string, std::uint64_t> owner_key;
};
struct PrescanResult
{
	std::vector<Placement> placements;
	std::vector<std::pair<std::string, std::uint64_t>> suppressed;
	std::vector<SuppressionClaim> suppression_claims;
};
PrescanResult prescan(const std::vector<ProcessedElement> &elements, double rotation,
		double scale,
		const std::vector<std::pair<std::string, std::uint64_t>> &already_suppressed =
				{});
std::vector<std::pair<int, int>> deferred_regions(const PrescanResult &, double scale);
// Rust suppresses OSM geometry only after a model fetch succeeds.  Hosts that
// fetch during discovery can apply this filter before merging suppression IDs.
void retain_fetchable(
		PrescanResult &, const std::function<bool(const std::string &qid)> &);
void retain_convertible(PrescanResult &, const std::function<bool(Placement &)> &);
}
