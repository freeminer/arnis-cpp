#pragma once

#include "provider.h"
#include "wikidata/prescan.h"
#include "voxelize.h"
#include <cstddef>
#include <optional>
#include <span>
#include <vector>

namespace arnis::world_editor
{
struct WorldEditor;
}

namespace arnis::models_3d
{
struct ModelPlacementStats
{
	std::size_t attempted = 0, placed = 0, voxels = 0;
	void add(const ModelPlacementStats &other)
	{
		attempted += other.attempted;
		placed += other.placed;
		voxels += other.voxels;
	}
};

// Execute prescanned provider placements.  These are deliberately independent
// of the world exporter and therefore work for an in-memory mapgen host too.
// `indices == nullopt` places every entry; a present empty span places none.
ModelPlacementStats place_wikidata_prescan(ModelProvider &, world_editor::WorldEditor &,
		const wikidata::PrescanResult &, double blocks_per_meter,
		std::optional<std::span<const std::size_t>> indices = std::nullopt);
// Converts a Wikidata mesh at its absolute X/Z anchor and Y=0, without writing
// to a world. Prescan stores the result and only claims the source building if
// this conversion produces voxels.
std::vector<Voxel> convert_wikidata_model(
		const ModelAsset &, const wikidata::Placement &, double blocks_per_meter);
// Catalogue meshes use the same terrain grounding, foundation and tree-clear
// behavior as other remote model providers.
bool place_model_voxels_grounded(world_editor::WorldEditor &, std::vector<Voxel>,
		int ground_y, bool add_foundation = true);
}
