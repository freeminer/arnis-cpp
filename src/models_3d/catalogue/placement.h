#pragma once

#include "../client.h"
#include "../voxelize.h"

#include <cstddef>
#include <string>
#include <utility>
#include <vector>

namespace arnis
{
class ProcessedElement;
struct Args;
namespace geographic
{
class LLBBox;
}
namespace world_editor
{
struct WorldEditor;
}
}

namespace arnis::models_3d::catalogue
{
struct Placement
{
	Entry entry;
	std::vector<Voxel> voxels;
	std::array<int, 4> footprint{}; // min x, min z, max x, max z
};

struct PrescanResult
{
	std::vector<Placement> placements;
	std::vector<std::pair<std::string, std::uint64_t>> suppressed;
	std::vector<std::pair<int, int>> deferred_regions;
};

PrescanResult prescan(const std::vector<ProcessedElement> &, const Args &,
		const geographic::LLBBox &, Client &,
		const std::vector<std::pair<std::string, std::uint64_t>> &already_suppressed =
				{});
std::vector<std::vector<std::pair<int, int>>> placement_regions(const PrescanResult &);
std::size_t place_catalogue_models(world_editor::WorldEditor &, const PrescanResult &,
		const std::vector<std::size_t> *indices = nullptr);
} // namespace arnis::models_3d::catalogue
