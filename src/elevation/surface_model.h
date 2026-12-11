#pragma once

#include <cstdint>
#include <cstddef>
#include <tuple>
#include <utility>
#include <vector>

namespace arnis::canopy
{
class CanopyData;
}
namespace arnis::geographic
{
class LLBBox;
}
namespace arnis::land_cover
{
struct LandCoverData;
}
namespace arnis::elevation
{
struct SourcePixels;
inline constexpr double SURFACE_MODEL_UNMAPPED_HEIGHT_M = 9.0;

// Flattened building footprints for the raster surface-model correction.
struct SurfaceBuildings
{
	std::vector<std::pair<float, float>> points; // latitude, longitude
	std::vector<std::pair<std::uint32_t, std::uint32_t>> rings;
	std::vector<std::tuple<std::uint32_t, std::uint32_t, float>> buildings;
	void push(const std::vector<std::vector<std::pair<double, double>>> &rings,
			double height_m);
	bool empty() const { return buildings.empty(); }
};

std::size_t take_out_surface(std::vector<std::vector<double>> &heights,
		const geographic::LLBBox &bbox, const SurfaceBuildings &buildings,
		const canopy::CanopyData *canopy, const land_cover::LandCoverData *land_cover,
		const SourcePixels &source, double metres_per_cell);
}
