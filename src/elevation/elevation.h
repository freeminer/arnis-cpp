#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <tuple>
#include <utility>
#include <vector>

namespace arnis::geographic
{
class LLBBox;
}

namespace arnis::elevation
{

inline constexpr int MAX_Y = 319;
inline constexpr std::size_t MAX_ELEVATION_GRID_DIM = 16384;
inline constexpr std::size_t MAX_ELEVATION_GRID_CELLS =
		MAX_ELEVATION_GRID_DIM * MAX_ELEVATION_GRID_DIM;

// Compact per-row record of the native source resolution behind resampled
// heights. Consecutive equal resolutions are represented as one run.
struct SourceRow
{
	std::vector<std::pair<std::uint32_t, float>> runs;
	void push(std::size_t column, float metres)
	{
		if (runs.empty() || runs.back().second != metres)
			runs.emplace_back(static_cast<std::uint32_t>(column), metres);
	}
};

struct SourcePixels
{
	struct SurfaceLattice
	{
		std::size_t step{1}, cols{}, rows{};
		std::vector<std::uint8_t> values;
		bool at(std::size_t x, std::size_t z) const;
	};

	std::vector<SourceRow> rows;
	std::optional<SurfaceLattice> surface;
	std::size_t height() const { return rows.size(); }
	const SourceRow &row(std::size_t index) const { return rows[index]; }
	static std::pair<std::size_t, std::size_t> lattice_dims(
			std::size_t width, std::size_t height, std::size_t step);
	void mark_surface_model(std::size_t width, std::size_t step,
			const std::vector<std::uint8_t> &values, float surface_metres);
	bool knows_surface_model() const { return surface.has_value(); }
	bool any_surface_model() const;
	double surface_share(std::size_t x, std::size_t z) const;
};

struct ElevationData
{
	std::vector<std::vector<double>> heights;
	std::size_t width{0};
	std::size_t height{0};
	std::size_t world_width{0};
	std::size_t world_height{0};
	std::optional<SourcePixels> source_pixels;
	double min_height_m{0.0};
	double blocks_per_meter{0.0};
	int ground_level{0};
};

std::tuple<std::size_t, std::size_t, std::size_t, std::size_t> compute_grid_dims(
		const geographic::LLBBox &bbox, double scale);
std::tuple<std::size_t, std::size_t, std::size_t, std::size_t>
compute_grid_dims_for_world(std::size_t world_width, std::size_t world_height);

std::vector<std::vector<double>> gaussian_blur_grid(
		const std::vector<std::vector<double>> &grid, double sigma);
std::vector<std::vector<double>> gaussian_blur_grid_masked(
		const std::vector<std::vector<double>> &grid,
		const std::vector<std::vector<std::uint8_t>> &masked, double sigma,
		const std::function<void(double)> &report = {});

void fill_nan_values(std::vector<std::vector<double>> &heights);
void filter_elevation_outliers(std::vector<std::vector<double>> &heights);

}
