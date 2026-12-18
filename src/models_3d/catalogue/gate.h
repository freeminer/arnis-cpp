#pragma once

#include "index.h"
#include <array>
#include <cstddef>
#include <string>
#include <vector>

namespace arnis::models_3d::catalogue
{
struct Scale
{
	float across = 1.0f;
	float up = 1.0f;
	int across_blocks(float blocks) const;
	int up_blocks(float blocks) const;
};

struct Fronts
{
	std::size_t cells = 0, glass = 0, wide_glass = 0;
	std::size_t top_wall = 0, wall_kinds = 0, painted = 0, grey = 0;
	std::size_t pairs = 0, unlike = 0, columns = 0, high_columns = 0;
};

struct Measures
{
	std::size_t unmapped = 0;
	bool glass_in_model = false;
	std::size_t glass_blocks = 0, wall_cells = 0, lit_wall_cells = 0;
	Kind kind = Kind::Building;
	Fronts fronts;
	std::size_t height = 0;
	float opening_share() const;
};

bool outline_contains(
		const std::vector<std::array<double, 2>> &ring, std::array<double, 2> point);
double outline_edge_distance(
		const std::vector<std::array<double, 2>> &ring, std::array<double, 2> point);
std::optional<float> outside_outline_share(const std::vector<std::array<int, 3>> &voxels,
		const std::vector<std::vector<std::array<double, 2>>> &outline, Scale scale);
std::pair<std::size_t, std::size_t> loose_component_blocks(
		const std::vector<std::array<int, 3>> &voxels, Scale scale);
bool check_conversion(const std::vector<std::array<int, 3>> &voxels,
		const std::vector<std::vector<std::array<double, 2>>> &outline, Scale scale,
		float slack, std::string *why = nullptr);
bool check_built(const std::vector<std::array<int, 3>> &voxels,
		const std::vector<std::vector<std::array<double, 2>>> &outline, Scale scale,
		std::string *why = nullptr);
bool check(const std::vector<std::array<int, 3>> &voxels,
		const std::vector<std::vector<std::array<double, 2>>> &outline,
		const Measures &measures, Scale scale, std::string *why = nullptr);
} // namespace arnis::models_3d::catalogue
