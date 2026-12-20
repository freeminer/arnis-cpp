#include "voxelize.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <unordered_set>

namespace arnis::models_3d
{
namespace
{
struct Column
{
	int x, z;
	bool operator==(const Column &other) const { return x == other.x && z == other.z; }
};

struct ColumnHash
{
	std::size_t operator()(const Column &p) const noexcept
	{
		std::size_t h = std::hash<int>{}(p.x);
		h ^= std::hash<int>{}(p.z) + 0x9e3779b9u + (h << 6) + (h >> 2);
		return h;
	}
};

struct Cell
{
	int x, y, z;
	bool operator==(const Cell &other) const
	{
		return x == other.x && y == other.y && z == other.z;
	}
};

struct CellHash
{
	std::size_t operator()(const Cell &p) const noexcept
	{
		std::size_t h = std::hash<int>{}(p.x);
		h ^= std::hash<int>{}(p.y) + 0x9e3779b9u + (h << 6) + (h >> 2);
		h ^= std::hash<int>{}(p.z) + 0x9e3779b9u + (h << 6) + (h >> 2);
		return h;
	}
};

bool finite_triangle(const std::array<std::array<float, 3>, 3> &triangle)
{
	for (const auto &point : triangle)
		for (float value : point)
			if (!std::isfinite(value))
				return false;
	return true;
}
int restore_axis(int value, int offset)
{
	const auto sum = static_cast<long long>(value) + offset;
	return static_cast<int>(
			std::clamp(sum, static_cast<long long>(std::numeric_limits<int>::min()),
					static_cast<long long>(std::numeric_limits<int>::max())));
}
} // namespace

std::vector<Voxel> voxelize_solid_triangles(
		const std::vector<std::array<std::array<float, 3>, 3>> &triangles,
		const WorldTransform &transform, Block block, const Work *budget)
{
	Work default_work;
	const Work &work = budget ? *budget : default_work;
	std::array<int, 3> origin{};
	const auto local_transform = transform.framed(origin);
	std::vector<std::array<std::array<float, 3>, 3>> world;
	world.reserve(triangles.size());
	for (const auto &triangle : triangles) {
		auto mapped = triangle;
		for (auto &point : mapped)
			point = local_transform.apply(point);
		constexpr float FAR = 8'388'608.0f;
		if (finite_triangle(mapped) &&
				std::all_of(mapped.begin(), mapped.end(), [](const auto &p) {
					return std::all_of(p.begin(), p.end(),
							[](float v) { return std::abs(v) <= FAR; });
				}))
			world.push_back(mapped);
	}

	std::unordered_set<Cell, CellHash> cells;
	// The shell and the fill scan below must use the same transformed triangles.
	// Rasterizing the originals through voxelize_uniform_triangles transformed the
	// whole mesh a second time and built a temporary Voxel vector before copying
	// every cell into this set. Stream each already-transformed triangle into the
	// final cell set instead.
	for (const auto &triangle : world) {
		work.spend(64);
		visit_triangle_voxels(triangle, [&](const std::array<int, 3> &position) {
			work.spend(64);
			cells.insert({position[0], position[1], position[2]});
		});
	}

	// Jitter off voxel centres so the ray does not run along a shared mesh edge.
	constexpr float JX = 0.0123f;
	constexpr float JZ = 0.0371f;
	std::unordered_map<Column, std::vector<float>, ColumnHash> crossings;
	for (const auto &t : world) {
		const float ax = t[0][0], az = t[0][2];
		const float bx = t[1][0], bz = t[1][2];
		const float cx = t[2][0], cz = t[2][2];
		const float denominator = (bz - cz) * (ax - cx) + (cx - bx) * (az - cz);
		if (std::abs(denominator) < 1e-9f)
			continue;
		const int x0 = static_cast<int>(std::ceil(std::min({ax, bx, cx}) - JX));
		const int x1 = static_cast<int>(std::floor(std::max({ax, bx, cx}) - JX));
		const int z0 = static_cast<int>(std::ceil(std::min({az, bz, cz}) - JZ));
		const int z1 = static_cast<int>(std::floor(std::max({az, bz, cz}) - JZ));
		const auto span = [](int lo, int hi) -> std::uint64_t {
			return hi < lo ? 0 : std::uint64_t(std::int64_t(hi) - lo) + 1;
		};
		const auto nx = span(x0, x1), nz = span(z0, z1);
		if (nz && nx > std::numeric_limits<std::uint64_t>::max() / nz / 8)
			throw std::runtime_error("it takes too much work");
		work.spend(8ULL * nx * nz);
		for (int x = x0; x <= x1; ++x)
			for (int z = z0; z <= z1; ++z) {
				const float px = x + JX, pz = z + JZ;
				const float w0 =
						((bz - cz) * (px - cx) + (cx - bx) * (pz - cz)) / denominator;
				const float w1 =
						((cz - az) * (px - cx) + (ax - cx) * (pz - cz)) / denominator;
				const float w2 = 1.0f - w0 - w1;
				if (w0 < 0.0f || w1 < 0.0f || w2 < 0.0f)
					continue;
				const float y = w0 * t[0][1] + w1 * t[1][1] + w2 * t[2][1];
				crossings[{x, z}].push_back(y);
			}
	}

	for (auto &[column, hits] : crossings) {
		std::sort(hits.begin(), hits.end());
		// An odd crossing count means this column passes through an open mesh;
		// preserve its shell but do not invent an interior.
		if (hits.size() % 2 != 0)
			continue;
		for (std::size_t i = 0; i + 1 < hits.size(); i += 2) {
			const auto first = static_cast<long long>(std::ceil(hits[i]));
			const auto last = static_cast<long long>(std::floor(hits[i + 1]));
			if (last >= first)
				work.spend(64ULL * (std::uint64_t(last - first) + 1));
			for (long long y = first; y <= last; ++y) {
				if (y < std::numeric_limits<int>::min() ||
						y > std::numeric_limits<int>::max())
					continue;
				cells.insert({column.x, static_cast<int>(y), column.z});
			}
		}
	}

	std::vector<Voxel> result;
	result.reserve(cells.size());
	for (const auto &cell : cells) {
		result.push_back(
				{{restore_axis(cell.x, origin[0]), restore_axis(cell.y, origin[1]),
						 restore_axis(cell.z, origin[2])},
						block});
	}
	return result;
}
} // namespace arnis::models_3d
