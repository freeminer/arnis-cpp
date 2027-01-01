#include "gate.h"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <unordered_map>
#include <unordered_set>

namespace arnis::models_3d::catalogue
{
namespace
{
constexpr float MAX_FLOATING = 0.02f;
constexpr float MAX_SPECKS = 0.01f;
constexpr std::size_t SPECK_BLOCKS = 8;
constexpr float MAX_OUTSIDE = 0.15f;
constexpr float MAX_UNMAPPED = 0.2f;
constexpr float MIN_OPENINGS = 0.5f;
constexpr float MIN_WIDE_GLASS = 0.15f;
constexpr float MAX_CROWN = 0.5f;
constexpr float MIN_MONUMENT = 12.0f;
constexpr double OUTLINE_TOLERANCE = 2.0;
constexpr float GROUND_LAYERS = 2.0f;
constexpr float WORLD_SLACK = 2.0f;

using Position = std::array<int, 3>;
struct PositionHash
{
	std::size_t operator()(const Position &p) const noexcept
	{
		std::size_t h = std::hash<int>{}(p[0]);
		for (const int v : {p[1], p[2]})
			h ^= std::hash<int>{}(v) + std::size_t(0x9e3779b9u) + (h << 6) + (h >> 2);
		return h;
	}
};
struct Column
{
	int x, z;
	bool operator==(const Column &) const = default;
};
struct ColumnHash
{
	std::size_t operator()(const Column &p) const noexcept
	{
		std::size_t h = std::hash<int>{}(p.x);
		h ^= std::hash<int>{}(p.z) + std::size_t(0x9e3779b9u) + (h << 6) + (h >> 2);
		return h;
	}
};

bool fail(std::string *why, std::string message)
{
	if (why)
		*why = std::move(message);
	return false;
}
} // namespace

int Scale::across_blocks(float blocks) const
{
	const float rounded = std::round(blocks * across);
	if (!std::isfinite(rounded))
		return 1;
	return std::max(1,
			static_cast<int>(std::clamp(rounded, float(std::numeric_limits<int>::min()),
					float(std::numeric_limits<int>::max()))));
}

int Scale::up_blocks(float blocks) const
{
	const float rounded = std::round(blocks * up);
	if (!std::isfinite(rounded))
		return 1;
	return std::max(1,
			static_cast<int>(std::clamp(rounded, float(std::numeric_limits<int>::min()),
					float(std::numeric_limits<int>::max()))));
}

float Measures::opening_share() const
{
	return static_cast<float>(lit_wall_cells) /
		   static_cast<float>(std::max<std::size_t>(wall_cells, 1));
}

bool outline_contains(
		const std::vector<std::array<double, 2>> &ring, std::array<double, 2> p)
{
	if (ring.size() < 3)
		return false;
	bool inside = false;
	std::size_t j = ring.size() - 1;
	for (std::size_t i = 0; i < ring.size(); ++i) {
		const auto &a = ring[i];
		const auto &b = ring[j];
		if ((a[1] > p[1]) != (b[1] > p[1]) &&
				p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0])
			inside = !inside;
		j = i;
	}
	return inside;
}

double outline_edge_distance(
		const std::vector<std::array<double, 2>> &ring, std::array<double, 2> p)
{
	if (ring.size() < 3)
		return std::numeric_limits<double>::infinity();
	double best = std::numeric_limits<double>::infinity();
	for (std::size_t i = 0; i < ring.size(); ++i) {
		const auto &a = ring[i];
		const auto &b = ring[(i + 1) % ring.size()];
		const double dx = b[0] - a[0], dz = b[1] - a[1];
		const double length2 = dx * dx + dz * dz;
		const double t =
				length2 > 0.0
						? std::clamp(((p[0] - a[0]) * dx + (p[1] - a[1]) * dz) / length2,
								  0.0, 1.0)
						: 0.0;
		best = std::min(best, std::hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dz));
	}
	return best;
}

std::optional<float> outside_outline_share(const std::vector<Position> &voxels,
		const std::vector<std::vector<std::array<double, 2>>> &outline, Scale scale)
{
	std::vector<const std::vector<std::array<double, 2>> *> rings;
	for (const auto &ring : outline)
		if (ring.size() >= 3)
			rings.push_back(&ring);
	if (rings.empty())
		return std::nullopt;
	const double tolerance = std::max(OUTLINE_TOLERANCE * scale.across, 1.0);
	std::unordered_set<Column, ColumnHash> columns;
	for (const auto &p : voxels)
		columns.insert({p[0], p[2]});
	std::size_t outside = 0;
	for (const auto &col : columns) {
		const std::array<double, 2> point{col.x + 0.5, col.z + 0.5};
		const bool inside =
				std::any_of(rings.begin(), rings.end(), [&](const auto *ring) {
					return outline_contains(*ring, point) ||
						   outline_edge_distance(*ring, point) <= tolerance;
				});
		outside += !inside;
	}
	return static_cast<float>(outside) /
		   static_cast<float>(std::max<std::size_t>(columns.size(), 1));
}

std::pair<std::size_t, std::size_t> loose_component_blocks(
		const std::vector<Position> &voxels, Scale scale)
{
	if (voxels.empty())
		return {};
	int lowest = voxels.front()[1];
	for (const auto &p : voxels)
		lowest = std::min(lowest, p[1]);
	const int ground_layers = scale.up_blocks(GROUND_LAYERS);
	const float speck_limit =
			float(SPECK_BLOCKS) * scale.across * scale.across * scale.up;
	std::unordered_set<Position, PositionHash> occupied(voxels.begin(), voxels.end());
	std::unordered_set<Position, PositionHash> seen;
	seen.reserve(occupied.size());
	std::size_t floating = 0, specks = 0;
	for (const auto &start : voxels) {
		if (!seen.insert(start).second)
			continue;
		std::size_t size = 0;
		bool grounded = false;
		std::deque<Position> queue{start};
		while (!queue.empty()) {
			const auto p = queue.front();
			queue.pop_front();
			++size;
			grounded |= p[1] < lowest + ground_layers;
			for (int dx = -1; dx <= 1; ++dx)
				for (int dy = -1; dy <= 1; ++dy)
					for (int dz = -1; dz <= 1; ++dz) {
						const Position q{p[0] + dx, p[1] + dy, p[2] + dz};
						if (occupied.contains(q) && seen.insert(q).second)
							queue.push_back(q);
					}
		}
		if (!grounded)
			floating += size;
		if (static_cast<float>(size) < speck_limit)
			specks += size;
	}
	return {floating, specks};
}

bool check_conversion(const std::vector<Position> &voxels,
		const std::vector<std::vector<std::array<double, 2>>> &outline, Scale scale,
		float slack, std::string *why)
{
	const float count = static_cast<float>(std::max<std::size_t>(voxels.size(), 1));
	const auto [floating, specks] = loose_component_blocks(voxels, scale);
	if (static_cast<float>(floating) / count > MAX_FLOATING * slack)
		return fail(why, std::to_string(floating) + " of " +
								 std::to_string(voxels.size()) + " blocks float");
	if (static_cast<float>(specks) / count > MAX_SPECKS * slack)
		return fail(why, std::to_string(specks) + " of " + std::to_string(voxels.size()) +
								 " blocks are specks");
	if (const auto outside = outside_outline_share(voxels, outline, scale);
			outside && *outside > MAX_OUTSIDE * slack) {
		const auto percent = static_cast<int>(std::lround(*outside * 100.0f));
		return fail(why, std::to_string(percent) + "% stands outside the outline");
	}
	return true;
}

bool check_built(const std::vector<Position> &voxels,
		const std::vector<std::vector<std::array<double, 2>>> &outline, Scale scale,
		std::string *why)
{
	return check_conversion(voxels, outline, scale, WORLD_SLACK, why);
}

bool check(const std::vector<Position> &voxels,
		const std::vector<std::vector<std::array<double, 2>>> &outline, const Measures &m,
		Scale scale, std::string *why)
{
	if (!check_conversion(voxels, outline, scale, 1.0f, why))
		return false;
	const float count = static_cast<float>(std::max<std::size_t>(voxels.size(), 1));
	if (static_cast<float>(m.unmapped) / count > MAX_UNMAPPED)
		return fail(why, std::to_string(m.unmapped) + " blocks of unknown material");
	if (m.glass_in_model && m.glass_blocks == 0)
		return fail(why, "its glass is lost");
	if (m.kind == Kind::Building && m.opening_share() < MIN_OPENINGS) {
		const auto percent = static_cast<int>(std::lround(m.opening_share() * 100.0f));
		return fail(why,
				"its walls are blind (" + std::to_string(percent) + "% near a window)");
	}
	const auto &fronts = m.fronts;
	const float panes = static_cast<float>(fronts.wide_glass) /
						static_cast<float>(std::max<std::size_t>(fronts.cells, 1));
	const bool crowned = static_cast<float>(fronts.high_columns) <=
						 MAX_CROWN * static_cast<float>(fronts.columns);
	if (m.kind == Kind::Building && panes < MIN_WIDE_GLASS) {
		const auto percent = static_cast<int>(std::lround(panes * 100.0f));
		return fail(why, "its windows do not read (" + std::to_string(percent) +
								 "% of its fronts in panes)");
	}
	if (m.kind == Kind::Worship && !crowned && panes < MIN_WIDE_GLASS)
		return fail(why, "it has no tower or dome and its windows do not read");
	if (m.kind == Kind::Monument &&
			static_cast<float>(m.height) <
					static_cast<float>(scale.up_blocks(MIN_MONUMENT)))
		return fail(why,
				"at " + std::to_string(m.height) + " blocks it is too small to show");
	return true;
}
} // namespace arnis::models_3d::catalogue
