#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <unordered_map>
#include <utility>
#include <vector>
#include "../coordinate_system/cartesian/xzbbox/xzbbox_enum.h"
namespace arnis
{
class ProcessedElement;
namespace highways
{
struct PairHash
{
	std::size_t operator()(const std::pair<int, int> &p) const noexcept
	{
		return std::hash<std::uint64_t>{}(
				(std::uint64_t(std::uint32_t(p.first)) << 32) | std::uint32_t(p.second));
	}
};
struct HighwayConnectivity
{
	struct EndGrade
	{
		std::pair<int, int> tip;
		std::pair<int, int> next;
		std::vector<int> levels;

		int level(int x, int z) const noexcept
		{
			const float dx = static_cast<float>(next.first - tip.first);
			const float dz = static_cast<float>(next.second - tip.second);
			const float run = static_cast<float>(
					std::max(std::max(std::abs(next.first - tip.first),
									 std::abs(next.second - tip.second)),
							1));
			const float ex = dx / run, ez = dz / run;
			const float inv = 1.0f / std::max(ex * ex + ez * ez,
											 std::numeric_limits<float>::epsilon());
			const int step = static_cast<int>(
					std::lround((static_cast<float>(x - tip.first) * ex +
										static_cast<float>(z - tip.second) * ez) *
								inv));
			const auto index = static_cast<std::size_t>(
					std::clamp(step, 0, static_cast<int>(levels.size()) - 1));
			return levels[index];
		}
	};
	using Ends = std::unordered_map<std::pair<int, int>, std::vector<int>, PairHash>;
	Ends ends;
	// Packed/sorted coordinates which occur in more than one distinct way.
	std::vector<std::uint64_t> shared;
	// How far the widest carriageway reaches from junction cells, packed by x/z.
	std::unordered_map<std::uint64_t, int> reach;
	// Profiles from a straight continuation, used only beneath the stamped cap
	// beyond the way's centerline endpoint.
	std::unordered_map<std::uint64_t, std::array<std::optional<EndGrade>, 2>>
			continuations;
	// One World bounds; profile pins here keep adjacent generation areas aligned.
	std::optional<cartesian::XZBBox> area;

	bool empty() const { return ends.empty(); }
	bool is_shared(int x, int z) const noexcept
	{
		const auto packed = (std::uint64_t(std::uint32_t(x)) << 32) | std::uint32_t(z);
		return std::binary_search(shared.begin(), shared.end(), packed);
	}
	int junction_reach(int x, int z) const noexcept
	{
		const auto packed = (std::uint64_t(std::uint32_t(x)) << 32) | std::uint32_t(z);
		const auto found = reach.find(packed);
		return found == reach.end() ? 0 : found->second;
	}
	std::optional<int> continuation_level(
			std::uint64_t way_id, bool last, int x, int z) const noexcept
	{
		const auto found = continuations.find(way_id);
		if (found == continuations.end())
			return std::nullopt;
		const auto &grade = found->second[static_cast<std::size_t>(last)];
		return grade && !grade->levels.empty() ? std::optional<int>(grade->level(x, z))
											   : std::nullopt;
	}
	void meet_at_edge_of(cartesian::XZBBox bounds) { area = std::move(bounds); }
};
HighwayConnectivity build_highway_connectivity_map(
		const std::vector<ProcessedElement> &elements, double scale = 1.0);
}
}
