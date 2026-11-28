#include "way_segments.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <utility>

namespace arnis
{
namespace
{

void merge_segments(std::vector<std::vector<ProcessedNode>> &rings, bool by_id)
{
	auto nodes_match = [by_id](const ProcessedNode &a, const ProcessedNode &b) {
		if (a.id == b.id)
			return true;
		if (by_id)
			return false;
		return std::abs(static_cast<std::int64_t>(a.x) - b.x) <= 1 &&
			   std::abs(static_cast<std::int64_t>(a.z) - b.z) <= 1;
	};
	std::vector<bool> removed(rings.size(), false);
	std::vector<std::vector<ProcessedNode>> merged;
	for (std::size_t i = 0; i < rings.size(); ++i) {
		for (std::size_t j = 0; j < rings.size(); ++j) {
			if (i == j || removed[i] || removed[j])
				continue;
			const auto &x = rings[i];
			const auto &y = rings[j];
			if (x.empty() || y.empty())
				continue;
			if ((x.size() >= 4 && nodes_match(x.front(), x.back())) ||
					(y.size() >= 4 && nodes_match(y.front(), y.back())))
				continue;
			if (nodes_match(x.front(), y.front())) {
				removed[i] = removed[j] = true;
				auto result = x;
				std::reverse(result.begin(), result.end());
				result.insert(result.end(), std::next(y.begin()), y.end());
				merged.push_back(std::move(result));
			} else if (nodes_match(x.back(), y.back())) {
				removed[i] = removed[j] = true;
				auto result = x;
				result.insert(result.end(), std::next(y.rbegin()), y.rend());
				merged.push_back(std::move(result));
			} else if (nodes_match(x.front(), y.back())) {
				removed[i] = removed[j] = true;
				auto result = y;
				result.insert(result.end(), std::next(x.begin()), x.end());
				merged.push_back(std::move(result));
			} else if (nodes_match(x.back(), y.front())) {
				removed[i] = removed[j] = true;
				auto result = x;
				result.insert(result.end(), std::next(y.begin()), y.end());
				merged.push_back(std::move(result));
			}
		}
	}
	for (std::size_t i = removed.size(); i > 0; --i)
		if (removed[i - 1])
			rings.erase(rings.begin() + static_cast<std::ptrdiff_t>(i - 1));
	const auto merged_count = merged.size();
	for (auto &ring : merged)
		rings.push_back(std::move(ring));
	if (merged_count > 0)
		merge_segments(rings, by_id);
}
} // namespace

void merge_way_segments(std::vector<std::vector<ProcessedNode>> &rings)
{
	// Match real shared OSM nodes before clipped synthetic nodes that happen to
	// lie within one block; this is Rust's deterministic two-pass merge order.
	merge_segments(rings, true);
	merge_segments(rings, false);
}
} // namespace arnis
