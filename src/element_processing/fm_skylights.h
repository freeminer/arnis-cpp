#pragma once

#include "../osm_parser.h"

#include <functional>
#include <memory>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>

struct XZBBox;
class WorldEditor;
namespace arnis
{
class CoordinateBitmap;
}

namespace arnis::element_processing::fm_skylights
{

struct CellHash
{
	std::size_t operator()(const std::pair<int, int> &cell) const noexcept;
};

using Cells = std::unordered_set<std::pair<int, int>, CellHash>;
inline constexpr std::string_view TAG = "arnis:ground_skylight";

struct Skylight
{
	ProcessedElement element;
	Cells cells;
};

bool is_skylight(const tags_t &tags);
void mark_open(std::vector<ProcessedElement> &elements,
		const std::unordered_map<std::uint64_t, std::uint64_t> &part_groups,
		const std::unordered_map<std::uint64_t, std::uint64_t> &relation_part_groups);
// Clear the ground-skylight marker when a building footprint covers the pane.
// `added` includes other building sources, such as Overture footprints, which
// must take part in the same overlap decision as parsed OSM buildings.
void settle(std::vector<ProcessedElement> &elements,
		const std::vector<ProcessedElement> &added);
std::vector<Skylight> take(std::vector<ProcessedElement> &elements,
		const std::function<bool(std::string_view, std::uint64_t)> &keep,
		const XZBBox &clip);
Cells columns(const std::vector<Skylight> &skylights,
		const std::function<bool(std::string_view, std::uint64_t)> &replaced,
		const std::function<bool(int, int)> &in_use);
std::shared_ptr<const CoordinateBitmap> bitmap(const Cells &cells, const XZBBox &bbox);
void lay(WorldEditor &editor, const Cells &cells);

template <typename Look>
auto with_taken(const std::vector<Skylight> &skylights,
		std::vector<ProcessedElement> &elements, Look &&look)
{
	const auto original_size = elements.size();
	for (const auto &skylight : skylights)
		elements.push_back(skylight.element);
	try {
		auto result = look(elements);
		elements.erase(elements.begin() + static_cast<std::ptrdiff_t>(original_size),
				elements.end());
		return result;
	} catch (...) {
		elements.erase(elements.begin() + static_cast<std::ptrdiff_t>(original_size),
				elements.end());
		throw;
	}
}

} // namespace arnis::element_processing::fm_skylights
