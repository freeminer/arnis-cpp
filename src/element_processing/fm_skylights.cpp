#include "fm_skylights.h"

#include "../block_definitions.h"
#include "../clipping.h"
#include "../floodfill.h"
#include "../bresenham.h"
#include "../strict_parse.h"
#include "../floodfill_cache.h"
#include "buildings.h"
#include "../ground_decoration.h"
#include "../unicode_text.h"
#include "../../arnis_world_editor.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <set>
#include <string>
#include <tuple>

namespace arnis::element_processing::fm_skylights
{
namespace
{

using Ring = std::vector<std::pair<int, int>>;

bool has_tag(const tags_t &tags, std::string_view key)
{
	return tags.find(std::string(key)) != tags.end();
}

std::optional<std::array<int, 4>> bounds(const ProcessedElement &element)
{
	std::optional<std::array<int, 4>> result;
	auto grow = [&](const ProcessedNode &node) {
		if (!result)
			result = std::array<int, 4>{node.x, node.z, node.x, node.z};
		else {
			auto &b = *result;
			b[0] = std::min(b[0], node.x);
			b[1] = std::min(b[1], node.z);
			b[2] = std::max(b[2], node.x);
			b[3] = std::max(b[3], node.z);
		}
	};
	if (element.is_way()) {
		for (const auto &node : element.as_way().nodes)
			grow(node);
	} else if (element.is_relation()) {
		for (const auto &member : element.as_relation().members)
			if (member.way)
				for (const auto &node : member.way->nodes)
					grow(node);
	}
	return result;
}

std::vector<Ring> rings(const ProcessedElement &element,
		std::initializer_list<ProcessedMemberRole> roles, const XZBBox &clip)
{
	std::vector<Ring> result;
	if (element.is_way()) {
		const auto clipped = clipping::clip_way_to_bbox(element.as_way().nodes, clip);
		Ring ring;
		ring.reserve(clipped.size());
		for (const auto &node : clipped)
			ring.emplace_back(node.x, node.z);
		result.push_back(std::move(ring));
	} else if (element.is_relation()) {
		for (const auto role : roles)
			for (const auto &nodes : relation_rings(element.as_relation(), role, clip)) {
				Ring ring;
				ring.reserve(nodes.size());
				for (const auto &node : nodes)
					ring.emplace_back(node.x, node.z);
				result.push_back(std::move(ring));
			}
	}
	return result;
}

Cells filled(const std::vector<Ring> &rings_to_fill)
{
	Cells result;
	for (const auto &ring : rings_to_fill)
		for (const auto &[x, z] : flood_fill_area(ring, nullptr))
			result.emplace(x, z);
	return result;
}

Cells lines(const std::vector<Ring> &ring_list)
{
	Cells result;
	for (const auto &ring : ring_list)
		for (std::size_t i = 1; i < ring.size(); ++i)
			for (const auto &[x, unused_y, z] : bresenham_line(ring[i - 1].first, 0,
						 ring[i - 1].second, ring[i].first, 0, ring[i].second)) {
				(void)unused_y;
				result.emplace(x, z);
			}
	return result;
}

std::optional<std::pair<Cells, XZBBox>> pane(const ProcessedElement &element)
{
	const auto b = bounds(element);
	if (!b || (*b)[0] == std::numeric_limits<int>::min() ||
			(*b)[1] == std::numeric_limits<int>::min() ||
			(*b)[2] == std::numeric_limits<int>::max() ||
			(*b)[3] == std::numeric_limits<int>::max())
		return std::nullopt;
	const XZBBox clip((*b)[0] - 1, (*b)[1] - 1, (*b)[2] + 1, (*b)[3] + 1);
	auto outer = rings(element, {ProcessedMemberRole::Outer}, clip);
	std::erase_if(outer, [](const Ring &ring) {
		return ring.size() < 4 || ring.front() != ring.back();
	});
	Cells cells = filled(outer);
	const auto outline = lines(outer);
	cells.insert(outline.begin(), outline.end());
	if (element.is_relation()) {
		const auto holes = filled(rings(element, {ProcessedMemberRole::Inner}, clip));
		for (const auto &cell : holes)
			cells.erase(cell);
	}
	return std::pair{std::move(cells), clip};
}

bool is_building(const ProcessedElement &element)
{
	const auto &tags = element.tags();
	// Rust's building index excludes skylights that still carry the ground-pane
	// marker. A marker removed after overlap settlement makes the part a building
	// again, but a pane kept for another renderer must not suppress a neighbour.
	if (has_tag(tags, TAG))
		return false;
	auto named = [&](std::string_view key) {
		const auto it = tags.find(std::string(key));
		return it != tags.end() && it->second != "no";
	};
	return (named("building") || named("building:part") ||
				   tags.get("type") == "building") &&
		   !buildings::is_underground_building(tags);
}

bool near(const XZBBox &box, const std::array<int, 4> &bounds_)
{
	return bounds_[0] <= box.max_x() && bounds_[2] >= box.min_x() &&
		   bounds_[1] <= box.max_z() && bounds_[3] >= box.min_z();
}

bool covered(const ProcessedElement &element,
		const std::vector<std::pair<const ProcessedElement *, std::array<int, 4>>>
				&buildings)
{
	const auto shape = pane(element);
	if (!shape)
		return false;
	const auto &[cells, within] = *shape;
	constexpr std::array<std::pair<int, int>, 4> neighbours = {
			{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};
	std::vector<std::pair<int, int>> interior;
	for (const auto &[x, z] : cells) {
		if (std::all_of(neighbours.begin(), neighbours.end(), [&](const auto &offset) {
				return cells.contains({x + offset.first, z + offset.second});
			}))
			interior.emplace_back(x, z);
	}
	if (interior.empty())
		interior.assign(cells.begin(), cells.end());

	for (const auto &[building, building_bounds] : buildings) {
		if (!near(within, building_bounds))
			continue;
		const auto footprint = filled(rings(*building,
				{ProcessedMemberRole::Outer, ProcessedMemberRole::Inner,
						ProcessedMemberRole::Part},
				within));
		if (std::any_of(interior.begin(), interior.end(),
					[&](const auto &cell) { return footprint.contains(cell); }))
			return true;
	}
	return false;
}

} // namespace

std::size_t CellHash::operator()(const std::pair<int, int> &cell) const noexcept
{
	std::size_t seed = std::hash<int>{}(cell.first);
	seed ^= std::hash<int>{}(cell.second) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
	return seed;
}

bool is_skylight(const tags_t &tags)
{
	const auto value = [&](std::string_view key) -> std::optional<std::string_view> {
		const auto it = tags.find(std::string(key));
		if (it == tags.end())
			return std::nullopt;
		const auto [first, last] = unicode_text::trim_whitespace(it->second);
		return std::string_view(it->second).substr(first, last - first);
	};
	const auto window = value("window");
	const auto part = value("building:part");
	if (!window || (*window != "skylight" && *window != "skylightm") || !part ||
			*part == "roof" || *part == "no" || has_tag(tags, "building"))
		return false;
	for (const auto key : {"height", "building:levels", "roof:height", "roof:levels"})
		if (has_tag(tags, key))
			return false;
	for (const auto key :
			{"layer", "level", "min_level", "building:min_level", "min_height"}) {
		const auto raw = value(key);
		if (!raw)
			continue;
		const auto parsed = strict_parse::f64(*raw);
		if (!parsed || *parsed != 0.0)
			return false;
	}
	const auto location = value("location");
	return !location || *location == "surface";
}

void mark_open(std::vector<ProcessedElement> &elements,
		const std::unordered_map<std::uint64_t, std::uint64_t> &part_groups,
		const std::unordered_map<std::uint64_t, std::uint64_t> &relation_part_groups)
{
	std::set<std::pair<std::string, std::uint64_t>> open_candidates;
	for (const auto &element : elements) {
		if (!is_skylight(element.tags()))
			continue;
		if (element.is_way() && !part_groups.contains(element.id()))
			open_candidates.emplace("way", element.id());
		else if (element.is_relation() && !relation_part_groups.contains(element.id()))
			open_candidates.emplace("relation", element.id());
	}
	for (const auto &element : elements) {
		if (!element.is_relation() ||
				element.tag("type") != std::optional<std::string>("building"))
			continue;
		for (const auto &member : element.as_relation().source_members)
			if (member.type == "way" || member.type == "relation")
				open_candidates.erase({member.type, member.id});
	}
	for (auto &element : elements) {
		if (!open_candidates.contains({element.kind(), element.id()}))
			continue;
		if (element.is_way())
			element.as_way().tags[std::string(TAG)] = "yes";
		else if (element.is_relation())
			element.as_relation().tags[std::string(TAG)] = "yes";
	}
}

void settle(std::vector<ProcessedElement> &elements,
		const std::vector<ProcessedElement> &added)
{
	for (;;) {
		std::vector<std::size_t> marked;
		for (std::size_t i = 0; i < elements.size(); ++i)
			if (has_tag(elements[i].tags(), TAG))
				marked.push_back(i);
		if (marked.empty())
			return;

		std::vector<std::pair<const ProcessedElement *, std::array<int, 4>>> buildings;
		const auto collect = [&](const ProcessedElement &element) {
			if (!is_building(element))
				return;
			if (const auto b = bounds(element))
				buildings.emplace_back(&element, *b);
		};
		for (const auto &element : elements)
			collect(element);
		for (const auto &element : added)
			collect(element);

		std::vector<std::size_t> lost;
		for (const auto i : marked)
			if (!is_skylight(elements[i].tags()) || covered(elements[i], buildings))
				lost.push_back(i);
		if (lost.empty())
			return;
		for (const auto i : lost) {
			auto &element = elements[i];
			if (element.is_way())
				element.as_way().tags.erase(std::string(TAG));
			else if (element.is_relation())
				element.as_relation().tags.erase(std::string(TAG));
		}
	}
}

std::vector<Skylight> take(std::vector<ProcessedElement> &elements,
		const std::function<bool(std::string_view, std::uint64_t)> &keep,
		const XZBBox &clip)
{
	std::vector<std::size_t> candidates;
	for (std::size_t i = 0; i < elements.size(); ++i)
		if (has_tag(elements[i].tags(), TAG) && is_skylight(elements[i].tags()) &&
				(!keep || !keep(elements[i].kind(), elements[i].id())))
			candidates.push_back(i);
	if (candidates.empty())
		return {};

	std::vector<bool> candidate(elements.size(), false);
	for (const auto i : candidates)
		candidate[i] = true;

	std::vector<ProcessedElement> retained;
	std::vector<Skylight> result;
	retained.reserve(elements.size());
	result.reserve(candidates.size());
	for (std::size_t i = 0; i < elements.size(); ++i) {
		if (!candidate[i]) {
			retained.push_back(std::move(elements[i]));
			continue;
		}
		auto shape = pane(elements[i]);
		if (!shape)
			continue;
		auto cells = std::move(shape->first);
		const auto &clip_box = shape->second;
		for (const auto *building : [&] {
				 std::vector<const ProcessedElement *> nearby;
				 for (const auto &other : retained)
					 if (is_building(other)) {
						 const auto b = bounds(other);
						 if (b && near(clip_box, *b))
							 nearby.push_back(&other);
					 }
				 for (std::size_t j = i + 1; j < elements.size(); ++j)
					 if (!candidate[j] && is_building(elements[j])) {
						 const auto b = bounds(elements[j]);
						 if (b && near(clip_box, *b))
							 nearby.push_back(&elements[j]);
					 }
				 return nearby;
			 }()) {
			const auto outer =
					filled(rings(*building, {ProcessedMemberRole::Outer}, clip_box));
			const auto walls =
					lines(rings(*building, {ProcessedMemberRole::Outer}, clip_box));
			for (const auto &cell : outer)
				cells.erase(cell);
			for (const auto &cell : walls)
				cells.erase(cell);
		}
		result.push_back({std::move(elements[i]), std::move(cells)});
	}
	elements = std::move(retained);
	return result;
}

Cells columns(const std::vector<Skylight> &skylights,
		const std::function<bool(std::string_view, std::uint64_t)> &replaced,
		const std::function<bool(int, int)> &in_use)
{
	Cells result;
	for (const auto &skylight : skylights) {
		if (replaced && replaced(skylight.element.kind(), skylight.element.id()))
			continue;
		for (const auto &cell : skylight.cells)
			if (!in_use || !in_use(cell.first, cell.second))
				result.insert(cell);
	}
	return result;
}

std::shared_ptr<const CoordinateBitmap> bitmap(const Cells &cells, const XZBBox &bbox)
{
	if (cells.empty())
		return {};
	auto result = std::make_shared<CoordinateBitmap>(bbox);
	for (const auto &[x, z] : cells)
		if (bbox.contains(x, z))
			result->set(x, z);
	return result;
}

void lay(WorldEditor &editor, const Cells &cells)
{
	const auto &loose_plants = ground_decoration::loose_plant_blocks();
	for (const auto &[x, z] : cells) {
		if (!editor.owns(x, z) || editor.in_door_way(x, z))
			continue;
		const int y = editor.get_absolute_y(x, 0, z);
		const auto floor = editor.get_block_absolute(x, y, z);
		const auto above = editor.get_block_absolute(x, y + 1, z);
		if (floor && (*floor == WATER || *floor == ICE || *floor == PACKED_ICE ||
							 *floor == BLUE_ICE))
			continue;
		const auto loose = [&](const std::optional<Block> &block) {
			return !block || *block == AIR || *block == SNOW_LAYER ||
				   std::find(loose_plants.begin(), loose_plants.end(), *block) !=
						   loose_plants.end();
		};
		if (!loose(above))
			continue;
		editor.set_block_absolute(
				GRAY_CONCRETE, x, y, z, std::nullopt, std::vector<Block>{});
		editor.set_block_absolute(LIGHT_GRAY_STAINED_GLASS, x, y + 1, z, std::nullopt,
				std::vector<Block>{});
		for (int up = y + 2; up < y + 4; ++up) {
			if (!loose(editor.get_block_absolute(x, up, z)))
				break;
			editor.clear_block_absolute(x, up, z);
		}
	}
}

} // namespace arnis::element_processing::fm_skylights
