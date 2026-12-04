#include "fortifications.h"

#include <algorithm>
#include <cctype>

#include "area_layout.h"
#include "way_segments.h"
#include "world_editor.h"
#include "../clipping.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cctype>
#include <cstdint>
#include <deque>
#include <iterator>
#include <limits>
#include <string_view>
#include <unordered_map>
#include <unordered_set>

namespace arnis::fortifications
{
namespace
{
using Cell = std::pair<int, int>;

struct CellHash
{
	std::size_t operator()(const Cell &cell) const noexcept
	{
		const auto packed =
				(std::uint64_t(static_cast<std::uint32_t>(cell.first)) << 32) |
				static_cast<std::uint32_t>(cell.second);
		return std::hash<std::uint64_t>{}(packed);
	}
};

using CellSet = std::unordered_set<Cell, CellHash>;
using CellMap = std::unordered_map<Cell, int, CellHash>;

constexpr std::array<std::string_view, 6> PALACES = {
		"palace", "stately", "manor", "schloss", "chateau", "residence"};
constexpr std::array<std::string_view, 7> CASTLE_TOWERS = {"defensive", "watchtower",
		"observation", "lookout", "keep", "bastion", "fortification"};
constexpr std::array<std::string_view, 10> NOT_MASONRY = {"wood", "timber",
		"timber_framing", "metal", "steel", "aluminium", "aluminum", "glass", "mirror",
		"plastic"};
constexpr std::array<std::string_view, 7> FORTIFIED = {
		"castle", "fort", "fortress", "tower", "city_gate", "citywalls", "castle_wall"};
constexpr std::array<std::string_view, 4> CASTLE_TOURISM = {
		"museum", "attraction", "gallery", "viewpoint"};
constexpr std::array<std::string_view, 4> MATERIAL_KEYS = {"building:material",
		"building:facade:material", "facade:material", "building:cladding"};

std::string lowercase_trim(std::string_view value)
{
	while (!value.empty() && std::isspace(static_cast<unsigned char>(value.front())))
		value.remove_prefix(1);
	while (!value.empty() && std::isspace(static_cast<unsigned char>(value.back())))
		value.remove_suffix(1);
	std::string result(value);
	std::transform(result.begin(), result.end(), result.begin(),
			[](unsigned char c) { return static_cast<char>(std::tolower(c)); });
	return result;
}

template <std::size_t N>
bool any_value(std::string_view value, const std::array<std::string_view, N> &allowed)
{
	std::size_t begin = 0;
	while (begin <= value.size()) {
		const auto end = value.find(';', begin);
		const auto normalized = lowercase_trim(value.substr(begin,
				end == std::string_view::npos ? value.size() - begin : end - begin));
		if (std::find(allowed.begin(), allowed.end(), normalized) != allowed.end())
			return true;
		if (end == std::string_view::npos)
			break;
		begin = end + 1;
	}
	return false;
}

std::optional<std::string_view> building_tag(const tags_t &tags, std::string_view key)
{
	if (const auto it = tags.find(std::string(key)); it != tags.end())
		return it->second;
	const auto outline_key = "arnis:outline:" + std::string(key);
	if (const auto it = tags.find(outline_key); it != tags.end())
		return it->second;
	return std::nullopt;
}

bool closed(const std::vector<ProcessedNode> &nodes)
{
	return nodes.size() >= 4 && nodes.front().x == nodes.back().x &&
		   nodes.front().z == nodes.back().z;
}

bool nearly_closed(const std::vector<ProcessedNode> &nodes)
{
	return nodes.size() >= 4 && std::abs(nodes.front().x - nodes.back().x) <= 1 &&
		   std::abs(nodes.front().z - nodes.back().z) <= 1;
}

double ring_area(const std::vector<ProcessedNode> &nodes)
{
	if (nodes.size() < 3)
		return 0.0;
	double twice = 0.0;
	for (std::size_t i = 0; i < nodes.size(); ++i) {
		const auto &a = nodes[i];
		const auto &b = nodes[(i + 1) % nodes.size()];
		twice += static_cast<double>(a.x) * b.z - static_cast<double>(b.x) * a.z;
	}
	return std::abs(twice) * 0.5;
}

std::optional<double> rings_area(std::vector<std::vector<ProcessedNode>> outer,
		std::vector<std::vector<ProcessedNode>> inner)
{
	merge_way_segments(outer);
	merge_way_segments(inner);
	if (outer.empty())
		return std::nullopt;
	const auto whole = [](const auto &rings) {
		return std::all_of(rings.begin(), rings.end(), [](const auto &ring) {
			return nearly_closed(ring) &&
				   std::none_of(ring.begin(), ring.end(), [](const auto &node) {
					   return clipping::is_invented_node_id(node.id);
				   });
		});
	};
	if (!whole(outer) || !whole(inner))
		return std::nullopt;
	double area = 0.0;
	for (const auto &ring : outer)
		area += ring_area(ring);
	for (const auto &ring : inner)
		area -= ring_area(ring);
	return area > 0.0 ? std::optional<double>(area) : std::nullopt;
}

struct Grounds
{
	std::array<int, 4> bounds{};
	std::vector<std::vector<ProcessedNode>> rings;
	bool palace{};
	bool fortress{};
	std::optional<double> area;
	double extent{};
};

std::vector<std::vector<ProcessedNode>> relation_rings(
		const ProcessedRelation &relation, ProcessedMemberRole role)
{
	std::vector<std::vector<ProcessedNode>> rings;
	for (const auto &member : relation.members)
		if (member.role == role && member.way && !member.way->nodes.empty())
			rings.push_back(member.way->nodes);
	merge_way_segments(rings);
	return rings;
}

bool palace_type(std::string_view value)
{
	return std::find(PALACES.begin(), PALACES.end(), lowercase_trim(value)) !=
		   PALACES.end();
}

bool castle_tower_type(std::string_view value)
{
	return any_value(value, CASTLE_TOWERS);
}

std::optional<std::string> decide_castle_building(const tags_t &tags,
		const std::vector<ProcessedNode> &ring, const std::vector<Grounds> &grounds,
		double scale)
{
	auto kind = building_tag(tags, "building");
	if (!kind)
		kind = building_tag(tags, "building:part");
	const bool tower = building_tag(tags, "man_made") == "tower" || kind == "tower";
	const auto tower_type = building_tag(tags, "tower:type");
	const bool castle_tower = !tower_type || castle_tower_type(*tower_type);
	bool other_material = false;
	for (const auto key : MATERIAL_KEYS) {
		if (const auto material = building_tag(tags, key);
				material && any_value(*material, NOT_MASONRY)) {
			other_material = true;
			break;
		}
	}
	if (!(tower || kind == "yes") || !castle_tower || other_material || !closed(ring))
		return std::nullopt;
	const auto point = element_processing::area_layout::interior_point(ring);
	if (!point)
		return std::nullopt;
	const Grounds *inside = nullptr;
	for (const auto &g : grounds) {
		if (point->first < g.bounds[0] || point->second < g.bounds[1] ||
				point->first > g.bounds[2] || point->second > g.bounds[3])
			continue;
		std::vector<const std::vector<ProcessedNode> *> rings;
		rings.reserve(g.rings.size());
		for (const auto &r : g.rings)
			rings.push_back(&r);
		if (!element_processing::area_layout::point_in_rings(rings, *point))
			continue;
		const auto key = [](const Grounds &v) {
			return std::pair(
					v.area.value_or(std::numeric_limits<double>::infinity()), v.extent);
		};
		if (!inside || key(g) < key(*inside))
			inside = &g;
	}
	if (!inside)
		return std::nullopt;
	const auto marked_value = [&](std::string_view key) {
		const auto value = building_tag(tags, key);
		return value && *value != "no";
	};
	const bool marked = marked_value("historic") || marked_value("heritage");
	const bool other_use =
			building_tag(tags, "amenity") || building_tag(tags, "shop") ||
			building_tag(tags, "office") || building_tag(tags, "craft") ||
			(building_tag(tags, "tourism") &&
					std::find(CASTLE_TOURISM.begin(), CASTLE_TOURISM.end(),
							*building_tag(tags, "tourism")) == CASTLE_TOURISM.end());
	const auto historic = building_tag(tags, "historic");
	const bool fortified =
			(historic && std::find(FORTIFIED.begin(), FORTIFIED.end(), *historic) !=
								 FORTIFIED.end()) ||
			(tower_type &&
					any_value(*tower_type,
							std::array<std::string_view, 5>{"defensive", "watchtower",
									"keep", "bastion", "fortification"}));
	constexpr double MAX_GROUNDS_M2 = 100000.0;
	constexpr double MIN_BUILDING_M2 = 50.0;
	const auto m2 = [&](double blocks) { return blocks / (scale * scale); };
	const bool own =
			inside->area && m2(*inside->area) <= MAX_GROUNDS_M2
					? marked || (!other_use &&
										(tower || m2(ring_area(ring)) >= MIN_BUILDING_M2))
			: inside->fortress ? fortified
							   : marked || fortified;
	const auto own_castle_type = building_tag(tags, "castle_type");
	return own ? std::optional<std::string>(
						 inside->palace || (own_castle_type &&
												   palace_type(*own_castle_type))
								 ? "palace"
								 : "fort")
			   : std::nullopt;
}

std::string_view tag(const tags_t &tags, std::string_view key)
{
	const auto it = tags.find(std::string(key));
	return it == tags.end() ? std::string_view{} : std::string_view(it->second);
}

bool defence(const tags_t &tags)
{
	const auto historic = tag(tags, "historic");
	const auto wall = tag(tags, "wall");
	return historic == "citywalls" || historic == "city_wall" ||
		   historic == "castle_wall" || wall == "citywalls" || wall == "city_wall" ||
		   wall == "castle_wall" || tag(tags, "barrier") == "city_wall";
}

CellMap passage_clearances(
		const CellSet &own, const CellSet &passages, int height, double scale)
{
	constexpr int arch_rise = 2;
	constexpr double passage_metres = 4.0;
	CellMap steps;
	std::deque<Cell> queue;
	constexpr std::array<Cell, 4> neighbours = {{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};
	for (const auto &cell : passages) {
		if (!own.contains(cell))
			continue;
		const bool jamb =
				std::any_of(neighbours.begin(), neighbours.end(), [&](const Cell &d) {
					const Cell n{cell.first + d.first, cell.second + d.second};
					return own.contains(n) && !passages.contains(n);
				});
		if (jamb) {
			steps.emplace(cell, 0);
			queue.push_back(cell);
		}
	}
	while (!queue.empty()) {
		const Cell cell = queue.front();
		queue.pop_front();
		const int distance = steps.at(cell);
		if (distance >= arch_rise)
			continue;
		for (const auto &d : neighbours) {
			const Cell next{cell.first + d.first, cell.second + d.second};
			if (own.contains(next) && passages.contains(next) && !steps.contains(next)) {
				steps.emplace(next, distance + 1);
				queue.push_back(next);
			}
		}
	}

	const int sides = std::max(2, static_cast<int>(std::lround(passage_metres * scale)));
	CellMap clearances;
	for (const auto &cell : passages) {
		if (!own.contains(cell))
			continue;
		const auto it = steps.find(cell);
		const int clear = sides + (it == steps.end() ? arch_rise : it->second);
		const int adjusted = height - clear >= 2   ? clear
							 : height - sides >= 2 ? height - 2
												   : height;
		clearances.emplace(cell, adjusted);
	}
	return clearances;
}

CellSet every_other(const std::vector<Cell> &faces)
{
	const CellSet face_set(faces.begin(), faces.end());
	std::vector<Cell> starts = faces;
	std::sort(starts.begin(), starts.end());
	CellMap distance;
	std::deque<Cell> queue;
	for (const auto &start : starts) {
		if (distance.contains(start))
			continue;
		distance.emplace(start, 0);
		queue.push_back(start);
		while (!queue.empty()) {
			const Cell cell = queue.front();
			queue.pop_front();
			const int d = distance.at(cell);
			for (int dx = -1; dx <= 1; ++dx) {
				for (int dz = -1; dz <= 1; ++dz) {
					const Cell next{cell.first + dx, cell.second + dz};
					if (face_set.contains(next) && !distance.contains(next)) {
						distance.emplace(next, d + 1);
						queue.push_back(next);
					}
				}
			}
		}
	}
	CellSet selected;
	for (const auto &[cell, d] : distance)
		if (d % 2 == 0)
			selected.insert(cell);
	return selected;
}
} // namespace

bool is_castle_grounds(const tags_t &tags)
{
	const auto historic = tag(tags, "historic");
	return (historic == "castle" || historic == "fort" || historic == "fortress") &&
		   !tags.contains("building") && !tags.contains("building:part");
}

void mark_grounds_area(tags_t &tags, const std::vector<std::vector<ProcessedNode>> &outer,
		const std::vector<std::vector<ProcessedNode>> &inner)
{
	if (!is_castle_grounds(tags))
		return;
	if (const auto area = rings_area(outer, inner))
		tags.insert_or_assign(GROUNDS_AREA_TAG, std::to_string(*area));
	else
		tags.insert_or_assign(GROUNDS_AREA_TAG, "unknown");
}

void mark_castle_grounds(std::vector<ProcessedElement> &elements, double scale)
{
	std::vector<Grounds> grounds;
	for (const auto &element : elements) {
		std::vector<std::vector<ProcessedNode>> outer, inner;
		if (element.is_way() && is_castle_grounds(element.as_way().tags) &&
				closed(element.as_way().nodes)) {
			outer.push_back(element.as_way().nodes);
		} else if (element.is_relation() &&
				   is_castle_grounds(element.as_relation().tags)) {
			outer = relation_rings(element.as_relation(), ProcessedMemberRole::Outer);
			inner = relation_rings(element.as_relation(), ProcessedMemberRole::Inner);
		} else {
			continue;
		}
		if (outer.empty())
			continue;
		std::array<int, 4> bounds{std::numeric_limits<int>::max(),
				std::numeric_limits<int>::max(), std::numeric_limits<int>::min(),
				std::numeric_limits<int>::min()};
		for (const auto &ring : outer)
			for (const auto &node : ring) {
				bounds[0] = std::min(bounds[0], node.x);
				bounds[1] = std::min(bounds[1], node.z);
				bounds[2] = std::max(bounds[2], node.x);
				bounds[3] = std::max(bounds[3], node.z);
			}
		if (bounds[0] > bounds[2] || bounds[1] > bounds[3])
			continue;
		std::optional<double> area;
		const auto area_tag = element.tags().get(GROUNDS_AREA_TAG);
		if (!area_tag.empty() && area_tag != "unknown") {
			try {
				const double parsed = std::stod(area_tag);
				if (std::isfinite(parsed) && parsed > 0.0)
					area = parsed;
			} catch (...) {
			}
		}
		// Match Rust's parse-or-measure fallback: a missing, invalid, or "unknown"
		// source area can still be measured from complete local rings.
		if (!area)
			area = rings_area(outer, inner);
		const auto castle_type = tag(element.tags(), "castle_type");
		outer.insert(outer.end(), std::make_move_iterator(inner.begin()),
				std::make_move_iterator(inner.end()));
		grounds.push_back({bounds, std::move(outer),
				!castle_type.empty() && palace_type(castle_type),
				tag(element.tags(), "historic") != "castle", area,
				static_cast<double>(bounds[2] - bounds[0]) * (bounds[3] - bounds[1])});
	}
	if (grounds.empty())
		return;
	for (auto &element : elements) {
		tags_t *tags = nullptr;
		std::vector<ProcessedNode> ring;
		if (element.is_way()) {
			auto &way = element.as_way();
			tags = &way.tags;
			ring = way.nodes;
		} else if (element.is_relation() &&
				   (element.as_relation().tags.contains("building") ||
						   element.as_relation().tags.contains("building:part"))) {
			auto &relation = element.as_relation();
			tags = &relation.tags;
			auto outer = relation_rings(relation, ProcessedMemberRole::Outer);
			if (outer.empty())
				continue;
			const auto largest = std::max_element(
					outer.begin(), outer.end(), [](const auto &a, const auto &b) {
						return ring_area(a) < ring_area(b);
					});
			ring = *largest;
		} else {
			continue;
		}
		if (auto mark = decide_castle_building(*tags, ring, grounds, scale))
			(*tags)[CASTLE_GROUNDS_TAG] = std::move(*mark);
	}
}

bool line_wall(const tags_t &tags)
{
	const auto barrier = tag(tags, "barrier");
	return (barrier == "city_wall" || barrier == "wall") && defence(tags);
}

std::optional<Kind> kind(const tags_t &tags)
{
	const auto roof_shape = tag(tags, "roof:shape");
	if (!roof_shape.empty() && roof_shape != "flat")
		return std::nullopt;
	const bool gate = tag(tags, "historic") == "city_gate" ||
					  (tag(tags, "building") == "gatehouse" && defence(tags));
	if (gate)
		return Kind::Gate;
	if (tag(tags, "building") == "wall" || defence(tags))
		return Kind::Wall;
	return std::nullopt;
}

bool crenellated(const tags_t &tags, Kind kind)
{
	return (kind == Kind::Gate || defence(tags)) && !tags.contains("building:part");
}

bool is_palace_type(std::string_view value)
{
	while (!value.empty() && std::isspace(static_cast<unsigned char>(value.front())))
		value.remove_prefix(1);
	while (!value.empty() && std::isspace(static_cast<unsigned char>(value.back())))
		value.remove_suffix(1);
	std::string normalized(value);
	std::transform(normalized.begin(), normalized.end(), normalized.begin(),
			[](unsigned char c) { return static_cast<char>(std::tolower(c)); });
	static constexpr std::string_view palace_types[] = {
			"palace", "stately", "manor", "schloss", "chateau", "residence"};
	return std::find(std::begin(palace_types), std::end(palace_types), normalized) !=
		   std::end(palace_types);
}

bool is_defensive_tower_type(std::string_view value)
{
	static constexpr std::string_view defensive_types[] = {
			"defensive", "watchtower", "keep", "bastion", "fortification"};
	while (!value.empty()) {
		const auto separator = value.find(';');
		auto part = value.substr(0, separator);
		while (!part.empty() && std::isspace(static_cast<unsigned char>(part.front())))
			part.remove_prefix(1);
		while (!part.empty() && std::isspace(static_cast<unsigned char>(part.back())))
			part.remove_suffix(1);
		std::string normalized(part);
		std::transform(normalized.begin(), normalized.end(), normalized.begin(),
				[](unsigned char c) { return static_cast<char>(std::tolower(c)); });
		if (std::find(std::begin(defensive_types), std::end(defensive_types),
					normalized) != std::end(defensive_types))
			return true;
		if (separator == std::string_view::npos)
			break;
		value.remove_prefix(separator + 1);
	}
	return false;
}

void generate(WorldEditor &editor, const Mass &mass)
{
	if (mass.cells.empty() || mass.height <= 0)
		return;
	CellSet own(mass.cells.begin(), mass.cells.end());
	CellSet passages(mass.passages.begin(), mass.passages.end());
	CellMap footings;
	for (const auto &[cell, y] : mass.footings)
		footings.insert_or_assign(cell, y);
	const CellMap arch =
			mass.raised ? CellMap{}
						: passage_clearances(own, passages, mass.height, mass.scale);
	constexpr std::array<Cell, 4> neighbours = {{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};
	std::vector<Cell> faces;
	faces.reserve(mass.cells.size());
	for (const auto &cell : mass.cells) {
		const bool exposed =
				std::any_of(neighbours.begin(), neighbours.end(), [&](const Cell &d) {
					const Cell n{cell.first + d.first, cell.second + d.second};
					return !own.contains(n) &&
						   !(mass.abutting && mass.abutting(n.first, n.second));
				});
		const auto open = arch.find(cell);
		if (exposed && !(open != arch.end() && open->second >= mass.height))
			faces.push_back(cell);
	}
	const CellSet merlons =
			mass.crenellated && mass.height >= 3 ? every_other(faces) : CellSet{};
	for (const auto &[x, z] : mass.cells) {
		const auto footing = footings.find({x, z});
		const int ground = footing != footings.end() ? footing->second
													 : editor.get_absolute_y(x, 0, z);
		const int base = mass.base.value_or(ground);
		const int top = base + mass.height;
		const auto opening = arch.find({x, z});
		const int from = opening != arch.end()
								 ? std::max(base, ground) + opening->second + 1
						 : mass.raised ? base + 1
									   : std::min(ground, base) + 1;
		for (int y = from; y <= top; ++y)
			editor.set_block_absolute(mass.block, x, y, z);
		if (merlons.contains({x, z}))
			editor.set_block_absolute(mass.block, x, top + 1, z);
	}
}

} // namespace arnis::fortifications
