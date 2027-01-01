#include "fm_raceway_spans.h"

#include "area_layout.h"
#include "../block_definitions.h"
#include "../bresenham.h"
#include "../strict_parse.h"
#include "raceways.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>
#include <unordered_set>
#include <unordered_set>

namespace arnis::element_processing::fm_raceway_spans
{
namespace
{
using Bounds = std::array<int, 4>; // min x, min z, max x, max z
using Cell = std::pair<int, int>;
struct CellHash
{
	std::size_t operator()(const Cell &cell) const noexcept
	{
		const auto x = static_cast<std::uint32_t>(cell.first);
		const auto z = static_cast<std::uint32_t>(cell.second);
		return static_cast<std::size_t>((std::uint64_t{x} << 32) | z);
	}
};
constexpr std::string_view SPAN_TAG = "arnis:circuit_span";

std::optional<Bounds> bounds(const std::vector<ProcessedNode> &nodes)
{
	if (nodes.empty())
		return std::nullopt;
	Bounds result{nodes.front().x, nodes.front().z, nodes.front().x, nodes.front().z};
	for (const auto &node : nodes) {
		result[0] = std::min(result[0], node.x);
		result[1] = std::min(result[1], node.z);
		result[2] = std::max(result[2], node.x);
		result[3] = std::max(result[3], node.z);
	}
	return result;
}

bool overlaps(const Bounds &a, const Bounds &b)
{
	return a[0] <= b[2] && b[0] <= a[2] && a[1] <= b[3] && b[1] <= a[3];
}

bool at_surface(const ProcessedWay &way)
{
	const auto &tags = way.tags;
	if (tags.get("highway") != "raceway" || way.nodes.size() < 2 ||
			tags.get("area") == "yes" || tags.get("indoor") == "yes")
		return false;
	const auto tunnel = tags.get("tunnel");
	if (!tunnel.empty() && tunnel != "no")
		return false;
	if (const auto level = tags.get("level"); !level.empty())
		if (const auto parsed = strict_parse::i32(level); parsed && *parsed < 0)
			return false;
	return true;
}

bool paved_at_grade(const ProcessedWay &way)
{
	const auto &tags = way.tags;
	if (!at_surface(way) || !raceways::is_paved(tags) || tags.contains("service") ||
			tags.get("location") == "indoor")
		return false;
	const auto bridge = tags.get("bridge");
	if (!bridge.empty() && bridge != "no")
		return false;
	for (const auto key : {"layer", "level"}) {
		const auto value = tags.get(key);
		if (!value.empty() && value != "0")
			return false;
	}
	return true;
}

std::optional<area_layout::Frame> span_frame(const ProcessedWay &way, double scale)
{
	const auto &tags = way.tags;
	if (tags.get("level") != "1" || tags.get("building") != "yes" ||
			way.nodes.size() < 4 ||
			std::pair{way.nodes.front().x, way.nodes.front().z} !=
					std::pair{way.nodes.back().x, way.nodes.back().z})
		return std::nullopt;
	for (const auto key : {"min_height", "height", "min_level", "layer", "indoor",
				 "location", "amenity", "shop", "man_made", "leisure", "highway"})
		if (tags.contains(key))
			return std::nullopt;
	for (const auto &[key, value] : tags)
		if (key.starts_with("building:") || key.starts_with("roof:"))
			return std::nullopt;
	const auto frame = area_layout::Frame::of(way.nodes);
	if (!frame)
		return std::nullopt;
	const double length = frame->length(), width = frame->width();
	if (length < 10.0 * scale || length > 100.0 * scale || width > 10.0 * scale ||
			length < 3.0 * width)
		return std::nullopt;
	return frame;
}

bool crosses(const ProcessedWay &span, const area_layout::Frame &frame,
		const ProcessedWay &track)
{
	const std::vector<const std::vector<ProcessedNode> *> rings{&span.nodes};
	for (std::size_t i = 1; i < track.nodes.size(); ++i) {
		const auto &p = track.nodes[i - 1];
		const auto &q = track.nodes[i];
		const auto [along_a, across_a] = frame.local(p.x, p.z);
		const auto [along_b, across_b] = frame.local(q.x, q.z);
		if (std::abs(across_b - across_a) <= std::abs(along_b - along_a) * 0.5 ||
				std::min(across_a, across_b) > frame.width() ||
				std::max(across_a, across_b) < 0.0 ||
				std::min(along_a, along_b) > frame.length() ||
				std::max(along_a, along_b) < 0.0 || across_b == across_a)
			continue;
		const double t = (frame.width() * 0.5 - across_a) / (across_b - across_a);
		if (t < 0.0 || t > 1.0)
			continue;
		const auto x = p.x + t * (q.x - p.x);
		const auto z = p.z + t * (q.z - p.z);
		if (area_layout::point_in_rings(rings, {x, z}))
			return true;
	}
	return false;
}

std::vector<Cell> ring_cells(const ProcessedWay &way)
{
	std::unordered_set<Cell, CellHash> cells;
	for (std::size_t i = 1; i < way.nodes.size(); ++i) {
		const auto &a = way.nodes[i - 1];
		const auto &b = way.nodes[i];
		for (const auto &[x, unused_y, z] :
				bresenham::bresenham_line(a.x, 0, a.z, b.x, 0, b.z)) {
			(void)unused_y;
			cells.emplace(x, z);
		}
	}
	return {cells.begin(), cells.end()};
}

void build(WorldEditor &editor, const area_layout::Frame &frame,
		const std::unordered_set<Cell, CellHash> &cells, const RoadMaskBitmap &roads,
		double scale)
{
	if (cells.empty())
		return;
	const auto ground = [&](int x, int z) { return editor.get_ground_level(x, z); };
	int base = std::numeric_limits<int>::min();
	for (const auto &[x, z] : cells)
		base = std::max(base, ground(x, z));
	if (base == std::numeric_limits<int>::min())
		return;
	const int deck = base + std::max(4, static_cast<int>(std::lround(5.0 * scale)));
	const int roof = deck + std::max(3, static_cast<int>(std::lround(3.0 * scale)));
	const double bay = std::max(3.0, 4.0 * scale);
	std::array<std::optional<Cell>, 2> feet;
	for (std::size_t end_index = 0; end_index < feet.size(); ++end_index) {
		const double end = end_index == 0 ? 0.0 : frame.length();
		std::optional<std::tuple<int, int, int>> best;
		for (const auto &[x, z] : cells) {
			if (roads.contains(x, z) || editor.on_carriageway(x, z))
				continue;
			const auto [along, across] = frame.local(x, z);
			const double setback = roads.any_in(x - 1, z - 1, x + 1, z + 1) ? 2.0 : 0.0;
			const double distance = std::abs(along - end) +
									std::abs(across - frame.width() * 0.5) + setback;
			// Match Rust's ordered key: truncate the distance to centiblocks,
			// then use the cell coordinates as deterministic tie breakers.
			const auto candidate = std::tuple{static_cast<int>(distance * 100.0), x, z};
			if (!best || candidate < *best) {
				best = candidate;
				feet[end_index] = Cell{x, z};
			}
		}
	}
	if (!feet[0] && !feet[1])
		return;
	for (const auto &foot : feet) {
		if (!foot)
			continue;
		const auto [x, z] = *foot;
		const int y = ground(x, z);
		editor.register_support_column(x, z, POLISHED_ANDESITE);
		for (int h = y + 1; h < deck; ++h)
			editor.set_block_absolute(POLISHED_ANDESITE, x, h, z);
	}
	for (const auto &[x, z] : cells) {
		const auto [along, across] = frame.local(x, z);
		const bool edge = !cells.contains({x + 1, z}) || !cells.contains({x - 1, z}) ||
						  !cells.contains({x, z + 1}) || !cells.contains({x, z - 1});
		editor.set_block_absolute(LIGHT_GRAY_CONCRETE, x, deck, z);
		editor.set_block_absolute(SMOOTH_STONE_SLAB, x, roof, z);
		if (!edge)
			continue;
		const double phase = std::fmod(along, bay);
		const bool trim =
				(phase < 0.0 ? phase + bay : phase) < 1.0 || frame.length() - along < 1.0;
		const Block wall = trim ? WHITE_CONCRETE : GRAY_STAINED_GLASS;
		for (int y = deck + 1; y < roof; ++y)
			editor.set_block_absolute(wall, x, y, z);
	}
}
} // namespace

void mark(std::vector<ProcessedElement> &elements, double scale)
{
	struct Track
	{
		std::size_t index;
		Bounds bounds;
	};
	std::vector<Track> tracks;
	for (std::size_t i = 0; i < elements.size(); ++i) {
		if (!elements[i].is_way())
			continue;
		const auto &way = elements[i].as_way();
		if (paved_at_grade(way))
			if (const auto rect = bounds(way.nodes))
				tracks.push_back({i, *rect});
	}
	if (tracks.empty())
		return;
	for (std::size_t i = 0; i < elements.size(); ++i) {
		if (!elements[i].is_way())
			continue;
		const auto &span = elements[i].as_way();
		const auto frame = span_frame(span, scale);
		const auto rect = bounds(span.nodes);
		if (!frame || !rect)
			continue;
		const bool crossing =
				std::any_of(tracks.begin(), tracks.end(), [&](const Track &t) {
					return t.index != i && overlaps(t.bounds, *rect) &&
						   elements[t.index].is_way() &&
						   crosses(span, *frame, elements[t.index].as_way());
				});
		if (crossing) {
			auto &tags = elements[i].as_way().tags;
			tags["building:min_level"] = "1";
			tags[std::string(SPAN_TAG)] = "yes";
		}
	}
}

bool draw(WorldEditor &editor, const ProcessedWay &way, const RoadMaskBitmap &roads,
		const FloodFillCache &fills, const Args &args)
{
	if (way.tags.get(std::string(SPAN_TAG)).empty())
		return false;
	const auto frame = area_layout::Frame::of(way.nodes);
	if (!frame)
		return false;
	std::unordered_set<Cell, CellHash> cells;
	for (const auto &cell : ring_cells(way))
		cells.insert(cell);
	if (const auto fill = fills.get_or_compute(way, args.timeout))
		cells.insert(fill->begin(), fill->end());
	build(editor, *frame, cells, roads, args.scale);
	return true;
}

} // namespace arnis::element_processing::fm_raceway_spans
