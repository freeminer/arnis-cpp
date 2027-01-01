#include "measured_shores.h"

#include "../land_cover/land_cover.h"
#include "../osm_parser.h"
#include "../element_processing/waterways.h"
#include "../coordinate_system/geographic/llbbox.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <unordered_set>

namespace arnis::elevation
{
namespace
{
constexpr float MAX_PIXEL_M = 2.0f;
constexpr double FLAT_M = 0.10;
constexpr double BANK_M = 0.65;
constexpr double WATER_UP_TOLERANCE_M = 2.0;

bool present(const tags_t &tags, const char *key)
{
	const auto it = tags.find(key);
	return it != tags.end() && it->second != "no" && it->second != "false" &&
		   it->second != "0";
}

bool canal(const tags_t &tags)
{
	const auto it = tags.find("waterway");
	if (it == tags.end() || it->second != "canal" || tags.contains("width") ||
			tags.contains("natural") || waterways::is_underground_waterway(tags))
		return false;
	for (const char *key :
			{"disused", "abandoned", "dry", "construction", "proposed", "derelict",
					"covered", "bridge", "area", "lock", "intermittent", "seasonal"})
		if (present(tags, key))
			return false;
	for (const char *key : {"status", "waterway:status", "canal", "usage"}) {
		const auto value = tags.find(key);
		if (value != tags.end() &&
				(value->second == "disused" || value->second == "abandoned" ||
						value->second == "dry" || value->second == "construction" ||
						value->second == "proposed" || value->second == "derelict"))
			return false;
	}
	if (const auto it = tags.find("location");
			it != tags.end() && it->second != "surface")
		return false;
	return true;
}

bool beach(const tags_t &tags)
{
	const auto natural = tags.find("natural");
	if (natural == tags.end() || natural->second != "beach" || present(tags, "tidal") ||
			present(tags, "intermittent"))
		return false;
	if (const auto it = tags.find("surface"); it != tags.end() && it->second != "sand")
		return false;
	if (const auto it = tags.find("area"); it != tags.end() && it->second == "no")
		return false;
	return true;
}

std::pair<double, double> cell(const geographic::LLBBox &bbox, std::size_t width,
		std::size_t height, const std::pair<double, double> &point)
{
	const auto [lat, lon] = point;
	const double lat_span = bbox.max().lat() - bbox.min().lat();
	const double lon_span = bbox.max().lng() - bbox.min().lng();
	if (width < 2 || height < 2 || lat_span <= 0.0 || lon_span <= 0.0)
		return {std::numeric_limits<double>::quiet_NaN(),
				std::numeric_limits<double>::quiet_NaN()};
	// Keep off-grid vertices: they are needed to reconstruct a canal segment or
	// beach ring that crosses the requested bounds.
	return {(lon - bbox.min().lng()) / lon_span * static_cast<double>(width - 1),
			(bbox.max().lat() - lat) / lat_span * static_cast<double>(height - 1)};
}

float resolution_at(const SourcePixels &source, std::size_t x, std::size_t z)
{
	if (z >= source.rows.size())
		return std::numeric_limits<float>::infinity();
	const auto &runs = source.rows[z].runs;
	if (runs.empty())
		return std::numeric_limits<float>::infinity();
	auto it = std::upper_bound(runs.begin(), runs.end(), x,
			[](std::size_t column, const auto &run) { return column < run.first; });
	if (it == runs.begin())
		return std::numeric_limits<float>::infinity();
	return std::prev(it)->second;
}

} // namespace

MeasuredShores measured_shores_in(const osm_parser::RawOsmDocument &data)
{
	MeasuredShores out;
	std::unordered_set<std::uint64_t> wanted;
	for (const auto &way : data.ways)
		if (canal(way.tags) || beach(way.tags))
			wanted.insert(way.node_refs.begin(), way.node_refs.end());
	if (wanted.empty())
		return out;
	std::unordered_map<std::uint64_t, std::pair<double, double>> nodes;
	for (const auto &node : data.nodes)
		if (wanted.contains(node.id) && node.lat && node.lon &&
				std::isfinite(*node.lat) && std::isfinite(*node.lon))
			nodes.emplace(node.id, std::pair{*node.lat, *node.lon});
	for (const auto &way : data.ways) {
		const bool is_canal = canal(way.tags);
		if (!is_canal && !beach(way.tags))
			continue;
		std::vector<std::pair<double, double>> line;
		for (const auto id : way.node_refs) {
			const auto it = nodes.find(id);
			if (it == nodes.end()) {
				if (line.size() >= 2)
					(is_canal ? out.canals : out.beaches).push_back(std::move(line));
				line.clear();
			} else {
				line.push_back(it->second);
			}
		}
		if (line.size() >= 2)
			(is_canal ? out.canals : out.beaches).push_back(std::move(line));
	}
	return out;
}

namespace measured_shores
{
bool usable(const SourcePixels &source, double metres_per_cell)
{
	if (metres_per_cell < 0.1 || metres_per_cell > 1.5 || !source.knows_surface_model())
		return false;
	for (std::size_t z = 0; z < source.height(); ++z)
		if (std::any_of(source.row(z).runs.begin(), source.row(z).runs.end(),
					[&](const auto &run) { return run.second <= MAX_PIXEL_M; }))
			return true;
	return false;
}

std::size_t restore(const MeasuredShores &shores,
		std::vector<std::vector<double>> &heights, land_cover::LandCoverData &cover,
		const SourcePixels &source, const geographic::LLBBox &bbox,
		double metres_per_cell)
{
	const auto width = cover.width, height = cover.height;
	if (width < 2 || height < 2 || source.height() != height ||
			heights.size() != height || cover.grid.size() != height ||
			!usable(source, metres_per_cell) ||
			(shores.canals.empty() && shores.beaches.empty()))
		return 0;
	for (std::size_t z = 0; z < height; ++z)
		if (heights[z].size() != width || cover.grid[z].size() != width)
			return 0;
	std::size_t changed = 0;
	struct Span
	{
		bool across_z{};
		int row{}, lo{}, hi{};
	};
	std::vector<Span> water_cells;
	const auto measured = [&](std::size_t x, std::size_t z) {
		return resolution_at(source, x, z) <= MAX_PIXEL_M;
	};
	// Restore only canal water which has two measured, nearby rising banks. The
	// whole cross-section must be a level plane and backed by developed cover;
	// this deliberately refuses single-bank rivers, natural wetlands and crop
	// edges instead of manufacturing water from elevation alone.
	for (const auto &way : shores.canals) {
		// A closed waterway is a basin, not a linear channel. Rust deliberately
		// leaves it to the lake/pond and mapped-water pipeline.
		if (way.size() < 2 || way.front() == way.back())
			continue;
		for (std::size_t segment = 1; segment < way.size(); ++segment) {
			const auto a = cell(bbox, width, height, way[segment - 1]);
			const auto b = cell(bbox, width, height, way[segment]);
			if (!std::isfinite(a.first) || !std::isfinite(a.second) ||
					!std::isfinite(b.first) || !std::isfinite(b.second))
				continue;
			const double dx = b.first - a.first;
			const double dz = b.second - a.second;
			// The cross-section is perpendicular to the longer direction of the
			// mapped way: x for a north/south run, z for an east/west run.
			const bool across_x = std::abs(dx) <= std::abs(dz);
			const double row_a = across_x ? a.second : a.first;
			const double row_b = across_x ? b.second : b.first;
			const double cross_a = across_x ? a.first : a.second;
			const double cross_b = across_x ? b.first : b.second;
			const int row_limit =
					across_x ? static_cast<int>(height) : static_cast<int>(width);
			const int row_start =
					std::max(0, static_cast<int>(std::llround(std::min(row_a, row_b))));
			const int row_end = std::min(row_limit - 1,
					static_cast<int>(std::llround(std::max(row_a, row_b))));
			if (row_end < row_start || std::abs(row_b - row_a) < 1e-9)
				continue;
			const auto axis_at = [&](int row) {
				const double f = (static_cast<double>(row) - row_a) / (row_b - row_a);
				return static_cast<int>(std::llround(cross_a + (cross_b - cross_a) * f));
			};
			struct Section
			{
				int z, lo, hi;
				double level;
			};
			std::vector<Section> sections;
			for (int row = row_start; row <= row_end; ++row) {
				const int cross = axis_at(row);
				const int x = across_x ? cross : row;
				const int z = across_x ? row : cross;
				if (x <= 0 || z <= 0 || x + 1 >= static_cast<int>(width) ||
						z + 1 >= static_cast<int>(height))
					continue;
				const auto level = heights[z][x];
				if (!std::isfinite(level) || !measured(x, z))
					continue;
				const int reach =
						std::max(1, static_cast<int>(std::ceil(24.0 / metres_per_cell)));
				auto bank = [&](int direction) -> std::optional<int> {
					int wet = 0;
					for (int d = 1; d <= reach; ++d) {
						const int qx = across_x ? cross + direction * d : row;
						const int qz = across_x ? row : cross + direction * d;
						if (qx < 0 || qz < 0 || qx >= static_cast<int>(width) ||
								qz >= static_cast<int>(height) || !measured(qx, qz))
							return std::nullopt;
						const double rise = heights[qz][qx] - level;
						if (rise < -FLAT_M || (d - wet) * metres_per_cell > 5.0)
							return std::nullopt;
						if (rise >= BANK_M)
							return wet * metres_per_cell >= 4.0 ? std::optional<int>(wet)
																: std::nullopt;
						if (rise <= FLAT_M && wet == d - 1)
							wet = d;
					}
					return std::nullopt;
				};
				const auto left = bank(-1), right = bank(1);
				if (!left || !right ||
						std::max(*left, *right) > 2 * std::min(*left, *right))
					continue;
				sections.push_back({row, cross - *left, cross + *right, level});
			}
			std::sort(sections.begin(), sections.end(),
					[](const auto &lhs, const auto &rhs) { return lhs.z < rhs.z; });
			for (std::size_t i = 0; i < sections.size();) {
				std::size_t end = i + 1;
				while (end < sections.size() &&
						sections[end].z == sections[end - 1].z + 1 &&
						std::abs(sections[end].level - sections[i].level) <= FLAT_M)
					++end;
				if ((end - i) * metres_per_cell >= 5.0) {
					std::size_t developed = 0;
					const auto near_built = [&](int along, int edge, int direction) {
						const int reach = std::max(
								1, static_cast<int>(std::ceil(30.0 / metres_per_cell)));
						for (int d = 1; d <= reach; ++d) {
							const int cross = edge + direction * d;
							const int x = across_x ? cross : along;
							const int z = across_x ? along : cross;
							if (x < 0 || z < 0 || x >= static_cast<int>(width) ||
									z >= static_cast<int>(height))
								break;
							if (cover.grid[z][x] == land_cover::LC_BUILT_UP)
								return true;
						}
						return false;
					};
					for (std::size_t j = i; j < end; ++j) {
						const auto &s = sections[j];
						if (near_built(s.z, s.lo, -1) && near_built(s.z, s.hi, 1))
							++developed;
					}
					if (developed * 4 >= end - i) {
						for (std::size_t j = i; j < end; ++j) {
							const auto &s = sections[j];
							water_cells.push_back({across_x, s.z, s.lo, s.hi});
						}
						// A side branch can interrupt one measured bank near a mapped
						// endpoint. Continue the last valid cross-section only across
						// the same measured, level plane, and by at most one channel
						// width. This keeps the repair connected without extending it
						// into adjacent streets or an unmeasured gap.
						const auto extend = [&](const Section &section, int direction,
													int stop) {
							const int gap = std::abs(stop - section.z);
							const int width_cells = section.hi - section.lo;
							if (gap == 0 || gap > width_cells)
								return;
							const auto flat = [&](int cross, int row) {
								const int x = across_x ? cross : row;
								const int z = across_x ? row : cross;
								return x >= 0 && z >= 0 && x < static_cast<int>(width) &&
									   z < static_cast<int>(height) && measured(x, z) &&
									   std::abs(heights[z][x] - section.level) <= FLAT_M;
							};
							const int center_cross = axis_at(section.z);
							const int left_reach = center_cross - section.lo;
							const int right_reach = section.hi - center_cross;
							for (int d = 1; d <= gap; ++d) {
								const int row = section.z + direction * d;
								const int center = axis_at(row);
								if (!flat(center, row))
									break;
								int left = center, right = center;
								for (int k = 0; k < left_reach && flat(left - 1, row);
										++k)
									--left;
								for (int k = 0; k < right_reach && flat(right + 1, row);
										++k)
									++right;
								water_cells.push_back({across_x, row, left, right});
							}
						};
						const auto &first = sections[i];
						const auto &last = sections[end - 1];
						extend(first, -1, row_start);
						extend(last, 1, row_end);
					}
				}
				i = end;
			}
		}
	}
	std::vector<Span> beach_cells, fringe_cells;
	const auto orient = [](std::pair<double, double> p, bool across_z) {
		return across_z ? std::pair{p.second, p.first} : p;
	};
	const auto dimensions = [&](bool across_z) {
		return across_z ? std::pair{width, height} : std::pair{height, width};
	};
	const auto original = [](int along, int row, bool across_z) {
		return across_z ? std::pair{row, along} : std::pair{along, row};
	};
	const auto terrain_level = [&](int along, int row,
									   bool across_z) -> std::optional<double> {
		const auto [x, z] = original(along, row, across_z);
		if (x < 0 || z < 0 || x >= static_cast<int>(width) ||
				z >= static_cast<int>(height) || !measured(x, z))
			return std::nullopt;
		const auto y = heights[z][x];
		return std::isfinite(y) ? std::optional<double>(y) : std::nullopt;
	};
	const auto is_water = [&](int along, int row, bool across_z) {
		const auto [x, z] = original(along, row, across_z);
		return x >= 0 && z >= 0 && x < static_cast<int>(width) &&
			   z < static_cast<int>(height) && cover.grid[z][x] == land_cover::LC_WATER;
	};
	for (const auto &way : shores.beaches) {
		if (way.size() < 4 || way.front() != way.back())
			continue;
		std::vector<std::pair<double, double>> ring;
		for (const auto &point : way)
			if (const auto p = cell(bbox, width, height, point);
					std::isfinite(p.first) && std::isfinite(p.second))
				ring.push_back(p);
		if (ring.size() < 4)
			continue;
		for (const bool across_z : {false, true}) {
			const auto [rows, cols] = dimensions(across_z);
			struct Edge
			{
				int first{}, stop{};
				std::pair<double, double> a, b;
			};
			std::vector<Edge> edges;
			for (std::size_t i = 1; i < ring.size(); ++i) {
				auto a = orient(ring[i - 1], across_z);
				auto b = orient(ring[i], across_z);
				if (a.second > b.second)
					std::swap(a, b);
				const int first = std::max(0, static_cast<int>(std::ceil(a.second)));
				const int stop = std::min(
						static_cast<int>(rows), static_cast<int>(std::ceil(b.second)));
				if (first < stop)
					edges.push_back({first, stop, a, b});
			}
			std::sort(edges.begin(), edges.end(),
					[](const auto &a, const auto &b) { return a.first < b.first; });
			if (edges.empty())
				continue;
			const int lo = edges.front().first;
			const int hi = std::max_element(
					edges.begin(), edges.end(), [](const auto &a, const auto &b) {
						return a.stop < b.stop;
					})->stop;
			std::size_t next = 0;
			std::vector<Edge> active;
			for (int row = lo; row < hi; ++row) {
				std::erase_if(active, [&](const auto &edge) { return edge.stop <= row; });
				while (next < edges.size() && edges[next].first == row)
					active.push_back(edges[next++]);
				std::vector<double> cuts;
				for (const auto &edge : active)
					cuts.push_back(
							edge.a.first + (edge.b.first - edge.a.first) *
												   (double(row) - edge.a.second) /
												   (edge.b.second - edge.a.second));
				std::sort(cuts.begin(), cuts.end());
				const auto strand = [&](int land, int sea) -> std::optional<Span> {
					const int step = (sea - land) < 0 ? -1 : 1;
					double level = 0.0;
					int run = 0;
					const int offshore_reach = std::max(
							1, static_cast<int>(std::ceil(30.0 / metres_per_cell)));
					bool found_level = false;
					for (int d = 1; d <= offshore_reach; ++d) {
						const int i = sea + step * d;
						const auto y = terrain_level(i, row, across_z);
						if (!y || !is_water(i, row, across_z))
							return std::nullopt;
						if (run == 0 || std::abs(*y - level) > FLAT_M) {
							level = *y;
							run = 0;
						}
						++run;
						if (run * metres_per_cell >= 10.0) {
							found_level = true;
							break;
						}
					}
					if (!found_level)
						return std::nullopt;
					int dry = 0, margin = land;
					const int behind = std::max(
							1, static_cast<int>(std::ceil(20.0 / metres_per_cell)));
					for (int d = 0; d <= behind; ++d) {
						const int i = land - step * d;
						const auto y = terrain_level(i, row, across_z);
						if (!y || *y - level < BANK_M)
							return std::nullopt;
						if (is_water(i, row, across_z)) {
							dry = 0;
							if (i + step == margin && *y - level > WATER_UP_TOLERANCE_M)
								margin = i;
						} else if (++dry >=
								   std::max(1, static_cast<int>(std::ceil(
													   3.0 / metres_per_cell)))) {
							break;
						}
					}
					if (dry < std::max(1,
									  static_cast<int>(std::ceil(3.0 / metres_per_cell))))
						return std::nullopt;
					int first = 0, last = 0;
					bool started = false;
					for (int d = 0; d <= std::abs(sea - land); ++d) {
						const int i = land + step * d;
						const auto y = terrain_level(i, row, across_z);
						if (!y || *y - level < BANK_M)
							break;
						if (is_water(i, row, across_z)) {
							if (!started)
								first = i;
							last = i;
							started = true;
						}
					}
					if (!started)
						return std::nullopt;
					if (first == land && margin != land)
						fringe_cells.push_back({across_z, row, land - step, margin});
					return Span{across_z, row, first, last};
				};
				for (std::size_t i = 0; i + 1 < cuts.size(); i += 2) {
					const int a = std::max(0, static_cast<int>(std::ceil(cuts[i])));
					const int b = std::min(static_cast<int>(cols) - 1,
							static_cast<int>(std::floor(cuts[i + 1])));
					if (a >= b)
						continue;
					if (auto span = strand(a, b))
						beach_cells.push_back(*span);
					if (auto span = strand(b, a))
						beach_cells.push_back(*span);
				}
			}
		}
	}
	const auto apply_spans = [&](const std::vector<Span> &spans, std::uint8_t kind) {
		std::size_t count = 0;
		for (const auto &span : spans)
			for (int along = std::min(span.lo, span.hi);
					along <= std::max(span.lo, span.hi); ++along) {
				const auto [x, z] = original(along, span.row, span.across_z);
				if (x < 0 || z < 0 || x >= static_cast<int>(width) ||
						z >= static_cast<int>(height))
					continue;
				auto &current = cover.grid[z][x];
				if (kind == land_cover::LC_WATER || current == land_cover::LC_WATER) {
					count += current != kind;
					current = kind;
				}
			}
		return count;
	};
	changed += apply_spans(beach_cells, land_cover::LC_BEACH);
	changed += apply_spans(fringe_cells, land_cover::LC_BARE);
	changed += apply_spans(water_cells, land_cover::LC_WATER);
	if (changed) {
		cover.water_distance =
				land_cover::compute_water_distance(cover.grid, width, height);
		cover.invalidate_water_blend_grid();
	}
	return changed;
}
} // namespace measured_shores
} // namespace arnis::elevation
