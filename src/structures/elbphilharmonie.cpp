#include "elbphilharmonie.h"

#include "../block_definitions.h"
#include "../element_processing/structure_kit.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <tuple>
#include <utility>
#include <vector>

namespace arnis::structures::elbphilharmonie
{
namespace
{
using namespace block_definitions;
constexpr int MIN_X = -64, MAX_X = 53, MIN_Z = -24, MAX_Z = 61;
constexpr int PLAZA = 29, SOFFIT = 32, ROW = 4, LOBBY = 4;
constexpr double BAY = 5.0;
constexpr std::array<std::pair<double, double>, 4> CORNERS{
		{{-62.88, -14.40}, {44.51, -22.58}, {51.16, 59.71}, {-61.50, 6.49}}};
constexpr std::size_t NORTH = 0, EAST = 1, SOUTH = 2, WEST = 3;
constexpr std::array<std::array<double, 6>, 7> BOWLS{
		{{{0.021803, 0.028093, -0.002202, 0.10427, 0.80580, 79.698}},
				{{0.017788, 0.009289, -0.003932, -0.75385, -0.15335, 79.747}},
				{{0.044401, 0.021328, -0.039176, 1.35342, -1.51366, 99.528}},
				{{0.017215, 0.008196, 0.000829, -1.50485, -0.82597, 122.866}},
				{{0.009142, 0.015563, 0.020499, 0.23841, 0.50322, 83.831}},
				{{0.017611, 0.018803, -0.021670, -1.66509, 1.18448, 110.702}},
				{{0.028150, 0.045806, 0.042111, 3.29024, 3.39178, 190.406}}}};

struct Warehouse
{
	std::vector<double> slots;
	std::vector<int> rows;
	double every = 5.0;
};
const std::array<Warehouse, 4> WAREHOUSE{
		{{{31.7, 60.7, 92.7}, {6, 10, 14, 18, 22, 26}, 5.0}, {{}, {13, 17, 21}, 5.0},
				{{19.6, 50.6, 80.6, 110.6}, {6, 10, 14, 18, 22, 26}, 5.0},
				{{}, {6, 10, 14, 18, 22, 26}, 5.0}}};
struct Arch
{
	std::size_t edge;
	double centre, half, height;
};
constexpr std::array<Arch, 2> ARCHES{{{NORTH, 73.7, 5.5, 15.0}, {SOUTH, 62.0, 8.0, 7.0}}};
struct Loggia
{
	std::size_t edge;
	double at;
	int row;
};
constexpr std::array<Loggia, 4> FOYER_LOGGIAS{
		{{NORTH, 73.7, 6}, {SOUTH, 57.6, 2}, {SOUTH, 47.6, 3}, {SOUTH, 45.6, 5}}};
struct Well
{
	int floor;
	std::vector<std::pair<double, double>> outline;
	Block bottom;
};
std::array<Well, 3> well_specs()
{
	std::array<Well, 3> result;
	result[0] = {73,
			{{-26.5, -4.5}, {-23.5, -4.5}, {-20.8, 9.8}, {-26.0, 9.8}, {-28.2, -1.5}},
			SMOOTH_STONE};
	result[1] = {55, {{24.5, 0.5}, {31.5, 0.5}, {31.5, 17.0}, {24.5, 17.0}},
			GRAY_STAINED_GLASS};
	result[2] = {64, {{25.0, 17.0}, {32.0, 17.0}, {32.0, 28.0}, {25.0, 28.0}},
			GRAY_STAINED_GLASS};
	return result;
}

enum class PartKind : std::uint8_t
{
	Block,
	Pane
};
struct Part
{
	Block block;
	PartKind kind = PartKind::Block;
	std::uint8_t joins = 0;
};
struct PartLess
{
	bool operator()(const Part &a, const Part &b) const
	{
		return std::tuple{a.block.id(), a.kind, a.joins} <
			   std::tuple{b.block.id(), b.kind, b.joins};
	}
};
Part b(Block block)
{
	return {block};
}
Part pane(std::uint8_t joins = 0)
{
	return {GLASS_PANE, PartKind::Pane, joins};
}
using Cell = std::tuple<int, int, int>;
using Face = std::pair<std::size_t, double>;

double roof_height(double x, double z)
{
	double height = std::numeric_limits<double>::max();
	for (const auto &[a, b, c, d, e, f] : BOWLS)
		height = std::min(height, a * x * x + b * z * z + c * x * z + d * x + e * z + f);
	return height;
}
template <typename Polygon>
bool inside(const Polygon &poly, double x, double z)
{
	bool odd = false;
	auto previous = poly.back();
	for (const auto &[x1, z1] : poly) {
		const auto [x2, z2] = previous;
		if ((z1 > z) != (z2 > z) && x < x1 + (z - z1) * (x2 - x1) / (z2 - z1))
			odd = !odd;
		previous = {x1, z1};
	}
	return odd;
}
double edge_len(std::size_t edge)
{
	const auto [ax, az] = CORNERS[edge];
	const auto [cx, cz] = CORNERS[(edge + 1) % 4];
	return std::hypot(cx - ax, cz - az);
}
Face nearest_face(double x, double z)
{
	double best = std::numeric_limits<double>::max();
	Face result{0, 0.0};
	for (std::size_t edge = 0; edge < CORNERS.size(); ++edge) {
		const auto [ax, az] = CORNERS[edge];
		const auto [cx, cz] = CORNERS[(edge + 1) % 4];
		const double dx = cx - ax, dz = cz - az, len = std::hypot(dx, dz);
		const double s = std::clamp(((x - ax) * dx + (z - az) * dz) / len, 0.0, len);
		const double off = std::hypot(x - ax - dx * s / len, z - az - dz * s / len);
		if (off < best)
			best = off, result = {edge, s};
	}
	return result;
}
std::array<std::pair<int, int>, 4> around(int x, int z)
{
	return {{{x, z - 1}, {x + 1, z}, {x, z + 1}, {x - 1, z}}};
}

struct Plan
{
	std::vector<int> depth;
	std::vector<Face> face;
	std::vector<int> roof;
	std::size_t slot(int x, int z) const
	{
		return static_cast<std::size_t>((x - MIN_X) + (z - MIN_Z) * (MAX_X - MIN_X));
	}
	bool in_bounds(int x, int z) const
	{
		return x >= MIN_X && x < MAX_X && z >= MIN_Z && z < MAX_Z;
	}
	std::optional<int> depth_at(int x, int z) const
	{
		if (!in_bounds(x, z))
			return std::nullopt;
		const int d = depth[slot(x, z)];
		return d >= 0 ? std::optional<int>(d) : std::nullopt;
	}
	Plan()
	{
		const auto count = static_cast<std::size_t>((MAX_X - MIN_X) * (MAX_Z - MIN_Z));
		depth.assign(count, -1);
		face.assign(count, {0, 0.0});
		roof.assign(count, 0);
		for (int z = MIN_Z; z < MAX_Z; ++z)
			for (int x = MIN_X; x < MAX_X; ++x) {
				const double cx = x + 0.5, cz = z + 0.5;
				if (!inside(CORNERS, cx, cz))
					continue;
				const auto i = slot(x, z);
				depth[i] = std::numeric_limits<int>::max();
				face[i] = nearest_face(cx, cz);
				roof[i] = static_cast<int>(std::round(roof_height(cx, cz) * 2.0));
			}
		std::vector<Cell> ring;
		for (int z = MIN_Z; z < MAX_Z; ++z)
			for (int x = MIN_X; x < MAX_X; ++x) {
				if (!depth_at(x, z))
					continue;
				const auto neighbors = around(x, z);
				if (std::any_of(neighbors.begin(), neighbors.end(), [&](const auto &p) {
						return !depth_at(p.first, p.second);
					})) {
					depth[slot(x, z)] = 0;
					ring.emplace_back(x, 0, z);
				}
			}
		int d = 0;
		while (!ring.empty()) {
			std::vector<Cell> next;
			for (const auto &[x, unused, z] : ring) {
				(void)unused;
				for (const auto &[nx, nz] : around(x, z))
					if (in_bounds(nx, nz) &&
							depth[slot(nx, nz)] == std::numeric_limits<int>::max()) {
						depth[slot(nx, nz)] = d + 1;
						next.emplace_back(nx, 0, nz);
					}
			}
			ring.swap(next);
			++d;
		}
	}
	Face face_at(int x, int z) const { return face[slot(x, z)]; }
	std::pair<int, bool> top(int x, int z) const
	{
		const int half = roof[slot(x, z)];
		return {half / 2 - 1, half % 2 == 1};
	}
	int cover(int x, int z) const
	{
		const int roof_top = top(x, z).first;
		int result = roof_top;
		for (const auto &[nx, nz] : around(x, z))
			if (depth_at(nx, nz))
				result = std::min(result, top(nx, nz).first + 1);
		return result;
	}
	bool rim(int x, int z) const
	{
		for (int dx = -1; dx <= 1; ++dx)
			for (int dz = -1; dz <= 1; ++dz)
				if (!depth_at(x + dx, z + dz))
					return true;
		return false;
	}
	std::vector<std::tuple<int, int, int>> cells() const
	{
		std::vector<std::tuple<int, int, int>> result;
		for (int z = MIN_Z; z < MAX_Z; ++z)
			for (int x = MIN_X; x < MAX_X; ++x)
				if (const auto d = depth_at(x, z))
					result.emplace_back(x, z, *d);
		return result;
	}
};

struct Model
{
	std::map<Cell, Part> cells;
	void set(int x, int y, int z, Part part) { cells[{x, y, z}] = part; }
	void clear(int x, int y, int z) { cells.erase({x, y, z}); }
};

std::vector<double> window_columns(std::size_t edge)
{
	const auto &front = WAREHOUSE[edge];
	std::vector<double> bounds{0.0};
	for (double c : front.slots) {
		bounds.push_back(c - 1.5);
		bounds.push_back(c + 1.5);
	}
	bounds.push_back(edge_len(edge));
	std::vector<double> out;
	for (std::size_t i = 0; i + 1 < bounds.size(); i += 2) {
		const double a = bounds[i] + 2.0, c = bounds[i + 1] - 2.0;
		if (c < a)
			continue;
		const int n = static_cast<int>(std::floor((c - a) / front.every)) + 1;
		const double start = (a + c) / 2.0 - (n - 1) * front.every / 2.0;
		for (int j = 0; j < n; ++j)
			out.push_back(start + j * front.every);
	}
	return out;
}
std::optional<Part> brick_wall(
		std::size_t edge, double s, int y, int d, const std::vector<double> &windows)
{
	const auto &front = WAREHOUSE[edge];
	const bool outer = d == 0;
	if (std::any_of(front.slots.begin(), front.slots.end(),
				[&](double c) { return std::abs(s - c) < 1.5; })) {
		if (y < 3)
			return b(outer ? BLACK_STAINED_GLASS : GRAY_CONCRETE);
		if (outer)
			return y % 8 == 0 && y > 0 ? std::optional<Part>(b(GRAY_CONCRETE))
									   : std::nullopt;
		return y % 4 == 0 ? std::optional<Part>(b(GRAY_CONCRETE))
						  : std::optional<Part>(b(BLACK_STAINED_GLASS));
	}
	if (edge == EAST && s >= 4.0 && s < 50.0 && y <= 4) {
		if (y == 4 && outer)
			return b(GRAY_CONCRETE);
		if (outer && std::fmod(s, BAY) < 1.0)
			return b(BRICK);
		if (outer)
			return b(GRAY_STAINED_GLASS);
		if (y == 4)
			return b(BRICK);
		return std::nullopt;
	}
	if (edge == NORTH && y <= 1) {
		const double u = std::fmod(s, BAY);
		const bool window = y == 1 && outer && u >= 2.0 && u < 3.0;
		return b(window ? BLACK_STAINED_GLASS : CYAN_TERRACOTTA);
	}
	const bool big = edge == WEST && std::abs(s - 11.9) < 3.5 && y >= 18 && y <= 23;
	const bool strip = edge == EAST && y >= 5 && y <= 6 && s >= 22.0 && s < 66.0 &&
					   std::fmod(s - 22.0, 2.5) < 1.0;
	const bool frieze = edge == EAST && y == 25 && s >= 2.0 && s < edge_len(EAST) - 2.0;
	const double umod = std::fmod(s, 2.0);
	const bool window =
			(frieze && umod < 1.0) ||
			(std::find(front.rows.begin(), front.rows.end(), y) != front.rows.end() &&
					std::any_of(windows.begin(), windows.end(),
							[&](double c) { return std::abs(s - c) < 0.5; }));
	if (big || strip || window) {
		if (outer)
			return std::nullopt;
		if (big && (std::abs(s - 11.9) < 0.5 || y == 21))
			return b(GRAY_CONCRETE);
		if (strip)
			return b(GRAY_STAINED_GLASS);
		return b(BLACK_STAINED_GLASS);
	}
	return b(BRICK);
}

void warehouse(Model &m, const Plan &p)
{
	std::array<std::vector<double>, 4> windows;
	for (std::size_t e = 0; e < windows.size(); ++e)
		windows[e] = window_columns(e);
	for (const auto &[x, z, d] : p.cells()) {
		const auto [edge, s] = p.face_at(x, z);
		if (d <= 1) {
			for (int y = -GROUND; y < 0; ++y)
				m.set(x, y, z, b(POLISHED_ANDESITE));
			for (int y = 0; y < PLAZA - 1; ++y)
				if (auto part = brick_wall(edge, s, y, d, windows[edge]))
					m.set(x, y, z, *part);
		} else {
			for (int y : {-1, 4, 8, 12, 16, 20, 24})
				m.set(x, y, z, b(SMOOTH_STONE));
		}
		m.set(x, PLAZA - 1, z, b(BRICK));
	}
}
void plaza(Model &m, const Plan &p)
{
	for (const auto &[x, z, d] : p.cells()) {
		if (p.rim(x, z))
			m.set(x, PLAZA, z, pane());
		if (d == LOBBY)
			for (int y = PLAZA; y < SOFFIT; ++y)
				m.set(x, y, z, b(GRAY_STAINED_GLASS));
	}
}
bool slit_eyes(std::size_t edge, double s)
{
	return edge == EAST || (edge == SOUTH && s < 70.0) || (edge == NORTH && s > 62.0);
}
Block backing(std::size_t edge, double s, int y)
{
	double u = std::fmod(s, BAY);
	if (u < 0)
		u += BAY;
	int r = (y - SOFFIT) % ROW;
	if (r < 0)
		r += ROW;
	if (r == 0 || u < 1.0 || s > edge_len(edge) - 1.0)
		return SMOOTH_STONE;
	const bool eye = slit_eyes(edge, s) ? (u >= 2.0 && u < 3.0 && r <= 2)
										: (u >= 2.0 && u < 4.0 && r == 2);
	return eye ? GRAY_CONCRETE : WHITE_CONCRETE;
}
void superstructure(Model &m, const Plan &p)
{
	for (const auto &[x, z, d] : p.cells()) {
		const auto [edge, s] = p.face_at(x, z);
		const int cover = p.cover(x, z);
		for (int y = SOFFIT; y < cover; ++y) {
			if (d == 0)
				m.set(x, y, z, b(LIGHT_BLUE_STAINED_GLASS));
			else if (d == 1)
				m.set(x, y, z, b(backing(edge, s, y)));
			else if ((y - SOFFIT) % ROW == 0)
				m.set(x, y, z, b(SMOOTH_STONE));
		}
		const auto [top, has_slab] = p.top(x, z);
		for (int y = cover; y < top; ++y)
			m.set(x, y, z, b(SMOOTH_QUARTZ));
		const bool disc = ((x * 3 + z * 5) % 11 + 11) % 11 == 0 && !has_slab;
		m.set(x, top, z, b(disc ? IRON_BLOCK : SMOOTH_QUARTZ));
		if (has_slab)
			m.set(x, top + 1, z, b(SMOOTH_QUARTZ_SLAB));
	}
}
bool is_loggia(std::size_t edge, double s, int row)
{
	const int bay = static_cast<int>(std::floor(s / BAY));
	double from_west = std::numeric_limits<double>::max();
	if (edge == NORTH)
		from_west = s;
	else if (edge == SOUTH)
		from_west = edge_len(SOUTH) - s;
	const bool chequer = ((bay + row) % 2 + 2) % 2 == 0;
	const bool apartments = edge == WEST						? row >= 1 && bay <= 3
							: from_west < 30.0					? row >= 2
							: from_west < 45.0 && edge == SOUTH ? row >= 6
																: false;
	const bool foyer =
			std::any_of(FOYER_LOGGIAS.begin(), FOYER_LOGGIAS.end(), [&](const Loggia &l) {
				return l.edge == edge && l.row == row &&
					   static_cast<int>(std::floor(l.at / BAY)) == bay;
			});
	return (apartments && chequer) || foyer;
}
void loggias(Model &m, const Plan &p)
{
	for (const auto &[x, z, d] : p.cells()) {
		if (d > 2)
			continue;
		const auto [edge, s] = p.face_at(x, z);
		double u = std::fmod(s, BAY);
		if (u < 0)
			u += BAY;
		if (u < 1.0 || s > edge_len(edge) - 1.0)
			continue;
		const bool middle = u >= 2.0 && u < 4.0;
		const int cover = p.cover(x, z);
		const bool rim = p.rim(x, z);
		for (int y = SOFFIT; y < cover; ++y) {
			const int row = (y - SOFFIT) / ROW, r = (y - SOFFIT) % ROW;
			const int panel_top = SOFFIT + row * ROW + ROW;
			if (r == 0 || panel_top > cover || !is_loggia(edge, s, row))
				continue;
			const bool opening = middle && r >= 2;
			if ((d == 0 || d == 1) && opening && r == 2 && rim)
				m.set(x, y, z, pane());
			else if ((d == 0 || d == 1) && opening)
				m.clear(x, y, z);
			else if (d == 0)
				m.set(x, y, z, b(SMOOTH_QUARTZ));
			else if (d == 1 && middle)
				m.set(x, y, z, b(SMOOTH_QUARTZ));
			else if (d == 2 && opening)
				m.set(x, y, z, b(BLACK_STAINED_GLASS));
		}
	}
}
bool in_vault(const Plan &p, const Arch &arch, int x, int y, int z)
{
	const auto d = p.depth_at(x, z);
	if (!d)
		return false;
	const auto [edge, s] = p.face_at(x, z);
	const double u = (s - arch.centre) / arch.half;
	return edge == arch.edge && *d < LOBBY && y >= SOFFIT && std::abs(u) < 1.0 &&
		   y - SOFFIT < arch.height * std::sqrt(1.0 - u * u);
}
void arches(Model &m, const Plan &p)
{
	constexpr std::array<std::tuple<int, int, int>, 6> neighbors{
			{{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}}};
	for (const auto &arch : ARCHES) {
		std::vector<Cell> cut, lining;
		for (const auto &[x, z, d] : p.cells()) {
			const auto [edge, s] = p.face_at(x, z);
			if (edge != arch.edge || d > LOBBY ||
					std::abs(s - arch.centre) > arch.half + 2.0)
				continue;
			for (int y = SOFFIT; y < SOFFIT + static_cast<int>(arch.height) + 2; ++y) {
				if (in_vault(p, arch, x, y, z))
					cut.emplace_back(x, y, z);
				else if (d > 0 && std::any_of(neighbors.begin(), neighbors.end(),
										  [&](const auto &n) {
											  auto [dx, dy, dz] = n;
											  return in_vault(
													  p, arch, x + dx, y + dy, z + dz);
										  }))
					lining.emplace_back(x, y, z);
			}
		}
		for (const auto &[x, y, z] : cut)
			m.clear(x, y, z);
		for (const auto &[x, y, z] : lining)
			m.set(x, y, z, b(SMOOTH_QUARTZ));
	}
}
bool in_well(const Plan &p, const Well &well, int x, int z)
{
	return p.depth_at(x, z).has_value() &&
		   inside(well.outline, static_cast<double>(x) + 0.5,
				   static_cast<double>(z) + 0.5);
}
void wells(Model &m, const Plan &p)
{
	const auto all_wells = well_specs();
	auto any_well = [&](int x, int z) {
		return std::any_of(all_wells.begin(), all_wells.end(),
				[&](const Well &well) { return in_well(p, well, x, z); });
	};
	for (const auto &well : all_wells) {
		auto open = [&](int x, int z) { return in_well(p, well, x, z); };
		auto first = [&](int x, int z) {
			if (any_well(x, z))
				return false;
			const auto around_cells = around(x, z);
			return std::any_of(around_cells.begin(), around_cells.end(),
					[&](const auto &cell) { return open(cell.first, cell.second); });
		};
		for (const auto &[x, z, unused] : p.cells()) {
			(void)unused;
			if (open(x, z)) {
				const auto [top, slab] = p.top(x, z);
				(void)slab;
				for (int y = well.floor; y <= top + 1; ++y)
					m.clear(x, y, z);
				m.set(x, well.floor - 1, z, b(well.bottom));
				continue;
			}
			Part wall;
			if (first(x, z))
				wall = b(LIGHT_BLUE_STAINED_GLASS);
			else {
				const auto around_cells = around(x, z);
				const bool second = !any_well(x, z) &&
									std::any_of(around_cells.begin(), around_cells.end(),
											[&](const auto &cell) {
												return first(cell.first, cell.second);
											});
				if (!second)
					continue;
				wall = b(WHITE_CONCRETE);
			}
			for (int y = well.floor; y < p.cover(x, z); ++y)
				m.set(x, y, z, wall);
		}
	}
}

BlockWithProperties resolve(Part part)
{
	if (part.kind == PartKind::Block)
		return BlockWithProperties::simple(part.block);
	auto side = [&](std::uint8_t bit) { return (part.joins & bit) ? "true" : "false"; };
	return structure_kit::with_props(
			GLASS_PANE, {{"north", side(1)}, {"east", side(2)}, {"south", side(4)},
								{"west", side(8)}});
}
PalettizedSchematic finish(Model &m)
{
	std::vector<Cell> panes;
	for (const auto &[cell, part] : m.cells)
		if (part.kind == PartKind::Pane)
			panes.push_back(cell);
	for (const auto &[x, y, z] : panes) {
		std::uint8_t joins = 0;
		const auto neighbors = around(x, z);
		for (std::size_t i = 0; i < neighbors.size(); ++i) {
			auto [nx, nz] = neighbors[i];
			auto it = m.cells.find({nx, y, nz});
			if (it != m.cells.end() &&
					(it->second.kind == PartKind::Pane ||
							(it->second.kind == PartKind::Block &&
									it->second.block != SMOOTH_QUARTZ_SLAB)))
				joins |= static_cast<std::uint8_t>(1U << i);
		}
		m.set(x, y, z, pane(joins));
	}
	PalettizedSchematic out;
	struct KeyLess
	{
		PartLess less;
		bool operator()(const Part &a, const Part &b) const { return less(a, b); }
	};
	std::map<Part, std::uint8_t, KeyLess> slots;
	for (const auto &[cell, part] : m.cells) {
		auto [x, y, z] = cell;
		auto [it, inserted] = slots.try_emplace(part, 0);
		if (inserted) {
			assert(out.palette.size() < 256);
			it->second = static_cast<std::uint8_t>(out.palette.size());
			out.palette.push_back(resolve(part));
		}
		const int ox = x + ORIGIN_X, oy = y + GROUND, oz = z + ORIGIN_Z;
		out.voxels.push_back(
				{static_cast<std::int16_t>(ox), static_cast<std::int16_t>(oy),
						static_cast<std::int16_t>(oz), it->second});
	}
	for (const auto &voxel : out.voxels) {
		out.width = std::max(out.width, static_cast<int>(voxel.x) + 1);
		out.length = std::max(out.length, static_cast<int>(voxel.z) + 1);
	}
	return out;
}
} // namespace

PalettizedSchematic build()
{
	const Plan plan;
	Model model;
	warehouse(model, plan);
	plaza(model, plan);
	superstructure(model, plan);
	loggias(model, plan);
	arches(model, plan);
	wells(model, plan);
	return finish(model);
}
} // namespace arnis::structures::elbphilharmonie
