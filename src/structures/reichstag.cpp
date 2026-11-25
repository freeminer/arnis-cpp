#include "reichstag.h"

#include "../block_definitions.h"
#include "../element_processing/connected_blocks.h"
#include "../element_processing/structure_kit.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <numbers>
#include <optional>
#include <tuple>
#include <utility>
#include <vector>

namespace arnis::structures::reichstag
{
namespace
{
using namespace block_definitions;
constexpr int AXIS = 60, MIRROR_SUM = 137, SHIFT_Z = 1;
constexpr int SOCLE = 5, ARCHITRAVE = 24, CORNICE = 26, DECK_Y = 29;
constexpr int DOME_BASE = 30;
constexpr double DOME_X = AXIS + 0.5, DOME_Z = 69.0;
constexpr double DOME_R = 19.0, DOME_H = 23.5;

enum class Dir : std::uint8_t
{
	N,
	E,
	S,
	W
};
enum class Kind : std::uint8_t
{
	Block,
	Stair,
	Slab,
	Double,
	Joined,
	Trapdoor
};
enum class Storeys : std::uint8_t
{
	Arched,
	Three,
	Blank
};
struct Part
{
	Block block;
	Kind kind = Kind::Block;
	Dir dir = Dir::N;
	bool top = false;
};
using Cell = std::tuple<int, int, int>;
struct Grid
{
	std::map<Cell, Part> cells;
	void set(int x, int y, int z, Part p)
	{
		if (x >= 0 && y >= 0 && z >= 0)
			cells[{x, y, z}] = p;
	}
	void clear(int x, int y, int z) { cells.erase({x, y, z}); }
	std::optional<Part> get(int x, int y, int z) const
	{
		auto it = cells.find({x, y, z});
		return it == cells.end() ? std::nullopt : std::optional<Part>(it->second);
	}
};
struct Run
{
	Dir out;
	int row, from, to;
};
struct Model
{
	Grid grid;
	void put(const Run &r, int along, int depth, int y, Part p)
	{
		int x = 0, z = 0;
		switch (r.out) {
		case Dir::N:
			x = along;
			z = r.row + depth;
			break;
		case Dir::S:
			x = along;
			z = r.row - depth;
			break;
		case Dir::W:
			x = r.row + depth;
			z = along;
			break;
		case Dir::E:
			x = r.row - depth;
			z = along;
			break;
		}
		grid.set(x, y, z, p);
	}
	void clear(const Run &r, int along, int depth, int y)
	{
		int x = 0, z = 0;
		switch (r.out) {
		case Dir::N:
			x = along;
			z = r.row + depth;
			break;
		case Dir::S:
			x = along;
			z = r.row - depth;
			break;
		case Dir::W:
			x = r.row + depth;
			z = along;
			break;
		case Dir::E:
			x = r.row - depth;
			z = along;
			break;
		}
		grid.clear(x, y, z);
	}
};

const Block RUSTIC = SANDSTONE, TRIM = SMOOTH_SANDSTONE,
			MOULDING = SMOOTH_SANDSTONE_STAIRS;
const Block LIP = CUT_SANDSTONE_SLAB, BALUSTER = SANDSTONE_WALL, DECK = SMOOTH_STONE;
const Block GLASS_BLOCK = GLASS, FRAME = WHITE_STAINED_GLASS, MIRROR = IRON_BLOCK;
const Block RAMP = SMOOTH_QUARTZ_SLAB;
Part b(Block x)
{
	return {x};
}
Part joined(Block x)
{
	return {x, Kind::Joined};
}
Part stair(Block x, Dir d, bool top = false)
{
	return {x, Kind::Stair, d, top};
}
Part slab(Block x, bool top = false)
{
	return {x, Kind::Slab, Dir::N, top};
}
Part double_slab(Block x)
{
	return {x, Kind::Double};
}
Part letter()
{
	return {DARK_OAK_TRAPDOOR, Kind::Trapdoor, Dir::W, false};
}
Dir back(Dir d)
{
	return d == Dir::N ? Dir::S : d == Dir::S ? Dir::N : d == Dir::E ? Dir::W : Dir::E;
}
Dir flip(Dir d)
{
	return back(d);
}
void window(Model &m, const Run &r, int lo, int hi, int y0, int y1, bool arch = false)
{
	for (int x = lo; x <= hi; ++x) {
		for (int y = y0; y <= y1; ++y) {
			if (!arch || y < y1 || x != (lo + hi) / 2)
				m.put(r, x, 1, y, joined(GRAY_STAINED_GLASS_PANE));
		}
		m.put(r, x, 0, y0 - 1, slab(LIP, true));
		m.put(r, x, 0, y1 + 1, b(TRIM));
	}
}

std::pair<Dir, Dir> along_dirs(const Run &r)
{
	return r.out == Dir::N || r.out == Dir::S ? std::pair{Dir::W, Dir::E}
											  : std::pair{Dir::N, Dir::S};
}

void square_window(Model &m, const Run &r, int lo, int hi, int y0, int y1, bool pediment)
{
	for (int along = lo; along <= hi; ++along) {
		for (int y = y0; y <= y1; ++y)
			m.put(r, along, 1, y, joined(GRAY_STAINED_GLASS_PANE));
		m.put(r, along, 0, y0 - 1, slab(LIP, true));
	}
	const auto [left, right] = along_dirs(r);
	if (pediment && hi - lo == 2) {
		m.put(r, lo, 0, y1 + 1, stair(MOULDING, right));
		m.put(r, lo + 1, 0, y1 + 1, b(TRIM));
		m.put(r, hi, 0, y1 + 1, stair(MOULDING, left));
	} else {
		for (int along = lo; along <= hi; ++along)
			m.put(r, along, 0, y1 + 1, slab(LIP));
	}
}

void arched_window(Model &m, const Run &r, int lo, int hi, int y0, int y1)
{
	for (int along = lo; along <= hi; ++along) {
		for (int y = y0; y <= y1; ++y) {
			const bool corner = y == y1 && hi > lo && (along == lo || along == hi);
			if (!corner)
				m.put(r, along, 1, y, joined(GRAY_STAINED_GLASS_PANE));
		}
		m.put(r, along, 0, y0 - 1, slab(LIP, true));
	}
	if (hi - lo == 2)
		m.put(r, lo + 1, 0, y1 + 1, b(RUSTIC));
}

void wing(Model &m, const Run &r, const std::vector<int> &pilasters,
		Storeys storeys = Storeys::Arched)
{
	for (int a = r.from; a <= r.to; ++a) {
		const bool pil =
				std::find(pilasters.begin(), pilasters.end(), a) != pilasters.end();
		for (int y = 0; y < SOCLE; ++y) {
			m.put(r, a, 0, y, y % 2 ? double_slab(CUT_SANDSTONE_SLAB) : b(RUSTIC));
			m.put(r, a, 1, y, double_slab(CUT_SANDSTONE_SLAB));
		}
		m.put(r, a, 0, SOCLE, b(TRIM));
		m.put(r, a, 1, SOCLE, double_slab(CUT_SANDSTONE_SLAB));
		m.put(r, a, -1, SOCLE, stair(MOULDING, back(r.out)));
		for (int y = SOCLE + 1; y < ARCHITRAVE; ++y) {
			if (pil)
				m.put(r, a, 0, y, b(TRIM));
			m.put(r, a, 1, y, double_slab(CUT_SANDSTONE_SLAB));
		}
		if (pil)
			m.put(r, a, -1, ARCHITRAVE - 1, stair(MOULDING, back(r.out), true));
		for (int y : {ARCHITRAVE, CORNICE, CORNICE + 1}) {
			m.put(r, a, 0, y, b(TRIM));
			m.put(r, a, 1, y, b(TRIM));
		}
		m.put(r, a, -1, CORNICE, stair(MOULDING, back(r.out)));
		m.put(r, a, -1, CORNICE + 1, slab(LIP));
		m.put(r, a, 1, CORNICE + 2, b(TRIM));
		for (int y = CORNICE + 2; y <= CORNICE + 4; ++y)
			m.put(r, a, 0, y,
					pil ? b(TRIM) : (y == CORNICE + 4 ? slab(LIP) : joined(BALUSTER)));
		if (pil)
			m.put(r, a, 0, CORNICE + 5, joined(BALUSTER));
	}
	for (std::size_t i = 1; i < pilasters.size(); ++i) {
		const int lo = pilasters[i - 1] + 1, hi = pilasters[i] - 1;
		if (hi < lo)
			continue;
		const int width = hi - lo + 1;
		const int w = width >= 5 ? 3 : width >= 3 ? width - 2 : width;
		const int a = lo + (width - w) / 2, z = a + w - 1;
		if (storeys != Storeys::Blank) {
			for (int x = a; x <= z; ++x)
				for (int y = 1; y <= 3; ++y) {
					m.clear(r, x, 0, y);
					m.put(r, x, 1, y, joined(GRAY_STAINED_GLASS_PANE));
				}
		}
		if (storeys == Storeys::Arched) {
			arched_window(m, r, a, z, 7, 13);
			square_window(m, r, a, z, 17, 20, true);
		} else if (storeys == Storeys::Three) {
			square_window(m, r, a, z, 7, 9, false);
			square_window(m, r, a, z, 12, 15, false);
			square_window(m, r, a, z, 18, 20, true);
		}
	}
}

void engaged(Model &m, const Run &r, int along)
{
	for (int y = 0; y < SOCLE; ++y)
		m.put(r, along, -1, y, b(RUSTIC));
	m.put(r, along, -1, SOCLE, b(TRIM));
	for (int y = SOCLE + 1; y < ARCHITRAVE - 1; ++y)
		m.put(r, along, -1, y, b(RUSTIC));
	for (int y = ARCHITRAVE - 1; y < CORNICE; ++y)
		m.put(r, along, -1, y, b(TRIM));
}

void big_window(Model &m, const Run &r, int lo, int hi)
{
	for (int along = lo; along <= hi; ++along)
		for (int y = SOCLE + 1; y < ARCHITRAVE - 1; ++y)
			m.put(r, along, 1, y, double_slab(CUT_SANDSTONE_SLAB));
	const int mid = (lo + hi) / 2;
	arched_window(m, r, mid - 1, mid + 1, 15, 21);
	square_window(m, r, mid - 1, mid + 1, 7, 11, true);
}

void pediment(Model &m, const Run &r, int lo, int hi, int y0, int depth, int back_depth)
{
	const auto [left, right] = along_dirs(r);
	for (int k = 0;; ++k) {
		const int a = lo + 2 * k, z = hi - 2 * k;
		if (a > z)
			break;
		for (int d = depth; d <= back_depth; ++d)
			for (int along = a; along <= z; ++along) {
				const Part part = along == a || along == z		? slab(LIP)
								  : along == a + 1 && a + 1 < z ? stair(MOULDING, right)
								  : along == z - 1 && z - 1 > a ? stair(MOULDING, left)
																: b(TRIM);
				m.put(r, along, d, y0 + k, part);
			}
	}
}

void tower(Model &m, int x0, int x1, int z0, int z1);

void pavilion(Model &m, bool east)
{
	const auto mirror_x = [east](int x) { return east ? 2 * AXIS - x : x; };
	const auto span = [&](int a, int z) {
		return std::pair{
				std::min(mirror_x(a), mirror_x(z)), std::max(mirror_x(a), mirror_x(z))};
	};
	const Dir out = east ? Dir::E : Dir::W;
	const Dir back_dir = east ? Dir::W : Dir::E;
	const auto blank = [&](Run r) { wing(m, r, {r.from, r.to}, Storeys::Blank); };
	Run side{out, mirror_x(14), 6, 17};
	wing(m, side, {6, 7, 16, 17}, Storeys::Blank);
	big_window(m, side, 9, 14);
	auto [n0, n1] = span(19, 31);
	Run front{Dir::N, 0, n0, n1};
	const std::vector<int> pil{n0, n0 + 1, n1 - 1, n1};
	wing(m, front, pil, Storeys::Blank);
	big_window(m, front, n0 + 4, n1 - 4);
	for (int a : {6, 7, 16, 17})
		engaged(m, side, a);
	for (int a : pil)
		engaged(m, front, a);
	auto [a17, b18] = span(17, 18);
	blank({Dir::N, 3, a17, b18});
	blank({out, mirror_x(17), 3, 5});
	blank({out, mirror_x(19), 0, 2});
	auto [a14, b16] = span(14, 16);
	blank({Dir::N, 6, a14, b16});
	blank({Dir::S, 17, a14, b16});
	blank({back_dir, mirror_x(31), 0, 2});
	auto [a32, b33] = span(32, 33);
	blank({Dir::N, 3, a32, b33});
	tower(m, span(18, 32).first, span(18, 32).second, 4, 18);
}

void front_portal(Model &m)
{
	Run r{Dir::N, 3, 51, 69};
	const std::vector<int> pilasters{51, 52, 55, 56, 64, 65, 68, 69};
	wing(m, r, pilasters, Storeys::Three);
	for (int x = 58; x <= 62; ++x)
		for (int y = 1; y <= 15; ++y) {
			m.put(r, x, 1, y, joined(GRAY_STAINED_GLASS_PANE));
			if (y <= 3 || y == 15)
				m.clear(r, x, 0, y);
		}
	for (int x : {58, 62})
		m.put(r, x, 1, 15, double_slab(CUT_SANDSTONE_SLAB));
	for (int x : pilasters)
		engaged(m, r, x);
	pediment(m, r, 50, 70, CORNICE + 1, -1, 2);
}

void statue(Model &m, int x, int z)
{
	m.grid.set(x, CORNICE + 2, z, b(TRIM));
	m.grid.set(x, CORNICE + 3, z, joined(BALUSTER));
	m.grid.set(x, CORNICE + 4, z, joined(BALUSTER));
	m.grid.set(x, CORNICE + 5, z, b(RUSTIC));
}

void tower(Model &m, int x0, int x1, int z0, int z1)
{
	constexpr int top = 37;
	for (int x = x0; x <= x1; ++x)
		for (int z = z0; z <= z1; ++z) {
			const bool edge = x == x0 || x == x1 || z == z0 || z == z1;
			if (edge)
				for (int y = CORNICE + 2; y <= top; ++y)
					m.grid.set(x, y, z, double_slab(CUT_SANDSTONE_SLAB));
			else
				m.grid.set(x, top, z, b(DECK));
		}
	const std::array<Run, 4> runs{{{Dir::N, z0, x0, x1}, {Dir::S, z1, x0, x1},
			{Dir::W, x0, z0, z1}, {Dir::E, x1, z0, z1}}};
	for (const auto &r : runs) {
		const int n = r.to - r.from;
		for (int a = r.from; a <= r.to; ++a) {
			const int i = a - r.from;
			if (i == 0 || i == n)
				for (int y = CORNICE + 2; y <= top; ++y)
					m.put(r, a, 0, y, b(TRIM));
			m.put(r, a, 0, CORNICE + 2, b(RUSTIC));
			m.put(r, a, 0, top - 1, b(TRIM));
			m.put(r, a, -1, top, stair(MOULDING, back(r.out), true));
			m.put(r, a, -1, top + 1, slab(LIP));
			m.put(r, a, 0, top + 1, b(TRIM));
			const bool post = i == 0 || i == n || i == n / 2;
			m.put(r, a, 0, top + 2, post ? b(TRIM) : joined(BALUSTER));
			m.put(r, a, 0, top + 3, post ? joined(BALUSTER) : slab(LIP));
			const int w = i % 4;
			if (i >= 2 && i < n - 1 && w != 1) {
				for (int y = 31; y <= 34; ++y)
					m.put(r, a, 0, y, joined(GRAY_STAINED_GLASS_PANE));
				if (w == 3)
					m.put(r, a, 0, 35, joined(GRAY_STAINED_GLASS_PANE));
				m.put(r, a, -1, 30, slab(LIP, true));
			}
		}
	}
	const double cx = (x0 + x1 + 1) / 2.0, cz = (z0 + z1 + 1) / 2.0;
	for (int x = x0 + 1; x < x1; ++x)
		for (int z = z0 + 1; z < z1; ++z) {
			const double d = std::hypot(x + 0.5 - cx, z + 0.5 - cz);
			if (d < 5.0)
				m.grid.set(x, top + 1, z, b(LIGHT_GRAY_STAINED_GLASS));
			if (d < 2.5)
				m.grid.set(x, top + 2, z, b(LIGHT_GRAY_STAINED_GLASS));
		}
	statue(m, x0 - 1, z0 - 1);
	statue(m, x1 + 1, z0 - 1);
}

void towers(Model &m)
{
	tower(m, 18, 32, 4, 18);
	tower(m, 88, 102, 4, 18);
}

void courtyard(Model &m)
{
	constexpr int x0 = 46, x1 = 74, z0 = 28, z1 = 43;
	const std::array<Run, 4> runs{{{Dir::S, z0 - 1, x0, x1}, {Dir::N, z1 + 1, x0, x1},
			{Dir::E, x0 - 1, z0, z1}, {Dir::W, x1 + 1, z0, z1}}};
	for (const auto &r : runs)
		for (int a = r.from; a <= r.to; ++a) {
			const int bay = (a - r.from) % 4;
			for (int y = 0; y < DECK_Y; ++y) {
				const bool glazed = bay != 0 && y % 4 != 0 && y > 0 && y < 24;
				const Part p = (y == SOCLE || y == CORNICE) ? b(TRIM)
							   : glazed ? joined(GRAY_STAINED_GLASS_PANE)
										: double_slab(CUT_SANDSTONE_SLAB);
				m.put(r, a, 0, y, p);
			}
			m.put(r, a, 0, DECK_Y, b(TRIM));
			m.put(r, a, 0, DECK_Y + 1, joined(BALUSTER));
		}
}

void skylights(Model &m)
{
	constexpr std::array<std::array<int, 4>, 4> boxes{{{{35, 56, 7, 16}},
			{{64, 85, 7, 16}}, {{20, 32, 22, 48}}, {{88, 100, 22, 48}}}};
	for (const auto &box : boxes) {
		const auto [x0, x1, z0, z1] = box;
		for (int x = x0; x <= x1; ++x)
			for (int z = z0; z <= z1; ++z) {
				const bool rib = std::min(x - x0, x1 - x) % 4 == 0 ||
								 std::min(z - z0, z1 - z) % 4 == 0;
				m.grid.set(x, DECK_Y + 1, z, b(rib ? DECK : LIGHT_GRAY_STAINED_GLASS));
				if (x > x0 && x < x1 && z > z0 && z < z1)
					m.grid.clear(x, DECK_Y, z);
			}
	}
}

void inscription(Model &m)
{
	constexpr char text[] = "DEM DEUTSCHEN VOLKE";
	constexpr int start = 69 - (sizeof(text) - 1) / 2;
	for (int i = 0; text[i]; ++i)
		if (text[i] != ' ')
			m.grid.set(7, ARCHITRAVE + 1, start + i, letter());
}

void dome(Model &m)
{
	const auto dome_height = [](double d) -> std::optional<double> {
		if (d > DOME_R)
			return std::nullopt;
		return DOME_BASE + DOME_H * std::sqrt(1.0 - std::pow(d / DOME_R, 2.0));
	};
	const auto inside = [&](double x, double y, double z) {
		const auto h = dome_height(std::hypot(x - DOME_X, z - DOME_Z));
		return h && y < *h;
	};
	const int x0 = static_cast<int>(DOME_X - DOME_R) - 1;
	const int x1 = static_cast<int>(DOME_X + DOME_R) + 1;
	const int z0 = static_cast<int>(DOME_Z - DOME_R) - 1;
	const int z1 = static_cast<int>(DOME_Z + DOME_R) + 1;
	const int top = DOME_BASE + static_cast<int>(DOME_H);
	constexpr std::array<std::pair<double, double>, 5> around{
			{{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {0, 0}}};
	for (int x = x0; x <= x1; ++x)
		for (int z = z0; z <= z1; ++z) {
			const double cx = x + 0.5, cz = z + 0.5;
			const double d = std::hypot(cx - DOME_X, cz - DOME_Z);
			if (d < DOME_R)
				m.grid.set(x, DECK_Y, z, b(d < 8.0 ? LIGHT_GRAY_STAINED_GLASS : DECK));
			for (int y = DOME_BASE; y <= top; ++y) {
				const double cy = y + 0.5;
				if (!inside(cx, cy, cz) || d < 4.0)
					continue;
				const bool skin =
						std::any_of(around.begin(), around.end(), [&](const auto &v) {
							return !inside(cx + v.first, cy, cz + v.second) ||
								   !inside(cx + v.first, cy + 1.0, cz + v.second);
						});
				if (!skin)
					continue;
				const double angle = std::atan2(cz - DOME_Z, cx - DOME_X);
				const double rib_step = 2.0 * std::numbers::pi / 24.0;
				const double off =
						std::abs(angle / rib_step - std::round(angle / rib_step)) *
						rib_step * d;
				const bool rib = off < 0.5;
				const bool ring = (y - DOME_BASE) % 4 == 0 || d < 5.0;
				m.grid.set(x, y, z, b(rib || ring ? FRAME : GLASS_BLOCK));
			}
		}
	const auto radius_at_height = [](double h) {
		const double t = std::clamp((h - DOME_BASE) / DOME_H, 0.0, 1.0);
		return DOME_R * std::sqrt(1.0 - t * t);
	};
	const double bottom = DOME_BASE + 0.5, platform = 46.0;
	for (int k = 0; k < 2; ++k)
		for (int i = 0; i <= 4000; ++i) {
			const double t = i / 4000.0, h = bottom + t * (platform - bottom);
			const double angle = k * std::numbers::pi + t * 2.2 * 2.0 * std::numbers::pi;
			for (double width : {1.2, 2.0, 2.8}) {
				const double radius = radius_at_height(h) - width;
				const int x =
						static_cast<int>(std::floor(DOME_X + radius * std::cos(angle)));
				const int z =
						static_cast<int>(std::floor(DOME_Z + radius * std::sin(angle)));
				const int y = static_cast<int>(std::floor(h));
				m.grid.set(x, y, z, slab(RAMP, h - std::floor(h) >= 0.5));
			}
		}
	for (int x = 40; x <= 80; ++x)
		for (int z = 49; z <= 89; ++z) {
			const double d = std::hypot(x + 0.5 - DOME_X, z + 0.5 - DOME_Z);
			if (d > 2.5 && d < radius_at_height(platform) - 1.0)
				m.grid.set(x, static_cast<int>(platform), z, slab(RAMP, true));
		}
	for (int y = DOME_BASE; y <= 47; ++y) {
		const double t = static_cast<double>(y - DOME_BASE) / 16.0;
		const double radius = y >= 46 ? 2.0 : 1.2 + t * 4.8;
		for (int x = 50; x <= 70; ++x)
			for (int z = 59; z <= 79; ++z) {
				const double d = std::hypot(x + 0.5 - DOME_X, z + 0.5 - DOME_Z);
				if (d <= radius && d > radius - 1.2)
					m.grid.set(x, y, z, b(MIRROR));
			}
	}
}

PalettizedSchematic finish(const Grid &grid)
{
	PalettizedSchematic out;
	using PaletteKey = std::tuple<std::uint16_t, Kind, Dir, bool, std::uint8_t>;
	std::map<PaletteKey, std::uint8_t> slots;
	int width = 0, length = 0;
	for (const auto &[cell, p] : grid.cells) {
		auto [x, y, z] = cell;
		std::uint8_t mask = 0;
		if (p.kind == Kind::Joined) {
			constexpr std::array<std::pair<int, int>, 4> delta{
					{{0, -1}, {1, 0}, {0, 1}, {-1, 0}}};
			for (std::size_t i = 0; i < delta.size(); ++i) {
				const auto neighbour =
						grid.get(x + delta[i].first, y, z + delta[i].second);
				if (neighbour && (neighbour->kind == Kind::Block ||
										 neighbour->kind == Kind::Double ||
										 neighbour->kind == Kind::Joined))
					mask |= 1U << i;
			}
		}
		auto [it, inserted] =
				slots.try_emplace(PaletteKey{p.block.id(), p.kind, p.dir, p.top, mask},
						static_cast<std::uint8_t>(out.palette.size()));
		if (inserted) {
			BlockWithProperties state = BlockWithProperties::simple(p.block);
			if (p.kind == Kind::Slab)
				state = structure_kit::with_prop(
						p.block, "type", p.top ? "top" : "bottom");
			else if (p.kind == Kind::Double)
				state = structure_kit::with_prop(p.block, "type", "double");
			else if (p.kind == Kind::Stair)
				state = create_stair_with_properties(p.block,
						p.dir == Dir::N	  ? StairFacing::North
						: p.dir == Dir::E ? StairFacing::East
						: p.dir == Dir::S ? StairFacing::South
										  : StairFacing::West,
						StairShape::Straight);
			else if (p.kind == Kind::Joined) {
				const bool n = mask & 1, e = mask & 2, s = mask & 4, w = mask & 8;
				state = p.block == BALUSTER
								? connected_blocks::connected_wall(p.block, n, s, e, w)
								: connected_blocks::connected_fence(p.block, n, s, e, w);
			} else if (p.kind == Kind::Trapdoor)
				state = structure_kit::with_props(p.block,
						{{"facing", "west"}, {"half", "bottom"}, {"open", "true"}});
			out.palette.push_back(std::move(state));
		}
		out.voxels.push_back({static_cast<std::int16_t>(x), static_cast<std::int16_t>(y),
				static_cast<std::int16_t>(z), it->second});
		width = std::max(width, x + 1);
		length = std::max(length, z + 1);
	}
	out.width = width;
	out.length = length;
	return out;
}
} // namespace

PalettizedSchematic build()
{
	Model m;
	// Main roof deck, north half, before the perimeter details overwrite its edges.
	for (int x = 0; x <= 115; ++x)
		for (int z = 0; z <= 68; ++z)
			if ((x >= 17 && x <= 103 && z >= 4) || (x >= 51 && x <= 69 && z == 3))
				m.grid.set(x, DECK_Y, z, b(DECK));
	wing(m, {Dir::W, 17, 21, 52}, {21, 27, 33, 39, 45, 52}, Storeys::Arched);
	wing(m, {Dir::W, 17, 18, 20}, {18, 20}, Storeys::Blank);
	wing(m, {Dir::E, 103, 21, 54}, {21, 27, 33, 39, 45, 51, 54}, Storeys::Arched);
	wing(m, {Dir::E, 103, 18, 20}, {18, 20}, Storeys::Blank);
	wing(m, {Dir::N, 4, 34, 50}, {34, 39, 45, 50}, Storeys::Three);
	wing(m, {Dir::N, 4, 70, 86}, {70, 75, 81, 86}, Storeys::Three);
	front_portal(m);
	pavilion(m, false);
	pavilion(m, true);
	courtyard(m);
	skylights(m);
	// Glazed central hall beneath the dome.
	for (int x = 50; x <= 70; ++x)
		for (int z = 49; z <= 89; ++z) {
			const bool edge = x == 50 || x == 70 || z == 49 || z == 89;
			for (int y = 6; y < DECK_Y; ++y)
				if (edge && (y < 24 || y % 3 == 0))
					m.grid.set(x, y, z, joined(GRAY_STAINED_GLASS_PANE));
		}
	// The west portico: raised podium, broad flight, six Corinthian columns and pediment.
	for (int x = 8; x <= 16; ++x)
		for (int z = 53; z <= 68; ++z)
			for (int y = 0; y <= SOCLE; ++y)
				m.grid.set(x, y, z, b(y % 2 == 0 ? RUSTIC : TRIM));
	for (int x = 2; x <= 7; ++x)
		for (int z = 55; z <= 68; ++z) {
			for (int y = 0; y < x - 2; ++y)
				m.grid.set(x, y, z, b(TRIM));
			m.grid.set(x, x - 2, z, stair(MOULDING, Dir::E));
		}
	for (int x = 4; x <= 7; ++x)
		for (int z = 53; z <= 54; ++z) {
			for (int y = 0; y <= SOCLE; ++y)
				m.grid.set(x, y, z, b(RUSTIC));
			m.grid.set(x, SOCLE + 1, z, slab(LIP));
		}
	for (int z : {53, 59, 65})
		for (int x : {8, 15}) {
			for (int dx = 0; dx <= 1; ++dx)
				for (int dz = 0; dz <= 1; ++dz) {
					const int cx = x + dx, cz = z + dz;
					m.grid.set(cx, SOCLE + 1, cz, b(TRIM));
					for (int y = SOCLE + 2; y < ARCHITRAVE - 2; ++y)
						m.grid.set(cx, y, cz, b(RUSTIC));
					m.grid.set(cx, ARCHITRAVE - 2, cz, b(TRIM));
					m.grid.set(cx, ARCHITRAVE - 1, cz, b(TRIM));
				}
		}
	for (int z = 53; z <= 68; ++z)
		for (int y = SOCLE + 1; y < ARCHITRAVE; ++y)
			m.grid.set(17, y, z,
					z >= 61 && y < ARCHITRAVE - 2 ? joined(GRAY_STAINED_GLASS_PANE)
												  : double_slab(CUT_SANDSTONE_SLAB));
	for (int x = 9; x <= 16; ++x)
		for (int z = 53; z <= 68; ++z)
			m.grid.set(x, ARCHITRAVE - 1, z, b(TRIM));
	for (int x = 8; x <= 17; ++x)
		for (int z = 53; z <= 68; ++z) {
			m.grid.set(x, ARCHITRAVE, z, b(TRIM));
			m.grid.set(x, ARCHITRAVE + 1, z, b(TRIM));
			m.grid.set(x, CORNICE, z, b(TRIM));
		}
	// Pediment gable, rising a block every two cells, with a roof behind it.
	for (int k = 0; k <= 8; ++k) {
		const int lo = 52 + 2 * k, hi = 85 - 2 * k, y = CORNICE + 1 + k;
		if (lo > hi)
			break;
		for (int z = lo; z <= hi; ++z)
			for (int x = 7; x <= 15; ++x)
				m.grid.set(x, y, z, b((z == lo || z == hi) ? LIP : TRIM));
	}
	for (int x = 17; x <= 35; ++x)
		for (int z = 50; z <= 68; ++z) {
			const bool edge = x == 17 || x == 35 || z == 50;
			if (edge) {
				for (int y = CORNICE + 1; y <= 34; ++y)
					m.grid.set(x, y, z, double_slab(CUT_SANDSTONE_SLAB));
				m.grid.set(x, 35, z, b(TRIM));
			} else {
				m.grid.set(
						x, 35, z, b((x + z) % 4 == 0 ? DECK : LIGHT_GRAY_STAINED_GLASS));
			}
		}
	// East entrance and the rooftop restaurant.
	for (int z = 55; z <= 68; ++z)
		for (int y = 0; y <= 30; ++y) {
			const bool opening = z >= 66 && y <= 16;
			if (opening)
				m.grid.set(111, y, z, joined(GRAY_STAINED_GLASS_PANE));
			else if (y < SOCLE || y >= CORNICE + 2)
				m.grid.set(111, y, z, b(RUSTIC));
		}
	for (int x = 81; x <= 101; ++x)
		for (int z = 60; z <= 68; ++z) {
			const bool edge = x == 81 || x == 101 || z == 60;
			for (int y = DECK_Y + 1; y <= 34; ++y)
				if (edge) {
					const bool post = ((x - 81) % 4 == 0 && z == 60) || (z - 60) % 4 == 0;
					m.grid.set(x, y, z, b(post ? DECK : GLASS_BLOCK));
				}
			m.grid.set(x, 35, z, slab(SMOOTH_STONE_SLAB));
		}
	towers(m);
	// Mirror the north plan to the south; add the complete dome after mirroring.
	std::vector<std::pair<Cell, Part>> half(m.grid.cells.begin(), m.grid.cells.end());
	for (const auto &[cell, p] : half) {
		auto [x, y, z] = cell;
		if (2 * z < MIRROR_SUM) {
			Part q = p;
			if (q.kind == Kind::Stair || q.kind == Kind::Trapdoor)
				q.dir = flip(q.dir);
			m.grid.set(x, y, MIRROR_SUM - z + SHIFT_Z, q);
			m.grid.clear(x, y, z);
		}
	}
	inscription(m);
	dome(m);
	// Shift the retained north half one row to make room for its outer cornice.
	Grid shifted;
	for (const auto &[cell, p] : m.grid.cells) {
		auto [x, y, z] = cell;
		shifted.set(x, y, z + SHIFT_Z, p);
	}
	m.grid = std::move(shifted);
	return finish(m.grid);
}
} // namespace arnis::structures::reichstag
