#include "sydney_opera_house.h"

#include "../block_definitions.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace arnis::structures::sydney_opera_house
{
namespace
{
using namespace block_definitions;
constexpr double RADIUS = 75.2;
constexpr int ORIGIN_X = 100, ORIGIN_Z = 80;
constexpr int SEAWALL = -3, DECK = 10;
constexpr int MIN_X = -100, MAX_X = 64, MIN_Z = -80, MAX_Z = 146;
constexpr std::array<std::pair<double, double>, 41> LAND{{{-84.8, 123.1}, {-40.3, 133.6},
		{-1.0, 143.0}, {3.1, 125.8}, {8.8, 103.2}, {20.0, 98.1}, {21.0, 94.4},
		{24.4, 94.4}, {37.1, 37.5}, {40.0, 24.2}, {53.1, 6.9}, {60.4, -24.0},
		{56.4, -24.8}, {51.8, -44.3}, {49.2, -50.6}, {45.3, -57.0}, {40.9, -61.8},
		{36.0, -65.9}, {31.0, -68.9}, {23.8, -71.7}, {13.2, -74.6}, {4.1, -76.3},
		{-4.2, -76.9}, {-10.2, -76.7}, {-18.1, -75.7}, {-24.0, -74.0}, {-36.3, -70.1},
		{-44.6, -67.4}, {-46.4, -66.4}, {-51.3, -67.7}, {-56.2, -69.1}, {-58.9, -70.0},
		{-60.8, -70.3}, {-62.8, -70.4}, {-63.8, -69.5}, {-64.9, -68.3}, {-65.9, -64.3},
		{-68.6, -52.8}, {-83.2, 8.3}, {-97.2, 70.4}, {-91.5, 121.5}}};
constexpr std::array<std::pair<double, double>, 57> PODIUM{{{-74.6, 80.8}, {-71.7, 68.8},
		{-69.8, 60.9}, {-68.6, 55.8}, {-63.2, 32.9}, {-59.4, 16.5}, {-58.5, 12.8},
		{-56.2, 3.0}, {-56.4, 1.6}, {-56.9, -0.8}, {-57.4, -3.1}, {-59.2, -12.8},
		{-56.1, -24.6}, {-54.4, -31.2}, {-59.6, -32.3}, {-57.7, -40.2}, {-57.5, -41.4},
		{-57.2, -42.4}, {-55.3, -50.9}, {-51.1, -52.4}, {-44.3, -53.7}, {-38.7, -54.6},
		{-32.1, -55.1}, {-25.4, -54.9}, {-19.1, -54.2}, {-8.9, -51.8}, {-0.7, -48.9},
		{-0.1, -45.1}, {1.1, -38.3}, {1.8, -29.8}, {-1.7, -29.3}, {-0.7, -22.2},
		{0.2, -15.3}, {4.7, -14.0}, {19.6, -33.7}, {22.9, -33.3}, {27.4, -33.1},
		{33.8, -31.7}, {38.6, -29.8}, {43.5, -27.5}, {47.7, -24.9}, {51.1, -22.5},
		{54.5, -18.7}, {47.7, 10.0}, {38.3, 23.2}, {24.1, 82.8}, {21.0, 94.4},
		{20.0, 98.1}, {18.2, 105.4}, {8.8, 103.2}, {5.3, 118.1}, {3.1, 125.8},
		{-36.5, 116.4}, {-45.4, 114.3}, {-76.9, 106.9}, {-80.7, 106.0}, {-79.0, 99.4}}};
constexpr std::array<std::pair<double, double>, 4> STEPS{
		{{-80.5, 105.0}, {3.3, 124.8}, {-1.0, 143.0}, {-84.8, 123.1}}};

enum class Mouth : std::uint8_t
{
	Glazed,
	Recessed,
	Covered
};
struct Shell
{
	std::array<double, 3> tip, back;
	std::array<std::pair<double, double>, 2> feet;
	Mouth mouth;
	std::size_t hall;
};
constexpr std::size_t CONCERT_HALL = 0, THEATRE = 1, RESTAURANT = 2;
constexpr std::size_t A4 = 0, A3 = 1, A2 = 2, A1 = 3, B4 = 4, B3 = 5, B2 = 6, B1 = 7,
					  C2 = 8, C1 = 9;
constexpr std::array<Shell, 10> SHELLS{
		{{{-27.3, 38.0, -51.9}, {-28.35, 33.5, -25.0}, {{{-51.9, -34.7}, {-4.1, -33.0}}},
				 Mouth::Glazed, CONCERT_HALL},
				{{-28.2, 50.0, -27.8}, {-29.05, 45.0, -4.3},
						{{{-55.6, -13.3}, {-1.5, -12.5}}}, Mouth::Covered, CONCERT_HALL},
				{{-28.85, 64.0, -9.9}, {-30.35, 31.0, 33.35},
						{{{-54.3, 8.0}, {-4.8, 9.7}}}, Mouth::Covered, CONCERT_HALL},
				{{-31.8, 40.0, 72.55}, {-30.55, 30.0, 37.9},
						{{{-46.4, 57.4}, {-16.1, 58.5}}}, Mouth::Recessed, CONCERT_HALL},
				{{39.15, 36.0, -27.75}, {30.95, 31.0, -9.75},
						{{{16.2, -22.5}, {50.3, -7.1}}}, Mouth::Glazed, THEATRE},
				{{31.35, 44.0, -10.6}, {24.25, 44.0, 5.0}, {{{7.0, -7.6}, {46.6, 8.0}}},
						Mouth::Covered, THEATRE},
				{{25.5, 55.0, 2.35}, {11.2, 29.0, 33.85}, {{{2.4, 7.1}, {37.1, 22.9}}},
						Mouth::Covered, THEATRE},
				{{-1.25, 34.0, 61.25}, {9.6, 29.0, 37.4}, {{{-6.8, 46.6}, {13.4, 55.7}}},
						Mouth::Recessed, THEATRE},
				{{-51.85, 23.0, 60.1}, {-55.45, 19.0, 75.35},
						{{{-64.55, 68.3}, {-44.0, 72.5}}}, Mouth::Glazed, RESTAURANT},
				{{-61.7, 25.0, 101.65}, {-55.45, 19.0, 75.35},
						{{{-71.0, 80.5}, {-44.2, 86.0}}}, Mouth::Recessed, RESTAURANT}}};
constexpr std::array<std::pair<std::size_t, std::size_t>, 4> NESTED{
		{{A4, A3}, {A3, A2}, {B4, B3}, {B3, B2}}};
constexpr std::array<std::pair<std::size_t, std::size_t>, 3> BACK_TO_BACK{
		{{A2, A1}, {B2, B1}, {C2, C1}}};

enum class PartKind : std::uint8_t
{
	Block,
	Step
};
struct Part
{
	Block block;
	PartKind kind = PartKind::Block;
};
struct PartLess
{
	bool operator()(const Part &a, const Part &b) const
	{
		return std::tuple{a.kind, a.block.id()} < std::tuple{b.kind, b.block.id()};
	}
};
Part b(Block block)
{
	return {block};
}

enum class Layer : std::uint8_t
{
	HallWall,
	Ground,
	Infill,
	Mullion,
	Underside,
	Tiles,
	Pedestal
};
struct V
{
	double x, y, z;
	static V of(const std::array<double, 3> &a) { return {a[0], a[1], a[2]}; }
	V plus(V o) const { return {x + o.x, y + o.y, z + o.z}; }
	V minus(V o) const { return {x - o.x, y - o.y, z - o.z}; }
	V scale(double k) const { return {x * k, y * k, z * k}; }
	double dot(V o) const { return x * o.x + y * o.y + z * o.z; }
	V cross(V o) const
	{
		return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
	}
	double norm() const { return std::sqrt(dot(*this)); }
	V unit() const { return scale(1.0 / norm()); }
};
struct Half
{
	V foot, tip, back, centre, p, mouth_n, back_n, ridge_n, to_tip;
	double fan;
	V middle;
	Half(V f, V t, V bk);
	V arc(V a, V b, double s) const;
	V mouth(double s) const { return arc(foot, tip, s); }
	V back_edge(double s) const { return arc(foot, back, s); }
	V inset(V q) const
	{
		return centre.plus(q.minus(centre).scale((RADIUS - 0.9) / RADIUS));
	}
	V forward() const { return V{tip.x - back.x, 0.0, tip.z - back.z}.unit(); }
	std::pair<std::array<int, 3>, std::array<int, 3>> bounds() const;
};
V sphere_centre(V a, V b, V c)
{
	const V u = b.minus(a), w = c.minus(a), n = u.cross(w);
	const double nn = n.dot(n);
	const V circ = a.plus(
			n.cross(u).scale(w.dot(w)).plus(w.cross(n).scale(u.dot(u))).scale(0.5 / nn));
	const double h =
			std::sqrt(std::max(0.0, RADIUS * RADIUS - circ.minus(a).dot(circ.minus(a))));
	const V un = n.unit(), c1 = circ.plus(un.scale(h)), c2 = circ.minus(un.scale(h));
	return c1.y < c2.y ? c1 : c2;
}
Half::Half(V f, V t, V bk) : foot(f), tip(t), back(bk), centre(sphere_centre(f, t, bk))
{
	auto dir = [&](V q) { return q.minus(centre).unit(); };
	p = dir(foot);
	const V tv = dir(tip), bv = dir(back);
	auto toward = [](V n, V q) { return n.dot(q) < 0.0 ? n.scale(-1.0) : n; };
	const V axis{back.x - tip.x, 0.0, back.z - tip.z};
	ridge_n = toward(V{-axis.z, 0.0, axis.x}.unit(), foot.minus(tip));
	auto tangent = [&](V q) { return q.minus(p.scale(p.dot(q))).unit(); };
	to_tip = tangent(tv);
	const V to_back = tangent(bv);
	mouth_n = toward(p.cross(tv), bv);
	back_n = toward(p.cross(bv), tv);
	fan = std::acos(std::clamp(to_tip.dot(to_back), -1.0, 1.0));
	middle = p.plus(tv).plus(bv).unit();
}
V Half::arc(V a, V b, double s) const
{
	const V u = a.minus(centre), w = b.minus(centre);
	const double angle =
			std::acos(std::clamp(u.dot(w) / (u.norm() * w.norm()), -1.0, 1.0));
	if (angle < 1e-9)
		return a;
	const double k = 1.0 / std::sin(angle);
	return centre.plus(u.scale(std::sin((1.0 - s) * angle) * k))
			.plus(w.scale(std::sin(s * angle) * k));
}
std::pair<std::array<int, 3>, std::array<int, 3>> Half::bounds() const
{
	std::array<double, 3> lo{std::numeric_limits<double>::max(),
			std::numeric_limits<double>::max(), std::numeric_limits<double>::max()};
	std::array<double, 3> hi{std::numeric_limits<double>::lowest(),
			std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest()};
	auto grow = [&](V q) {
		const std::array<double, 3> c{q.x, q.y, q.z};
		for (std::size_t i = 0; i < 3; ++i) {
			lo[i] = std::min(lo[i], c[i]);
			hi[i] = std::max(hi[i], c[i]);
		}
	};
	for (int i = 0; i <= 12; ++i)
		for (int j = 0; j <= 12 - i; ++j) {
			const double u = i / 12.0, w = j / 12.0;
			const V q = foot.plus(tip.minus(foot).scale(u))
								.plus(back.minus(foot).scale(w))
								.minus(centre);
			grow(centre.plus(q.unit().scale(RADIUS)));
		}
	for (int i = 0; i <= 40; ++i) {
		const double s = i / 40.0;
		grow(mouth(s));
		grow(back_edge(s));
	}
	std::array<int, 3> ilo{}, ihi{};
	for (std::size_t i = 0; i < 3; ++i) {
		ilo[i] = static_cast<int>(std::floor(lo[i])) - 2;
		ihi[i] = static_cast<int>(std::ceil(hi[i])) + 2;
	}
	return {ilo, ihi};
}
std::array<Half, 2> split(const Shell &s)
{
	const V tip = V::of(s.tip), back = V::of(s.back);
	auto foot = [](auto p) { return V{p.first, DECK + 1.0, p.second}; };
	return {Half{foot(s.feet[0]), tip, back}, Half{foot(s.feet[1]), tip, back}};
}

struct CellHash
{
	std::size_t operator()(const std::pair<int, int> &p) const
	{
		const auto x = static_cast<std::uint64_t>(static_cast<std::uint32_t>(p.first));
		const auto z = static_cast<std::uint64_t>(static_cast<std::uint32_t>(p.second));
		return static_cast<std::size_t>(
				(x * 0x9E3779B185EBCA87ULL) ^ (z * 0xC2B2AE3D27D4EB4FULL));
	}
};
using Column = std::pair<int, int>;
struct Model
{
	std::map<std::tuple<int, int, int>, std::pair<Layer, Part>> cells;
	std::array<std::unordered_map<Column, int, CellHash>, 3> roofs;
	void put(int x, int y, int z, Layer layer, Part part)
	{
		auto [it, inserted] = cells.try_emplace({x, y, z}, layer, part);
		if (!inserted && layer >= it->second.first)
			it->second = {layer, part};
	}
	void roof(std::size_t hall, int x, int y, int z)
	{
		auto [it, inserted] = roofs[hall].try_emplace({x, z}, y);
		if (!inserted)
			it->second = std::min(it->second, y);
	}
};

template <typename Polygon>
bool inside(const Polygon &poly, double x, double z)
{
	bool odd = false;
	auto prev = poly.back();
	for (const auto &[x1, z1] : poly) {
		const auto [x2, z2] = prev;
		if ((z1 > z) != (z2 > z) && x < x1 + (z - z1) * (x2 - x1) / (z2 - z1))
			odd = !odd;
		prev = {x1, z1};
	}
	return odd;
}
bool podium_glass(int x, int z, int y);
void ground(Model &m)
{
	const auto [head, unused, step_b, a] = STEPS;
	(void)unused;
	const V along{step_b.first - a.first, 0.0, step_b.second - a.second};
	const V along_u = along.unit(), up{along_u.z, 0.0, -along_u.x};
	auto rise = [&](double x, double z) {
		return (x - a.first) * up.x + (z - a.second) * up.z;
	};
	const double run = rise(head.first, head.second);
	auto level = [&](int x, int z) -> std::optional<int> {
		const double cx = x + 0.5, cz = z + 0.5;
		if (!inside(LAND, cx, cz))
			return std::nullopt;
		if (inside(STEPS, cx, cz))
			return std::clamp(
					static_cast<int>(std::round(rise(cx, cz) / run * DECK)), 0, DECK);
		return inside(PODIUM, cx, cz) ? DECK : 0;
	};
	std::unordered_map<Column, int, CellHash> levels;
	for (int x = MIN_X; x < MAX_X; ++x)
		for (int z = MIN_Z; z < MAX_Z; ++z)
			if (auto y = level(x, z))
				levels.emplace(Column{x, z}, *y);
	constexpr std::array<Column, 4> dirs{{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};
	for (const auto &[cell, y] : levels) {
		const auto [x, z] = cell;
		std::array<std::optional<int>, 4> around_levels;
		for (std::size_t i = 0; i < dirs.size(); ++i) {
			auto it = levels.find({x + dirs[i].first, z + dirs[i].second});
			if (it != levels.end())
				around_levels[i] = it->second;
		}
		const bool shore = std::any_of(around_levels.begin(), around_levels.end(),
				[](const auto &v) { return !v; });
		int low = shore ? SEAWALL : y;
		if (!shore)
			for (const auto &v : around_levels)
				low = std::min(low, *v);
		const auto south = levels.find({x, z + 1});
		const Part top =
				y > 0 && south != levels.end() && south->second == y - 1
						? Part{POLISHED_GRANITE_STAIRS, PartKind::Step}
						: Part{y == 0 || y == DECK ? WHITE_TERRACOTTA : POLISHED_GRANITE};
		m.put(x, y, z, Layer::Ground, top);
		const int from = shore ? SEAWALL : low + 1;
		const bool facade = !shore && low == 0 && y == DECK;
		for (int wy = from; wy < y; ++wy) {
			int rem = (wy - from) % 4;
			if (rem < 0)
				rem += 4;
			const Block block = facade && podium_glass(x, z, wy) ? BROWN_STAINED_GLASS
								: wy < 0 || rem == 3			 ? POLISHED_GRANITE
																 : GRANITE;
			m.put(x, wy, z, Layer::Ground, b(block));
		}
		if (y == DECK && low < DECK - 2)
			m.put(x, DECK + 1, z, Layer::Ground, b(POLISHED_GRANITE));
	}
}
bool podium_glass(int x, int z, int y)
{
	if (z < -45 && x < -10)
		return y % 3 != 0;
	if (x < -50 && z > 0)
		return y >= 1 && y <= 3 && ((x + z) % 4 + 4) % 4 != 0;
	int mod = z % 18;
	if (mod < 0)
		mod += 18;
	return x > 20 && y >= 5 && y <= 6 && mod < 11;
}

using Cell3 = std::tuple<int, int, int>;
struct Cell3Hash
{
	std::size_t operator()(const Cell3 &c) const
	{
		const auto [x, y, z] = c;
		std::uint64_t h = static_cast<std::uint32_t>(x);
		h = (h ^ static_cast<std::uint32_t>(y)) * 0x9E3779B185EBCA87ULL;
		h = (h ^ static_cast<std::uint32_t>(z)) * 0xC2B2AE3D27D4EB4FULL;
		return static_cast<std::size_t>(h ^ (h >> 32));
	}
};
std::vector<Cell3> line_cells(V from, V to)
{
	const auto delta = to.minus(from);
	const auto steps =
			std::max<std::size_t>(2, static_cast<std::size_t>(delta.norm() * 2.5));
	std::vector<Cell3> out;
	for (std::size_t j = 0; j <= steps; ++j) {
		const V q = from.plus(delta.scale(static_cast<double>(j) / steps));
		const int x = static_cast<int>(std::floor(q.x));
		const int y = static_cast<int>(std::floor(q.y));
		const int z = static_cast<int>(std::floor(q.z));
		if (y > DECK)
			out.emplace_back(x, y, z);
	}
	return out;
}
void tiles(Model &m, const Half &h, std::size_t hall, double clear)
{
	constexpr double THICK = 1.8, RIB_EVERY = 10.0;
	const auto [lo, hi] = h.bounds();
	std::vector<std::pair<Cell3, V>> shell;
	for (int x = lo[0]; x <= hi[0]; ++x)
		for (int y = std::max(lo[1], DECK + 1); y <= hi[1]; ++y)
			for (int z = lo[2]; z <= hi[2]; ++z) {
				const V q{x + 0.5, y + 0.5, z + 0.5};
				const V d = q.minus(h.centre);
				const double r = d.norm();
				if (r > RADIUS || r < RADIUS - THICK)
					continue;
				const V u = d.scale(1.0 / r);
				if (u.dot(h.mouth_n) < 0.0 || u.dot(h.back_n) < 0.0 ||
						u.dot(h.middle) < 0.5 || q.minus(h.tip).dot(h.ridge_n) < -0.6)
					continue;
				shell.emplace_back(Cell3{x, y, z}, q);
			}
	std::unordered_set<Cell3, Cell3Hash> cells;
	for (const auto &[cell, q] : shell) {
		(void)q;
		cells.insert(cell);
	}
	double reach = 0.0;
	for (const auto &[cell, q] : shell) {
		(void)cell;
		reach = std::max(
				reach, RADIUS * std::sin(std::acos(std::clamp(
										q.minus(h.centre).unit().dot(h.p), -1.0, 1.0))));
	}
	const int ribs = std::max(3, static_cast<int>(std::round(h.fan * reach / RIB_EVERY)));
	const double rib_step = h.fan / ribs;
	constexpr std::array<Cell3, 6> neighbors{
			{{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}}};
	for (const auto &[cell, q] : shell) {
		const auto [x, y, z] = cell;
		const double r = q.minus(h.centre).norm();
		const V u = q.minus(h.centre).unit();
		const V along = u.minus(h.p.scale(h.p.dot(u))).unit();
		const double phi = std::acos(std::clamp(along.dot(h.to_tip), -1.0, 1.0));
		const double theta = std::acos(std::clamp(u.dot(h.p), -1.0, 1.0));
		const double width = RADIUS * std::sin(theta), arc = RADIUS * theta;
		const double nearest = std::round(phi / rib_step);
		const double off_rib = std::abs(phi - nearest * rib_step) * width;
		const double to_mouth = phi * width, to_back = (h.fan - phi) * width;
		bool outward = false, inward = false;
		for (const auto &n : neighbors) {
			const auto [dx, dy, dz] = n;
			const Cell3 adjacent{x + dx, y + dy, z + dz};
			if (cells.contains(adjacent))
				continue;
			const V nq{x + dx + 0.5, y + dy + 0.5, z + dz + 0.5};
			if (nq.minus(h.centre).norm() > r)
				outward = true;
			else
				inward = true;
		}
		Layer layer;
		Block block;
		if (inward && !outward) {
			const bool rib = off_rib < 0.9 || to_mouth < 1.2 || to_back < 1.2;
			layer = Layer::Underside;
			block = rib ? SMOOTH_SANDSTONE : SANDSTONE;
		} else if (q.minus(h.tip).dot(h.ridge_n) < 0.9 || to_mouth < 0.7 ||
				   to_back < 0.7) {
			layer = Layer::Tiles;
			block = SMOOTH_SANDSTONE;
		} else if (arc < 3.5) {
			layer = Layer::Tiles;
			block = SMOOTH_STONE;
		} else if (off_rib < 0.45) {
			layer = Layer::Tiles;
			block = CALCITE;
		} else {
			const double across = std::abs(phi - nearest * rib_step) * width;
			double rem = std::fmod(arc + 1.4 * across, 3.0);
			if (rem < 0.0)
				rem += 3.0;
			layer = Layer::Tiles;
			block = rem < 0.8 ? SMOOTH_QUARTZ : WHITE_CONCRETE;
		}
		m.put(x, y, z, layer, b(block));
		if (to_mouth >= clear)
			m.roof(hall, x, y, z);
	}
	const int fx = static_cast<int>(std::floor(h.foot.x)),
			  fz = static_cast<int>(std::floor(h.foot.z));
	for (const auto &[dx, dz] :
			{std::pair{-1, -1}, std::pair{-1, 0}, std::pair{0, -1}, std::pair{0, 0}})
		m.put(fx + dx, DECK + 1, fz + dz, Layer::Pedestal, b(SMOOTH_STONE));
}
template <typename A, typename B>
void infill(Model &m, std::size_t hall, A a, B b_edge)
{
	constexpr std::size_t N = 80;
	for (std::size_t i = 0; i <= N; ++i) {
		const double s = static_cast<double>(i) / N;
		const V p = a(s), q = b_edge(s);
		const V along = a(static_cast<double>(std::min(i + 1, N)) / N)
								.minus(a(static_cast<double>(i == 0 ? 0 : i - 1) / N));
		const V n = along.cross(q.minus(p));
		const bool steep = n.norm() > 1e-9 && std::abs(n.y) / n.norm() < 0.5;
		const Block block = steep ? BROWN_STAINED_GLASS : WHITE_CONCRETE;
		for (const auto &[x, y, z] : line_cells(p, q)) {
			m.put(x, y, z, Layer::Infill, b(block));
			m.roof(hall, x, y, z);
		}
	}
}
bool podium_contains(V q)
{
	return inside(PODIUM, q.x, q.z);
}
void glazing(Model &m, const Half &h, Mouth mouth)
{
	constexpr std::size_t N = 120;
	if (mouth == Mouth::Covered)
		return;
	const V fwd = h.forward();
	const double foot_y = DECK + 1.5;
	auto pane_points = [&](double s) {
		const V top = h.inset(h.mouth(s));
		const V foot{top.x, foot_y, top.z};
		if (mouth == Mouth::Glazed) {
			double lean = 0.12 * (top.y - foot_y);
			while (lean > 0.0 && !podium_contains(foot.plus(fwd.scale(lean))))
				lean -= 0.25;
			return std::pair{top, foot.plus(fwd.scale(std::max(lean, 0.0)))};
		}
		const V shift = fwd.scale(-4.0);
		return std::pair{top.plus(shift).minus(V{0.0, 1.0, 0.0}), foot.plus(shift)};
	};
	auto on_deck = [](const Cell3 &c) {
		const auto [x, y, z] = c;
		(void)y;
		return inside(PODIUM, x + 0.5, z + 0.5);
	};
	for (std::size_t i = 0; i <= N; ++i) {
		const auto [from, to] = pane_points(static_cast<double>(i) / N);
		for (const auto &cell : line_cells(from, to))
			if (on_deck(cell)) {
				auto [x, y, z] = cell;
				m.put(x, y, z, Layer::Infill, b(BROWN_STAINED_GLASS));
			}
	}
	if (mouth == Mouth::Glazed) {
		const double span = h.foot.minus(h.tip).norm();
		for (int k = 1; k < static_cast<int>(std::ceil(span / 4.0)); ++k) {
			const auto [from, to] = pane_points(k * 4.0 / span);
			for (const auto &cell : line_cells(from, to))
				if (on_deck(cell)) {
					auto [x, y, z] = cell;
					m.put(x, y, z, Layer::Mullion, b(BROWN_TERRACOTTA));
				}
		}
	}
}
void hall_walls(Model &m)
{
	constexpr int FOYER = 9;
	for (std::size_t hall = 0; hall < m.roofs.size(); ++hall) {
		auto roof = std::move(m.roofs[hall]);
		auto edge = [](const auto &cells, int x, int z) {
			return !cells.contains({x + 1, z}) || !cells.contains({x - 1, z}) ||
				   !cells.contains({x, z + 1}) || !cells.contains({x, z - 1});
		};
		for (const auto &[cell, low] : roof) {
			const auto [x, z] = cell;
			if (edge(roof, x, z))
				for (int y = DECK + 1; y < std::min(low, DECK + 46); ++y)
					m.put(x, y, z, Layer::HallWall, b(BROWN_STAINED_GLASS));
		}
		if (hall == RESTAURANT)
			continue;
		auto core = roof;
		for (int i = 0; i < FOYER; ++i) {
			std::vector<Column> rim;
			for (const auto &[cell, low] : core) {
				(void)low;
				if (edge(core, cell.first, cell.second))
					rim.push_back(cell);
			}
			for (const auto &cell : rim)
				core.erase(cell);
		}
		for (const auto &[cell, low] : core) {
			const auto [x, z] = cell;
			const int top = std::min(low - 4, DECK + 22);
			const int from = edge(core, x, z) ? DECK + 1 : top;
			for (int y = from; y <= top; ++y)
				m.put(x, y, z, Layer::HallWall, b(SPRUCE_PLANKS));
		}
	}
}
BlockWithProperties resolve(Part part)
{
	if (part.kind == PartKind::Block)
		return BlockWithProperties::simple(part.block);
	return create_stair_with_properties(
			part.block, StairFacing::North, StairShape::Straight);
}
PalettizedSchematic finish(Model &m)
{
	PalettizedSchematic out;
	std::map<Part, std::uint8_t, PartLess> slots;
	for (const auto &[cell, layered] : m.cells) {
		auto [x, y, z] = cell;
		const Part part = layered.second;
		auto [it, inserted] = slots.try_emplace(part, 0);
		if (inserted) {
			if (out.palette.size() >= 256)
				throw std::length_error("the Sydney Opera House uses few block states");
			it->second = static_cast<std::uint8_t>(out.palette.size());
			out.palette.push_back(resolve(part));
		}
		out.voxels.push_back({static_cast<std::int16_t>(x + ORIGIN_X),
				static_cast<std::int16_t>(y + GROUND),
				static_cast<std::int16_t>(z + ORIGIN_Z), it->second});
	}
	out.width = MAX_X - MIN_X;
	out.length = MAX_Z - MIN_Z;
	return out;
}
Model make_model()
{
	Model m;
	ground(m);
	std::vector<std::array<Half, 2>> halves;
	halves.reserve(SHELLS.size());
	for (const auto &shell : SHELLS)
		halves.push_back(split(shell));
	for (std::size_t i = 0; i < SHELLS.size(); ++i) {
		const double clear = SHELLS[i].mouth == Mouth::Recessed ? 5.0
							 : SHELLS[i].mouth == Mouth::Glazed ? 2.0
																: 0.0;
		for (const auto &half : halves[i])
			tiles(m, half, SHELLS[i].hall, clear);
	}
	for (const auto &[front, rear] : NESTED)
		for (std::size_t i = 0; i < 2; ++i)
			infill(
					m, SHELLS[front].hall,
					[&](double s) {
						return halves[front][i].inset(
								halves[front][i].back_edge(1.0 - s));
					},
					[&](double s) {
						return halves[rear][i].inset(halves[rear][i].mouth(1.0 - s));
					});
	for (const auto &[first, second] : BACK_TO_BACK)
		for (std::size_t i = 0; i < 2; ++i)
			infill(
					m, SHELLS[first].hall,
					[&](double s) {
						return halves[first][i].inset(halves[first][i].back_edge(s));
					},
					[&](double s) {
						return halves[second][i].inset(halves[second][i].back_edge(s));
					});
	for (std::size_t i = 0; i < SHELLS.size(); ++i)
		for (const auto &half : halves[i])
			glazing(m, half, SHELLS[i].mouth);
	hall_walls(m);
	return m;
}
} // namespace

PalettizedSchematic build()
{
	auto model = make_model();
	return finish(model);
}
} // namespace arnis::structures::sydney_opera_house
