#include "colosseum.h"

#include "../block_definitions.h"
#include "../element_processing/structure_kit.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <numbers>
#include <tuple>
#include <vector>

namespace arnis::structures::colosseum
{
namespace
{
using namespace block_definitions;
constexpr int WIDTH = 200, LENGTH = 176, TOP = 48;
constexpr double A = 94.0, B = 78.0, TILT_DEG = 20.0, BAYS = 80.0;
constexpr int HEIGHT = GROUND + TOP + 2;
constexpr std::size_t STEPS = 4096;
constexpr double RING1 = 2.7, AMB1 = 8.2, RING2 = 10.2, AMB2 = 14.4;
constexpr double RING3 = 16.4, UPPER = 28.4, RING4 = 30.2, PASSAGE = 33.5;
constexpr double LOWER = 48.4, PODIUM = 51.0, PIER = 2.2;
constexpr std::pair<double, double> NORTH{43.5, 76.5};
constexpr double VALADIER = 41.0, STERN = 79.5, DECK = 20.0;
constexpr std::pair<double, double> UPPER_SLOPE{50.0, 66.0};
constexpr std::array<std::pair<double, double>, 2> LOWER_SLOPES{
		{{53.0, 59.0}, {61.0, 67.0}}};

enum class Kind : std::uint8_t
{
	Block,
	Haunch,
	SlabTop,
	SlabBottom
};
struct Part
{
	Block block;
	Kind kind = Kind::Block;
	std::uint8_t dir = 0;
};
struct PartLess
{
	bool operator()(const Part &a, const Part &b) const
	{
		return std::tuple{a.block.id(), a.kind, a.dir} <
			   std::tuple{b.block.id(), b.kind, b.dir};
	}
};
Part b(Block block)
{
	return {block};
}
Part haunch(Block block, std::uint8_t dir)
{
	return {block, Kind::Haunch, dir};
}

struct Spot
{
	double d = 0, bay_pos = 0;
	std::pair<double, double> tangent{};
	double bay = 0, u = 0, v = 0;
	double off() const { return (bay_pos - std::round(bay_pos)) * bay; }
	int arch() const
	{
		return ((static_cast<int>(std::llround(bay_pos)) % 80) + 80) % 80;
	}
	double off_pier() const { return bay / 2.0 - std::abs(off()); }
	double half_arch() const { return (bay - PIER) / 2.0; }
	bool standing() const { return bay_pos >= NORTH.first && bay_pos <= NORTH.second; }
	bool valadier() const { return bay_pos >= VALADIER && bay_pos < NORTH.first; }
	bool stern() const { return bay_pos > NORTH.second && bay_pos < STERN; }
};

struct Oval
{
	std::vector<double> arc;
	double perimeter = 0, cosine = 1, sine = 0;
	Oval()
	{
		auto speed = [](double t) {
			return std::sqrt(A * A * std::sin(t) * std::sin(t) +
							 B * B * std::cos(t) * std::cos(t));
		};
		const double h = 2.0 * std::numbers::pi / STEPS;
		arc.reserve(STEPS + 1);
		arc.push_back(0.0);
		for (std::size_t i = 0; i < STEPS; ++i) {
			const double t = i * h;
			perimeter += h / 6.0 * (speed(t) + 4.0 * speed(t + h / 2.0) + speed(t + h));
			arc.push_back(perimeter);
		}
		const double angle = TILT_DEG * std::numbers::pi / 180.0;
		sine = std::sin(angle);
		cosine = std::cos(angle);
	}
	double bay_of(double t) const
	{
		double f = std::fmod(t, 2.0 * std::numbers::pi);
		if (f < 0)
			f += 2.0 * std::numbers::pi;
		f = f / (2.0 * std::numbers::pi) * STEPS;
		const auto i = std::min(static_cast<std::size_t>(f), STEPS - 1);
		const double s = arc[i] + (arc[i + 1] - arc[i]) * (f - i);
		return s / perimeter * BAYS;
	}
	double t_of(double bay) const
	{
		bay = std::fmod(bay, BAYS);
		if (bay < 0)
			bay += BAYS;
		const double s = bay / BAYS * perimeter;
		auto it = std::upper_bound(arc.begin(), arc.end(), s);
		const auto i = static_cast<std::size_t>(std::clamp<std::ptrdiff_t>(
				it - arc.begin() - 1, 0, static_cast<std::ptrdiff_t>(STEPS - 1)));
		const double f = (s - arc[i]) / (arc[i + 1] - arc[i]);
		return (i + f) / STEPS * (2.0 * std::numbers::pi);
	}
	std::pair<double, double> model(double u, double v) const
	{
		return {CX + u * cosine - v * sine, CZ + u * sine + v * cosine};
	}
	std::pair<double, double> point(double bay, double d) const
	{
		const double t = t_of(bay);
		const double nu = B * std::cos(t), nv = A * std::sin(t);
		const double n = std::hypot(nu, nv);
		return model(A * std::cos(t) - nu / n * d, B * std::sin(t) - nv / n * d);
	}
	Spot locate(double x, double z) const
	{
		const double px = x - CX, pz = z - CZ;
		const double u = px * cosine + pz * sine;
		const double v = -px * sine + pz * cosine;
		auto dist2 = [u, v](double t) {
			return std::pow(A * std::cos(t) - u, 2) + std::pow(B * std::sin(t) - v, 2);
		};
		double t = 0, best = std::numeric_limits<double>::infinity();
		for (int i = 0; i < 256; ++i) {
			const double candidate = i / 256.0 * 2.0 * std::numbers::pi;
			const double d2 = dist2(candidate);
			if (d2 < best)
				best = d2, t = candidate;
		}
		for (int i = 0; i < 6; ++i) {
			const auto [s, c] = std::pair{std::sin(t), std::cos(t)};
			const double g = (A * c - u) * (-A * s) + (B * s - v) * (B * c);
			const double dg = A * A * s * s + B * B * c * c + (A * c - u) * (-A * c) +
							  (B * s - v) * (-B * s);
			if (std::abs(dg) < 1e-9)
				break;
			t -= g / dg;
		}
		const double s = std::sin(t), c = std::cos(t);
		const bool inside = std::pow(u / A, 2) + std::pow(v / B, 2) < 1.0;
		const double dist = std::sqrt(dist2(t));
		const double speed = std::sqrt(A * A * s * s + B * B * c * c);
		const double curvature = A * B / std::pow(speed, 3);
		const double tu = -A * s / speed, tv = B * c / speed;
		return {inside ? dist : -dist, bay_of(t),
				{tu * cosine - tv * sine, tu * sine + tv * cosine},
				perimeter / BAYS *
						std::max(0.05, 1.0 - (inside ? dist : -dist) * curvature),
				u, v};
	}
};

std::uint32_t hash(int a, std::uint32_t salt)
{
	std::uint32_t h = static_cast<std::uint32_t>(a) * 0x9E3779B1U ^ salt * 0x85EBCA6BU;
	h ^= h >> 15;
	h *= 0x2C1B3C6DU;
	return h ^ (h >> 13);
}
int envelope(double bay)
{
	if (bay >= NORTH.first && bay <= NORTH.second)
		return TOP;
	if (bay > NORTH.second && bay < STERN)
		return static_cast<int>(std::ceil(TOP * (STERN - bay) / (STERN - NORTH.second)));
	if (bay >= VALADIER && bay < NORTH.first) {
		if (bay >= 43.0)
			return 35 + static_cast<int>((bay - 43.0) / 0.5 * 13.0);
		if (bay >= 42.2)
			return 34;
		if (bay >= 41.6)
			return 22;
		return 10;
	}
	return 0;
}
int ring_top(double bay, int north, int south)
{
	return std::max(south, std::min(north, envelope(bay) - (TOP - north)));
}
int ring2_south(int arch)
{
	const auto n = hash(arch, 2) % 10;
	const int step = n == 0 ? 3 : n == 1 || n == 2 ? 1 : 0;
	return 31 - step - ((arch >= 22 && arch < 34) ? 2 : 0);
}
int ring3_south(int arch)
{
	return 23 + hash(arch, 3) % 4;
}

struct Model
{
	Oval oval;
	std::vector<std::uint16_t> cells =
			std::vector<std::uint16_t>(WIDTH * LENGTH * HEIGHT);
	std::vector<Part> parts;
	std::map<Part, std::uint16_t, PartLess> slots;
	static std::optional<std::size_t> index(int x, int layer, int z)
	{
		const int y = layer + GROUND;
		if (x < 0 || x >= WIDTH || z < 0 || z >= LENGTH || y < 0 || y >= HEIGHT)
			return std::nullopt;
		return static_cast<std::size_t>((y * LENGTH + z) * WIDTH + x);
	}
	void set(int x, int layer, int z, Part part)
	{
		auto i = index(x, layer, z);
		if (!i)
			return;
		auto [it, inserted] =
				slots.try_emplace(part, static_cast<std::uint16_t>(parts.size() + 1));
		if (inserted)
			parts.push_back(part);
		cells[*i] = it->second;
	}
	void fill(int x, int z, int from, int to, Part part)
	{
		for (int y = from; y <= to; ++y)
			set(x, y, z, part);
	}
	std::pair<int, int> cell(double bay, double d) const
	{
		auto [x, z] = oval.point(bay, d);
		return {static_cast<int>(std::floor(x)), static_cast<int>(std::floor(z))};
	}
};

void pavement(Model &m, int x, int z, const Spot &s)
{
	const int top = s.d >= -2.0 ? 0 : static_cast<int>(std::floor(s.d + 2.0));
	m.fill(x, z, -4, top - 1, b(STONE_BRICKS));
	m.set(x, top, z, b(SMOOTH_STONE));
}
void bands(Model &m, int x, int z, int top)
{
	for (int y : {9, 10, 21, 22, 33, 34, 47, 48})
		if (y <= top)
			m.set(x, y, z, b(SMOOTH_SANDSTONE));
}
Part haunch(const Spot &s, Block stair, Block plain)
{
	const double sign = std::copysign(1.0, s.off());
	const double tx = s.tangent.first * sign, tz = s.tangent.second * sign;
	const double big = std::max(std::abs(tx), std::abs(tz));
	const double small = std::min(std::abs(tx), std::abs(tz));
	if (small > big * 0.58)
		return b(plain);
	const int dir =
			std::abs(tx) >= std::abs(tz) ? (tx > 0.0 ? 1 : 3) : (tz > 0.0 ? 2 : 0);
	return {stair, Kind::Haunch, static_cast<std::uint8_t>(dir)};
}
void outer_wall(Model &m, int x, int z, const Spot &s)
{
	const double a = std::abs(s.off()), hw = s.half_arch();
	const bool face = s.d < 1.0, brick = s.valadier();
	const int arch = s.arch(), top = envelope(s.bay_pos);
	for (int y = 1; y <= top; ++y) {
		bool open = false;
		std::optional<double> narrow;
		switch (y) {
		case 1:
		case 2:
		case 3:
		case 4:
		case 5:
		case 6:
		case 12:
		case 13:
		case 14:
		case 15:
		case 16:
		case 24:
		case 25:
		case 26:
		case 27:
		case 28:
			open = a < hw;
			break;
		case 11:
		case 23:
			open = !face && a < hw;
			break;
		case 7:
			open = a < 1.42;
			narrow = hw;
			break;
		case 17:
			open = a < 1.3;
			narrow = hw;
			break;
		case 29:
			open = a < 1.0;
			narrow = hw;
			break;
		case 36:
			open = arch % 2 == 0 && a < 0.55;
			break;
		case 39:
		case 40:
			open = arch % 2 == 1 && a < 1.0;
			break;
		}
		const bool band =
				y == 9 || y == 10 || y == 21 || y == 22 || y == 33 || y == 34 || y >= 47;
		const Block fill = band ? SMOOTH_SANDSTONE : brick ? BRICK : SANDSTONE;
		if (open) {
			if (brick && !face)
				m.set(x, y, z, b(BRICK));
			continue;
		}
		Part part = b(fill);
		if (narrow && face && a < *narrow && !brick)
			part = haunch(s, SMOOTH_SANDSTONE_STAIRS, SANDSTONE);
		m.set(x, y, z, part);
	}
	if (top == TOP && face && s.off_pier() < 0.5)
		for (int y = 37; y <= 46; ++y)
			m.set(x, y, z, b(SMOOTH_SANDSTONE));
}
void ring2(Model &m, int x, int z, const Spot &s)
{
	const int top = ring_top(s.bay_pos, 47, ring2_south(s.arch()));
	const double a = std::abs(s.off()), hw = s.half_arch();
	const bool exposed = !s.standing() && !s.valadier() && !s.stern();
	const bool face = exposed && s.d < AMB1 + 1.0;
	for (int y = 1; y <= top; ++y) {
		bool open = false;
		std::optional<double> narrow;
		if ((y >= 1 && y <= 6) || (y >= 12 && y <= 16))
			open = a < hw;
		else if (y == 7 || y == 17) {
			open = a < 1.4;
			narrow = hw;
		} else if (y == 11)
			open = !face && a < hw;
		else if (y >= 23 && y <= 28 && top > 34)
			open = a < hw;
		else if (y == 29 && top > 34)
			open = a < 1.0;
		else if (y == 25 || y == 26)
			open = a < 1.0;
		else if (y >= 35 && y <= 40)
			open = a < 1.0;
		if (open)
			continue;
		Part part = b(exposed && y > 18 ? BRICK : SMOOTH_SANDSTONE);
		if (narrow && face && a < *narrow)
			part = haunch(s, SMOOTH_SANDSTONE_STAIRS, SMOOTH_SANDSTONE);
		m.set(x, y, z, part);
	}
}
void ring3(Model &m, int x, int z, const Spot &s)
{
	const int top = ring_top(s.bay_pos, 36, ring3_south(s.arch()));
	const double a = std::abs(s.off()), hw = s.half_arch();
	for (int y = 1; y <= top; ++y) {
		const bool open =
				((y >= 1 && y <= 6) || (y >= 12 && y <= 16) || (y >= 24 && y <= 28))
						? a < hw
				: (y == 7 || y == 17 || y == 29) ? a < 1.3
												 : false;
		if (!open)
			m.set(x, y, z, b(y >= 11 && a < hw - 0.4 ? MUD_BRICKS : SMOOTH_SANDSTONE));
	}
}
int decay(int arch, std::uint32_t salt)
{
	switch (hash(arch, salt) % 8) {
	case 0:
		return 4;
	case 1:
	case 2:
		return 2;
	case 3:
		return 1;
	default:
		return 0;
	}
}
double tier(const Spot &s, std::pair<double, double> span, std::pair<int, int> heights)
{
	const double f =
			std::clamp((s.d - span.first) / (span.second - span.first), 0.0, 1.0);
	return heights.first - f * (heights.first - heights.second);
}
void wedge(Model &m, int x, int z, const Spot &s, std::pair<double, double> span,
		std::pair<int, int> heights, bool vault)
{
	const int top = static_cast<int>(std::lround(tier(s, span, heights)));
	if (s.off_pier() < 0.21 * s.bay)
		m.fill(x, z, 1, top, b(MUD_BRICKS));
	else if (vault && s.d < span.first + 1.6 && top > 6)
		m.fill(x, z, top - 3, top - 1, b(MUD_BRICKS));
}
void slope(Model &m, int x, int z, const Spot &s, std::pair<double, double> bays,
		std::pair<double, double> span, std::pair<int, int> heights)
{
	const double h = tier(s, span, heights);
	const int top = static_cast<int>(std::floor(h));
	m.fill(x, z, 1, top, b(SMOOTH_STONE));
	const double side = std::min(s.bay_pos - bays.first, bays.second - s.bay_pos) * s.bay;
	if (s.d < span.first + 0.8 || side < 0.8)
		m.set(x, top + 1, z, b(SMOOTH_STONE));
	else if (h - std::floor(h) >= 0.5)
		m.set(x, top + 1, z, {SMOOTH_STONE_SLAB, Kind::SlabBottom});
}
void upper_cavea(Model &m, int x, int z, const Spot &s)
{
	if (s.bay_pos >= UPPER_SLOPE.first && s.bay_pos < UPPER_SLOPE.second) {
		slope(m, x, z, s, UPPER_SLOPE, {RING3, UPPER}, {28, 14});
		return;
	}
	const int high = ring_top(s.bay_pos, 30, 21) - decay(s.arch(), 7);
	wedge(m, x, z, s, {RING3, UPPER}, {high, 13}, true);
}
void ring4(Model &m, int x, int z, const Spot &s)
{
	const double half = s.bay_pos * 2.0;
	const bool door = std::abs((half - std::floor(half) - 0.5) * s.bay / 2.0) < 0.7;
	const bool window = std::abs(s.off()) < 0.7;
	const int top =
			s.bay_pos >= UPPER_SLOPE.first && s.bay_pos < UPPER_SLOPE.second ? 15 : 13;
	for (int y = 1; y <= top; ++y) {
		const bool open = (y >= 1 && y <= 5 && door) || (y >= 8 && y <= 10 && window);
		if (!open)
			m.set(x, y, z, b(y == top ? SMOOTH_SANDSTONE : MUD_BRICKS));
	}
}
void lower_cavea(Model &m, int x, int z, const Spot &s)
{
	for (const auto &bays : LOWER_SLOPES)
		if (s.bay_pos >= bays.first && s.bay_pos < bays.second) {
			slope(m, x, z, s, bays, {PASSAGE, LOWER}, {11, 5});
			return;
		}
	const int high = 11 - std::min(decay(s.arch(), 9), 2);
	wedge(m, x, z, s, {PASSAGE, LOWER}, {high, 4}, false);
}
void arena(Model &m, int x, int z, const Spot &s)
{
	m.set(x, -7, z, b(COARSE_DIRT));
	const bool deck = s.u >= DECK;
	if (deck) {
		m.set(x, 0, z, b(BIRCH_PLANKS));
		if (s.u < DECK + 1.0)
			m.set(x, 1, z, b(IRON_BARS));
	}
	const double v = std::abs(s.v);
	const bool edge = s.d < PODIUM + 4.8;
	bool solid;
	if (s.d < PODIUM + 1.0)
		solid = true;
	else if (s.d < PODIUM + 3.6)
		solid = false;
	else if (edge)
		solid = v >= 1.7 && std::fmod(v - 1.7 + 4.8, 4.8) < 2.6;
	else if (v < 1.7)
		solid = false;
	else {
		const double band = (v - 1.7) / 4.8, i = std::floor(band), w = (band - i) * 4.8;
		double along = std::fmod(s.u, 3.0);
		if (along < 0.0)
			along += 3.0;
		solid = i < 4.0 && w < 2.6 && (w < 0.9 || w >= 1.7 || along < 0.9);
	}
	if (solid) {
		const bool broken = !deck && hash(static_cast<int>(std::floor(s.u / 6.0)),
											 static_cast<std::uint32_t>(v / 4.8)) %
													 5 ==
											 0;
		m.fill(x, z, -6, broken ? -3 : -1, b(edge ? TUFF : BRICK));
	}
}
void column(Model &m, int x, int z, const Spot &s)
{
	const double d = s.d;
	if (d < -5.0)
		return;
	const bool outer = s.standing() || s.valadier();
	if (d < 0.0 || (d < AMB1 && !outer && !s.stern())) {
		pavement(m, x, z, s);
		if (d >= -1.0 && d < 0.0 && outer)
			bands(m, x, z, envelope(s.bay_pos));
		return;
	}
	if (d >= AMB2 && d < PODIUM)
		m.set(x, -1, z, b(TUFF));
	if ((s.stern() && d < RING2) || (s.valadier() && d >= RING1 && d < RING2)) {
		const int top = d < AMB1 ? envelope(s.bay_pos)
								 : std::max(envelope(s.bay_pos), ring2_south(s.arch()));
		m.fill(x, z, 0, top, b(BRICK));
		return;
	}
	if (d < RING1) {
		m.set(x, 0, z, b(SMOOTH_SANDSTONE));
		outer_wall(m, x, z, s);
	} else if (d < AMB1) {
		m.set(x, 0, z, b(SMOOTH_STONE));
		for (int y : {10, 22, 34})
			m.set(x, y, z, b(MUD_BRICKS));
		m.set(x, 46, z, b(SMOOTH_STONE));
	} else if (d < RING2) {
		m.set(x, 0, z, b(SMOOTH_SANDSTONE));
		ring2(m, x, z, s);
	} else if (d < AMB2) {
		m.set(x, 0, z, b(SMOOTH_STONE));
		m.set(x, 10, z, b(SMOOTH_STONE));
		const int outer_top = ring_top(s.bay_pos, 46, 0);
		const int inner_top = ring_top(s.bay_pos, 36, ring3_south(s.arch()));
		for (int y : {22, 34})
			if (outer_top > y + 1 && inner_top >= y)
				m.set(x, y, z, b(MUD_BRICKS));
	} else if (d < RING3) {
		m.set(x, 0, z, b(SMOOTH_SANDSTONE));
		ring3(m, x, z, s);
	} else if (d < UPPER) {
		m.set(x, 0, z, b(COARSE_DIRT));
		upper_cavea(m, x, z, s);
	} else if (d < RING4) {
		m.set(x, 0, z, b(MUD_BRICKS));
		ring4(m, x, z, s);
	} else if (d < PASSAGE)
		m.set(x, 0, z, b(SMOOTH_STONE));
	else if (d < LOWER) {
		m.set(x, 0, z, b(COARSE_DIRT));
		lower_cavea(m, x, z, s);
	} else if (d < PODIUM) {
		m.fill(x, z, 0, 4, b(SMOOTH_SANDSTONE));
		if (d < LOWER + 0.8 || d >= PODIUM - 0.8)
			m.set(x, 5, z, b(SMOOTH_SANDSTONE));
	} else
		arena(m, x, z, s);
}

void half_columns(Model &m)
{
	const int first = static_cast<int>(std::ceil(VALADIER)),
			  last = static_cast<int>(std::floor(NORTH.second));
	for (int pier = first; pier <= last; ++pier) {
		const double p = pier + 0.5;
		const int top = envelope(p);
		const Block shaft_block = p < NORTH.first ? BRICK_WALL : SANDSTONE_WALL;
		const Block capital_block = p < NORTH.first ? BRICK : SMOOTH_SANDSTONE;
		auto [x, z] = m.cell(p, -0.5);
		const std::array<std::tuple<int, int, int, int>, 3> orders{
				{{1, 7, 8, 0}, {13, 19, 20, 12}, {25, 31, 32, 24}}};
		for (auto [shaft_lo, shaft_hi, capital, pedestal_hi] : orders) {
			if (capital > top)
				break;
			for (int y = 1; y <= pedestal_hi; ++y)
				m.set(x, y, z, b(SMOOTH_SANDSTONE));
			for (int y = shaft_lo; y <= shaft_hi; ++y)
				m.set(x, y, z, b(shaft_block));
			m.set(x, capital, z, b(capital_block));
		}
	}
	for (int arch = static_cast<int>(std::ceil(NORTH.first)); arch <= last; ++arch)
		for (double k : {-0.25, 0.0, 0.25}) {
			auto [x, z] = m.cell(arch + k, -0.5);
			m.set(x, 44, z, {CUT_SANDSTONE_SLAB, Kind::SlabTop});
		}
}
void cross(Model &m)
{
	auto [x, z] = m.cell(60.0, PODIUM - 1.5);
	m.fill(x, z, 5, 10, b(DARK_OAK_LOG));
	const double bay = m.oval.locate(x + 0.5, z + 0.5).bay;
	for (double k : {-1.0, 1.0}) {
		auto [cx, cz] = m.cell(60.0 + k / bay, PODIUM - 1.5);
		m.set(cx, 9, cz, b(DARK_OAK_LOG));
	}
}
BlockWithProperties resolve(Part part)
{
	constexpr std::array<StairFacing, 4> facing{
			StairFacing::North, StairFacing::East, StairFacing::South, StairFacing::West};
	switch (part.kind) {
	case Kind::Block:
		return BlockWithProperties::simple(part.block);
	case Kind::Haunch:
		return top_stair(create_stair_with_properties(
				part.block, facing[part.dir], StairShape::Straight));
	case Kind::SlabTop:
		return structure_kit::top_slab(part.block);
	case Kind::SlabBottom:
		return BlockWithProperties::simple(part.block);
	}
	return BlockWithProperties::simple(part.block);
}
PalettizedSchematic finish(const Model &m)
{
	PalettizedSchematic out;
	out.width = WIDTH;
	out.length = LENGTH;
	assert(m.parts.size() <= 256 && "the Colosseum uses at most 256 block states");
	for (const auto &part : m.parts)
		out.palette.push_back(resolve(part));
	for (int x = 0; x < WIDTH; ++x)
		for (int z = 0; z < LENGTH; ++z)
			for (int y = 0; y < HEIGHT; ++y) {
				const auto slot =
						m.cells[static_cast<std::size_t>((y * LENGTH + z) * WIDTH + x)];
				if (slot)
					out.voxels.push_back({static_cast<std::int16_t>(x),
							static_cast<std::int16_t>(y), static_cast<std::int16_t>(z),
							static_cast<std::uint8_t>(slot - 1)});
			}
	return out;
}
} // namespace

PalettizedSchematic build()
{
	Model m;
	for (int x = 0; x < WIDTH; ++x)
		for (int z = 0; z < LENGTH; ++z)
			column(m, x, z, m.oval.locate(x + 0.5, z + 0.5));
	half_columns(m);
	cross(m);
	return finish(m);
}

} // namespace arnis::structures::colosseum
