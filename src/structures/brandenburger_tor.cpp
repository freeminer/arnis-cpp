#include "brandenburger_tor.h"

#include "../block_definitions.h"
#include "../element_processing/connected_blocks.h"
#include "../element_processing/structure_kit.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cstdint>
#include <initializer_list>
#include <map>
#include <optional>
#include <tuple>
#include <utility>
#include <vector>

namespace arnis::structures::brandenburger_tor
{
namespace
{
using namespace block_definitions;

enum class Dir : std::uint8_t
{
	N,
	E,
	S,
	W
};
constexpr std::array<Dir, 4> ALL_DIRS{Dir::N, Dir::E, Dir::S, Dir::W};

std::pair<int, int> step(Dir d)
{
	switch (d) {
	case Dir::N:
		return {0, -1};
	case Dir::E:
		return {1, 0};
	case Dir::S:
		return {0, 1};
	case Dir::W:
		return {-1, 0};
	}
	return {0, 0};
}
Dir back(Dir d)
{
	switch (d) {
	case Dir::N:
		return Dir::S;
	case Dir::E:
		return Dir::W;
	case Dir::S:
		return Dir::N;
	case Dir::W:
		return Dir::E;
	}
	return Dir::N;
}
Dir counter_clockwise(Dir d)
{
	switch (d) {
	case Dir::N:
		return Dir::W;
	case Dir::W:
		return Dir::S;
	case Dir::S:
		return Dir::E;
	case Dir::E:
		return Dir::N;
	}
	return Dir::N;
}
const char *name(Dir d)
{
	switch (d) {
	case Dir::N:
		return "north";
	case Dir::E:
		return "east";
	case Dir::S:
		return "south";
	case Dir::W:
		return "west";
	}
	return "north";
}
StairFacing stair_facing(Dir d)
{
	switch (d) {
	case Dir::N:
		return StairFacing::North;
	case Dir::E:
		return StairFacing::East;
	case Dir::S:
		return StairFacing::South;
	case Dir::W:
		return StairFacing::West;
	}
	return StairFacing::North;
}

enum class PartKind : std::uint8_t
{
	Block,
	Stair,
	Slab,
	Double,
	Joined,
	Trapdoor
};
struct Part
{
	Block block;
	PartKind kind = PartKind::Block;
	Dir dir = Dir::N;
	bool top = false;
};
struct PartLess
{
	bool operator()(const Part &a, const Part &b) const
	{
		return std::tuple{a.block.id(), a.kind, a.dir, a.top} <
			   std::tuple{b.block.id(), b.kind, b.dir, b.top};
	}
};
struct PartContextLess
{
	bool operator()(const std::pair<Part, std::uint8_t> &a,
			const std::pair<Part, std::uint8_t> &b) const
	{
		PartLess less;
		if (less(a.first, b.first))
			return true;
		if (less(b.first, a.first))
			return false;
		return a.second < b.second;
	}
};
Part b(Block block)
{
	return {block};
}
Part stair(Block block, Dir d)
{
	return {block, PartKind::Stair, d, false};
}
Part hung(Block block, Dir d)
{
	return {block, PartKind::Stair, d, true};
}
Part slab(Block block, bool top)
{
	return {block, PartKind::Slab, Dir::N, top};
}

using Cell = std::tuple<int, int, int>;
struct Grid
{
	std::map<Cell, Part> cells;
	void set(int x, int y, int z, Part part) { cells[{x, y, z}] = part; }
	std::optional<Part> get(int x, int y, int z) const
	{
		auto it = cells.find({x, y, z});
		return it == cells.end() ? std::nullopt : std::optional<Part>(it->second);
	}
	void clear(int x, int y, int z) { cells.erase({x, y, z}); }
	void fill(std::pair<int, int> x, std::pair<int, int> y, std::pair<int, int> z,
			Part part)
	{
		for (int xx = x.first; xx <= x.second; ++xx)
			for (int yy = y.first; yy <= y.second; ++yy)
				for (int zz = z.first; zz <= z.second; ++zz)
					set(xx, yy, zz, part);
	}
	void fill_empty(std::pair<int, int> x, std::pair<int, int> y, std::pair<int, int> z,
			Part part)
	{
		for (int xx = x.first; xx <= x.second; ++xx)
			for (int yy = y.first; yy <= y.second; ++yy)
				for (int zz = z.first; zz <= z.second; ++zz)
					cells.try_emplace({xx, yy, zz}, part);
	}
};

bool is_full(std::optional<Part> p)
{
	return p && (p->kind == PartKind::Block || p->kind == PartKind::Double);
}
bool joins_to(std::optional<Part> p)
{
	return is_full(p) || (p && p->kind == PartKind::Joined);
}
std::optional<Dir> stair_at(const Grid &grid, int x, int y, int z, Dir d, bool top)
{
	auto [dx, dz] = step(d);
	auto p = grid.get(x + dx, y, z + dz);
	if (p && p->kind == PartKind::Stair && p->top == top)
		return p->dir;
	return std::nullopt;
}
StairShape stair_shape(const Grid &grid, int x, int y, int z, Dir facing, bool top)
{
	auto free = [&](Dir side) { return stair_at(grid, x, y, z, side, top) != facing; };
	if (const auto front = stair_at(grid, x, y, z, facing, top)) {
		const bool front_ns = *front == Dir::N || *front == Dir::S;
		const bool facing_ns = facing == Dir::N || facing == Dir::S;
		if (front_ns != facing_ns && free(back(*front)))
			return *front == counter_clockwise(facing) ? StairShape::OuterLeft
													   : StairShape::OuterRight;
	}
	if (const auto behind = stair_at(grid, x, y, z, back(facing), top)) {
		const bool behind_ns = *behind == Dir::N || *behind == Dir::S;
		const bool facing_ns = facing == Dir::N || facing == Dir::S;
		if (behind_ns != facing_ns && free(*behind))
			return *behind == counter_clockwise(facing) ? StairShape::InnerLeft
														: StairShape::InnerRight;
	}
	return StairShape::Straight;
}
std::uint8_t context(const Grid &grid, int x, int y, int z, Part part)
{
	if (part.kind == PartKind::Stair) {
		switch (stair_shape(grid, x, y, z, part.dir, part.top)) {
		case StairShape::Straight:
			return 0;
		case StairShape::InnerLeft:
			return 1;
		case StairShape::InnerRight:
			return 2;
		case StairShape::OuterLeft:
			return 3;
		case StairShape::OuterRight:
			return 4;
		}
	}
	if (part.kind == PartKind::Joined) {
		std::uint8_t mask = 0;
		for (std::size_t i = 0; i < ALL_DIRS.size(); ++i) {
			auto [dx, dz] = step(ALL_DIRS[i]);
			if (joins_to(grid.get(x + dx, y, z + dz)))
				mask |= static_cast<std::uint8_t>(1U << i);
		}
		return mask;
	}
	return 0;
}
BlockWithProperties resolve(Part part, std::uint8_t ctx)
{
	switch (part.kind) {
	case PartKind::Block:
		return BlockWithProperties::simple(part.block);
	case PartKind::Stair: {
		const std::array<StairShape, 5> shapes{StairShape::Straight,
				StairShape::InnerLeft, StairShape::InnerRight, StairShape::OuterLeft,
				StairShape::OuterRight};
		auto stair_state = create_stair_with_properties(
				part.block, stair_facing(part.dir), shapes[ctx]);
		return part.top ? top_stair(std::move(stair_state)) : stair_state;
	}
	case PartKind::Slab:
		return structure_kit::with_prop(part.block, "type", part.top ? "top" : "bottom");
	case PartKind::Double:
		return structure_kit::with_prop(part.block, "type", "double");
	case PartKind::Joined: {
		const bool n = ctx & 1, e = ctx & 2, s = ctx & 4, w = ctx & 8;
		return connected_blocks::connected_fence(part.block, n, s, e, w);
	}
	case PartKind::Trapdoor:
		return structure_kit::with_props(part.block,
				{{"facing", name(part.dir)}, {"half", "bottom"}, {"open", "true"}});
	}
	return BlockWithProperties::simple(part.block);
}
PalettizedSchematic finish(const Grid &grid)
{
	PalettizedSchematic out;
	std::map<std::pair<Part, std::uint8_t>, std::uint8_t, PartContextLess> slots;
	int width = 0, length = 0;
	for (const auto &[cell, part] : grid.cells) {
		auto [x, y, z] = cell;
		assert(x >= 0 && y >= 0 && z >= 0);
		const auto ctx = context(grid, x, y, z, part);
		const auto key = std::make_pair(part, ctx);
		auto [it, inserted] = slots.try_emplace(key, 0);
		if (inserted) {
			assert(out.palette.size() < 256);
			it->second = static_cast<std::uint8_t>(out.palette.size());
			out.palette.push_back(resolve(part, ctx));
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

const Block &STONE = SMOOTH_SANDSTONE;
const Block &DRUMS = SANDSTONE;
const Block &MOULDING = SMOOTH_SANDSTONE_STAIRS;
const Block &LIP = CUT_SANDSTONE_SLAB;
const Block &COPPER = WAXED_OXIDIZED_COPPER;
const Block &COPPER_STAIRS = WAXED_OXIDIZED_CUT_COPPER_STAIRS;
constexpr std::array<int, 4> U_STEPS{5, 14, 23, 33};
constexpr std::array<int, 2> V_STEPS{10, 19};
constexpr std::array<int, 6> GATE_COLUMNS{-16, -10, -4, 3, 9, 15};
constexpr int CAPITAL = 12, ARCHITRAVE = 13, FRIEZE = 14, CORNICE = 15, ATTIC_TOP = 19;

int steps_before(const auto &steps, int n)
{
	const auto count = [&](int value) {
		return static_cast<int>(std::count_if(
				steps.begin(), steps.end(), [&](int s) { return value >= s; }));
	};
	return n >= 0 ? count(n) : -count(-n);
}
std::pair<int, int> to_model(int u, int v)
{
	const int z = u - steps_before(V_STEPS, v);
	return {v + steps_before(U_STEPS, z) + GATE_X, z + GATE_Z};
}

struct Frame
{
	Grid grid;
	void at(int v, int y, int u, Part part) { grid.set(v, y, u, part); }
	void fill(std::pair<int, int> v, std::pair<int, int> y, std::pair<int, int> u,
			Part part)
	{
		grid.fill(v, y, u, part);
	}
	void fill_empty(std::pair<int, int> v, std::pair<int, int> y, std::pair<int, int> u,
			Part part)
	{
		grid.fill_empty(v, y, u, part);
	}
	void ring_open(std::pair<int, int> v, std::pair<int, int> u, int y,
			const std::vector<Dir> &open, const auto &part)
	{
		const auto shut = [&](Dir d) {
			return std::find(open.begin(), open.end(), d) == open.end();
		};
		const int v0 = v.first - shut(Dir::W), v1 = v.second + shut(Dir::E);
		const int u0 = u.first - shut(Dir::N), u1 = u.second + shut(Dir::S);
		for (int vv = v0; vv <= v1; ++vv) {
			if (shut(Dir::N))
				at(vv, y, u.first - 1, part(Dir::N));
			if (shut(Dir::S))
				at(vv, y, u.second + 1, part(Dir::S));
		}
		for (int uu = u0; uu <= u1; ++uu) {
			if (shut(Dir::W))
				at(v.first - 1, y, uu, part(Dir::W));
			if (shut(Dir::E))
				at(v.second + 1, y, uu, part(Dir::E));
		}
	}
	template <typename F>
	void ring(std::pair<int, int> v, std::pair<int, int> u, int y, F part)
	{
		ring_open(v, u, y, std::vector<Dir>{}, part);
	}
	template <typename F>
	void ring_open(std::pair<int, int> v, std::pair<int, int> u, int y,
			std::initializer_list<Dir> open, F part)
	{
		ring_open(v, u, y, std::vector<Dir>(open), part);
	}
};

void column(Frame &f, int v0, int u0, int w, int top)
{
	const auto v = std::pair{v0, v0 + w - 1}, u = std::pair{u0, u0 + w - 1};
	f.fill(v, {0, 0}, u, b(STONE));
	f.fill(v, {1, top - 1}, u, b(DRUMS));
	f.fill(v, {top, top}, u, b(STONE));
}
void gate(Frame &f)
{
	for (int u : GATE_COLUMNS) {
		for (int v : {-5, 4})
			column(f, v, u, 2, CAPITAL);
		f.fill({-3, 3}, {0, CAPITAL}, {u, u + 1}, b(STONE));
		for (auto [face, outside] : {std::pair{u, u - 1}, std::pair{u + 1, u + 2}}) {
			if (std::abs(outside) > 16)
				continue;
			f.fill({-2, 2}, {4, 6}, {face, face}, b(DRUMS));
			f.fill({-1, 1}, {9, 9}, {face, face}, b(DRUMS));
		}
		f.fill({-3, 3}, {0, 0}, {u, u + 1}, b(DRUMS));
	}
	for (int u : GATE_COLUMNS)
		for (int v : {-5, 4})
			for (auto [dv, du] : std::array<std::pair<int, int>, 8>{{{-1, 0}, {-1, 1},
						 {2, 0}, {2, 1}, {0, -1}, {1, -1}, {0, 2}, {1, 2}}})
				f.fill_empty(
						{v + dv, v + dv}, {0, 0}, {u + du, u + du}, slab(LIP, false));
	f.fill({-5, 5}, {ARCHITRAVE, CORNICE}, {-16, 16}, b(STONE));
	for (int u = -16; u <= 16; ++u) {
		const Block glyph = u % 2 == 0 ? DRUMS : STONE;
		f.at(-5, FRIEZE, u, b(glyph));
		f.at(5, FRIEZE, u, b(glyph));
	}
	for (int v = -5; v <= 5; ++v) {
		const Block glyph = v % 2 == 0 ? DRUMS : STONE;
		f.at(v, FRIEZE, -16, b(glyph));
		f.at(v, FRIEZE, 16, b(glyph));
	}
	f.ring({-5, 5}, {-16, 16}, CORNICE, [](Dir d) { return hung(MOULDING, back(d)); });
	f.ring({-5, 5}, {-16, 16}, CORNICE + 1, [](Dir) { return slab(LIP, false); });
}
void attic(Frame &f)
{
	const int base = CORNICE + 1;
	for (int side : {-1, 1}) {
		const auto us = side < 0 ? std::pair{-16, -5} : std::pair{5, 16};
		const std::array<int, 3> vs{5, 4, 3};
		for (std::size_t i = 0; i < vs.size(); ++i) {
			const int v = vs[i], y = base + static_cast<int>(i);
			if (y > base) {
				f.fill({-v, -v}, {base, y - 1}, us, b(STONE));
				f.fill({v, v}, {base, y - 1}, us, b(STONE));
			}
			f.fill({-v, -v}, {y, y}, us, stair(MOULDING, Dir::E));
			f.fill({v, v}, {y, y}, us, stair(MOULDING, Dir::W));
		}
		f.fill({-2, 2}, {base, ATTIC_TOP - 1}, us, b(STONE));
		f.fill({-2, 2}, {ATTIC_TOP, ATTIC_TOP}, us, slab(LIP, false));
	}
	f.fill({-5, 5}, {base, ATTIC_TOP}, {-4, 4}, b(STONE));
	for (int v : {-5, 5})
		f.fill({v, v}, {base + 1, ATTIC_TOP - 1}, {-3, 3}, b(DRUMS));
	f.ring({-5, 5}, {-4, 4}, ATTIC_TOP, [](Dir d) { return hung(MOULDING, back(d)); });
	f.ring({-5, 5}, {-4, 4}, ATTIC_TOP + 1, [](Dir) { return slab(LIP, false); });
	f.fill({-3, 3}, {ATTIC_TOP + 1, ATTIC_TOP + 1}, {-3, 3}, b(STONE));
}
void quadriga(Frame &f)
{
	const int ground = ATTIC_TOP + 2;
	for (int u : {-3, -1, 1, 3}) {
		f.at(-1, ground, u, hung(COPPER_STAIRS, Dir::W));
		f.at(1, ground, u, hung(COPPER_STAIRS, Dir::E));
		f.fill({-1, 1}, {ground + 1, ground + 1}, {u, u}, b(COPPER));
		f.at(1, ground + 2, u, b(COPPER));
		f.at(2, ground + 2, u, hung(COPPER_STAIRS, Dir::W));
		f.at(1, ground + 3, u, stair(COPPER_STAIRS, Dir::E));
	}
	f.fill({-3, -2}, {ground, ground}, {-1, 1}, b(COPPER));
	f.fill({-2, -2}, {ground + 1, ground + 1}, {-1, 1}, stair(COPPER_STAIRS, Dir::E));
	for (int u : {-2, 2}) {
		f.at(-3, ground + 1, u, stair(COPPER_STAIRS, Dir::E));
		f.at(-2, ground + 1, u, stair(COPPER_STAIRS, Dir::W));
		f.at(-3, ground, u, hung(COPPER_STAIRS, Dir::E));
		f.at(-2, ground, u, hung(COPPER_STAIRS, Dir::W));
	}
	f.fill({-3, -3}, {ground + 1, ground + 3}, {0, 0}, b(COPPER));
	f.at(-3, ground + 2, -1, b(COPPER));
	f.at(-3, ground + 2, 1, b(COPPER));
	f.at(-3, ground + 3, -1, stair(COPPER_STAIRS, Dir::N));
	f.at(-3, ground + 3, 1, stair(COPPER_STAIRS, Dir::S));
	f.at(-2, ground + 2, 2, Part{IRON_BARS, PartKind::Joined});
	f.at(-2, ground + 3, 2, b(COPPER));
	f.at(-2, ground + 4, 2, stair(COPPER_STAIRS, Dir::W));
	f.at(-2, ground + 4, 1, hung(COPPER_STAIRS, Dir::S));
	f.at(-2, ground + 4, 3, hung(COPPER_STAIRS, Dir::N));
}
void entablature(Frame &f, std::pair<int, int> v, std::pair<int, int> u,
		const std::vector<Dir> &open)
{
	for (int vv = v.first; vv <= v.second; ++vv)
		for (int uu = u.first; uu <= u.second; ++uu) {
			if (vv != v.first && vv != v.second && uu != u.first && uu != u.second)
				continue;
			f.at(vv, 7, uu, b(STONE));
			f.at(vv, 8, uu, b((vv + uu) % 2 == 0 ? DRUMS : STONE));
			f.at(vv, 9, uu, b(STONE));
		}
	f.ring_open(v, u, 9, open, [](Dir d) { return hung(MOULDING, back(d)); });
}
void pediment_u(Frame &f, std::pair<int, int> v, int u)
{
	f.at(v.first, 10, u, stair(MOULDING, Dir::E));
	f.at(v.second, 10, u, stair(MOULDING, Dir::W));
	f.fill({v.first + 1, v.second - 1}, {10, 10}, {u, u}, b(STONE));
	f.at(-1, 11, u, stair(MOULDING, Dir::E));
	f.at(1, 11, u, stair(MOULDING, Dir::W));
	f.at(0, 11, u, b(STONE));
}
void roof_along_u(Frame &f, std::pair<int, int> v, std::pair<int, int> u, int end)
{
	for (int uu = u.first; uu <= u.second; ++uu) {
		f.at(v.first, 10, uu, stair(COPPER_STAIRS, Dir::E));
		f.at(v.second, 10, uu, stair(COPPER_STAIRS, Dir::W));
		f.fill({v.first + 1, v.second - 1}, {10, 10}, {uu, uu}, b(COPPER));
		f.at(-1, 11, uu, stair(COPPER_STAIRS, Dir::E));
		f.at(1, 11, uu, stair(COPPER_STAIRS, Dir::W));
		f.at(0, 11, uu, b(COPPER));
	}
	pediment_u(f, v, end);
}
void colonnade(Frame &f, int side)
{
	const auto hall =
			std::pair{std::min(17 * side, 32 * side), std::max(17 * side, 32 * side)};
	f.fill({-4, 4}, {0, 9}, {17 * side, 17 * side}, b(STONE));
	for (int u : {18, 21, 25, 29, 32})
		for (int v : {-5, 5})
			column(f, v, u * side, 1, 6);
	for (int v : {-2, 2})
		for (int u : {21, 29, 32})
			column(f, v, u * side, 1, 6);
	const Dir toward_gate = side < 0 ? Dir::S : Dir::N;
	entablature(f, {-5, 5}, hall, {toward_gate});
	f.fill({-4, 4}, {7, 9}, hall, b(STONE));
	roof_along_u(f, {-6, 6}, hall, 33 * side);
}
int div_euclid2(int value)
{
	return value >= 0 ? value / 2 : -((-value + 1) / 2);
}
void gatehouse(Frame &f, int side)
{
	const auto rows = side < 0 ? std::pair{-30, -21} : std::pair{21, 30};
	const auto cella = std::pair{rows.first + 2, rows.second - 2};
	f.fill({8, 20}, {0, 6}, cella, Part{LIP, PartKind::Double});
	f.fill({8, 20}, {0, 0}, cella, b(DRUMS));
	for (int v : {8, 12, 15, 19, 22}) {
		column(f, v, rows.first, 1, 6);
		column(f, v, rows.second, 1, 6);
	}
	for (int u : {rows.first + 3, rows.first + 6})
		column(f, 22, u, 1, 6);
	const int mid = div_euclid2(rows.first + rows.second);
	for (int u : {mid, mid + 1}) {
		f.fill({20, 20}, {1, 3}, {u, u}, Part{GRAY_STAINED_GLASS_PANE, PartKind::Joined});
		f.fill({20, 20}, {5, 5}, {u, u}, Part{GRAY_STAINED_GLASS_PANE, PartKind::Joined});
	}
	f.fill({20, 20}, {4, 4}, {mid - 1, mid + 2}, b(STONE));
	entablature(f, {6, 22}, rows, {Dir::W});
	f.fill({7, 21}, {7, 9}, {rows.first + 1, rows.second - 1}, b(STONE));
	const int n = rows.first - 1, s = rows.second + 1;
	for (int v = 6; v <= 22; ++v) {
		f.at(v, 10, n, stair(COPPER_STAIRS, Dir::S));
		f.at(v, 10, s, stair(COPPER_STAIRS, Dir::N));
		f.fill({v, v}, {10, 10}, {n + 1, s - 1}, b(COPPER));
		f.at(v, 11, mid, stair(COPPER_STAIRS, Dir::S));
		f.at(v, 11, mid + 1, stair(COPPER_STAIRS, Dir::N));
	}
	f.at(23, 10, n, stair(MOULDING, Dir::S));
	f.at(23, 10, s, stair(MOULDING, Dir::N));
	f.fill({23, 23}, {10, 10}, {n + 1, s - 1}, b(STONE));
	f.at(23, 11, mid, stair(MOULDING, Dir::S));
	f.at(23, 11, mid + 1, stair(MOULDING, Dir::N));
	f.at(23, 10, mid, b(DRUMS));
	f.at(23, 10, mid + 1, b(DRUMS));
}
} // namespace

PalettizedSchematic build()
{
	Frame frame;
	gate(frame);
	attic(frame);
	quadriga(frame);
	for (int side : {-1, 1}) {
		colonnade(frame, side);
		gatehouse(frame, side);
	}
	Grid model;
	for (const auto &[cell, part] : frame.grid.cells) {
		const auto [v, y, u] = cell;
		const auto [x, z] = to_model(u, v);
		model.set(x, y, z, part);
	}
	return finish(model);
}
} // namespace arnis::structures::brandenburger_tor
