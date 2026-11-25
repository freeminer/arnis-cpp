#include "elizabeth_tower.h"

#include "../block_definitions.h"
#include "../element_processing/connected_blocks.h"
#include "../element_processing/structure_kit.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cstdint>
#include <cstdlib>
#include <initializer_list>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

namespace arnis::structures::elizabeth_tower
{
namespace
{
using namespace block_definitions;
constexpr int SIDE = 17, C = 8;
constexpr std::array<std::pair<int, int>, 5> TIERS{
		{{2, 7}, {9, 16}, {19, 26}, {29, 36}, {39, 46}}};
constexpr std::array<std::pair<int, int>, 4> BANDS{
		{{8, 8}, {17, 18}, {27, 28}, {37, 38}}};
constexpr int CORNICE = 47, INSCRIPTION = 50, DIAL_Y = 55, SHIELDS = 60;
constexpr int BELFRY = 62, CREST = 66, GALLERY = 73, LANTERN_HEAD = 78, ORB = 92;
constexpr std::array<std::tuple<int, int, bool>, 6> ROOF{{{67, 5, false}, {68, 5, true},
		{69, 4, false}, {70, 4, true}, {71, 3, false}, {72, 3, true}}};
constexpr std::array<std::tuple<int, int, bool>, 10> SPIRE{{{80, 2, false},
		{81, 2, false}, {82, 2, true}, {83, 2, true}, {84, 1, false}, {85, 1, false},
		{86, 1, true}, {87, 1, true}, {88, 0, false}, {89, 0, false}}};

// Match the Rust material palette: limestone, restored grey ironwork, gilding,
// leaded glazing and the blue-black hands on the clock faces.
const Block ASHLAR = SMOOTH_SANDSTONE;
const Block ASHLAR_STAIRS = SMOOTH_SANDSTONE_STAIRS;
const Block PANEL = CUT_SANDSTONE;
const Block CARVED = CHISELED_SANDSTONE;
const Block PINNACLE = SANDSTONE_WALL;
const Block PLATE = STONE_BRICKS;
const Block PLATE_STAIRS = STONE_BRICK_STAIRS;
const Block PLATE_WALL = STONE_BRICK_WALL;
const Block PLATE_SLAB = STONE_BRICK_SLAB;
const Block IRON = POLISHED_DEEPSLATE;
const Block IRON_WALL = POLISHED_DEEPSLATE_WALL;
const Block GILT = GOLD_BLOCK;
const Block LEAF = YELLOW_TERRACOTTA;
const Block HANDS = BLACK_CONCRETE;
const Block LOUVRE = DEEPSLATE_TILES;
const Block SLIT = CHAIN_Y;

enum class Dir : std::uint8_t
{
	N,
	E,
	S,
	W
};
constexpr std::array<Dir, 4> DIRS{Dir::N, Dir::E, Dir::S, Dir::W};
constexpr std::array<std::pair<int, int>, 4> STEPS{{{0, -1}, {1, 0}, {0, 1}, {-1, 0}}};
constexpr std::array<std::pair<int, int>, 4> RIGHT{{{-1, 0}, {0, -1}, {1, 0}, {0, 1}}};
constexpr std::array<StairFacing, 4> STAIR_FACING{
		StairFacing::North, StairFacing::East, StairFacing::South, StairFacing::West};
constexpr std::array<StairShape, 5> SHAPES{StairShape::Straight, StairShape::InnerLeft,
		StairShape::InnerRight, StairShape::OuterLeft, StairShape::OuterRight};

Dir back(Dir d)
{
	return DIRS[(static_cast<unsigned>(d) + 2) % 4];
}
Dir ccw(Dir d)
{
	return DIRS[(static_cast<unsigned>(d) + 3) % 4];
}
std::pair<int, int> step(Dir d)
{
	return STEPS[static_cast<unsigned>(d)];
}
const char *dir_name(Dir d)
{
	static constexpr const char *names[] = {"north", "east", "south", "west"};
	return names[static_cast<unsigned>(d)];
}

enum class Kind : std::uint8_t
{
	Block,
	Stair,
	Joined,
	Button,
	Light,
	SlabTop
};
struct Part
{
	Block block;
	Kind kind = Kind::Block;
	std::uint8_t face = 0;
	bool top = false;
	std::uint8_t level = 0;
};
using Pos = std::tuple<int, int, int>;
using SlotKey = std::pair<Pos, Part>;
struct PartLess
{
	bool operator()(const std::pair<Part, std::uint8_t> &a,
			const std::pair<Part, std::uint8_t> &b) const
	{
		return std::tuple{a.first.block.id(), a.first.kind, a.first.face, a.first.top,
					   a.first.level, a.second} <
			   std::tuple{b.first.block.id(), b.first.kind, b.first.face, b.first.top,
					   b.first.level, b.second};
	}
};
Part b(Block block)
{
	return {block};
}
Part stair(Block block, int face, bool top = false)
{
	// Rust's up()/hood() helpers orient the stair inward from the face normal.
	return {block, Kind::Stair, static_cast<std::uint8_t>(back(static_cast<Dir>(face))),
			top};
}

class Tower
{
public:
	std::map<Pos, Part> cells;
	void set(int x, int y, int z, Part part) { cells[{x, y, z}] = part; }
	void clear(int x, int y, int z) { cells.erase({x, y, z}); }
	std::optional<Part> get(int x, int y, int z) const
	{
		auto it = cells.find({x, y, z});
		return it == cells.end() ? std::nullopt : std::optional<Part>(it->second);
	}
	static std::pair<int, int> cell(int f, int u, int d)
	{
		const auto [rx, rz] = RIGHT[f];
		const auto [nx, nz] = STEPS[f];
		return {C + rx * u + nx * d, C + rz * u + nz * d};
	}
	void at(int f, int u, int y, int d, Part part)
	{
		auto [x, z] = cell(f, u, d);
		set(x, y, z, part);
	}
	template <typename Pick>
	void ring(int y, int d, int width, Pick pick)
	{
		for (int f = 0; f < 4; ++f) {
			const int first = width >= d ? 1 - d : -width;
			for (int u = first; u <= width; ++u) {
				std::optional<Part> part = pick(f, u);
				if (part)
					at(f, u, y, d, *part);
			}
		}
	}
	void fill(int y, int half, Part part)
	{
		for (int x = C - half; x <= C + half; ++x)
			for (int z = C - half; z <= C + half; ++z)
				set(x, y, z, part);
	}
	void pyramid(int y, int half, bool step_layer)
	{
		fill(y, half, b(PLATE));
		if (step_layer)
			ring(y, half, half, [](int f, int) { return stair(PLATE_STAIRS, f); });
	}
};

void plinth(Tower &t)
{
	t.fill(0, 7, b(ASHLAR));
	t.ring(1, 7, 7, [](int f, int) { return stair(ASHLAR_STAIRS, f); });
	t.ring(1, 6, 6, [](int, int) { return b(ASHLAR); });
}

std::pair<std::optional<Part>, std::optional<Part>> shaft_cell(int f, int u, int y)
{
	const int a = std::abs(u);
	for (const auto &[lo, hi] : BANDS)
		if (y >= lo && y <= hi) {
			if (y == hi && hi > lo)
				return {stair(ASHLAR_STAIRS, f, true), b(ASHLAR)};
			return {b(a < 6 ? CARVED : ASHLAR), std::nullopt};
		}
	for (const auto &[lo, hi] : TIERS)
		if (y >= lo && y <= hi) {
			if (a == 6)
				return {b(ASHLAR), std::nullopt};
			if (a == 5 || a % 2 == 0)
				return {b(PANEL), std::nullopt};
			if (y == hi)
				return {stair(ASHLAR_STAIRS, f, true), b(ASHLAR)};
			if (y == lo)
				return {stair(ASHLAR_STAIRS, f), b(ASHLAR)};
			return {b(SLIT), b(ASHLAR)};
		}
	return {b(ASHLAR), std::nullopt};
}

void shaft(Tower &t)
{
	for (int y = 2; y < CORNICE; ++y)
		for (int f = 0; f < 4; ++f)
			for (int u = -5; u <= 6; ++u) {
				auto [front, rear] = shaft_cell(f, u, y);
				if (front)
					t.at(f, u, y, 6, *front);
				if (rear && u < 6)
					t.at(f, u, y, 5, *rear);
			}
	for (int y = 2; y <= 16; ++y)
		t.ring(y, 7, 7, [y](int f, int u) -> std::optional<Part> {
			if (std::abs(u) < 6)
				return std::nullopt;
			return y < 16 ? b(ASHLAR) : stair(ASHLAR_STAIRS, f);
		});
}

std::pair<Part, Block> dial(int u, int dy)
{
	auto in_disc = [](int x, int y) { return x * x + y * y <= 12; };
	if (std::abs(dy) == 4)
		return {b(PANEL), ASHLAR};
	if (!in_disc(u, dy))
		return {b(std::abs(u) == 3 && std::abs(dy) == 3 ? GILT : LEAF), ASHLAR};
	if ((u == 0 && dy == 0) || (u >= 1 && u <= 3 && dy == 0) ||
			(u == 0 && (dy == 1 || dy == 2)))
		return {b(HANDS), SEA_LANTERN};
	return {b(WHITE_STAINED_GLASS), SEA_LANTERN};
}

bool on_ring(int u, int dy)
{
	auto inside = [](int x, int y) { return x * x + y * y <= 12; };
	return inside(u, dy) && !(inside(u + 1, dy) && inside(u - 1, dy) &&
									inside(u, dy + 1) && inside(u, dy - 1));
}

void clock_stage(Tower &t)
{
	t.ring(CORNICE, 7, 7, [](int f, int) { return stair(ASHLAR_STAIRS, f, true); });
	t.ring(CORNICE, 6, 6, [](int, int) { return b(ASHLAR); });
	for (int y = CORNICE + 1; y <= SHIELDS; ++y) {
		const int dy = y - DIAL_Y;
		for (int f = 0; f < 4; ++f) {
			for (int u = -6; u <= 6; ++u) {
				const int a = std::abs(u);
				std::optional<Part> front;
				Block rear = ASHLAR;
				if (y < INSCRIPTION && a <= 4 && a % 2 == 0) {
					if (y == INSCRIPTION - 1)
						front = stair(ASHLAR_STAIRS, f, true);
					rear = BLUE_STAINED_GLASS;
				} else if (y < INSCRIPTION)
					front = b(a == 5 ? CARVED : PANEL);
				else if (a == 4)
					front = b(y % 2 == 0 ? LEAF : PANEL);
				else if (y == INSCRIPTION && a < 4)
					front = b(LAPIS_BLOCK);
				else if (y == SHIELDS && a < 4)
					front = b(a % 2 ? WHITE_CONCRETE : PANEL);
				else if (a < 4) {
					auto [p, back_block] = dial(u, dy);
					front = p;
					rear = back_block;
				} else if (a == 5 && (y == 53 || y == 57))
					front = b(CARVED);
				else if (a == 5)
					front = b(PANEL);
				else
					front = b(ASHLAR);
				if (front)
					t.at(f, u, y, 6, *front);
				else {
					auto [x, z] = Tower::cell(f, u, 6);
					t.clear(x, y, z);
				}
				if (a < 6)
					t.at(f, u, y, 5, b(rear));
				if (rear == BLUE_STAINED_GLASS)
					t.at(f, u, y, 4, b(BLACK_CONCRETE));
				if (a < 4 && std::abs(y - DIAL_Y) < 4 && on_ring(u, dy))
					t.at(f, u, y, 7,
							{POLISHED_BLACKSTONE_BUTTON, Kind::Button,
									static_cast<std::uint8_t>(f)});
			}
			if (y == SHIELDS || y == INSCRIPTION)
				t.at(f, 6, y, 7, stair(ASHLAR_STAIRS, f, true));
		}
	}
}

void belfry(Tower &t)
{
	t.ring(SHIELDS + 1, 6, 6, [](int, int u) -> std::optional<Part> {
		const int a = std::abs(u);
		if (a == 4)
			return b(PANEL);
		if (a == 6)
			return b(CARVED);
		if (a % 2 == 0)
			return b(LEAF);
		return Part{PINNACLE, Kind::Joined};
	});
	t.ring(SHIELDS + 2, 6, 6, [](int, int u) -> std::optional<Part> {
		const int a = std::abs(u);
		if (a == 4)
			return b(LEAF);
		if (a % 2 == 1 || a == 6)
			return Part{PINNACLE, Kind::Joined};
		return std::nullopt;
	});
	t.fill(SHIELDS + 1, 4, b(DARK_OAK_PLANKS));
	t.ring(SHIELDS + 1, 5, 5, [](int, int) { return b(ASHLAR); });
	for (int y = BELFRY; y <= BELFRY + 3; ++y) {
		t.ring(y, 5, 5, [y](int f, int u) -> std::optional<Part> {
			const bool open = std::abs(u) <= 4 && u % 2 == 0;
			if (y == BELFRY + 3 && open)
				return stair(ASHLAR_STAIRS, f, true);
			if (open)
				return std::nullopt;
			if (y < BELFRY + 3 && (std::abs(u) == 1 || std::abs(u) == 3))
				return Part{PINNACLE, Kind::Joined};
			if (std::abs(u) == 5)
				return b(CARVED);
			return b(ASHLAR);
		});
		if (y < BELFRY + 3)
			t.fill(y, 3, b(DEEPSLATE_TILES));
	}
	for (int f = 0; f < 4; ++f)
		for (int y = SHIELDS + 3; y < CREST; ++y)
			t.at(f, 6, y, 6, {PINNACLE, Kind::Joined});
	t.fill(CREST, 5, b(PLATE));
	t.ring(CREST, 6, 6, [](int, int u) {
		return b((std::abs(u) == 1 || std::abs(u) == 5)
						 ? DARK_PRISMARINE
						 : (std::abs(u) == 3 ? RED_CONCRETE : LEAF));
	});
}

void roof(Tower &t)
{
	for (const auto &[y, half, step_layer] : ROOF)
		t.pyramid(y, half, step_layer);
	auto dormers = [&t](int y, int half, std::initializer_list<int> us) {
		for (int f = 0; f < 4; ++f)
			for (int u : us) {
				t.at(f, u, y, half, b(LOUVRE));
				t.at(f, u, y + 1, half, stair(PLATE_STAIRS, f));
			}
	};
	dormers(68, 5, {-3, -1, 1, 3});
	dormers(70, 4, {-2, 0, 2});
	for (int f = 0; f < 4; ++f) {
		for (int y = CREST + 1; y <= CREST + 4; ++y)
			t.at(f, 6, y, 6, {IRON_WALL, Kind::Joined});
		t.at(f, 6, CREST + 5, 6, b(LEAF));
	}
}

void lantern(Tower &t)
{
	t.fill(GALLERY, 3, b(PLATE));
	t.ring(GALLERY, 4, 4, [](int, int) { return Part{PLATE_SLAB, Kind::SlabTop}; });
	t.ring(GALLERY + 1, 4, 4, [](int, int) { return Part{IRON_BARS, Kind::Joined}; });
	for (int y = GALLERY + 1; y < LANTERN_HEAD; ++y) {
		t.ring(y, 3, 3, [](int, int u) -> std::optional<Part> {
			if (std::abs(u) == 3)
				return b(LEAF);
			if (std::abs(u) == 1)
				return Part{PINNACLE, Kind::Joined};
			return std::nullopt;
		});
		t.ring(y, 2, 2, [](int, int) { return b(BLACK_STAINED_GLASS); });
		t.set(C, y, C, b(y > GALLERY + 1 && y < LANTERN_HEAD - 1 ? GLOWSTONE : IRON));
	}
	t.ring(LANTERN_HEAD, 3, 3, [](int, int) { return b(LEAF); });
	t.fill(LANTERN_HEAD, 2, b(PLATE));
	t.ring(LANTERN_HEAD + 1, 3, 3, [](int, int u) -> std::optional<Part> {
		if (std::abs(u) == 0 || std::abs(u) == 3)
			return b(LEAF);
		return std::nullopt;
	});
	for (int f = 0; f < 4; ++f) {
		for (int y = GALLERY + 1; y < std::get<0>(SPIRE[0]); ++y)
			t.at(f, 4, y, 4, {IRON_WALL, Kind::Joined});
		t.at(f, 4, std::get<0>(SPIRE[0]), 4, b(LEAF));
	}
}

void spire(Tower &t)
{
	for (std::size_t i = 0; i < SPIRE.size(); ++i) {
		const auto [y, half, cut] = SPIRE[i];
		const int next = i + 1 < SPIRE.size() ? std::get<1>(SPIRE[i + 1]) : 0;
		t.pyramid(y, half, next < half);
		if (cut)
			for (int f = 0; f < 4; ++f) {
				auto [x, z] = Tower::cell(f, half, half);
				t.clear(x, y, z);
			}
	}
	for (int f = 0; f < 4; ++f) {
		for (int u : {-1, 1})
			t.at(f, u, std::get<0>(SPIRE[1]), 2, b(LEAF));
		t.at(f, 0, std::get<0>(SPIRE[5]), 1, b(LEAF));
	}
	const int top = std::get<0>(SPIRE.back());
	for (int y = top + 1; y < ORB; ++y)
		t.set(C, y, C, {PLATE_WALL, Kind::Joined});
	t.set(C, ORB, C, b(GILT));
	for (int y = ORB + 1; y < ORB + 3; ++y)
		t.set(C, y, C, {PLATE_WALL, Kind::Joined});
	t.set(C, ORB + 3, C, b(GILT));
}

void floodlights(Tower &t)
{
	auto light = [&t](int f, int u, int y, int d) {
		auto [x, z] = Tower::cell(f, u, d);
		assert(!t.get(x, y, z));
		t.set(x, y, z, {LIGHT, Kind::Light, 0, false, 15});
	};
	for (int f = 0; f < 4; ++f) {
		for (int u : {-3, 3}) {
			for (int y = 8; y < CORNICE; y += 6)
				light(f, u, y, 7);
			light(f, u, BELFRY + 2, 6);
		}
		for (int y : {52, 58})
			for (int u : {-5, 5})
				light(f, u, y, 7);
		light(f, 0, std::get<0>(ROOF[2]), 5);
		light(f, 0, std::get<0>(SPIRE[2]), 3);
		light(f, 0, std::get<0>(SPIRE[7]), 2);
	}
}

bool full(std::optional<Part> part)
{
	return part && part->kind == Kind::Block;
}
StairShape stair_shape(const Tower &t, Pos pos, Dir facing, bool top)
{
	auto [x, y, z] = pos;
	auto at = [&t, x, y, z, top](Dir d) -> std::optional<Dir> {
		auto [dx, dz] = step(d);
		auto p = t.get(x + dx, y, z + dz);
		if (p && p->kind == Kind::Stair && p->top == top)
			return static_cast<Dir>(p->face);
		return std::nullopt;
	};
	auto across = [facing](Dir d) {
		return ((d == Dir::N || d == Dir::S) != (facing == Dir::N || facing == Dir::S));
	};
	auto free = [&at, facing](Dir side) { return at(side) != facing; };
	if (auto front = at(facing); front && across(*front) && free(back(*front)))
		return *front == ccw(facing) ? StairShape::OuterLeft : StairShape::OuterRight;
	if (auto behind = at(back(facing)); behind && across(*behind) && free(*behind))
		return *behind == ccw(facing) ? StairShape::InnerLeft : StairShape::InnerRight;
	return StairShape::Straight;
}

std::uint8_t context(const Tower &t, Pos pos, Part part)
{
	auto [x, y, z] = pos;
	if (part.kind == Kind::Stair) {
		const auto shape = stair_shape(t, pos, static_cast<Dir>(part.face), part.top);
		auto it = std::find(SHAPES.begin(), SHAPES.end(), shape);
		return static_cast<std::uint8_t>(it - SHAPES.begin());
	}
	if (part.kind == Kind::Joined) {
		std::uint8_t mask = 0;
		for (std::size_t i = 0; i < DIRS.size(); ++i) {
			auto [dx, dz] = step(DIRS[i]);
			auto next = t.get(x + dx, y, z + dz);
			if (full(next) || (next && next->kind == Kind::Joined))
				mask |= 1U << i;
		}
		return mask;
	}
	return 0;
}

BlockWithProperties resolve(Part p, std::uint8_t ctx)
{
	switch (p.kind) {
	case Kind::Block:
		return BlockWithProperties::simple(p.block);
	case Kind::Stair: {
		auto v = create_stair_with_properties(p.block, STAIR_FACING[p.face], SHAPES[ctx]);
		return p.top ? top_stair(std::move(v)) : v;
	}
	case Kind::Joined: {
		const bool n = ctx & 1, e = ctx & 2, s = ctx & 4, w = ctx & 8;
		return connected_blocks::joined(p.block, {n, s, e, w});
	}
	case Kind::Button:
		return structure_kit::with_props(p.block,
				{{"face", "wall"}, {"facing", dir_name(static_cast<Dir>(p.face))},
						{"powered", "false"}});
	case Kind::Light:
		return structure_kit::with_props(
				LIGHT, {{"level", std::to_string(p.level)}, {"waterlogged", "false"}});
	case Kind::SlabTop:
		return structure_kit::with_props(
				p.block, {{"type", "top"}, {"waterlogged", "false"}});
	}
	return BlockWithProperties::simple(p.block);
}

} // namespace

PalettizedSchematic build()
{
	Tower t;
	plinth(t);
	shaft(t);
	clock_stage(t);
	belfry(t);
	roof(t);
	lantern(t);
	spire(t);
	floodlights(t);
	PalettizedSchematic result;
	result.width = SIDE;
	result.length = SIDE;
	std::map<std::pair<Part, std::uint8_t>, std::uint8_t, PartLess> slots;
	result.voxels.reserve(t.cells.size());
	for (const auto &[pos, part] : t.cells) {
		auto [x, y, z] = pos;
		const auto ctx = context(t, pos, part);
		auto key = std::make_pair(part, ctx);
		auto it = slots.find(key);
		std::uint8_t slot;
		if (it == slots.end()) {
			if (result.palette.size() >= 256)
				throw std::runtime_error(
						"Elizabeth Tower uses more than 256 block states");
			slot = static_cast<std::uint8_t>(result.palette.size());
			result.palette.push_back(resolve(part, ctx));
			slots.emplace(key, slot);
		} else
			slot = it->second;
		result.voxels.push_back({static_cast<std::int16_t>(x),
				static_cast<std::int16_t>(y), static_cast<std::int16_t>(z), slot});
	}
	return result;
}

} // namespace arnis::structures::elizabeth_tower
