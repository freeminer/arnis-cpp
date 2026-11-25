#include "stonehenge.h"

#include "../block_definitions.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <map>
#include <numbers>
#include <string_view>
#include <tuple>
#include <vector>

namespace arnis::structures::stonehenge
{
namespace
{
using namespace block_definitions;
constexpr int SIDE_X = 186, SIDE_Z = 172;
constexpr double CIRCLE_R = 15.45, LINTEL_HALF = 0.7;
enum class Kind : std::uint8_t
{
	Sarsen,
	Fallen,
	Blue,
	FallenBlue,
	Stump,
	Altar,
	Heel
};
struct StoneRow
{
	const char *name;
	Kind kind;
	int height, cx, cz, length, width, bearing;
};
constexpr StoneRow STONES[] = {{"1", Kind::Sarsen, 4, 128, -86, 21, 12, 57},
		{"2", Kind::Sarsen, 4, 143, -59, 23, 15, 74},
		{"3", Kind::Sarsen, 4, 152, -27, 20, 13, 71},
		{"4", Kind::Sarsen, 4, 154, 3, 21, 10, 94},
		{"5", Kind::Sarsen, 4, 150, 34, 20, 10, 102},
		{"6", Kind::Sarsen, 4, 138, 67, 23, 11, 118},
		{"7", Kind::Sarsen, 4, 122, 94, 20, 11, 127},
		{"8", Kind::Fallen, 1, 117, 136, 20, 15, 52},
		{"9a", Kind::Fallen, 1, 77, 143, 19, 15, 164},
		{"9b", Kind::Fallen, 1, 89, 161, 23, 15, 32},
		{"10", Kind::Sarsen, 4, 42, 145, 24, 10, 172},
		{"11", Kind::Sarsen, 3, 13, 155, 12, 8, 172},
		{"12", Kind::Fallen, 1, -20, 168, 50, 18, 81},
		{"14", Kind::Fallen, 1, -70, 114, 36, 19, 135},
		{"15", Kind::Fallen, 1, -84, 82, 17, 14, 44},
		{"16", Kind::Sarsen, 4, -131, 85, 21, 16, 53},
		{"19", Kind::Fallen, 1, -184, -7, 26, 21, 19},
		{"21", Kind::Sarsen, 4, -139, -67, 15, 12, 98},
		{"22", Kind::Sarsen, 4, -123, -95, 18, 10, 134},
		{"23", Kind::Sarsen, 4, -99, -115, 21, 7, 142},
		{"25", Kind::Fallen, 1, -64, -154, 42, 19, 179},
		{"26", Kind::Fallen, 1, -15, -154, 18, 14, 178},
		{"27", Kind::Sarsen, 4, 20, -151, 21, 10, 9},
		{"28", Kind::Sarsen, 4, 50, -146, 23, 13, 23},
		{"29", Kind::Sarsen, 4, 81, -131, 21, 13, 25},
		{"30", Kind::Sarsen, 4, 106, -113, 23, 15, 46},
		{"31", Kind::Blue, 2, 98, -65, 13, 5, 56},
		{"32", Kind::FallenBlue, 1, 111, -17, 16, 10, 6},
		{"32c", Kind::Stump, 0, 120, 23, 8, 3, 108},
		{"32d", Kind::Stump, 0, 118, 34, 5, 4, 42},
		{"32e", Kind::Blue, 2, 115, 42, 6, 5, 99},
		{"33", Kind::Blue, 2, 111, 53, 6, 4, 116},
		{"33e", Kind::Stump, 0, 77, 97, 11, 3, 34},
		{"33f", Kind::Stump, 0, 66, 100, 8, 4, 146},
		{"34", Kind::Stump, 0, 53, 106, 7, 6, 74},
		{"35a", Kind::FallenBlue, 1, 43, 112, 5, 4, 44},
		{"35b", Kind::FallenBlue, 1, 58, 141, 7, 4, 125},
		{"36", Kind::FallenBlue, 1, -18, 125, 15, 6, 100},
		{"37", Kind::Blue, 1, -31, 107, 11, 4, 21},
		{"38", Kind::FallenBlue, 1, -55, 100, 18, 12, 32},
		{"39", Kind::FallenBlue, 1, -60, 86, 19, 12, 89},
		{"40", Kind::FallenBlue, 1, -69, 80, 24, 10, 94},
		{"40c", Kind::Stump, 0, -101, 65, 6, 3, 43},
		{"40g", Kind::Stump, 0, -120, 32, 6, 5, 62},
		{"41", Kind::FallenBlue, 1, -129, 18, 19, 6, 119},
		{"41d", Kind::Stump, 0, -113, -32, 5, 2, 114},
		{"42", Kind::FallenBlue, 1, -94, -67, 15, 8, 82},
		{"42c", Kind::Stump, 0, -78, -86, 7, 5, 149},
		{"43", Kind::FallenBlue, 1, -67, -97, 12, 5, 72},
		{"44", Kind::FallenBlue, 1, -50, -71, 12, 5, 132},
		{"45", Kind::FallenBlue, 1, -38, -121, 21, 7, 75},
		{"46", Kind::Blue, 2, 41, -114, 8, 5, 23},
		{"47", Kind::Blue, 2, 57, -108, 9, 6, 24},
		{"48", Kind::FallenBlue, 1, 65, -93, 11, 8, 46},
		{"49", Kind::Blue, 2, 81, -86, 10, 4, 39},
		{"51", Kind::Sarsen, 5, 86, 23, 24, 14, 131},
		{"52", Kind::Sarsen, 5, 67, 42, 25, 15, 140},
		{"53", Kind::Sarsen, 5, 19, 71, 21, 11, 154},
		{"54", Kind::Sarsen, 5, -5, 83, 22, 15, 177},
		{"55a", Kind::Fallen, 2, -54, 58, 34, 24, 129},
		{"55b", Kind::Fallen, 2, -29, 34, 34, 23, 151},
		{"56", Kind::Sarsen, 7, -74, 41, 21, 9, 47},
		{"57", Kind::Sarsen, 5, -82, -12, 24, 10, 116},
		{"58", Kind::Sarsen, 5, -68, -36, 25, 10, 125},
		{"59a", Kind::Fallen, 1, -24, -64, 37, 22, 44},
		{"59b", Kind::Fallen, 2, -7, -42, 21, 16, 12},
		{"59c", Kind::Fallen, 1, 2, -29, 21, 11, 147},
		{"60", Kind::Sarsen, 5, -10, -88, 24, 13, 149},
		{"61", Kind::Blue, 2, 76, 8, 7, 5, 133},
		{"61a", Kind::Stump, 0, 55, 24, 3, 3, 45},
		{"62", Kind::Blue, 2, 44, 41, 6, 5, 128},
		{"63", Kind::Blue, 2, 30, 50, 8, 5, 146}, {"64", Kind::Blue, 1, -2, 59, 4, 4, 12},
		{"65", Kind::Blue, 1, -18, 55, 9, 4, 24},
		{"67", Kind::Blue, 1, -49, 21, 21, 15, 88},
		{"68", Kind::Blue, 2, -58, 20, 12, 7, 102},
		{"69", Kind::Blue, 2, -62, -11, 7, 6, 111},
		{"70", Kind::Blue, 2, -54, -25, 8, 4, 114},
		{"70a", Kind::Stump, 0, -47, -41, 5, 3, 6},
		{"70b", Kind::Stump, 0, -36, -50, 4, 4, 42},
		{"72", Kind::FallenBlue, 1, -10, -74, 13, 8, 142},
		{"80", Kind::Altar, 1, -28, 15, 24, 11, 15},
		{"91", Kind::Fallen, 1, 403, 202, 27, 17, 28},
		{"93", Kind::Sarsen, 2, -381, -191, 13, 11, 60},
		{"95", Kind::Fallen, 1, 351, -276, 62, 18, 152},
		{"96", Kind::Heel, 4, 609, -495, 30, 24, 40},
		{"120", Kind::Fallen, 1, -178, -26, 17, 14, 162},
		{"127", Kind::Fallen, 1, 1, -159, 25, 11, 96},
		{"150", Kind::FallenBlue, 1, 115, -29, 14, 5, 124},
		{"156", Kind::Fallen, 2, -34, -1, 28, 9, 116},
		{"160a", Kind::Fallen, 1, 9, -52, 13, 13, 107},
		{"160b", Kind::Fallen, 1, 26, -38, 15, 11, 86},
		{"160c", Kind::Fallen, 1, 38, -18, 13, 12, 175}};

constexpr std::pair<std::string_view, std::string_view> CIRCLE_LINTELS[] = {
		{"29", "30"}, {"30", "1"}, {"1", "2"}, {"4", "5"}, {"6", "7"}, {"21", "22"}};
constexpr std::pair<std::string_view, std::string_view> TRILITHON_LINTELS[] = {
		{"51", "52"}, {"53", "54"}, {"57", "58"}};
constexpr std::array<std::uint8_t, 120> BANK_IN{31, 33, 39, 0, 35, 33, 33, 33, 33, 33, 31,
		33, 0, 0, 0, 0, 0, 0, 43, 25, 27, 33, 41, 35, 33, 29, 29, 33, 33, 37, 39, 37, 33,
		31, 31, 31, 33, 35, 37, 35, 33, 33, 33, 33, 33, 35, 35, 37, 37, 35, 33, 35, 27,
		15, 15, 15, 21, 41, 0, 0, 35, 35, 37, 39, 41, 43, 41, 43, 43, 39, 35, 35, 35, 35,
		37, 37, 37, 37, 37, 0, 0, 0, 0, 0, 39, 39, 39, 39, 39, 39, 37, 37, 41, 0, 39, 39,
		39, 39, 37, 41, 0, 0, 0, 39, 27, 31, 33, 29, 23, 29, 35, 0, 0, 0, 0, 0, 39, 37,
		29, 31};
constexpr std::array<std::uint8_t, 120> BANK_OUT{57, 57, 55, 0, 49, 53, 55, 55, 55, 53,
		55, 55, 0, 0, 0, 0, 0, 0, 57, 57, 57, 53, 51, 53, 53, 55, 55, 53, 51, 49, 49, 51,
		55, 55, 55, 55, 55, 51, 53, 55, 55, 55, 53, 55, 55, 57, 59, 55, 57, 59, 59, 59,
		59, 57, 57, 59, 61, 57, 0, 0, 59, 59, 59, 59, 57, 57, 55, 57, 59, 61, 63, 63, 63,
		61, 61, 61, 61, 61, 61, 0, 0, 0, 0, 0, 61, 61, 61, 61, 61, 61, 61, 61, 59, 0, 59,
		61, 61, 61, 63, 59, 0, 0, 0, 63, 63, 63, 63, 63, 61, 59, 59, 0, 0, 0, 0, 0, 63,
		63, 59, 57};
constexpr std::array<std::uint8_t, 120> DITCH_IN{63, 63, 63, 61, 63, 63, 63, 63, 63, 63,
		59, 59, 61, 0, 0, 0, 0, 0, 63, 63, 61, 61, 61, 59, 59, 61, 61, 61, 61, 59, 57, 59,
		61, 61, 61, 61, 61, 61, 61, 61, 61, 59, 57, 59, 61, 63, 65, 63, 63, 63, 65, 63,
		63, 63, 63, 65, 65, 65, 0, 0, 67, 67, 65, 65, 65, 63, 63, 65, 67, 69, 69, 69, 69,
		69, 69, 69, 69, 71, 71, 0, 0, 0, 0, 0, 69, 69, 67, 67, 69, 69, 69, 67, 67, 65, 67,
		67, 67, 69, 69, 67, 63, 61, 69, 71, 69, 69, 69, 69, 69, 67, 65, 0, 0, 0, 0, 0, 0,
		0, 65, 63};
constexpr std::array<std::uint8_t, 120> DITCH_OUT{81, 79, 75, 73, 73, 75, 75, 73, 73, 71,
		73, 73, 75, 0, 0, 0, 0, 0, 79, 77, 75, 77, 75, 75, 75, 75, 77, 77, 77, 77, 77, 77,
		77, 77, 81, 79, 75, 75, 75, 79, 79, 77, 75, 75, 75, 79, 79, 79, 77, 79, 79, 79,
		81, 79, 77, 77, 77, 77, 0, 0, 79, 79, 79, 79, 77, 75, 75, 75, 79, 83, 81, 83, 83,
		83, 85, 83, 79, 79, 77, 0, 0, 0, 0, 0, 83, 81, 79, 79, 79, 79, 79, 77, 77, 77, 79,
		79, 81, 81, 83, 83, 89, 89, 85, 85, 85, 85, 83, 81, 79, 81, 81, 0, 0, 0, 0, 0, 0,
		0, 83, 85};
constexpr double AVENUE_BEARING = 49.5;
constexpr std::array<std::array<double, 4>, 2> AVENUE_BANKS{
		{{104.0, 150.0, -10.0, -8.0}, {104.0, 150.0, 5.5, 7.5}}};
constexpr std::array<std::array<double, 4>, 2> AVENUE_DITCHES{
		{{62.0, 74.0, -13.0, -11.0}, {62.0, 74.0, 10.0, 12.0}}};

using Cell = std::tuple<int, int, int>;
struct Henge
{
	std::map<Cell, Block> cells;
};
struct Stone
{
	std::string_view name;
	Kind kind;
	int height;
	double cx, cz, length, width, bearing;
	std::vector<std::tuple<int, int, double>> cells;
};

std::uint32_t noise(int x, int y, int z, std::uint32_t salt)
{
	std::uint32_t h = static_cast<std::uint32_t>(x) * 0x9E379B1U ^
					  static_cast<std::uint32_t>(y) * 0x85EBCA77U ^
					  static_cast<std::uint32_t>(z) * 0xC2B2AE3DU ^ salt * 0x27D4EB2FU;
	h ^= h >> 15;
	h *= 0x2C1B3C6DU;
	h ^= h >> 12;
	h *= 0x297A2D39U;
	return h ^ (h >> 15);
}
void set(Henge &h, int x, int y, int z, Block b)
{
	h.cells[{CENTRE_X + x, GROUND + y, CENTRE_Z + z}] = b;
}
bool has(const Henge &h, int x, int y, int z)
{
	return h.cells.contains({CENTRE_X + x, GROUND + y, CENTRE_Z + z});
}
void cap(Henge &h, int x, int y, int z)
{
	for (int yy = y; yy < y + 2; ++yy) {
		auto key = Cell{CENTRE_X + x, GROUND + yy, CENTRE_Z + z};
		auto it = h.cells.find(key);
		if (it != h.cells.end() && (it->second == GRASS || it->second == AIR))
			h.cells.erase(it);
	}
}
Block sarsen(int x, int y, int z, bool top, bool lying)
{
	const auto n = noise(x, y, z, 1) % 100;
	const int moss = top ? 30 : lying ? 18 : 12;
	return n < moss		   ? MOSSY_COBBLESTONE
		   : n < moss + 24 ? TUFF
		   : n < moss + 40 ? STONE
						   : ANDESITE;
}
Block bluestone(int x, int y, int z)
{
	const auto n = noise(x, y, z, 2) % 100;
	return n <= 39	 ? CYAN_TERRACOTTA
		   : n <= 54 ? LIGHT_BLUE_TERRACOTTA
		   : n <= 74 ? COBBLED_DEEPSLATE
					 : DEEPSLATE;
}
Block altar(int x, int y, int z)
{
	return noise(x, y, z, 3) % 100 < 30 ? GREEN_STAINED_HARDENED_CLAY : TUFF;
}

std::vector<std::tuple<int, int, double>> footprint(
		double cx, double cz, double length, double width, double degrees)
{
	const double radians = degrees * std::numbers::pi / 180.0;
	const double s = std::sin(radians), c = std::cos(radians);
	const int reach = static_cast<int>(std::ceil(std::max(length, width) / 2.0)) + 1;
	const int bx = static_cast<int>(std::floor(cx)),
			  bz = static_cast<int>(std::floor(cz));
	std::vector<std::tuple<int, int, double>> cells;
	for (int z = bz - reach; z <= bz + reach; ++z)
		for (int x = bx - reach; x <= bx + reach; ++x) {
			const double px = x + 0.5 - cx, pz = z + 0.5 - cz;
			const double u = (px * c + pz * s) / (length / 2.0);
			const double v = (pz * c - px * s) / (width / 2.0);
			if (std::pow(u, 4) + std::pow(v, 4) <= 1.0)
				cells.emplace_back(x, z, u);
		}
	if (cells.empty())
		cells.emplace_back(bx, bz, 0.0);
	return cells;
}
std::vector<Stone> stones()
{
	std::vector<Stone> out;
	out.reserve(std::size(STONES));
	for (const auto &r : STONES) {
		Stone stone{r.name, r.kind, r.height, r.cx / 10.0, r.cz / 10.0, r.length / 10.0,
				r.width / 10.0, static_cast<double>(r.bearing), {}};
		stone.cells =
				footprint(stone.cx, stone.cz, stone.length, stone.width, stone.bearing);
		out.push_back(std::move(stone));
	}
	return out;
}

void heel_stone(Henge &h, const Stone &stone)
{
	const double norm = std::hypot(stone.cx, stone.cz);
	const double lx = -stone.cx / norm, lz = -stone.cz / norm;
	for (int y = -2; y < stone.height; ++y) {
		const double k = std::max(0, y);
		const double ox = stone.cx + lx * 0.5 * k, oz = stone.cz + lz * 0.5 * k;
		const double shrink = 1.0 - 0.12 * k;
		for (const auto &[x, z, _] : footprint(
					 ox, oz, stone.length * shrink, stone.width * shrink, stone.bearing))
			set(h, x, y, z, sarsen(x, y, z, y == stone.height - 1, false));
	}
}
void place_stone(Henge &h, const Stone &stone, std::uint32_t i, bool flat)
{
	for (const auto &[x, z, u] : stone.cells) {
		if (stone.kind == Kind::Sarsen || stone.kind == Kind::Blue) {
			const bool rough = !flat && stone.cells.size() > 2 && std::abs(u) > 0.5;
			const int top = stone.height - (rough && noise(x, 0, z, i) % 2 == 0);
			for (int y = -2; y < top; ++y)
				set(h, x, y, z,
						stone.kind == Kind::Blue ? bluestone(x, y, z)
												 : sarsen(x, y, z, y == top - 1, false));
			cap(h, x, top, z);
		} else if (stone.kind == Kind::Fallen || stone.kind == Kind::FallenBlue ||
				   stone.kind == Kind::Altar) {
			const int top = stone.height > 1 && std::abs(u) < 0.6 ? 2 : 1;
			for (int y = -1; y < top; ++y) {
				const Block block = stone.kind == Kind::FallenBlue ? bluestone(x, y, z)
									: stone.kind == Kind::Altar
											? altar(x, y, z)
											: sarsen(x, y, z, y == top - 1, true);
				set(h, x, y, z, block);
			}
			cap(h, x, top, z);
		} else if (stone.kind == Kind::Stump)
			set(h, x, -1, z, bluestone(x, -1, z));
	}
	if (stone.kind == Kind::Heel)
		heel_stone(h, stone);
	if (stone.name == "56")
		set(h, static_cast<int>(std::floor(stone.cx)), stone.height,
				static_cast<int>(std::floor(stone.cz)), SMOOTH_STONE_SLAB);
}

void circle_lintel(Henge &h, const Stone &a, const Stone &b)
{
	const int y = std::max(a.height, b.height);
	const double ta = std::atan2(a.cz, a.cx);
	auto turn = [ta](double t) { return std::remainder(t - ta, 2.0 * std::numbers::pi); };
	const double span = turn(std::atan2(b.cz, b.cx));
	const double ext = 0.45 / CIRCLE_R;
	const double t0 = std::min(span, 0.0) - ext, t1 = std::max(span, 0.0) + ext;
	const int reach = static_cast<int>(std::ceil(CIRCLE_R)) + 1;
	for (int z = -reach; z <= reach; ++z)
		for (int x = -reach; x <= reach; ++x) {
			const double px = x + 0.5, pz = z + 0.5, angle = turn(std::atan2(pz, px));
			if (std::abs(std::hypot(px, pz) - CIRCLE_R) <= LINTEL_HALF && angle >= t0 &&
					angle <= t1)
				set(h, x, y, z, sarsen(x, y, z, true, false));
		}
}
void trilithon_lintel(Henge &h, const Stone &a, const Stone &b)
{
	const int y = std::max(a.height, b.height);
	const double dx = b.cx - a.cx, dz = b.cz - a.cz, length = std::hypot(dx, dz);
	const double ux = dx / length, uz = dz / length;
	const int bx = static_cast<int>(std::floor(a.cx)),
			  bz = static_cast<int>(std::floor(a.cz));
	const int reach = static_cast<int>(std::ceil(length)) + 3;
	for (int z = bz - reach; z <= bz + reach; ++z)
		for (int x = bx - reach; x <= bx + reach; ++x) {
			const double px = x + 0.5 - a.cx, pz = z + 0.5 - a.cz;
			const double along = px * ux + pz * uz;
			if (along >= -1.0 && along <= length + 1.0 &&
					std::abs(px * uz - pz * ux) <= LINTEL_HALF)
				set(h, x, y, z, sarsen(x, y, z, true, false));
		}
}
void turf(Henge &h, const std::vector<Stone> &all)
{
	for (const auto &stone : all) {
		const int reach = stone.kind == Kind::Heel ? 1 : 2;
		for (const auto &[sx, sz, _] : stone.cells)
			for (int z = sz - reach; z <= sz + reach; ++z)
				for (int x = sx - reach; x <= sx + reach; ++x) {
					if ((x - sx) * (x - sx) + (z - sz) * (z - sz) > reach * reach + 1)
						continue;
					bool occupied = false;
					for (int y = -2; y <= 9; ++y)
						occupied = occupied || has(h, x, y, z);
					if (!occupied) {
						set(h, x, -1, z, GRASS_BLOCK);
						set(h, x, 0, z, noise(x, 7, z, 4) % 100 < 55 ? GRASS : AIR);
					}
				}
	}
}

std::optional<std::pair<double, double>> ring_band(
		const std::array<std::uint8_t, 120> &inner,
		const std::array<std::uint8_t, 120> &outer, double bearing)
{
	const double pos = bearing / 3.0;
	const auto i = static_cast<std::size_t>(static_cast<int>(std::floor(pos)) % 120);
	const auto j = (i + 1) % 120;
	const double f = pos - std::floor(pos);
	auto radius = [](std::uint8_t v) { return 36.0 + v / 4.0; };
	if (inner[i] == 0 && inner[j] == 0)
		return std::nullopt;
	if (inner[i] == 0 || inner[j] == 0) {
		const auto k = f < 0.5 ? i : j;
		if (!inner[k])
			return std::nullopt;
		return std::pair{radius(inner[k]), radius(outer[k])};
	}
	return std::pair{radius(inner[i]) * (1.0 - f) + radius(inner[j]) * f,
			radius(outer[i]) * (1.0 - f) + radius(outer[j]) * f};
}
void bank(Henge &h, int x, int z)
{
	set(h, x, -1, z, DIRT);
	set(h, x, 0, z, GRASS_BLOCK);
	set(h, x, 1, z, noise(x, 7, z, 4) % 100 < 55 ? GRASS : AIR);
}
void ditch(Henge &h, int x, int z)
{
	set(h, x, -2, z, GRASS_BLOCK);
	set(h, x, -1, z, noise(x, 7, z, 4) % 100 < 55 ? GRASS : AIR);
	set(h, x, 0, z, AIR);
}
void earthworks(Henge &h)
{
	const double radians = AVENUE_BEARING * std::numbers::pi / 180.0;
	const double s = std::sin(radians), c = std::cos(radians);
	for (int z = -CENTRE_Z; z < SIDE_Z - CENTRE_Z; ++z)
		for (int x = -CENTRE_X; x < SIDE_X - CENTRE_X; ++x) {
			const double px = x + 0.5, pz = z + 0.5;
			const double r = std::hypot(px, pz);
			const double bearing = std::fmod(
					std::atan2(px, -pz) * 180.0 / std::numbers::pi + 360.0, 360.0);
			const auto in_band = [r](auto band) {
				return band && r >= band->first && r <= band->second;
			};
			const double along = px * s - pz * c, across = px * c + pz * s;
			auto in_strips = [along, across](const auto &strips) {
				return std::any_of(
						strips.begin(), strips.end(), [along, across](const auto &v) {
							return along >= v[0] && along <= v[1] && across >= v[2] &&
								   across <= v[3];
						});
			};
			if (in_band(ring_band(BANK_IN, BANK_OUT, bearing)) || in_strips(AVENUE_BANKS))
				bank(h, x, z);
			else if (in_band(ring_band(DITCH_IN, DITCH_OUT, bearing)) ||
					 in_strips(AVENUE_DITCHES))
				ditch(h, x, z);
		}
}

PalettizedSchematic finish(const Henge &h)
{
	PalettizedSchematic out;
	out.width = SIDE_X;
	out.length = SIDE_Z;
	std::map<content_t, std::uint8_t> slots;
	for (const auto &[pos, block] : h.cells) {
		const auto id = block.id();
		auto it = slots.find(id);
		std::uint8_t slot;
		if (it == slots.end()) {
			slot = static_cast<std::uint8_t>(out.palette.size());
			out.palette.push_back(BlockWithProperties::simple(block));
			slots.emplace(id, slot);
		} else
			slot = it->second;
		const auto [x, y, z] = pos;
		out.voxels.push_back({static_cast<std::int16_t>(x), static_cast<std::int16_t>(y),
				static_cast<std::int16_t>(z), slot});
	}
	return out;
}

} // namespace

PalettizedSchematic build()
{
	Henge h;
	earthworks(h);
	auto all = stones();
	auto is_bearer = [](std::string_view name) {
		for (const auto &[a, b] : CIRCLE_LINTELS)
			if (name == a || name == b)
				return true;
		for (const auto &[a, b] : TRILITHON_LINTELS)
			if (name == a || name == b)
				return true;
		return false;
	};
	for (std::size_t i = 0; i < all.size(); ++i)
		place_stone(h, all[i], i, is_bearer(all[i].name));
	auto find = [&all](std::string_view name) -> const Stone & {
		return *std::find_if(all.begin(), all.end(),
				[name](const Stone &s) { return s.name == name; });
	};
	for (const auto &[a, b] : CIRCLE_LINTELS)
		circle_lintel(h, find(a), find(b));
	for (const auto &[a, b] : TRILITHON_LINTELS)
		trilithon_lintel(h, find(a), find(b));
	turf(h, all);
	return finish(h);
}

} // namespace arnis::structures::stonehenge
