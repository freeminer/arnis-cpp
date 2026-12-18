#include "september_11_memorial.h"

#include "../block_definitions.h"
#include "../element_processing/structure_kit.h"

#include <cmath>
#include <algorithm>
#include <map>
#include <optional>
#include <tuple>

namespace arnis::structures::september_11_memorial
{
namespace
{
constexpr double BEARING_DEG = 29.12;
constexpr double BRINK = 27.1;
constexpr double LIP = 7.45;
constexpr double VOID = 6.3;
constexpr double FALLS = 1.0;
constexpr double PARAPET = 29.33;
constexpr double PARAPET_WIDTH = 1.0;
constexpr double CHAMFER = 1.73;
constexpr int FALL = 9;
const Block WALL = POLISHED_BLACKSTONE;
const Block FLOOR = BLACK_CONCRETE;
const Block LIP_STONE = POLISHED_DEEPSLATE;
const Block PANEL = POLISHED_BLACKSTONE_BRICK_STAIRS;
const Block PLINTH = POLISHED_BLACKSTONE;

enum class Part
{
	Parapet,
	Weir,
	Falls,
	Pool,
	Lip,
	VoidFalls,
	Void
};

std::optional<Part> part(double u, double v, double k)
{
	const double a = std::max(std::abs(u), std::abs(v));
	const double s = std::abs(u) + std::abs(v);
	const double half = PARAPET_WIDTH * k / 2.0;
	const double cut = 2.0 * PARAPET - CHAMFER;
	if (a >= PARAPET + half || s > cut + half * std::sqrt(2.0))
		return std::nullopt;
	if (a >= PARAPET - half || s >= cut - half * std::sqrt(2.0))
		return Part::Parapet;
	if (a >= BRINK)
		return Part::Weir;
	if (a >= BRINK - FALLS * k)
		return Part::Falls;
	if (a >= VOID + std::max(LIP - VOID, k))
		return Part::Pool;
	if (a >= VOID)
		return Part::Lip;
	if (a >= VOID - FALLS * k)
		return Part::VoidFalls;
	return Part::Void;
}

BlockWithProperties panel(double u, double v, double sin, double cos)
{
	double tx, tz;
	if (std::abs(u) >= std::abs(v)) {
		tx = -std::copysign(sin, u);
		tz = std::copysign(cos, u);
	} else {
		tx = -std::copysign(cos, v);
		tz = -std::copysign(sin, v);
	}
	const char *facing = std::abs(tx) >= std::abs(tz) ? (tx > 0 ? "east" : "west")
													  : (tz > 0 ? "south" : "north");
	return structure_kit::with_props(PANEL, {{"facing", facing}, {"half", "bottom"}});
}

PalettizedSchematic draw(int side, double bearing)
{
	const double radians = bearing * std::acos(-1.0) / 180.0;
	const double sin = std::sin(radians), cos = std::cos(radians);
	const double k = std::abs(sin) + std::abs(cos);
	const double centre = side / 2.0;
	PalettizedSchematic out;
	out.width = side;
	out.length = side;
	std::map<std::tuple<content_t, std::string>, std::uint8_t> slots;
	auto put = [&](int x, int y, int z, BlockWithProperties block) {
		std::string key;
		std::vector<std::pair<std::string, std::string>> properties(
				block.property_values().begin(), block.property_values().end());
		std::sort(properties.begin(), properties.end());
		for (const auto &[name, value] : properties)
			key += name + "=" + value + ";";
		const auto slot_key = std::make_tuple(block.block.id(), key);
		auto it = slots.find(slot_key);
		if (it == slots.end()) {
			const auto slot = static_cast<std::uint8_t>(out.palette.size());
			out.palette.push_back(std::move(block));
			it = slots.emplace(slot_key, slot).first;
		}
		out.voxels.push_back({static_cast<std::int16_t>(x), static_cast<std::int16_t>(y),
				static_cast<std::int16_t>(z), it->second});
	};
	auto simple = [](Block b) { return BlockWithProperties::simple(b); };
	auto water = [](const char *level) {
		return structure_kit::with_props(WATER, {{"level", level}});
	};
	for (int z = 0; z < side; ++z)
		for (int x = 0; x < side; ++x) {
			const double dx = x + 0.5 - centre, dz = z + 0.5 - centre;
			const double u = dx * sin - dz * cos;
			const double v = dx * cos + dz * sin;
			const auto section = part(u, v, k);
			if (!section)
				continue;
			switch (*section) {
			case Part::Parapet:
				put(x, PLAZA, z, simple(PLINTH));
				put(x, PLAZA + 1, z, panel(u, v, sin, cos));
				break;
			case Part::Weir:
				put(x, PLAZA, z, simple(WATER));
				for (int y = PLAZA - FALL - 1; y < PLAZA; ++y)
					put(x, y, z, simple(WALL));
				break;
			case Part::Falls:
				put(x, PLAZA, z, water("1"));
				for (int y = PLAZA - FALL + 1; y < PLAZA; ++y)
					put(x, y, z, water("8"));
				put(x, PLAZA - FALL, z, simple(WATER));
				put(x, PLAZA - FALL - 1, z, simple(FLOOR));
				break;
			case Part::Pool:
				put(x, PLAZA - FALL, z, simple(WATER));
				put(x, PLAZA - FALL - 1, z, simple(FLOOR));
				break;
			case Part::Lip:
				put(x, PLAZA - FALL, z, simple(WATER));
				put(x, PLAZA - FALL - 1, z, simple(LIP_STONE));
				for (int y = 0; y < PLAZA - FALL - 1; ++y)
					put(x, y, z, simple(WALL));
				break;
			case Part::VoidFalls:
				put(x, PLAZA - FALL, z, water("1"));
				for (int y = 2; y < PLAZA - FALL; ++y)
					put(x, y, z, water("8"));
				put(x, 1, z, simple(WATER));
				put(x, 0, z, simple(FLOOR));
				break;
			case Part::Void:
				put(x, 1, z, simple(WATER));
				put(x, 0, z, simple(FLOOR));
				break;
			}
		}
	return out;
}
} // namespace

PalettizedSchematic build_square()
{
	return draw(SQUARE_SIDE, 0.0);
}
PalettizedSchematic build()
{
	return draw(NORTH_SIDE, BEARING_DEG);
}
} // namespace arnis::structures::september_11_memorial
