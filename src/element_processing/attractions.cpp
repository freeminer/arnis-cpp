#include "attractions.h"

#include "../block_definitions.h"
#include "connected_blocks.h"
#include "../mapillary/geometry.h"
#include "../unicode_text.h"
#include "structure_kit.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <iomanip>
#include <iterator>
#include <memory>
#include <nlohmann/json.hpp>
#include <sstream>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_set>

namespace arnis::attractions
{
namespace
{
constexpr double TAU = 6.28318530717958647692;
constexpr double PI = 3.14159265358979323846;
const Block RAINBOW[] = {RED_CONCRETE, ORANGE_CONCRETE, YELLOW_CONCRETE, LIME_CONCRETE,
		LIGHT_BLUE_CONCRETE, BLUE_CONCRETE, PURPLE_CONCRETE, PINK_CONCRETE};

std::string lower_name(std::string_view input)
{
	return unicode_text::lowercase(input);
}

bool unicode_word_char(std::string_view text, std::size_t offset)
{
	const auto [codepoint, _] = unicode_text::codepoint_at(text, offset);
	return unicode_text::is_alphanumeric(codepoint);
}

enum class Ride
{
	Carousel,
	Swing,
	StarFlyer,
	Wheel,
	Tower,
	Ship,
	Bumper,
	Teacups,
	Spinner
};
struct Site
{
	double x{}, z{}, length{}, width{};
	double ux{1.0}, uz{};
	std::vector<std::pair<int, int>> cells;
};
using OwnCells = std::unordered_set<std::uint64_t>;
using Cells = std::vector<std::pair<int, int>>;
std::uint64_t cell_key(int x, int z);
std::vector<std::pair<int, int>> ride_disc(double x, double z, double radius);

void fence_ring(WorldEditor &editor, const Site &site, const OwnCells &own,
		const BuildingFootprintBitmap &footprints, const RoadMaskBitmap &roads,
		std::uint64_t seed, double radius, int floor);

const std::string *tag(const tags_t &tags, const char *name)
{
	const auto it = tags.find(name);
	return it == tags.end() ? nullptr : &it->second;
}

std::optional<Ride> hint(std::string name)
{
	name = lower_name(name);
	auto has = [&](std::initializer_list<const char *> values) {
		return std::any_of(values.begin(), values.end(),
				[&](const char *s) { return name.find(s) != std::string::npos; });
	};
	if (has({"schiffschaukel", "pirat", "viking", "galeone", "swinging ship"}))
		return Ride::Ship;
	const auto has_word = [&](const char *word) {
		for (std::size_t at = name.find(word); at != std::string::npos;
				at = name.find(word, at + 1)) {
			std::size_t previous = at;
			if (previous > 0) {
				--previous;
				while (previous > 0 &&
						(static_cast<unsigned char>(name[previous]) & 0xc0) == 0x80)
					--previous;
			}
			const bool left = at == 0 || !unicode_word_char(name, previous);
			const auto end = at + std::char_traits<char>::length(word);
			const bool right = end == name.size() || !unicode_word_char(name, end);
			if (left && right)
				return true;
		}
		return false;
	};
	if (has_word("eye") || has({"ferris", "wheel", "riesenrad", "grande roue", "ruota",
								   "noria", "reuzenrad", "diabelski", "pariserhjul"}))
		return Ride::Wheel;
	if (has({"kettenkarussell", "wellenflieger", "swing", "star flyer", "starflyer",
				"kettenflieger", "chairoplane"}))
		return Ride::Swing;
	if (has({"freifall", "freefall", "free fall", "fallturm", "power tower"}) ||
			has_word("drop"))
		return Ride::Tower;
	if (has({"bumper", "dodgem", "autoscooter", "autodrom", "skooter", "radiobil"}))
		return Ride::Bumper;
	if (has({"teacup", "tea cup", "tasse", "kopjes", "kaffeetass"}))
		return Ride::Teacups;
	if (has({"carousel", "carrousel", "karussell", "merry", "galopper", "manège"}))
		return Ride::Carousel;
	const auto has_tower_compound = [&] {
		for (std::size_t at = name.find("turm"); at != std::string::npos;
				at = name.find("turm", at + 1)) {
			const auto end = at + 4;
			if (end < name.size() && unicode_word_char(name, end))
				continue;
			std::size_t start = at;
			while (start > 0) {
				std::size_t previous = start - 1;
				while (previous > 0 &&
						(static_cast<unsigned char>(name[previous]) & 0xc0) == 0x80)
					--previous;
				if (!unicode_word_char(name, previous))
					break;
				start = previous;
			}
			if (std::string_view(name).substr(start, end - start).ends_with("sturm"))
				continue;
			return true;
		}
		return false;
	};
	if (has({"tower", "tårn", "la tour "}) || has_word("torre") || has_tower_compound())
		return Ride::Tower;
	return std::nullopt;
}

std::optional<Ride> kind(const tags_t &tags)
{
	const auto *a = tag(tags, "attraction");
	if (!a)
		return std::nullopt;
	const bool building = tags.contains("building") || tags.contains("building:part");
	const auto *name = tag(tags, "name");
	const auto named = [&]() { return name ? hint(*name) : std::nullopt; };
	Ride r;
	if (*a == "carousel") {
		auto h = named();
		r = h && (*h == Ride::Swing || *h == Ride::Teacups) ? *h : Ride::Carousel;
	} else if (*a == "swing_carousel" || *a == "swing_ride")
		r = Ride::Swing;
	else if (*a == "big_wheel")
		r = Ride::Wheel;
	else if (*a == "drop_tower")
		r = Ride::Tower;
	else if (*a == "pirate_ship" || *a == "swinging_ship" || *a == "dragon_swing" ||
			 *a == "swinging_boat")
		r = Ride::Ship;
	else if (*a == "teacup")
		r = Ride::Teacups;
	else if (*a == "bumper_car" && !building)
		r = Ride::Bumper;
	else if (*a == "amusement_ride" || *a == "kiddie_ride") {
		auto h = named();
		if (h)
			r = *h;
		else if (tag(tags, "man_made") && *tag(tags, "man_made") == "tower")
			r = Ride::Tower;
		else if (building)
			return std::nullopt;
		else
			r = Ride::Spinner;
	} else
		return std::nullopt;
	if (building && (r == Ride::Bumper || r == Ride::Spinner || r == Ride::Teacups))
		return std::nullopt;
	if (r == Ride::Spinner)
		for (const char *k :
				{"leisure", "landuse", "natural", "amenity", "highway", "waterway",
						"railway", "barrier", "tourism", "man_made", "roller_coaster"})
			if (tags.contains(k))
				return std::nullopt;
	if (r == Ride::Swing) {
		const auto *h = tag(tags, "height");
		const auto height = h ? mapillary::geodesy::parse_length_m(*h) : std::nullopt;
		// Ride classification follows Rust's height_m() threshold. The drawing
		// path independently rejects implausible explicit heights when sizing it.
		if ((height && *height >= 30.0 && *height < 400.0) ||
				(tag(tags, "man_made") && *tag(tags, "man_made") == "tower"))
			r = Ride::StarFlyer;
	}
	return r;
}

std::pair<Block, Block> ride_colours(const tags_t &tags, std::uint64_t seed)
{
	static const Block palette[] = {RED_CONCRETE, YELLOW_CONCRETE, BLUE_CONCRETE,
			LIGHT_BLUE_CONCRETE, PINK_CONCRETE, ORANGE_CONCRETE, LIME_CONCRETE,
			PURPLE_CONCRETE, MAGENTA_CONCRETE};
	const auto *text = tag(tags, "colour");
	if (!text)
		text = tag(tags, "building:colour");
	const Block main = text ? structure_kit::concrete_for_colour(*text).value_or(
									  palette[seed % std::size(palette)])
							: palette[seed % std::size(palette)];
	const Block accent =
			main == YELLOW_CONCRETE || main == WHITE_CONCRETE || main == ORANGE_CONCRETE
					? RED_CONCRETE
					: WHITE_CONCRETE;
	return {main, accent};
}

Site make_site(const ProcessedElement &e, const FloodFillCache &fills,
		const std::optional<std::chrono::milliseconds> &timeout)
{
	Site s;
	if (e.is_node()) {
		s.x = e.as_node().x + 0.5;
		s.z = e.as_node().z + 0.5;
		return s;
	}
	const auto &nodes = e.nodes();
	if (nodes.empty())
		return s;
	for (const auto &n : nodes) {
		s.x += n.x + 0.5;
		s.z += n.z + 0.5;
	}
	s.x /= nodes.size();
	s.z /= nodes.size();
	if (nodes.size() < 2)
		return s;
	double xx = 0, zz = 0, xz = 0;
	for (const auto &n : nodes) {
		const double x = n.x + 0.5 - s.x, z = n.z + 0.5 - s.z;
		xx += x * x;
		zz += z * z;
		xz += x * z;
	}
	const double a = 0.5 * std::atan2(2 * xz, xx - zz), ux = std::cos(a),
				 uz = std::sin(a);
	s.ux = ux;
	s.uz = uz;
	double a0 = 1e30, a1 = -1e30, b0 = 1e30, b1 = -1e30;
	for (const auto &n : nodes) {
		const double x = n.x + 0.5 - s.x, z = n.z + 0.5 - s.z, p = x * ux + z * uz,
					 q = -x * uz + z * ux;
		a0 = std::min(a0, p);
		a1 = std::max(a1, p);
		b0 = std::min(b0, q);
		b1 = std::max(b1, q);
	}
	s.length = a1 - a0;
	s.width = b1 - b0;
	s.x += (a0 + a1) * 0.5 * ux - (b0 + b1) * 0.5 * uz;
	s.z += (a0 + a1) * 0.5 * uz + (b0 + b1) * 0.5 * ux;
	if (e.is_way() && nodes.size() > 3 && nodes.front().id == nodes.back().id)
		if (auto fill = fills.get_or_compute(e.as_way(), timeout))
			s.cells = *fill;
	return s;
}

std::vector<std::pair<int, int>> disc(double x, double z, double r)
{
	std::vector<std::pair<int, int>> v;
	const int extent = static_cast<int>(std::ceil(r)) + 1;
	for (int px = int(std::floor(x)) - extent; px <= int(std::floor(x)) + extent; ++px)
		for (int pz = int(std::floor(z)) - extent; pz <= int(std::floor(z)) + extent;
				++pz)
			if (std::sqrt((px + 0.5 - x) * (px + 0.5 - x) +
						  (pz + 0.5 - z) * (pz + 0.5 - z)) <= r)
				v.emplace_back(px, pz);
	return v;
}

constexpr double OBSERVATION_WHEEL_M = 90.0;
constexpr double CAPSULE_OUT = 4.0;
constexpr double CAPSULE_RING = 15.0;
constexpr double SMALLEST_WHEEL = 12.0;

using RideJson = nlohmann::json;
using RidePoint = std::array<double, 3>;

const char *ride_model_block(Block block)
{
	if (block == IRON_BLOCK)
		return "iron_block";
	if (block == SEA_LANTERN)
		return "sea_lantern";
	if (block == GLOWSTONE)
		return "glowstone";
	if (block == WHITE_CONCRETE)
		return "white_concrete";
	if (block == RED_CONCRETE)
		return "red_concrete";
	if (block == ORANGE_CONCRETE)
		return "orange_concrete";
	if (block == YELLOW_CONCRETE)
		return "yellow_concrete";
	if (block == LIME_CONCRETE)
		return "lime_concrete";
	if (block == LIGHT_BLUE_CONCRETE)
		return "light_blue_concrete";
	if (block == BLUE_CONCRETE)
		return "blue_concrete";
	if (block == PURPLE_CONCRETE)
		return "purple_concrete";
	if (block == PINK_CONCRETE)
		return "pink_concrete";
	if (block == BROWN_CONCRETE)
		return "brown_concrete";
	if (block == CYAN_CONCRETE)
		return "cyan_concrete";
	if (block == GRAY_CONCRETE)
		return "gray_concrete";
	if (block == LIGHT_GRAY_CONCRETE)
		return "light_gray_concrete";
	if (block == MAGENTA_CONCRETE)
		return "magenta_concrete";
	if (block == GREEN_CONCRETE)
		return "green_concrete";
	if (block == BLACK_CONCRETE)
		return "black_concrete";
	if (block == DARK_OAK_PLANKS)
		return "dark_oak_planks";
	if (block == SPRUCE_PLANKS)
		return "spruce_planks";
	if (block == BROWN_TERRACOTTA)
		return "brown_terracotta";
	if (block == GRAY_WOOL)
		return "gray_wool";
	if (block == WHITE_WOOL)
		return "white_wool";
	if (block == RED_WOOL)
		return "red_wool";
	if (block == BLACK_WOOL)
		return "black_wool";
	if (block == GOLD_BLOCK)
		return "gold_block";
	return "white_concrete";
}

struct RideModelElement
{
	Block material;
	RidePoint centre;
	RidePoint size;
	int notch = 0;
	bool horizontal = false;
};

class RideModel
{
public:
	void block(Block material, RidePoint centre, RidePoint size, int notch = 0,
			bool horizontal = false)
	{
		int turn = (notch + 2) % 4;
		if (turn < 0)
			turn += 4;
		turn -= 2;
		int remainder = (notch - turn) % 8;
		if (remainder < 0)
			remainder += 8;
		if (remainder == 4)
			std::swap(size[0], size[horizontal ? 2 : 1]);
		m_elements.push_back({material, centre, size, notch, horizontal});
	}

	std::pair<std::string, double> item(fm::Ride &ride, std::string_view kind) const
	{
		double extent = 1.0;
		for (const auto &element : m_elements)
			for (int axis = 0; axis < 3; ++axis)
				extent = std::max(extent,
						std::abs(element.centre[axis]) + element.size[axis] * 0.5);
		const double scale = std::ceil(extent / 1.49);
		const auto px = [scale](double value) {
			return std::round((8.0 + value * 16.0 / scale) * 10000.0) * 0.0001;
		};
		RideJson textures = {{"particle", "minecraft:block/iron_block"}};
		RideJson elements = RideJson::array();
		for (const auto &element : m_elements) {
			const std::string name = ride_model_block(element.material);
			textures[name] = "minecraft:block/" + name;
			const RidePoint centre{
					-element.centre[0], element.centre[1], -element.centre[2]};
			const auto point = [&](double distance) {
				return RidePoint{px(centre[0] + distance * element.size[0]),
						px(centre[1] + distance * element.size[1]),
						px(centre[2] + distance * element.size[2])};
			};
			const RideJson face = {{"texture", "#" + name}, {"uv", {0, 0, 16, 16}}};
			RideJson json_element = {{"from", point(-0.5)}, {"to", point(0.5)},
					{"faces", {{"up", face}, {"down", face}, {"north", face},
									  {"south", face}, {"west", face}, {"east", face}}}};
			int turn = (element.notch + 2) % 4;
			if (turn < 0)
				turn += 4;
			turn -= 2;
			if (turn != 0)
				json_element["rotation"] = {{"axis", element.horizontal ? "y" : "z"},
						{"angle", static_cast<double>(-turn) * 22.5},
						{"origin",
								RidePoint{px(centre[0]), px(centre[1]), px(centre[2])}}};
			if (element.material == SEA_LANTERN || element.material == GLOWSTONE) {
				json_element["shade"] = false;
				json_element["light_emission"] = 15;
			}
			elements.push_back(std::move(json_element));
		}
		const std::string bytes = RideJson{{"textures", std::move(textures)},
				{"elements", std::move(elements)}}
										  .dump();
		std::uint64_t hash = 14695981039346656037ULL;
		for (const unsigned char byte : bytes) {
			hash ^= byte;
			hash *= 1099511628211ULL;
		}
		std::ostringstream id_stream;
		id_stream << "park_" << kind << '_' << std::hex << std::setfill('0')
				  << std::setw(16) << hash;
		const std::string id = id_stream.str();
		const std::string model_path = "assets/arnis/models/item/" + id + ".json";
		if (std::none_of(ride.assets.begin(), ride.assets.end(),
					[&](const auto &asset) { return asset.first == model_path; })) {
			ride.assets.emplace_back(
					model_path, std::vector<std::uint8_t>(bytes.begin(), bytes.end()));
			const std::string item =
					RideJson{{"model", {{"type", "minecraft:model"},
											   {"model", "arnis:item/" + id}}}}
							.dump();
			ride.assets.emplace_back("assets/arnis/items/" + id + ".json",
					std::vector<std::uint8_t>(item.begin(), item.end()));
		}
		return {"arnis:" + id, scale};
	}

private:
	std::vector<RideModelElement> m_elements;
};

RideModel wheel_model(double radius, double gap, std::size_t hooks, double out,
		Block paint, bool second)
{
	RideModel model;
	const double chord = 2.0 * radius * std::tan(PI / 32.0);
	const double truss = std::clamp(radius * 0.085, 0.5, 1.65);
	const double rod = std::clamp(radius / 95.0, 0.12, 0.36);
	for (int i = 0; i < 16; ++i) {
		const double angle = i * PI / 8.0;
		const auto at = [&](double distance, double z) -> RidePoint {
			return {std::cos(angle) * distance, std::sin(angle) * distance, z};
		};
		const bool hook =
				(2 * static_cast<std::size_t>(i) + (second ? 1 : 0)) % (32 / hooks) == 0;
		for (const double side : {-gap, gap}) {
			model.block(paint, at(radius, side), {rod * 2.7, chord + 0.07, rod * 2.7}, i);
			model.block(IRON_BLOCK, at(radius - truss, side),
					{rod * 1.6, chord + 0.02, rod * 1.6}, i);
			model.block(paint, at(radius - truss * 0.5, side),
					{truss, rod * 1.6, rod * 1.6}, i);
			model.block(second ? GLOWSTONE : SEA_LANTERN,
					at(radius, side + std::copysign(rod * 1.45, side)),
					{rod * 2.4, rod * 2.4, rod * 2.4});
			if (!second) {
				model.block(
						WHITE_CONCRETE, at(radius * 0.5, side), {radius, rod, rod}, i);
				const double inner = radius * 0.26;
				model.block(
						paint, at(inner, side), {rod * 1.6, inner * 0.41, rod * 1.6}, i);
				model.block(IRON_BLOCK, at(inner * 0.5, side),
						{inner, rod * 3.0, rod * 2.0}, i);
			}
			if (hook && out > 0.0)
				model.block(paint, at(radius + out * 0.5, side), {out, 0.28, 0.3}, i);
		}
		if (hook && out == 0.0)
			model.block(GRAY_CONCRETE, at(radius, 0.0), {0.2, 0.2, 2.0 * gap + 0.3}, i);
	}
	return model;
}

RideModel gondola_model(Block colour, double gap, double hanger, bool capsule)
{
	RideModel model;
	const double x = capsule ? 1.7 : 1.13;
	const double z = gap - 0.56;
	model.block(IRON_BLOCK, {0.0, -0.6, 0.0}, {2.0 * x, 0.18, 2.0 * z});
	model.block(colour, {0.0, -0.39, 0.0}, {2.0 * x + 0.12, 0.25, 2.0 * z + 0.1});
	model.block(RED_WOOL, {0.0, -0.12, 0.0}, {1.35, 0.24, 0.84});
	model.block(colour, {0.0, 1.92, 0.0}, {2.0 * x + 0.14, 0.2, 2.0 * z + 0.14});
	model.block(WHITE_CONCRETE, {0.0, 2.11, 0.0}, {1.65 * x, 0.18, 1.6 * z});
	for (const double s : {-1.0, 1.0}) {
		const double edge = s * z;
		for (const double t : {-1.0, 1.0}) {
			model.block(colour, {s * x, 0.8, t * z}, {0.12, 2.12, 0.12});
			model.block(SEA_LANTERN, {s * x, 1.74, t * z}, {0.22, 0.22, 0.22});
		}
		model.block(GOLD_BLOCK, {s * x, 0.22, 0.0}, {0.1, 0.11, 2.0 * z});
		for (const double t : {-1.0, 1.0}) {
			model.block(GOLD_BLOCK, {x * t * 0.72, 0.22, edge}, {x * 0.56, 0.11, 0.1});
			model.block(colour, {x * t * 0.45, -0.03, edge}, {0.09, 0.55, 0.09});
		}
		if (capsule) {
			model.block(WHITE_CONCRETE, {0.0, 0.78, edge}, {0.14, 2.12, 0.15});
			model.block(IRON_BLOCK, {0.0, hanger, edge + s * 0.28}, {0.42, 0.42, 0.72});
		} else {
			model.block(IRON_BLOCK, {0.0, (hanger + 2.05) / 2.0, edge * 0.72},
					{0.15, hanger - 1.96, 0.15});
			model.block(GOLD_BLOCK, {0.0, hanger, edge * 0.72}, {0.36, 0.36, 0.36});
		}
	}
	return model;
}

void tower_chair_model(RideModel &model, double centre, Block colour)
{
	model.block(BLACK_CONCRETE, {centre, -0.1, 0.0}, {0.86, 0.2, 0.86});
	model.block(colour, {centre, 0.42, -0.4}, {0.92, 1.23, 0.22});
	model.block(BLACK_WOOL, {centre, 0.92, -0.25}, {0.43, 0.33, 0.14});
	for (const double side : {-1.0, 1.0}) {
		model.block(colour, {centre + side * 0.45, 0.03, 0.0}, {0.12, 0.48, 0.88});
		model.block(GOLD_BLOCK, {centre + side * 0.45, 0.29, 0.0}, {0.13, 0.07, 0.84});
	}
	model.block(IRON_BLOCK, {centre, 0.33, 0.39}, {0.95, 0.07, 0.09});
}

RideModel tower_model(Block colour, int half)
{
	RideModel model;
	for (int x = -half; x <= half; ++x)
		tower_chair_model(model, static_cast<double>(x) * 1.13, colour);
	const double width = static_cast<double>(2 * half + 1) * 1.13;
	for (const double y : {-0.32, 1.38}) {
		model.block(IRON_BLOCK, {0.0, y, -0.41}, {width + 0.2, 0.21, 0.78});
		model.block(colour, {0.0, y, 0.01}, {width + 0.24, 0.27, 0.18});
		for (const double side : {-1.0, 1.0}) {
			model.block(SEA_LANTERN, {side * width * 0.49, y, 0.1}, {0.18, 0.18, 0.18});
			if (y <= 0.0)
				model.block(GRAY_CONCRETE, {side * width * 0.5, 0.47, -0.55},
						{0.14, 1.8, 0.14});
		}
	}
	return model;
}

RideModel ship_model(double length, double width, double drop, Block colour)
{
	RideModel model;
	const auto slices = static_cast<std::size_t>(std::ceil(length * 1.5));
	const double step = length / static_cast<double>(slices);
	for (std::size_t i = 0; i < slices; ++i) {
		const double x = -length * 0.5 + (static_cast<double>(i) + 0.5) * step;
		const double u = std::abs(2.0 * x / length);
		const double bottom = drop - std::sqrt((drop + 1.0) * (drop + 1.0) - x * x);
		const double side = width * (1.0 - 0.77 * std::pow(u, 4.0));
		model.block(DARK_OAK_PLANKS, {x, bottom, 0.0}, {step, 0.52, 2.0 * side});
		model.block(
				SPRUCE_PLANKS, {x, bottom + 0.26, 0.0}, {step, 0.1, 2.0 * side - 0.34});
		if (std::abs(x) < 1.0)
			continue;
		const double rail = bottom + 1.22 + 1.15 * std::pow(u, 4.0);
		for (const double sign : {-1.0, 1.0}) {
			const double z = sign * (side - 0.1);
			model.block(DARK_OAK_PLANKS, {x, (bottom + rail) * 0.5, z},
					{step, rail - bottom, 0.2});
			model.block(colour, {x, rail - 0.23, z}, {step, 0.29, 0.24});
			model.block(GOLD_BLOCK, {x, rail, z}, {step, 0.17, 0.32});
			if (i % 3 == 0) {
				model.block(GOLD_BLOCK, {x, rail - 0.67, z}, {0.44, 0.44, 0.29});
				model.block(BLACK_CONCRETE, {x, rail - 0.67, z}, {0.29, 0.29, 0.32});
			}
		}
		if (i % 3 == 1 && u < 0.87) {
			model.block(SPRUCE_PLANKS, {x, bottom + 0.68, 0.0},
					{0.54, 0.2, 2.0 * side - 0.32});
			model.block(RED_WOOL, {x + 0.22 * (x < 0.0 ? -1.0 : 1.0), bottom + 1.0, 0.0},
					{0.13, 0.58, 2.0 * side - 0.32});
		}
	}
	model.block(RED_WOOL, {0.0, -0.15, 0.0}, {0.84, 0.3, 1.7});
	for (const double sign : {-1.0, 1.0}) {
		const double x = sign * (length * 0.5 - 0.16);
		const double y = drop - std::sqrt((drop + 1.0) * (drop + 1.0) - x * x);
		model.block(DARK_OAK_PLANKS, {x, y + 1.1, 0.0}, {0.32, 2.4, 0.54 * width});
		model.block(GOLD_BLOCK, {x, y + 2.36, 0.0}, {0.51, 0.51, 0.51});
		model.block(GLOWSTONE, {x, y + 2.81, 0.0}, {0.41, 0.41, 0.41});
		for (const double t : {-1.0, 1.0}) {
			const double arm = drop * 0.99;
			const double angle = PI / 8.0;
			const double z = sign * width;
			model.block(colour,
					{t * arm * std::sin(angle) * 0.5, drop - arm * std::cos(angle) * 0.5,
							z},
					{0.31, arm, 0.32}, static_cast<int>(t));
			model.block(GOLD_BLOCK,
					{t * arm * std::sin(angle), drop - arm * std::cos(angle), z},
					{0.56, 0.56, 0.56});
		}
		model.block(IRON_BLOCK, {0.0, drop, sign * width}, {0.87, 0.87, 0.87});
	}
	const double mast_x = -0.21 * length, mast_h = drop * 0.69;
	model.block(DARK_OAK_PLANKS, {mast_x, mast_h * 0.5 - 0.21, 0.0},
			{0.2, mast_h + 0.84, 0.2});
	model.block(GOLD_BLOCK, {mast_x, mast_h + 0.15, 0.0}, {0.36, 0.36, 0.36});
	model.block(BLACK_WOOL, {mast_x + 1.26, mast_h - 0.82, 0.0}, {2.5, 1.65, 0.09});
	model.block(WHITE_WOOL, {mast_x + 1.26, mast_h - 0.69, 0.0}, {0.94, 0.75, 0.12});
	model.block(WHITE_WOOL, {mast_x + 1.26, mast_h - 1.11, 0.0}, {0.56, 0.28, 0.12});
	for (const double sign : {-1.0, 1.0})
		model.block(BLACK_CONCRETE, {mast_x + 1.26 + sign * 0.22, mast_h - 0.71, 0.0},
				{0.23, 0.21, 0.16});
	return model;
}

void ride_chair_model(RideModel &model, double centre, Block colour)
{
	model.block(BLACK_CONCRETE, {centre, -0.1, 0.0}, {0.86, 0.2, 0.86});
	model.block(colour, {centre, 0.42, -0.4}, {0.92, 1.23, 0.22});
	model.block(BLACK_WOOL, {centre, 0.92, -0.25}, {0.43, 0.33, 0.14});
	for (const double side : {-1.0, 1.0}) {
		model.block(colour, {centre + side * 0.45, 0.03, 0.0}, {0.12, 0.48, 0.88});
		model.block(GOLD_BLOCK, {centre + side * 0.45, 0.29, 0.0}, {0.13, 0.07, 0.84});
	}
	model.block(IRON_BLOCK, {centre, 0.33, 0.39}, {0.95, 0.07, 0.09});
}

RideModel horse_model(Block coat, Block trim)
{
	RideModel model;
	model.block(coat, {0.0, -0.44, 0.0}, {0.66, 0.6, 1.42});
	model.block(trim, {0.0, -0.27, 0.0}, {0.76, 0.28, 0.85});
	model.block(DARK_OAK_PLANKS, {0.0, -0.07, 0.0}, {0.78, 0.14, 0.65});
	model.block(coat, {0.0, 0.06, 0.64}, {0.43, 0.89, 0.45});
	model.block(coat, {0.0, 0.5, 0.84}, {0.49, 0.42, 0.67});
	model.block(coat, {0.0, 0.37, 1.17}, {0.4, 0.32, 0.32});
	model.block(DARK_OAK_PLANKS, {0.0, 0.15, 0.4}, {0.24, 0.83, 0.14});
	model.block(trim, {0.0, 0.45, 1.07}, {0.45, 0.48, 0.1});
	for (const double side : {-1.0, 1.0}) {
		model.block(coat, {side * 0.15, 0.76, 0.67}, {0.12, 0.2, 0.13});
		model.block(BLACK_CONCRETE, {side * 0.25, 0.53, 0.87}, {0.045, 0.1, 0.11});
		model.block(GOLD_BLOCK, {side * 0.38, -0.3, 0.0}, {0.08, 0.17, 0.19});
		for (const double end : {-1.0, 1.0}) {
			const double h = end == side ? -0.78 : -0.91;
			model.block(coat, {side * 0.21, h, 0.54 * end}, {0.2, 0.52, 0.24});
			model.block(BLACK_CONCRETE, {side * 0.21, h - 0.28, 0.59 * end},
					{0.21, 0.15, 0.3});
		}
	}
	model.block(DARK_OAK_PLANKS, {0.0, -0.57, -0.84}, {0.2, 0.8, 0.29});
	model.block(GOLD_BLOCK, {0.0, 1.03, -0.6}, {0.09, 5.84, 0.09});
	return model;
}

RideModel teacup_model(Block colour)
{
	RideModel model;
	model.block(WHITE_CONCRETE, {0.0, -0.63, 0.0}, {2.65, 0.12, 2.65});
	model.block(colour, {0.0, -0.47, 0.0}, {1.88, 0.24, 1.88});
	model.block(RED_WOOL, {0.0, -0.18, 0.0}, {1.04, 0.36, 0.9});
	for (const double sign : {-1.0, 1.0}) {
		for (const auto &[y, radius, paint] :
				{std::tuple{-0.22, 1.03, colour}, std::tuple{0.06, 1.12, WHITE_CONCRETE},
						std::tuple{0.31, 1.19, colour},
						std::tuple{0.47, 1.22, GOLD_BLOCK}}) {
			const double h = y > 0.4 ? 0.09 : 0.3;
			model.block(paint, {sign * radius, y, 0.0}, {0.16, h, 1.68});
			model.block(paint, {0.0, y, sign * radius}, {1.68, h, 0.16});
			for (const double end : {-1.0, 1.0})
				model.block(paint, {sign * radius * 0.77, y, end * radius * 0.77},
						{0.44, h, 0.44});
		}
	}
	for (const double y : {-0.26, 0.32})
		model.block(GOLD_BLOCK, {1.45, y, 0.0}, {0.69, 0.13, 0.18});
	model.block(GOLD_BLOCK, {1.78, 0.03, 0.0}, {0.13, 0.68, 0.18});
	model.block(IRON_BLOCK, {0.0, -0.01, 0.7}, {0.12, 0.66, 0.12});
	model.block(DARK_OAK_PLANKS, {0.0, 0.32, 0.7}, {0.56, 0.09, 0.56});
	return model;
}

RideModel car_model(Block colour, std::optional<double> arm)
{
	RideModel model;
	ride_chair_model(model, 0.0, colour);
	model.block(BLACK_CONCRETE, {0.0, -0.37, 0.1}, {1.55, 0.3, 2.02});
	model.block(colour, {0.0, -0.22, 0.1}, {1.46, 0.26, 1.94});
	model.block(colour, {0.0, 0.03, 0.77}, {1.3, 0.46, 0.59});
	model.block(GOLD_BLOCK, {0.0, 0.24, 0.75}, {0.74, 0.08, 0.44});
	for (const double side : {-1.0, 1.0}) {
		model.block(colour, {side * 0.63, 0.02, -0.1}, {0.24, 0.48, 1.29});
		model.block(SEA_LANTERN, {side * 0.41, 0.03, 1.07}, {0.28, 0.19, 0.1});
		model.block(RED_CONCRETE, {side * 0.51, -0.1, -0.9}, {0.23, 0.13, 0.14});
	}
	if (arm) {
		model.block(IRON_BLOCK, {-*arm / 2.0, -0.19, 0.0}, {*arm, 0.24, 0.28});
		model.block(GOLD_BLOCK, {-*arm / 2.0, -0.05, 0.0}, {*arm, 0.07, 0.19});
	} else {
		model.block(IRON_BLOCK, {0.0, 1.66, -0.75}, {0.065, 3.5, 0.065});
		model.block(GOLD_BLOCK, {0.0, 3.37, -0.75}, {0.42, 0.09, 0.19});
	}
	return model;
}

RideModel swing_model(double length, Block colour)
{
	RideModel model;
	ride_chair_model(model, 0.0, colour);
	for (const double side : {-0.46, 0.46}) {
		model.block(IRON_BLOCK, {side, length * 0.5, 0.0}, {0.055, length, 0.055});
		model.block(GOLD_BLOCK, {side, length, 0.0}, {0.19, 0.19, 0.19});
	}
	return model;
}

RideModel flyer_hub_model(Block colour, Block accent)
{
	RideModel model;
	for (int i = 0; i < 16; ++i) {
		const double angle = static_cast<double>(i) * PI / 8.0;
		const auto pos = [angle](double radius, double y) -> RidePoint {
			return {radius * std::cos(angle), y, radius * std::sin(angle)};
		};
		const Block paint = i % 2 == 0 ? colour : accent;
		model.block(paint, pos(5.7, 0.0), {0.95, 0.67, 2.32}, i, true);
		model.block(GOLD_BLOCK, pos(5.7, 0.38), {1.04, 0.09, 2.34}, i, true);
		model.block(IRON_BLOCK, pos(2.95, 0.26), {0.56, 0.71, 1.22}, i, true);
		model.block(WHITE_CONCRETE, pos(4.21, 0.17), {2.62, 0.26, 0.27}, i, true);
		model.block(SEA_LANTERN, pos(6.21, 0.0), {0.24, 0.24, 0.24});
	}
	return model;
}

double wheel_progress(double t, double wait, double ramp)
{
	t = std::clamp((t - wait) / (1.0 - wait), 0.0, 1.0);
	const double distance = 1.0 - ramp;
	const auto rise = [ramp, distance](
							  double u) { return u * u / (2.0 * ramp * distance); };
	if (t < ramp)
		return rise(t);
	if (t > 1.0 - ramp)
		return 1.0 - rise(1.0 - t);
	return (t - ramp / 2.0) / distance;
}

double tower_drop_at(double t, double rise)
{
	const double lift = rise / 4.5 + 2.0;
	const double fall = std::sqrt(1.4 * rise / 9.81);
	const double brake = fall * 0.3 / 0.7;
	t -= 6.0;
	if (t < lift)
		return rise * wheel_progress(t / lift, 0.0, 0.14);
	t = std::max(t - lift - 2.5, 0.0);
	if (t < fall)
		return rise - 4.905 * t * t;
	return 0.3 * rise * std::pow(std::max(1.0 - (t - fall) / brake, 0.0), 2.0);
}

fm::Ride make_wheel_ride(const Site &site, double radius, double hub_y, double gap,
		bool observation, Block paint)
{
	fm::Ride ride;
	const double heading = std::atan2(site.uz, site.ux);
	const double out = observation ? CAPSULE_OUT : 0.0;
	const double hanger = observation ? 1.1 : gap > 2.0 ? 4.0 : 3.0;
	const double orbit_radius = radius + out;
	const std::size_t count = orbit_radius < 11.0 ? 8 : orbit_radius < 32.0 ? 16 : 32;
	const std::size_t step =
			static_cast<std::size_t>(std::ceil(TAU * orbit_radius / count * 2.2)) + 11;
	const std::size_t frames = count * step;
	const auto angle = [&](std::size_t i) {
		const double t = static_cast<double>(i % step) / step;
		const double progress = wheel_progress(t, 8.0 / step, 0.22);
		return TAU * (static_cast<double>(i / step) + progress) / count - PI * 0.5;
	};
	const auto make_poses = [&](auto make_pose) {
		auto poses = std::make_shared<std::vector<fm::RidePose>>();
		poses->reserve(frames);
		for (std::size_t i = 0; i < frames; ++i)
			poses->push_back(make_pose(i));
		return std::shared_ptr<const std::vector<fm::RidePose>>(std::move(poses));
	};
	const auto make_pose = [&](double x, double y, double z, double swing) {
		const double a = -heading * 0.5;
		const double c = swing * 0.5;
		const double sa = std::sin(a), ca = std::cos(a);
		const double sc = std::sin(c), cc = std::cos(c);
		return fm::RidePose{x, y, z, {sa * cc, sa * sc, ca * cc, ca * sc}};
	};
	for (const bool second : {false, true}) {
		const auto model =
				wheel_model(radius, gap, count, out, paint, second).item(ride, "rim");
		const double offset = second ? PI / 16.0 : 0.0;
		const auto poses = make_poses([&](std::size_t i) {
			return make_pose(site.x, hub_y, site.z, angle(i) + offset);
		});
		ride.parts.push_back({model.first, model.second, 5, poses, 0, std::nullopt});
	}
	const auto cabins = make_poses([&](std::size_t i) {
		const double a = angle(i);
		const double x = orbit_radius * std::cos(a);
		return make_pose(site.x + site.ux * x,
				hub_y + orbit_radius * std::sin(a) - hanger, site.z + site.uz * x, 0.0);
	});
	const std::size_t palette_size = observation ? 1 : std::size(RAINBOW);
	for (std::size_t i = 0; i < palette_size; ++i) {
		const Block colour = observation ? WHITE_CONCRETE : RAINBOW[i];
		const auto model =
				gondola_model(colour, gap, hanger, observation).item(ride, "gondola");
		for (std::size_t k = i; k < count; k += palette_size)
			ride.parts.push_back({model.first, model.second, 5, cabins, k * step,
					fm::RideSeat{0.0, observation ? 3.4 : 2.26, 1.8}});
	}
	return ride;
}

fm::Ride make_tower_ride(const Site &site, int floor, int height, int half, Block colour)
{
	fm::Ride ride;
	const auto bench = tower_model(colour, half).item(ride, "drop");
	const double rise = static_cast<double>(height) - 4.0;
	const double fall = std::sqrt(1.4 * rise / 9.81);
	const auto frames =
			static_cast<std::size_t>(std::ceil((rise / 4.5 + 11.5 + fall / 0.7) * 10.0));
	const double radius = half + 1.4;
	for (int side = 0; side < 4; ++side) {
		const double angle = side * PI * 0.5;
		const double x = std::floor(site.x) + 0.5 + radius * std::cos(angle);
		const double z = std::floor(site.z) + 0.5 + radius * std::sin(angle);
		auto poses = std::make_shared<std::vector<fm::RidePose>>();
		poses->reserve(frames);
		for (std::size_t i = 0; i < frames; ++i) {
			const double y =
					floor + 1.72 + tower_drop_at(static_cast<double>(i) / 10.0, rise);
			poses->push_back({x, y, z,
					{0.0, std::sin(-(angle - PI * 0.5) * 0.5), 0.0,
							std::cos(-(angle - PI * 0.5) * 0.5)}});
		}
		ride.parts.push_back({bench.first, bench.second, 2,
				std::shared_ptr<const std::vector<fm::RidePose>>(std::move(poses)), 0,
				fm::RideSeat{0.0, 1.55, 1.26}});
	}
	return ride;
}

fm::Ride make_ship_ride(const Site &site, double length, double width, double pivot,
		int floor, Block colour)
{
	fm::Ride ride;
	const double drop = pivot - (static_cast<double>(floor) + 3.25);
	const auto hull = ship_model(length, width, drop, colour).item(ride, "galleon");
	const double period = TAU * std::sqrt(drop / 9.81);
	const auto frames = static_cast<std::size_t>(std::lround(period * 5.0 * 20.0 / 3.0));
	auto poses = std::make_shared<std::vector<fm::RidePose>>();
	poses->reserve(frames + 40);
	const double heading = std::atan2(site.uz, site.ux);
	for (std::size_t i = 0; i < frames + 40; ++i) {
		const double t =
				static_cast<double>(i > 40 ? i - 40 : 0) / static_cast<double>(frames);
		const double swing =
				56.0 * PI / 180.0 * std::sin(PI * t) * std::sin(5.0 * TAU * t);
		const double dx = drop * std::sin(swing);
		const double half_heading = -heading * 0.5;
		const double half_swing = swing * 0.5;
		const double sa = std::sin(half_heading), ca = std::cos(half_heading);
		const double sc = std::sin(half_swing), cc = std::cos(half_swing);
		poses->push_back({site.x + dx * site.ux, pivot - drop * std::cos(swing),
				site.z + dx * site.uz, {sa * cc, sa * sc, ca * cc, ca * sc}});
	}
	ride.parts.push_back({hull.first, hull.second, 3,
			std::shared_ptr<const std::vector<fm::RidePose>>(std::move(poses)), 0,
			fm::RideSeat{0.0, 3.2, 1.26}});
	return ride;
}

std::pair<double, double> ride_progress(double t, double wait, double ramp)
{
	t = std::clamp((t - wait) / (1.0 - wait), 0.0, 1.0);
	const double distance = 1.0 - ramp;
	const auto rise = [distance, ramp](
							  double u) { return u * u / (2.0 * ramp * distance); };
	if (t < ramp)
		return {rise(t), t / ramp};
	if (t > 1.0 - ramp)
		return {1.0 - rise(1.0 - t), (1.0 - t) / ramp};
	return {(t - ramp * 0.5) / distance, 1.0};
}

std::pair<double, double> spin_progress(double t)
{
	return ride_progress(t, 0.2, 0.18);
}

fm::Ride make_spin_ride(
		const Site &site, int floor, double radius, Ride kind, std::uint64_t seed)
{
	fm::Ride ride;
	const double deck = floor + 2.0;
	double ring = radius - 2.0;
	std::size_t count =
			static_cast<std::size_t>(std::clamp(std::floor(TAU * ring / 3.3), 4.0, 14.0));
	if (kind == Ride::Teacups) {
		ring = radius * 0.55;
		count = static_cast<std::size_t>(
				std::clamp(std::floor(TAU * radius * 0.55 / 4.5), 3.0, 8.0));
	} else if (kind == Ride::Spinner) {
		ring = radius - 1.8;
		count = 6;
	}
	static const Block coats[] = {WHITE_WOOL, BROWN_TERRACOTTA, GRAY_WOOL, BLACK_WOOL};
	for (std::size_t k = 0; k < count; ++k) {
		const double start = static_cast<double>(k) * TAU / count;
		const Block colour =
				RAINBOW[(k + seed % std::size(RAINBOW)) % std::size(RAINBOW)];
		std::pair<std::string, double> item;
		if (kind == Ride::Teacups)
			item = teacup_model(colour).item(ride, "cup");
		else if (kind == Ride::Spinner)
			item = car_model(colour, ring - 1.0).item(ride, "rocket");
		else
			item = horse_model(coats[k % std::size(coats)], colour).item(ride, "horse");
		auto poses = std::make_shared<std::vector<fm::RidePose>>();
		poses->reserve(150);
		for (std::size_t i = 0; i < 150; ++i) {
			const auto [lap, speed] = spin_progress(static_cast<double>(i) / 150.0);
			const double turns = kind == Ride::Spinner ? 3.0 : 2.0;
			const double motion = lap * TAU * turns;
			double y = deck + 1.33, twist = 0.0;
			if (kind == Ride::Teacups) {
				y = deck + 0.72;
				twist = k % 2 == 0 ? -motion * 3.0 : motion * 2.0;
			} else if (kind == Ride::Spinner) {
				y = deck + 0.66 + speed * (0.78 + 0.58 * std::sin(2.0 * motion + start));
			} else {
				y = deck + 1.33 + 0.24 * (1.0 - std::cos(3.0 * motion + k * PI));
			}
			const double angle = start + motion;
			const double heading = angle + twist;
			const double half_heading = -heading * 0.5;
			const double sa = std::sin(half_heading), ca = std::cos(half_heading);
			poses->push_back({site.x + ring * std::cos(angle), y,
					site.z + ring * std::sin(angle), {0.0, sa, 0.0, ca}});
		}
		ride.parts.push_back({item.first, item.second, 4,
				std::shared_ptr<const std::vector<fm::RidePose>>(std::move(poses)), 0,
				fm::RideSeat{0.0, 1.24, 1.26}});
	}
	return ride;
}

fm::Ride make_swings_ride(const Site &site, int floor, double radius, double pivot,
		double travel, Block colour, Block accent)
{
	fm::Ride ride;
	const double length = pivot - static_cast<double>(floor) - 1.65;
	const double reach = std::min(radius * 0.25 + 1.1, 2.35);
	const double maximum = std::asin(std::min(reach / length, 0.46));
	const std::size_t count =
			travel > 0.0 ? 12
						 : static_cast<std::size_t>(
								   std::clamp(std::floor(TAU * radius / 2.5), 6.0, 14.0));
	const std::size_t turns = 3 + static_cast<std::size_t>(std::lround(travel / 38.0));
	const std::size_t frames = turns * 50;
	const auto motion = [&](std::size_t i) {
		const double t = static_cast<double>(i > 30 ? i - 30 : 0) /
						 static_cast<double>(frames - 30);
		const auto [lap, speed] = ride_progress(t, 0.0, 0.18);
		const double lift = std::min(std::min(t, 1.0 - t) * 2.5, 1.0);
		const double centre = pivot + travel * (0.5 - 0.5 * std::cos(PI * lift));
		return std::tuple{lap * TAU * turns, centre, speed * speed * maximum};
	};
	if (travel > 0.0) {
		const auto item = flyer_hub_model(colour, accent).item(ride, "star");
		auto poses = std::make_shared<std::vector<fm::RidePose>>();
		poses->reserve(frames);
		for (std::size_t i = 0; i < frames; ++i) {
			const auto [angle, y, unused_bank] = motion(i);
			(void)unused_bank;
			const double half = -angle * 0.5;
			poses->push_back(
					{site.x, y, site.z, {0.0, std::sin(half), 0.0, std::cos(half)}});
		}
		ride.parts.push_back({item.first, item.second, 4,
				std::shared_ptr<const std::vector<fm::RidePose>>(std::move(poses)), 0,
				std::nullopt});
	}
	const std::array<std::pair<std::string, double>, 2> chairs = {
			swing_model(length, colour).item(ride, "swing"),
			swing_model(length, accent).item(ride, "swing")};
	for (std::size_t k = 0; k < count; ++k) {
		const double start = TAU * static_cast<double>(k) / count;
		auto poses = std::make_shared<std::vector<fm::RidePose>>();
		poses->reserve(frames);
		for (std::size_t i = 0; i < frames; ++i) {
			const auto [angle, centre, bank] = motion(i);
			const double orbit = start + angle;
			const double radius_at = radius + length * std::sin(bank);
			const double y = centre - length * std::cos(bank);
			const double half_heading = -orbit * 0.5;
			const double half_bank = bank * 0.5;
			const double sa = std::sin(half_heading), ca = std::cos(half_heading);
			const double sb = std::sin(half_bank), cb = std::cos(half_bank);
			poses->push_back({site.x + radius_at * std::cos(orbit), y,
					site.z + radius_at * std::sin(orbit),
					{sa * cb, sa * sb, ca * cb, ca * sb}});
		}
		const auto &item = chairs[k % chairs.size()];
		ride.parts.push_back({item.first, item.second, 4,
				std::shared_ptr<const std::vector<fm::RidePose>>(std::move(poses)), 0,
				fm::RideSeat{0.0, 1.16, 1.26}});
	}
	return ride;
}

fm::Ride make_dodgems_ride(const Site &site, int floor, double length, double width)
{
	fm::Ride ride;
	for (int k = 0; k < 4; ++k) {
		const auto item = car_model(RAINBOW[2 * k], std::nullopt).item(ride, "dodgem");
		auto poses = std::make_shared<std::vector<fm::RidePose>>();
		poses->reserve(150);
		for (std::size_t i = 0; i < 150; ++i) {
			const auto [lap, unused_speed] =
					spin_progress(static_cast<double>(i) / 150.0);
			(void)unused_speed;
			const double t = TAU * lap * 2.0 + PI * 0.5 * k;
			const double a = length * std::cos(t), b = width * std::sin(t);
			const double heading = std::atan2(site.uz, site.ux) +
								   std::atan2(length * std::sin(t), width * std::cos(t));
			const double half = -heading * 0.5;
			poses->push_back({site.x + a * site.ux - b * site.uz,
					static_cast<double>(floor) + 1.56, site.z + a * site.uz + b * site.ux,
					{0.0, std::sin(half), 0.0, std::cos(half)}});
		}
		ride.parts.push_back({item.first, item.second, 4,
				std::shared_ptr<const std::vector<fm::RidePose>>(std::move(poses)), 0,
				fm::RideSeat{0.0, 1.38, 1.26}});
	}
	return ride;
}

bool ride_area_safe(const WorldEditor &editor,
		const std::vector<std::pair<int, int>> &area, int floor, int top,
		const BuildingFootprintBitmap &footprints, const RoadMaskBitmap &roads,
		const OwnCells &own)
{
	const auto [min_y, max_y] = editor.writable_y_bounds();
	return floor >= min_y && top <= max_y &&
		   std::all_of(area.begin(), area.end(), [&](const auto &cell) {
			   const auto [x, z] = cell;
			   return editor.ride_in_bounds(x, z) && !roads.contains(x, z) &&
					  (!footprints.contains(x, z) || own.contains(cell_key(x, z))) &&
					  editor.terrain_level(x, z).value_or(
							  editor.get_ground_level(x, z)) <= floor + 1;
		   });
}

bool add_spin_ride(WorldEditor &editor, const ProcessedElement &element, const Site &site,
		const OwnCells &own, const BuildingFootprintBitmap &footprints,
		const RoadMaskBitmap &roads, int floor, double radius, Ride kind,
		std::uint64_t seed, int top)
{
	if (radius < 5.0 || !editor.rides_enabled())
		return false;
	const auto area = ride_disc(site.x, site.z, radius + 1.5);
	if (!ride_area_safe(editor, area, floor, top, footprints, roads, own))
		return false;
	const std::uint8_t source_kind = element.is_node() ? 1 : element.is_way() ? 2 : 3;
	editor.add_ride(
			source_kind, element.id(), make_spin_ride(site, floor, radius, kind, seed));
	return true;
}

bool add_swing_ride(WorldEditor &editor, const ProcessedElement &element,
		const Site &site, const OwnCells &own, const BuildingFootprintBitmap &footprints,
		const RoadMaskBitmap &roads, const Cells &area, int floor, int top, double radius,
		double pivot, double travel, Block colour, Block accent)
{
	if (!editor.rides_enabled() ||
			!ride_area_safe(editor, area, floor, top, footprints, roads, own))
		return false;
	const std::uint8_t source_kind = element.is_node() ? 1 : element.is_way() ? 2 : 3;
	editor.add_ride(source_kind, element.id(),
			make_swings_ride(site, floor, radius, pivot, travel, colour, accent));
	return true;
}

void draw_observation_capsule(WorldEditor &editor, const structure_kit::Frame &frame,
		double t, double radius, double hub_y, double half_gap, int cabin_height,
		Block rim)
{
	const auto at = [&](double a, double b, double y) {
		const auto [x, z] = frame.world(a, b);
		return std::array<int, 3>{static_cast<int>(std::floor(x)),
				static_cast<int>(std::floor(y)), static_cast<int>(std::floor(z))};
	};
	const double out = radius + CAPSULE_OUT;
	const double centre_a = out * std::cos(t), centre_y = hub_y + out * std::sin(t);
	for (const double side : {-half_gap, half_gap})
		for (const double distance : {0.5, 1.0, 1.5}) {
			const auto [x, y, z] = at((radius + distance) * std::cos(t), side,
					hub_y + (radius + distance) * std::sin(t));
			editor.set_block_absolute(rim, x, y, z);
		}
	const int floor_y = static_cast<int>(std::floor(centre_y - 2.0));
	const int roof = floor_y + cabin_height;
	for (const auto &cell :
			frame.cells(centre_a - 2.5, centre_a + 2.5, -half_gap, half_gap)) {
		const bool edge_a = std::abs(cell.a - centre_a) > 1.5;
		const bool edge_b = std::abs(cell.b) > half_gap - 1.0;
		for (int y = floor_y; y <= roof; ++y) {
			const bool level = y == floor_y || y == roof;
			if (!level && !edge_a && !edge_b)
				continue;
			const Block block =
					level && !edge_a && !edge_b && y == roof
							? GLASS
							: (level || (edge_a && edge_b) ? WHITE_CONCRETE : GLASS);
			editor.set_block_absolute(block, cell.x, y, cell.z);
		}
	}
}

void draw_big_wheel(WorldEditor &editor, const ProcessedElement &element,
		const Site &site, const OwnCells &own, const BuildingFootprintBitmap &footprints,
		const RoadMaskBitmap &roads, int floor, double height, bool explicit_height,
		double scale, Block tagged)
{
	const std::optional<double> mapped =
			explicit_height		? std::optional<double>(height - 4.0)
			: site.length > 0.0 ? std::optional<double>(site.length)
								: std::nullopt;
	const bool observation = is_observation_wheel(
			explicit_height ? std::optional<double>(height) : std::nullopt, site.length,
			scale);
	const double diameter =
			std::clamp(observation && explicit_height ? height - CAPSULE_RING
					   : mapped						  ? *mapped
													  : 30.0,
					SMALLEST_WHEEL, 150.0);
	const double radius = diameter * 0.5;
	const double half_gap = diameter >= 50.0 ? 3.0 : 2.0;
	const int cabin_half = static_cast<int>(half_gap - 1.0);
	const auto frame =
			structure_kit::Frame::from_heading(site.x, site.z, site.ux, site.uz);
	const auto at = [&](double a, double b, double y) {
		const auto [x, z] = frame.world(a, b);
		return std::array<int, 3>{static_cast<int>(std::floor(x)),
				static_cast<int>(std::floor(y)), static_cast<int>(std::floor(z))};
	};
	const int cabin_height = diameter >= 50.0 ? 4 : 3;
	const double hub_y = observation ? floor + 4.5 + CAPSULE_OUT + radius
									 : floor + 3.0 + cabin_height + radius;
	const Block rim = tagged == AIR ? WHITE_CONCRETE : tagged;
	const double extent = radius + (observation ? CAPSULE_OUT + 2.0 : 1.5);
	bool moving = false;
	if (editor.rides_enabled()) {
		const auto swept = frame.cells(-extent, extent, -half_gap - 1.5, half_gap + 1.5);
		const int top = static_cast<int>(std::ceil(hub_y + extent));
		const auto [min_y, max_y] = editor.writable_y_bounds();
		const bool safe = floor >= min_y && top <= max_y &&
						  std::all_of(swept.begin(), swept.end(), [&](const auto &cell) {
							  return editor.ride_in_bounds(cell.x, cell.z) &&
									 !roads.contains(cell.x, cell.z) &&
									 (!footprints.contains(cell.x, cell.z) ||
											 own.contains(cell_key(cell.x, cell.z))) &&
									 editor.get_ground_level(cell.x, cell.z) <= floor + 1;
						  });
		if (safe) {
			const std::uint8_t kind = element.is_node() ? 1 : element.is_way() ? 2 : 3;
			editor.add_ride(kind, element.id(),
					make_wheel_ride(site, radius, hub_y, half_gap, observation, rim));
			moving = true;
		}
	}
	if (!moving) {
		const auto steps = static_cast<std::size_t>(std::ceil(TAU * radius * 2.5));
		for (const double side : {-half_gap, half_gap}) {
			for (std::size_t k = 0; k < steps; ++k) {
				const double t = TAU * k / steps;
				const auto [x, y, z] =
						at(radius * std::cos(t), side, hub_y + radius * std::sin(t));
				editor.set_block_absolute(k % 9 == 0 ? SEA_LANTERN : rim, x, y, z);
			}
		}
		const double spacing = observation ? 12.0 : 6.0;
		const auto count = static_cast<std::size_t>(
				std::clamp(std::round(TAU * radius / spacing), 8.0, 48.0));
		static const Block cabin_colours[] = {RED_CONCRETE, ORANGE_CONCRETE,
				YELLOW_CONCRETE, LIME_CONCRETE, LIGHT_BLUE_CONCRETE, BLUE_CONCRETE,
				PURPLE_CONCRETE, PINK_CONCRETE};
		// Rust keeps this seed as signed bits and increments it per beam. Do the
		// arithmetic in unsigned space so the wraparound is defined in C++ too.
		std::uint64_t beam_seed =
				structure_kit::mix(element.id(), 0x52'49'44'45ULL) * std::uint64_t{31};
		for (std::size_t k = 0; k < count; ++k) {
			const double t = TAU * (k + 0.25) / count;
			const double a = radius * std::cos(t),
						 gondola_y = hub_y + radius * std::sin(t);
			for (const double side : {-half_gap, half_gap}) {
				const auto [x0, z0] = frame.world(0.0, side);
				const auto [x1, z1] = frame.world(a, side);
				structure_kit::beam(editor, {x0, hub_y + 0.5, z0},
						{x1, gondola_y + 0.5, z1}, 0.18, "minecraft:white_concrete",
						std::bit_cast<std::int64_t>(++beam_seed), IRON_BARS, IRON_BARS);
			}
			for (int b = -static_cast<int>(half_gap); b <= static_cast<int>(half_gap);
					++b) {
				const auto [x, y, z] = at(a, b, gondola_y);
				editor.set_block_absolute(rim, x, y, z);
			}
			if (observation) {
				draw_observation_capsule(
						editor, frame, t, radius, hub_y, half_gap, cabin_height, rim);
				continue;
			}
			const Block colour = cabin_colours[k % std::size(cabin_colours)];
			const int roof = static_cast<int>(std::floor(gondola_y)) - 1;
			const auto [suspension_x, suspension_y, suspension_z] = at(a, 0.0, gondola_y);
			editor.set_block_absolute(CHAIN_Y, suspension_x, roof, suspension_z);
			const int floor_y = roof - cabin_height;
			const auto cells = frame.cells(a - cabin_half - 0.5, a + cabin_half + 0.5,
					-cabin_half - 0.5, cabin_half + 0.5);
			for (const auto &cell : cells) {
				const int x = cell.x, z = cell.z;
				const bool edge_a = std::abs(cell.a - a) > cabin_half - 0.5;
				const bool edge_b = std::abs(cell.b) > cabin_half - 0.5;
				editor.set_block_absolute(colour, x, roof - 1, z);
				editor.set_block_absolute(WHITE_CONCRETE, x, floor_y, z);
				if (!(edge_a || edge_b))
					continue;
				for (int y = floor_y + 1; y < roof - 1; ++y) {
					const bool post = edge_a && edge_b;
					const bool sill = y == floor_y + 1 && cabin_height >= 4;
					editor.set_block_absolute(
							post || sill ? colour : GRAY_STAINED_GLASS, x, y, z);
				}
			}
		}
	}
	for (const auto &cell : frame.cells(-1.6, 1.6, -half_gap - 1.5, half_gap + 1.5))
		for (int y = static_cast<int>(std::floor(hub_y - 1.5));
				y <= static_cast<int>(std::floor(hub_y + 1.5)); ++y)
			editor.set_block_absolute(LIGHT_GRAY_CONCRETE, cell.x, y, cell.z);
	for (const double side : {-(half_gap + 1.0), half_gap + 1.0})
		for (const double direction : {-1.0, 1.0}) {
			const double foot = radius * 0.62;
			const int n = static_cast<int>(std::ceil(radius * 2.5));
			for (int k = 0; k <= n; ++k) {
				const double t = double(k) / n, a = direction * foot * t;
				const double y = hub_y - (hub_y - floor) * t;
				const auto [x, yy, z] = at(a, side, y);
				editor.set_block_absolute(WHITE_CONCRETE, x, yy, z);
				if (diameter >= 60.0) {
					const auto adjacent = at(a, side + std::copysign(1.0, side), y);
					editor.set_block_absolute(
							WHITE_CONCRETE, adjacent[0], yy, adjacent[2]);
				}
			}
		}
	for (const auto &cell : frame.cells(-2.5, 2.5, -half_gap - 1.5, half_gap + 1.5))
		editor.set_block_absolute(SMOOTH_STONE_SLAB, cell.x, floor + 1, cell.z);
}

void draw_drop_tower(WorldEditor &editor, const ProcessedElement &element,
		const Site &site, const OwnCells &own, const BuildingFootprintBitmap &footprints,
		const RoadMaskBitmap &roads, std::uint64_t seed, int floor, double height,
		Block main, Block accent)
{
	const double requested_height =
			height > 0.0 ? height
						 : (site.length > 0.0 ? std::clamp(site.length * 3.0, 15.0, 60.0)
											  : 40.0);
	const int h =
			static_cast<int>(std::lround(std::clamp(requested_height, 12.0, 140.0)));
	const int x = static_cast<int>(std::floor(site.x)),
			  z = static_cast<int>(std::floor(site.z));
	const int half = h >= 70 ? 2 : 1, top = floor + h;
	for (int y = floor + 1; y <= top; ++y)
		for (int dx = -half; dx <= half; ++dx)
			for (int dz = -half; dz <= half; ++dz) {
				const bool corner = std::abs(dx) == half && std::abs(dz) == half;
				const Block b = (y - floor) % 10 < 2 ? main
								: corner			 ? WHITE_CONCRETE
													 : LIGHT_GRAY_CONCRETE;
				editor.set_block_absolute(b, x + dx, y, z + dz);
			}
	const int cap = half + 2;
	for (int dx = -cap; dx <= cap; ++dx)
		for (int dz = -cap; dz <= cap; ++dz)
			for (int y = top + 1; y <= top + 3; ++y) {
				const bool edge = std::abs(dx) == cap || std::abs(dz) == cap;
				const Block b =
						y == top + 2 && edge && (dx + dz) % 2 == 0 ? GLOWSTONE : accent;
				editor.set_block_absolute(b, x + dx, y, z + dz);
			}
	editor.set_block_absolute(LIGHTNING_ROD, x, top + 4, z);
	editor.set_block_absolute(REDSTONE_LAMP, x, top + 5, z);
	if (editor.rides_enabled()) {
		const auto pad = ride_disc(site.x, site.z, 7.5);
		if (ride_area_safe(editor, pad, floor, top + 5, footprints, roads, own)) {
			const std::uint8_t kind = element.is_node() ? 1 : element.is_way() ? 2 : 3;
			editor.add_ride(
					kind, element.id(), make_tower_ride(site, floor, h, half, main));
			fence_ring(editor, site, own, footprints, roads, seed, 7.0, floor);
			return;
		}
	}
	const int ring_y = top - std::max(h / 6, 4), ring = half + 1;
	for (int dx = -ring; dx <= ring; ++dx)
		for (int dz = -ring; dz <= ring; ++dz) {
			if (std::abs(dx) != ring && std::abs(dz) != ring)
				continue;
			const int px = x + dx, pz = z + dz;
			editor.set_block_absolute(main, px, ring_y - 1, pz);
			editor.set_block_absolute(main, px, ring_y + 2, pz);
			if (std::abs(dx) == ring && std::abs(dz) == ring) {
				editor.set_block_absolute(main, px, ring_y, pz);
				editor.set_block_absolute(main, px, ring_y + 1, pz);
				continue;
			}
			const auto outward = std::abs(dx) == ring ? std::pair{(dx > 0) - (dx < 0), 0}
													  : std::pair{0, (dz > 0) - (dz < 0)};
			structure_kit::place(editor,
					structure_kit::stair_backed(
							POLISHED_DEEPSLATE_STAIRS, {-outward.first, -outward.second}),
					px, ring_y, pz);
			editor.set_block_absolute(YELLOW_CONCRETE, px, ring_y + 1, pz);
		}
	fence_ring(editor, site, own, footprints, roads, seed, 7.0, floor);
}

std::uint64_t cell_key(int x, int z)
{
	return (std::uint64_t(std::uint32_t(x)) << 32) | std::uint32_t(z);
}
double distance_to(double cx, double cz, int x, int z)
{
	const double dx = x + 0.5 - cx, dz = z + 0.5 - cz;
	return std::sqrt(dx * dx + dz * dz);
}
double angle_of(double cx, double cz, int x, int z)
{
	return std::fmod(std::atan2(z + 0.5 - cz, x + 0.5 - cx) + TAU, TAU);
}
int level_ride(WorldEditor &editor, const Cells &cells, const OwnCells &own,
		const BuildingFootprintBitmap &footprints, const RoadMaskBitmap &roads,
		Block paving)
{
	std::vector<int> levels;
	levels.reserve(cells.size());
	for (const auto &[x, z] : cells)
		levels.push_back(
				editor.terrain_level(x, z).value_or(editor.get_ground_level(x, z)));
	if (levels.empty())
		return 0;
	auto mid = levels.begin() + levels.size() / 2;
	std::nth_element(levels.begin(), mid, levels.end());
	const int floor = *mid;
	for (const auto &[x, z] : cells) {
		if (roads.contains(x, z) ||
				(footprints.contains(x, z) && !own.contains(cell_key(x, z))))
			continue;
		editor.register_road_surface_y(x, z, floor);
		editor.set_block_absolute(paving, x, floor, z);
	}
	return floor;
}
void fence_ring(WorldEditor &editor, const Site &s, const OwnCells &own,
		const BuildingFootprintBitmap &footprints, const RoadMaskBitmap &roads,
		std::uint64_t seed, double radius, int floor)
{
	const double gate = (seed % 360) * PI / 180.0;
	for (const auto &[x, z] : disc(s.x, s.z, radius + 0.5)) {
		const double d = distance_to(s.x, s.z, x, z);
		if (d < radius - 0.5 || roads.contains(x, z) ||
				(footprints.contains(x, z) && !own.contains(cell_key(x, z))))
			continue;
		const double off = std::fmod(angle_of(s.x, s.z, x, z) - gate + TAU, TAU);
		if (off < 1.6 / radius || off > TAU - 1.6 / radius)
			continue;
		connected_blocks::place_connected(editor, IRON_BARS, x, floor + 1, z);
	}
}
Cells ride_disc(double x, double z, double r)
{
	Cells out;
	const int ri = int(std::ceil(r)) + 1, bx = int(std::floor(x)),
			  bz = int(std::floor(z));
	for (int px = bx - ri; px <= bx + ri; ++px)
		for (int pz = bz - ri; pz <= bz + ri; ++pz)
			if (distance_to(x, z, px, pz) <= r)
				out.emplace_back(px, pz);
	return out;
}

void draw_carousel(WorldEditor &e, const ProcessedElement &element, const Site &s,
		const OwnCells &own, const BuildingFootprintBitmap &fp,
		const RoadMaskBitmap &roads, std::uint64_t seed, Block main, Block accent)
{
	const double r = std::clamp(s.length > 0 ? (s.length + s.width) / 4 : 7.0, 4.0, 14.0);
	const Cells pad = ride_disc(s.x, s.z, r + 1.5);
	const int floor = level_ride(e, pad, own, fp, roads, POLISHED_ANDESITE),
			  deck = floor + 1;
	const int eave = deck + 5, apex = eave + std::max(2, int(std::lround(r * 0.55)));
	const int sectors = std::clamp(int(std::lround(r * 1.6)), 8, 20) & ~1;
	for (const auto &[x, z] : ride_disc(s.x, s.z, r)) {
		const double d = distance_to(s.x, s.z, x, z);
		const int sector = int(angle_of(s.x, s.z, x, z) / TAU * sectors);
		const Block board =
				d > r - 1 ? GOLD_BLOCK : (sector % 2 ? BIRCH_PLANKS : SPRUCE_PLANKS);
		e.set_block_absolute(board, x, deck, z);
		const int roof_y = std::min(apex, eave + int(std::lround((r - d) * 0.55)));
		e.set_block_absolute(sector % 2 ? accent : main, x, roof_y, z);
		if (d > r - 1)
			e.set_block_absolute(
					(x + z) % 3 == 0 ? GLOWSTONE : GOLD_BLOCK, x, eave - 1, z);
		if (d <= 1.6)
			for (int y = deck + 1; y < roof_y; ++y)
				e.set_block_absolute(y == deck + 1 || y == eave - 1
											 ? GOLD_BLOCK
											 : (sector % 2 ? WHITE_CONCRETE : main),
						x, y, z);
	}
	const int ax = int(std::floor(s.x)), az = int(std::floor(s.z));
	e.set_block_absolute(GOLD_BLOCK, ax, apex + 1, az);
	e.set_block_absolute(LIGHTNING_ROD, ax, apex + 2, az);
	if (add_spin_ride(e, element, s, own, fp, roads, floor, r, Ride::Carousel, seed,
				apex + 2)) {
		if (s.cells.empty())
			fence_ring(e, s, own, fp, roads, seed, r + 1.5, floor);
		return;
	}
	std::unordered_set<std::uint64_t> used;
	int placed_horses = 0;
	const int rings = r >= 9 ? 2 : 1;
	static const Block coats[] = {
			WHITE_WOOL, BROWN_TERRACOTTA, WHITE_WOOL, BLACK_WOOL, GRAY_WOOL};
	for (int ri = 0; ri < rings; ++ri) {
		const double ring = r - (ri == 0 ? 2.0 : 4.5);
		const int count = std::max(4, int(TAU * ring / 3.2));
		for (int h = 0; h < count; ++h) {
			const double a = TAU * (h + 0.5 * ri) / count;
			const int x = int(std::floor(s.x + ring * std::cos(a)));
			const int z = int(std::floor(s.z + ring * std::sin(a)));
			const auto tangent = structure_kit::axis_of(-std::sin(a), std::cos(a));
			const int nx = x + tangent.first, nz = z + tangent.second;
			// Preserve Rust's short-circuit insertion order: the body cell is
			// claimed before checking the head cell, even when that head collides.
			if (!used.insert(cell_key(x, z)).second ||
					!used.insert(cell_key(nx, nz)).second)
				continue;
			const int rise = (h + ri) % 2;
			const int roof = std::min(apex,
					eave + int(std::lround((r - distance_to(s.x, s.z, x, z)) * .55)));
			const Block coat = coats[(placed_horses + seed) % std::size(coats)];
			for (int y = deck + 1; y < roof; ++y)
				if (y != deck + 2 + rise)
					e.set_block_absolute(LIGHTNING_ROD, x, y, z);
			e.set_block_absolute(coat, x, deck + 2 + rise, z);
			structure_kit::place(e, structure_kit::stair_backed(QUARTZ_STAIRS, tangent),
					nx, deck + 2 + rise, nz);
			e.set_block_absolute(coat, nx, deck + 3 + rise, nz);
			++placed_horses;
		}
	}
	if (s.cells.empty())
		fence_ring(e, s, own, fp, roads, seed, r + 1.5, floor);
}

void draw_teacups(WorldEditor &e, const ProcessedElement &element, const Site &s,
		const OwnCells &own, const BuildingFootprintBitmap &fp,
		const RoadMaskBitmap &roads, std::uint64_t seed, Block main)
{
	const double r = std::clamp(s.length > 0 ? (s.length + s.width) / 4 : 8.0, 5.0, 14.0);
	const int floor = level_ride(
			e, ride_disc(s.x, s.z, r + 1.5), own, fp, roads, POLISHED_ANDESITE);
	for (const auto &[x, z] : ride_disc(s.x, s.z, r))
		e.set_block_absolute(distance_to(s.x, s.z, x, z) > r - 1 ? main : WHITE_CONCRETE,
				x, floor + 1, z);
	const bool moving = add_spin_ride(
			e, element, s, own, fp, roads, floor, r, Ride::Teacups, seed, floor + 5);
	const int cups = std::clamp(int(TAU * r * .55 / 4.5), 3, 8);
	if (!moving)
		for (int c = 0; c < cups; ++c) {
			const double a = TAU * c / cups, ux = s.x + r * .55 * std::cos(a),
						 uz = s.z + r * .55 * std::sin(a);
			const Block colour = RAINBOW[(c * 3 + seed) % std::size(RAINBOW)];
			for (const auto &[x, z] : ride_disc(ux, uz, 1.6)) {
				e.set_block_absolute(colour, x, floor + 2, z);
				if (distance_to(ux, uz, x, z) > .8)
					e.set_block_absolute(colour, x, floor + 3, z);
			}
			const int x = int(std::floor(ux)), z = int(std::floor(uz));
			e.set_block_absolute(OAK_FENCE, x, floor + 3, z);
			structure_kit::place(e, structure_kit::with_prop(OAK_SLAB, "type", "bottom"),
					x, floor + 4, z);
		}
	const int ax = int(std::floor(s.x)), az = int(std::floor(s.z));
	for (int y = floor + 2; y <= floor + 4; ++y)
		e.set_block_absolute(main, ax, y, az);
	e.set_block_absolute(GLOWSTONE, ax, floor + 5, az);
	fence_ring(e, s, own, fp, roads, seed, r + 1.0, floor);
}

void draw_swing_ride(WorldEditor &e, const ProcessedElement &element, const Site &s,
		const OwnCells &own, const BuildingFootprintBitmap &fp,
		const RoadMaskBitmap &roads, std::uint64_t seed, Block main, Block accent,
		std::optional<double> tagged_height)
{
	const double r = std::clamp(s.length > 0 ? (s.length + s.width) / 4 : 8.0, 5.0, 14.0);
	const int floor = level_ride(
			e, ride_disc(s.x, s.z, r + 1.5), own, fp, roads, POLISHED_ANDESITE);
	const double crown_r = std::max(r * .8, 4.0);
	const int top = floor + std::clamp(tagged_height ? int(std::lround(*tagged_height))
													 : 9 + int(r * .4),
									8, 25);
	const int rim = top - 2, sectors = 16;
	for (const auto &[x, z] : ride_disc(s.x, s.z, crown_r + .5)) {
		const double d = distance_to(s.x, s.z, x, z), a = angle_of(s.x, s.z, x, z);
		const Block stripe = (int(a / TAU * sectors) % 2) ? accent : main;
		const int y = std::min(top + 1, rim + int(std::lround((crown_r - d) * .45)));
		e.set_block_absolute(stripe, x, y, z);
		if (d > crown_r - 1)
			e.set_block_absolute((x + z) % 3 == 0 ? GLOWSTONE : main, x, rim - 1, z);
		if (d <= 1.0)
			for (int cy = floor + 1; cy < rim; ++cy)
				e.set_block_absolute(
						(cy - floor) % 4 == 0 ? main : WHITE_CONCRETE, x, cy, z);
	}
	const double animated_radius = crown_r - 1.45;
	if (add_swing_ride(e, element, s, own, fp, roads, ride_disc(s.x, s.z, r + 1.5), floor,
				top + 1, animated_radius, rim + 1.08, 0.0, main, accent)) {
		fence_ring(e, s, own, fp, roads, seed, r + 1.0, floor);
		return;
	}
	const double swing_r = crown_r - 1.2;
	const int count = std::max(6, int(TAU * swing_r / 2.5));
	std::unordered_set<std::uint64_t> used;
	for (int k = 0; k < count; ++k) {
		const double a = TAU * k / count;
		const int x = int(std::floor(s.x + swing_r * std::cos(a)));
		const int z = int(std::floor(s.z + swing_r * std::sin(a)));
		if (!used.insert(cell_key(x, z)).second)
			continue;
		const int crown =
				rim + int(std::lround((crown_r - distance_to(s.x, s.z, x, z)) * .45));
		for (int y = floor + 3; y < crown; ++y)
			e.set_block_absolute(CHAIN_Y, x, y, z);
		const auto outward = structure_kit::axis_of(std::cos(a), std::sin(a));
		structure_kit::place(e,
				structure_kit::stair_backed(
						DARK_OAK_STAIRS, {-outward.first, -outward.second}),
				x, floor + 2, z);
	}
	fence_ring(e, s, own, fp, roads, seed, r + 1.0, floor);
}

void draw_star_flyer(WorldEditor &e, const ProcessedElement &element, const Site &s,
		const OwnCells &own, const BuildingFootprintBitmap &fp,
		const RoadMaskBitmap &roads, std::uint64_t seed, Block main, Block accent,
		std::optional<double> tagged_height)
{
	const int floor =
			level_ride(e, ride_disc(s.x, s.z, 9.5), own, fp, roads, POLISHED_ANDESITE);
	const int h = std::clamp(int(std::lround(tagged_height.value_or(60.0))), 30, 130);
	const int ax = int(std::floor(s.x)), az = int(std::floor(s.z)), top = floor + h;
	for (int y = floor + 1; y <= top; ++y) {
		const Block b = (y - floor) % 12 < 2 ? main : WHITE_CONCRETE;
		e.set_block_absolute(b, ax, y, az);
		if (y < top - 3)
			for (const auto &[dx, dz] : {std::pair{1, 0}, {-1, 0}, {0, 1}, {0, -1}})
				e.set_block_absolute(b, ax + dx, y, az + dz);
	}
	for (const auto &[x, z] : ride_disc(s.x, s.z, 2.6)) {
		for (int y = top - 2; y <= top; ++y)
			e.set_block_absolute(accent, x, y, z);
		e.set_block_absolute(GLOWSTONE, x, top + 1, z);
	}
	e.set_block_absolute(LIGHTNING_ROD, ax, top + 2, az);
	e.set_block_absolute(REDSTONE_LAMP, ax, top + 3, az);
	if (add_swing_ride(e, element, s, own, fp, roads, ride_disc(s.x, s.z, 9.5), floor,
				top + 3, 5.7, floor + 8.15, static_cast<double>(h) - 13.0, main,
				accent)) {
		fence_ring(e, s, own, fp, roads, seed, 9.0, floor);
		return;
	}
	const int ring_y = top - int(std::lround(h * .18)) - 4;
	for (const auto &[x, z] : ride_disc(s.x, s.z, 8.0)) {
		const double d = distance_to(s.x, s.z, x, z);
		if (d <= 1.6)
			continue;
		const Block b = int(angle_of(s.x, s.z, x, z) / TAU * 16) % 2 ? accent : main;
		e.set_block_absolute(b, x, ring_y + (d > 6.5 ? 0 : 1), z);
		if (d > 6.5 && (x + z) % 3 == 0)
			e.set_block_absolute(GLOWSTONE, x, ring_y - 1, z);
	}
	for (int k = 0; k < 24; ++k) {
		const double a = TAU * k / 24, ux = std::cos(a), uz = std::sin(a);
		const structure_kit::Point3 from{s.x + ux * 7.0, double(ring_y), s.z + uz * 7.0};
		const structure_kit::Point3 to{
				from[0] + ux * 9.0 * .57, from[1] - 9.0 * .82, from[2] + uz * 9.0 * .57};
		structure_kit::beam(e, from, to, .06, "minecraft:gray_concrete",
				std::bit_cast<std::int64_t>(seed + static_cast<std::uint64_t>(k)),
				CHAIN_X, CHAIN_Y);
		const auto out = structure_kit::axis_of(ux, uz);
		structure_kit::place(e,
				structure_kit::stair_backed(DARK_OAK_STAIRS, {-out.first, -out.second}),
				int(std::floor(to[0])), int(std::floor(to[1])), int(std::floor(to[2])));
	}
	fence_ring(e, s, own, fp, roads, seed, 9.0, floor);
}

void draw_pirate_ship(WorldEditor &e, const ProcessedElement &element, const Site &s,
		const OwnCells &own, const BuildingFootprintBitmap &fp,
		const RoadMaskBitmap &roads, std::uint64_t seed, Block main, Block accent)
{
	const double len = std::clamp(s.length > 0 ? s.length : 16.0, 10.0, 26.0);
	const double hl = len * .5, hw = len >= 16 ? 3.0 : 2.0;
	const auto f = structure_kit::Frame::from_heading(s.x, s.z, s.ux, s.uz);
	Cells pad;
	for (const auto &c : f.cells(-hl - 2, hl + 2, -hw - 4, hw + 4))
		pad.emplace_back(c.x, c.z);
	const int floor = level_ride(e, pad, own, fp, roads, POLISHED_ANDESITE);
	const int keel = floor + 2;
	const double pivot = keel + len * .6 + 2;
	const double reach = pivot - floor;
	std::vector<std::pair<int, int>> swept;
	for (const auto &cell : f.cells(-reach, reach, -hw - 2.0, hw + 2.0))
		swept.emplace_back(cell.x, cell.z);
	const bool moving = e.rides_enabled() &&
						ride_area_safe(e, swept, floor,
								static_cast<int>(std::ceil(pivot)) + 1, fp, roads, own);
	if (moving) {
		const std::uint8_t kind = element.is_node() ? 1 : element.is_way() ? 2 : 3;
		e.add_ride(kind, element.id(), make_ship_ride(s, len, hw, pivot, floor, main));
	}
	if (!moving) {
		for (const auto &c : f.cells(-hl, hl, -hw - .5, hw + .5)) {
			const int x = c.x, z = c.z;
			const double a = c.a, b = c.b, u = std::min(std::abs(a) / hl, 1.0);
			const int lift = int(std::lround(u * u * u * 4));
			const int bottom = keel + lift + (std::abs(b) > hw - 1 ? 1 : 0);
			const int gunwale = keel + 3 + lift;
			const bool side = std::abs(b) > hw - .5 || std::abs(a) > hl - 1;
			for (int y = bottom; y <= gunwale; ++y) {
				if (!side && y != bottom)
					continue;
				const Block block = y == gunwale && side	   ? accent
									: y == gunwale - 1 && side ? main
															   : DARK_OAK_PLANKS;
				e.set_block_absolute(block, x, y, z);
			}
			if (!side && int(std::lround(a)) % 2 == 0 && std::abs(a) > 1) {
				const auto back = structure_kit::axis_of(
						s.ux * (a < 0 ? -1 : 1), s.uz * (a < 0 ? -1 : 1));
				structure_kit::place(e, structure_kit::stair_backed(SPRUCE_STAIRS, back),
						x, bottom + 1, z);
			}
		}
		auto [bx, bz] = f.cell(hl + .5, 0);
		e.set_block_absolute(GOLD_BLOCK, bx, keel + 6, bz);
		auto [mx, mz] = f.cell(0, 0);
		for (int y = keel + 1; y < keel + 9; ++y)
			e.set_block_absolute(SPRUCE_LOG, mx, y, mz);
		for (const auto &c : f.cells(.5, 3.5, -.5, .5))
			for (int y = keel + 6; y < keel + 9; ++y)
				e.set_block_absolute(BLACK_WOOL, c.x, y, c.z);
	}
	const double frame_b = hw + 2, foot = len * .45;
	for (double side : {-frame_b, frame_b}) {
		for (double dir : {-1.0, 1.0}) {
			const int n = std::max(1, int(std::ceil(std::max(pivot - floor, foot) * 2)));
			for (int k = 0; k <= n; ++k) {
				const double t = double(k) / n;
				auto [x, z] = f.cell(dir * foot * t, side);
				e.set_block_absolute(WHITE_CONCRETE, x,
						int(std::floor(pivot - (pivot - floor) * t)), z);
			}
			if (!moving) {
				const double arm_b = side - std::copysign(1.0, side);
				const int an = std::max(
						1, int(std::ceil(std::max(pivot - (keel + 3), hl * .55) * 2)));
				for (int k = 0; k <= an; ++k) {
					const double t = double(k) / an;
					auto [x, z] = f.cell(dir * hl * .55 * t, arm_b);
					e.set_block_absolute(main, x,
							int(std::floor(pivot - (pivot - (keel + 3)) * t)), z);
				}
			}
		}
	}
	for (const auto &c : f.cells(-.5, .5, -frame_b - .5, frame_b + .5))
		e.set_block_absolute(GRAY_CONCRETE, c.x, int(std::floor(pivot)), c.z);
	for (const auto &c : f.cells(-3, 3, hw + .5, hw + 1.5))
		e.set_block_absolute(SMOOTH_STONE_SLAB, c.x, floor + 1, c.z);
	(void)seed;
}

void draw_bumper_cars(WorldEditor &e, const ProcessedElement &element, const Site &s,
		const OwnCells &own, const BuildingFootprintBitmap &fp,
		const RoadMaskBitmap &roads, std::uint64_t seed, Block main, Block accent)
{
	Cells cells;
	if (s.cells.size() >= 30) {
		cells = s.cells;
	} else {
		const auto f = structure_kit::Frame::from_heading(s.x, s.z, s.ux, s.uz);
		for (const auto &c : f.cells(-8, 8, -5, 5))
			cells.emplace_back(c.x, c.z);
	}
	std::unordered_set<std::uint64_t> set;
	for (const auto &[x, z] : cells)
		set.insert(cell_key(x, z));
	const int floor = level_ride(e, cells, own, fp, roads, SMOOTH_STONE),
			  ceiling = floor + 5;
	auto edge = [&](int x, int z) {
		return !set.contains(cell_key(x + 1, z)) || !set.contains(cell_key(x - 1, z)) ||
			   !set.contains(cell_key(x, z + 1)) || !set.contains(cell_key(x, z - 1));
	};
	for (const auto &[x, z] : cells) {
		if (edge(x, z)) {
			e.set_block_absolute(BLACK_CONCRETE, x, floor + 1, z);
			if ((x + 2 * z) % 6 == 0)
				for (int y = floor + 2; y < ceiling; ++y)
					e.set_block_absolute(GRAY_CONCRETE, x, y, z);
			const int band_phase = ((x + z) % 4 + 4) % 4;
			const Block band = band_phase < 2 ? main : accent;
			e.set_block_absolute(band, x, ceiling, z);
			e.set_block_absolute((x + z) % 3 == 0 ? GLOWSTONE : band, x, ceiling + 1, z);
		} else {
			e.set_block_absolute(x % 4 == 0 && z % 4 == 0 ? SEA_LANTERN : GRAY_CONCRETE,
					x, ceiling, z);
		}
	}
	if (e.rides_enabled()) {
		const auto frame = structure_kit::Frame::from_heading(s.x, s.z, s.ux, s.uz);
		const double half_length = s.cells.size() >= 30 ? s.length * 0.5 : 8.0;
		const double half_width = s.cells.size() >= 30 ? s.width * 0.5 : 5.0;
		const double length = std::min(half_length - 2.75, 10.0);
		const double width = std::min(half_width - 2.75, 6.0);
		const auto swept =
				frame.cells(-length - 2.5, length + 2.5, -width - 2.5, width + 2.5);
		const bool contained =
				length >= 3.6 && width >= 2.2 &&
				std::all_of(swept.begin(), swept.end(), [&](const auto &cell) {
					return set.contains(cell_key(cell.x, cell.z));
				});
		if (contained && ride_area_safe(e, cells, floor, ceiling + 1, fp, roads, own)) {
			const std::uint8_t source_kind = element.is_node()	? 1
											 : element.is_way() ? 2
																: 3;
			e.add_ride(source_kind, element.id(),
					make_dodgems_ride(s, floor, length, width));
			return;
		}
	}
	Cells inner;
	for (const auto &[x, z] : cells) {
		bool inside = true;
		for (int dx = -2; dx <= 2 && inside; ++dx)
			for (int dz = -2; dz <= 2; ++dz)
				if (!set.contains(cell_key(x + dx, z + dz))) {
					inside = false;
					break;
				}
		if (inside)
			inner.emplace_back(x, z);
	}
	if (inner.empty())
		return;
	OwnCells taken;
	const int wanted = std::clamp(int(inner.size() / 14), 3, 16);
	int placed = 0;
	for (std::size_t i = 0; placed < wanted && i < inner.size() * 2; ++i) {
		const auto pick = inner[structure_kit::mix(seed, i) % inner.size()];
		const auto dir = [&]() -> std::pair<int, int> {
			// Rust advances the placement counter after selecting `pick`, then uses
			// that incremented value for the direction roll.
			switch (structure_kit::mix(seed, 1001 + i) % 4) {
			case 0:
				return {1, 0};
			case 1:
				return {-1, 0};
			case 2:
				return {0, 1};
			default:
				return {0, -1};
			}
		}();
		const std::pair<int, int> front{pick.first + dir.first, pick.second + dir.second};
		bool conflict = false;
		for (int dx = -1; dx <= 1; ++dx)
			for (int dz = -1; dz <= 1; ++dz)
				conflict |= taken.contains(cell_key(pick.first + dx, pick.second + dz)) ||
							taken.contains(cell_key(front.first + dx, front.second + dz));
		if (conflict)
			continue;
		taken.insert(cell_key(pick.first, pick.second));
		taken.insert(cell_key(front.first, front.second));
		const Block colour = RAINBOW[(placed + seed) % std::size(RAINBOW)];
		e.set_block_absolute(colour, front.first, floor + 1, front.second);
		structure_kit::place(e,
				structure_kit::stair_backed(
						POLISHED_DEEPSLATE_STAIRS, {-dir.first, -dir.second}),
				pick.first, floor + 1, pick.second);
		for (int y = floor + 2; y < ceiling; ++y)
			e.set_block_absolute(IRON_BARS, pick.first, y, pick.second);
		++placed;
	}
}

void draw_spinner(WorldEditor &e, const ProcessedElement &element, const Site &s,
		const OwnCells &own, const BuildingFootprintBitmap &fp,
		const RoadMaskBitmap &roads, std::uint64_t seed, Block main, Block accent)
{
	const double r = std::clamp(s.length > 0 ? (s.length + s.width) / 4 : 8.0, 4.0, 13.0);
	const int floor = level_ride(
			e, ride_disc(s.x, s.z, r + 1.5), own, fp, roads, POLISHED_ANDESITE);
	for (const auto &[x, z] : ride_disc(s.x, s.z, r)) {
		const double d = distance_to(s.x, s.z, x, z), a = angle_of(s.x, s.z, x, z);
		const Block b =
				d > r - 1 ? accent : (int(a / TAU * 12) % 2 ? WHITE_CONCRETE : main);
		e.set_block_absolute(b, x, floor + 1, z);
	}
	const int hub_top = floor + 6;
	for (const auto &[x, z] : ride_disc(s.x, s.z, 1.6))
		for (int y = floor + 2; y <= hub_top; ++y)
			e.set_block_absolute(y == hub_top ? GLOWSTONE : main, x, y, z);
	if (add_spin_ride(
				e, element, s, own, fp, roads, floor, r, Ride::Spinner, seed, hub_top)) {
		fence_ring(e, s, own, fp, roads, seed, r + 1.0, floor);
		return;
	}
	for (int k = 0; k < 6; ++k) {
		const double a = TAU * k / 6 + (seed % 60) * PI / 180.0;
		const double ux = std::cos(a), uz = std::sin(a), reach = r - 2.0;
		const int n = std::max(1, int(reach * 3));
		for (int i = 0; i <= n; ++i) {
			const double t = double(i) / n, d = 1.5 + (reach - 1.5) * t;
			const int x = int(std::floor(s.x + ux * d)),
					  z = int(std::floor(s.z + uz * d));
			e.set_block_absolute(accent, x, hub_top - 1 - int(std::lround(t * 2)), z);
		}
		const int ex = int(std::floor(s.x + ux * reach)),
				  ez = int(std::floor(s.z + uz * reach));
		const auto out = structure_kit::axis_of(ux, uz);
		const Block colour = RAINBOW[(k + seed) % std::size(RAINBOW)];
		for (const auto &[dx, dz] :
				{std::pair{0, 0}, std::pair{out.second, -out.first}}) {
			e.set_block_absolute(colour, ex + dx, floor + 2, ez + dz);
			structure_kit::place(e,
					structure_kit::stair_backed(
							POLISHED_DEEPSLATE_STAIRS, {-out.first, -out.second}),
					ex + dx - out.first, floor + 2, ez + dz - out.second);
		}
		e.set_block_absolute(CHAIN_Y, ex, floor + 3, ez);
	}
	fence_ring(e, s, own, fp, roads, seed, r + 1.0, floor);
}

} // namespace

bool is_observation_wheel(
		const std::optional<double> &height, double footprint_length, double scale)
{
	const double cutoff = OBSERVATION_WHEEL_M * scale;
	return height ? *height >= cutoff && *height - CAPSULE_RING >= SMALLEST_WHEEL
				  : footprint_length >= cutoff;
}

bool claims(const tags_t &tags)
{
	return kind(tags).has_value();
}
bool replaces_parts(const tags_t &tags)
{
	auto r = kind(tags);
	return r && *r != Ride::Spinner;
}

bool generate_ride(WorldEditor &editor, const ProcessedElement &e,
		const FloodFillCache &fills, const BuildingFootprintBitmap &footprints,
		const RoadMaskBitmap &roads, double scale,
		const std::optional<std::chrono::milliseconds> &timeout)
{
	auto ride = kind(e.tags());
	if (!ride)
		return false;
	Site s = make_site(e, fills, timeout);
	if (!e.is_node() && e.nodes().empty())
		return false;
	int r = int(std::round((s.length + s.width) * 0.25));
	if (r <= 0)
		r = *ride == Ride::Wheel ? 12 : *ride == Ride::Tower ? 4 : 7;
	if (*ride == Ride::Spinner && s.length > 0 &&
			(s.length > 30 * scale || s.width < s.length * 0.55))
		return false;
	// Keep ownership tied to the mapped outline. Node rides have no owned polygon;
	// their generated pad must not make overlapping buildings look like the same feature.
	OwnCells own;
	for (auto [x, z] : s.cells)
		own.insert(cell_key(x, z));
	const auto centre = std::pair{
			static_cast<int>(std::floor(s.x)), static_cast<int>(std::floor(s.z))};
	const bool is_building =
			e.tags().contains("building") || e.tags().contains("building:part");
	if (footprints.contains(centre.first, centre.second) &&
			!(is_building && own.contains(cell_key(centre.first, centre.second))))
		return false;
	const auto [main, accent] =
			ride_colours(e.tags(), structure_kit::mix(e.id(), 0x52'49'44'45ULL));
	const auto seed = structure_kit::mix(e.id(), 0x52'49'44'45ULL);
	double h = 0.0;
	bool explicit_height = false;
	if (const auto *height = tag(e.tags(), "height"))
		if (const auto metres = mapillary::geodesy::parse_length_m(*height);
				metres && *metres > 1.0 && *metres < 400.0) {
			h = *metres * scale;
			explicit_height = true;
		}
	if (!explicit_height) {
		if (*ride == Ride::StarFlyer)
			h = 60.0;
		else if (*ride == Ride::Wheel)
			h = 2.0 * r;
		else if (*ride == Ride::Tower)
			h = s.length > 0.0 ? std::clamp(s.length * 3.0, 15.0, 60.0) : 40.0;
	}
	int floor = 0;
	if (*ride == Ride::Carousel) {
		draw_carousel(editor, e, s, own, footprints, roads, seed, main, accent);
	} else if (*ride == Ride::Teacups) {
		draw_teacups(editor, e, s, own, footprints, roads, seed, main);
	} else if (*ride == Ride::Swing) {
		draw_swing_ride(editor, e, s, own, footprints, roads, seed, main, accent,
				explicit_height ? std::optional<double>(h) : std::nullopt);
	} else if (*ride == Ride::StarFlyer) {
		draw_star_flyer(editor, e, s, own, footprints, roads, seed, main, accent,
				explicit_height ? std::optional<double>(h) : std::nullopt);
	} else if (*ride == Ride::Wheel) {
		const auto frame = structure_kit::Frame::from_heading(s.x, s.z, s.ux, s.uz);
		const double diameter = std::clamp(explicit_height ? std::max(h - 4.0, 12.0)
										   : s.length > 0  ? std::max(s.length, 12.0)
														   : 30.0,
				12.0, 150.0);
		const double gap = diameter >= 50 ? 3.0 : 2.0;
		Cells pad;
		for (const auto &cell :
				frame.cells(-diameter * .31 - 2, diameter * .31 + 2, -gap - 3, gap + 3))
			pad.emplace_back(cell.x, cell.z);
		floor = level_ride(editor, pad, own, footprints, roads, POLISHED_ANDESITE);
		const auto *wheel_colour = tag(e.tags(), "colour");
		if (!wheel_colour)
			wheel_colour = tag(e.tags(), "building:colour");
		const Block tagged_rim =
				wheel_colour
						? structure_kit::concrete_for_colour(*wheel_colour).value_or(AIR)
						: AIR;
		draw_big_wheel(editor, e, s, own, footprints, roads, floor, h, explicit_height,
				scale, tagged_rim);
	} else if (*ride == Ride::Tower) {
		floor = level_ride(editor, ride_disc(s.x, s.z, 7.5), own, footprints, roads,
				POLISHED_ANDESITE);
		draw_drop_tower(
				editor, e, s, own, footprints, roads, seed, floor, h, main, accent);
	} else if (*ride == Ride::Ship) {
		draw_pirate_ship(editor, e, s, own, footprints, roads, seed, main, accent);
	} else if (*ride == Ride::Bumper) {
		draw_bumper_cars(editor, e, s, own, footprints, roads, seed, main, accent);
	} else if (*ride == Ride::Spinner) {
		draw_spinner(editor, e, s, own, footprints, roads, seed, main, accent);
	}
	return true;
}

} // namespace arnis::attractions
