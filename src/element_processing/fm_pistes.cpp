#include "fm_pistes.h"

#include "../ground_generation.h"
#include "../ground_decoration.h"
#include "../osm_parser.h"
#include "../decals/font.h"
#include "signage.h"
#include "highways.h"
#include "../clipping.h"
#include "../../../arnis_world_editor.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <map>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <unordered_map>
#include <string_view>
#include <tuple>

namespace arnis::element_processing::pistes
{
using namespace block_definitions;
namespace
{
constexpr std::uint32_t SALT_WIDTH = 0x5157E001u;
constexpr std::uint32_t SALT_EDGE = 0x5157E002u;

std::string_view tag(const tags_t &tags, std::string_view key)
{
	const auto it = tags.find(std::string(key));
	if (it == tags.end())
		return {};
	const auto first = it->second.find_first_not_of(" \t\r\n");
	if (first == std::string::npos)
		return {};
	const auto last = it->second.find_last_not_of(" \t\r\n");
	return std::string_view(it->second).substr(first, last - first + 1);
}

bool yes(const tags_t &tags, std::string_view key)
{
	const auto value = tag(tags, key);
	return !value.empty() && value != "no";
}

std::optional<double> width_value(std::string_view raw)
{
	std::string value(raw);
	value.erase(std::remove_if(value.begin(), value.end(),
						[](unsigned char c) { return std::isspace(c) || c == 'm'; }),
			value.end());
	std::replace(value.begin(), value.end(), ',', '.');
	try {
		std::size_t used = 0;
		const double parsed = std::stod(value, &used);
		if (used != value.size() || !std::isfinite(parsed) || parsed <= 0.0)
			return std::nullopt;
		return std::clamp(parsed, 1.5, 150.0);
	} catch (...) {
		return std::nullopt;
	}
}

Block piste_pane(decals::PisteColour colour)
{
	switch (colour) {
	case decals::PisteColour::Green:
		return GREEN_STAINED_GLASS_PANE;
	case decals::PisteColour::Blue:
		return BLUE_STAINED_GLASS_PANE;
	case decals::PisteColour::Red:
		return RED_STAINED_GLASS_PANE;
	case decals::PisteColour::Black:
		return BLACK_STAINED_GLASS_PANE;
	case decals::PisteColour::Orange:
		return ORANGE_STAINED_GLASS_PANE;
	case decals::PisteColour::Yellow:
		return YELLOW_STAINED_GLASS_PANE;
	}
	return BLUE_STAINED_GLASS_PANE;
}

Block piste_concrete(decals::PisteColour colour)
{
	switch (colour) {
	case decals::PisteColour::Green:
		return GREEN_CONCRETE;
	case decals::PisteColour::Blue:
		return BLUE_CONCRETE;
	case decals::PisteColour::Red:
		return RED_CONCRETE;
	case decals::PisteColour::Black:
		return BLACK_CONCRETE;
	case decals::PisteColour::Orange:
		return ORANGE_CONCRETE;
	case decals::PisteColour::Yellow:
		return YELLOW_CONCRETE;
	}
	return BLUE_CONCRETE;
}

decals::PisteColour mark_colour(decals::PisteMark mark)
{
	if (mark.kind == decals::PisteMark::Kind::Plate)
		return mark.colour;
	switch (mark.symbol) {
	case decals::PisteSymbol::GreenCircle:
		return decals::PisteColour::Green;
	case decals::PisteSymbol::BlueSquare:
		return decals::PisteColour::Blue;
	case decals::PisteSymbol::OrangeOval:
		return decals::PisteColour::Orange;
	case decals::PisteSymbol::BlackDiamond:
	case decals::PisteSymbol::DoubleBlackDiamond:
		return decals::PisteColour::Black;
	}
	return decals::PisteColour::Black;
}

std::pair<int, int> round_xz(double x, double z);

std::vector<std::pair<std::pair<double, double>, std::pair<double, double>>> stations(
		const std::vector<std::pair<double, double>> &pts, double spacing, double offset)
{
	std::vector<std::pair<std::pair<double, double>, std::pair<double, double>>> out;
	double next = offset, walked = 0.0;
	for (std::size_t i = 1; i < pts.size(); ++i) {
		const auto [ax, az] = pts[i - 1];
		const auto [bx, bz] = pts[i];
		const double dx = bx - ax, dz = bz - az, len = std::hypot(dx, dz);
		if (len < 1e-6)
			continue;
		while (next <= walked + len) {
			const double t = (next - walked) / len;
			out.push_back({{ax + dx * t, az + dz * t}, {dx / len, dz / len}});
			next += spacing;
		}
		walked += len;
	}
	return out;
}

std::int8_t uphill_facing(std::pair<double, double> t)
{
	const double ux = -t.first, uz = -t.second;
	if (std::abs(ux) >= std::abs(uz))
		return ux >= 0.0 ? 5 : 4;
	return uz >= 0.0 ? 3 : 2;
}

std::pair<int, int> board_right(std::int8_t facing)
{
	switch (facing) {
	case 2:
		return {-1, 0};
	case 3:
		return {1, 0};
	case 4:
		return {0, 1};
	default:
		return {0, -1};
	}
}

std::uint64_t tile_key(int tx, int tz)
{
	return (std::uint64_t(static_cast<std::uint32_t>(tx)) << 32) |
		   static_cast<std::uint32_t>(tz);
}

int floor_div64(int value)
{
	const int q = value / 64;
	return value % 64 < 0 ? q - 1 : q;
}

std::pair<int, int> round_xz(double x, double z)
{
	return {static_cast<int>(std::llround(x)), static_cast<int>(std::llround(z))};
}

template <typename F>
void for_band(double ax, double az, double bx, double bz, double reach, F &&f)
{
	const double dx = bx - ax, dz = bz - az;
	const double len = std::hypot(dx, dz);
	const std::size_t pieces = std::max<std::size_t>(
			1, static_cast<std::size_t>(std::ceil(len / std::max(16.0, reach))));
	const double len2 = std::max(1e-9, dx * dx + dz * dz);
	for (std::size_t k = 0; k < pieces; ++k) {
		const double t0 = double(k) / pieces, t1 = double(k + 1) / pieces;
		const double x0 = ax + dx * t0, z0 = az + dz * t0;
		const double x1 = ax + dx * t1, z1 = az + dz * t1;
		const int min_x = static_cast<int>(std::floor(std::min(x0, x1) - reach));
		const int max_x = static_cast<int>(std::ceil(std::max(x0, x1) + reach));
		const int min_z = static_cast<int>(std::floor(std::min(z0, z1) - reach));
		const int max_z = static_cast<int>(std::ceil(std::max(z0, z1) + reach));
		for (int x = min_x; x <= max_x; ++x)
			for (int z = min_z; z <= max_z; ++z) {
				const double t =
						std::clamp(((x - ax) * dx + (z - az) * dz) / len2, t0, t1);
				const double qx = ax + dx * t, qz = az + dz * t;
				const double distance = std::hypot(x - qx, z - qz);
				if (distance <= reach)
					f(x, z, distance, qx, qz);
			}
	}
}

template <typename F>
void fill_ring(const std::vector<std::pair<double, double>> &ring, F &&f)
{
	if (ring.size() < 4)
		return;
	double min_z = std::numeric_limits<double>::max();
	double max_z = std::numeric_limits<double>::lowest();
	for (const auto &[x, z] : ring) {
		(void)x;
		min_z = std::min(min_z, z);
		max_z = std::max(max_z, z);
	}
	std::vector<double> crossings;
	for (int z = static_cast<int>(std::ceil(min_z));
			z <= static_cast<int>(std::floor(max_z)); ++z) {
		crossings.clear();
		for (std::size_t i = 1; i < ring.size(); ++i) {
			const auto [ax, az] = ring[i - 1];
			const auto [bx, bz] = ring[i];
			if ((az <= z && z < bz) || (bz <= z && z < az))
				crossings.push_back(ax + (z - az) * (bx - ax) / (bz - az));
		}
		std::sort(crossings.begin(), crossings.end());
		for (std::size_t i = 1; i < crossings.size(); i += 2)
			for (int x = static_cast<int>(std::ceil(crossings[i - 1]));
					x <= static_cast<int>(std::floor(crossings[i])); ++x)
				f(x, z);
	}
}

template <typename F>
void fill_rings(const std::vector<std::vector<std::pair<double, double>>> &rings, F &&f)
{
	double min_z = std::numeric_limits<double>::max();
	double max_z = std::numeric_limits<double>::lowest();
	for (const auto &ring : rings)
		for (const auto &[x, z] : ring) {
			(void)x;
			min_z = std::min(min_z, z);
			max_z = std::max(max_z, z);
		}
	if (min_z > max_z)
		return;
	std::vector<double> crossings;
	for (int z = static_cast<int>(std::ceil(min_z));
			z <= static_cast<int>(std::floor(max_z)); ++z) {
		crossings.clear();
		for (const auto &ring : rings)
			for (std::size_t i = 1; i < ring.size(); ++i) {
				const auto [ax, az] = ring[i - 1];
				const auto [bx, bz] = ring[i];
				if ((az <= z && z < bz) || (bz <= z && z < az))
					crossings.push_back(ax + (z - az) * (bx - ax) / (bz - az));
			}
		std::sort(crossings.begin(), crossings.end());
		for (std::size_t i = 1; i < crossings.size(); i += 2)
			for (int x = static_cast<int>(std::ceil(crossings[i - 1]));
					x <= static_cast<int>(std::floor(crossings[i])); ++x)
				f(x, z);
	}
}

bool closed(const std::vector<ProcessedNode> &nodes)
{
	return nodes.size() >= 4 && nodes.front().id == nodes.back().id;
}

std::vector<std::pair<double, double>> points(const std::vector<ProcessedNode> &nodes)
{
	std::vector<std::pair<double, double>> out;
	out.reserve(nodes.size());
	for (const auto &node : nodes)
		out.emplace_back(node.x, node.z);
	return out;
}

Block piste_pole_block(decals::PisteColour colour)
{
	switch (colour) {
	case decals::PisteColour::Green:
		return GREEN_WOOL;
	case decals::PisteColour::Blue:
		return BLUE_STAINED_GLASS_PANE;
	case decals::PisteColour::Red:
		return RED_WOOL;
	case decals::PisteColour::Black:
		return BLACK_WOOL;
	case decals::PisteColour::Orange:
		return ORANGE_WOOL;
	case decals::PisteColour::Yellow:
		return YELLOW_WOOL;
	}
	return GRAY_STAINED_GLASS_PANE;
}

Block piste_plate_block(decals::PisteColour colour)
{
	switch (colour) {
	case decals::PisteColour::Green:
		return GREEN_CONCRETE;
	case decals::PisteColour::Blue:
		return BLUE_CONCRETE;
	case decals::PisteColour::Red:
		return RED_CONCRETE;
	case decals::PisteColour::Black:
		return BLACK_CONCRETE;
	case decals::PisteColour::Orange:
		return ORANGE_CONCRETE;
	case decals::PisteColour::Yellow:
		return YELLOW_CONCRETE;
	}
	return GRAY_CONCRETE;
}

std::int8_t uphill_facing(double dx, double dz)
{
	const double ux = -dx, uz = -dz;
	if (std::abs(ux) >= std::abs(uz))
		return ux >= 0.0 ? 5 : 4;
	return uz >= 0.0 ? 3 : 2;
}

} // namespace

std::optional<Spec> spec(const tags_t &tags)
{
	const auto raw_kind = tag(tags, "piste:type");
	if (raw_kind.empty())
		return std::nullopt;
	Spec out;
	bool found = false;
	std::size_t begin = 0;
	while (begin <= raw_kind.size()) {
		const auto end = raw_kind.find(';', begin);
		const auto value = raw_kind.substr(begin,
				end == std::string_view::npos ? raw_kind.size() - begin : end - begin);
		if (value == "downhill")
			out.kind = Kind::Downhill;
		else if (value == "nordic")
			out.kind = Kind::Nordic;
		else if (value == "sled")
			out.kind = Kind::Sled;
		else if (value == "connection")
			out.kind = Kind::Connection;
		else if (value == "playground" || value == "snow_park")
			out.kind = Kind::Playground;
		else
			goto next;
		found = true;
		break;
	next:
		if (end == std::string_view::npos)
			break;
		begin = end + 1;
	}
	if (!found)
		return std::nullopt;
	const auto difficulty = tag(tags, "piste:difficulty");
	if (difficulty == "novice")
		out.difficulty = Difficulty::Novice;
	else if (difficulty == "easy")
		out.difficulty = Difficulty::Easy;
	else if (difficulty == "intermediate")
		out.difficulty = Difficulty::Intermediate;
	else if (difficulty == "advanced")
		out.difficulty = Difficulty::Advanced;
	else if (difficulty == "expert")
		out.difficulty = Difficulty::Expert;
	else if (difficulty == "freeride" || difficulty == "extreme")
		out.difficulty = Difficulty::Freeride;
	const auto grooming = tag(tags, "piste:grooming");
	if (grooming.empty()) {
		out.grooming =
				out.kind == Kind::Downhill && out.difficulty == Difficulty::Freeride
						? Grooming::Backcountry
						: Grooming::Groomed;
	} else {
		std::string g(grooming);
		g.erase(std::remove_if(g.begin(), g.end(),
						[](unsigned char c) { return std::isspace(c); }),
				g.end());
		const auto has = [&](std::string_view part) {
			std::size_t at = 0;
			while (at <= g.size()) {
				const auto end = g.find_first_of(";+,", at);
				if (std::string_view(g).substr(at,
							end == std::string::npos ? g.size() - at : end - at) == part)
					return true;
				if (end == std::string::npos)
					break;
				at = end + 1;
			}
			return false;
		};
		const bool classic = has("classic"), skating = has("skating");
		if (classic && skating)
			out.grooming = Grooming::ClassicSkating;
		else if (classic)
			out.grooming = Grooming::Classic;
		else if (skating)
			out.grooming = Grooming::Skating;
		else if (has("scooter"))
			out.grooming = Grooming::Scooter;
		else if (has("mogul"))
			out.grooming = Grooming::Mogul;
		else if (has("backcountry") || has("no") || has("none") || has("ungroomed") ||
				 has("freeride"))
			out.grooming = Grooming::Backcountry;
	}
	if ((out.kind == Kind::Nordic || out.kind == Kind::Sled ||
				out.kind == Kind::Connection || out.kind == Kind::Playground) &&
			out.grooming == Grooming::Backcountry)
		return std::nullopt;
	if (out.kind == Kind::Nordic &&
			(out.grooming == Grooming::Groomed || out.grooming == Grooming::Mogul))
		out.grooming = Grooming::Classic;
	if (out.kind == Kind::Downhill &&
			(out.grooming == Grooming::Classic || out.grooming == Grooming::Skating ||
					out.grooming == Grooming::ClassicSkating))
		out.grooming = Grooming::Groomed;
	if ((out.kind == Kind::Downhill || out.kind == Kind::Sled ||
				out.kind == Kind::Connection || out.kind == Kind::Playground) &&
			out.grooming == Grooming::Scooter)
		out.grooming = Grooming::Groomed;
	const bool road = tags.contains("highway") || tags.contains("aerialway");
	if (auto width = tag(tags, "piste:width"); !width.empty())
		out.width_m = width_value(width);
	else if (!road) {
		if (auto width = tag(tags, "width"); !width.empty())
			out.width_m = width_value(width);
	}
	out.indoor = tag(tags, "indoor") == "yes";
	out.off_ground = yes(tags, "bridge") || yes(tags, "tunnel");
	out.on_road = tags.contains("highway");
	const auto highway = tag(tags, "highway");
	out.car_road = !highway.empty() && highways::is_carriageway(std::string(highway));
	const auto own = [&](std::string_view piste_key,
							 std::string_view key) -> std::optional<std::string> {
		auto value = tag(tags, piste_key);
		if (value.empty() && !road)
			value = tag(tags, key);
		return value.empty() ? std::nullopt
							 : std::optional<std::string>(std::string(value));
	};
	out.name = own("piste:name", "name");
	out.number = own("piste:ref", "ref");
	if (out.number && out.number->size() > 6)
		out.number.reset();
	return out;
}

std::optional<KeptLine> recut_line(
		const tags_t &tags, const std::vector<ProcessedNode> &nodes, const XZBBox &clip)
{
	const bool is_closed = nodes.size() >= 4 && nodes.front().id == nodes.back().id;
	const auto parsed = spec(tags);
	if (nodes.size() < 2 || !parsed ||
			(is_closed &&
					(tag(tags, "area") == "yes" || parsed->kind == Kind::Playground)))
		return std::nullopt;

	constexpr std::string_view along_key = "arnis:piste_along";
	const auto encoded = tag(tags, along_key);
	const auto parse_along =
			[&]() -> std::optional<std::pair<double, std::vector<double>>> {
		if (encoded.empty())
			return std::nullopt;
		const auto separator = encoded.find('|');
		if (separator == std::string_view::npos)
			return std::nullopt;
		try {
			const double total = std::stod(std::string(encoded.substr(0, separator)));
			std::vector<double> places;
			std::size_t begin = separator + 1;
			while (begin <= encoded.size()) {
				const auto end = encoded.find(',', begin);
				std::size_t used = 0;
				const auto token = std::string(encoded.substr(
						begin, end == std::string_view::npos ? encoded.size() - begin
															 : end - begin));
				const double value = std::stod(token, &used);
				if (used != token.size() || !std::isfinite(value))
					return std::nullopt;
				places.push_back(value);
				if (end == std::string_view::npos)
					break;
				begin = end + 1;
			}
			if (!std::isfinite(total) || places.size() != nodes.size())
				return std::nullopt;
			return std::pair{total, std::move(places)};
		} catch (...) {
			return std::nullopt;
		}
	};
	const auto along = parse_along();
	const auto kept = clipping::clip_line_to_bbox(nodes, clip);
	if (along) {
		if (kept.empty())
			return KeptLine{kept, std::nullopt};
		std::vector<double> at(nodes.size(), 0.0);
		for (std::size_t i = 1; i < nodes.size(); ++i)
			at[i] = at[i - 1] + std::hypot(double(nodes[i].x) - nodes[i - 1].x,
										double(nodes[i].z) - nodes[i - 1].z);
		std::size_t from = 0;
		std::vector<double> kept_places;
		kept_places.reserve(kept.size());
		for (const auto &node : kept) {
			const double px = node.x, pz = node.z;
			double best_distance = std::numeric_limits<double>::max();
			std::size_t best_segment = from;
			double best_place = from < at.size() ? at[from] : 0.0;
			for (std::size_t i = from; i + 1 < nodes.size(); ++i) {
				const double ax = nodes[i].x, az = nodes[i].z;
				const double dx = double(nodes[i + 1].x) - ax;
				const double dz = double(nodes[i + 1].z) - az;
				const double len2 = std::max(1e-9, dx * dx + dz * dz);
				const double t =
						std::clamp(((px - ax) * dx + (pz - az) * dz) / len2, 0.0, 1.0);
				const double distance = std::hypot(px - ax - dx * t, pz - az - dz * t);
				if (distance < best_distance) {
					best_distance = distance;
					best_segment = i;
					best_place = along->second[i] +
								 (along->second[i + 1] - along->second[i]) * t;
				}
				if (distance <= 1.5)
					break;
			}
			from = best_segment;
			kept_places.push_back(best_place);
		}
		std::ostringstream value;
		value << std::fixed << std::setprecision(1) << along->first << '|';
		for (std::size_t i = 0; i < kept_places.size(); ++i) {
			if (i)
				value << ',';
			value << std::fixed << std::setprecision(1) << kept_places[i];
		}
		return KeptLine{kept, std::pair{std::string(along_key), value.str()}};
	}
	if (kept.empty())
		return KeptLine{kept, std::nullopt};
	const bool outside = std::any_of(nodes.begin(), nodes.end(),
			[&](const auto &node) { return !clip.contains(node.x, node.z); });
	if (!outside)
		return KeptLine{kept, std::nullopt};
	std::vector<double> at(nodes.size(), 0.0);
	for (std::size_t i = 1; i < nodes.size(); ++i)
		at[i] = at[i - 1] + std::hypot(double(nodes[i].x) - nodes[i - 1].x,
									double(nodes[i].z) - nodes[i - 1].z);
	std::size_t from = 0;
	std::vector<double> places;
	places.reserve(kept.size());
	for (const auto &node : kept) {
		const double px = node.x, pz = node.z;
		double best_distance = std::numeric_limits<double>::max();
		std::size_t best_segment = from;
		double best_place = at[from];
		for (std::size_t i = from; i + 1 < nodes.size(); ++i) {
			const double ax = nodes[i].x, az = nodes[i].z;
			const double dx = double(nodes[i + 1].x) - ax;
			const double dz = double(nodes[i + 1].z) - az;
			const double len2 = std::max(1e-9, dx * dx + dz * dz);
			const double t =
					std::clamp(((px - ax) * dx + (pz - az) * dz) / len2, 0.0, 1.0);
			const double distance = std::hypot(px - ax - dx * t, pz - az - dz * t);
			if (distance < best_distance) {
				best_distance = distance;
				best_segment = i;
				best_place = at[i] + std::sqrt(len2) * t;
			}
			if (distance <= 1.5)
				break;
		}
		from = best_segment;
		places.push_back(best_place);
	}
	std::ostringstream value;
	value << std::fixed << std::setprecision(1) << at.back() << '|';
	for (std::size_t i = 0; i < places.size(); ++i) {
		if (i)
			value << ',';
		value << std::fixed << std::setprecision(1) << places[i];
	}
	return KeptLine{kept, std::pair{std::string(along_key), value.str()}};
}

std::optional<std::pair<std::string, std::string>> clipped_along_tag(const tags_t &tags,
		const std::vector<ProcessedNode> &whole, const std::vector<ProcessedNode> &kept)
{
	const bool is_closed = whole.size() >= 4 && whole.front().id == whole.back().id;
	const auto parsed = spec(tags);
	if (whole.size() < 2 || kept.empty() || !parsed ||
			(is_closed &&
					(tag(tags, "area") == "yes" || parsed->kind == Kind::Playground)))
		return std::nullopt;

	constexpr std::string_view along_key = "arnis:piste_along";
	std::vector<double> places;
	double total = 0.0;
	const auto encoded = tag(tags, along_key);
	bool has_places = false;
	if (!encoded.empty()) {
		const auto separator = encoded.find('|');
		if (separator != std::string_view::npos) {
			try {
				total = std::stod(std::string(encoded.substr(0, separator)));
				std::size_t begin = separator + 1;
				while (begin <= encoded.size()) {
					const auto end = encoded.find(',', begin);
					std::size_t used = 0;
					const auto token = std::string(encoded.substr(
							begin, end == std::string_view::npos ? encoded.size() - begin
																 : end - begin));
					const double value = std::stod(token, &used);
					if (used != token.size() || !std::isfinite(value))
						throw std::invalid_argument("invalid piste position");
					places.push_back(value);
					if (end == std::string_view::npos)
						break;
					begin = end + 1;
				}
				has_places = std::isfinite(total) && places.size() == whole.size();
			} catch (...) {
				places.clear();
			}
		}
	}
	std::vector<double> at(whole.size(), 0.0);
	for (std::size_t i = 1; i < whole.size(); ++i)
		at[i] = at[i - 1] + std::hypot(double(whole[i].x) - whole[i - 1].x,
									double(whole[i].z) - whole[i - 1].z);
	if (!has_places) {
		places = at;
		total = at.back();
	}
	std::size_t from = 0;
	std::vector<double> clipped_places;
	clipped_places.reserve(kept.size());
	for (const auto &node : kept) {
		const double px = node.x, pz = node.z;
		double best_distance = std::numeric_limits<double>::max();
		std::size_t best_segment = from;
		double best_place = places[from];
		for (std::size_t i = from; i + 1 < whole.size(); ++i) {
			const double ax = whole[i].x, az = whole[i].z;
			const double dx = double(whole[i + 1].x) - ax;
			const double dz = double(whole[i + 1].z) - az;
			const double len2 = std::max(1e-9, dx * dx + dz * dz);
			const double t =
					std::clamp(((px - ax) * dx + (pz - az) * dz) / len2, 0.0, 1.0);
			const double distance = std::hypot(px - ax - dx * t, pz - az - dz * t);
			if (distance < best_distance) {
				best_distance = distance;
				best_segment = i;
				best_place = places[i] + (places[i + 1] - places[i]) * t;
			}
			if (distance <= 1.5)
				break;
		}
		from = best_segment;
		clipped_places.push_back(best_place);
	}
	std::ostringstream value;
	value << std::fixed << std::setprecision(1) << total << '|';
	for (std::size_t i = 0; i < clipped_places.size(); ++i) {
		if (i)
			value << ',';
		value << std::fixed << std::setprecision(1) << clipped_places[i];
	}
	return std::pair{std::string(along_key), value.str()};
}

double Spec::width() const
{
	if (width_m)
		return *width_m;
	if ((kind == Kind::Downhill || kind == Kind::Connection) && on_road)
		return 6.0;
	if (kind == Kind::Downhill && grooming == Grooming::Backcountry)
		return 14.0;
	if (kind == Kind::Downhill) {
		switch (difficulty) {
		case Difficulty::Novice:
			return 40.0;
		case Difficulty::Easy:
			return 32.0;
		case Difficulty::Intermediate:
		case Difficulty::Unknown:
			return 28.0;
		case Difficulty::Advanced:
			return 22.0;
		case Difficulty::Expert:
			return 18.0;
		case Difficulty::Freeride:
			return 14.0;
		}
	}
	if (kind == Kind::Nordic)
		return grooming == Grooming::Skating		  ? 5.0
			   : grooming == Grooming::ClassicSkating ? 8.0
			   : grooming == Grooming::Scooter		  ? 2.5
													  : 4.0;
	if (kind == Kind::Sled)
		return 3.5;
	return kind == Kind::Connection ? 8.0 : 20.0;
}
bool Spec::rough() const
{
	return kind == Kind::Downhill &&
		   (grooming == Grooming::Mogul || grooming == Grooming::Backcountry);
}
bool Spec::keeps_trees() const
{
	return grooming == Grooming::Backcountry || difficulty == Difficulty::Freeride;
}
double Spec::aisle_margin() const
{
	return kind == Kind::Downhill || kind == Kind::Playground ? 4.0 : 3.0;
}

namespace
{
bool alps_region(decals::SignRegion region)
{
	return region == decals::SignRegion::Germanic;
}
bool north_american_region(decals::SignRegion region)
{
	return region == decals::SignRegion::NorthAmerica ||
		   region == decals::SignRegion::Canada || region == decals::SignRegion::Oceania;
}
bool japan_region(decals::SignRegion region)
{
	return region == decals::SignRegion::Japan;
}

decals::PisteColour marker_colour(decals::PisteMark mark)
{
	if (mark.kind == decals::PisteMark::Kind::Plate)
		return mark.colour;
	switch (mark.symbol) {
	case decals::PisteSymbol::GreenCircle:
		return decals::PisteColour::Green;
	case decals::PisteSymbol::BlueSquare:
		return decals::PisteColour::Blue;
	case decals::PisteSymbol::OrangeOval:
		return decals::PisteColour::Orange;
	case decals::PisteSymbol::BlackDiamond:
	case decals::PisteSymbol::DoubleBlackDiamond:
		return decals::PisteColour::Black;
	}
	return decals::PisteColour::Black;
}

std::string clean_piste_text(const std::optional<std::string> &value)
{
	if (!value)
		return {};
	std::string result;
	bool pending_space = false;
	for (unsigned char c : *value) {
		if (std::isspace(c)) {
			pending_space = !result.empty();
			continue;
		}
		if (pending_space)
			result.push_back(' ');
		pending_space = false;
		result.push_back(static_cast<char>(c));
	}
	return result;
}
} // namespace

decals::PisteColour Spec::colour(decals::SignRegion region) const
{
	using Colour = decals::PisteColour;
	if (japan_region(region)) {
		if (difficulty == Difficulty::Novice || difficulty == Difficulty::Easy)
			return Colour::Green;
		if (difficulty == Difficulty::Intermediate || difficulty == Difficulty::Unknown)
			return Colour::Red;
		return Colour::Black;
	}
	if (kind == Kind::Downhill && grooming == Grooming::Backcountry)
		return alps_region(region) ? Colour::Orange : Colour::Yellow;
	switch (difficulty) {
	case Difficulty::Novice:
		return Colour::Green;
	case Difficulty::Easy:
		return Colour::Blue;
	case Difficulty::Intermediate:
		return Colour::Red;
	case Difficulty::Unknown:
		return kind == Kind::Downhill ? Colour::Red : Colour::Blue;
	case Difficulty::Advanced:
	case Difficulty::Expert:
		return Colour::Black;
	case Difficulty::Freeride:
		return Colour::Yellow;
	}
	return Colour::Blue;
}

decals::PisteMark Spec::mark(decals::SignRegion region) const
{
	using Mark = decals::PisteMark;
	using Symbol = decals::PisteSymbol;
	if (!north_american_region(region))
		return Mark::plate(colour(region));
	switch (difficulty) {
	case Difficulty::Novice:
	case Difficulty::Easy:
		return Mark::rating(Symbol::GreenCircle);
	case Difficulty::Intermediate:
	case Difficulty::Unknown:
		return Mark::rating(Symbol::BlueSquare);
	case Difficulty::Advanced:
		return Mark::rating(Symbol::BlackDiamond);
	case Difficulty::Expert:
		return Mark::rating(Symbol::DoubleBlackDiamond);
	case Difficulty::Freeride:
		return Mark::rating(Symbol::OrangeOval);
	}
	return Mark::rating(Symbol::BlueSquare);
}

std::optional<decals::DecalKey> Spec::board_key(decals::SignRegion region) const
{
	if (!name && !number)
		return std::nullopt;
	const auto n = clean_piste_text(number), label = clean_piste_text(name);
	if ((!n.empty() && !decals::font::supports(n)) ||
			(!label.empty() && !decals::font::supports(label)))
		return std::nullopt;
	return decals::PisteBoardKey{
			mark(region), n, label.substr(0, std::min<std::size_t>(label.size(), 48))};
}

std::optional<decals::DecalKey> Spec::marker_key(decals::SignRegion region) const
{
	if (kind != Kind::Downhill || !number || number->empty() ||
			!decals::font::supports(*number))
		return std::nullopt;
	return decals::PisteMarkerKey{marker_colour(mark(region)), *number};
}

std::optional<std::pair<decals::PisteColour, decals::PisteColour>> Spec::pole(
		decals::SignRegion region, bool right) const
{
	using Colour = decals::PisteColour;
	if (kind != Kind::Downhill && !(kind == Kind::Nordic && right))
		return std::nullopt;
	if (north_american_region(region))
		return std::pair{Colour::Orange, Colour::Orange};
	if (japan_region(region))
		return std::pair{Colour::Yellow, Colour::Black};
	const auto own = colour(region);
	return std::pair{own, right && kind == Kind::Downhill ? Colour::Orange : own};
}

double Spec::pole_spacing() const
{
	return kind == Kind::Nordic ? 60.0 : 32.0;
}

std::vector<decals::DecalKey> decal_keys(
		const ProcessedElement &element, decals::SignRegion region, bool winter)
{
	std::vector<decals::DecalKey> keys;
	if (!element.is_way())
		return keys;
	const auto &way = element.as_way();
	const auto parsed = spec(way.tags);
	if (!parsed || parsed->indoor || parsed->off_ground ||
			(parsed->car_road && !winter) || way.nodes.size() < 2)
		return keys;
	if (closed(way.nodes) &&
			(way.tags.get("area") == "yes" || parsed->kind == Kind::Playground))
		return keys;
	if (parsed->kind != Kind::Downhill && parsed->kind != Kind::Nordic &&
			parsed->kind != Kind::Sled)
		return keys;
	if (const auto key = parsed->board_key(region))
		keys.push_back(*key);
	if (const auto key = parsed->marker_key(region))
		keys.push_back(*key);
	return keys;
}

void PisteIndex::Cells::set(int x, int z)
{
	auto &tile = tiles[tile_key(floor_div64(x), floor_div64(z))];
	tile[static_cast<unsigned>(z) & 63u] |= std::uint64_t{1}
											<< (static_cast<unsigned>(x) & 63u);
}
void PisteIndex::Cells::clear(int x, int z)
{
	const auto it = tiles.find(tile_key(floor_div64(x), floor_div64(z)));
	if (it != tiles.end())
		it->second[static_cast<unsigned>(z) & 63u] &=
				~(std::uint64_t{1} << (static_cast<unsigned>(x) & 63u));
}
bool PisteIndex::Cells::contains(int x, int z) const
{
	const auto it = tiles.find(tile_key(floor_div64(x), floor_div64(z)));
	return it != tiles.end() && ((it->second[static_cast<unsigned>(z) & 63u] >>
										 (static_cast<unsigned>(x) & 63u)) &
										1u) != 0;
}

std::shared_ptr<const PisteIndex> PisteIndex::build(
		const std::vector<ProcessedElement> &elements, const XZBBox &bounds, double scale,
		decals::SignRegion region, bool winter, const CoordinateBitmap &carriageway,
		const CoordinateBitmap &footprints, const CoordinateBitmap &water,
		const std::function<int(int, int)> &height)
{
	using Point = std::pair<double, double>;
	struct Feature
	{
		Spec spec;
		std::vector<std::vector<Point>> lines;
		std::vector<std::vector<Point>> rings;
		bool cut_top{false};
		double along{0.0};
	};
	std::vector<Feature> features;
	for (const auto &element : elements) {
		if (element.is_way()) {
			const auto &way = element.as_way();
			auto parsed = spec(way.tags);
			if (!parsed || parsed->off_ground || (parsed->car_road && !winter) ||
					way.nodes.size() < 2)
				continue;
			auto pts = points(way.nodes);
			const bool area =
					closed(way.nodes) &&
					(way.tags.get("area") == "yes" || parsed->kind == Kind::Playground);
			const auto along_tag = tag(way.tags, "arnis:piste_along");
			const bool clipped = !along_tag.empty();
			double total = 0.0;
			std::vector<double> places;
			if (clipped) {
				const auto separator = along_tag.find('|');
				if (separator != std::string_view::npos) {
					try {
						total = std::stod(std::string(along_tag.substr(0, separator)));
						std::string values(along_tag.substr(separator + 1));
						std::size_t from = 0;
						while (from <= values.size()) {
							const auto comma = values.find(',', from);
							places.push_back(std::stod(values.substr(from,
									comma == std::string::npos ? comma : comma - from)));
							if (comma == std::string::npos)
								break;
							from = comma + 1;
						}
					} catch (...) {
						total = 0.0;
						places.clear();
					}
				}
			}
			if (area) {
				features.push_back({*parsed, {}, {std::move(pts)}, false});
			} else {
				std::vector<std::pair<std::size_t, std::size_t>> ranges;
				if (places.size() == pts.size()) {
					std::size_t begin = 0;
					for (std::size_t i = 1; i < pts.size(); ++i) {
						const double step = std::hypot(pts[i].first - pts[i - 1].first,
								pts[i].second - pts[i - 1].second);
						if (places[i] - places[i - 1] > step * 1.05 + 2.0) {
							ranges.emplace_back(begin, i - 1);
							begin = i;
						}
					}
					ranges.emplace_back(begin, pts.size() - 1);
				} else {
					places.clear();
					total = 0.0;
					ranges.emplace_back(0, pts.size() - 1);
				}
				for (const auto &[begin, end] : ranges) {
					if (end <= begin)
						continue;
					std::vector<Point> part(pts.begin() + begin, pts.begin() + end + 1);
					double along = places.empty() ? 0.0 : places[begin];
					bool part_cut = clipped;
					if (parsed->kind == Kind::Downhill) {
						const auto [sx, sz] =
								round_xz(part.front().first, part.front().second);
						const auto [ex, ez] =
								round_xz(part.back().first, part.back().second);
						const double length = std::accumulate(part.begin() + 1,
								part.end(), 0.0,
								[previous = part.front()](
										double sum, const Point &p) mutable {
									const double next =
											sum + std::hypot(p.first - previous.first,
														  p.second - previous.second);
									previous = p;
									return next;
								});
						const bool turn =
								height(ex, ez) > height(sx, sz) + 2 &&
								(!clipped || height(ex, ez) - height(sx, sz) >
													 std::max(0.05 * length, 8.0));
						if (turn) {
							std::reverse(part.begin(), part.end());
							if (!places.empty())
								along = total - places[end];
							else
								along = 0.0;
						} else if (clipped && height(ex, ez) > height(sx, sz) + 2) {
							part_cut = true;
						}
					}
					features.push_back({*parsed, {std::move(part)}, {}, part_cut, along});
				}
			}
		} else if (element.is_relation()) {
			const auto &relation = element.as_relation();
			auto parsed = spec(relation.tags);
			if (!parsed || parsed->off_ground)
				continue;
			std::vector<std::vector<Point>> rings;
			for (const auto &member : relation.members)
				if (member.way &&
						(member.role == ProcessedMemberRole::Outer ||
								member.role == ProcessedMemberRole::Inner) &&
						closed(member.way->nodes))
					rings.push_back(points(member.way->nodes));
			if (!rings.empty())
				features.push_back({*parsed, {}, std::move(rings), false});
		}
	}
	if (features.empty())
		return std::make_shared<const PisteIndex>();
	auto result = std::make_shared<PisteIndex>();
	result->surface_ = std::make_shared<Cells>();
	result->groove_ = std::make_shared<Cells>();
	result->rough_ = std::make_shared<Cells>();
	result->aisle_ = std::make_shared<Cells>();
	Cells areas_mask;
	const auto in_bounds = [&](int x, int z) { return bounds.contains(x, z); };
	std::vector<const Feature *> areas, lines;
	for (const auto &feature : features)
		(feature.rings.empty() ? lines : areas).push_back(&feature);
	const auto rough_first = [](const Feature *a, const Feature *b) {
		return a->spec.rough() > b->spec.rough();
	};
	std::stable_sort(areas.begin(), areas.end(), rough_first);
	std::stable_sort(lines.begin(), lines.end(), rough_first);
	for (const auto *feature_ptr : areas) {
		const auto &feature = *feature_ptr;
		const auto &s = feature.spec;
		const auto blocked = [&](int x, int z) {
			return water.contains(x, z) || footprints.contains(x, z) ||
				   (carriageway.contains(x, z) && !(winter && s.car_road));
		};
		if (!feature.rings.empty()) {
			fill_rings(feature.rings, [&](int x, int z) {
				if (!in_bounds(x, z))
					return;
				if (s.indoor) {
					if (footprints.contains(x, z))
						result->indoor_.emplace_back(x, z);
					return;
				}
				areas_mask.set(x, z);
				if (!blocked(x, z)) {
					result->surface_->set(x, z);
					if (s.rough())
						result->rough_->set(x, z);
					else
						result->rough_->clear(x, z);
				}
			});
			for (const auto &ring : feature.rings)
				for (std::size_t i = 1; i < ring.size(); ++i)
					for_band(ring[i - 1].first, ring[i - 1].second, ring[i].first,
							ring[i].second, 0.75,
							[&](int x, int z, double, double, double) {
								if (!in_bounds(x, z))
									return;
								if (s.indoor) {
									if (footprints.contains(x, z))
										result->indoor_.emplace_back(x, z);
									return;
								}
								areas_mask.set(x, z);
								if (!blocked(x, z)) {
									result->surface_->set(x, z);
									if (s.rough())
										result->rough_->set(x, z);
									else
										result->rough_->clear(x, z);
								}
							});
			if (s.keeps_trees() || s.indoor)
				continue;
			for (const auto &ring : feature.rings)
				for (std::size_t i = 1; i < ring.size(); ++i)
					for_band(ring[i - 1].first, ring[i - 1].second, ring[i].first,
							ring[i].second, s.aisle_margin() * 1.4 * scale,
							[&](int x, int z, double distance, double, double) {
								if (in_bounds(x, z) &&
										distance <=
												s.aisle_margin() * scale *
														(0.6 + 0.8 * ground_generation::patch_noise(
																			 x, z, 7,
																			 SALT_EDGE)))
									result->aisle_->set(x, z);
							});
			continue;
		}
	}
	for (const auto *feature_ptr : lines) {
		const auto &feature = *feature_ptr;
		const auto &s = feature.spec;
		const double half = s.width() * scale * 0.5;
		const double reach = std::max(half * 1.08 + s.aisle_margin() * 1.4 * scale, 1.0);
		const auto blocked = [&](int x, int z) {
			return water.contains(x, z) || footprints.contains(x, z) ||
				   (carriageway.contains(x, z) && !(winter && s.car_road));
		};
		if (feature.lines.empty())
			continue;
		const double core = std::min(half, std::max(1.0, 1.5 * scale));
		for (const auto &line : feature.lines)
			for (std::size_t i = 1; i < line.size(); ++i) {
				const auto [ax, az] = line[i - 1];
				const auto [bx, bz] = line[i];
				for_band(ax, az, bx, bz, reach,
						[&](int x, int z, double distance, double qx, double qz) {
							if (!in_bounds(x, z))
								return;
							if (s.indoor) {
								if (distance <= half && footprints.contains(x, z))
									result->indoor_.emplace_back(x, z);
								return;
							}
							const auto [cx, cz] = round_xz(qx, qz);
							const double own =
									areas_mask.contains(cx, cz)
											? core
											: std::max(core,
													  half * (0.92 + 0.16 * ground_generation::patch_noise(
																					x, z,
																					24,
																					SALT_WIDTH)));
							const double margin =
									std::max(1.0, s.aisle_margin() * scale) *
									(0.6 + 0.8 * ground_generation::patch_noise(
														 x, z, 7, SALT_EDGE));
							if (!s.keeps_trees() && distance <= own + margin)
								result->aisle_->set(x, z);
							if (distance > own || blocked(x, z))
								return;
							result->surface_->set(x, z);
							if (s.rough())
								result->rough_->set(x, z);
							else
								result->rough_->clear(x, z);
							(void)qx;
							(void)qz;
						});
			}
	}
	std::sort(result->indoor_.begin(), result->indoor_.end());
	result->indoor_.erase(std::unique(result->indoor_.begin(), result->indoor_.end()),
			result->indoor_.end());
	if (scale >= 0.75) {
		for (const auto &feature : features) {
			const auto &s = feature.spec;
			const bool classic =
					s.grooming == Grooming::Classic && s.kind == Kind::Nordic;
			const bool classic_skating = s.grooming == Grooming::ClassicSkating;
			if ((!classic && !classic_skating) || s.indoor || s.width() * scale < 3.0)
				continue;
			for (const auto &line : feature.lines) {
				for (std::size_t i = 1; i < line.size(); ++i) {
					const auto [ax, az] = line[i - 1];
					const auto [bx, bz] = line[i];
					const double dx = bx - ax, dz = bz - az, len = std::hypot(dx, dz);
					const int steps = std::max(1, static_cast<int>(std::ceil(len * 2.0)));
					const double nx = -dz / std::max(1e-9, len),
								 nz = dx / std::max(1e-9, len);
					const std::array<double, 2> offsets =
							classic ? std::array<double, 2>{-1.0, 1.0}
									: std::array<double, 2>{1.0, 3.0};
					for (int k = 0; k <= steps; ++k) {
						const double t = double(k) / steps;
						for (double offset : offsets) {
							const auto [x, z] =
									round_xz(ax + dx * t + nx * offset * scale,
											az + dz * t + nz * offset * scale);
							if (result->surface_->contains(x, z))
								result->groove_->set(x, z);
						}
					}
				}
			}
		}
	}
	// Plan roadside poles and top boards once with the complete piste index. The editor
	// later writes only placements owned by its chunk, preventing per-chunk duplication.
	const auto edge_cell = [&](Point p, Point dir,
								   double reach) -> std::optional<std::pair<int, int>> {
		const auto start = round_xz(p.first, p.second);
		if (!result->surface_->contains(start.first, start.second))
			return std::nullopt;
		auto last = start;
		int outside = 0;
		for (double k = 0.5; k <= reach; k += 0.5) {
			const auto cell =
					round_xz(p.first + dir.first * k, p.second + dir.second * k);
			if (!bounds.contains(cell.first, cell.second))
				return std::nullopt;
			if (result->surface_->contains(cell.first, cell.second)) {
				last = cell;
				outside = 0;
			} else if (++outside >= 3) {
				return last;
			}
		}
		return std::nullopt;
	};
	const double min_gap = std::max(6.0 * scale, 3.0);
	const int gap_cell = std::max(1, static_cast<int>(std::ceil(min_gap)));
	std::map<std::pair<int, int>, std::vector<std::pair<int, int>>> taken;
	for (const auto &feature : features) {
		const auto &s = feature.spec;
		if (s.indoor || feature.lines.empty())
			continue;
		const double half = s.width() * scale * 0.5;
		const double spacing = std::max(s.pole_spacing() * scale, 8.0);
		const double reach = std::max(half * 1.5 + 6.0, 70.0 * scale);
		for (const auto &[right, offset] :
				{std::pair{true, spacing * 0.25}, std::pair{false, spacing * 0.75}}) {
			const auto pane_colours = s.pole(region, right);
			if (!pane_colours)
				continue;
			double phase = std::fmod(offset - feature.along, spacing);
			if (phase < 0.0)
				phase += spacing;
			const auto route = feature.lines.front();
			auto samples = stations(route, spacing, phase);
			for (std::size_t sample_i = 0; sample_i < samples.size(); ++sample_i) {
				const auto &[p, tangent] = samples[sample_i];
				const auto side = right ? Point{-tangent.second, tangent.first}
										: Point{tangent.second, -tangent.first};
				const auto cell = edge_cell(p, side, reach);
				if (!cell || water.contains(cell->first, cell->second))
					continue;
				const auto gap_bucket = [gap_cell](int value) {
					const int q = value / gap_cell;
					return value % gap_cell < 0 ? q - 1 : q;
				};
				const auto bucket =
						std::pair{gap_bucket(cell->first), gap_bucket(cell->second)};
				bool near_ = false;
				for (int dx = -1; dx <= 1 && !near_; ++dx)
					for (int dz = -1; dz <= 1 && !near_; ++dz) {
						const auto it =
								taken.find({bucket.first + dx, bucket.second + dz});
						if (it == taken.end())
							continue;
						for (const auto &[ox, oz] : it->second)
							if (std::hypot(double(ox - cell->first),
										double(oz - cell->second)) < min_gap) {
								near_ = true;
								break;
							}
					}
				if (near_)
					continue;
				taken[bucket].push_back(*cell);
				const auto run_index =
						static_cast<std::int64_t>(std::llround(
								(feature.along + phase - offset) / spacing)) +
						static_cast<std::int64_t>(sample_i);
				const bool marker =
						right && s.kind == Kind::Downhill && run_index % 3 == 1;
				const auto mark = s.mark(region);
				const auto marker_colour_value = mark_colour(mark);
				std::optional<Marker> marker_data;
				if (marker)
					marker_data = Marker{piste_concrete(marker_colour_value),
							uphill_facing(tangent), s.marker_key(region)};
				result->poles_.push_back(Pole{cell->first, cell->second,
						piste_pane(marker ? marker_colour_value : pane_colours->first),
						piste_pane(pane_colours->second), std::move(marker_data)});
			}
		}
	}
	using BoardGroup = std::tuple<Kind, std::string, std::string>;
	std::map<BoardGroup, std::vector<const Feature *>> board_groups;
	for (const auto &feature : features) {
		const auto &s = feature.spec;
		if (feature.lines.empty() || s.indoor ||
				(s.kind != Kind::Downhill && s.kind != Kind::Nordic &&
						s.kind != Kind::Sled) ||
				(!s.name && !s.number))
			continue;
		board_groups[{s.kind, s.name.value_or(""), s.number.value_or("")}].push_back(
				&feature);
	}
	for (const auto &[group, parts] : board_groups) {
		(void)group;
		const Feature *top = nullptr;
		int top_y = std::numeric_limits<int>::min();
		for (const auto *candidate : parts) {
			if (candidate->cut_top)
				continue;
			const auto &line = candidate->lines.front();
			if (line.size() < 2)
				continue;
			const auto start = line.front();
			bool joins_another_end = false;
			for (const auto *other : parts) {
				if (other == candidate || other->lines.empty() ||
						other->lines.front().empty())
					continue;
				const auto end = other->lines.front().back();
				if (std::hypot(end.first - start.first, end.second - start.second) <
						3.0) {
					joins_another_end = true;
					break;
				}
			}
			if (joins_another_end)
				continue;
			const auto [sx, sz] = round_xz(start.first, start.second);
			const int y = height(sx, sz);
			if (!top || y > top_y) {
				top = candidate;
				top_y = y;
			}
		}
		if (!top) {
			for (const auto *candidate : parts) {
				if (candidate->cut_top || candidate->lines.empty() ||
						candidate->lines.front().empty())
					continue;
				const auto [sx, sz] = round_xz(candidate->lines.front().front().first,
						candidate->lines.front().front().second);
				const int y = height(sx, sz);
				if (!top || y > top_y) {
					top = candidate;
					top_y = y;
				}
			}
		}
		if (!top)
			continue;
		const auto &line = top->lines.front();
		const double step = std::max(scale, 1.0);
		const auto samples = stations(line, 2.0 * step, 3.0 * step);
		std::optional<std::pair<Point, Point>> start;
		for (std::size_t i = 0; i < std::min<std::size_t>(samples.size(), 30); ++i) {
			const auto &[p, tangent] = samples[i];
			const auto [x, z] = round_xz(p.first, p.second);
			if (result->surface_->contains(x, z)) {
				start = samples[i];
				break;
			}
		}
		if (!start)
			continue;
		const auto &[p, tangent] = *start;
		const auto facing = uphill_facing(tangent);
		const auto [rx, rz] = board_right(facing);
		const auto free = [&](int x, int z) {
			return !result->surface_->contains(x, z) && !water.contains(x, z) &&
				   !carriageway.contains(x, z) && !footprints.contains(x, z);
		};
		std::vector<std::pair<Point, std::pair<int, int>>> edges;
		for (const Point side : {Point{-tangent.second, tangent.first},
					 Point{tangent.second, -tangent.first}})
			if (const auto edge = edge_cell(p, side,
						std::max(top->spec.width() * scale * 0.75 + 6.0, 70.0 * scale)))
				edges.push_back({side, *edge});
		std::optional<std::pair<int, int>> board_pos;
		for (const auto &[side, edge] : edges) {
			for (int k = 2; k <= 4 && !board_pos; ++k) {
				const double off = k * std::max(scale, 1.0);
				const auto c = round_xz(
						edge.first + side.first * off, edge.second + side.second * off);
				if (free(c.first, c.second) && free(c.first + rx, c.second + rz))
					board_pos = c;
			}
			if (board_pos)
				break;
		}
		if (!board_pos) {
			for (const auto &[side, edge] : edges) {
				(void)side;
				if (!carriageway.contains(edge.first, edge.second) &&
						!footprints.contains(edge.first, edge.second) &&
						!carriageway.contains(edge.first + rx, edge.second + rz) &&
						!footprints.contains(edge.first + rx, edge.second + rz)) {
					board_pos = edge;
					break;
				}
			}
		}
		if (!board_pos)
			continue;
		const auto mark = top->spec.mark(region);
		result->boards_.push_back(Board{board_pos->first, board_pos->second, facing,
				piste_concrete(mark_colour(mark)), top->spec.board_key(region)});
	}
	if (result->surface_->empty())
		result->surface_.reset();
	if (result->groove_->empty())
		result->groove_.reset();
	if (result->rough_->empty())
		result->rough_.reset();
	if (result->aisle_->empty())
		result->aisle_.reset();
	return result;
}

bool PisteIndex::empty() const
{
	return !surface_ && !aisle_ && indoor_.empty() && poles_.empty() && boards_.empty();
}
bool PisteIndex::in_aisle(int x, int z) const
{
	return aisle_ && aisle_->contains(x, z);
}
std::optional<Ground> PisteIndex::ground(int x, int z) const
{
	if (!surface_ || !surface_->contains(x, z))
		return std::nullopt;
	if (groove_ && groove_->contains(x, z))
		return Ground::Groove;
	return rough_ && rough_->contains(x, z) ? Ground::Rough : Ground::Groomed;
}

void PisteIndex::place(WorldEditor &editor) const
{
	static const auto loose = ground_decoration::loose_plant_blocks();
	for (const auto &board : boards_) {
		const auto [rx, rz] = board_right(board.facing);
		const std::array<std::pair<int, int>, 2> columns{
				{{board.x, board.z}, {board.x + rx, board.z + rz}}};
		if (!editor.owns(board.x, board.z) ||
				std::any_of(columns.begin(), columns.end(), [&](const auto &p) {
					return !editor.in_bounds(p.first, p.second);
				}))
			continue;
		std::array<int, 2> ground{};
		for (std::size_t i = 0; i < columns.size(); ++i)
			ground[i] = editor.get_ground_level(columns[i].first, columns[i].second);
		const int plate_y = std::max(ground[0], ground[1]) + 3;
		bool clear = true;
		for (std::size_t i = 0; i < columns.size() && clear; ++i) {
			const auto [x, z] = columns[i];
			const auto floor = editor.get_block_absolute(x, ground[i], z);
			if (floor && *floor == WATER) {
				clear = false;
				break;
			}
			for (int y = ground[i] + 1; y <= plate_y; ++y) {
				const auto block = editor.get_block_absolute(x, y, z);
				if (block && *block != AIR &&
						std::find(loose.begin(), loose.end(), *block) == loose.end()) {
					clear = false;
					break;
				}
			}
		}
		if (!clear)
			continue;
		for (std::size_t i = 0; i < columns.size(); ++i) {
			const auto [x, z] = columns[i];
			for (int y = ground[i] + 1; y < plate_y; ++y)
				editor.set_block_absolute(SPRUCE_FENCE, x, y, z, loose, std::nullopt);
			editor.set_block_absolute(board.colour, x, plate_y, z, loose, std::nullopt);
		}
		if (board.key && editor.signage_context &&
				editor.place_decal_panel(
						board.x, plate_y, board.z, board.facing, *board.key, false, true))
			editor.signage_context->note("ski run boards", board.x, plate_y, board.z);
	}
	for (const auto &pole : poles_) {
		if (!editor.owns(pole.x, pole.z) || !editor.in_bounds(pole.x, pole.z))
			continue;
		const int y = editor.get_ground_level(pole.x, pole.z);
		const auto floor = editor.get_block_absolute(pole.x, y, pole.z);
		if (editor.is_lc_water(pole.x, pole.z) || (floor && *floor == WATER))
			continue;
		bool occupied = false;
		for (int dy = 1; dy <= 2; ++dy) {
			const auto block = editor.get_block_absolute(pole.x, y + dy, pole.z);
			if (block && *block != AIR &&
					std::find(loose.begin(), loose.end(), *block) == loose.end())
				occupied = true;
		}
		if (occupied)
			continue;
		editor.set_block_absolute(pole.lower, pole.x, y + 1, pole.z, loose, std::nullopt);
		if (pole.marker) {
			editor.set_block_absolute(
					pole.marker->plate, pole.x, y + 2, pole.z, loose, std::nullopt);
			if (pole.marker->key && editor.signage_context &&
					editor.place_decal_panel(pole.x, y + 2, pole.z, pole.marker->facing,
							*pole.marker->key, false, true))
				editor.signage_context->note("run markers", pole.x, y + 2, pole.z);
		} else {
			editor.set_block_absolute(
					pole.upper, pole.x, y + 2, pole.z, loose, std::nullopt);
		}
	}
	for (const auto &[x, z] : indoor_) {
		if (!editor.owns(x, z))
			continue;
		const int ground = editor.get_ground_level(x, z);
		for (int y = ground; y < ground + 24; ++y) {
			const auto here = editor.get_block_absolute(x, y, z);
			if (here && *here != AIR)
				continue;
			const auto floor = editor.get_block_absolute(x, y - 1, z);
			if (floor && *floor != AIR &&
					std::find(loose.begin(), loose.end(), *floor) == loose.end())
				editor.set_block_with_properties_absolute(
						snow_layer_with_depth(2), x, y, z, std::nullopt, std::nullopt);
			break;
		}
	}
}

void lay_snow(WorldEditor &editor, int x, int ground_y, int z, std::optional<double> rise,
		Ground kind)
{
	static const std::vector<Block> keep{WATER, BEDROCK};
	editor.set_block_absolute(SNOW_BLOCK, x, ground_y, z, std::nullopt, keep);
	if (editor.get_block_absolute(x, ground_y, z) != std::optional<Block>(SNOW_BLOCK))
		return;
	for (int dy : {2, 1})
		editor.set_block_absolute(AIR, x, ground_y + dy, z,
				ground_decoration::loose_plant_blocks(), std::nullopt);
	const int smooth =
			rise ? std::clamp(static_cast<int>(std::llround(*rise * 8.0)), 0, 7) : 0;
	int eighths = smooth;
	if (kind == Ground::Groove)
		eighths -= 3;
	else if (kind == Ground::Rough)
		eighths += static_cast<int>(std::llround(
				(ground_generation::patch_noise(x, z, 3, 0x5157E003u) - 0.5) * 7.0));
	eighths = std::clamp(eighths, -7, 7);
	if (eighths > 0) {
		editor.set_block_with_properties_absolute(snow_layer_with_depth(eighths), x,
				ground_y + 1, z, std::nullopt, std::nullopt);
	} else if (eighths < 0) {
		editor.set_block_with_properties_absolute(snow_layer_with_depth(8 + eighths), x,
				ground_y, z, std::vector<Block>{SNOW_BLOCK}, std::nullopt);
	}
}

} // namespace arnis::element_processing::pistes
