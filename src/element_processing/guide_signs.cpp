#include "guide_signs.h"

#include "../block_definitions.h"
#include "../decals/font.h"
#include "../unicode_text.h"
#include "bridges.h"
#include "highways.h"
#include "signage.h"
#include "world_editor.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <cmath>
#include <iterator>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <unordered_set>

namespace arnis::signage
{
namespace
{
using Point = std::pair<int, int>;

bool main_road(std::string_view highway)
{
	return highway == "motorway" || highway == "trunk";
}

bool link_road(std::string_view highway)
{
	return highway == "motorway_link" || highway == "trunk_link";
}

bool diagonal_heading(const std::pair<double, double> &direction)
{
	const double x = std::abs(direction.first), z = std::abs(direction.second);
	return std::min(x, z) > std::max(x, z) * 0.41421356237309503;
}

std::string value(const tags_t &tags, std::string_view key)
{
	return tags.get(std::string(key));
}

bool way_carries_signs(const ProcessedWay &way)
{
	for (const auto key : {"tunnel", "covered"}) {
		const auto tagged = value(way.tags, key);
		if (!tagged.empty() && tagged != "no")
			return false;
	}
	if (value(way.tags, "location") == "underground")
		return false;
	const auto layer = value(way.tags, "layer");
	int parsed = 0;
	const auto [end, error] =
			std::from_chars(layer.data(), layer.data() + layer.size(), parsed);
	return error != std::errc{} || end != layer.data() + layer.size() || parsed >= 0;
}

std::optional<std::string> legend(std::string_view raw, std::size_t max_chars)
{
	std::string text;
	text.reserve(raw.size());
	bool pending_space = false;
	for (std::size_t offset = 0; offset < raw.size();) {
		const auto [codepoint, length] = unicode_text::codepoint_at(raw, offset);
		if (unicode_text::is_whitespace(codepoint)) {
			pending_space = !text.empty();
			offset += length;
			continue;
		}
		if (pending_space)
			text.push_back(' ');
		pending_space = false;
		text.append(raw.substr(offset, length));
		offset += length;
	}
	std::size_t chars = 0;
	for (std::size_t offset = 0; offset < text.size(); ++chars)
		offset += unicode_text::codepoint_at(text, offset).second;
	if (text.empty() || chars > max_chars || !decals::font::supports(text))
		return std::nullopt;
	return text;
}

std::vector<std::string> split_values(std::string_view raw, std::size_t limit)
{
	std::vector<std::string> result;
	std::size_t start = 0;
	while (start <= raw.size() && result.size() < limit) {
		const auto end = raw.find(';', start);
		const auto part = raw.substr(
				start, end == std::string_view::npos ? raw.size() - start : end - start);
		if (const auto text = legend(part, 32);
				text && std::find(result.begin(), result.end(), *text) == result.end())
			result.push_back(*text);
		if (end == std::string_view::npos)
			break;
		start = end + 1;
	}
	return result;
}

std::vector<std::string> tag_list(
		const tags_t &tags, std::string_view key, std::size_t limit = 3)
{
	for (const auto suffix : {"", ":en", ":lang:en", ":latn"}) {
		const auto raw = value(tags, std::string(key) + suffix);
		if (raw.empty())
			continue;
		std::size_t components = 0;
		std::size_t start = 0;
		while (start <= raw.size()) {
			const auto end = raw.find(';', start);
			if (raw.substr(start,
						   end == std::string::npos ? raw.size() - start : end - start)
							.find_first_not_of(" \t\r\n") != std::string::npos)
				++components;
			if (end == std::string::npos)
				break;
			start = end + 1;
		}
		auto parts = split_values(raw, components + 1);
		if (!parts.empty() && parts.size() == components) {
			if (parts.size() > limit)
				parts.resize(limit);
			return parts;
		}
	}
	return {};
}

std::optional<decals::GuideTint> tint_named(std::string_view name)
{
	while (!name.empty() && std::isspace(static_cast<unsigned char>(name.front())))
		name.remove_prefix(1);
	while (!name.empty() && std::isspace(static_cast<unsigned char>(name.back())))
		name.remove_suffix(1);
	std::string normalized(name);
	std::transform(normalized.begin(), normalized.end(), normalized.begin(),
			[](unsigned char c) { return static_cast<char>(std::tolower(c)); });
	if (normalized == "white")
		return decals::GuideTint::White;
	if (normalized == "blue")
		return decals::GuideTint::Blue;
	if (normalized == "green")
		return decals::GuideTint::Green;
	if (normalized == "yellow")
		return decals::GuideTint::Yellow;
	if (normalized == "orange")
		return decals::GuideTint::Orange;
	if (normalized == "red")
		return decals::GuideTint::Red;
	if (normalized == "brown")
		return decals::GuideTint::Brown;
	if (normalized == "black")
		return decals::GuideTint::Black;
	return std::nullopt;
}

struct CountryStyle
{
	std::string country;
	decals::GuideLayout layout = decals::GuideLayout::Europe;
	decals::GuideTint motorway = decals::GuideTint::Green;
	decals::GuideTint trunk = decals::GuideTint::Green;
	bool drives_on_left = false;
};

CountryStyle country_style(std::string_view country, decals::SignRegion region)
{
	CountryStyle out;
	out.country = std::string(country);
	out.drives_on_left = decals::drives_on_left(region);
	if (country.empty())
		out.layout = decals::GuideLayout::NorthAmerica;
	else if (country == "US" || country == "CA" || country == "MX" || country == "PR")
		out.layout = decals::GuideLayout::NorthAmerica;
	else if (country == "GB" || country == "IE")
		out.layout = decals::GuideLayout::Britain;
	static constexpr std::string_view left_hand_countries[]{"GB", "IE", "JP", "AU", "NZ",
			"IN", "PK", "BD", "LK", "NP", "TH", "MY", "SG", "ID", "ZA", "KE", "TZ", "UG",
			"ZM", "ZW", "MZ", "BW", "NA", "MW", "CY", "MT", "HK", "MO", "BN", "JM", "TT",
			"BS", "GY", "SR", "FJ", "PG", "TL", "SZ", "LS", "BT", "FK", "SB", "MU", "BB",
			"MV", "SC", "WS", "TO", "KI", "LC", "VC", "GD", "AG", "DM", "KN"};
	if (!country.empty())
		out.drives_on_left =
				std::find(std::begin(left_hand_countries), std::end(left_hand_countries),
						country) != std::end(left_hand_countries);
	static constexpr std::string_view green_motorways[]{"IT", "CH", "LI", "SM", "CZ",
			"SK", "SI", "HR", "RS", "BA", "ME", "MK", "AL", "XK", "GR", "BG", "RO", "MD",
			"TR", "RU", "UA", "LT", "DK", "FI", "CY"};
	static constexpr std::string_view blue_motorways[]{"DE", "AT", "FR", "NL", "BE", "LU",
			"ES", "PT", "GB", "IE", "PL", "SE", "NO", "HU", "EE", "LV", "BY", "IS", "AD",
			"MC", "MT"};
	if (std::find(std::begin(blue_motorways), std::end(blue_motorways), country) !=
			std::end(blue_motorways))
		out.motorway = decals::GuideTint::Blue;
	else if (std::find(std::begin(green_motorways), std::end(green_motorways), country) !=
			 std::end(green_motorways))
		out.motorway = decals::GuideTint::Green;
	if (std::find(std::begin(blue_motorways), std::end(blue_motorways), country) !=
					std::end(blue_motorways) ||
			std::find(std::begin(green_motorways), std::end(green_motorways), country) !=
					std::end(green_motorways))
		out.trunk = decals::GuideTint::Blue;
	if (country == "DE") {
		out.motorway = decals::GuideTint::Blue;
		out.trunk = decals::GuideTint::Yellow;
	} else if (country == "GB" || country == "IE" || country == "FR" || country == "PL") {
		out.motorway = decals::GuideTint::Blue;
		out.trunk = decals::GuideTint::Green;
	} else if (country == "ES" || country == "PT") {
		out.motorway = decals::GuideTint::Blue;
		out.trunk = decals::GuideTint::White;
	} else if (country == "JP" || country == "CN" || country == "KR" || country == "TW") {
		out.trunk = decals::GuideTint::Blue;
	}
	return out;
}

std::pair<std::string, std::optional<std::string>> route_direction(std::string raw)
{
	const auto split = raw.find_last_of(" \t");
	if (split == std::string::npos)
		return {std::move(raw), std::nullopt};
	auto token = raw.substr(split + 1);
	std::transform(token.begin(), token.end(), token.begin(),
			[](unsigned char c) { return static_cast<char>(std::tolower(c)); });
	std::string direction;
	if (token == "n" || token == "nb" || token == "north")
		direction = "NORTH";
	else if (token == "s" || token == "sb" || token == "south")
		direction = "SOUTH";
	else if (token == "e" || token == "eb" || token == "east")
		direction = "EAST";
	else if (token == "w" || token == "wb" || token == "west")
		direction = "WEST";
	if (direction.empty())
		return {std::move(raw), std::nullopt};
	const auto head = raw.substr(0, split);
	if (std::none_of(head.begin(), head.end(),
				[](unsigned char c) { return std::isdigit(c); }))
		return {std::move(raw), std::nullopt};
	return {head, direction};
}

std::optional<decals::GuideRoute> route_mark(std::string raw, const CountryStyle &style)
{
	auto [text, direction] = route_direction(std::move(raw));
	if (text.empty() || text.size() > 9 || !decals::font::supports(text))
		return std::nullopt;
	std::string compact;
	for (unsigned char c : text)
		if (!std::isspace(c))
			compact.push_back(static_cast<char>(std::toupper(c)));
	std::size_t prefix_end = 0;
	while (prefix_end < compact.size() &&
			std::isalpha(static_cast<unsigned char>(compact[prefix_end])))
		++prefix_end;
	const auto prefix = compact.substr(0, prefix_end);
	auto number = compact.substr(prefix_end);
	while (!number.empty() && (number.front() == '-' || number.front() == '.'))
		number.erase(number.begin());
	decals::GuideMark mark;
	mark.text = text;
	auto plate = [&](decals::GuideTint bg, decals::GuideTint fg) {
		mark.shape = decals::GuideMark::Shape::Plate;
		mark.background = bg;
		mark.foreground = fg;
	};
	const auto &c = style.country;
	if (prefix == "E" && !number.empty() && c != "US" && c != "CA" && c != "MX" &&
			c != "JP") {
		plate(decals::GuideTint::Green, decals::GuideTint::White);
	} else if (c == "US" || c == "PR") {
		if (prefix == "I" && !number.empty()) {
			mark.shape = decals::GuideMark::Shape::Interstate;
			mark.text = number;
		} else if (prefix == "US" && !number.empty()) {
			mark.shape = decals::GuideMark::Shape::UsRoute;
			mark.text = number;
		} else if (!number.empty()) {
			mark.shape = decals::GuideMark::Shape::Oval;
			mark.text = number;
		} else
			return std::nullopt;
	} else if (c == "CA" || c == "MX") {
		if (number.empty())
			return std::nullopt;
		mark.shape = decals::GuideMark::Shape::Oval;
		mark.text = number;
	} else if (c == "GB" || c == "IE") {
		if (prefix == "M")
			plate(decals::GuideTint::Blue, decals::GuideTint::White);
		else if (prefix == "A" || prefix == "N")
			plate(decals::GuideTint::Green, decals::GuideTint::Yellow);
		else
			plate(decals::GuideTint::White, decals::GuideTint::Black);
	} else if (c == "DE" || c == "AT" || c == "LU") {
		if (prefix == "A" || prefix == "S")
			plate(decals::GuideTint::Blue, decals::GuideTint::White);
		else if (prefix == "B" && c == "DE")
			plate(decals::GuideTint::Yellow, decals::GuideTint::Black);
		else
			return std::nullopt;
	} else if (c == "CH" || c == "LI") {
		plate(prefix == "A" || prefix == "N" ? decals::GuideTint::Red
											 : decals::GuideTint::Blue,
				decals::GuideTint::White);
	} else if (c == "FR") {
		if (prefix == "A" || prefix == "N" || prefix == "RN")
			plate(decals::GuideTint::Red, decals::GuideTint::White);
		else if (prefix == "D" || prefix == "M")
			plate(decals::GuideTint::Yellow, decals::GuideTint::Black);
		else
			return std::nullopt;
	} else if (c == "IT" || c == "SM") {
		plate(prefix == "A" || prefix == "RA" || prefix == "T" ? decals::GuideTint::Green
															   : decals::GuideTint::Blue,
				decals::GuideTint::White);
	} else if (c == "NL" || c == "BE") {
		if (c == "NL" && prefix == "A")
			plate(decals::GuideTint::Red, decals::GuideTint::White);
		else if (c == "NL" && prefix == "N")
			plate(decals::GuideTint::Yellow, decals::GuideTint::Black);
		else if (prefix == "S")
			plate(decals::GuideTint::White, decals::GuideTint::Black);
		else
			plate(decals::GuideTint::Blue, decals::GuideTint::White);
	} else if (c == "PL" || c == "CZ" || c == "SK") {
		const bool red = prefix == "A" || prefix == "S" || prefix == "D" || prefix == "R";
		plate(red ? decals::GuideTint::Red : decals::GuideTint::Blue,
				decals::GuideTint::White);
	} else if (c == "JP") {
		plate(prefix == "E" || prefix == "C" ? decals::GuideTint::Green
											 : decals::GuideTint::Blue,
				decals::GuideTint::White);
	} else if (c == "CN") {
		if (prefix == "G")
			plate(decals::GuideTint::Red, decals::GuideTint::White);
		else if (prefix == "S")
			plate(decals::GuideTint::Yellow, decals::GuideTint::Black);
		else
			plate(decals::GuideTint::White, decals::GuideTint::Black);
	} else if (c == "AU" || c == "NZ") {
		if (prefix == "M")
			plate(decals::GuideTint::Green, decals::GuideTint::Yellow);
		else if (prefix == "A" || prefix == "SH")
			plate(decals::GuideTint::Red, decals::GuideTint::White);
		else if (prefix == "B")
			plate(decals::GuideTint::Yellow, decals::GuideTint::Black);
		else
			plate(decals::GuideTint::White, decals::GuideTint::Black);
	} else if (c == "ES") {
		if (prefix == "A" || prefix == "AP" || prefix == "R")
			plate(decals::GuideTint::Blue, decals::GuideTint::White);
		else if (prefix == "N")
			plate(decals::GuideTint::Red, decals::GuideTint::White);
		else
			plate(decals::GuideTint::Orange, decals::GuideTint::Black);
	} else if (c == "PT") {
		if (prefix == "A")
			plate(decals::GuideTint::Blue, decals::GuideTint::White);
		else
			plate(decals::GuideTint::White, decals::GuideTint::Black);
	} else {
		if (style.layout == decals::GuideLayout::NorthAmerica && !number.empty()) {
			mark.shape = decals::GuideMark::Shape::Oval;
			mark.text = number;
		} else {
			plate(decals::GuideTint::White, decals::GuideTint::Black);
		}
	}
	return decals::GuideRoute{std::move(mark), std::move(direction)};
}

bool one_way_forward(const ProcessedWay &way, std::string_view highway)
{
	const auto oneway = value(way.tags, "oneway");
	if (oneway == "-1" || oneway == "reverse")
		return false;
	if (oneway == "yes" || oneway == "1" || oneway == "true")
		return true;
	if (oneway == "no" || oneway == "0" || oneway == "false")
		return false;
	return highway == "motorway" || highway == "motorway_link" ||
		   value(way.tags, "junction") == "roundabout";
}

bool two_way(const ProcessedWay &way, std::string_view highway)
{
	const auto oneway = value(way.tags, "oneway");
	if (oneway == "yes" || oneway == "1" || oneway == "true" || oneway == "-1" ||
			oneway == "reverse")
		return false;
	if (oneway == "no" || oneway == "0" || oneway == "false")
		return true;
	return highway != "motorway" && highway != "motorway_link" &&
		   value(way.tags, "junction") != "roundabout";
}

bool flow_allows(const ProcessedWay &way, std::string_view highway, bool forward)
{
	const auto oneway = value(way.tags, "oneway");
	if (oneway == "yes" || oneway == "1" || oneway == "true")
		return forward;
	if (oneway == "-1" || oneway == "reverse")
		return !forward;
	if (oneway == "no" || oneway == "0" || oneway == "false")
		return true;
	return (highway != "motorway" && highway != "motorway_link" &&
				   value(way.tags, "junction") != "roundabout") ||
		   forward;
}

const ProcessedWay *leading_named_way(const std::vector<ProcessedElement> &elements,
		const ProcessedWay &branch, const ProcessedNode &junction)
{
	if (branch.nodes.size() < 2)
		return nullptr;
	std::uint64_t at = branch.nodes.front().id == junction.id ? branch.nodes.back().id
															  : branch.nodes.front().id;
	std::unordered_set<std::uint64_t> seen{branch.id};
	for (int hop = 0; hop < 12; ++hop) {
		const ProcessedWay *next_link = nullptr;
		std::uint64_t next_end = 0;
		for (const auto &element : elements) {
			if (!element.is_way())
				continue;
			const auto &candidate = element.as_way();
			if (seen.contains(candidate.id) || candidate.nodes.size() < 2)
				continue;
			const bool starts = candidate.nodes.front().id == at;
			const bool ends = candidate.nodes.back().id == at;
			if (!starts && !ends)
				continue;
			const auto type = value(candidate.tags, "highway");
			if (link_road(type)) {
				if (!flow_allows(candidate, type, starts))
					continue;
				next_link = &candidate;
				next_end =
						starts ? candidate.nodes.back().id : candidate.nodes.front().id;
				break;
			}
			if (!main_road(type) && (!tag_list(candidate.tags, "name", 1).empty() ||
											!tag_list(candidate.tags, "ref", 1).empty()))
				return &candidate;
		}
		if (!next_link)
			return nullptr;
		seen.insert(next_link->id);
		at = next_end;
	}
	return nullptr;
}

int road_half_width(std::string_view highway, const ProcessedWay &way, double scale)
{
	return highways::highway_block_range(std::string(highway), way.tags, scale);
}

std::optional<decals::GuidePanel> panel_for_exit(
		const std::vector<ProcessedElement> &elements, const ProcessedWay &main,
		const ProcessedWay &branch, const ProcessedNode &junction,
		const CountryStyle &style, bool right_side)
{
	const auto main_type = value(main.tags, "highway");
	const auto tint = main_type == "motorway" ? style.motorway : style.trunk;
	std::optional<std::string> exit;
	if (value(junction.tags, "highway") == "motorway_junction")
		exit = value(junction.tags, "ref");
	if (!exit)
		exit = value(branch.tags, "junction:ref");
	if (exit) {
		const auto parsed = split_values(*exit, 1);
		exit = parsed.empty() ? std::nullopt : std::optional(parsed.front());
		if (exit && exit->size() > 6)
			exit.reset();
	}

	std::vector<decals::GuideLine> lines;
	std::vector<std::optional<decals::GuideTint>> colours;
	const auto raw_colours = value(branch.tags, "destination:colour");
	for (std::size_t start = 0; start <= raw_colours.size();) {
		const auto end = raw_colours.find(';', start);
		colours.push_back(tint_named(raw_colours.substr(start,
				end == std::string::npos ? raw_colours.size() - start : end - start)));
		if (end == std::string::npos)
			break;
		start = end + 1;
	}
	const auto destinations = tag_list(branch.tags, "destination", 3);
	for (std::size_t i = 0; i < destinations.size(); ++i) {
		auto text = destinations[i];
		if (std::none_of(lines.begin(), lines.end(),
					[&](const auto &line) { return line.text == text; }))
			lines.push_back(
					{std::move(text), i < colours.size() ? colours[i] : std::nullopt});
		if (lines.size() == 3)
			break;
	}
	std::vector<decals::GuideRoute> routes;
	if (lines.empty()) {
		for (const auto &raw : tag_list(junction.tags, "exit_to")) {
			if (const auto mark = route_mark(raw, style);
					mark && std::any_of(raw.begin(), raw.end(),
									[](unsigned char c) { return std::isdigit(c); })) {
				routes.push_back(*mark);
			} else {
				lines.push_back({raw, std::nullopt});
			}
		}
	}
	for (auto &text : tag_list(branch.tags, "destination:street", 3)) {
		if (std::none_of(lines.begin(), lines.end(),
					[&](const auto &line) { return line.text == text; }))
			lines.push_back({std::move(text), std::nullopt});
		if (lines.size() == 3)
			break;
	}
	for (const auto key :
			{"destination:ref", "destination:int_ref", "destination:ref:to"}) {
		for (const auto &route : tag_list(branch.tags, key, 3)) {
			if (auto mark = route_mark(route, style)) {
				if (std::string_view(key) == "destination:ref:to")
					mark->label = "TO";
				if (std::none_of(routes.begin(), routes.end(),
							[&](const auto &old) { return old.mark == mark->mark; }))
					routes.push_back(std::move(*mark));
			}
			if (routes.size() == 3)
				break;
		}
		if (routes.size() == 3)
			break;
	}
	if (lines.empty() && routes.empty()) {
		if (main_road(value(branch.tags, "highway"))) {
			for (const auto &route : tag_list(branch.tags, "ref", 3))
				if (auto mark = route_mark(route, style))
					routes.push_back(std::move(*mark));
		} else if (const auto *destination =
						   leading_named_way(elements, branch, junction)) {
			const auto names = tag_list(destination->tags, "name", 1);
			if (!names.empty())
				lines.push_back({names.front(), std::nullopt});
			for (const auto &route : tag_list(destination->tags, "ref", 3))
				if (auto mark = route_mark(route, style))
					routes.push_back(std::move(*mark));
		}
	}
	if (lines.empty() && routes.empty() &&
			(!exit || style.layout == decals::GuideLayout::NorthAmerica))
		return std::nullopt;
	return decals::GuidePanel::make(style.layout, tint, decals::GuideKind::direction(),
			right_side ? decals::GuideSide::Right : decals::GuideSide::Left,
			style.layout == decals::GuideLayout::NorthAmerica ? std::nullopt : exit,
			std::move(routes), std::move(lines));
}

std::int8_t facing_against(double dx, double dz)
{
	return world_editor::WorldEditor::facing_for_normal(
			static_cast<int>(std::lround(-dx * 1000.0)),
			static_cast<int>(std::lround(-dz * 1000.0)));
}

std::optional<int> gantry_post_footing(world_editor::WorldEditor &editor,
		const BuildingFootprintBitmap &footprints,
		const bridges::BridgeSurfaceMap &bridges, int x, int z, int road_y, bool elevated)
{
	if (!editor.owns(x, z) || !editor.in_bounds(x, z) || footprints.contains(x, z) ||
			editor.on_carriageway(x, z) || editor.on_mapped_path(x, z) ||
			editor.on_rail_bed(x, z) || editor.on_sunk_street(x, z))
		return std::nullopt;
	if (const auto deck = bridges.deck_y_at(x, z))
		return std::abs(*deck - road_y) <= 2 ? deck : std::nullopt;
	if (const auto railing = bridges.nearest_railing(x, z, 0))
		return std::abs(railing->second - road_y) <= 2
					   ? std::optional<int>(railing->second)
					   : std::nullopt;
	if (editor.is_lc_water(x, z))
		return std::nullopt;
	const int ground = editor.get_ground_level(x, z);
	if (elevated)
		return std::abs(ground - road_y) <= 2 ? std::optional<int>(ground) : std::nullopt;
	return road_y - ground <= 12 && ground - road_y < 6 ? std::optional<int>(ground)
														: std::nullopt;
}

std::optional<std::tuple<int, int, int>> build_folded_guide_gantry(
		world_editor::WorldEditor &editor, const GuideSite &site,
		const BuildingFootprintBitmap &footprints,
		const bridges::BridgeSurfaceMap &bridges);

std::optional<std::tuple<int, int, int>> build_guide_gantry(
		world_editor::WorldEditor &editor, const GuideSite &site,
		const BuildingFootprintBitmap &footprints,
		const bridges::BridgeSurfaceMap &bridges)
{
	if (const auto *key = std::get_if<decals::GuideKey>(&site.panel);
			key && key->panel.is_folded())
		return build_folded_guide_gantry(editor, site, footprints, bridges);
	if (!editor.signage_enabled() || !editor.signage_context ||
			!editor.signage_context->has(site.panel) ||
			(site.tab && !editor.signage_context->has(*site.tab)))
		return std::nullopt;
	const auto panel_entry = editor.decal_registry->get(site.panel);
	if (!panel_entry)
		return std::nullopt;
	const auto tab_entry =
			site.tab ? editor.decal_registry->get(*site.tab) : std::nullopt;
	const auto facing = facing_against(site.direction.first, site.direction.second);
	const auto [rx, rz, down_y, floor_z] = world_editor::WorldEditor::panel_axes(facing);
	(void)floor_z;
	const auto [frame_x, fy, frame_z] = world_editor::WorldEditor::decal_frame_cell(
			site.x, editor.get_ground_level(site.x, site.z), site.z, facing);
	const int fx = frame_x - site.x;
	const int fz = frame_z - site.z;
	(void)fy;
	const int cols = static_cast<int>(panel_entry->cols);
	const int rows = static_cast<int>(panel_entry->rows);
	if (cols <= 0 || rows <= 0)
		return std::nullopt;
	const int road_y = bridges.deck_y_at(site.x, site.z)
							   .value_or(editor.get_ground_level(site.x, site.z));
	const double perp_x = -site.direction.second;
	const double perp_z = site.direction.first;
	const double cosine = std::max(0.5, std::abs(rx * perp_x + rz * perp_z));
	const int reach = static_cast<int>(std::ceil(site.half_width / cosine));
	const bool elevated = bridges.deck_y_at(site.x, site.z).has_value();
	struct Post
	{
		int x, z, footing, offset;
	};
	std::array<Post, 2> posts{};
	for (int i = 0; i < 2; ++i) {
		const int sign = i == 0 ? -1 : 1;
		bool found = false;
		for (int k = reach; k <= reach + 26; ++k) {
			const int x = site.x + rx * k * sign - fx;
			const int z = site.z + rz * k * sign - fz;
			if (const auto footing = gantry_post_footing(
						editor, footprints, bridges, x, z, road_y, elevated)) {
				posts[static_cast<std::size_t>(i)] = {x, z, *footing, k * sign};
				found = true;
				break;
			}
		}
		if (!found)
			return std::nullopt;
	}
	const auto [left, right] = posts;
	const int lo = left.offset;
	const int hi = right.offset;
	if (cols > hi - lo - 1)
		return std::nullopt;
	const double along_right = rx * perp_x + rz * perp_z;
	const auto *guide_key = std::get_if<decals::GuideKey>(&site.panel);
	if (!guide_key)
		return std::nullopt;
	const bool exit_toward_right =
			(along_right > 0.0) == (guide_key->panel.side == decals::GuideSide::Right);
	const int centre = (exit_toward_right ? 1 : -1) * (reach / 2);
	const int start = std::clamp(centre - (cols - 1) / 2, lo + 1, hi - cols);
	const int bottom = road_y + 6;
	const int top = bottom + rows - 1;
	const int tab_cols = tab_entry ? static_cast<int>(tab_entry->cols) : 0;
	const int beam = top + (tab_entry ? 1 : 0) + 1;
	if (beam - road_y > 24)
		return std::nullopt;
	const int tab_start = exit_toward_right ? start + cols - tab_cols : start;
	if (tab_cols > 0 && (tab_start < lo + 1 || tab_start + tab_cols - 1 > hi - 1))
		return std::nullopt;
	const auto host = [&](int c) { return std::pair{site.x + rx * c, site.z + rz * c}; };
	const auto behind = [&](int c) {
		const auto [x, z] = host(c);
		return std::pair{x - fx, z - fz};
	};
	std::vector<std::tuple<int, int, int>> needed;
	for (int c = start; c < start + cols; ++c) {
		const auto [x, z] = host(c);
		for (int row = 0; row < rows; ++row) {
			const int y = top + down_y * row;
			needed.emplace_back(x, y, z);
			const auto [frame_x, frame_y, frame_z] =
					world_editor::WorldEditor::decal_frame_cell(x, y, z, facing);
			needed.emplace_back(frame_x, frame_y, frame_z);
		}
	}
	for (int c = tab_start; c < tab_start + tab_cols; ++c) {
		const auto [x, z] = host(c);
		needed.emplace_back(x, top + 1, z);
		const auto [frame_x, frame_y, frame_z] =
				world_editor::WorldEditor::decal_frame_cell(x, top + 1, z, facing);
		needed.emplace_back(frame_x, frame_y, frame_z);
	}
	for (int c = lo; c <= hi; ++c) {
		const auto [x, z] = behind(c);
		needed.emplace_back(x, bottom, z);
		needed.emplace_back(x, beam, z);
	}
	for (const auto &post : posts)
		for (int y = post.footing + 2; y <= beam; ++y)
			needed.emplace_back(post.x, y, post.z);
	for (const auto &[x, y, z] : needed)
		if (!editor.owns(x, z) || !editor.in_bounds(x, z) ||
				!editor.cell_open_at(x, y, z))
			return std::nullopt;
	for (int c = start; c < start + cols; ++c) {
		const auto [x, z] = host(c);
		for (int row = 0; row < rows; ++row) {
			const auto [frame_x, frame_y, frame_z] =
					world_editor::WorldEditor::decal_frame_cell(
							x, top + down_y * row, z, facing);
			if (editor.cell_has_frame(frame_x, frame_y, frame_z) ||
					frame_y - editor.get_ground_level(frame_x, frame_z) < 1)
				return std::nullopt;
		}
	}
	for (int c = tab_start; c < tab_start + tab_cols; ++c) {
		const auto [x, z] = host(c);
		const auto [frame_x, frame_y, frame_z] =
				world_editor::WorldEditor::decal_frame_cell(x, top + 1, z, facing);
		if (editor.cell_has_frame(frame_x, frame_y, frame_z) ||
				frame_y - editor.get_ground_level(frame_x, frame_z) < 1)
			return std::nullopt;
	}
	for (int c = lo; c <= hi; ++c) {
		const auto [x, z] = host(c);
		const auto [back_x, back_z] = behind(c);
		const auto deck = bridges.deck_y_at(x, z);
		const auto back_deck = bridges.deck_y_at(back_x, back_z);
		if (footprints.contains(x, z) || footprints.contains(back_x, back_z) ||
				(deck && *deck > road_y + 1 && *deck <= beam + 2))
			return std::nullopt;
		if (back_deck && *back_deck > road_y + 1 && *back_deck <= beam + 2)
			return std::nullopt;
	}
	const auto [ax, az] = host(start);
	const auto [tx, tz] = host(tab_start);
	const bool tab_fits = site.tab.has_value() && tab_entry.has_value();
	for (const auto &post : posts) {
		for (int y = post.footing + 1; y < beam; ++y)
			editor.set_block_absolute(
					block_definitions::ANDESITE_WALL, post.x, y, post.z);
		editor.set_block_absolute(
				block_definitions::POLISHED_ANDESITE, post.x, beam, post.z);
	}
	for (int c = lo + 1; c < hi; ++c) {
		const auto [x, z] = behind(c);
		editor.set_block_absolute(block_definitions::POLISHED_ANDESITE, x, beam, z);
		editor.set_block_absolute(block_definitions::POLISHED_ANDESITE, x, bottom, z);
		for (int y = bottom + 1; y < beam; ++y)
			editor.set_block_absolute(block_definitions::IRON_BARS, x, y, z);
	}
	for (int c = start; c < start + cols; ++c) {
		const auto [x, z] = host(c);
		for (int row = 0; row < rows; ++row)
			editor.set_block_absolute(
					block_definitions::LIGHT_GRAY_CONCRETE, x, top + down_y * row, z);
	}
	if (!editor.place_decal_panel(ax, top, az, facing, site.panel, false, true))
		return std::nullopt;
	if (tab_fits) {
		for (int c = tab_start; c < tab_start + tab_cols; ++c) {
			const auto [x, z] = host(c);
			editor.set_block_absolute(
					block_definitions::LIGHT_GRAY_CONCRETE, x, top + 1, z);
		}
		editor.place_decal_panel(tx, top + 1, tz, facing, *site.tab, false, true);
	}
	return std::tuple{ax, top, az};
}

std::optional<std::tuple<int, int, int>> build_folded_guide_gantry(
		world_editor::WorldEditor &editor, const GuideSite &site,
		const BuildingFootprintBitmap &footprints,
		const bridges::BridgeSurfaceMap &bridges)
{
	if (!editor.signage_enabled() || !editor.signage_context ||
			!editor.signage_context->has(site.panel))
		return std::nullopt;
	const auto entry = editor.decal_registry->get(site.panel);
	const auto *key = std::get_if<decals::GuideKey>(&site.panel);
	const auto tab_entry =
			site.tab ? editor.decal_registry->get(*site.tab) : std::nullopt;
	if (!entry || !key || !key->panel.is_folded() ||
			(site.tab && (!tab_entry || !editor.signage_context->has(*site.tab))))
		return std::nullopt;
	const int sx = site.direction.first < 0.0 ? -1 : 1;
	const int sz = site.direction.second < 0.0 ? -1 : 1;
	const std::pair<int, int> right{-sz, sx};
	const std::pair<int, int> back = sx * sz > 0 ? std::pair{sx, 0} : std::pair{0, sz};
	const int cols = (static_cast<int>(entry->cols) + 1) / 2;
	const int rows = static_cast<int>(entry->rows);
	if (cols <= 0 || rows <= 0)
		return std::nullopt;
	const int road_y = bridges.deck_y_at(site.x, site.z)
							   .value_or(editor.get_ground_level(site.x, site.z));
	const double perp_x = -site.direction.second;
	const double perp_z = site.direction.first;
	const double cosine =
			std::max(0.5, std::abs(right.first * perp_x + right.second * perp_z));
	const int reach = static_cast<int>(std::ceil(site.half_width / cosine));
	const bool elevated = bridges.deck_y_at(site.x, site.z).has_value();
	struct Post
	{
		int x, z, footing, offset;
	};
	const auto post = [&](int from, int sign) -> std::optional<Post> {
		for (int k = from; k <= reach + 26; ++k) {
			const int offset = k * sign;
			const int x = site.x + right.first * offset + back.first;
			const int z = site.z + right.second * offset + back.second;
			if (const auto footing = gantry_post_footing(
						editor, footprints, bridges, x, z, road_y, elevated))
				return Post{x, z, *footing, offset};
		}
		return std::nullopt;
	};
	auto left = post(reach, -1);
	auto right_post = post(reach, 1);
	if (!left || !right_post)
		return std::nullopt;
	int lo = left->offset, hi = right_post->offset;
	if (cols > hi - lo - 1) {
		const int from = std::max(reach, (cols + 2) / 2);
		left = post(from, -1);
		right_post = post(from, 1);
		if (!left || !right_post)
			return std::nullopt;
		lo = left->offset;
		hi = right_post->offset;
	}
	if (cols > hi - lo - 1)
		return std::nullopt;
	const double along_right = right.first * perp_x + right.second * perp_z;
	const bool exit_toward_right =
			(along_right > 0.0) == (key->panel.side == decals::GuideSide::Right);
	const int centre = (exit_toward_right ? 1 : -1) * (reach / 2);
	const int start = std::clamp(centre - (cols - 1) / 2, lo + 1, hi - cols);
	const int bottom = road_y + 6;
	const int top = bottom + rows - 1;
	const int tab_cols = tab_entry ? (static_cast<int>(tab_entry->cols) + 1) / 2 : 0;
	const int beam = top + (tab_entry ? 1 : 0) + 1;
	if (beam - road_y > 24)
		return std::nullopt;
	const int tab_start = exit_toward_right ? start + cols - tab_cols : start;
	if (tab_cols > 0 && (tab_start < lo + 1 || tab_start + tab_cols - 1 > hi - 1))
		return std::nullopt;
	const auto host = [&](int c) {
		return std::pair{site.x + right.first * c, site.z + right.second * c};
	};
	const auto behind = [&](int c) {
		const auto [x, z] = host(c);
		return std::pair{x + back.first, z + back.second};
	};
	const int dx = right.second, dz = -right.first;
	std::vector<std::tuple<int, int, int>> needed;
	for (int c = start; c < start + cols; ++c) {
		const auto [x, z] = host(c);
		for (int y = bottom; y <= top; ++y) {
			needed.emplace_back(x, y, z);
			needed.emplace_back(x - dx, y, z);
			needed.emplace_back(x, y, z - dz);
		}
	}
	for (int c = tab_start; c < tab_start + tab_cols; ++c) {
		const auto [x, z] = host(c);
		needed.emplace_back(x, top + 1, z);
		needed.emplace_back(x - dx, top + 1, z);
		needed.emplace_back(x, top + 1, z - dz);
	}
	for (int c = lo; c <= hi; ++c) {
		const auto [x, z] = behind(c);
		needed.emplace_back(x, bottom, z);
		needed.emplace_back(x, beam, z);
	}
	for (const auto &post : {*left, *right_post})
		for (int y = post.footing + 2; y <= beam; ++y)
			needed.emplace_back(post.x, y, post.z);
	for (const auto &[x, y, z] : needed)
		if (!editor.owns(x, z) || !editor.in_bounds(x, z) ||
				!editor.cell_open_at(x, y, z))
			return std::nullopt;
	for (int c = lo; c <= hi; ++c) {
		const auto [x, z] = host(c);
		const auto [bx, bz] = behind(c);
		if (footprints.contains(x, z) || footprints.contains(bx, bz))
			return std::nullopt;
		const auto deck = bridges.deck_y_at(x, z);
		const auto back_deck = bridges.deck_y_at(bx, bz);
		if ((deck && *deck > road_y + 1 && *deck <= beam + 2) ||
				(back_deck && *back_deck > road_y + 1 && *back_deck <= beam + 2))
			return std::nullopt;
	}
	const auto [ax, az] = host(start);
	if (!editor.folded_panel_fits({ax, top, az}, right, site.panel))
		return std::nullopt;
	const auto [tx, tz] = host(tab_start);
	const bool tab_fits =
			tab_entry && editor.folded_panel_fits({tx, top + 1, tz}, right, *site.tab);
	for (const auto &post : {*left, *right_post}) {
		for (int y = post.footing + 1; y < beam; ++y)
			editor.set_block_absolute(
					block_definitions::ANDESITE_WALL, post.x, y, post.z);
		editor.set_block_absolute(
				block_definitions::POLISHED_ANDESITE, post.x, beam, post.z);
	}
	for (int c = lo + 1; c < hi; ++c) {
		const auto [x, z] = behind(c);
		editor.set_block_absolute(block_definitions::POLISHED_ANDESITE, x, beam, z);
		editor.set_block_absolute(block_definitions::POLISHED_ANDESITE, x, bottom, z);
		for (int y = bottom + 1; y < beam; ++y)
			if (editor.cell_open_at(x, y, z))
				editor.set_block_absolute(block_definitions::IRON_BARS, x, y, z);
	}
	for (int c = lo; c < hi; ++c) {
		const auto [x, z] = host(c);
		editor.set_block_absolute(block_definitions::POLISHED_ANDESITE, x, beam, z);
		editor.set_block_absolute(block_definitions::POLISHED_ANDESITE, x, bottom, z);
	}
	for (int c = start; c < start + cols; ++c) {
		const auto [x, z] = host(c);
		for (int row = 0; row < rows; ++row)
			editor.set_block_absolute(
					block_definitions::LIGHT_GRAY_CONCRETE, x, top - row, z);
	}
	if (tab_fits) {
		for (int c = tab_start; c < tab_start + tab_cols; ++c) {
			const auto [x, z] = host(c);
			editor.set_block_absolute(
					block_definitions::LIGHT_GRAY_CONCRETE, x, top + 1, z);
		}
	}
	if (!editor.place_folded_panel({ax, top, az}, right, site.panel))
		return std::nullopt;
	if (tab_fits)
		editor.place_folded_panel({tx, top + 1, tz}, right, *site.tab);
	return std::tuple{ax, top, az};
}

bool build_gore_sign(world_editor::WorldEditor &editor, const GuideSite &site,
		const BuildingFootprintBitmap &footprints,
		const bridges::BridgeSurfaceMap &bridges)
{
	if (!editor.signage_enabled() || !editor.signage_context ||
			!editor.signage_context->has(site.panel))
		return false;
	const auto entry = editor.decal_registry->get(site.panel);
	if (!entry)
		return false;
	const auto facing = facing_against(site.direction.first, site.direction.second);
	const auto [rx, rz, down_y, floor_z] = world_editor::WorldEditor::panel_axes(facing);
	(void)floor_z;
	const int cols = static_cast<int>(entry->cols);
	const int rows = static_cast<int>(entry->rows);
	if (cols <= 0 || rows <= 0)
		return false;
	const auto [ax, az] =
			world_editor::WorldEditor::panel_left_anchor(site.x, site.z, facing, cols);
	const int ground = editor.get_ground_level(site.x, site.z);
	constexpr int post_height = 2;
	const int bottom = ground + post_height + 1;
	const int top = bottom + rows - 1;
	std::vector<std::pair<int, int>> columns;
	columns.reserve(static_cast<std::size_t>(cols));
	for (int c = 0; c < cols; ++c)
		columns.emplace_back(ax + rx * c, az + rz * c);
	const std::array<std::pair<int, int>, 2> posts{columns.front(), columns.back()};
	for (const auto &[x, z] : columns) {
		for (int row = 0; row < rows; ++row) {
			const int y = top + down_y * row;
			const auto [fx, fy, fz] =
					world_editor::WorldEditor::decal_frame_cell(x, y, z, facing);
			if (!editor.owns(x, z) || !editor.in_bounds(fx, fz) || !editor.owns(fx, fz) ||
					footprints.contains(x, z) || footprints.contains(fx, fz) ||
					editor.on_carriageway(x, z) || editor.on_carriageway(fx, fz) ||
					editor.on_mapped_path(x, z) || editor.on_mapped_path(fx, fz) ||
					editor.on_rail_bed(x, z) || editor.on_rail_bed(fx, fz) ||
					editor.on_sunk_street(x, z) || editor.on_sunk_street(fx, fz) ||
					bridges.contains(x, z) || bridges.contains(fx, fz) ||
					editor.is_lc_water(x, z) || editor.is_lc_water(fx, fz) ||
					std::abs(editor.get_ground_level(x, z) - ground) > 2 ||
					std::abs(editor.get_ground_level(fx, fz) - ground) > 2 ||
					!editor.cell_open_at(x, y, z) ||
					fy - editor.get_ground_level(fx, fz) < 1 ||
					!editor.cell_open_at(fx, fy, fz))
				return false;
		}
	}
	for (const auto &[x, z] : posts)
		for (int y = ground + 1; y < bottom; ++y)
			if (!editor.owns(x, z) || !editor.cell_open_at(x, y, z))
				return false;
	for (const auto &[x, z] : posts)
		for (int y = ground + 1; y < bottom; ++y)
			editor.set_block_absolute(block_definitions::ANDESITE_WALL, x, y, z);
	for (const auto &[x, z] : columns)
		for (int row = 0; row < rows; ++row)
			editor.set_block_absolute(
					block_definitions::LIGHT_GRAY_CONCRETE, x, top + down_y * row, z);
	return editor.place_decal_panel(ax, top, az, facing, site.panel, false, true);
}
}

std::vector<decals::DecalKey> GuidePlan::keys() const
{
	std::vector<decals::DecalKey> result;
	for (const auto &[way, entries] : sites) {
		(void)way;
		for (const auto &site : entries) {
			if (std::find(result.begin(), result.end(), site.panel) == result.end())
				result.push_back(site.panel);
			if (site.tab &&
					std::find(result.begin(), result.end(), *site.tab) == result.end())
				result.push_back(*site.tab);
		}
	}
	return result;
}

void GuidePlan::trim(std::uint32_t max_tiles)
{
	const auto key_tiles = [](const decals::DecalKey &key) {
		const auto [cols, rows] = key.dims();
		return cols * rows;
	};
	const auto total_tiles = [&]() {
		std::uint64_t total = 0;
		for (const auto &key : keys())
			total += key_tiles(key);
		return total;
	};
	const auto discard = [&](auto predicate) {
		for (auto &[way, entries] : sites) {
			(void)way;
			std::erase_if(entries, predicate);
		}
		std::erase_if(sites, [](const auto &item) { return item.second.empty(); });
	};
	if (total_tiles() > max_tiles)
		discard([](const GuideSite &site) {
			const auto *guide = std::get_if<decals::GuideKey>(&site.panel);
			return guide && guide->panel.is_advance();
		});
	if (total_tiles() > max_tiles)
		discard([](const GuideSite &site) { return site.gore; });
	std::map<decals::DecalKey, std::uint32_t> uses;
	for (const auto &[way, entries] : sites) {
		(void)way;
		for (const auto &site : entries) {
			++uses[site.panel];
			if (site.tab)
				++uses[*site.tab];
		}
	}
	std::uint64_t left = 0;
	for (const auto &[key, count] : uses) {
		(void)count;
		left += key_tiles(key);
	}
	std::vector<std::uint64_t> ways;
	ways.reserve(sites.size());
	for (const auto &[way, entries] : sites) {
		(void)entries;
		ways.push_back(way);
	}
	std::sort(ways.begin(), ways.end());
	while (left > max_tiles && !ways.empty()) {
		const auto way = ways.back();
		ways.pop_back();
		const auto found = sites.find(way);
		if (found == sites.end())
			continue;
		for (const auto &site : found->second) {
			const auto release = [&](const decals::DecalKey &key) {
				auto use = uses.find(key);
				if (use != uses.end() && --use->second == 0) {
					left -= key_tiles(use->first);
					uses.erase(use);
				}
			};
			release(site.panel);
			if (site.tab)
				release(*site.tab);
		}
		sites.erase(found);
	}
}

GuidePlan plan_guide_signs(const std::vector<ProcessedElement> &elements,
		decals::SignRegion region, std::string_view country, double scale)
{
	GuidePlan result;
	const auto style = country_style(country, region);
	std::vector<const ProcessedWay *> mains;
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		const auto type = value(way.tags, "highway");
		if (way.nodes.size() < 2 || value(way.tags, "area") == "yes" ||
				!way_carries_signs(way))
			continue;
		if (main_road(type))
			mains.push_back(&way);
	}
	struct BranchExit
	{
		const ProcessedWay *way;
		std::size_t node;
		bool forward;
	};
	std::unordered_map<std::uint64_t, std::vector<BranchExit>> departures_at_node;
	const double heading_reach = std::max(6.0, 20.0 * scale);
	const auto heading_out =
			[heading_reach](
					const BranchExit &path) -> std::optional<std::pair<double, double>> {
		const auto &nodes = path.way->nodes;
		const auto &start = nodes[path.node];
		auto last_x = start.x;
		auto last_z = start.z;
		double travelled = 0.0;
		for (std::size_t step = 1; step < nodes.size(); ++step) {
			const auto index = path.forward ? path.node + step : path.node - step;
			if (index >= nodes.size())
				break;
			const auto &node = nodes[index];
			travelled += std::hypot(node.x - last_x, node.z - last_z);
			last_x = node.x;
			last_z = node.z;
			if (travelled >= heading_reach)
				break;
		}
		const double dx = last_x - start.x, dz = last_z - start.z;
		const double length = std::hypot(dx, dz);
		return length > 0.5 ? std::optional(std::pair{dx / length, dz / length})
							: std::nullopt;
	};
	const auto heading_in =
			[heading_reach](const ProcessedWay &way, std::size_t node,
					std::size_t upstream) -> std::optional<std::pair<double, double>> {
		const auto &nodes = way.nodes;
		const auto &start = nodes[node];
		auto last_x = start.x;
		auto last_z = start.z;
		double travelled =
				std::hypot(nodes[upstream].x - last_x, nodes[upstream].z - last_z);
		last_x = nodes[upstream].x;
		last_z = nodes[upstream].z;
		std::size_t index = upstream;
		while (travelled < heading_reach) {
			if (upstream < node) {
				if (index == 0)
					break;
				--index;
			} else {
				if (index + 1 >= nodes.size())
					break;
				++index;
			}
			travelled += std::hypot(nodes[index].x - last_x, nodes[index].z - last_z);
			last_x = nodes[index].x;
			last_z = nodes[index].z;
		}
		const double dx = start.x - last_x, dz = start.z - last_z;
		const double length = std::hypot(dx, dz);
		return length > 0.5 ? std::optional(std::pair{dx / length, dz / length})
							: std::nullopt;
	};
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		const auto type = value(way.tags, "highway");
		if ((!main_road(type) && !link_road(type)) || way.nodes.size() < 2 ||
				value(way.tags, "area") == "yes" || !way_carries_signs(way))
			continue;
		for (std::size_t node = 0; node < way.nodes.size(); ++node) {
			for (const bool forward : {true, false}) {
				if ((forward && node + 1 >= way.nodes.size()) ||
						(!forward && node == 0) || !flow_allows(way, type, forward))
					continue;
				const BranchExit departure{&way, node, forward};
				departures_at_node[way.nodes[node].id].push_back(departure);
			}
		}
	}
	std::set<std::pair<std::uint64_t, std::uint64_t>> made;
	std::uint64_t next_group = 1;
	for (const auto *main : mains) {
		const auto type = value(main->tags, "highway");
		const bool forward_only = one_way_forward(*main, type);
		const bool reverse_only = value(main->tags, "oneway") == "-1" ||
								  value(main->tags, "oneway") == "reverse";
		std::vector<const BranchExit *> connected_departures;
		std::unordered_set<std::uint64_t> seen_junctions;
		for (const auto &node : main->nodes) {
			if (!seen_junctions.insert(node.id).second)
				continue;
			const auto found = departures_at_node.find(node.id);
			if (found != departures_at_node.end())
				for (const auto &departure : found->second)
					connected_departures.push_back(&departure);
		}
		// Rust visits the node index in ascending id order, regardless of how its
		// way happened to be ordered in the extract. Keep first-writer exit
		// selection stable when one pair of ways meets more than once.
		std::stable_sort(connected_departures.begin(), connected_departures.end(),
				[&](const BranchExit *a, const BranchExit *b) {
					return a->way->nodes[a->node].id < b->way->nodes[b->node].id;
				});
		for (const auto *departure_ptr : connected_departures) {
			const auto &departure = *departure_ptr;
			const auto *branch = departure.way;
			const auto bi = departure.node;
			if (branch == main)
				continue;
			const auto &junction = branch->nodes[bi];
			const auto &node_departures = departures_at_node.at(junction.id);
			const auto branch_heading = heading_out(departure);
			if (!branch_heading)
				continue;
			for (std::size_t mi = 0; mi < main->nodes.size(); ++mi) {
				if (main->nodes[mi].id != junction.id)
					continue;
				if (type == "trunk" && value(main->tags, "motorroad") != "yes" &&
						value(main->tags, "expressway") != "yes" &&
						value(junction.tags, "highway") != "motorway_junction")
					continue;
				const double bx = branch_heading->first;
				const double bz = branch_heading->second;
				for (const auto upstream_index : {mi == 0 ? mi : mi - 1,
							 mi + 1 < main->nodes.size() ? mi + 1 : mi}) {
					if ((forward_only && upstream_index != mi - 1) ||
							(reverse_only && upstream_index != mi + 1) ||
							upstream_index == mi)
						continue;
					const auto approach_heading = heading_in(*main, mi, upstream_index);
					if (!approach_heading)
						continue;
					const double ux = approach_heading->first;
					const double uz = approach_heading->second;
					const bool right = bx * -uz + bz * ux > 0.0;
					const double branch_len = std::hypot(bx, bz);
					if (branch_len < 0.5)
						continue;
					const double turn_cosine =
							std::clamp((ux * bx + uz * bz) / branch_len, -1.0, 1.0);
					const double turn_degrees =
							std::acos(turn_cosine) * 180.0 / std::acos(-1.0);
					if (turn_degrees < 3.0 || turn_degrees > 70.0)
						continue;
					const auto outgoing_angle = [&](const BranchExit &candidate) {
						const auto heading = heading_out(candidate);
						return !heading ? std::numeric_limits<double>::infinity()
										: std::acos(
												  std::clamp(ux * heading->first +
																	 uz * heading->second,
														  -1.0, 1.0)) *
												  180.0 / std::acos(-1.0);
					};
					// Rust does not place an exit sign unless traffic has a main-road
					// continuation through this junction. At a terminal or a junction
					// where every main departure turns sharply, none of the side roads
					// is an exit from the approach.
					const bool has_continuation = std::any_of(node_departures.begin(),
							node_departures.end(), [&](const BranchExit &candidate) {
								return main_road(value(candidate.way->tags, "highway")) &&
									   candidate.way->nodes[candidate.node].id ==
											   junction.id &&
									   outgoing_angle(candidate) < 50.0;
							});
					if (!has_continuation)
						continue;
					const auto is_continuation = [&](const BranchExit &candidate) {
						if (!main_road(value(candidate.way->tags, "highway")))
							return false;
						const BranchExit *closest = nullptr;
						double closest_angle = 50.0;
						for (const auto &other : node_departures) {
							if (!main_road(value(other.way->tags, "highway")) ||
									other.way->nodes[other.node].id != junction.id)
								continue;
							const double angle = outgoing_angle(other);
							if (angle < closest_angle) {
								closest_angle = angle;
								closest = &other;
							}
						}
						return closest == &candidate;
					};
					if (two_way(*main, type) && right == style.drives_on_left)
						continue;
					const BranchExit *nearest_exit = nullptr;
					double nearest_exit_angle = std::numeric_limits<double>::infinity();
					for (const auto &candidate : node_departures) {
						if (candidate.way == main ||
								candidate.way->nodes[candidate.node].id != junction.id)
							continue;
						const auto candidate_type = value(candidate.way->tags, "highway");
						if (!main_road(candidate_type) && !link_road(candidate_type))
							continue;
						const double angle = outgoing_angle(candidate);
						if (angle < 3.0 || angle > 70.0 ||
								(main_road(candidate_type) &&
										(two_way(*candidate.way, candidate_type) ||
												is_continuation(candidate))))
							continue;
						const auto candidate_heading = heading_out(candidate);
						if (!candidate_heading)
							continue;
						const double cx = candidate_heading->first;
						const double cz = candidate_heading->second;
						const bool candidate_right = cx * -uz + cz * ux > 0.0;
						if (two_way(*main, type) &&
								candidate_right == style.drives_on_left)
							continue;
						if (angle < nearest_exit_angle) {
							nearest_exit_angle = angle;
							nearest_exit = &candidate;
						}
					}
					if (nearest_exit != &departure)
						continue;
					const auto exit_key = std::pair{main->id, branch->id};
					if (made.contains(exit_key))
						continue;
					const auto group_base = next_group;
					auto panel = panel_for_exit(
							elements, *main, *branch, junction, style, right);
					std::optional<std::string> exit_number;
					if (value(junction.tags, "highway") == "motorway_junction")
						exit_number = value(junction.tags, "ref");
					if (!exit_number)
						exit_number = value(branch->tags, "junction:ref");
					if (exit_number) {
						const auto parsed = split_values(*exit_number, 1);
						exit_number = parsed.empty() ? std::nullopt
													 : std::optional(parsed.front());
						if (exit_number && exit_number->size() > 6)
							exit_number.reset();
					}
					const auto gore_tint =
							type == "motorway" ? style.motorway : style.trunk;
					auto gore_panel = decals::GuidePanel::make(style.layout, gore_tint,
							decals::GuideKind::gore(),
							right ? decals::GuideSide::Right : decals::GuideSide::Left,
							exit_number, {}, {});
					std::optional<decals::DecalKey> tab_key;
					if (style.layout == decals::GuideLayout::NorthAmerica &&
							exit_number) {
						auto tab = decals::GuidePanel::make(style.layout, gore_tint,
								decals::GuideKind::tab(),
								right ? decals::GuideSide::Right
									  : decals::GuideSide::Left,
								exit_number, {}, {});
						if (tab)
							tab_key = decals::GuideKey{std::move(*tab)};
					}
					if (!panel && !gore_panel)
						continue;
					const int back =
							std::max(16, static_cast<int>(std::lround(45.0 * scale)));
					const int slack =
							std::max(10, static_cast<int>(std::lround(30.0 * scale)));
					const int away = upstream_index < mi ? -1 : 1;
					std::vector<int> candidate_distances{back};
					for (int delta = 2; delta <= slack; delta += 2) {
						if (back - delta >= 16)
							candidate_distances.push_back(back - delta);
						candidate_distances.push_back(back + delta);
					}
					std::vector<GuideSite> alternatives;
					// Rust tries the nearest clear gantry position in a +/- 30 m
					// window. Walk the approach polyline rather than offsetting a
					// straight line from the exit, which otherwise cuts across bends.
					for (const int distance : candidate_distances) {
						int current = static_cast<int>(mi);
						double travelled = 0.0;
						std::optional<std::pair<double, double>> point;
						std::pair<double, double> heading{ux, uz};
						while (current + away >= 0 &&
								static_cast<std::size_t>(current + away) <
										main->nodes.size()) {
							const auto &near =
									main->nodes[static_cast<std::size_t>(current)];
							const auto &far =
									main->nodes[static_cast<std::size_t>(current + away)];
							const double dx = near.x - far.x;
							const double dz = near.z - far.z;
							const double length = std::hypot(dx, dz);
							if (length > 0.0 && travelled + length >= distance) {
								const double t = (distance - travelled) / length;
								point = std::pair{near.x - dx * t, near.z - dz * t};
								heading = {dx / length, dz / length};
								break;
							}
							travelled += length;
							current += away;
						}
						if (!point)
							continue;
						const int x = static_cast<int>(std::lround(point->first));
						const int z = static_cast<int>(std::lround(point->second));
						if (std::any_of(alternatives.begin(), alternatives.end(),
									[&](const GuideSite &site) {
										return site.x == x && site.z == z;
									}))
							continue;
						if (panel) {
							auto laid = *panel;
							if (diagonal_heading(heading))
								laid = laid.folded_panel();
							alternatives.push_back(
									{x, z, road_half_width(type, *main, scale), heading,
											decals::GuideKey{std::move(laid)}, false,
											group_base, tab_key});
						}
					}
					std::vector<GuideSite> advance_alternatives;
					if (panel && (!panel->lines.empty() || !panel->routes.empty())) {
						std::vector<std::pair<double, std::string>> distances;
						if (country == "US" || country == "PR")
							distances = {{1609.0, "1 Mile"}, {805.0, "½ Mile"},
									{402.0, "¼ Mile"}};
						else if (country == "GB")
							distances = {{1609.0, "1 mile"}, {805.0, "½ mile"},
									{402.0, "¼ mile"}};
						else
							distances = {{1000.0, "1000 m"}, {500.0, "500 m"},
									{300.0, "300 m"}};
						const int advance_slack =
								std::max(10, static_cast<int>(std::lround(30.0 * scale)));
						for (const auto &[metres, label] : distances) {
							const int back =
									static_cast<int>(std::lround(metres * scale));
							if (back < std::max(60, static_cast<int>(
															std::lround(60.0 * scale))))
								continue;
							auto advance_lines = panel->lines;
							std::optional<decals::GuidePanel> advance_panel;
							do {
								advance_panel = decals::GuidePanel::make(panel->layout,
										panel->tint, decals::GuideKind::advance(label),
										panel->side, panel->exit, panel->routes,
										advance_lines);
								if (advance_panel || advance_lines.empty())
									break;
								advance_lines.pop_back();
							} while (true);
							if (!advance_panel)
								continue;
							std::vector<int> advance_distances{back};
							for (int delta = 2; delta <= advance_slack; delta += 2) {
								if (back - delta >= 16)
									advance_distances.push_back(back - delta);
								advance_distances.push_back(back + delta);
							}
							for (const int distance : advance_distances) {
								int current = static_cast<int>(mi);
								double travelled = 0.0;
								std::optional<std::pair<double, double>> point;
								std::pair<double, double> heading{ux, uz};
								while (current + away >= 0 &&
										static_cast<std::size_t>(current + away) <
												main->nodes.size()) {
									const auto &near =
											main->nodes[static_cast<std::size_t>(
													current)];
									const auto &far =
											main->nodes[static_cast<std::size_t>(
													current + away)];
									const double dx = near.x - far.x;
									const double dz = near.z - far.z;
									const double length = std::hypot(dx, dz);
									if (length > 0.0 && travelled + length >= distance) {
										const double t = (distance - travelled) / length;
										point = std::pair{
												near.x - dx * t, near.z - dz * t};
										heading = {dx / length, dz / length};
										break;
									}
									travelled += length;
									current += away;
								}
								if (!point)
									continue;
								const int x = static_cast<int>(std::lround(point->first));
								const int z =
										static_cast<int>(std::lround(point->second));
								if (std::any_of(advance_alternatives.begin(),
											advance_alternatives.end(),
											[&](const GuideSite &site) {
												return site.x == x && site.z == z;
											}))
									continue;
								auto laid = *advance_panel;
								if (diagonal_heading(heading))
									laid = laid.folded_panel();
								advance_alternatives.push_back({x, z,
										road_half_width(type, *main, scale), heading,
										decals::GuideKey{std::move(laid)}, false,
										group_base + 1, tab_key});
							}
							if (!advance_alternatives.empty())
								break;
						}
					}
					std::vector<GuideSite> gore_alternatives;
					if (gore_panel) {
						const int branch_half = road_half_width(
								value(branch->tags, "highway"), *branch, scale);
						const int main_half = road_half_width(type, *main, scale);
						const int cols = gore_panel->cols;
						const int branch_direction = departure.forward ? 1 : -1;
						std::unordered_set<std::uint64_t> seen_cells;
						int current = static_cast<int>(bi);
						while (current + branch_direction >= 0 &&
								static_cast<std::size_t>(current + branch_direction) <
										branch->nodes.size() &&
								gore_alternatives.size() < 40) {
							const auto &near =
									branch->nodes[static_cast<std::size_t>(current)];
							const auto &far = branch->nodes[static_cast<std::size_t>(
									current + branch_direction)];
							const double sx = far.x - near.x;
							const double sz = far.z - near.z;
							const double length = std::hypot(sx, sz);
							if (length < 0.5) {
								current += branch_direction;
								continue;
							}
							const int steps =
									std::max(1, static_cast<int>(std::ceil(length)));
							for (int step = 0;
									step < steps && gore_alternatives.size() < 40;
									++step) {
								const double t = static_cast<double>(step) / steps;
								const double px = near.x + sx * t;
								const double pz = near.z + sz * t;
								const double vx = px - junction.x;
								const double vz = pz - junction.z;
								const double along = vx * ux + vz * uz;
								const double across = vx * -uz + vz * ux;
								const double absolute_across = std::abs(across);
								const double gap =
										absolute_across - (branch_half + main_half + 1);
								if (along <= 0.0 || gap < cols + 2.0)
									continue;
								const double mid =
										(main_half + absolute_across - branch_half) /
										2.0 * (across < 0.0 ? -1.0 : 1.0);
								const int x = static_cast<int>(
										std::lround(junction.x + ux * along - uz * mid));
								const int z = static_cast<int>(
										std::lround(junction.z + uz * along + ux * mid));
								const std::uint64_t cell =
										(static_cast<std::uint64_t>(
												 static_cast<std::uint32_t>(x))
												<< 32) ^
										static_cast<std::uint32_t>(z);
								if (seen_cells.insert(cell).second)
									gore_alternatives.push_back({x, z, branch_half,
											{ux, uz}, decals::GuideKey{*gore_panel}, true,
											group_base + 2, std::nullopt});
							}
							current += branch_direction;
						}
					}
					if ((!alternatives.empty() || !advance_alternatives.empty() ||
								!gore_alternatives.empty()) &&
							made.insert(exit_key).second) {
						next_group += 3;
						if (!alternatives.empty()) {
							auto &sites = result.sites[main->id];
							sites.insert(sites.end(),
									std::make_move_iterator(alternatives.begin()),
									std::make_move_iterator(alternatives.end()));
						}
						if (!advance_alternatives.empty()) {
							auto &sites = result.sites[main->id];
							sites.insert(sites.end(),
									std::make_move_iterator(advance_alternatives.begin()),
									std::make_move_iterator(advance_alternatives.end()));
						}
						if (!gore_alternatives.empty()) {
							auto &sites = result.sites[branch->id];
							sites.insert(sites.end(),
									std::make_move_iterator(gore_alternatives.begin()),
									std::make_move_iterator(gore_alternatives.end()));
						}
					}
				}
				break;
			}
		}
	}
	return result;
}

void generate_guide_signage(world_editor::WorldEditor &editor, const ProcessedWay &way,
		const BuildingFootprintBitmap &footprints,
		const bridges::BridgeSurfaceMap &bridges)
{
	if (!editor.signage_enabled() || !editor.signage_context ||
			editor.signage_context->guide == nullptr)
		return;
	const auto found = editor.signage_context->guide->sites.find(way.id);
	if (found == editor.signage_context->guide->sites.end())
		return;
	std::unordered_set<std::uint64_t> placed_groups;
	for (const auto &site : found->second) {
		if (placed_groups.contains(site.group))
			continue;
		const auto first = std::find_if(found->second.begin(), found->second.end(),
				[&](const auto &candidate) { return candidate.group == site.group; });
		if (first == found->second.end() || !editor.owns(first->x, first->z))
			continue;
		if (site.gore) {
			if (editor.owns(site.x, site.z) &&
					build_gore_sign(editor, site, footprints, bridges)) {
				editor.signage_context->note("exit gore signs", site.x,
						editor.get_ground_level(site.x, site.z) + 3, site.z);
				placed_groups.insert(site.group);
			}
			continue;
		}
		if (!editor.owns(site.x, site.z))
			continue;
		if (const auto placed = build_guide_gantry(editor, site, footprints, bridges)) {
			const auto [x, y, z] = *placed;
			const auto *guide = std::get_if<decals::GuideKey>(&site.panel);
			editor.signage_context->note(guide && guide->panel.is_advance()
												 ? "motorway advance signs"
												 : "motorway guide signs",
					x, y, z);
			placed_groups.insert(site.group);
			continue;
		}
		if (!editor.owns(site.x, site.z) || !editor.signage_context->has(site.panel))
			continue;
		const auto entry = editor.decal_registry->get(site.panel);
		if (!entry)
			continue;
		const auto facing = facing_against(site.direction.first, site.direction.second);
		const auto [rx, rz, down, floor] = world_editor::WorldEditor::panel_axes(facing);
		(void)down;
		(void)floor;
		const double right_x = -site.direction.second;
		const double right_z = site.direction.first;
		const int offset = site.half_width + 2;
		const int centre_x = static_cast<int>(std::lround(site.x + right_x * offset));
		const int centre_z = static_cast<int>(std::lround(site.z + right_z * offset));
		const auto [ax, az] = world_editor::WorldEditor::panel_left_anchor(
				centre_x, centre_z, facing, static_cast<int>(entry->cols));
		const int ground = editor.get_ground_level(centre_x, centre_z);
		const int top = ground + 4;
		const int cols = static_cast<int>(entry->cols);
		bool clear = true;
		for (int c = 0; c < cols && clear; ++c) {
			const int x = ax + rx * c;
			const int z = az + rz * c;
			for (const auto &[px, pz] :
					{Point{x, z}, Point{x + (facing == 2		  ? 0
													: facing == 3 ? 0
													: facing == 4 ? -1
																  : 1),
										  z + (facing == 2			? -1
													  : facing == 3 ? 1
																	: 0)}}) {
				if (!editor.owns(px, pz) || footprints.contains(px, pz) ||
						editor.on_carriageway(px, pz) || editor.on_mapped_path(px, pz) ||
						editor.on_rail_bed(px, pz) || editor.on_sunk_street(px, pz) ||
						editor.is_lc_water(px, pz) ||
						std::abs(editor.get_ground_level(px, pz) - ground) > 2) {
					clear = false;
					break;
				}
				for (int y = ground + 1; y <= top; ++y)
					if (!editor.cell_open_at(px, y, pz)) {
						clear = false;
						break;
					}
			}
		}
		if (!clear)
			continue;
		const auto [left_x, left_z] = Point{ax - rx, az - rz};
		const auto [right_xp, right_zp] = Point{ax + rx * cols, az + rz * cols};
		for (const auto &[px, pz] : {Point{left_x, left_z}, Point{right_xp, right_zp}})
			for (int y = ground + 1; y <= top; ++y)
				editor.set_block_absolute(block_definitions::ANDESITE_WALL, px, y, pz);
		for (int c = 0; c < cols; ++c)
			editor.set_block_absolute(block_definitions::LIGHT_GRAY_CONCRETE, ax + rx * c,
					top, az + rz * c);
		if (editor.place_decal_panel(ax, top, az, facing, site.panel, false, true)) {
			const auto *guide = std::get_if<decals::GuideKey>(&site.panel);
			editor.signage_context->note(guide && guide->panel.is_advance()
												 ? "motorway advance signs"
												 : "motorway guide signs",
					ax, top, az);
			placed_groups.insert(site.group);
		}
	}
}
}
