#include "statues.h"

#include "historic.h"
#include "../strict_parse.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <string>
#include <string_view>

namespace arnis::statues
{

std::optional<double> height(const tags_t &tags)
{
	std::string value = tags.get("height");
	if (value.empty())
		return std::nullopt;
	const auto first = value.find_first_not_of(" \t\r\n");
	if (first == std::string::npos)
		return std::nullopt;
	const auto last = value.find_last_not_of(" \t\r\n");
	value = value.substr(first, last - first + 1);
	const auto with_units = value.size();
	while (!value.empty() && value.back() == 'm')
		value.pop_back();
	if (value.size() != with_units) {
		const auto trimmed = value.find_last_not_of(" \t\r\n");
		if (trimmed == std::string::npos)
			return std::nullopt;
		value.resize(trimmed + 1);
	}
	return strict_parse::f64(value);
}

std::optional<Form> form(const tags_t &tags)
{
	if (tags.get("historic") == "housefigure" || tags.get("covered") == "yes" ||
			tags.get("indoor") == "yes" || tags.get("location") == "indoor" ||
			tags.get("support") == "wall_mounted" || tags.get("support") == "in_wall" ||
			tags.get("support") == "roof" || tags.get("support") == "building")
		return std::nullopt;

	const auto level = tags.get("level");
	if (!level.empty()) {
		const auto end = level.find(';');
		std::string_view value(
				level.data(), end == std::string::npos ? level.size() : end);
		while (!value.empty() && std::isspace(static_cast<unsigned char>(value.front())))
			value.remove_prefix(1);
		while (!value.empty() && std::isspace(static_cast<unsigned char>(value.back())))
			value.remove_suffix(1);
		if (const auto parsed = strict_parse::f64(value);
				parsed && static_cast<float>(*parsed) != 0.0f)
			return std::nullopt;
	}

	const auto value =
			tags.get(tags.get("tourism") == "artwork" ? "artwork_type" : "memorial");
	if (tags.get("tourism") == "artwork" || tags.get("historic") == "memorial") {
		if (value == "statue")
			return Form::Statue;
		if (value == "bust")
			return Form::Bust;
		if (value == "sculpture")
			return Form::Sculpture;
	}
	return std::nullopt;
}

void column(WorldEditor &editor, const ProcessedNode &node, double requested_height,
		bool figure)
{
	const int height =
			static_cast<int>(std::lround(std::clamp(requested_height, 5.0, 30.0)));
	historic::generate_column(editor, node, height, figure);
}

void place(WorldEditor &editor, const ProcessedNode &node, Form requested)
{
	if (form(node.tags) == requested)
		historic::generate_artwork_figure(editor, node);
}

void place_on_way(WorldEditor &editor, const ProcessedWay &way, Form requested)
{
	if (form(way.tags) == requested)
		historic::generate_artwork_figure(editor, way);
}

} // namespace arnis::statues
