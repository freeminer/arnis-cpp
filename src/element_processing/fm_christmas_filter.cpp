#include "fm_christmas_filter.h"

#include "../../../arnis_types.h"

#include <algorithm>
#include <array>
#include <ctime>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_set>

namespace arnis::element_processing::christmas_filter
{
namespace
{
constexpr std::string_view FEATURE_TAG = "xmas:feature";

bool excluded(const tags_t &tags)
{
	static constexpr std::array<std::pair<std::string_view, std::string_view>, 14> values{
			{{"landuse", "salt_pond"}, {"natural", "coastline"}, {"natural", "bay"},
					{"natural", "strait"}, {"water", "bay"}, {"water", "ocean"},
					{"water", "sea"}, {"tidal", "yes"}, {"waterway", "tidal_channel"},
					{"place", "ocean"}, {"place", "sea"}, {"place", "bay"},
					{"place", "strait"}, {"place", "sound"}}};
	for (const auto &[key, value] : values)
		if (tags.get(std::string(key)) == value)
			return true;
	return tags.get("place") == "fjord";
}

bool candidate(const tags_t &tags)
{
	static constexpr std::array<std::string_view, 27> keys{{"building", "building:part",
			"highway", "leisure", "amenity", "tourism", "bridge", "railway",
			"roller_coaster", "aerialway", "attraction", "barrier", "entrance", "door",
			"power", "historic", "emergency", "advertising", "man_made", "aeroway",
			"3dmr", "shop", "office", "landuse", "natural", "water", "waterway"}};
	for (const auto key : keys)
		if (tags.contains(std::string(key)))
			return true;
	return false;
}

bool wanted_without_feature(const tags_t &tags, bool relation)
{
	if (excluded(tags))
		return false;
	if (candidate(tags))
		return true;
	if (relation)
		return tags.get("type") == "building" || tags.get("route") == "piste" ||
			   tags.contains("piste:type");

	const auto place = tags.get("place");
	if (place == "city" || place == "town" || place == "borough" || place == "suburb" ||
			place == "village" || place == "quarter" || place == "neighbourhood" ||
			place == "hamlet" || tags.contains("raceway"))
		return true;
	const auto is_yes = [&tags](std::string_view key) {
		return tags.get(std::string(key)) == "yes";
	};
	const bool rail_stop = tags.get("public_transport") == "stop_position" ||
						   tags.get("public_transport") == "station";
	return rail_stop && (is_yes("train") || is_yes("tram") || is_yes("subway") ||
								is_yes("light_rail"));
}

bool has_feature(const tags_t &tags)
{
	return tags.contains(std::string(FEATURE_TAG));
}

using IdSet = std::unordered_set<std::uint64_t>;

IdSet relation_member_ways(const std::vector<ProcessedElement> &elements,
		const IdSet &removed_relations, bool removed)
{
	IdSet result;
	for (const auto &element : elements) {
		if (!element.is_relation())
			continue;
		const auto &relation = element.as_relation();
		if (removed_relations.contains(relation.id) != removed)
			continue;
		for (const auto &member : relation.members)
			if (member.way)
				result.insert(member.way->id);
	}
	return result;
}

void clear_removed_node_tags(ProcessedWay &way, const IdSet &removed_nodes)
{
	for (auto &node : way.nodes)
		if (removed_nodes.contains(node.id))
			node.tags.clear();
}

} // namespace

bool active(const Args &args)
{
	if (args.body != CelestialBody::Earth || args.post_apocalyptic ||
			(args.mode != GenerationMode::GeoTerrain &&
					args.mode != GenerationMode::GeoOnly))
		return false;
	if (args.christmas == ChristmasMode::On)
		return true;
	if (args.christmas == ChristmasMode::Off)
		return false;

	const std::time_t now = std::time(nullptr);
	std::tm utc{};
#if defined(_WIN32)
	gmtime_s(&utc, &now);
#else
	gmtime_r(&now, &utc);
#endif
	const int month = utc.tm_mon + 1;
	const int day = utc.tm_mday;
	return (month == 11 && day >= 20) || month == 12 || (month == 1 && day <= 6);
}

std::optional<std::vector<ProcessedElement>> without_seasonal_features(
		const std::vector<ProcessedElement> &elements, bool christmas_on)
{
	if (christmas_on)
		return std::nullopt;
	IdSet removed_nodes;
	IdSet removed_relations;
	for (const auto &element : elements) {
		if (!has_feature(element.tags()))
			continue;
		if (element.is_node() && !wanted_without_feature(element.tags(), false))
			removed_nodes.insert(element.id());
		else if (element.is_relation() && !wanted_without_feature(element.tags(), true))
			removed_relations.insert(element.id());
	}
	if (removed_nodes.empty() && removed_relations.empty())
		return std::nullopt;

	const auto kept_members = relation_member_ways(elements, removed_relations, false);
	const auto removed_members = relation_member_ways(elements, removed_relations, true);
	IdSet lone_members;
	for (const auto id : removed_members)
		if (!kept_members.contains(id))
			lone_members.insert(id);

	std::vector<ProcessedElement> result = elements;
	std::erase_if(result, [&](const ProcessedElement &element) {
		if (element.is_node())
			return removed_nodes.contains(element.id());
		if (element.is_relation())
			return removed_relations.contains(element.id());
		return element.as_way().tags.empty() && lone_members.contains(element.id());
	});
	if (removed_nodes.empty())
		return result;

	for (auto &element : result) {
		if (element.is_way()) {
			clear_removed_node_tags(element.as_way(), removed_nodes);
			continue;
		}
		if (!element.is_relation())
			continue;
		for (auto &member : element.as_relation().members) {
			if (!member.way)
				continue;
			const bool has_removed = std::any_of(member.way->nodes.begin(),
					member.way->nodes.end(), [&](const ProcessedNode &node) {
						return removed_nodes.contains(node.id);
					});
			if (!has_removed)
				continue;
			if (!member.way.use_count() != 1)
				member.way = std::make_shared<ProcessedWay>(*member.way);
			clear_removed_node_tags(*member.way, removed_nodes);
		}
	}
	return result;
}

} // namespace arnis::element_processing::christmas_filter
