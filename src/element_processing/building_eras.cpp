#include "building_eras.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <tuple>

namespace arnis::building_eras
{
namespace
{
constexpr double RADIUS_M = 120.0;
constexpr std::size_t MIN_DATED = 5;
constexpr double MIN_SHARE = 0.7;

int floor_div(int value, int divisor)
{
	const int quotient = value / divisor;
	const int remainder = value % divisor;
	return remainder < 0 ? quotient - 1 : quotient;
}

std::size_t era_bin(osm_parser::ArchEra era)
{
	switch (era) {
	case osm_parser::ArchEra::PostWarPanel:
		return 1;
	case osm_parser::ArchEra::Contemporary:
		return 2;
	default:
		return 0;
	}
}

bool listed(const tags_t &tags)
{
	const auto positive = [&tags](const char *key) {
		const auto it = tags.find(key);
		if (it == tags.end())
			return false;
		const auto &value = it->second;
		return !(value.size() == 2 &&
				 std::tolower(static_cast<unsigned char>(value[0])) == 'n' &&
				 std::tolower(static_cast<unsigned char>(value[1])) == 'o');
	};
	return positive("historic") || positive("heritage") || tags.contains("ref:nrhp") ||
		   positive("listed_status");
}

} // namespace

std::pair<int, int> outline_centre(const std::vector<ProcessedNode> &nodes)
{
	std::int64_t sx = 0, sz = 0;
	std::int64_t n = 0;
	for (const auto &node : nodes) {
		sx += node.x;
		sz += node.z;
		++n;
	}
	if (n == 0)
		return {};
	return {static_cast<int>(sx / n), static_cast<int>(sz / n)};
}

bool takes_neighbours_era(const tags_t &tags, double footprint_m2)
{
	const auto building = tags.get("building");
	const bool kind = building == "yes" || building == "house" ||
					  building == "detached" || building == "semidetached_house" ||
					  building == "terrace" || building == "townhouse" ||
					  building == "residential" || building == "apartments" ||
					  building == "commercial" || building == "retail";
	const auto number = [&tags](const char *key) -> std::optional<double> {
		const auto it = tags.find(key);
		if (it == tags.end())
			return std::nullopt;
		std::string value = it->second;
		const auto trim = [&value] {
			while (!value.empty() &&
					std::isspace(static_cast<unsigned char>(value.back())))
				value.pop_back();
			while (!value.empty() &&
					std::isspace(static_cast<unsigned char>(value.front())))
				value.erase(value.begin());
		};
		trim();
		while (!value.empty() && value.back() == 'm')
			value.pop_back();
		trim();
		try {
			std::size_t parsed = 0;
			const double result = std::stod(value, &parsed);
			if (parsed == value.size() && std::isfinite(result))
				return result;
		} catch (...) {
		}
		return std::nullopt;
	};
	constexpr std::array<const char *, 9> institutions{
			{"amenity", "office", "government", "healthcare", "tourism", "historic",
					"religion", "public_transport", "military"}};
	const bool institution = std::any_of(institutions.begin(), institutions.end(),
			[&tags](const char *key) { return tags.contains(key); });
	const auto levels = number("building:levels");
	const auto height = number("height");
	return kind && !institution && (!levels || *levels <= 5.0) &&
		   (!height || *height <= 20.0) && footprint_m2 <= 1500.0;
}

EraIndex EraIndex::build(const std::vector<ProcessedElement> &elements, double scale)
{
	EraIndex index;
	index.radius_ = std::max(1, static_cast<int>(std::lround(RADIUS_M * scale)));
	index.cell_ = index.radius_;
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (!way.tags.contains("building") || way.nodes.size() < 3 || listed(way.tags))
			continue;
		const auto year = osm_parser::building_start_year(way.tags);
		if (!year || osm_parser::building_arch_era_dated(way.tags, year) !=
							 osm_parser::era_for_year(*year))
			continue;
		const auto [x, z] = outline_centre(way.nodes);
		index.grid_[{floor_div(x, index.cell_), floor_div(z, index.cell_)}].push_back(
				{x, z, *year});
	}
	for (auto &[key, dated] : index.grid_) {
		(void)key;
		std::sort(dated.begin(), dated.end(), [](const Dated &a, const Dated &b) {
			return std::tie(a.x, a.z, a.year) < std::tie(b.x, b.z, b.year);
		});
	}
	return index;
}

std::optional<std::pair<osm_parser::ArchEra, std::int32_t>> EraIndex::infer(
		int x, int z) const
{
	const int cx = floor_div(x, cell_), cz = floor_div(z, cell_);
	const std::int64_t r2 = static_cast<std::int64_t>(radius_) * radius_;
	struct Vote
	{
		double weight;
		std::int32_t year;
		std::size_t bin;
	};
	std::vector<Vote> found;
	for (int gx = cx - 1; gx <= cx + 1; ++gx) {
		for (int gz = cz - 1; gz <= cz + 1; ++gz) {
			const auto cell = grid_.find({gx, gz});
			if (cell == grid_.end())
				continue;
			for (const auto &dated : cell->second) {
				const std::int64_t dx = static_cast<std::int64_t>(dated.x) - x;
				const std::int64_t dz = static_cast<std::int64_t>(dated.z) - z;
				const std::int64_t distance2 = dx * dx + dz * dz;
				if (distance2 > r2 || distance2 == 0)
					continue;
				const double weight =
						1.0 / (std::sqrt(static_cast<double>(distance2)) + 10.0);
				found.push_back({weight, dated.year,
						era_bin(osm_parser::era_for_year(dated.year))});
			}
		}
	}
	if (found.size() < MIN_DATED)
		return std::nullopt;
	std::array<double, 3> weights{};
	for (const auto &vote : found)
		weights[vote.bin] += vote.weight;
	const double total = weights[0] + weights[1] + weights[2];
	const auto best = std::max_element(weights.begin(), weights.end());
	const std::size_t selected = static_cast<std::size_t>(best - weights.begin());
	if (*best < MIN_SHARE * total)
		return std::nullopt;
	std::vector<std::pair<std::int32_t, double>> years;
	for (const auto &vote : found)
		if (vote.bin == selected)
			years.emplace_back(vote.year, vote.weight);
	std::sort(years.begin(), years.end());
	double accumulated = 0.0;
	std::int32_t year = years.front().first;
	for (const auto &[candidate, weight] : years) {
		accumulated += weight;
		year = candidate;
		if (accumulated >= *best / 2.0)
			break;
	}
	const auto era = osm_parser::era_for_year(year);
	if (era != osm_parser::ArchEra::TraditionalPreWar)
		return std::nullopt;
	return std::pair{era, year};
}

} // namespace arnis::building_eras
