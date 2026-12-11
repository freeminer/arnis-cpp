#pragma once

#include "../osm_parser.h"

#include <map>
#include <optional>
#include <utility>
#include <vector>

namespace arnis::building_eras
{

class EraIndex
{
public:
	static EraIndex build(const std::vector<ProcessedElement> &elements, double scale);
	std::optional<std::pair<osm_parser::ArchEra, std::int32_t>> infer(int x, int z) const;

private:
	struct Dated
	{
		int x{};
		int z{};
		std::int32_t year{};
	};
	int cell_{1};
	int radius_{1};
	std::map<std::pair<int, int>, std::vector<Dated>> grid_;
};

bool takes_neighbours_era(const tags_t &tags, double footprint_m2);
std::pair<int, int> outline_centre(const std::vector<ProcessedNode> &nodes);

} // namespace arnis::building_eras
