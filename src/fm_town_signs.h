#pragma once

#include "element_processing/bridges.h"
#include "element_processing/signage.h"

#include <cstdint>

namespace arnis::fm_town_signs
{
struct Site
{
	int x = 0;
	int z = 0;
	std::pair<double, double> direction{1.0, 0.0};
	int half_width = 1;
	decals::DecalKey front;
	std::optional<decals::DecalKey> back;
};

struct Plan
{
	std::unordered_map<std::uint64_t, std::vector<Site>> sites;
	bool drives_on_left = false;
	std::vector<decals::DecalKey> keys() const;
	void trim(std::uint32_t max_tiles);
};

Plan plan(const std::vector<ProcessedElement> &elements, decals::SignRegion region,
		std::string_view country, double scale, const XZBBox &bounds);
bool is_town_limit(const tags_t &tags);
void place(world_editor::WorldEditor &editor, const ProcessedWay &way,
		const BuildingFootprintBitmap &footprints,
		const bridges::BridgeSurfaceMap &bridges);
} // namespace arnis::fm_town_signs
