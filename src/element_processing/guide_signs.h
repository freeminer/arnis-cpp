#pragma once

#include "../decals/registry.h"
#include "../osm_parser.h"

#include <cstdint>
#include <optional>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace arnis::bridges
{
class BridgeSurfaceMap;
}

namespace arnis::signage
{
struct GuideSite
{
	int x = 0;
	int z = 0;
	int half_width = 4;
	std::pair<double, double> direction{0.0, 1.0};
	decals::DecalKey panel;
	bool gore = false;
	// Candidate positions with the same group are alternate placements for one sign.
	std::uint64_t group = 0;
	std::optional<decals::DecalKey> tab;
};

// Immutable per-generation motorway/trunk exit guide-sign plan. Sites are keyed by
// their owning main-road way so tiled generation places each sign once.
struct GuidePlan
{
	std::unordered_map<std::uint64_t, std::vector<GuideSite>> sites;
	std::vector<decals::DecalKey> keys() const;
	void trim(std::uint32_t max_tiles);
};

GuidePlan plan_guide_signs(const std::vector<ProcessedElement> &elements,
		decals::SignRegion region, std::string_view country, double scale);
}
