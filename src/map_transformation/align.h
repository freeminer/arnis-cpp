#pragma once

#include "../coordinate_system/cartesian/xzbbox/xzbbox_enum.h"
#include "../../arnis_adapter.h"

#include <optional>
#include <vector>

namespace arnis
{
struct Args;
}

namespace arnis::map_transformation::align
{

enum class Source
{
	Buildings,
	BuildingsAndRoads
};

struct Alignment
{
	// Clockwise angle in degrees that aligns the dominant wall direction.
	double turn = 0.0;
	// `turn` when the measured improvement is useful; otherwise zero.
	double rotation = 0.0;
	double before = 0.0;
	double after = 0.0;
	Source source = Source::Buildings;
};

/// Estimate the rotation that places the dominant building-wall direction on
/// the block grid. Returns no result when the area has too little geometry.
std::optional<Alignment> street_alignment(
		const std::vector<ProcessedElement> &elements, const cartesian::XZBBox &area);

/// Set Args::rotation from the complete, unturned map before rotate_world is called.
/// Do not call once per tile: a chunked job must settle once from its full parsed area.
void settle(Args &args, const std::vector<ProcessedElement> &elements,
		const cartesian::XZBBox &area);

/// Report that no OSM map was available to measure, when alignment was requested.
void no_map(const Args &args);

} // namespace arnis::map_transformation::align
