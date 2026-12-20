#pragma once

#include "../../arnis_adapter.h"
#include "element_processing/bridges.h"
#include "floodfill_cache.h"

namespace arnis::fm_bridge_supports
{

// Render a mapped bridge support without filling through road or rail decks.
void generate(world_editor::WorldEditor &editor, const tags_t &tags,
		const std::vector<std::pair<int, int>> &cells, int base_y, int height,
		bool grounded, bool mapped_height, const bridges::BridgeSurfaceMap *decks,
		const CoordinateBitmap *road_mask);

} // namespace arnis::fm_bridge_supports
