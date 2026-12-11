#pragma once

#include "../args.h"
#include "../floodfill_cache.h"
#include "../../../arnis_world_editor.h"

#include <vector>

namespace arnis::element_processing::christmas
{

// Render the mapped Christmas tree features after terrain and ordinary objects
// have been placed. The season gate is shared with the Rust-compatible input
// filter, so callers may invoke this unconditionally.
void place_mapped_features(WorldEditor &editor,
		const std::vector<ProcessedElement> &elements, const Args &args,
		const BuildingFootprintBitmap &building_footprints,
		const CoordinateBitmap &carriageway, const CoordinateBitmap &rail);

} // namespace arnis::element_processing::christmas
