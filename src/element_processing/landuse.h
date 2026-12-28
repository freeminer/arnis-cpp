#pragma once

#include "../osm_parser.h"
#include "../floodfill_cache.h"
#include "../fm_garden_land.h"
#include <functional>

namespace arnis::world_editor
{
struct WorldEditor;
}

namespace arnis::landuse
{

// Keep the same paved/water protection predicate for landuse and plantations.
bool ground_is_protected(world_editor::WorldEditor &editor, int x, int z);
void area_spans(const std::vector<ProcessedElement> &elements, const XZBBox &bbox,
		const std::function<bool(const tags_t &, bool)> &pick,
		const std::function<void(int, int, int)> &sink);

// Rust landuse::garden_areas and mark_paved_areas counterparts. They rasterize
// closed ways and multipolygons as clipped scanline spans, leaving inner rings
// clear without materializing a per-block flood-fill vector.
void garden_areas(const std::vector<ProcessedElement> &elements, const XZBBox &bbox,
		CoarseMask &grounds, CoarseMask &residential);
void mark_paved_areas(const std::vector<ProcessedElement> &elements, const XZBBox &bbox,
		CoordinateBitmap &streets);

} // namespace arnis::landuse
