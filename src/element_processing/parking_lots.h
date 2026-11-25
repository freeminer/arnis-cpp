#pragma once

#include "../floodfill_cache.h"
#include "../osm_parser.h"

namespace arnis::element_processing::parking_lots
{

bool is_surface_lot(const tags_t &tags);
// Infer stall-row direction from mapped parking aisles and record it on surface lots before
// clipping/sorting changes the geometry seen by the renderer.
std::size_t orient_parking_lots(std::vector<ProcessedElement> &elements);
// Record a stable stall grid while the parser still has each lot's unclipped geometry.
std::size_t lay_out_whole_lots(std::vector<ProcessedElement> &elements);
void generate_parking_lot(WorldEditor &editor, const ProcessedWay &way, const Args &args,
		const FloodFillCache &fills, const Holes *holes = nullptr);

} // namespace arnis::element_processing::parking_lots
