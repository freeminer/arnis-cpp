#pragma once

#include "../args.h"
#include "../floodfill_cache.h"

namespace arnis::element_processing::fm_raceway_spans
{

void mark(std::vector<ProcessedElement> &elements, double scale);
bool draw(WorldEditor &editor, const ProcessedWay &way, const RoadMaskBitmap &roads,
		const FloodFillCache &fills, const Args &args);

} // namespace arnis::element_processing::fm_raceway_spans
